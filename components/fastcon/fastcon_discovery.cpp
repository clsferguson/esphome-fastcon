#include <algorithm>
#include "esphome/core/log.h"
#include "fastcon_controller.h"
#include "fastcon_light.h"
#include "protocol.h"
#ifdef USE_FASTCON_DISCOVERY
#include "fastcon_discovery_entity.h"
#endif

namespace esphome
{
    namespace fastcon
    {
        static const char *const TAG = "fastcon.controller";

        void FastconController::setup_preferences_()
        {
            this->preference_ = global_preferences->make_preference<DiscoveryRecord>(this->preference_key_, true);
#ifdef USE_FASTCON_DISCOVERY
            // Separate 16-byte per-slot attempt blob; never alter the v1 record layout.
            this->pairing_attempts_preference_ = global_preferences->make_preference<std::array<uint8_t, 16>>(this->preference_key_ ^ 0x4154544dU, true);
            this->pairing_attempts_preference_.load(&this->pairing_attempts_);
            this->pairing_attempts_durable_ = this->pairing_attempts_;
#endif
            DiscoveryRecord saved{};
            if (this->preference_.load(&saved) && saved.version == 1 && saved.count <= 16 &&
                saved.candidate <= 10000 && saved.phase <= DiscoveryPhase::RETAINED)
            {
                this->discovery_ = saved;
                this->mesh_key_ = saved.key;
            }
            else if (this->has_configured_key_)
            {
                this->discovery_.key = this->configured_key_;
                this->discovery_.configured_key = this->configured_key_;
                this->discovery_.key_known = 1;
                this->discovery_.runtime_override = 1;
                this->save_discovery_();
            }
        }

        bool FastconController::save_discovery_()
        {
            if (!this->preference_.save(&this->discovery_) || !global_preferences->sync())
            {
                ESP_LOGW(TAG, "Could not persist discovery; stopping before sending further key changes");
                return false;
            }
            // Push the record to the operational sensors so they track changes without
            // waiting for their slow polling fallback.
#ifdef USE_FASTCON_DISCOVERY
            if (this->mac_sensor_ != nullptr)
                this->mac_sensor_->refresh();
            if (this->key_sensor_ != nullptr)
                this->key_sensor_->refresh();
#endif
            return true;
        }

        static bool parse_mesh_key(const std::string &text, std::array<uint8_t, 4> &key)
        {
            if (text.size() != 8)
            {
                ESP_LOGW(TAG, "Runtime mesh key must contain exactly eight hexadecimal characters");
                return false;
            }
            for (size_t i = 0; i < text.size(); i++)
            {
                const char c = text[i];
                const int digit = c >= '0' && c <= '9' ? c - '0' :
                                  c >= 'a' && c <= 'f' ? c - 'a' + 10 :
                                  c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
                if (digit < 0)
                {
                    ESP_LOGW(TAG, "Runtime mesh key contains a non-hexadecimal character");
                    return false;
                }
                key[i / 2] = (key[i / 2] << 4) | digit;
            }
            return true;
        }

        static bool is_app_key(const std::array<uint8_t, 4> &key)
        {
            return std::all_of(key.begin(), key.end(), [](uint8_t c) { return c >= '0' && c <= '9'; });
        }

        bool FastconController::apply_mesh_key(const std::string &text)
        {
            std::array<uint8_t, 4> key{};
            if (!parse_mesh_key(text, key))
                return false;
            if (!is_app_key(key))
            {
                ESP_LOGW(TAG, "Runtime mesh key must encode four ASCII digits");
                return false;
            }
#ifdef USE_FASTCON_DISCOVERY
            if (this->pairing_active_ || this->identify_active_ || this->import_listening_)
            {
                this->report_pairing_(this->pairing_active_ ? "Pairing active; press Add light to cancel or confirm" :
                                      this->identify_active_ ? "Identify active; wait for it to finish" :
                                      "Import listening; wait for it to finish", true);
                return false;
            }
#endif
            const auto previous = this->discovery_;
            this->discovery_.dismiss_clear_notice();
            this->discovery_.key = key;
            this->discovery_.key_known = 1;
            this->discovery_.runtime_override = 1;
            this->discovery_.configured_key = this->configured_key_;
#ifdef USE_FASTCON_DISCOVERY
            if (this->tracker_ != nullptr)
            {
                // A different mesh has different identities. Never bind old slots to it.
                this->discovery_.bulbs = {};
                this->discovery_.count = 0;
                this->discovery_.phase = DiscoveryPhase::ENUMERATE;
            }
#endif
            if (!this->save_discovery_())
            {
                this->discovery_ = previous;
                return false;
            }
#ifdef USE_FASTCON_DISCOVERY
            if (this->tracker_ != nullptr)
            {
                this->enumeration_seen_ = {};
                this->enumeration_macs_ = {};
                this->factory_seen_ = {};
                this->probe_next_ = {};
                this->restored_pending_ = {};
                this->repair_seen_ = {};
                this->repair_attempts_ = {};
            }
#endif
            this->clear_queue_for_key_change_();
            this->mesh_key_ = key;
#ifdef USE_FASTCON_DISCOVERY
            if (this->tracker_ != nullptr)
            {
                this->discovery_stopped_ = false;
                this->discovery_failed_ = false;
                this->failure_reported_ = false;
                this->probe_id_ = 1;
                this->mesh_key_confirmed_ = false;
                this->bind_slots_();
                if (this->discovery_io_ == DiscoveryIO::SCAN || this->discovery_io_ == DiscoveryIO::STOPPING)
                    this->restart_discovery_ = true;
                else
                    this->discovery_io_ = DiscoveryIO::SEND;
            }
#endif
            ESP_LOGI(TAG, "Runtime mesh key applied and saved");
            return true;
        }

#ifdef USE_FASTCON_DISCOVERY
        static constexpr uint32_t SCAN_BURST_MS = 200;
        static constexpr uint32_t SCAN_REST_MS = 50;
        // Beacon cadence is seconds-scale; a 10 s rest bounds sync latency while keeping ESP32 scan duty low.
        static constexpr uint32_t STEADY_LISTEN_REST_MS = 10000;
        static constexpr uint32_t DISCOVERY_RETRY_MS = 10000;
        static constexpr uint8_t MAX_REPAIR_ATTEMPTS = 3; // per restored bulb, per boot


        void FastconController::reset_owner_io_()
        {
            if (this->discovery_io_ == DiscoveryIO::SCAN || this->discovery_io_ == DiscoveryIO::STOPPING)
                this->restart_discovery_ = true;
            else
            {
                this->restart_discovery_ = false;
                this->discovery_io_ = DiscoveryIO::REST;
                this->discovery_io_started_ = millis();
            }
        }

        bool FastconController::save_owner_discovery_(const DiscoveryRecord &candidate)
        {
            // Global ESP32 sync can partly succeed before reporting failure.
            // Preflush unrelated staged writes, then restore the old staged blob
            // on candidate failure so a later sync cannot resurrect a rejected ID.
            // Live records, bindings and sensors change only after durable success.
            if (!global_preferences->sync())
                return false;
            if (!this->preference_.save(&candidate) || !global_preferences->sync())
            {
                this->preference_.save(&this->discovery_);
                global_preferences->sync();
                return false;
            }
            this->discovery_ = candidate;
            if (this->mac_sensor_ != nullptr) this->mac_sensor_->refresh();
            if (this->key_sensor_ != nullptr) this->key_sensor_->refresh();
            return true;
        }

        uint8_t FastconController::free_bulb_index_() const
        {
            for (uint8_t i = 0; i < this->discovery_.count && i < this->max_lights_; i++)
                if (this->discovery_.bulbs[i].empty())
                    return i;
            return this->discovery_.count < this->max_lights_ ? this->discovery_.count : 255;
        }

        bool FastconController::import_mesh(const std::string &text, const std::vector<uint8_t> &light_ids,
                                             bool replace_existing)
        {
            const uint32_t operation_started = millis();
            std::array<uint8_t, 4> key{};
            if (!parse_mesh_key(text, key)) {
                this->log_owner_terminal_("import", "rejected:invalid_input", operation_started);
                return false;
            }
            if (!replace_existing)
            {
                this->report_pairing_("import_requires_deliberate_replacement", true);
                this->log_owner_terminal_("import", "rejected:replacement_required", operation_started);
                return false;
            }
            if (this->tracker_ == nullptr || this->pairing_active_ || this->identify_active_ || this->import_listening_ ||
                this->adv_state_ != AdvertiseState::IDLE || this->active_command_pending_ ||
                (this->discovery_.phase == DiscoveryPhase::FACTORY && !this->discovery_stopped_) ||
                this->discovery_.phase == DiscoveryPhase::ENUMERATE)
            {
                const char *reason = this->tracker_ == nullptr ? "Import unavailable; configure discovery" :
                    this->pairing_active_ ? "Pairing active; press Add light to cancel or confirm" :
                    this->identify_active_ ? "Identify active; wait for it to finish" :
                    this->import_listening_ ? "Import listening; wait for it to finish" :
                    this->discovery_.phase == DiscoveryPhase::FACTORY && !this->discovery_stopped_ ?
                        "Factory session active; wait for it to finish" :
                    this->discovery_.phase == DiscoveryPhase::ENUMERATE ?
                        "Enumeration active; wait for it to finish" :
                    "Radio busy; wait for it to stop, then retry import";
                this->report_pairing_(reason, true);
                this->log_owner_terminal_("import", this->adv_state_ == AdvertiseState::RADIO_UNKNOWN ? "rejected:radio_error" : "rejected:busy", operation_started);
                return false;
            }
            if (light_ids.size() > this->max_lights_) {
                this->log_owner_terminal_("import", "rejected:invalid_input", operation_started);
                return false;
            }
            std::array<bool, 256> seen{};
            DiscoveryRecord candidate{};
            candidate.key = key;
            candidate.configured_key = this->configured_key_;
            candidate.runtime_override = 1;
            candidate.key_known = 1; // owner-supplied, NOT independently confirmed
            candidate.phase = DiscoveryPhase::RETAINED;
            candidate.count = light_ids.size();
            bool unknown = light_ids.empty();
            for (size_t i = 0; i < light_ids.size(); i++)
            {
                const auto id = light_ids[i];
                if (id == 0)
                {
                    unknown = true; // zero is an unknown slot, never a group-0 command
                    continue;
                }
                if (seen[id]) {
                    this->log_owner_terminal_("import", "rejected:invalid_input", operation_started);
                    return false;
                }
                seen[id] = true;
                for (auto *light : this->lights_)
                    if (light->get_slot() == 0 && light->get_light_id() == id) {
                        this->log_owner_terminal_("import", "rejected:invalid_input", operation_started);
                        return false; // do not silently steal an explicit address
                    }
                auto &bulb = candidate.bulbs[i];
                // Same owner-supplied slot/number preserves DID, MAC and provenance byte-for-byte.
                if (i < this->discovery_.count && this->discovery_.bulbs[i].light_id == id &&
                    this->discovery_.bulbs[i].claimed)
                    bulb = this->discovery_.bulbs[i];
                else
                {
                    bulb.light_id = id;
                    bulb.claimed = 3; // OWNER_IMPORT, not MANUAL visible confirmation
                }
            }
            // Do NOT use apply_mesh_key: that path intentionally schedules ON enumeration.
            if (!this->save_owner_discovery_(candidate))
            {
                this->report_pairing_("storage_error", true);
                this->log_owner_terminal_("import", "rejected:storage_error", operation_started);
                return false;
            }
            if (!is_app_key(key))
                ESP_LOGW(TAG, "Imported mesh is not sweep-reclaimable until re-keyed");
            this->clear_queue_for_key_change_();
            this->mesh_key_ = key;
            this->mesh_key_confirmed_ = false;
            this->enumeration_seen_ = {};
            this->enumeration_macs_ = {};
            this->factory_seen_ = {};
            this->probe_next_ = {};
            this->restored_pending_ = {};
            this->repair_seen_ = {};
            this->repair_attempts_ = {};
            this->slot_conflict_warned_ = {};
            this->pairing_candidates_.clear();
            this->discovery_stopped_ = false;
            this->discovery_failed_ = false;
            this->failure_reported_ = false;
            this->import_listening_ = unknown;
            this->import_status_seen_ = false;
            this->owner_session_started_ = millis();
            this->reset_owner_io_();
            this->bind_slots_();
            if (this->mac_sensor_ != nullptr) this->mac_sensor_->refresh();
            if (this->key_sensor_ != nullptr) this->key_sensor_->refresh();
            this->report_pairing_(unknown ? "import_listening" : "import_saved", false);
            if (!unknown) this->log_owner_terminal_("import", "success", this->owner_session_started_);
            return true;
        }

        bool FastconController::identify_light(uint8_t light_id, bool confirm_visible, uint8_t brightness)
        {
            const uint32_t operation_started = millis();
            this->expire_owner_session_();
            if (this->pairing_active_ || this->import_listening_)
            {
                this->report_pairing_(this->pairing_active_ ? "Pairing active; press Add light to cancel or confirm" :
                                      "Import listening; wait for it to finish", true);
                this->log_owner_terminal_("identify", "rejected:busy", operation_started);
                return false;
            }
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
            {
                this->report_pairing_("radio_unknown", true);
                this->log_owner_terminal_("identify", "rejected:radio_error", operation_started);
                return false;
            }
            if (this->tracker_ == nullptr || light_id == 0 || this->discovery_failed_ ||
                (this->discovery_.phase != DiscoveryPhase::DONE && this->discovery_.phase != DiscoveryPhase::RETAINED))
            {
                if (this->tracker_ == nullptr)
                    this->report_pairing_("Identify unavailable; configure discovery", true);
                else if (this->discovery_failed_)
                    this->report_pairing_("storage_error", true);
                else if (this->discovery_.phase == DiscoveryPhase::FACTORY && !this->discovery_stopped_)
                    this->report_pairing_("Factory session active; wait for it to finish", true);
                else if (this->discovery_.phase == DiscoveryPhase::ENUMERATE)
                    this->report_pairing_("Enumeration active; wait for it to finish", true);
                this->log_owner_terminal_("identify", light_id == 0 ? "rejected:invalid_id" :
                    this->discovery_failed_ ? "rejected:storage_error" : "rejected:unavailable", operation_started);
                return false;
            }
            if (confirm_visible)
            {
                if (!this->identify_active_ || this->identify_id_ != light_id)
                {
                    if (this->identify_active_)
                        this->report_pairing_("Identify active; confirm selected light or wait", true);
                    this->log_owner_terminal_("identify", "rejected:no_selection", operation_started);
                    return false;
                }
                // Explicit owner attestation, never a send callback or a control echo.
                for (uint8_t i = 0; i < this->discovery_.count; i++)
                    if (this->discovery_.bulbs[i].light_id == light_id)
                    {
                        auto candidate = this->discovery_;
                        candidate.bulbs[i].claimed = 2;
                        candidate.key_known = 1;
                        if (!this->save_owner_discovery_(candidate))
                        {
                            this->log_owner_terminal_("identify", "storage_error", this->owner_session_started_, i);
                            this->identify_active_ = false;
                            this->drop_queued_({}, {DISCOVERY_QUEUE_KEY});
                            this->reset_owner_io_();
                            this->report_pairing_("storage_error", true);
                            return false;
                        }
                        if (this->pairing_attempts_[i] != 0)
                        {
                            this->pairing_attempts_[i] = 0;
                            if (!this->save_pairing_attempts_())
                            {
                                this->log_owner_terminal_("identify", "storage_error", this->owner_session_started_, i);
                                this->identify_active_ = false;
                                this->drop_queued_({}, {DISCOVERY_QUEUE_KEY});
                                this->reset_owner_io_();
                                this->report_pairing_("storage_error", true);
                                return false;
                            }
                        }
                        this->bind_slots_();
                        this->log_owner_terminal_("identify", "success", this->owner_session_started_, i);
                        this->identify_active_ = false;
                        this->reset_owner_io_();
                        this->report_pairing_("identify_manual", false);
                        return true;
                    }
                this->log_owner_terminal_("identify", "rejected:no_selection", operation_started);
                return false;
            }
            if (this->identify_active_ || this->adv_state_ != AdvertiseState::IDLE ||
                this->active_command_pending_ || !this->is_queue_empty())
            {
                this->report_pairing_(this->identify_active_ ? "Identify active; wait for it to finish" :
                                      "Radio busy; wait for it to stop, then retry Identify", true);
                this->log_owner_terminal_("identify", "rejected:busy", operation_started);
                return false;
            }
            // A fresh controller has no usable address space before its first Add.
            // Reserving a number now would block that session with a keyless slot.
            if (this->discovery_.count == 0 && !this->discovery_.key_known &&
                this->discovery_.key == std::array<uint8_t, 4>{})
            {
                this->report_pairing_("Use Add light or import a mesh first", true);
                this->log_owner_terminal_("identify", "rejected:unavailable", operation_started);
                return false;
            }
            // The selected address is never inferred or swept. Reserve unknown numbers
            // durably before lighting them, but do not mark them as confirmed.
            uint8_t index = 0;
            for (; index < this->discovery_.count; index++)
                if (this->discovery_.bulbs[index].light_id == light_id) break;
            if (index == this->discovery_.count)
            {
                for (auto *light : this->lights_)
                    if (light->get_slot() == 0 && light->get_light_id() == light_id) {
                        this->log_owner_terminal_("identify", "rejected:address_reserved", operation_started);
                        return false;
                    }
                index = this->free_bulb_index_();
                if (index == 255) {
                    this->log_owner_terminal_("identify", "rejected:no_slot", operation_started);
                    return false;
                }
                auto candidate = this->discovery_;
                candidate.dismiss_clear_notice();
                if (index == candidate.count) candidate.count++;
                candidate.bulbs[index] = {};
                candidate.bulbs[index].light_id = light_id;
                if (!this->save_owner_discovery_(candidate))
                {
                    this->log_owner_terminal_("identify", "storage_error", operation_started);
                    this->report_pairing_("storage_error", true);
                    return false;
                }
            }
            ESP_LOGW(TAG, "Identify WILL TURN ON selected light_id=%u only; confirm its visible result explicitly", light_id);
            this->report_pairing_("identify_will_light_selected_address", true);
            this->identify_active_ = true;
            this->identify_id_ = light_id;
            this->owner_session_started_ = millis();
            this->reset_owner_io_();
            this->queue_discovery_(DISCOVERY_QUEUE_KEY, this->single_control(light_id, {uint8_t(0x80 | brightness)}));
            return true;
        }

        void FastconController::log_owner_terminal_(const char *op, const char *reason, uint32_t started, uint8_t target)
        {
            std::string did = "none";
            char slot[5] = "none";
            unsigned recorded = 0;
            if (target < this->discovery_.count) {
                const auto &b = this->discovery_.bulbs[target];
                did = diagnostic_did(b.did);
                snprintf(slot, sizeof(slot), "%u", (unsigned) target + 1);
                recorded = this->pairing_attempts_[target];
            }
            ESP_LOGI(TAG, "pairing: op=%s rev=%s reason=%s elapsed_ms=%lu candidates=0 did=%s slot=%s wakes=0 writes=0 recorded=%u",
                     op, this->revision_, reason, (unsigned long) (millis() - started), did.c_str(), slot, recorded);
        }

        void FastconController::expire_owner_session_()
        {
            if (!this->import_listening_ && !this->identify_active_)
                return;
            const bool radio_unknown = this->adv_state_ == AdvertiseState::RADIO_UNKNOWN;
            if (!radio_unknown && millis() - this->owner_session_started_ < pairing_deadline_ms_)
                return;
            const char *outcome = this->import_listening_ ?
                (this->import_status_seen_ ? "import_listen_verified" : "import_listen_inconclusive") : "identify_inconclusive";
            uint8_t selected = 255;
            if (this->identify_active_)
                for (uint8_t i = 0; i < this->discovery_.count; i++)
                    if (this->discovery_.bulbs[i].light_id == this->identify_id_) { selected = i; break; }
            this->log_owner_terminal_(this->import_listening_ ? "import" : "identify",
                                      radio_unknown ? "radio_error" : this->import_status_seen_ && this->import_listening_ ? "success" :
                                      this->import_listening_ ? "no_eligible_reply" : "missed_deadline",
                                      this->owner_session_started_, selected);
            this->import_listening_ = false;
            this->identify_active_ = false;
            this->drop_queued_({}, {DISCOVERY_QUEUE_KEY});
            this->reset_owner_io_();
            this->report_pairing_(radio_unknown ? "radio_unknown" : outcome, true);
        }

        // Pair-next sessions deliberately reuse the factory codec and radio rounds,
        // never the legacy MAC-based repair heuristic. Only an owner-confirmed DID
        // and its reserved number can authorize SET_KEY.
        bool FastconController::save_pairing_attempts_()
        {
            if (this->pairing_attempts_preference_.save(&this->pairing_attempts_) && global_preferences->sync())
            {
                this->pairing_attempts_durable_ = this->pairing_attempts_;
                return true;
            }
            this->pairing_attempts_ = this->pairing_attempts_durable_;
            this->pairing_attempts_preference_.save(&this->pairing_attempts_);
            global_preferences->sync();
            return false;
        }

        void FastconController::report_pairing_(const char *state, bool warning)
        {
            // Once another owner outcome is displayed, do not resurrect an old
            // completed-clear warning on a later reboot. Keep failed dismissal
            // visible as a storage error rather than claiming it was durable.
            if (this->discovery_.clear_notice() &&
                std::string(state) != "Assignments and key cleared; restore from backup" &&
                std::string(state) != "Assignments cleared; key retained. Back up; restore with import_mesh" &&
                std::string(state) != "Clearing assignments and key; restore from backup")
            {
                auto candidate = this->discovery_;
                candidate.dismiss_clear_notice();
                if (!this->save_owner_discovery_(candidate))
                {
                    state = "storage_error";
                    warning = true;
                }
            }
            this->pairing_state_ = state;
            if (warning)
            {
                ESP_LOGW(TAG, "Owner session: %s", state);
                this->status_set_warning(state);
            }
            else
            {
                ESP_LOGI(TAG, "Owner session: %s", state);
                if (this->adv_state_ != AdvertiseState::RADIO_UNKNOWN)
                    this->status_clear_warning();
            }
            if (this->pairing_sensor_ != nullptr)
                this->pairing_sensor_->refresh();
        }

        void FastconController::select_pairing_candidate(int32_t index)
        {
            if (!this->pairing_active_ || millis() - this->pairing_started_ >= pairing_deadline_ms_ ||
                index <= 0 || static_cast<size_t>(index) > this->pairing_candidates_.size() || this->pairing_confirmed_)
            {
                if (this->pairing_active_ && this->pairing_confirmed_)
                {
                    // A write may already have reached this bulb: retain the
                    // pending assignment but revoke the active radio session.
                    this->log_owner_terminal_("pair_next", "rejected:selection_locked", millis());
                    this->end_pairing_("Selection unchanged. Use Add light to retry", true);
                    return;
                }
                if (this->pairing_active_ && this->pairing_target_ < this->discovery_.count)
                {
                    // No SET_KEY was authorized yet. Atomically discard the
                    // pending reservation so it cannot reappear after reboot.
                    auto candidate = this->discovery_;
                    candidate.bulbs[this->pairing_target_] = {};
                    while (candidate.count && candidate.bulbs[candidate.count - 1].empty()) candidate.count--;
                    if (!this->save_owner_discovery_(candidate))
                    {
                        this->pairing_selection_save_failed_ = true;
                        this->report_pairing_("storage_error", true);
                        this->log_owner_terminal_("pair_next", "rejected:storage_error", millis());
                        return;
                    }
                    this->pairing_selection_save_failed_ = false;
                    this->pairing_target_ = 255;
                    this->pairing_factory_seen_ = false;
                }
                this->report_pairing_(this->pairing_active_ && millis() - this->pairing_started_ < pairing_deadline_ms_ ?
                    "Invalid index; select then Add light" : "Stale index; restart Add light", true);
                this->log_owner_terminal_("pair_next", "rejected:invalid_index", millis());
                return;
            }
            const uint8_t slot = this->pairing_target_ < this->discovery_.count ?
                this->pairing_target_ : this->free_bulb_index_();
            const uint8_t number = slot < this->discovery_.count && !this->discovery_.bulbs[slot].empty() ?
                this->discovery_.bulbs[slot].light_id : this->allocate_light_id_();
            if (slot == 255 || number == 0)
            {
                this->report_pairing_("No free slot; back up and review mappings", true);
                this->log_owner_terminal_("pair_next", "rejected:no_slot", millis());
                return;
            }
            // The selected target uses an ordinary v1 pending entry (claimed=0);
            // no new byte or provenance value is used. The clear-notice marker is
            // dismissed before the session starts; its marker is not reused here.
            // Reset stale sidecar state before a slot is assigned to a different DID.
            if (this->discovery_.bulbs[slot].did != this->pairing_candidates_[index - 1].did && this->pairing_attempts_[slot] != 0)
            {
                const uint8_t previous = this->pairing_attempts_[slot];
                this->pairing_attempts_[slot] = 0;
                if (!this->save_pairing_attempts_())
                {
                    this->pairing_attempts_[slot] = previous;
                    this->pairing_selection_save_failed_ = true;
                    this->report_pairing_("storage_error", true);
                    this->log_owner_terminal_("pair_next", "rejected:storage_error", millis());
                    return;
                }
            }
            auto candidate = this->discovery_;
            if (slot == candidate.count) candidate.count++;
            candidate.bulbs[slot] = this->pairing_candidates_[index - 1];
            candidate.bulbs[slot].light_id = number;
            candidate.phase = DiscoveryPhase::RETAINED;
            if (!this->save_owner_discovery_(candidate))
            {
                // Never leave an earlier selection confirmable after a failed replacement.
                this->pairing_selection_save_failed_ = true;
                this->report_pairing_("storage_error", true);
                this->log_owner_terminal_("pair_next", "rejected:storage_error", millis());
                return;
            }
            this->pairing_selection_save_failed_ = false;
            this->pairing_target_ = slot;
            this->pairing_factory_seen_ = true;
            this->report_pairing_("Selected; press Add light", false);
        }

        void FastconController::end_pairing_(const char *state, bool warning)
        {
            const std::string outcome(state);
            const char *reason = outcome == "no_eligible_identity" ? "no_eligible_reply" :
                outcome == PAIRING_SELECTION_TIMEOUT ?
                    (this->pairing_candidates_.size() > 1 ? "multiple_awaiting_selection" : "missed_deadline") :
                outcome == "timeout_pending" ? (this->pairing_writes_ ? "no_confirmation_after_write" : "missed_deadline") :
                outcome == "radio_error" || outcome == "radio_unknown" ? "radio_error" :
                outcome == "success" ? "success" :
                outcome == "storage_error" ? "storage_error" :
                outcome == "pending_retry" ? "pending_mismatch" :
                outcome == "Selection unchanged. Use Add light to retry" ? "selection_locked" :
                outcome == "Too many candidates; power fewer bulbs and press Add light again" ? "multiple_awaiting_selection" :
                outcome == "Attempt counter full; clear pairing after backup" ? "counter_full" :
                outcome == "cancelled" || outcome == "cancelled_pending" ? "cancelled" : "other";
            std::string did = "none";
            char slot[5] = "none";
            unsigned recorded = 0;
            if (this->pairing_target_ < this->discovery_.count)
            {
                const auto &b = this->discovery_.bulbs[this->pairing_target_];
                did = diagnostic_did(b.did);
                snprintf(slot, sizeof(slot), "%u", (unsigned) this->pairing_target_ + 1);
                recorded = this->pairing_attempts_[this->pairing_target_];
            }
            ESP_LOGI(TAG, "pairing: op=%s rev=%s reason=%s elapsed_ms=%lu candidates=%u%s did=%s slot=%s wakes=%u writes=%u recorded=%u",
                     this->pairing_operation_, this->revision_, reason, (unsigned long) (millis() - this->pairing_started_),
                     (unsigned) this->pairing_observed_dids_.size(), this->pairing_observed_overflow_ ? "+" : "", did.c_str(), slot, (unsigned) this->pairing_wakes_,
                     (unsigned) this->pairing_writes_, recorded);
            this->pairing_active_ = false;
            this->pairing_confirmed_ = false;
            this->drop_queued_({}, {DISCOVERY_QUEUE_KEY});
            // Do not abort the normal advertising stop handshake or clear RADIO_UNKNOWN.
            // Suppress receive during scan teardown; the idle path clears this flag.
            if (this->discovery_io_ == DiscoveryIO::SCAN || this->discovery_io_ == DiscoveryIO::STOPPING)
                this->restart_discovery_ = true;
            else
            {
                this->restart_discovery_ = false;
                this->discovery_io_ = DiscoveryIO::REST;
                this->discovery_io_started_ = millis();
            }
            this->report_pairing_(state, warning);
        }

        void FastconController::expire_pairing_()
        {
            this->pairing_elapsed_seconds_ = (millis() - this->pairing_started_) / 1000;
            if (!this->pairing_confirmed_ && this->pairing_target_ >= this->discovery_.count)
                this->end_pairing_(this->pairing_candidates_.empty() ? "no_eligible_identity" :
                    PAIRING_SELECTION_TIMEOUT, true);
            else
                this->end_pairing_("timeout_pending", true);
        }

        bool FastconController::begin_pairing_()
        {
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
            {
                this->report_pairing_("radio_unknown", true);
                return false;
            }
            if (this->import_listening_ || this->identify_active_)
            {
                this->report_pairing_(this->import_listening_ ? "Import listening; wait for it to finish" :
                                      "Identify active; wait for it to finish", true);
                return false;
            }
            // Clear Pairing and known-key enumeration are separate owner operations.
            // A timed-out FACTORY checkpoint is pending state, not active radio work.
            if (this->tracker_ == nullptr ||
                (this->discovery_.phase == DiscoveryPhase::FACTORY && !this->discovery_stopped_) ||
                this->discovery_.phase == DiscoveryPhase::ENUMERATE)
            {
                this->report_pairing_(this->tracker_ == nullptr ? "Pairing unavailable; configure discovery" :
                                      this->discovery_.phase == DiscoveryPhase::FACTORY ?
                                      "Factory session active; wait for it to finish" :
                                      "Enumeration active; wait for it to finish", true);
                return false;
            }
            if (this->discovery_.clear_notice())
            {
                auto candidate = this->discovery_;
                candidate.dismiss_clear_notice();
                if (!this->save_owner_discovery_(candidate))
                {
                    this->report_pairing_("storage_error", true);
                    return false;
                }
            }
            // Retry only the selected saved target. Leaving FACTORY here would
            // re-enable its expired deadline and legacy multi-target provisioning.
            // A failed idle discovery leaves the phase gate shut for the explicit
            // session; RETAINED listens for identities in every io state.
            if (this->discovery_.phase == DiscoveryPhase::FACTORY ||
                this->discovery_.phase == DiscoveryPhase::FAILED ||
                this->discovery_.phase == DiscoveryPhase::RECOVERY)
                this->discovery_.phase = DiscoveryPhase::RETAINED;
            this->pairing_operation_ = "pair_next";
            this->pairing_active_ = true;
            this->pairing_confirmed_ = false;
            this->pairing_selection_save_failed_ = false;
            this->pairing_auto_attempted_ = false;
            this->pairing_first_candidate_at_ = 0;
            this->pairing_started_ = millis();
            this->pairing_round_ = 0;
            this->pairing_wakes_ = 0;
            this->pairing_writes_ = 0;
            this->pairing_factory_seen_ = false;
            this->pairing_target_ = 255;
            this->pairing_candidates_.clear();
            this->pairing_observed_dids_.clear();
            this->pairing_observed_overflow_ = false;
            this->discovery_stopped_ = false;
            this->discovery_failed_ = false;
            this->failure_reported_ = false;
            if (this->discovery_io_ == DiscoveryIO::SCAN || this->discovery_io_ == DiscoveryIO::STOPPING)
                this->restart_discovery_ = true;
            else
            {
                this->restart_discovery_ = false;
                this->discovery_io_ = DiscoveryIO::SEND;
            }
            this->report_pairing_("searching", false);
            return true;
        }

        void FastconController::pair_next_bulb()
        {
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
            {
                this->report_pairing_("radio_unknown", true);
                this->log_owner_terminal_("pair_next", "rejected:radio_error", millis());
                return;
            }
            if (this->pairing_active_)
            {
                if (millis() - this->pairing_started_ >= pairing_deadline_ms_) {
                    this->log_owner_terminal_("pair_next", "rejected:deadline", millis());
                    return; // the next loop reports expiry; never authorize after the deadline
                }
                if (this->pairing_confirmed_)
                    this->end_pairing_("cancelled_pending", true);
                else if (this->pairing_selection_save_failed_) {
                    this->report_pairing_("storage_error", true);
                    this->log_owner_terminal_("pair_next", "rejected:storage_error", millis());
                }
                else if (this->pairing_target_ < this->discovery_.count)
                {
                    this->pairing_confirmed_ = true;
                    this->report_pairing_("pairing", false);
                }
                else if (this->pairing_candidates_.empty())
                    this->end_pairing_("cancelled", true);
                else {
                    this->report_pairing_("Select a listed DID, then press Add light", true);
                    this->log_owner_terminal_("pair_next", "rejected:no_selection", millis());
                }
                return;
            }
            if (this->import_listening_ || this->identify_active_)
            {
                this->report_pairing_(this->import_listening_ ? "Import listening; wait for it to finish" :
                                      "Identify active; wait for it to finish", true);
                this->log_owner_terminal_("pair_next", "rejected:busy", millis());
                return;
            }
            if (this->tracker_ == nullptr ||
                (this->discovery_.phase == DiscoveryPhase::FACTORY && !this->discovery_stopped_) ||
                this->discovery_.phase == DiscoveryPhase::ENUMERATE)
            {
                this->report_pairing_(this->tracker_ == nullptr ? "Pairing unavailable; configure discovery" :
                                      this->discovery_.phase == DiscoveryPhase::FACTORY ?
                                      "Factory session active; wait for it to finish" :
                                      "Enumeration active; wait for it to finish", true);
                this->log_owner_terminal_("pair_next", this->tracker_ == nullptr ? "rejected:unavailable" : "rejected:busy", millis());
                return;
            }
            if (this->first_pending_index_() != 255)
            {
                this->retry_pending();
                return;
            }
            // Imported slot maps retain their existing full-capacity interlock.
            // Pairing-created maps may still list an excess factory responder.
            if (this->free_bulb_index_() == 255 || this->allocate_light_id_() == 0)
            {
                for (uint8_t i = 0; i < this->discovery_.count; i++)
                    if (this->discovery_.bulbs[i].claimed == 3)
                    {
                        this->report_pairing_("full", true);
                        this->log_owner_terminal_("pair_next", "rejected:full", millis());
                        return;
                    }
            }
            // The first Add after installation or Clear creates one shared key.
            // Preserve old/imported meshes, including a known all-zero binary key.
            if (this->discovery_.count == 0 && !this->discovery_.key_known &&
                this->discovery_.key == std::array<uint8_t, 4>{})
            {
                auto candidate = this->discovery_;
                candidate.dismiss_clear_notice();
                if (this->has_configured_key_)
                {
                    candidate.key = this->configured_key_;
                    candidate.configured_key = this->configured_key_;
                    candidate.key_known = 1;
                    candidate.runtime_override = 1;
                }
                else
                {
                    candidate.key = app_mesh_key(random_uint32() % 10000);
                    candidate.runtime_override = 2; // Generated, awaiting first confirmation.
                    candidate.key_known = 1; // We hold the key; late confirmations can match.
                }
                if (!this->save_owner_discovery_(candidate))
                {
                    this->report_pairing_("storage_error", true);
                    this->log_owner_terminal_("pair_next", "rejected:storage_error", millis());
                    return;
                }
                this->mesh_key_ = candidate.key;
            }
            if (!this->begin_pairing_())
                this->log_owner_terminal_("pair_next", this->pairing_state_ == "storage_error" ? "rejected:storage_error" : "rejected:unavailable", millis());
        }

        uint8_t FastconController::first_pending_index_() const
        {
            for (uint8_t i = 0; i < this->discovery_.count; i++)
                if (this->discovery_.bulbs[i].pending())
                    return i;
            return 255;
        }

        void FastconController::identify_pending(bool confirm_visible)
        {
            this->expire_owner_session_();
            const uint8_t index = this->first_pending_index_();
            if (index == 255)
            {
                if (!this->pairing_active_ && !this->identify_active_ && !this->import_listening_)
                    this->report_pairing_("no_pending", true);
                return;
            }
            const uint8_t id = this->discovery_.bulbs[index].light_id;
            if (confirm_visible && !this->identify_active_)
            {
                if (!this->pairing_active_ && !this->import_listening_)
                    this->report_pairing_("Identify pending light first", true);
                return;
            }
            // Pairing already probes at full brightness. Make Identify visible
            // even when the pending lamp has just responded to such a probe.
            this->identify_light(id, confirm_visible, 32);
        }

        void FastconController::retry_pending()
        {
            if (this->pairing_active_)
            {
                this->report_pairing_("Pairing active; press Add light to cancel or confirm", true);
                this->log_owner_terminal_("retry", "rejected:busy", millis());
                return;
            }
            if (this->import_listening_ || this->identify_active_)
            {
                this->report_pairing_(this->import_listening_ ? "Import listening; wait for it to finish" :
                                      "Identify active; wait for it to finish", true);
                this->log_owner_terminal_("retry", "rejected:busy", millis());
                return;
            }
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
            {
                this->report_pairing_("radio_unknown", true);
                this->log_owner_terminal_("retry", "rejected:radio_error", millis());
                return;
            }
            if ((this->discovery_.phase == DiscoveryPhase::FACTORY && !this->discovery_stopped_) ||
                this->discovery_.phase == DiscoveryPhase::ENUMERATE)
            {
                this->report_pairing_(this->discovery_.phase == DiscoveryPhase::FACTORY ?
                                      "Factory session active; wait for it to finish" :
                                      "Enumeration active; wait for it to finish", true);
                this->log_owner_terminal_("retry", "rejected:busy", millis());
                return;
            }
            const uint8_t index = this->first_pending_index_();
            if (index == 255)
            {
                this->report_pairing_("no_pending", true);
                this->log_owner_terminal_("retry", "rejected:no_pending", millis());
                return;
            }
            if (!this->begin_pairing_()) {
                this->log_owner_terminal_("retry", this->pairing_state_ == "storage_error" ? "rejected:storage_error" : "rejected:unavailable", millis());
                return;
            }
            this->pairing_operation_ = "retry";
            this->pairing_target_ = index;
            this->pairing_confirmed_ = true;
            this->report_pairing_("retrying", false);
        }

        bool FastconController::parse_pairing_identity_(const std::array<uint8_t, 6> &did, uint64_t mac)
        {
            if (!this->pairing_active_)
                return false;
            if (std::find(this->pairing_observed_dids_.begin(), this->pairing_observed_dids_.end(), did) == this->pairing_observed_dids_.end())
            {
                if (this->pairing_observed_dids_.size() < 64) this->pairing_observed_dids_.push_back(did);
                else this->pairing_observed_overflow_ = true;
            }
            for (uint8_t i = 0; i < this->discovery_.count; i++)
                if (this->discovery_.bulbs[i].did == did)
                {
                    if (this->discovery_.bulbs[i].claimed)
                    {
                        // Already-owned responders are expected on a shared circuit.
                        // Ignore them; they must not end the session or be re-keyed.
                        if (this->pairing_confirmed_ && !this->pairing_factory_seen_)
                            this->report_pairing_("stale selection; power-cycle the selected bulb", true);
                    }
                    else if (this->pairing_target_ == i)
                    {
                        this->pairing_factory_seen_ = true;
                        if (this->pairing_confirmed_ && this->pairing_state_ == "stale selection; power-cycle the selected bulb")
                            this->report_pairing_("Selected bulb seen; wait for pairing", false);
                    }
                    else
                        this->end_pairing_("pending_retry", true);
                    return true;
                }
            // A retry may encounter other factory identities first; they must not
            // authorize a write to the saved target or silently replace it.
            if (this->pairing_confirmed_)
            {
                if (!this->pairing_factory_seen_)
                    this->report_pairing_("stale selection; power-cycle the selected bulb", true);
                return true;
            }
            for (const auto &candidate : this->pairing_candidates_)
                if (candidate.did == did)
                    return true;
            // Bound RAM use without silently discarding an eligible identity.
            if (this->pairing_candidates_.size() == 16)
            {
                this->end_pairing_("Too many candidates; power fewer bulbs and press Add light again", true);
                return true;
            }
            {
                DiscoveredBulb candidate{};
                candidate.did = did;
                candidate.mac = mac;
                if (this->pairing_candidates_.empty())
                    this->pairing_first_candidate_at_ = millis();
                this->pairing_candidates_.push_back(candidate);
                unsigned free_slots = 0;
                for (uint8_t i = 0; i < this->max_lights_; i++)
                    if (i >= this->discovery_.count || this->discovery_.bulbs[i].empty()) free_slots++;
                this->report_pairing_(this->pairing_selection_save_failed_ ? "storage_error" :
                    this->pairing_candidates_.size() > free_slots ? "Slots limited; select index" :
                    this->pairing_candidates_.size() == 1 ? "One light found, checking for others" :
                    "Select index; then press Add light", this->pairing_selection_save_failed_);
            }
            return true;
        }

        void FastconController::send_pairing_round_()
        {
            // Total session: 30 s; at most 12 WAKEs and 3 DID-addressed SET_KEYs.
            // Failed raw/start operations also have the transport's rejection cap.
            const uint8_t round = this->pairing_round_++ % 3;
            const bool target = this->pairing_confirmed_ && this->pairing_target_ < this->discovery_.count;
            if (target && round == 1)
            {
                const auto &bulb = this->discovery_.bulbs[this->pairing_target_];
                this->queue_discovery_(DISCOVERY_QUEUE_KEY, this->single_control(bulb.light_id, {0xff}));
            }
            else if (target && round == 2 && this->pairing_factory_seen_ && this->pairing_writes_ < PAIRING_MAX_WRITES)
            {
                // Recheck durability even on explicit retry or a previously failed save.
                if (!this->save_discovery_())
                {
                    this->end_pairing_("storage_error", true);
                    return;
                }
                const auto &bulb = this->discovery_.bulbs[this->pairing_target_];
                std::vector<uint8_t> inner(bulb.did.begin(), bulb.did.end());
                inner.push_back(bulb.light_id);
                inner.push_back(1);
                inner.insert(inner.end(), this->mesh_key_.begin(), this->mesh_key_.end());
                if (this->pairing_attempts_[this->pairing_target_] == 255)
                {
                    this->end_pairing_("Attempt counter full; clear pairing after backup", true);
                    return;
                }
                this->pairing_attempts_[this->pairing_target_]++;
                if (!this->save_pairing_attempts_())
                {
                    this->end_pairing_("storage_error", true);
                    return;
                }
                this->pairing_writes_++;
                if (this->pairing_sensor_ != nullptr) this->pairing_sensor_->refresh();
                this->discovery_adv_duration_ = std::max<uint16_t>(300, this->adv_duration_);
                this->queue_discovery_(DISCOVERY_QUEUE_KEY,
                    encode_discovery_command(2, this->discovery_sequence_, inner, DEFAULT_ENCRYPT_KEY, DEFAULT_ENCRYPT_KEY[3]));
            }
            // Before a bulb appears, spread WAKE across the usable part of the
            // 30 s session. Once seen, keep its short boot window active.
            else if (this->pairing_wakes_ < PAIRING_MAX_WAKES &&
                     (this->pairing_factory_seen_ || !this->pairing_candidates_.empty() ||
                      millis() - this->pairing_started_ >= this->pairing_wakes_ * 2000U))
            {
                this->pairing_wakes_++;
                this->discovery_adv_duration_ = std::max<uint16_t>(400, this->adv_duration_);
                this->queue_discovery_(DISCOVERY_QUEUE_KEY,
                    encode_discovery_command(0, this->discovery_sequence_, std::vector<uint8_t>(12, 0), DEFAULT_ENCRYPT_KEY, 0xff));
            }
        }
        uint8_t FastconController::claimed_count_() const
        {
            uint8_t count = 0;
            for (uint8_t i = 0; i < this->discovery_.count; i++)
                count += this->discovery_.bulbs[i].claimed != 0;
            return count;
        }

        void FastconController::setup_discovery_()
        {
            this->discovery_started_ = millis();
            this->discovery_sequence_ = random_uint32() % 254 + 1;
            this->tracker_->set_scan_continuous(false);
            this->tracker_->set_scan_duration(1); // seconds; also stopped after each short burst
            this->tracker_->set_scan_active(false);
            if (this->discovery_.phase == DiscoveryPhase::RECOVERY ||
                this->discovery_.phase == DiscoveryPhase::ENUMERATE)
            {
                // Keep the v1 record layout and every key/identity/slot, but never
                // resume an old on-air candidate sweep after OTA (even on save failure).
                this->discovery_.phase = DiscoveryPhase::RETAINED;
                if (!this->save_discovery_())
                    this->discovery_failed_ = true;
            }
            if (this->discovery_.phase == DiscoveryPhase::RETAINED)
                ESP_LOGW(TAG, "Provisioning inactive; saved key, claimed and pending bulbs retained. "
                              "Use Add light. no automatic provisioning or key sweep");
            // Boot is passive, including old partially adopted FACTORY checkpoints.
            // Keep the v1 record byte layout; explicit Retry pending is the only resume.
            if (this->discovery_.phase == DiscoveryPhase::FACTORY)
            {
                this->discovery_.phase = this->discovery_.count != 0 &&
                    this->claimed_count_() == this->discovery_.count ? DiscoveryPhase::DONE : DiscoveryPhase::RETAINED;
                if (!this->save_discovery_())
                    this->discovery_failed_ = true;
            }
            this->discovery_io_ = DiscoveryIO::REST;
            this->discovery_io_started_ = millis();
            for (uint8_t i = 0; i < this->discovery_.count; i++)
                if (this->discovery_.bulbs[i].pending())
                    this->report_pairing_("pending_retry", true);
            this->mesh_key_ = this->discovery_.key;
            if (this->discovery_.clear_notice())
                this->report_pairing_(this->discovery_.bulbs[15].claimed == 0x61 ?
                    "Assignments cleared; key retained. Back up; restore with import_mesh" :
                    "Assignments and key cleared; restore from backup", true);
            for (uint8_t i = 0; i < this->discovery_.count; i++)
                this->restored_pending_[i] = this->discovery_.bulbs[i].pending();
            this->bind_slots_();
            ESP_LOGI(TAG, "Auto-discovery: phase %u, %u claimed bulbs, %u saved records",
                     (unsigned) this->discovery_.phase, this->claimed_count_(), this->discovery_.count);
            if (this->discovery_.phase == DiscoveryPhase::FACTORY)
                ESP_LOGI(TAG, "Factory scan: power-cycle unclaimed bulbs now (%us)", (unsigned) (this->scan_timeout_ms_ / 1000));
            if (this->discovery_.phase == DiscoveryPhase::FAILED)
                this->discovery_stopped_ = true; // Boot must not invoke discovery-exit ON behavior.
            if (this->pairing_sensor_ != nullptr)
                this->pairing_sensor_->refresh();
        }

        // Forget the saved key and assignments locally without starting radio work.
        // In-flight advertisements still require their normal stop handshake.
        void FastconController::clear_pairing()
        {
            const uint32_t clear_started = millis();
            this->report_pairing_("Clearing assignments and key; restore from backup", true);
            if (this->import_listening_)
                this->log_owner_terminal_("import", "cleared", this->owner_session_started_);
            if (this->identify_active_) {
                uint8_t selected = 255;
                for (uint8_t i = 0; i < this->discovery_.count; i++)
                    if (this->discovery_.bulbs[i].light_id == this->identify_id_) { selected = i; break; }
                this->log_owner_terminal_("identify", "cleared", this->owner_session_started_, selected);
            }
            this->import_listening_ = false;
            this->identify_active_ = false;
            // The deliberate destructive reset is NOT a pair-next session.
            if (this->pairing_active_)
                this->end_pairing_("cancelled_pending", true);
            this->pairing_candidates_.clear();
            // Reset the v1 record while retaining only an inactive clear notice.
            this->discovery_ = {};
            this->discovery_.phase = DiscoveryPhase::RETAINED;
            this->discovery_.candidate = 10000;
            this->discovery_.bulbs[15].claimed = 0x62; // inactive clear notice, outside count
            this->enumeration_seen_ = {};
            this->enumeration_macs_ = {};
            this->factory_seen_ = {};
            this->probe_next_ = {};
            this->restored_pending_ = {};
            this->repair_seen_ = {};
            this->repair_attempts_ = {};
            this->slot_conflict_warned_ = {};
            this->clear_queue_for_key_change_();
            this->mesh_key_ = this->discovery_.key;
            this->discovery_stopped_ = false;
            this->discovery_failed_ = false;
            this->failure_reported_ = false;
            this->probe_id_ = 1;
            this->mesh_key_confirmed_ = false;
            this->factory_round_ = 0;
            this->pending_index_ = 0;
            if (this->discovery_.phase == DiscoveryPhase::FACTORY)
                this->discovery_started_ = millis();
            this->discovery_io_started_ = millis();
            this->discovery_retry_started_ = millis();
            this->bind_slots_();
            this->reset_owner_io_();
            if (!this->save_discovery_())
            {
                this->discovery_failed_ = true;
                this->report_pairing_("storage_error", true);
            }
            else
            {
                this->pairing_attempts_ = {};
                if (!this->save_pairing_attempts_())
                    this->report_pairing_("storage_error", true);
                else
                    this->report_pairing_("Assignments and key cleared; restore from backup", true);
            }
            this->log_owner_terminal_("clear", this->pairing_state_ == "storage_error" ? "storage_error" : "success", clear_started);
        }

        void FastconController::bind_slots_()
        {
            for (auto *light : this->lights_)
            {
                if (light->get_slot() == 0)
                    continue;
                uint8_t id = 0;
                const uint8_t index = light->get_slot() - 1;
                if (index < this->discovery_.count && this->discovery_.bulbs[index].claimed)
                {
                    id = this->discovery_.bulbs[index].light_id;
                    for (auto *other : this->lights_)
                    {
                        if (id != 0 && other->get_slot() == 0 && other->get_light_id() == id)
                        {
                            if (!this->slot_conflict_warned_[index])
                            {
                                ESP_LOGW(TAG, "Discovery slot %u: saved light_id %u is reserved by an explicit light; slot remains unbound",
                                         (unsigned) light->get_slot(), (unsigned) id);
                                this->slot_conflict_warned_[index] = true;
                            }
                            id = 0;
                            break;
                        }
                    }
                }
                light->bind_slot(id);
            }
        }

        uint8_t FastconController::allocate_light_id_() const
        {
            for (uint16_t id = 1; id <= 255; id++)
            {
                bool used = false;
                for (auto *light : this->lights_)
                    used |= light->get_slot() == 0 && light->get_light_id() == id;
                for (uint8_t i = 0; i < this->discovery_.count; i++)
                    used |= this->discovery_.bulbs[i].light_id == id;
                if (!used)
                    return id;
            }
            return 0;
        }

        bool FastconController::confirm_manual_bulb(uint8_t light_id)
        {
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
                return false;
            for (uint8_t i = 0; i < this->discovery_.count; i++)
                if (this->discovery_.bulbs[i].light_id == light_id)
                {
                    this->confirm_bulb_(i, 2);
                    return this->discovery_.bulbs[i].claimed != 0;
                }
            return false;
        }

        void FastconController::confirm_bulb_(uint8_t index, uint8_t confirmation)
        {
            auto &bulb = this->discovery_.bulbs[index];
            if (bulb.claimed == confirmation)
            {
                if (confirmation == 1) this->mesh_key_confirmed_ = true;
                return;
            }
            const auto previous = this->discovery_;
            bulb.claimed = confirmation;
            this->discovery_.key_known = 1;
            if (!this->save_discovery_())
            {
                this->discovery_ = previous;
                this->preference_.save(&previous);
                global_preferences->sync();
                this->discovery_failed_ = true;
                return;
            }
            if (this->pairing_attempts_[index] != 0)
            {
                this->pairing_attempts_[index] = 0;
                if (!this->save_pairing_attempts_())
                {
                    this->discovery_failed_ = true;
                    return;
                }
            }
            if (confirmation == 1) this->mesh_key_confirmed_ = true;
            ESP_LOGI(TAG, "Discovered light_id=%u", bulb.light_id);
            this->bind_slots_();
        }

        bool FastconController::parse_device(const esp32_ble_tracker::ESPBTDevice &device)
        {
            if (this->tracker_ == nullptr)
                return this->parse_state_device_(device);
            this->expire_owner_session_();
            if (this->pairing_active_ && millis() - this->pairing_started_ >= pairing_deadline_ms_)
                this->expire_pairing_();
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN || this->is_self_device_(device))
                return false;
            if (!this->key_sweep_active_ &&
                (((this->discovery_io_ != DiscoveryIO::SCAN && this->discovery_io_ != DiscoveryIO::STOPPING) &&
                 this->discovery_.phase != DiscoveryPhase::DONE &&
                 this->discovery_.phase != DiscoveryPhase::RETAINED) ||
                this->discovery_failed_ ||
                (this->restart_discovery_ && !(this->discovery_.key_known && this->first_pending_index_() != 255))))
                return false;
            bool handled = false;
            for (const auto &manufacturer : device.get_manufacturer_datas())
            {
                if (manufacturer.uuid != esp32_ble_tracker::ESPBTUUID::from_uint16(0xfff0))
                    continue;
                const auto &frame = manufacturer.data;
                std::array<uint8_t, 6> did{};
                if ((this->discovery_io_ == DiscoveryIO::SCAN || this->discovery_io_ == DiscoveryIO::STOPPING))
                {
                    // A keyed identity confirms its pending record even after the
                    // session window closed: the bulb goes BLE-silent the moment it
                    // adopts the key, so the confirming frame can arrive late.
                    for (uint8_t i = 0; i < this->discovery_.count; i++)
                    {
                        const auto &target = this->discovery_.bulbs[i];
                        if ((!this->pairing_active_ || i == this->pairing_target_) && target.pending() &&
                            target.mac == device.address_uint64() &&
                            matches_keyed_identity(frame, this->mesh_key_, target.light_id))
                        {
                            this->confirm_bulb_(i);
                            if (this->pairing_active_ && i == this->pairing_target_)
                                this->end_pairing_(this->discovery_failed_ ? "storage_error" : "success", this->discovery_failed_);
                            return true;
                        }
                    }
                }
                if (this->pairing_active_ && decode_factory_identity(frame, did))
                {
                    handled |= this->parse_pairing_identity_(did, device.address_uint64());
                    continue;
                }
                if (this->discovery_.phase == DiscoveryPhase::FACTORY && decode_factory_identity(frame, did))
                {
                    handled = true;
                    // The factory window starts once and is never extended by
                    // repeated advertisements of an identity already recorded.
                    uint8_t index = 0;
                    for (; index < this->discovery_.count; index++)
                        if (this->discovery_.bulbs[index].did == did)
                            break;
                    if (index < this->discovery_.count)
                    {
                        this->factory_seen_[index] = true;
                        continue;
                    }
                    if (this->discovery_.count >= this->max_lights_)
                        continue;
                    const uint8_t id = this->allocate_light_id_();
                    if (id == 0)
                        continue;
                    auto &bulb = this->discovery_.bulbs[index];
                    bulb.light_id = id;
                    bulb.did = did;
                    bulb.mac = device.address_uint64();
                    this->discovery_.count++;
                    this->factory_seen_[index] = true;
                    if (!this->save_discovery_())
                        this->discovery_failed_ = true;
                    continue;
                }
                uint8_t id = 0;
                const auto &key = this->mesh_key_;
                // The manual key sweep keeps the permissive legacy heartbeat
                // eligibility so a bulb reply is never dropped mid-recovery.
                // Every other path (factory, enumerate, import, claim) keeps the
                // strict independent-status eligibility.
                bool heartbeat_ok;
                if (this->key_sweep_active_)
                    heartbeat_ok = decode_heartbeat(frame, key, id);
                else
                {
                    uint8_t hb_state = 0;
                    heartbeat_ok = decode_heartbeat_state(frame, key, id, hb_state);
                }
                if (!heartbeat_ok)
                    continue;
                handled = true;
                if (this->key_sweep_active_)
                    this->key_sweep_heartbeat_ = true;
                if (this->import_listening_)
                {
                    bool recorded = false;
                    for (uint8_t i = 0; i < this->discovery_.count; i++)
                        recorded |= this->discovery_.bulbs[i].light_id == id;
                    for (auto *light : this->lights_)
                        recorded |= light->get_slot() == 0 && light->get_light_id() == id;
                    if (!recorded)
                    {
                        const uint8_t index = this->free_bulb_index_();
                        if (index != 255)
                        {
                            auto candidate = this->discovery_;
                            if (index == candidate.count) candidate.count++;
                            candidate.bulbs[index] = {};
                            candidate.bulbs[index].light_id = id;
                            candidate.bulbs[index].claimed = 1;
                            if (!this->save_owner_discovery_(candidate))
                            {
                                this->log_owner_terminal_("import", "storage_error", this->owner_session_started_);
                                this->import_listening_ = false;
                                this->report_pairing_("storage_error", true);
                                continue;
                            }
                            this->bind_slots_();
                        }
                    }
                    this->import_status_seen_ = true;
                    this->mesh_key_confirmed_ = true;
                }
                if (this->identify_active_ && id == this->identify_id_)
                {
                    uint8_t selected = 255;
                    for (uint8_t i = 0; i < this->discovery_.count; i++)
                        if (this->discovery_.bulbs[i].light_id == id) {
                            selected = i;
                            this->confirm_bulb_(i);
                        }
                    this->log_owner_terminal_("identify", this->discovery_failed_ ? "storage_error" : "success",
                                              this->owner_session_started_, selected);
                    this->identify_active_ = false;
                    this->reset_owner_io_();
                    this->report_pairing_(this->discovery_failed_ ? "storage_error" : "identify_verified", this->discovery_failed_);
                }
                if (this->pairing_active_)
                {
                    // Number + saved key identify the reserved target. A shared MAC
                    // alone can NEVER confirm another DID or authorize a repair.
                    if (this->pairing_confirmed_ && this->pairing_target_ < this->discovery_.count &&
                        this->discovery_.bulbs[this->pairing_target_].light_id == id)
                    {
                        this->confirm_bulb_(this->pairing_target_);
                        if (this->discovery_failed_)
                            this->end_pairing_("storage_error", true);
                        else
                            this->end_pairing_("success", false);
                    }
                }
                else if (this->discovery_.phase == DiscoveryPhase::ENUMERATE)
                {
                    // Any valid keyed heartbeat proves mesh membership, even if an
                    // explicit entity reserves the address or no slot can bind it.
                    this->mesh_key_confirmed_ = true;
                    // Retain every distinct address until the scan round completes;
                    // choosing slots here would make arrival order decide the winners.
                    if (id >= 1 && id <= 16 && !this->enumeration_seen_[id - 1])
                    {
                        this->enumeration_seen_[id - 1] = true;
                        this->enumeration_macs_[id - 1] = device.address_uint64();
                    }
                }
                else if (this->discovery_.phase == DiscoveryPhase::FACTORY ||
                         this->discovery_.phase == DiscoveryPhase::RETAINED)
                {
                    for (uint8_t i = 0; i < this->discovery_.count; i++)
                    {
                        auto &bulb = this->discovery_.bulbs[i];
                        if (bulb.light_id == id)
                        {
                            // The advertised address can change; the assigned number and
                            // correctly keyed heartbeat identify this pending bulb.
                            bulb.mac = device.address_uint64();
                            this->confirm_bulb_(i);
                        }
                        else if (!bulb.claimed && this->restored_pending_[i] && bulb.mac != 0 &&
                                 bulb.mac == device.address_uint64() && this->repair_attempts_[i] < MAX_REPAIR_ATTEMPTS)
                        {
                            // The checksum-valid heartbeat decoded under our saved key,
                            // but this restored identity reports a different number.
                            this->repair_seen_[i] = true;
                        }
                    }
                }
                uint8_t state = 0;
                uint8_t state_id = 0;
                if (decode_heartbeat_state(frame, key, state_id, state) && state_id == id)
                    for (auto *light : this->lights_)
                        if (light->get_light_id() == id)
                            light->adopt_radio_state(state);
            }
            return handled;
        }

        void FastconController::queue_discovery_(uint32_t target, const std::vector<uint8_t> &data)
        {
            // Provisioning sends once per bounded round, independent of normal
            // repeat_count. Factory retries use later nonblocking rounds.
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
                return;
            std::lock_guard<std::mutex> lock(this->queue_mutex_);
            this->queue_.push_back(Command{target, data, 1, {}, ++next_generation_});
        }

        bool FastconController::rekey_all_text(const std::string &text)
        {
            std::array<uint8_t, 4> key{};
            if (!parse_mesh_key(text, key) || !is_app_key(key)) return false;
            rekey_all(key);
            return true;
        }

        void FastconController::assign_macs_csv(const std::string &csv)
        {
            std::vector<std::string> macs;
            size_t start = 0;
            while (start <= csv.size())
            {
                size_t comma = csv.find(',', start);
                if (comma == std::string::npos)
                {
                    macs.push_back(csv.substr(start));
                    break;
                }
                macs.push_back(csv.substr(start, comma - start));
                start = comma + 1;
            }
            assign_macs(macs);
        }

        void FastconController::assign_macs(const std::vector<std::string> &macs)
        {
            auto candidate = this->discovery_;
            for (size_t i = 0; i < macs.size() && i < 16; i++)
            {
                std::array<uint8_t, 6> d{};
                bool ok = macs[i].size() == 12;
                for (int k = 0; ok && k < 6; k++)
                {
                    int v = 0;
                    if (sscanf(macs[i].c_str() + 2 * k, "%2x", &v) != 1)
                        ok = false;
                    else
                        d[5 - k] = (uint8_t)v;
                }
                if (!ok) continue;
                if (i < candidate.count)
                {
                    candidate.bulbs[i].did = d;
                    candidate.bulbs[i].claimed = 1;
                }
                else
                {
                    auto &b = candidate.bulbs[candidate.count];
                    b.light_id = (uint8_t)(i + 1);
                    b.did = d;
                    b.claimed = 1;
                    candidate.count++;
                }
            }
            if (save_owner_discovery_(candidate)) this->bind_slots_();
        }

        uint8_t FastconController::rekey_all(const std::array<uint8_t, 4> &new_key)
        {
            uint8_t writes = 0;
            for (uint8_t id = 1; id <= this->max_lights_; id++)
            {
                std::array<uint8_t, 6> did{};
                for (uint8_t i = 0; i < this->discovery_.count; i++)
                    if (this->discovery_.bulbs[i].light_id == id)
                        did = this->discovery_.bulbs[i].did;
                std::vector<uint8_t> inner(did.begin(), did.end());
                inner.push_back(id);
                inner.push_back(1);
                inner.insert(inner.end(), new_key.begin(), new_key.end());
                this->queue_discovery_(DISCOVERY_QUEUE_KEY,
                    encode_discovery_command(2, this->discovery_sequence_, inner, this->mesh_key_, this->mesh_key_[3]));
                writes++;
            }
            this->mesh_key_ = new_key;
            auto candidate = this->discovery_;
            candidate.key = new_key;
            candidate.key_known = 1;
            candidate.runtime_override = 2;
            // Rekeyed slots become real records so the light entities bind to them.
            for (uint8_t id = 1; id <= this->max_lights_; id++)
            {
                bool found = false;
                for (uint8_t i = 0; i < candidate.count; i++)
                    if (candidate.bulbs[i].light_id == id)
                        found = true;
                if (!found && candidate.count < 16)
                {
                    auto &b = candidate.bulbs[candidate.count];
                    b.light_id = id;
                    b.claimed = 1;
                    b.did = {};
                    b.mac = 0;
                    candidate.count++;
                }
            }
            if (save_owner_discovery_(candidate)) this->bind_slots_();
            if (this->key_sensor_ != nullptr) this->key_sensor_->refresh();
            return writes;
        }

        void FastconController::send_discovery_round_()
        {
            this->discovery_adv_duration_ = this->adv_duration_;
            if (++this->discovery_sequence_ == 255)
                this->discovery_sequence_ = 1;
            if (this->pairing_active_)
            {
                this->send_pairing_round_();
                return;
            }
            if (this->discovery_.phase == DiscoveryPhase::FACTORY)
            {
                // Alternate WAKE and one pending bulb; even max_queue_size: 1 works.
                if (++this->factory_round_ % 2 && this->discovery_.count != 0)
                {
                    for (uint8_t step = 0; step < this->discovery_.count; step++)
                    {
                        const uint8_t i = (this->pending_index_ + step) % this->discovery_.count;
                        const auto &bulb = this->discovery_.bulbs[i];
                        if (bulb.claimed)
                            continue;
                        this->pending_index_ = (i + 1) % this->discovery_.count;
                        if (this->repair_seen_[i] && this->repair_attempts_[i] < MAX_REPAIR_ATTEMPTS &&
                            !this->probe_next_[i])
                        {
                            std::vector<uint8_t> inner(bulb.did.begin(), bulb.did.end());
                            inner.push_back(bulb.light_id);
                            inner.push_back(1);
                            inner.insert(inner.end(), this->mesh_key_.begin(), this->mesh_key_.end());
                            this->repair_attempts_[i]++;
                            this->probe_next_[i] = true;
                            this->discovery_adv_duration_ = std::max<uint16_t>(300, this->adv_duration_);
                            this->queue_discovery_(DISCOVERY_QUEUE_KEY,
                                encode_discovery_command(2, this->discovery_sequence_, inner, this->mesh_key_, this->mesh_key_[3]));
                        }
                        else if (this->factory_seen_[i] && !this->probe_next_[i])
                        {
                            this->probe_next_[i] = true;
                            std::vector<uint8_t> inner(bulb.did.begin(), bulb.did.end());
                            inner.push_back(bulb.light_id);
                            inner.push_back(1);
                            inner.insert(inner.end(), this->mesh_key_.begin(), this->mesh_key_.end());
                            this->discovery_adv_duration_ = std::max<uint16_t>(300, this->adv_duration_);
                            this->queue_discovery_(DISCOVERY_QUEUE_KEY,
                                encode_discovery_command(2, this->discovery_sequence_, inner, DEFAULT_ENCRYPT_KEY, DEFAULT_ENCRYPT_KEY[3]));
                        }
                        else
                        {
                            // A missed SET_KEY reply may mean the bulb already holds the
                            // saved key. Probe it before retrying factory provisioning.
                            this->probe_next_[i] = false;
                            this->queue_discovery_(DISCOVERY_QUEUE_KEY, this->single_control(bulb.light_id, {0xff}));
                        }
                        return;
                    }
                }
                this->discovery_adv_duration_ = std::max<uint16_t>(400, this->adv_duration_);
                this->queue_discovery_(DISCOVERY_QUEUE_KEY,
                    encode_discovery_command(0, this->discovery_sequence_, std::vector<uint8_t>(12, 0), DEFAULT_ENCRYPT_KEY, 0xff));
            }
            else if (this->discovery_.phase == DiscoveryPhase::ENUMERATE)
            {
                this->enumeration_seen_ = {};
                this->enumeration_macs_ = {};
                this->queue_discovery_(DISCOVERY_QUEUE_KEY, this->single_control(this->probe_id_, {0xff}));
            }
        }

        void FastconController::finish_discovery_()
        {
            const bool found = this->claimed_count_() != 0 ||
                               (this->discovery_.phase == DiscoveryPhase::ENUMERATE && this->mesh_key_confirmed_);
            // Partial success stops radio work for this boot, not future retries.
            // Keep FACTORY in NVS while pending identities may already hold this key.
            const bool pending = this->discovery_.phase == DiscoveryPhase::FACTORY &&
                                 this->claimed_count_() < this->discovery_.count;
            this->discovery_.phase = pending ? DiscoveryPhase::FACTORY :
                                     found ? DiscoveryPhase::DONE : DiscoveryPhase::FAILED;
            this->discovery_stopped_ = pending || !found;
            if (pending)
                ESP_LOGW(TAG, "Factory keying partially confirmed; pending identities retained. Use Add light");
            if (!this->save_discovery_())
                this->discovery_failed_ = true;
            if (found)
            {
                if (this->discovery_exit_on_state_)
                {
                    this->send_group(0, {0xff}, {});
                    for (auto *light : this->lights_)
                        if (light->get_slot() != 0 && light->get_light_id() != 0)
                            light->mirror_discovery_on();
                }
                ESP_LOGI(TAG, "Auto-discovery complete: %u bulbs", this->claimed_count_());
            }
            else
            {
                if (this->discovery_.runtime_override != 0)
                {
                    ESP_LOGW(TAG, "Discovery idle: no bulbs confirmed under the applied key; no automatic key recovery. "
                                  "Verify or reapply the 8-hex key (fastcon.set_mesh_key or mesh_key in configuration). "
                                  "Clear Pairing keeps this key and forgets mappings without enumeration. "
                                  "See README 'Finding Your Mesh Key' (ADB fallback): "
                                  "run adb logcat, toggle a bulb in brMesh, find jyq_helper payload/key; "
                                  "apply the 8-hex key with fastcon.set_mesh_key or reflash with mesh_key");
                }
                else
                {
                    ESP_LOGW(TAG, "Discovery idle: no bulbs confirmed; no automatic key recovery. "
                                  "For a new session use Pair next bulb, then power-cycle the intended bulb. "
                                  "See README 'Finding Your Mesh Key' (ADB fallback): "
                                  "run adb logcat, toggle a bulb in brMesh, find jyq_helper payload/key; "
                                  "apply the 8-hex key with fastcon.set_mesh_key or reflash with mesh_key");
                }
                ESP_LOGW(TAG, "adb logcat | { grep -m 1 -o 'jyq_helper: .* payload:.\\{24\\},[[:space:]]*key:[[:space:]]*.\\{8\\}' | "
                              "awk '{print $NF}'; kill -2 $(pgrep -P $$ adb); }");
            }
            this->bind_slots_();
        }

        void FastconController::finish_factory_phase_()
        {
            // Do not retry queued provisioning after the deadline. An advertisement
            // already on air is allowed to stop through the normal radio handoff.
            this->drop_queued_({}, {DISCOVERY_QUEUE_KEY});
            ESP_LOGI(TAG, "Factory discovery session ended: %u claimed, %u pending; no automatic key recovery",
                     this->claimed_count_(), this->discovery_.count - this->claimed_count_());
            if (this->claimed_count_() != 0)
                this->finish_discovery_();
            else if (this->discovery_.count != 0)
            {
                // A lost confirmation must not discard a key already written to a bulb.
                ESP_LOGW(TAG, "Factory keying unconfirmed; saved pending identities retained. Use Add light");
                this->discovery_stopped_ = true;
            }
            else
            {
                this->finish_discovery_();
            }
        }

        void FastconController::finish_discovery_round_()
        {
            if (this->pairing_active_)
                return;
            if (this->discovery_.phase == DiscoveryPhase::FACTORY)
            {
                if (this->claimed_count_() >= this->max_lights_ || millis() - this->discovery_started_ >= this->scan_timeout_ms_)
                    this->finish_factory_phase_();
            }
            else if (this->discovery_.phase == DiscoveryPhase::ENUMERATE)
            {
                // Append only new identities, in address order, leaving saved slots intact.
                for (uint8_t id = 1; id <= 16 && this->discovery_.count < this->max_lights_; id++)
                {
                    if (!this->enumeration_seen_[id - 1])
                        continue;
                    bool known = false;
                    for (uint8_t i = 0; i < this->discovery_.count; i++)
                        known |= this->discovery_.bulbs[i].light_id == id;
                    for (auto *light : this->lights_)
                        known |= light->get_slot() == 0 && light->get_light_id() == id;
                    if (known)
                        continue;
                    const uint8_t index = this->discovery_.count++;
                    this->discovery_.bulbs[index].light_id = id;
                    this->discovery_.bulbs[index].mac = this->enumeration_macs_[id - 1];
                    this->confirm_bulb_(index);
                    if (this->discovery_failed_)
                    {
                        this->discovery_.bulbs[index] = {};
                        this->discovery_.count--;
                        break;
                    }
                }
                this->enumeration_seen_ = {};
                this->enumeration_macs_ = {};
                if (this->discovery_failed_)
                    return;
                if (++this->probe_id_ > 16 || this->claimed_count_() >= this->max_lights_)
                {
                    this->finish_discovery_();
                }
            }
        }

        void FastconController::discovery_loop_(uint32_t now)
        {
            if (this->pairing_active_)
            {
                if (now - this->pairing_started_ >= pairing_deadline_ms_)
                    this->expire_pairing_();
                else if (this->discovery_failed_)
                    this->end_pairing_("radio_error", true);
                else if (!this->pairing_auto_attempted_ && !this->pairing_confirmed_ &&
                         !this->pairing_selection_save_failed_ && this->pairing_target_ >= this->discovery_.count &&
                         this->pairing_candidates_.size() == 1 &&
                         now - this->pairing_first_candidate_at_ >= PAIRING_SINGLE_GRACE_MS)
                {
                    // The ordinary selector durably reserves the target before authorization.
                    this->pairing_auto_attempted_ = true;
                    this->select_pairing_candidate(1);
                    if (!this->pairing_selection_save_failed_ && this->pairing_target_ < this->discovery_.count)
                    {
                        this->pairing_confirmed_ = true;
                        this->pairing_round_ = 2; // Send SET_KEY on the next available round.
                        this->report_pairing_("pairing", false);
                    }
                }
            }
            if (!this->discovery_radio_ready_)
            {
                this->discovery_radio_ready_ = true;
                this->discovery_started_ = now;
            }
            if (!this->discovery_stopped_ && this->discovery_.phase == DiscoveryPhase::FACTORY &&
                now - this->discovery_started_ >= this->scan_timeout_ms_)
            {
                // Finish the current scan without starting another provisioning round.
                if (this->discovery_io_ == DiscoveryIO::DRAIN || this->discovery_io_ == DiscoveryIO::SCAN ||
                    this->discovery_io_ == DiscoveryIO::STOPPING)
                    this->restart_discovery_ = true;
                // Persist any in-memory pending identity even if the deadline ends retries.
                if (this->discovery_failed_)
                    this->save_discovery_();
                this->finish_factory_phase_();
            }
            if (this->discovery_failed_ && (this->discovery_stopped_ ||
                this->discovery_.phase == DiscoveryPhase::DONE || this->discovery_.phase == DiscoveryPhase::FAILED ||
                this->discovery_.phase == DiscoveryPhase::RETAINED))
            {
                if (!this->failure_reported_)
                {
                    ESP_LOGW(TAG, "Discovery failed; progress and pending keys retained, retrying in 10s");
                    this->discovery_retry_started_ = now;
                    this->failure_reported_ = true;
                }
                if (now - this->discovery_retry_started_ >= DISCOVERY_RETRY_MS)
                {
                    if (this->save_discovery_())
                    {
                        this->discovery_failed_ = false;
                        this->failure_reported_ = false;
                    }
                    else
                        this->discovery_retry_started_ = now;
                }
            }
            if (!this->pairing_active_ && (this->discovery_.phase == DiscoveryPhase::DONE || this->discovery_.phase == DiscoveryPhase::RETAINED) &&
                !this->discovery_stopped_ && (this->claimed_count_() > 0 || this->import_listening_ || this->identify_active_ ||
                                              (this->first_pending_index_() != 255 && this->discovery_.key_known)))
            {
                // Inactive provisioning: briefly listen for saved bulb telemetry, then rest.
                switch (this->discovery_io_)
                {
                case DiscoveryIO::SEND:
                case DiscoveryIO::DRAIN:
                    this->restart_discovery_ = false;
                    this->discovery_io_ = DiscoveryIO::REST;
                    this->discovery_io_started_ = now;
                    break;
                case DiscoveryIO::REST:
                    if (now - this->discovery_io_started_ >=
                        (this->import_listening_ || this->identify_active_ ? SCAN_REST_MS : STEADY_LISTEN_REST_MS) &&
                        this->adv_state_ == AdvertiseState::IDLE && this->is_queue_empty())
                    {
                        this->scan_finished_ = false;
                        this->scan_started_ = false;
                        this->tracker_->start_scan();
                        this->discovery_io_ = DiscoveryIO::SCAN;
                        this->discovery_io_started_ = now;
                    }
                    break;
                case DiscoveryIO::SCAN:
                    if (this->scan_finished_ ||
                        (this->scan_started_ && now - this->scan_started_at_ >= SCAN_BURST_MS))
                    {
                        this->tracker_->stop_scan();
                        this->discovery_io_ = DiscoveryIO::STOPPING;
                        this->discovery_io_started_ = now;
                    }
                    else if (now - this->discovery_io_started_ > 3000)
                    {
                        this->tracker_->stop_scan();
                        this->discovery_io_ = DiscoveryIO::STOPPING;
                        this->discovery_io_started_ = now;
                    }
                    break;
                case DiscoveryIO::STOPPING:
                    if (this->scan_finished_ || now - this->discovery_io_started_ > 3000)
                    {
                        this->restart_discovery_ = false;
                        this->discovery_io_ = DiscoveryIO::REST;
                        this->discovery_io_started_ = now;
                    }
                    break;
                }
                return;
            }
            if (!this->pairing_active_ && (this->discovery_stopped_ || this->discovery_.phase == DiscoveryPhase::DONE ||
                this->discovery_.phase == DiscoveryPhase::FAILED || this->discovery_.phase == DiscoveryPhase::RETAINED))
            {
                if (this->discovery_io_ == DiscoveryIO::SCAN)
                {
                    this->tracker_->stop_scan();
                    this->discovery_io_ = DiscoveryIO::STOPPING;
                }
                else if (this->discovery_io_ != DiscoveryIO::STOPPING || this->scan_finished_)
                {
                    this->restart_discovery_ = false;
                    this->discovery_io_ = DiscoveryIO::REST;
                }
                return;
            }
            if (this->discovery_failed_)
            {
                if (!this->failure_reported_)
                {
                    ESP_LOGW(TAG, "Discovery failed; progress and pending keys retained, retrying in 10s");
                    this->save_discovery_();
                    this->discovery_retry_started_ = now;
                    this->failure_reported_ = true;
                }
                if (this->discovery_io_ == DiscoveryIO::SCAN)
                {
                    this->tracker_->stop_scan();
                    this->discovery_io_ = DiscoveryIO::STOPPING;
                }
                else if (this->discovery_io_ != DiscoveryIO::STOPPING || this->scan_finished_)
                    this->discovery_io_ = DiscoveryIO::REST;
                this->clear_queue();
                if (now - this->discovery_retry_started_ >= DISCOVERY_RETRY_MS)
                {
                    // Ensure pending records and keys are durable before any new SET_KEY.
                    if (!this->save_discovery_())
                    {
                        this->discovery_retry_started_ = now;
                        return;
                    }
                    this->discovery_failed_ = false;
                    this->failure_reported_ = false;
                    this->scan_started_ = false;
                    this->scan_finished_ = false;
                    this->restart_discovery_ = false;
                    this->discovery_io_ = DiscoveryIO::SEND;
                }
                return;
            }
            switch (this->discovery_io_)
            {
            case DiscoveryIO::SEND:
                // Never start another radio round at or beyond the factory deadline.
                if (this->discovery_.phase == DiscoveryPhase::FACTORY &&
                    now - this->discovery_started_ >= this->scan_timeout_ms_)
                {
                    this->finish_factory_phase_();
                    return;
                }
                if (this->adv_state_ != AdvertiseState::IDLE || !this->is_queue_empty())
                    return;
                this->send_discovery_round_();
                this->discovery_io_ = DiscoveryIO::DRAIN;
                this->discovery_io_started_ = now;
                break;
            case DiscoveryIO::DRAIN:
                if (this->adv_state_ != AdvertiseState::IDLE || !this->is_queue_empty())
                    return;
                this->scan_finished_ = false;
                this->scan_started_ = false;
                this->tracker_->start_scan();
                this->discovery_io_ = DiscoveryIO::SCAN;
                this->discovery_io_started_ = now;
                break;
            case DiscoveryIO::SCAN:
                if (this->scan_finished_ ||
                    (this->scan_started_ && now - this->scan_started_at_ >= SCAN_BURST_MS))
                {
                    this->tracker_->stop_scan();
                    this->discovery_io_ = DiscoveryIO::STOPPING;
                }
                else if (now - this->discovery_io_started_ > 3000)
                {
                    ESP_LOGW(TAG, "Discovery scan start not confirmed; key candidate retained");
                    this->discovery_failed_ = true;
                }
                break;
            case DiscoveryIO::STOPPING:
                if (this->scan_finished_)
                {
                    // ESPHome also fires scan-end during failed-start cleanup. Only
                    // a confirmed, full active listen window may consume a candidate.
                    if (!this->restart_discovery_)
                    {
                        if (this->scan_started_ && this->scan_ended_at_ - this->scan_started_at_ >= SCAN_BURST_MS)
                            this->finish_discovery_round_();
                        else
                        {
                            ESP_LOGW(TAG, "Discovery scan ended without a complete listen window; key candidate retained");
                            this->discovery_failed_ = true;
                        }
                    }
                    this->restart_discovery_ = false;
                    this->discovery_io_ = DiscoveryIO::REST;
                    this->discovery_io_started_ = now;
                }
                else if (now - this->discovery_io_started_ > 3000)
                {
                    ESP_LOGW(TAG, "Discovery scan did not finish; key candidate retained");
                    this->discovery_failed_ = true;
                }
                break;
            case DiscoveryIO::REST:
                if (now - this->discovery_io_started_ >= SCAN_REST_MS)
                    this->discovery_io_ = DiscoveryIO::SEND;
                break;
            }
        }
#endif
    } // namespace fastcon
} // namespace esphome
