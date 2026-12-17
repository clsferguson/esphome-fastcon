#pragma once

#include <deque>
#include <functional>
#include "esphome/core/defines.h"
#include "esphome/core/preferences.h"
#include "discovery.h"
#ifndef FASTCON_REVISION
#define FASTCON_REVISION "unknown"
#endif
#if defined(USE_FASTCON_DISCOVERY) || defined(USE_ESP32_BLE_TRACKER)
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#endif
#ifdef USE_FASTCON_DISCOVERY
#include "esphome/components/esp32_ble/ble.h"
#endif
#include <initializer_list>
#include <mutex>
#include <vector>
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/components/esp32_ble_server/ble_server.h"
#include <esp_bt.h>
#include <esp_gap_ble_api.h>
#include "esphome/components/light/light_state.h"

namespace esphome
{
    namespace fastcon
    {
        class FastconLight;
#ifdef USE_FASTCON_DISCOVERY
        class FastconMacSensor;
        class FastconKeySensor;
        class FastconPairingSensor;
#endif

        class FastconController : public Component
#if defined(USE_FASTCON_DISCOVERY) || defined(USE_ESP32_BLE_TRACKER)
                                , public esp32_ble_tracker::ESPBTDeviceListener
#endif
        {
        public:
            FastconController() = default;

            void set_preference_key(uint32_t key) { preference_key_ = key; }
            void set_revision(const char *revision) { revision_ = revision; }
            bool apply_mesh_key(const std::string &key);
            // Manual 10,000-key sweep (#78): adopt lights that stay hidden.
            bool start_key_sweep();
            void stop_key_sweep();
            bool key_sweep_active() const { return key_sweep_active_; }
            uint16_t key_sweep_candidate() const { return key_sweep_candidate_; }
            // Continuous-WAKE reclaim (#82): hold WAKE on the air (BRmesh-app /
            // AdysTech model) so a power-cycled bulb reveals its identity frame;
            // adopt the key it advertises, or write a fresh in-space key to a
            // factory bulb. Never invents a key for a bulb that reveals one.
            bool start_reclaim();
            void stop_reclaim();
            bool reclaim_active() const { return reclaim_active_; }
#ifdef USE_FASTCON_DISCOVERY
            const DiscoveryRecord &discovery_record() const { return discovery_; }
            void clear_pairing();
            void pair_next_bulb();
            void select_pairing_candidate(int32_t index);
            void retry_pending();
            void identify_pending(bool confirm_visible);
            bool confirm_manual_bulb(uint8_t light_id);
            bool import_mesh(const std::string &key, const std::vector<uint8_t> &light_ids, bool replace_existing);
            bool identify_light(uint8_t light_id, bool confirm_visible = false, uint8_t brightness = 127);
            const std::string &pairing_state() const { return pairing_state_; }
            uint32_t pairing_elapsed_seconds() const { return pairing_elapsed_seconds_; }
            uint8_t pairing_wakes_scheduled() const { return pairing_wakes_; }
            uint8_t pairing_writes_scheduled() const { return pairing_writes_; }
            uint8_t pairing_attempts() const {
                const auto *selected = pairing_selected();
                return selected ? pairing_attempts_[selected - discovery_.bulbs.data()] : 0;
            }
            bool pairing_active() const { return pairing_active_; }
            size_t pairing_candidate_count() const { return pairing_candidates_.size(); }
            const std::vector<DiscoveredBulb> &pairing_candidates() const { return pairing_candidates_; }
            const DiscoveredBulb *pairing_selected() const {
                if (pairing_target_ < discovery_.count && discovery_.bulbs[pairing_target_].pending())
                    return &discovery_.bulbs[pairing_target_];
                if (pairing_state_ == "pending_retry")
                    for (uint8_t i = 0; i < discovery_.count; i++)
                        if (discovery_.bulbs[i].pending()) return &discovery_.bulbs[i];
                return nullptr;
            }
            void set_pairing_sensor(FastconPairingSensor *sensor) { pairing_sensor_ = sensor; }
            void set_mac_sensor(FastconMacSensor *sensor) { mac_sensor_ = sensor; }
            void set_key_sensor(FastconKeySensor *sensor) { key_sensor_ = sensor; }
#endif
            bool ready() const
            {
                if (adv_state_ == AdvertiseState::RADIO_UNKNOWN)
                    return false;
#ifdef USE_FASTCON_DISCOVERY
                return !pairing_active_ && (tracker_ == nullptr || discovery_.phase == DiscoveryPhase::DONE ||
                       (((discovery_.phase == DiscoveryPhase::FACTORY && discovery_stopped_) ||
                         discovery_.phase == DiscoveryPhase::RETAINED) && discovery_.key_known && !discovery_failed_));
#else
                return true;
#endif
            }
#ifdef USE_FASTCON_DISCOVERY
            void set_discovery(esp32_ble_tracker::ESP32BLETracker *tracker, uint8_t max_lights, uint16_t timeout_s,
                               bool exit_on_state = false)
            {
                tracker_ = tracker;
                max_lights_ = max_lights;
                scan_timeout_ms_ = uint32_t(timeout_s) * 1000;
                discovery_exit_on_state_ = exit_on_state;
            }
            bool parse_device(const esp32_ble_tracker::ESPBTDevice &device) override;
            void on_scan_end() override
            {
                if (!scan_finished_)
                    scan_ended_at_ = millis();
                scan_finished_ = true;
            }
#elif defined(USE_ESP32_BLE_TRACKER)
            bool parse_device(const esp32_ble_tracker::ESPBTDevice &device) override;
#endif
            void setup() override;
            void loop() override;

            // 1 byte (off, or on + brightness) or 6 bytes (on + brightness, then blue, red, green, warm, cold)
            std::vector<uint8_t> get_light_data(const light::LightColorValues &values);
            std::vector<uint8_t> single_control(uint32_t addr, const std::vector<uint8_t> &light_data);

            bool queueCommand(uint32_t light_id_, const std::vector<uint8_t> &data,
                              std::function<void()> on_sent = {}, bool changes_color = true,
                              const std::vector<uint8_t> &member_light_ids = {});

            // Pending colors only invalidate baselines for their own bulbs or
            // overlapping groups, including commands still waiting in the queue.
            bool color_in_flight(const FastconLight *light) const;
            void clear_queue();
            bool is_queue_empty() const
            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                return queue_.empty();
            }
            size_t get_queue_size() const
            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                return queue_.size();
            }
            void set_max_queue_size(size_t size) { max_queue_size_ = size; }
            // How many times each command is broadcast (interleaved across lights)
            void set_repeat_count(uint8_t count) { repeat_count_ = count < 1 ? 1 : count; }
            void set_wake_before_command(bool v) { wake_before_command_ = v; }

            void set_mesh_key(std::array<uint8_t, 4> key) { mesh_key_ = key; configured_key_ = key; has_configured_key_ = true; }
            void set_adv_interval_min(uint16_t val) { adv_interval_min_ = val; }
            void set_adv_interval_max(uint16_t val)
            {
                adv_interval_max_ = val;
                if (adv_interval_max_ < adv_interval_min_)
                {
                    adv_interval_max_ = adv_interval_min_;
                }
            }
            void set_adv_duration(uint16_t val) { adv_duration_ = val; }
            void set_adv_gap(uint16_t val) { adv_gap_ = val; }
            // Advertising TX power. Left at the Bluetooth stack's default unless set.
            void set_tx_power(esp_power_level_t level)
            {
                tx_power_ = level;
                has_tx_power_ = true;
            }

            // Registered with esp32_ble: reports when the Bluetooth controller rejects our advertising
            // data or start/stop asynchronously (the API calls themselves can still return ESP_OK).
            void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param);

            // ---- Group control ----
            // One broadcast that every bulb in the group obeys (group 0 is the app's "All" group).
            // light_data is the same 1- or 6-byte light data as for single control. Commands still
            // queued for member_light_ids are dropped, since the group command supersedes them.
            bool send_group(uint8_t group_id, const std::vector<uint8_t> &light_data,
                            const std::vector<uint8_t> &member_light_ids, std::function<void()> on_sent = {});
            // Start one of the bulbs' built-in effects on a group; the bulbs then run it by themselves.
            // flash jumps between the steps, otherwise they fade. speed is 1-100, higher is faster.
            // steps: up to 9, each a bit set of 0x01 blue, 0x02 red, 0x04 green, 0x08 warm white,
            // 0x10 cold white (0x00 is off). An "on" for the group goes out first, so it also starts from off.
            // Like send_group, commands still queued for member_light_ids are dropped.
            bool send_group_scene(uint8_t group_id, bool flash, uint8_t speed, std::vector<uint8_t> steps,
                                  const std::vector<uint8_t> &member_light_ids = {});
            // Store a group number in one bulb (kept by the bulb; 0 removes it from its group)
            void send_set_group(uint8_t light_id, uint8_t group_id);
            // Every single-bulb light, so group 0 ("All") can mirror its state onto all of them
            void register_light(FastconLight *light) { lights_.push_back(light); }
            const std::vector<FastconLight *> &get_lights() const { return lights_; }
            // Every group light, so fastcon.assign_members can find a group by its light entity
            void register_group(FastconLight *group) { groups_.push_back(group); }
            // Write a group light's number into each of its member bulbs (a one-off setup step)
            void assign_members(light::LightState *group);
            // The same for every group light that has members (group 0 needs no assigning)
            void assign_all_members();

        protected:
#if defined(USE_FASTCON_DISCOVERY) || defined(USE_ESP32_BLE_TRACKER)
            bool parse_state_device_(const esp32_ble_tracker::ESPBTDevice &device);
            bool is_self_device_(const esp32_ble_tracker::ESPBTDevice &device);
#endif
            const char *revision_{FASTCON_REVISION};
            uint32_t preference_key_{0};
            ESPPreferenceObject preference_;
            DiscoveryRecord discovery_{};
            void setup_preferences_();
            bool save_discovery_();
#ifdef USE_FASTCON_DISCOVERY
            bool save_owner_discovery_(const DiscoveryRecord &candidate);
            uint8_t free_bulb_index_() const;
            uint8_t first_pending_index_() const;
            // Deadline is independent of BLE availability; attempts never renew it.
            static constexpr uint32_t PAIRING_DEADLINE_MS = 30000;
            // Wait for other responders before automatically claiming a singleton.
            static constexpr uint32_t PAIRING_SINGLE_GRACE_MS = 5000;
            static constexpr uint8_t PAIRING_MAX_WAKES = 12;
            static constexpr uint8_t PAIRING_MAX_WRITES = 3;
            ESPPreferenceObject pairing_attempts_preference_;
            std::array<uint8_t, 16> pairing_attempts_{};
            std::array<uint8_t, 16> pairing_attempts_durable_{};
            bool save_pairing_attempts_();
            FastconPairingSensor *pairing_sensor_{nullptr};
            std::string pairing_state_{"idle"};
            std::vector<DiscoveredBulb> pairing_candidates_; // session only; at most 16 distinct DIDs
            std::vector<std::array<uint8_t, 6>> pairing_observed_dids_; // bounded diagnostic-only deduplication
            bool pairing_observed_overflow_{false};
            bool pairing_active_{false};
            const char *pairing_operation_{"pair_next"};
            bool pairing_confirmed_{false};
            bool pairing_selection_save_failed_{false}; // never confirm a stale target after a failed save
            bool pairing_auto_attempted_{false};
            uint32_t pairing_first_candidate_at_{0};
            bool pairing_factory_seen_{false};
            uint8_t pairing_target_{255};
            uint8_t pairing_round_{0};
            uint8_t pairing_wakes_{0};
            uint8_t pairing_writes_{0};
            uint32_t pairing_started_{0};
            uint32_t pairing_elapsed_seconds_{0};
            bool import_listening_{false};
            bool import_status_seen_{false};
            bool identify_active_{false};
            uint8_t identify_id_{0};
            uint32_t owner_session_started_{0};
            void expire_owner_session_();
            void log_owner_terminal_(const char *op, const char *reason, uint32_t started, uint8_t target = 255);
            void reset_owner_io_();
            bool begin_pairing_();
            void end_pairing_(const char *state, bool warning);
            void expire_pairing_();
            void report_pairing_(const char *state, bool warning);
            bool parse_pairing_identity_(const std::array<uint8_t, 6> &did, uint64_t mac);
            void send_pairing_round_();
            enum class DiscoveryIO { SEND, DRAIN, SCAN, STOPPING, REST };
            FastconMacSensor *mac_sensor_{nullptr};
            FastconKeySensor *key_sensor_{nullptr};
            esp32_ble_tracker::ESP32BLETracker *tracker_{nullptr};
            DiscoveryIO discovery_io_{DiscoveryIO::SEND};
            uint8_t max_lights_{4};
            uint32_t scan_timeout_ms_{30000};
            uint32_t discovery_started_{0};
            uint32_t discovery_io_started_{0};
            uint32_t discovery_retry_started_{0};
            uint8_t discovery_sequence_{1};
            uint8_t probe_id_{1};
            uint8_t factory_round_{0};
            uint16_t discovery_adv_duration_{50};
            uint8_t pending_index_{0};
            std::array<bool, 16> enumeration_seen_{};
            std::array<uint64_t, 16> enumeration_macs_{};
            std::array<bool, 16> factory_seen_{};
            std::array<bool, 16> probe_next_{}; // alternate per pending identity
            std::array<bool, 16> restored_pending_{};
            std::array<bool, 16> slot_conflict_warned_{};
            std::array<bool, 16> repair_seen_{};
            std::array<uint8_t, 16> repair_attempts_{};
            bool scan_started_{false};
            uint32_t scan_started_at_{0};
            uint32_t scan_ended_at_{0};
            bool scan_finished_{false};
            bool restart_discovery_{false};
            bool mesh_key_confirmed_{false}; // heartbeat evidence, independent of slot allocation
            // Stop partial FACTORY or FAILED for this boot; clean DONE listens, and restore starts false.
            bool discovery_stopped_{false};
            bool discovery_exit_on_state_{false};
            bool discovery_failed_{false};
            bool failure_reported_{false};
            bool discovery_radio_ready_{false};
            void setup_discovery_();
            void discovery_loop_(uint32_t now);
            void send_discovery_round_();
            void finish_discovery_round_();
            void finish_factory_phase_();
            void finish_discovery_();
            void bind_slots_();
            void confirm_bulb_(uint8_t index, uint8_t confirmation = 1);
            uint8_t allocate_light_id_() const;
            uint8_t claimed_count_() const;
            void queue_discovery_(uint32_t target, const std::vector<uint8_t> &data);
#endif
            // One pending command per light, replaced in place for fair fades.
            // Groups/scenes are chronological barriers: replacements cannot pass them.
            struct Command
            {
                uint32_t light_id;
                std::vector<uint8_t> data;
                uint8_t sends_left;
                std::function<void()> on_sent{};
                uint64_t generation{0};
                uint8_t start_rejections{0};
                // Short group-on callbacks update brightness without changing color.
                bool changes_color{true};
                std::vector<uint8_t> member_light_ids{};
            };
            static constexpr uint8_t MAX_START_REJECTIONS = 3;

            void retain_failed_command_(const Command &cmd); // queue_mutex_ held
            void finish_active_command_();
            bool active_raw_done_{false};
            bool active_raw_ok_{false};
            bool active_start_done_{false};
            bool active_start_ok_{false};
            bool config_retry_pending_{false};
            uint32_t config_retry_at_{0};
            static constexpr uint32_t CONFIG_RETRY_MS = 250;
            static constexpr uint32_t RAW_COMPLETION_TIMEOUT_MS = 1000;
            uint64_t next_generation_{0};
            Command active_command_{};
            bool active_command_pending_{false};
            bool active_command_superseded_{false};
            std::function<void()> active_on_sent_;

            std::deque<Command> queue_;
            mutable std::mutex queue_mutex_;
            size_t max_queue_size_{100};
            uint8_t repeat_count_{1};
            bool wake_before_command_{false};
            uint8_t wake_sequence_{1};
            std::vector<FastconLight *> lights_;
            std::vector<FastconLight *> groups_;
            // Queue keys outside the 1-255 light ids, so each group and each bulb's set-group
            // command gets its own "newest wins" slot
            static constexpr uint32_t GROUP_QUEUE_KEY = 0x10000;     // + group id (steady state or effect)
            static constexpr uint32_t SET_GROUP_QUEUE_KEY = 0x20000; // + light id
            static constexpr uint32_t GROUP_ON_QUEUE_KEY = 0x30000;  // + group id (the "on" sent before an effect)
            static constexpr uint32_t DISCOVERY_QUEUE_KEY = 0x40000; // one discovery command at a time

            // Drop anything still queued (including pending repeats) for these bulbs or queue keys
            void drop_queued_(const std::vector<uint8_t> &light_ids, std::initializer_list<uint32_t> keys);

            enum class AdvertiseState
            {
                IDLE,
                ADVERTISING,
                STOPPING,
                RADIO_UNKNOWN, // stop budget exhausted; no new radio work until confirmed idle
                GAP
            };

            AdvertiseState adv_state_{AdvertiseState::IDLE};
            uint32_t state_start_time_{0};
            // Pace rejected requests and watchdog retries; permit late completions before giving up.
            static constexpr uint32_t STOP_RETRY_MS = 250;
            static constexpr uint8_t STOP_MAX_ATTEMPTS = 24;
            uint32_t stop_attempt_at_{0};
            uint8_t stop_attempts_{0};

            // Protocol implementation
            std::vector<uint8_t> generate_command(uint8_t n, uint32_t light_id_, const std::vector<uint8_t> &data, bool forward = true);
            uint8_t command_sequence_{0};
            uint16_t sequence_reservation_end_{0};
            ESPPreferenceObject sequence_preference_{};
            bool sequence_initialized_{false};
            bool sequence_persisted_{false};
            void reserve_sequence_block_();
            bool persist_sequence_reservation_();

            std::array<uint8_t, 4> mesh_key_{};
            std::array<uint8_t, 4> configured_key_{};
            bool has_configured_key_{false};

            // Manual 10,000-key sweep (#78). Runs in both mesh-key modes: each
            // candidate key is probed with an all-bulbs ON command while mesh_key_
            // temporarily holds it, so the existing heartbeat decoders confirm it.
            bool key_sweep_active_{false};
            uint16_t key_sweep_candidate_{0};
            bool key_sweep_wake_sent_{false};
            bool key_sweep_wake_round_{false};
            bool key_sweep_heartbeat_{false};
            bool key_sweep_scanning_{false};
            uint32_t key_sweep_round_at_{0};
            uint8_t key_sweep_sequence_{1};
            std::array<uint8_t, 4> key_sweep_saved_key_{};
            enum class KeySweepPhase
            {
                SEND,
                LISTEN
            };
            KeySweepPhase key_sweep_phase_{KeySweepPhase::SEND};
            static constexpr uint32_t KEY_SWEEP_LISTEN_MS = 300;

            // Continuous-WAKE reclaim (#82). Mirrors the BRmesh app / AdysTech:
            // hold WAKE on the air (time-sliced against short scan windows) so a
            // freshly power-cycled bulb stays in its boot pairing window, catch its
            // identity frame, and adopt the key it advertises in the clear -- or,
            // for a factory bulb, write a fresh in-space key. No fresh key is ever
            // invented for a bulb that already reveals one.
            bool reclaim_active_{false};
            struct ReclaimIdentity
            {
                uint64_t mac{0};
                std::array<uint8_t, 6> did{};
                std::array<uint8_t, 4> key{};
                bool factory{false};
            };
            // Up to four identities can be caught in one reclaim window; every
            // caught bulb is keyed/adopted together (BRmesh-app model).
            std::array<ReclaimIdentity, 4> reclaim_identities_{};
            uint8_t reclaim_count_{0};
            uint32_t reclaim_started_{0};
            enum class ReclaimPhase
            {
                ADV,
                SCAN
            };
            ReclaimPhase reclaim_phase_{ReclaimPhase::ADV};
            uint8_t reclaim_sequence_{1};
            uint32_t reclaim_scan_at_{0};
            bool reclaim_scanning_{false};
            uint16_t reclaim_saved_adv_duration_{0};
            uint32_t reclaim_last_tel_{0};
            static constexpr uint32_t RECLAIM_WINDOW_MS = 30000;
            static constexpr uint32_t RECLAIM_ADV_MS = 800;
            static constexpr uint32_t RECLAIM_SCAN_MS = 400;
            void reclaim_loop_(uint32_t now);
            void reclaim_adopt_();
            void reclaim_write_key_();
            void reclaim_finish_not_found_();
            void reclaim_end_scan_();

            void key_sweep_loop_(uint32_t now);
            void queue_sweep_(uint32_t target, const std::vector<uint8_t> &data);
            void key_sweep_adopt_();
            void key_sweep_finish_not_found_();
            void key_sweep_restore_key_();
            void key_sweep_end_scan_();

            uint16_t adv_interval_min_{0x20};
            uint16_t adv_interval_max_{0x40};
            uint16_t adv_duration_{50};
            uint16_t adv_gap_{10};
            esp_power_level_t tx_power_{ESP_PWR_LVL_P9};
            bool has_tx_power_{false};
            bool tx_power_applied_{false};

            static const uint16_t MANUFACTURER_DATA_ID = 0xfff0;

        private:
            void clear_queue_for_key_change_();
        };

        template <typename... Ts>
        class SetMeshKeyAction : public Action<Ts...>, public Parented<FastconController>
        {
        public:
            TEMPLATABLE_VALUE(std::string, key)
            void play(const Ts &...x) override { this->parent_->apply_mesh_key(this->key_.value(x...)); }
        };

        template <typename... Ts>
        class KeySweepAction : public Action<Ts...>, public Parented<FastconController>
        {
        public:
            void play(const Ts &...) override { this->parent_->start_key_sweep(); }
        };

        template <typename... Ts>
        class PairNextBulbAction : public Action<Ts...>, public Parented<FastconController>
        {
        public:
            void play(const Ts &...) override
            {
#ifdef USE_FASTCON_DISCOVERY
                this->parent_->pair_next_bulb();
#endif
            }
        };

        template <typename... Ts>
        class SelectPairingCandidateAction : public Action<Ts...>, public Parented<FastconController>
        {
        public:
            TEMPLATABLE_VALUE(int32_t, index)
            void play(const Ts &...x) override
            {
#ifdef USE_FASTCON_DISCOVERY
                this->parent_->select_pairing_candidate(this->index_.value(x...));
#endif
            }
        };

        template <typename... Ts>
        class RetryPendingAction : public Action<Ts...>, public Parented<FastconController>
        {
        public:
            void play(const Ts &...) override
            {
#ifdef USE_FASTCON_DISCOVERY
                this->parent_->retry_pending();
#endif
            }
        };


        template <typename... Ts>
        class ImportMeshAction : public Action<Ts...>, public Parented<FastconController>
        {
        public:
            TEMPLATABLE_VALUE(std::string, key)
            void set_light_ids(const std::vector<uint8_t> &ids) { light_ids_ = ids; }
            void set_replace_existing(bool replace) { replace_existing_ = replace; }
            void play(const Ts &...x) override
            {
#ifdef USE_FASTCON_DISCOVERY
                this->parent_->import_mesh(this->key_.value(x...), light_ids_, replace_existing_);
#endif
            }
        protected:
            std::vector<uint8_t> light_ids_{};
            bool replace_existing_{false};
        };

        template <typename... Ts>
        class IdentifyAction : public Action<Ts...>, public Parented<FastconController>
        {
        public:
            TEMPLATABLE_VALUE(uint8_t, light_id)
            void set_confirm_visible(bool confirm) { confirm_visible_ = confirm; }
            void play(const Ts &...x) override
            {
#ifdef USE_FASTCON_DISCOVERY
                this->parent_->identify_light(this->light_id_.value(x...), confirm_visible_);
#endif
            }
        protected:
            bool confirm_visible_{false};
        };

        // fastcon.set_group: write a group number into one bulb (a one-off setup step)
        template <typename... Ts>
        class SetGroupAction : public Action<Ts...>, public Parented<FastconController>
        {
        public:
            TEMPLATABLE_VALUE(uint8_t, light_id)
            TEMPLATABLE_VALUE(uint8_t, group_id)

            void play(const Ts &...x) override
            {
                this->parent_->send_set_group(this->light_id_.value(x...), this->group_id_.value(x...));
            }
        };

        // fastcon.assign_members: write a group light's number into each of its member bulbs
        template <typename... Ts>
        class AssignMembersAction : public Action<Ts...>, public Parented<FastconController>
        {
        public:
            void set_group(light::LightState *group) { group_ = group; }

            void play(const Ts &...x) override
            {
                if (this->group_ == nullptr)
                    this->parent_->assign_all_members();
                else
                    this->parent_->assign_members(this->group_);
            }

        protected:
            light::LightState *group_{nullptr};
        };

    } // namespace fastcon
} // namespace esphome
