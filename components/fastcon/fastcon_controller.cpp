#include <algorithm>
#include <cmath>
#include "esphome/core/component_iterator.h"
#include "esphome/core/log.h"
#include "esphome/components/light/color_mode.h"
#include "fastcon_controller.h"
#include "fastcon_light.h"
#include "protocol.h"
#ifdef USE_FASTCON_DISCOVERY
#include "fastcon_discovery_entity.h"
#endif
#if defined(USE_FASTCON_DISCOVERY) || defined(USE_ESP32_BLE_TRACKER)
#include <esp_bt_device.h>
#endif
#include "esp_system.h"

namespace esphome
{
    namespace fastcon
    {
        static const char *const TAG = "fastcon.controller";

#if defined(USE_FASTCON_DISCOVERY) || defined(USE_ESP32_BLE_TRACKER)
        bool FastconController::is_self_device_(const esp32_ble_tracker::ESPBTDevice &device)
        {
            // ESPHome advertises with the public Bluetooth address. Ignore a
            // looped-back controller advertisement, not a bulb observation.
            const uint8_t *mac = esp_bt_dev_get_address();
            if (mac == nullptr)
                return false;
            uint64_t address = 0;
            for (size_t i = 0; i < 6; i++)
                address = (address << 8) | mac[i];
            return device.address_uint64() == address;
        }

        bool FastconController::parse_state_device_(const esp32_ble_tracker::ESPBTDevice &device)
        {
            if (!this->ready() || this->is_self_device_(device))
                return false;
            bool handled = false;
            for (const auto &manufacturer : device.get_manufacturer_datas())
            {
                if (manufacturer.uuid != esp32_ble_tracker::ESPBTUUID::from_uint16(0xfff0))
                    continue;
                uint8_t id = 0, state = 0;
                if (!decode_heartbeat_state(manufacturer.data, this->mesh_key_, id, state))
                    continue;
                handled = true;
                if (this->key_sweep_active_)
                    this->key_sweep_heartbeat_ = true;
                for (auto *light : this->lights_)
                    if (light->get_light_id() == id)
                        light->adopt_radio_state(state);
            }
            return handled;
        }
#endif
#if defined(USE_ESP32_BLE_TRACKER) && !defined(USE_FASTCON_DISCOVERY)
        bool FastconController::parse_device(const esp32_ble_tracker::ESPBTDevice &device)
        {
            return this->parse_state_device_(device);
        }
#endif

        bool FastconController::queueCommand(uint32_t light_id_, const std::vector<uint8_t> &data,
                                             std::function<void()> on_sent, bool changes_color,
                                             const std::vector<uint8_t> &member_light_ids)
        {
            if (!this->ready())
                return false;
            std::lock_guard<std::mutex> lock(queue_mutex_);

            // Wake-before-command: bulbs only listen to a light command while they
            // are armed by a recent WAKE, so prepend one (mimics the BRmesh app,
            // which advertises WAKE before every control frame). Skipped if a WAKE
            // is already pending so repeated writes don't stack wakes.
            if (this->wake_before_command_ && light_id_ >= 1 && light_id_ <= 255)
            {
                const bool wake_pending = std::any_of(
                    queue_.begin(), queue_.end(),
                    [](const Command &c) { return c.light_id == DISCOVERY_QUEUE_KEY; });
                if (!wake_pending)
                {
                    std::vector<uint8_t> wake = encode_discovery_command(
                        0, this->wake_sequence_, std::vector<uint8_t>(12, 0), DEFAULT_ENCRYPT_KEY, 0xff);
                    if (++this->wake_sequence_ == 255)
                        this->wake_sequence_ = 1;
                    queue_.push_back(
                        Command{DISCOVERY_QUEUE_KEY, wake, repeat_count_, {}, ++next_generation_, 0, false, {}});
                }
            }

            // Independent single-light fades replace in place: moving each update
            // to the tail rebuilds configuration order and starves later lights.
            // Any intervening group/scene is a chronological barrier, even with
            // unknown membership. Never move a newer member write ahead of it.
            uint8_t carried_rejections = 0;
            const auto previous = std::find_if(queue_.begin(), queue_.end(),
                                               [&](const Command &cmd) { return cmd.light_id == light_id_; });
            if (previous != queue_.end() && light_id_ >= 1 && light_id_ <= 255)
            {
                carried_rejections = previous->start_rejections;
                const bool group_after = std::any_of(std::next(previous), queue_.end(), [](const Command &cmd) {
                    return (cmd.light_id >= GROUP_QUEUE_KEY && cmd.light_id < SET_GROUP_QUEUE_KEY) ||
                           (cmd.light_id >= GROUP_ON_QUEUE_KEY && cmd.light_id < DISCOVERY_QUEUE_KEY);
                });
                if (!group_after)
                {
                    *previous = Command{light_id_, data, repeat_count_, std::move(on_sent), ++next_generation_,
                                        carried_rejections, changes_color, member_light_ids};
                    return true;
                }
            }
            // Groups and ordering barriers retain the surviving chronological order.
            queue_.erase(std::remove_if(queue_.begin(), queue_.end(),
                                        [&](const Command &cmd) { return cmd.light_id == light_id_; }),
                         queue_.end());

            if (queue_.size() >= max_queue_size_)
            {
                ESP_LOGW(TAG, "Command queue full (size=%u), dropping command for light %u",
                         (unsigned) queue_.size(), (unsigned) light_id_);
                return false;
            }

            queue_.push_back(Command{light_id_, data, repeat_count_, std::move(on_sent), ++next_generation_,
                                     carried_rejections, changes_color, member_light_ids});
            ESP_LOGV(TAG, "Command queued, queue size: %u", (unsigned) queue_.size());
            return true;
        }

        void FastconController::retain_failed_command_(const Command &cmd)
        {
            // Remove the failed attempt's provisional repeat, but never a newer write.
            queue_.erase(std::remove_if(queue_.begin(), queue_.end(),
                                        [&](const Command &c) { return c.generation == cmd.generation; }),
                         queue_.end());
            // Exact-target supersession is intentional: a newer single does not replace a failed group (both send, group first); a newer group supersedes an in-flight single via active_command_superseded_.
            if (std::any_of(queue_.begin(), queue_.end(),
                            [&](const Command &c) { return c.light_id == cmd.light_id; }))
            {
                ESP_LOGW(TAG, "Dropping failed command for light %u superseded by a newer command", (unsigned) cmd.light_id);
                return;
            }
            if (cmd.start_rejections >= MAX_START_REJECTIONS)
            {
                // Drop rather than reorder: a later group may overlap this command.
                if (cmd.light_id >= GROUP_ON_QUEUE_KEY && cmd.light_id < GROUP_ON_QUEUE_KEY + 0x10000)
                {
                    const uint32_t group_id = cmd.light_id - GROUP_ON_QUEUE_KEY;
                    queue_.erase(std::remove_if(queue_.begin(), queue_.end(),
                                                [&](const Command &c) { return c.light_id == GROUP_QUEUE_KEY + group_id; }),
                                 queue_.end());
                    ESP_LOGW(TAG, "Dropping group %u effect pre-effect and its scene after repeated advertising start rejection",
                             (unsigned) group_id);
                }
                else
                    ESP_LOGW(TAG, "Dropping command for light %u after repeated advertising start rejection", (unsigned) cmd.light_id);
                return;
            }
            if (queue_.size() >= max_queue_size_)
            {
                // Everything queued is newer; drop this failed front command rather than evicting a newer write.
                ESP_LOGW(TAG, "Command queue full (size=%u), dropping failed command for light %u",
                         (unsigned) queue_.size(), (unsigned) cmd.light_id);
                return;
            }
            queue_.push_front(cmd);
        }

        void FastconController::finish_active_command_()
        {
            if (!this->active_command_pending_ || !this->active_raw_done_ || !this->active_start_done_)
                return;
            if (!this->active_raw_ok_ || !this->active_start_ok_)
            {
                // Charge once per failed advertisement, even if both completions fail.
                ++this->active_command_.start_rejections;
                std::lock_guard<std::mutex> lock(queue_mutex_);
                if (!this->active_command_superseded_)
                    this->retain_failed_command_(this->active_command_);
                if (!this->active_raw_ok_)
                {
                    this->config_retry_pending_ = true;
                    this->config_retry_at_ = millis();
                }
                if (!this->active_start_ok_)
                    this->adv_state_ = AdvertiseState::IDLE;
            }
            else
            {
                // Synchronous rejections survive async failures until both completions succeed.
                this->active_command_.start_rejections = 0;
                if (this->active_on_sent_)
                    this->active_on_sent_();
            }
            this->active_on_sent_ = {};
            this->active_command_pending_ = false;
        }

        bool FastconController::color_in_flight(const FastconLight *light) const
        {
            const uint32_t key = light->is_group_ ? GROUP_QUEUE_KEY + light->group_id_ : light->light_id_;
            const auto members = light->is_group_ ? light->get_member_ids_() : std::vector<uint8_t>{};
            const auto contains = [](const std::vector<uint8_t> &ids, uint32_t target) {
                return std::find(ids.begin(), ids.end(), target) != ids.end();
            };
            const auto pending_color = [&](const Command &cmd) {
                if (!cmd.on_sent || !cmd.changes_color)
                    return false;
                if (cmd.light_id == key || cmd.light_id == GROUP_QUEUE_KEY || key == GROUP_QUEUE_KEY)
                    return true;
                if (contains(cmd.member_light_ids, key) || contains(members, cmd.light_id))
                    return true;
                return std::any_of(members.begin(), members.end(), [&](uint8_t member) {
                    return contains(cmd.member_light_ids, member);
                });
            };
            std::lock_guard<std::mutex> lock(queue_mutex_);
            return (this->active_command_pending_ && pending_color(this->active_command_)) ||
                   std::any_of(queue_.begin(), queue_.end(), pending_color);
        }

        void FastconController::clear_queue()
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            queue_.clear();
        }

        void FastconController::clear_queue_for_key_change_()
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            queue_.clear();
            // Keep the pending start until its GAP completion resolves the radio state,
            // but never retry it or run its completion callback for the old mesh.
            active_command_superseded_ = true;
            active_on_sent_ = {};
        }

        void FastconController::reserve_sequence_block_()
        {
            const uint16_t start = this->command_sequence_ == 0 ? 1 : this->command_sequence_;
            this->command_sequence_ = static_cast<uint8_t>(start);
            const uint16_t end = start + 32;
            this->sequence_reservation_end_ = end > 255 ? 256 : end;
            this->sequence_persisted_ = this->persist_sequence_reservation_();
        }

        bool FastconController::persist_sequence_reservation_()
        {
            const uint8_t saved = static_cast<uint8_t>(this->sequence_reservation_end_ == 256
                                                              ? 255
                                                              : this->sequence_reservation_end_ - 1);
            if (this->sequence_preference_.save(&saved) && global_preferences->sync())
                return true;
            ESP_LOGW(TAG, "Could not persist command sequence reservation");
            return false;
        }

        void FastconController::setup()
        {
            ESP_LOGI(TAG, "fastcon: rev=%s", this->revision_);
            ESP_LOGCONFIG(TAG, "Setting up Fastcon BLE Controller...");
#if defined(USE_FASTCON_DISCOVERY) || defined(USE_ESP32_BLE_TRACKER)
            {
                const uint8_t *self_mac = esp_bt_dev_get_address();
                if (self_mac != nullptr)
                    ESP_LOGI(TAG, "Controller BLE address %02x:%02x:%02x:%02x:%02x:%02x",
                             self_mac[0], self_mac[1], self_mac[2], self_mac[3], self_mac[4], self_mac[5]);
            }
#endif
            ESP_LOGCONFIG(TAG, "  Advertisement interval: %d-%d", this->adv_interval_min_, this->adv_interval_max_);
            ESP_LOGCONFIG(TAG, "  Advertisement duration: %dms", this->adv_duration_);
            ESP_LOGCONFIG(TAG, "  Advertisement gap: %dms", this->adv_gap_);
            ESP_LOGCONFIG(TAG, "  Sends per command: %d", this->repeat_count_);
            if (this->has_tx_power_)
            {
                ESP_LOGCONFIG(TAG, "  TX power level: %d", (int) this->tx_power_);
            }
            else
            {
                ESP_LOGCONFIG(TAG, "  TX power: Bluetooth stack default (level %d)",
                              (int) esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_ADV));
            }
            this->sequence_preference_ = global_preferences->make_preference<uint8_t>(0x53455131, true);
            uint8_t saved_sequence = 0;
            if (this->sequence_preference_.load(&saved_sequence) && saved_sequence > 0 && saved_sequence < 255)
            {
                this->command_sequence_ = static_cast<uint8_t>(saved_sequence + 1);
                this->reserve_sequence_block_();
            }
            else
                this->reserve_sequence_block_();
            this->sequence_initialized_ = true;
            if (this->preference_key_ != 0)
                this->setup_preferences_();
#ifdef USE_FASTCON_DISCOVERY
            if (this->tracker_ != nullptr)
                this->setup_discovery_();
#endif
        }

        void FastconController::gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
        {
            switch (event)
            {
            case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
                if (param->adv_data_raw_cmpl.status != ESP_BT_STATUS_SUCCESS)
                {
#ifdef USE_FASTCON_DISCOVERY
                    if (this->tracker_ != nullptr && !this->ready())
                        this->discovery_failed_ = true;
#endif
                    ESP_LOGW(TAG, "Bluetooth controller rejected the advertising data (status %d)",
                             (int) param->adv_data_raw_cmpl.status);
                }
                // GAP raw completions carry no attempt identifier. After a timeout,
                // an older success can arrive before this attempt's failure. Keep
                // accepting raw results until finalization, rather than latching
                // the first event and hiding the current attempt's rejection.
                if (this->active_command_pending_)
                {
                    this->active_raw_done_ = true;
                    this->active_raw_ok_ = param->adv_data_raw_cmpl.status == ESP_BT_STATUS_SUCCESS;
                    this->finish_active_command_();
                }
                break;
            case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
                if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS)
                {
#ifdef USE_FASTCON_DISCOVERY
                    if (this->tracker_ != nullptr && !this->ready())
                        this->discovery_failed_ = true;
#endif
                    ESP_LOGW(TAG, "Bluetooth controller failed to start advertising (status %d)",
                             (int) param->adv_start_cmpl.status);
                }
                else
                    ESP_LOGV(TAG, "Bluetooth controller confirmed advertising started");
                if (this->active_command_pending_)
                {
                    this->active_start_done_ = true;
                    this->active_start_ok_ = param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS;
                    this->finish_active_command_();
                }
                break;
            case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
                if (this->adv_state_ != AdvertiseState::STOPPING &&
                    this->adv_state_ != AdvertiseState::RADIO_UNKNOWN)
                    break;
                if (param->adv_stop_cmpl.status != ESP_BT_STATUS_SUCCESS)
                {
#ifdef USE_FASTCON_DISCOVERY
                    if (this->tracker_ != nullptr && !this->ready())
                        this->discovery_failed_ = true;
#endif
                    ESP_LOGW(TAG, "Bluetooth controller failed to stop advertising (status %d)",
                             (int) param->adv_stop_cmpl.status);
                    this->stop_attempt_at_ = millis();
                }
                else
                {
                    this->stop_attempts_ = 0;
                    if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
                    {
                        ESP_LOGW(TAG, "Late advertising stop confirmed; accepting new commands again");
                        this->status_clear_warning();
                    }
                    this->adv_state_ = AdvertiseState::GAP;
                    this->state_start_time_ = millis();
                }
                break;
#ifdef USE_FASTCON_DISCOVERY
            case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
                if (this->tracker_ != nullptr && (this->key_sweep_active_ || this->reclaim_active_ ||
                                                 this->discovery_io_ == DiscoveryIO::SCAN))
                {
                    if (param->scan_start_cmpl.status == ESP_BT_STATUS_SUCCESS)
                    {
                        this->scan_started_ = true;
                        this->scan_started_at_ = millis();
                    }
                    else
                    {
                        if (this->discovery_.phase == DiscoveryPhase::DONE || this->discovery_.phase == DiscoveryPhase::RETAINED)
                            ESP_LOGW(TAG, "Steady-state telemetry scan start failed (status %d); retrying next cycle",
                                     (int) param->scan_start_cmpl.status);
                        else
                        {
                            ESP_LOGW(TAG, "Discovery scan start failed (status %d); candidate retained without a listen window",
                                     (int) param->scan_start_cmpl.status);
                            this->discovery_failed_ = true;
                        }
                    }
                }
                break;
            case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT:
                if (this->tracker_ != nullptr &&
                    (this->discovery_io_ == DiscoveryIO::SCAN || this->discovery_io_ == DiscoveryIO::STOPPING) &&
                    param->scan_stop_cmpl.status != ESP_BT_STATUS_SUCCESS)
                {
                    if (this->discovery_.phase == DiscoveryPhase::DONE || this->discovery_.phase == DiscoveryPhase::RETAINED)
                        ESP_LOGW(TAG, "Steady-state telemetry scan stop failed (status %d); retrying next cycle",
                                 (int) param->scan_stop_cmpl.status);
                    else
                    {
                        ESP_LOGW(TAG, "Discovery scan stop failed (status %d); candidate retained",
                                 (int) param->scan_stop_cmpl.status);
                        this->discovery_failed_ = true;
                    }
                }
                break;
#endif
            default:
                break;
            }
        }

        void FastconController::loop()
        {
#ifdef USE_FASTCON_DISCOVERY
            this->expire_owner_session_();
            // Session lifetime includes disabled BLE and the unknown-radio interlock.
            // Ending only drops queued work; it never starts/stops the radio here.
            if (this->pairing_active_ && this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
                this->end_pairing_("radio_unknown", true);
            if (this->pairing_active_ && millis() - this->pairing_started_ >= PAIRING_DEADLINE_MS)
                this->expire_pairing_();
#endif
            // Do not let discovery scans, key changes or queue writes bypass an
            // unknown advertiser. A late successful stop callback (or reboot) is
            // required to confirm idle; there is no safe local assumption of it.
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
                return;
            const uint32_t now = millis();
            if (this->key_sweep_active_)
                this->key_sweep_loop_(now);
            if (this->reclaim_active_)
                this->reclaim_loop_(now);
            // A synchronous start rejection leaves no advertising to stop. Bound
            // its raw-set wait here, even while discovery is using the scanner.
            if (this->adv_state_ == AdvertiseState::IDLE && this->active_command_pending_ &&
                this->active_start_done_ && !this->active_start_ok_ && !this->active_raw_done_ &&
                now - this->state_start_time_ >= RAW_COMPLETION_TIMEOUT_MS)
            {
                ESP_LOGW(TAG, "Raw advertising data completion missing after rejected start; retrying command");
                this->active_raw_done_ = true;
                this->active_raw_ok_ = false;
                // Finalization charges the rejected advertisement once under the shared cap.
                this->finish_active_command_();
            }
#ifdef USE_FASTCON_DISCOVERY
            if (this->tracker_ != nullptr && !this->key_sweep_active_ && !this->reclaim_active_)
            {
                if (esp32_ble::global_ble == nullptr || !esp32_ble::global_ble->is_active())
                    return;
                this->discovery_loop_(now);
                if (this->discovery_io_ == DiscoveryIO::SCAN || this->discovery_io_ == DiscoveryIO::STOPPING)
                    return;
            }
#endif

            switch (adv_state_)
            {
            case AdvertiseState::IDLE:
            {
                if (this->active_command_pending_ ||
                    (this->config_retry_pending_ && now - this->config_retry_at_ < CONFIG_RETRY_MS))
                    return;
                this->config_retry_pending_ = false;
                std::unique_lock<std::mutex> lock(queue_mutex_);
                if (queue_.empty())
                    return;

                Command cmd = queue_.front();
                queue_.pop_front();

                // Send each command repeat_count_ times, round-robin with the other
                // lights, so a bulb that misses one broadcast catches the next. A repeat is only
                // re-queued if no newer command for the same light has arrived meanwhile.
                if (cmd.sends_left > 1)
                {
                    bool newer_waiting = std::any_of(queue_.begin(), queue_.end(),
                                                     [&](const Command &c)
                                                     { return c.light_id == cmd.light_id; });
                    if (!newer_waiting)
                    {
                        Command again = cmd;
                        again.sends_left--;
                        again.start_rejections = 0;
                        queue_.push_back(again);
                    }
                }

                esp_ble_adv_params_t adv_params = {
                    .adv_int_min = adv_interval_min_,
                    .adv_int_max = adv_interval_max_,
                    .adv_type = ADV_TYPE_IND,
                    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
                    .peer_addr = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
                    .peer_addr_type = BLE_ADDR_TYPE_PUBLIC,
                    .channel_map = ADV_CHNL_ALL,
                    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
                };

                // Applied on first use rather than in setup(), so the Bluetooth stack is certainly up
                if (this->has_tx_power_ && !this->tx_power_applied_)
                {
                    esp_err_t power_err = esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, this->tx_power_);
                    if (power_err != ESP_OK)
                    {
                        ESP_LOGW(TAG, "Setting advertising TX power failed: %s", esp_err_to_name(power_err));
                    }
                    else
                    {
                        ESP_LOGD(TAG, "Advertising TX power set (level %d)", (int) this->tx_power_);
                    }
                    this->tx_power_applied_ = true;
                }

                uint8_t adv_data_raw[31] = {0};
                uint8_t adv_data_len = 0;

                // Add flags
                adv_data_raw[adv_data_len++] = 2;
                adv_data_raw[adv_data_len++] = ESP_BLE_AD_TYPE_FLAG;
                adv_data_raw[adv_data_len++] = 0x1A;

                // Add manufacturer data
#ifdef USE_FASTCON_DISCOVERY
                // Auto controllers emit complete ADs for discovery AND steady-state control.
                // Preserve legacy payload+2 framing: hardware tolerates it and existing
                // explicit-key installations depend on their historical wire behavior.
                adv_data_raw[adv_data_len++] = cmd.data.size() + (this->tracker_ != nullptr ? 3 : 2);
#else
                adv_data_raw[adv_data_len++] = cmd.data.size() + 2;
#endif
                adv_data_raw[adv_data_len++] = ESP_BLE_AD_MANUFACTURER_SPECIFIC_TYPE;
                adv_data_raw[adv_data_len++] = MANUFACTURER_DATA_ID & 0xFF;
                adv_data_raw[adv_data_len++] = (MANUFACTURER_DATA_ID >> 8) & 0xFF;

                memcpy(&adv_data_raw[adv_data_len], cmd.data.data(), cmd.data.size());
                adv_data_len += cmd.data.size();

                this->active_command_ = cmd;
                this->active_command_pending_ = true;
                this->active_command_superseded_ = false;
                this->active_on_sent_ = cmd.on_sent;
                this->active_raw_done_ = false;
                this->active_raw_ok_ = false;
                this->active_start_done_ = false;
                this->active_start_ok_ = false;
                esp_err_t err = esp_ble_gap_config_adv_data_raw(adv_data_raw, adv_data_len);
                if (err != ESP_OK)
                {
#ifdef USE_FASTCON_DISCOVERY
                    if (this->tracker_ != nullptr && !this->ready())
                        this->discovery_failed_ = true;
#endif
                    ESP_LOGW(TAG, "Error setting raw advertisement data (err=%d): %s", err, esp_err_to_name(err));
                    this->active_command_pending_ = false;
                    this->active_on_sent_ = {};
                    cmd.start_rejections++;
                    this->retain_failed_command_(cmd);
                    this->config_retry_pending_ = true;
                    this->config_retry_at_ = now;
                    return;
                }

                adv_state_ = AdvertiseState::ADVERTISING;
                state_start_time_ = now;
                err = esp_ble_gap_start_advertising(&adv_params);
                if (err != ESP_OK)
                {
#ifdef USE_FASTCON_DISCOVERY
                    if (this->tracker_ != nullptr && !this->ready())
                        this->discovery_failed_ = true;
#endif
                    this->config_retry_pending_ = true;
                    this->config_retry_at_ = now;
                    this->active_start_done_ = true;
                    this->active_start_ok_ = false;
                    this->adv_state_ = AdvertiseState::IDLE;
                    ESP_LOGW(TAG, "Error starting advertisement (err=%d): %s", err, esp_err_to_name(err));
                    lock.unlock();
                    this->finish_active_command_();
                    return;
                }

                ESP_LOGV(TAG, "Started advertising for light %u (%d sends left)", (unsigned) cmd.light_id, cmd.sends_left - 1);
                break;
            }

            case AdvertiseState::ADVERTISING:
            {
                uint16_t duration = this->adv_duration_;
#ifdef USE_FASTCON_DISCOVERY
                if (this->tracker_ != nullptr && !this->ready())
                    duration = this->discovery_adv_duration_;
#endif
                if (now - state_start_time_ >= duration)
                {
                    stop_attempt_at_ = now;
                    // Immediate API errors consume the same watchdog budget as
                    // accepted requests with failed or missing completions.
                    adv_state_ = AdvertiseState::STOPPING;
                    stop_attempts_ = 1;
                    const esp_err_t err = esp_ble_gap_stop_advertising();
                    if (err != ESP_OK)
                    {
#ifdef USE_FASTCON_DISCOVERY
                        if (this->tracker_ != nullptr && !this->ready())
                            this->discovery_failed_ = true;
#endif
                        ESP_LOGW(TAG, "Error stopping advertisement (err=%d): %s", err, esp_err_to_name(err));
                        break;
                    }
                }
                break;
            }

            case AdvertiseState::STOPPING:
            {
                if (now - stop_attempt_at_ < STOP_RETRY_MS)
                    break;
                if (stop_attempts_ >= STOP_MAX_ATTEMPTS)
                {
#ifdef USE_FASTCON_DISCOVERY
                    if (this->tracker_ != nullptr && !this->ready())
                        this->discovery_failed_ = true;
#endif
                    ESP_LOGW(TAG, "Advertising stop unconfirmed after %u attempts; radio state unknown. "
                                  "Dropping queued commands and suspending radio work until stop confirmation or reboot",
                             (unsigned) stop_attempts_);
                    this->status_set_warning("Advertising stop unconfirmed; reboot if no late confirmation");
                    std::lock_guard<std::mutex> lock(queue_mutex_);
                    queue_.clear();
                    active_command_pending_ = false;
                    active_command_superseded_ = true;
                    active_on_sent_ = {};
                    adv_state_ = AdvertiseState::RADIO_UNKNOWN;
                    break;
                }
                stop_attempt_at_ = now;
                ++stop_attempts_;
                const esp_err_t err = esp_ble_gap_stop_advertising();
                if (err != ESP_OK)
                {
#ifdef USE_FASTCON_DISCOVERY
                    if (this->tracker_ != nullptr && !this->ready())
                        this->discovery_failed_ = true;
#endif
                    ESP_LOGW(TAG, "Error stopping advertisement (err=%d): %s", err, esp_err_to_name(err));
                }
                break;
            }

            case AdvertiseState::RADIO_UNKNOWN:
                break; // Interlocked before discovery_loop_ above.

            case AdvertiseState::GAP:
            {
                if (now - state_start_time_ >= adv_gap_)
                {
                    adv_state_ = AdvertiseState::IDLE;
                    ESP_LOGV(TAG, "Gap period complete");
                }
                break;
            }
            }
        }

        std::vector<uint8_t> FastconController::get_light_data(const light::LightColorValues &values)
        {
            std::vector<uint8_t> light_data = {
                0, // 0 - On/Off Bit + 7-bit Brightness
                0, // 1 - Blue byte
                0, // 2 - Red byte
                0, // 3 - Green byte
                0, // 4 - Warm byte
                0  // 5 - Cold byte
            };

            bool is_on = values.is_on();
            if (!is_on)
            {
                return std::vector<uint8_t>({0x00});
            }

            // At least 1, so "on" never goes out as brightness 0
            const int brightness = std::clamp(static_cast<int>(std::lround(values.get_brightness() * 127.0f)), 1, 127);
            const uint8_t on_brightness = 0x80 | static_cast<uint8_t>(brightness);
            light_data[0] = on_brightness;

            auto color_mode = values.get_color_mode();
            auto has = [&](light::ColorCapability cap)
            { return (static_cast<uint8_t>(color_mode) & static_cast<uint8_t>(cap)) != 0; };
            const bool has_rgb = has(light::ColorCapability::RGB);
            const bool has_cold_warm = has(light::ColorCapability::COLD_WARM_WHITE);
            const bool has_temp = has(light::ColorCapability::COLOR_TEMPERATURE);
            const bool has_white = has(light::ColorCapability::WHITE);

            if (!has_rgb && !has_cold_warm && !has_temp)
            {
                if (has_white)
                {
                    // White mode switches the bulb to its white LEDs. This is the
                    // payload noted in the original TODO, captured from the app (ff0000007f7f), at the requested brightness.
                    // (Sending only the brightness byte, without the "on" bit, would leave the bulb off.)
                    light_data[4] = 0x7f;
                    light_data[5] = 0x7f;
                    return light_data;
                }
                // No color chosen yet (e.g. a plain "turn on" after the controller
                // restarted). Send the short "on + brightness" command so the bulb keeps its own
                // last color. Sending every color channel as 0 here would light the bulb "black".
                return std::vector<uint8_t>({0x80});
            }

            if (has_rgb)
            {
                const float color_brightness = values.get_color_brightness();
                light_data[1] = static_cast<uint8_t>(values.get_blue() * color_brightness * 255.0f);
                light_data[2] = static_cast<uint8_t>(values.get_red() * color_brightness * 255.0f);
                light_data[3] = static_cast<uint8_t>(values.get_green() * color_brightness * 255.0f);
            }

            if (has_cold_warm)
            {
                light_data[4] = static_cast<uint8_t>(values.get_warm_white() * 255.0f);
                light_data[5] = static_cast<uint8_t>(values.get_cold_white() * 255.0f);
            }

            if (has_temp)
            {
                float temperature = values.get_color_temperature();
                if (temperature < 153)
                {
                    light_data[4] = 0xff;
                    light_data[5] = 0x00;
                }
                else if (temperature > 500)
                {
                    light_data[4] = 0x00;
                    light_data[5] = 0xff;
                }
                else
                {
                    // Linear interpolation between (153, 0xff) and (500, 0x00)
                    light_data[4] = (uint8_t)(((500 - temperature) * 255.0f + (temperature - 153) * 0x00) / (500 - 153));
                    light_data[5] = (uint8_t)(((temperature - 153) * 255.0f + (500 - temperature) * 0x00) / (500 - 153));
                }
            }

            return light_data;
        }

        std::vector<uint8_t> FastconController::single_control(uint32_t light_id_, const std::vector<uint8_t> &light_data)
        {
            std::vector<uint8_t> result_data(12);

            result_data[0] = 2 | (((0xfffffff & (light_data.size() + 1)) << 4));
            result_data[1] = light_id_;
            std::copy(light_data.begin(), light_data.end(), result_data.begin() + 2);

            // Verbose only; the string must stay alive while it's logged
            ESP_LOGV(TAG, "Inner Payload (%u bytes): %s", (unsigned) result_data.size(), vector_to_hex_string(result_data).c_str());

            return this->generate_command(5, light_id_, result_data, true);
        }

        std::vector<uint8_t> FastconController::generate_command(uint8_t n, uint32_t light_id_, const std::vector<uint8_t> &data, bool forward)
        {
            if (!this->sequence_initialized_)
            {
                this->sequence_preference_ = global_preferences->make_preference<uint8_t>(0x53455131, true);
                uint8_t saved = 0;
                if (this->sequence_preference_.load(&saved) && saved > 0 && saved < 255)
                    this->command_sequence_ = static_cast<uint8_t>(saved + 1);
                this->reserve_sequence_block_();
                this->sequence_initialized_ = true;
            }
            if (this->command_sequence_ == 0 || this->command_sequence_ >= this->sequence_reservation_end_)
                this->reserve_sequence_block_();
            if (!this->sequence_persisted_)
                this->sequence_persisted_ = this->persist_sequence_reservation_();
            const uint8_t current_sequence = this->command_sequence_++;

            // Create command body with header
            std::vector<uint8_t> body(data.size() + 4);
            uint8_t i2 = (light_id_ / 256);

            // Construct header
            body[0] = (i2 & 0b1111) | ((n & 0b111) << 4) | (forward ? 0x80 : 0);
            body[1] = current_sequence; // Use the reserved sequence number

            body[2] = this->mesh_key_[3]; // Safe key

            // Copy data
            std::copy(data.begin(), data.end(), body.begin() + 4);

            // Calculate checksum
            uint8_t checksum = 0;
            for (size_t i = 0; i < body.size(); i++)
            {
                if (i != 3)
                {
                    checksum = checksum + body[i];
                }
            }
            body[3] = checksum;

            // Encrypt header and data
            for (size_t i = 0; i < 4; i++)
            {
                body[i] = DEFAULT_ENCRYPT_KEY[i & 3] ^ body[i];
            }

            for (size_t i = 0; i < data.size(); i++)
            {
                body[4 + i] = this->mesh_key_[i & 3] ^ body[4 + i];
            }

            // Prepare the final payload with RF protocol formatting
            std::vector<uint8_t> addr = {DEFAULT_BLE_FASTCON_ADDRESS.begin(), DEFAULT_BLE_FASTCON_ADDRESS.end()};
            return prepare_payload(addr, body);
        }

        void FastconController::drop_queued_(const std::vector<uint8_t> &light_ids, std::initializer_list<uint32_t> keys)
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            if (active_command_pending_ &&
                (std::find(keys.begin(), keys.end(), active_command_.light_id) != keys.end() ||
                 std::find(light_ids.begin(), light_ids.end(), active_command_.light_id) != light_ids.end()))
                active_command_superseded_ = true;
            queue_.erase(std::remove_if(queue_.begin(), queue_.end(),
                                        [&](const Command &c)
                                        {
                                            return std::find(keys.begin(), keys.end(), c.light_id) != keys.end() ||
                                                   std::find(light_ids.begin(), light_ids.end(), c.light_id) != light_ids.end();
                                        }),
                         queue_.end());
        }

        // ---- Group control and built-in effects, decoded from the BRmesh app's Broadlink library
        // (package_broadcast_control, package_groupId_scene_control, package_device_groupId). All use
        // command type 5 and the same packet format as single control; only the inner payload differs.

        bool FastconController::send_group(uint8_t group_id, const std::vector<uint8_t> &light_data,
                                           const std::vector<uint8_t> &member_light_ids, std::function<void()> on_sent)
        {
            // inner: ((len+3)<<4)|3, device type 0xA82A (lights, little-endian), group id, light data
            std::vector<uint8_t> inner(12, 0);
            inner[0] = static_cast<uint8_t>(((light_data.size() + 3) << 4) | 3);
            inner[1] = 0x2A;
            inner[2] = 0xA8;
            inner[3] = group_id;
            std::copy(light_data.begin(), light_data.end(), inner.begin() + 4);
            ESP_LOGD(TAG, "Group %u: %s", group_id, vector_to_hex_string(light_data).c_str());

            // The group command supersedes anything still queued for its members (including pending
            // repeats), so an older single-bulb command can't go out after it and undo it. Likewise a
            // pending "on" from starting an effect on this group, which would follow this command.
            drop_queued_(member_light_ids, {GROUP_ON_QUEUE_KEY + group_id});
            return queueCommand(GROUP_QUEUE_KEY + group_id, generate_command(5, 0, inner, true),
                                std::move(on_sent), light_data.size() == 6, member_light_ids);
        }

        bool FastconController::send_group_scene(uint8_t group_id, bool flash, uint8_t speed, std::vector<uint8_t> steps,
                                                 const std::vector<uint8_t> &member_light_ids)
        {
            if (steps.empty() || !this->ready())
                return false;
            if (steps.size() > 9)
                steps.resize(9);
            const int s = std::clamp(static_cast<int>(speed), 1, 100);
            // Speed in jiffies (1/64 s). The app's flash speed is 200 - 2*(slider-1); fade uses the
            // slider value directly, inverted here so higher is faster for both.
            const uint8_t jiffies = static_cast<uint8_t>(flash ? 200 - 2 * (s - 1) : 101 - s);
            // Mode bit, plus the "grayscale" bit the app always sets, on the first step
            steps[0] |= (flash ? 0x80 : 0x00) | 0x40;

            // inner: ((k+2)<<4)|0x0C, group id, speed, then the k steps
            std::vector<uint8_t> inner(12, 0);
            inner[0] = static_cast<uint8_t>(((steps.size() + 2) << 4) | 0x0C);
            inner[1] = group_id;
            inner[2] = jiffies;
            std::copy(steps.begin(), steps.end(), inner.begin() + 3);
            ESP_LOGD(TAG, "Group %u effect: %s, %u steps, %u jiffies: %s", group_id, flash ? "flash" : "fade",
                     (unsigned) steps.size(), jiffies, vector_to_hex_string(inner).c_str());

            // Make sure the bulbs are on first: a group command with 1 byte of light data, on at full
            // brightness, which keeps their color.
            std::vector<uint8_t> on(12, 0);
            on[0] = 0x43; // ((1+3)<<4)|3
            on[1] = 0x2A;
            on[2] = 0xA8;
            on[3] = group_id;
            on[4] = 0x80;

            // Clear this group's slots before queueing, so the "on" always goes out ahead of the effect
            // (a pending steady command would otherwise be replaced in place, ahead of a newly queued
            // "on"). With round-robin repeats the effect is still the last thing sent.
            auto on_data = generate_command(5, 0, on, true);
            auto scene_data = generate_command(5, 0, inner, true);
            std::lock_guard<std::mutex> lock(queue_mutex_);
            const auto superseded = [&](const Command &c) {
                return c.light_id == GROUP_QUEUE_KEY + group_id || c.light_id == GROUP_ON_QUEUE_KEY + group_id ||
                       std::find(member_light_ids.begin(), member_light_ids.end(), c.light_id) != member_light_ids.end();
            };
            const auto retained = queue_.size() - std::count_if(queue_.begin(), queue_.end(), superseded);
            if (max_queue_size_ < 2 || retained > max_queue_size_ - 2)
            {
                ESP_LOGW(TAG, "Command queue full, dropping group %u effect", group_id);
                return false;
            }
            if (active_command_pending_ && superseded(active_command_))
                active_command_superseded_ = true;
            queue_.erase(std::remove_if(queue_.begin(), queue_.end(), superseded), queue_.end());
            queue_.push_back(Command{GROUP_ON_QUEUE_KEY + group_id, std::move(on_data), repeat_count_, {}, ++next_generation_});
            queue_.push_back(Command{GROUP_QUEUE_KEY + group_id, std::move(scene_data), repeat_count_, {}, ++next_generation_});
            return true;
        }

        void FastconController::send_set_group(uint8_t light_id, uint8_t group_id)
        {
            // inner: 0x21, bulb address, group id. Sent without the forward bit, as the app does.
            std::vector<uint8_t> inner(12, 0);
            inner[0] = 0x21;
            inner[1] = light_id;
            inner[2] = group_id;
            ESP_LOGI(TAG, "Writing group %u into light %u", group_id, light_id);
            queueCommand(SET_GROUP_QUEUE_KEY + light_id, generate_command(5, light_id, inner, false));
        }

        void FastconController::assign_members(light::LightState *group)
        {
            for (auto *candidate : this->groups_)
            {
                if (candidate->get_state() == group)
                {
                    candidate->assign_members();
                    return;
                }
            }
            ESP_LOGE(TAG, "assign_members: '%s' is not a fastcon group light", group->get_name().c_str());
        }

        void FastconController::assign_all_members()
        {
            size_t assigned = 0;
            for (auto *group : this->groups_)
            {
                if (group->has_assignable_members())
                {
                    group->assign_members();
                    assigned++;
                }
            }
            if (assigned == 0)
            {
                ESP_LOGW(TAG, "assign_members: no group lights with members to assign");
            }
        }

        // ---- Manual 10,000-key sweep (#78) ----
        // Recovers paired lights that no longer advertise a factory identity. Each
        // candidate app key is held in mesh_key_ so the normal heartbeat decoders
        // confirm it; an all-bulbs ON probe (plus a group-0 WAKE every fourth key)
        // wakes any matching bulb. Progress checkpoints every 50 keys.
        bool FastconController::start_key_sweep()
        {
            if (this->key_sweep_active_)
                return true;
#ifdef USE_FASTCON_DISCOVERY
            if (this->pairing_active_ || this->identify_active_ || this->import_listening_)
            {
                ESP_LOGW(TAG, "Key sweep busy: finish pairing, identify, or import first");
                return false;
            }
#endif
            this->key_sweep_saved_key_ = this->mesh_key_;
            // Resume from the persisted checkpoint; a completed or exhausted run restarts at 0.
            // TEST BRANCH: fixed 51-key window centered on the known key (9238).
            this->key_sweep_candidate_ = 9213;
            this->key_sweep_wake_sent_ = false;
            this->key_sweep_wake_round_ = false;
            this->key_sweep_heartbeat_ = false;
            this->key_sweep_sequence_ = 1;
            this->key_sweep_phase_ = KeySweepPhase::SEND;
            this->key_sweep_active_ = true;
            ESP_LOGI(TAG, "Key sweep started: one all-bulbs ON probe per key, progress %u/10000",
                     (unsigned) this->key_sweep_candidate_);
#ifdef USE_FASTCON_DISCOVERY
            this->pairing_state_ = "Key sweep: scanning";
#endif
            return true;
        }

        void FastconController::stop_key_sweep()
        {
            if (!this->key_sweep_active_)
                return;
            this->key_sweep_end_scan_();
            this->key_sweep_restore_key_();
            this->key_sweep_active_ = false;
            this->clear_queue_for_key_change_();
            ESP_LOGI(TAG, "Key sweep stopped at candidate %u", (unsigned) this->key_sweep_candidate_);
        }

        void FastconController::queue_sweep_(uint32_t target, const std::vector<uint8_t> &data)
        {
            // One advertisement per round, independent of repeat_count; no ready() gate
            // so the sweep also drives explicit-key controllers.
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
                return;
            std::lock_guard<std::mutex> lock(this->queue_mutex_);
            this->queue_.push_back(Command{target, data, 1, {}, ++this->next_generation_});
        }

        void FastconController::key_sweep_loop_(uint32_t now)
        {
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
                return;
            switch (this->key_sweep_phase_)
            {
            case KeySweepPhase::SEND:
            {
                if (this->adv_state_ != AdvertiseState::IDLE || !this->is_queue_empty())
                    return;
                this->key_sweep_heartbeat_ = false;
                // Hold the candidate key so the heartbeat decoders confirm a match.
                this->mesh_key_ = app_mesh_key(this->key_sweep_candidate_);
                this->key_sweep_wake_round_ =
                    (this->key_sweep_candidate_ % 4 == 0) && !this->key_sweep_wake_sent_;
                if (this->key_sweep_wake_round_)
                {
                    this->key_sweep_wake_sent_ = true;
                    this->queue_sweep_(DISCOVERY_QUEUE_KEY,
                        encode_discovery_command(0, this->key_sweep_sequence_,
                                                std::vector<uint8_t>(12, 0), DEFAULT_ENCRYPT_KEY, 0xff));
                }
                else
                {
                    const auto key = app_mesh_key(this->key_sweep_candidate_);
                    this->queue_sweep_(DISCOVERY_QUEUE_KEY,
                        encode_discovery_command(5, this->key_sweep_sequence_,
                                                std::vector<uint8_t>({0x43, 0x2a, 0xa8, 0, 0xff}), key, key[3]));
                }
                if (++this->key_sweep_sequence_ == 255)
                    this->key_sweep_sequence_ = 1;
                this->key_sweep_phase_ = KeySweepPhase::LISTEN;
                this->key_sweep_round_at_ = now;
                break;
            }
            case KeySweepPhase::LISTEN:
            {
                if (this->key_sweep_heartbeat_)
                {
                    this->key_sweep_adopt_();
                    return;
                }
                // Advance only once the probe has finished broadcasting.
                if (this->adv_state_ != AdvertiseState::IDLE || !this->is_queue_empty())
                    return;
#ifdef USE_FASTCON_DISCOVERY
                // discovery_loop_ is parked while the sweep runs and is the only
                // other driver of the scanner, so the sweep must open its own
                // listen window or heartbeats are never received.
                if (this->tracker_ != nullptr)
                {
                    if (!this->key_sweep_scanning_)
                    {
                        if (this->scan_started_)
                        {
                            // This candidate's scan was already started. Wait for
                            // scan-end completion; once finished, fall through to
                            // the acceptance check below instead of restarting it.
                            if (!this->scan_finished_)
                                return;
                        }
                        else
                        {
                            this->key_sweep_round_at_ = now;
                            this->scan_finished_ = false;
                            this->scan_started_ = false;
                            this->tracker_->start_scan();
                            this->key_sweep_scanning_ = true;
                            return;
                        }
                    }
                    else if (!this->scan_started_ && now - this->key_sweep_round_at_ >= 3000)
                    {
                        this->tracker_->stop_scan();
                        this->key_sweep_scanning_ = false;
                        this->key_sweep_phase_ = KeySweepPhase::SEND;
                        return;
                    }
                    else if (this->scan_finished_ ||
                             (this->scan_started_ && now - this->scan_started_at_ >= KEY_SWEEP_LISTEN_MS))
                    {
                        this->tracker_->stop_scan();
                        this->key_sweep_scanning_ = false;
                    }
                    if (this->key_sweep_scanning_ || !this->scan_finished_)
                        return;
                }
#endif
                if (now - this->key_sweep_round_at_ < KEY_SWEEP_LISTEN_MS)
                    return;
#ifdef USE_FASTCON_DISCOVERY
                bool listen_confirmed = this->tracker_ == nullptr ||
                    (this->scan_started_ && this->scan_finished_ &&
                     this->scan_ended_at_ - this->scan_started_at_ >= KEY_SWEEP_LISTEN_MS);
#else
                bool listen_confirmed = true;
#endif
                if (listen_confirmed && now - this->key_sweep_round_at_ >= KEY_SWEEP_LISTEN_MS &&
                    !this->key_sweep_wake_round_)
                {
                    this->key_sweep_candidate_++;
                    this->key_sweep_wake_sent_ = false;
                    if (this->key_sweep_candidate_ % 50 == 0)
                    {
                        this->discovery_.candidate = this->key_sweep_candidate_;
                        if (!this->save_discovery_())
                            ESP_LOGW(TAG, "Key sweep checkpoint save failed");
                    }
                    // TEST BRANCH: log every candidate so the sweep is observable.
                    ESP_LOGI(TAG, "Key sweep candidate %u", (unsigned) this->key_sweep_candidate_);
#ifdef USE_FASTCON_DISCOVERY
                    this->pairing_state_ = "Key sweep: " + std::to_string(this->key_sweep_candidate_);
#endif
                    if (this->key_sweep_candidate_ > 9263)
                    {
                        this->key_sweep_finish_not_found_();
                        return;
                    }
                }
#ifdef USE_FASTCON_DISCOVERY
                // Clear the finished window so the next candidate opens a fresh
                // scan instead of re-entering the completed one.
                this->scan_started_ = false;
                this->scan_finished_ = false;
                this->scan_ended_at_ = 0;
#endif
                this->key_sweep_phase_ = KeySweepPhase::SEND;
                break;
            }
            }
        }

        void FastconController::key_sweep_adopt_()
        {
            this->key_sweep_end_scan_();
            // mesh_key_ already holds the recovered candidate key.
            this->discovery_.key = this->mesh_key_;
            this->discovery_.key_known = 1;
            this->discovery_.runtime_override = 1;
            this->discovery_.configured_key = this->configured_key_;
            this->discovery_.candidate = 0;
            if (!this->save_discovery_())
                ESP_LOGW(TAG, "Key sweep recovered a key but could not save it");
            this->key_sweep_active_ = false;
            this->clear_queue_for_key_change_();
            ESP_LOGI(TAG, "Key sweep recovered the mesh key after %u candidates",
                     (unsigned) this->key_sweep_candidate_);
#ifdef USE_FASTCON_DISCOVERY
            this->pairing_state_ = "Key sweep: recovered the key";
#endif
        }

        void FastconController::key_sweep_finish_not_found_()
        {
            this->key_sweep_end_scan_();
            this->key_sweep_restore_key_();
            this->discovery_.candidate = 0;
            if (!this->save_discovery_())
                ESP_LOGW(TAG, "Key sweep checkpoint reset save failed");
            this->key_sweep_active_ = false;
            ESP_LOGW(TAG, "Key sweep exhausted all 10000 keys without a response");
#ifdef USE_FASTCON_DISCOVERY
            this->pairing_state_ = "Key sweep: no paired light found";
#endif
        }

        void FastconController::key_sweep_restore_key_()
        {
            this->mesh_key_ = this->key_sweep_saved_key_;
        }

        void FastconController::key_sweep_end_scan_()
        {
#ifdef USE_FASTCON_DISCOVERY
            if (this->tracker_ != nullptr && this->key_sweep_scanning_)
            {
                this->tracker_->stop_scan();
                this->key_sweep_scanning_ = false;
            }
#endif
        }

        // ------------------------------------------------------------------
        // Continuous-WAKE reclaim (#82). Mirrors the BRmesh app and AdysTech:
        // hold WAKE on the air in short slices, alternating with brief scan
        // windows, so a freshly power-cycled bulb stays in its boot pairing
        // window and reveals its identity frame. The identity frame carries the
        // bulb's key in the clear (body[12..15]): an already-keyed bulb is
        // adopted with that very key, and a factory bulb receives a fresh key
        // drawn from the app's 10000-key space. No key is invented for a bulb
        // that already reveals one.
        // ------------------------------------------------------------------
        bool FastconController::start_reclaim()
        {
            if (this->reclaim_active_)
                return true;
            if (this->key_sweep_active_)
            {
                ESP_LOGW(TAG, "Reclaim busy: finish the key sweep first");
                return false;
            }
#ifdef USE_FASTCON_DISCOVERY
            if (this->pairing_active_ || this->identify_active_ || this->import_listening_)
            {
                ESP_LOGW(TAG, "Reclaim busy: finish pairing, identify, or import first");
                return false;
            }
#endif
            this->reclaim_saved_adv_duration_ = this->adv_duration_;
            this->adv_duration_ = RECLAIM_ADV_MS;
            this->reclaim_active_ = true;
            this->reclaim_count_ = 0;
            this->reclaim_started_ = millis();
            ESP_LOGI(TAG, "Reclaim start: free heap %u bytes", (unsigned)esp_get_free_heap_size());
            this->reclaim_phase_ = ReclaimPhase::ADV;
            this->reclaim_sequence_ = 1;
            this->reclaim_scanning_ = false;
            ESP_LOGI(TAG, "Continuous-WAKE reclaim started for %us: power-cycle a bulb now",
                     (unsigned)(RECLAIM_WINDOW_MS / 1000));
#ifdef USE_FASTCON_DISCOVERY
            this->pairing_state_ = "Reclaim: holding WAKE";
            if (this->pairing_sensor_ != nullptr) this->pairing_sensor_->refresh();
#endif
            return true;
        }

        void FastconController::stop_reclaim()
        {
            if (!this->reclaim_active_)
                return;
            this->reclaim_end_scan_();
            this->adv_duration_ = this->reclaim_saved_adv_duration_;
            this->reclaim_active_ = false;
            ESP_LOGI(TAG, "Reclaim stopped");
        }

        void FastconController::reclaim_end_scan_()
        {
#ifdef USE_FASTCON_DISCOVERY
            if (this->tracker_ != nullptr && this->reclaim_scanning_)
            {
                this->tracker_->stop_scan();
                this->reclaim_scanning_ = false;
            }
#endif
        }

        void FastconController::reclaim_loop_(uint32_t now)
        {
            if (this->adv_state_ == AdvertiseState::RADIO_UNKNOWN)
                return;
            if (now - this->reclaim_last_tel_ >= 10000)
            {
                this->reclaim_last_tel_ = now;
                size_t q;
                {
                    std::lock_guard<std::mutex> lock(this->queue_mutex_);
                    q = this->queue_.size();
                }
                ESP_LOGI(TAG, "Reclaim telemetry: heap=%u queue=%u adv=%d phase=%d scanning=%d count=%u",
                         (unsigned)esp_get_free_heap_size(), (unsigned)q, (int)this->adv_state_,
                         (int)this->reclaim_phase_, (int)this->reclaim_scanning_,
                         (unsigned)this->reclaim_count_);
            }
            if (now - this->reclaim_started_ >= RECLAIM_WINDOW_MS)
            {
                ESP_LOGI(TAG, "Reclaim window end: free heap %u bytes, %u identities caught",
                         (unsigned)esp_get_free_heap_size(), (unsigned)this->reclaim_count_);
                // Let the radio settle before processing so mesh_key_ is not
                // swapped under an in-progress command.
                if (this->adv_state_ != AdvertiseState::IDLE || !this->is_queue_empty())
                    return;
                if (this->reclaim_count_ == 0)
                {
                    this->reclaim_finish_not_found_();
                    return;
                }
                bool all_same = true;
                for (uint8_t i = 1; i < this->reclaim_count_; i++)
                    if (this->reclaim_identities_[i].key != this->reclaim_identities_[0].key)
                        all_same = false;
                bool all_factory = true;
                for (uint8_t i = 0; i < this->reclaim_count_; i++)
                    if (this->reclaim_identities_[i].key != DEFAULT_ENCRYPT_KEY)
                        all_factory = false;
                if (all_same && !all_factory)
                    this->reclaim_adopt_();
                else
                    this->reclaim_write_key_();
                return;
            }
            switch (this->reclaim_phase_)
            {
            case ReclaimPhase::ADV:
            {
                if (this->adv_state_ != AdvertiseState::IDLE || !this->is_queue_empty())
                    return;
                // Hold WAKE on the air for a full slice (AdysTech uses ~400 ms).
                this->queue_sweep_(DISCOVERY_QUEUE_KEY,
                    encode_discovery_command(0, this->reclaim_sequence_,
                                            std::vector<uint8_t>(12, 0), DEFAULT_ENCRYPT_KEY, 0xff));
                if (++this->reclaim_sequence_ == 255)
                    this->reclaim_sequence_ = 1;
                this->reclaim_phase_ = ReclaimPhase::SCAN;
                break;
            }
            case ReclaimPhase::SCAN:
            {
                // Wait for the WAKE slice to finish broadcasting.
                if (this->adv_state_ != AdvertiseState::IDLE || !this->is_queue_empty())
                    return;
#ifdef USE_FASTCON_DISCOVERY
                if (this->tracker_ != nullptr)
                {
                    if (!this->reclaim_scanning_)
                    {
                        if (this->scan_started_)
                        {
                            // This slice's scan already started; wait for its end.
                            if (!this->scan_finished_)
                                return;
                        }
                        else
                        {
                            this->reclaim_scan_at_ = now;
                            this->scan_finished_ = false;
                            this->scan_started_ = false;
                            this->tracker_->start_scan();
                            this->reclaim_scanning_ = true;
                            return;
                        }
                    }
                    else if (!this->scan_started_ && now - this->reclaim_scan_at_ >= 3000)
                    {
                        this->tracker_->stop_scan();
                        this->reclaim_scanning_ = false;
                        this->reclaim_phase_ = ReclaimPhase::ADV;
                        return;
                    }
                    else if (this->scan_finished_ ||
                             (this->scan_started_ && now - this->scan_started_at_ >= RECLAIM_SCAN_MS))
                    {
                        this->tracker_->stop_scan();
                        this->reclaim_scanning_ = false;
                    }
                    if (this->reclaim_scanning_ || !this->scan_finished_)
                        return;
                }
#endif
                if (now - this->reclaim_scan_at_ < RECLAIM_SCAN_MS)
                    return;
                // Clear the finished window so the next slice opens a fresh scan.
#ifdef USE_FASTCON_DISCOVERY
                this->scan_started_ = false;
                this->scan_finished_ = false;
                this->scan_ended_at_ = 0;
#endif
                this->reclaim_phase_ = ReclaimPhase::ADV;
                break;
            }
            }
        }

        void FastconController::reclaim_adopt_()
        {
            this->reclaim_end_scan_();
            const std::array<uint8_t, 4> &shared_key = this->reclaim_identities_[0].key;
            this->mesh_key_ = shared_key;
            this->discovery_.key = shared_key;
            this->discovery_.key_known = 1;
            this->discovery_.runtime_override = 1;
            this->discovery_.configured_key = this->configured_key_;
            this->discovery_.candidate = 0;
            if (!this->save_discovery_())
                ESP_LOGW(TAG, "Reclaim adopted a key but could not save it");
            this->adv_duration_ = this->reclaim_saved_adv_duration_;
            this->reclaim_active_ = false;
            this->clear_queue_for_key_change_();
            ESP_LOGI(TAG, "Reclaim adopted the bulbs' shared key %02x%02x%02x%02x (%u bulb(s))",
                     shared_key[0], shared_key[1], shared_key[2], shared_key[3],
                     (unsigned)this->reclaim_count_);
#ifdef USE_FASTCON_DISCOVERY
            this->pairing_state_ = "Reclaim: key adopted";
            if (this->pairing_sensor_ != nullptr) this->pairing_sensor_->refresh();
#endif
        }

        void FastconController::reclaim_write_key_()
        {
            this->reclaim_end_scan_();
            // Factory or mixed keys: write one fresh key from the app's
            // 10000-key space to every caught bulb.
            const uint16_t candidate = static_cast<uint16_t>(random_uint32() % 10000);
            const std::array<uint8_t, 4> key = app_mesh_key(candidate);
            // Clear stale queued work BEFORE enqueueing the SET_KEYs:
            // clear_queue_for_key_change_() wipes the queue, so clearing after
            // would drop the SET_KEYs we just queued.
            this->clear_queue_for_key_change_();
            this->mesh_key_ = key;
            for (uint8_t i = 0; i < this->reclaim_count_; i++)
            {
                std::vector<uint8_t> inner(this->reclaim_identities_[i].did.begin(),
                                           this->reclaim_identities_[i].did.end());
                inner.push_back(static_cast<uint8_t>(i + 1)); // light id
                inner.push_back(1); // group id
                inner.insert(inner.end(), key.begin(), key.end());
                this->queue_sweep_(DISCOVERY_QUEUE_KEY,
                    encode_discovery_command(2, this->reclaim_sequence_, inner, DEFAULT_ENCRYPT_KEY,
                                             DEFAULT_ENCRYPT_KEY[3]));
                if (++this->reclaim_sequence_ == 255)
                    this->reclaim_sequence_ = 1;
            }
            this->discovery_.key = key;
            this->discovery_.key_known = 1;
            this->discovery_.runtime_override = 1;
            this->discovery_.configured_key = this->configured_key_;
            this->discovery_.candidate = 0;
            if (!this->save_discovery_())
                ESP_LOGW(TAG, "Reclaim wrote a key but could not save it");
            this->adv_duration_ = this->reclaim_saved_adv_duration_;
            this->reclaim_active_ = false;
            ESP_LOGI(TAG, "Reclaim wrote a fresh in-space key %02x%02x%02x%02x to %u bulb(s)",
                     key[0], key[1], key[2], key[3], (unsigned)this->reclaim_count_);
#ifdef USE_FASTCON_DISCOVERY
            this->pairing_state_ = "Reclaim: key written";
            if (this->pairing_sensor_ != nullptr) this->pairing_sensor_->refresh();
#endif
        }

        void FastconController::reclaim_finish_not_found_()
        {
            this->reclaim_end_scan_();
            this->adv_duration_ = this->reclaim_saved_adv_duration_;
            this->reclaim_active_ = false;
            ESP_LOGW(TAG, "Continuous-WAKE reclaim found no bulb; power-cycle a bulb and retry");
#ifdef USE_FASTCON_DISCOVERY
            this->pairing_state_ = "Reclaim: no bulb found";
            if (this->pairing_sensor_ != nullptr) this->pairing_sensor_->refresh();
#endif
        }
    } // namespace fastcon
} // namespace esphome
