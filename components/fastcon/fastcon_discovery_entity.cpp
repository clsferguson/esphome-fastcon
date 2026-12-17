#include <cstdio>
#include <string>

#include "fastcon_controller.h"
#include "fastcon_discovery_entity.h"

#ifdef USE_FASTCON_DISCOVERY
namespace esphome
{
    namespace fastcon
    {
        static std::string mac_line(const DiscoveredBulb &bulb)
        {
            char line[80];
            const auto &did = bulb.did;
            bool known = false;
            for (uint8_t byte : did)
                known |= byte != 0;
            if (known)
                snprintf(line, sizeof(line), "%u: %02x:%02x:%02x:%02x:%02x:%02x (%s)", (unsigned) bulb.light_id,
                         did[5], did[4], did[3], did[2], did[1], did[0], bulb.claimed == 2 ? "manual" : bulb.claimed == 3 ? "owner import" : bulb.claimed != 0 ? "claimed" : "pending");
            else
                snprintf(line, sizeof(line), "%u: identity unknown (%s)", (unsigned) bulb.light_id,
                         bulb.claimed == 2 ? "manual" : bulb.claimed == 3 ? "owner import" : bulb.claimed != 0 ? "claimed" : "pending");
            return line;
        }

        void FastconMacSensor::refresh()
        {
            if (this->controller_ == nullptr)
                return;
            const DiscoveryRecord &record = this->controller_->discovery_record();
            std::string state;
            for (uint8_t i = 0; i < record.count; i++)
            {
                if (i != 0)
                    state += '\n';
                state += mac_line(record.bulbs[i]);
            }
            if (state != this->state || !this->published_)
            {
                this->published_ = true;
                this->publish_state(state);
            }
        }

        void FastconPairingSensor::refresh()
        {
            if (this->controller_ == nullptr)
                return;
            std::string state = this->controller_->pairing_state();
            if (state == "timeout_pending")
                state = "Window expired. Use Identify pending light or retry with Add light";
            else if (state == "pending_retry")
                state = "Selection retained. Use Identify pending light or retry with Add light";
            else if (state == "no_eligible_identity")
            {
                char message[128];
                snprintf(message, sizeof(message), "No bulb found; %lu s, %u WAKE scheduled. Press Add light and power-cycle bulbs",
                         (unsigned long) this->controller_->pairing_elapsed_seconds(),
                         (unsigned) this->controller_->pairing_wakes_scheduled());
                state = message;
                state += " reason=no_eligible_reply";
            }
            else if (state == "retrying")
                state = "Retry active; power-cycle selected bulb";
            const auto *selected = state.rfind("identify_", 0) == 0 || state.rfind("Identify ", 0) == 0 ?
                nullptr : this->controller_->pairing_selected();
            if (selected)
            {
                state += " selected=" + diagnostic_did(selected->did);
                if (this->controller_->pairing_attempts())
                {
                    char attempts[100];
                    snprintf(attempts, sizeof(attempts), " stage=write attempted; SET_KEY recorded %u time(s) with this firmware",
                             (unsigned) this->controller_->pairing_attempts());
                    state += attempts;
                }
                else state += " stage=reserved";
            }
            if (this->controller_->pairing_active() && this->controller_->pairing_selected() == nullptr &&
                !this->controller_->pairing_candidates().empty())
                state += " stage=seen";
            if (this->controller_->pairing_active() && this->controller_->pairing_selected() == nullptr)
            for (const auto &candidate : this->controller_->pairing_candidates())
            {
                state += " " + diagnostic_did(candidate.did);
            }
            if (this->controller_->pairing_state() == PAIRING_SELECTION_TIMEOUT)
                state += this->controller_->pairing_candidate_count() > 1 ? " reason=multiple_awaiting_selection" : " reason=missed_deadline";
            if (this->controller_->pairing_state() == "timeout_pending")
                state += this->controller_->pairing_writes_scheduled() ? " reason=no_confirmation_after_write" : " reason=missed_deadline";
            if (this->state != state)
                this->publish_state(state);
        }

        void FastconKeySensor::refresh()
        {
            if (this->controller_ == nullptr)
                return;
            const DiscoveryRecord &record = this->controller_->discovery_record();
            std::string state;
            if (record.key_known != 0 || record.runtime_override == 2 ||
                (record.clear_notice() && record.bulbs[15].claimed == 0x61))
            {
                char hex[9];
                snprintf(hex, sizeof(hex), "%02x%02x%02x%02x", record.key[0], record.key[1], record.key[2],
                         record.key[3]);
                state = hex;
            }
            else
                state = "unknown";
            if (state != this->state || !this->published_)
            {
                this->published_ = true;
                this->publish_state(state);
            }
        }

        void FastconAddLightButton::press_action()
        {
            if (this->controller_ != nullptr)
                this->controller_->pair_next_bulb();
        }

        void FastconKeySweepButton::press_action()
        {
            if (this->controller_ != nullptr)
                this->controller_->start_key_sweep();
        }

        void FastconReclaimButton::press_action()
        {
            if (this->controller_ != nullptr)
                this->controller_->start_reclaim();
        }

        void FastconIdentifyPendingButton::press_action()
        {
            if (this->controller_ != nullptr)
                this->controller_->identify_pending(false);
        }

        void FastconConfirmPendingButton::press_action()
        {
            if (this->controller_ != nullptr)
                this->controller_->identify_pending(true);
        }

        void FastconClearPairingButton::press_action()
        {
            if (this->controller_ != nullptr)
                this->controller_->clear_pairing();
        }
    } // namespace fastcon
} // namespace esphome
#endif
