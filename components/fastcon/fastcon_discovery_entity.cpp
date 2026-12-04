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
                state = "Window expired; press Retry pending and power-cycle selected bulb";
            else if (state == "pending_retry")
                state = "Selection retained; press Retry pending and power-cycle selected bulb";
            else if (state == "no_eligible_identity")
            {
                char message[128];
                snprintf(message, sizeof(message), "No bulb found; %lu s, %u WAKE scheduled; press Pair and power-cycle bulbs",
                         (unsigned long) this->controller_->pairing_elapsed_seconds(),
                         (unsigned) this->controller_->pairing_wakes_scheduled());
                state = message;
            }
            else if (state == "retrying")
                state = "Retry active; power-cycle selected bulb";
            const auto *selected = state.rfind("identify_", 0) == 0 || state.rfind("Identify ", 0) == 0 ?
                nullptr : this->controller_->pairing_selected();
            if (selected)
            {
                char did[32];
                snprintf(did, sizeof(did), " selected=%02x%02x%02x%02x%02x%02x", selected->did[5], selected->did[4],
                         selected->did[3], selected->did[2], selected->did[1], selected->did[0]);
                state += did;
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
                char did[16];
                snprintf(did, sizeof(did), " %02x%02x%02x%02x%02x%02x", candidate.did[5], candidate.did[4],
                         candidate.did[3], candidate.did[2], candidate.did[1], candidate.did[0]);
                state += did;
            }
            if (this->state != state)
                this->publish_state(state);
        }

        void FastconKeySensor::refresh()
        {
            if (this->controller_ == nullptr)
                return;
            const DiscoveryRecord &record = this->controller_->discovery_record();
            std::string state;
            if (record.key_known != 0 || record.clear_notice())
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

        void FastconClearPairingButton::press_action()
        {
            if (this->controller_ != nullptr)
                this->controller_->clear_pairing();
        }
    } // namespace fastcon
} // namespace esphome
#endif
