#pragma once

#include <cstdint>

#ifdef USE_FASTCON_DISCOVERY
#include "esphome/components/button/button.h"
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#include "esphome/core/component.h"

#ifdef USE_FASTCON_DISCOVERY
namespace esphome
{
    namespace fastcon
    {
        class FastconController;

        static constexpr char PAIRING_SELECTION_TIMEOUT[] =
            "Window expired; press Add light and power-cycle bulbs, then select a DID";

        // Record changes push the sensors immediately through the controller's
        // save hook; this re-derivation is only the slow fallback.
        static constexpr uint32_t FASTCON_ENTITY_POLL_MS = 60000;

        /// One line per recorded bulb: light number, MAC, claimed/pending status.
        /// Empty state when the record holds no bulbs.
        class FastconMacSensor : public text_sensor::TextSensor, public PollingComponent
        {
        public:
            FastconMacSensor() : PollingComponent(FASTCON_ENTITY_POLL_MS) {}
            void set_controller(FastconController *controller) { this->controller_ = controller; }
            /// Re-derive the state and publish it if it changed.
            void refresh();

        protected:
            void update() override { this->refresh(); }
            FastconController *controller_{nullptr};
            // Real text sensors gain a state only on their first publish; force
            // that once so an empty record reads as an empty state, not no state.
            bool published_{false};
        };

        /// Owner-visible session outcome and staged factory DID(s), never advertiser MACs.
        class FastconPairingSensor : public text_sensor::TextSensor, public PollingComponent
        {
        public:
            FastconPairingSensor() : PollingComponent(FASTCON_ENTITY_POLL_MS) {}
            void set_controller(FastconController *controller) { controller_ = controller; }
            void refresh();
        protected:
            void update() override { refresh(); }
            FastconController *controller_{nullptr};
        };

        /// The active shared mesh key as eight lowercase hex characters, or
        /// "unknown" while the key is not known.
        class FastconKeySensor : public text_sensor::TextSensor, public PollingComponent
        {
        public:
            FastconKeySensor() : PollingComponent(FASTCON_ENTITY_POLL_MS) {}
            void set_controller(FastconController *controller) { this->controller_ = controller; }
            void refresh();

        protected:
            void update() override { this->refresh(); }
            FastconController *controller_{nullptr};
            // See FastconMacSensor::published_ — force the first publish.
            bool published_{false};
        };

        class FastconDiscoveryButton : public button::Button
        {
        public:
            void set_controller(FastconController *controller) { this->controller_ = controller; }

        protected:
            FastconController *controller_{nullptr};
        };

        class FastconAddLightButton : public FastconDiscoveryButton
        {
        protected:
            void press_action() override;
        };

        class FastconKeySweepButton : public FastconDiscoveryButton
        {
        protected:
            void press_action() override;
        };

        class FastconReclaimButton : public FastconDiscoveryButton
        {
        protected:
            void press_action() override;
        };

        class FastconIdentifyPendingButton : public FastconDiscoveryButton
        {
        protected:
            void press_action() override;
        };

        class FastconConfirmPendingButton : public FastconDiscoveryButton
        {
        protected:
            void press_action() override;
        };

        class FastconClearPairingButton : public FastconDiscoveryButton
        {
        protected:
            void press_action() override;
        };
    } // namespace fastcon
} // namespace esphome
#endif
