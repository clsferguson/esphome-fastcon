#include <algorithm>
#include <cassert>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <map>
#include <cctype>
#include <unistd.h>
#include "esphome/core/log.h"
#include "fastcon_controller.h"
#include "fastcon_discovery_entity.h"
#include "fastcon_light.h"
#include "protocol.h"

using namespace esphome;
using namespace esphome::fastcon;

class TestController : public FastconController
{
public:
    using FastconController::discovery_;
    using FastconController::confirm_bulb_;
    using FastconController::generate_command;
    using FastconController::mesh_key_;
    using FastconController::probe_id_;
    using FastconController::discovery_io_;
    using FastconController::discovery_io_started_;
    using FastconController::DiscoveryIO;
    using FastconController::send_discovery_round_;
    using FastconController::send_pairing_round_;
    using FastconController::pairing_round_;
    using FastconController::pairing_attempts_;
    using FastconController::finish_discovery_;
    using FastconController::discovery_exit_on_state_;
    using FastconController::finish_discovery_round_;
    using FastconController::save_discovery_;
    using FastconController::queue_;
    using FastconController::discovery_failed_;
    using FastconController::failure_reported_;
    using FastconController::mesh_key_confirmed_;
    using FastconController::repair_seen_;
    using FastconController::repair_attempts_;
    using FastconController::discovery_stopped_;
    using FastconController::discovery_started_;
    using FastconController::tracker_;
    using FastconController::adv_state_;
    using FastconController::AdvertiseState;
    using FastconController::key_sweep_active_;
    using FastconController::key_sweep_candidate_;
    using FastconController::key_sweep_wake_sent_;
    using FastconController::key_sweep_wake_round_;
    using FastconController::key_sweep_heartbeat_;
    using FastconController::key_sweep_scanning_;
    using FastconController::key_sweep_phase_;
    using FastconController::scan_started_;
    using FastconController::scan_started_at_;
    using FastconController::scan_ended_at_;
    using FastconController::KeySweepPhase;
    using FastconController::key_sweep_loop_;
    using FastconController::KEY_SWEEP_LISTEN_MS;
    bool auto_stop_completion{true};
    bool auto_raw_completion{true};
    bool start_completion_pending{false};
    void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
    {
        if (event == ESP_GAP_BLE_ADV_START_COMPLETE_EVT)
            start_completion_pending = false;
        FastconController::gap_event_handler(event, param);
    }
    void loop() override
    {
        const auto calls = test_stop_advertising_calls;
        const auto starts = test_start_advertise_calls;
        const auto configs = test_advertisements.size();
        FastconController::loop();
        if (auto_raw_completion && configs != test_advertisements.size() && test_advertise_result == ESP_OK)
        {
            esp_ble_gap_cb_param_t raw{};
            gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &raw);
        }
        if (starts != test_start_advertise_calls && test_start_advertise_result == ESP_OK)
            start_completion_pending = true;
        if (calls != test_stop_advertising_calls && start_completion_pending)
        {
            esp_ble_gap_cb_param_t started{};
            gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
        }
        if (auto_stop_completion && calls != test_stop_advertising_calls && test_stop_advertising_result == ESP_OK)
        {
            esp_ble_gap_cb_param_t stopped{};
            gap_event_handler(ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT, &stopped);
        }
    }
};

static void assert_full_diagnostic_line(const std::string &op, const std::string &reason,
                                        const std::map<std::string, std::string> &expected = {});

static std::vector<uint8_t> heartbeat(const std::array<uint8_t, 4> &key, uint8_t id)
{
    std::vector<uint8_t> frame{0x30, 1, key[3], 0, 0x34, id, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    uint8_t checksum = 0;
    for (auto byte : frame) checksum += byte;
    frame[3] = checksum;
    for (size_t i = 0; i < frame.size(); i++)
        frame[i] ^= i < 4 ? DEFAULT_ENCRYPT_KEY[i] : key[(i - 4) & 3];
    return frame;
}

static std::vector<uint8_t> state_heartbeat(const std::array<uint8_t, 4> &key, uint8_t id, uint8_t value,
                                             bool safe_key_from_mesh = false, uint8_t type = 3)
{
    const uint8_t safe_key = safe_key_from_mesh ? key[3] : id;
    std::vector<uint8_t> frame{uint8_t(type << 4), 1, safe_key, 0, 0x34, id, value, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    uint8_t checksum = 0;
    for (size_t i = 0; i < frame.size(); i++) if (i != 3) checksum += frame[i];
    frame[3] = checksum;
    for (size_t i = 0; i < frame.size(); i++)
        frame[i] ^= i < 4 ? DEFAULT_ENCRYPT_KEY[i] : key[(i - 4) & 3];
    return frame;
}

static void receive(TestController &controller, const std::vector<uint8_t> &frame, uint64_t mac = 1)
{
    esp32_ble_tracker::ESPBTDevice device;
    device.mac = mac;
    device.manufacturers.push_back({{0xfff0}, frame});
    controller.parse_device(device);
}

static void round(TestController &controller, esp32_ble_tracker::ESP32BLETracker &tracker,
                  const std::vector<uint8_t> &reply = {})
{
    bool scanned = false;
    for (int i = 0; i < 400; i++)
    {
        test_now += 10;
        controller.loop();
        tracker.tick(controller);
        if (controller.discovery_io_ == TestController::DiscoveryIO::SCAN)
        {
            scanned = true;
            if (!reply.empty()) receive(controller, reply);
        }
        if (controller.discovery_io_ == TestController::DiscoveryIO::STOPPING && !tracker.scanning)
            controller.on_scan_end();
        if (controller.ready() || (scanned && controller.discovery_io_ == TestController::DiscoveryIO::REST))
            return;
    }
    assert(false && "nonblocking scan round did not finish");
}

static void legacy_factory_fixture(TestController &controller)
{
    // Exercise legacy rounds explicitly; Clear is no longer their entry point.
    controller.discovery_.phase = DiscoveryPhase::FACTORY;
    controller.discovery_stopped_ = false;
    controller.discovery_started_ = test_now;
    controller.discovery_io_ = TestController::DiscoveryIO::SEND;
    assert(controller.save_discovery_());
}

static void prepare(TestController &controller, esp32_ble_tracker::ESP32BLETracker &tracker, uint8_t max = 4,
                    uint32_t timeout = 30)
{
    // Legacy factory-round fixtures explicitly exercise the reset state machine.
    // Production boot is now passive; pair_boot() below tests that entry path.
    DiscoveryRecord fixture{};
    const bool stored = global_preferences->make_preference<DiscoveryRecord>(1, true).load(&fixture);
    controller.set_preference_key(1);
    controller.set_discovery(&tracker, max, timeout);
    controller.setup();
    if (!stored)
        legacy_factory_fixture(controller);
    else if (fixture.phase == DiscoveryPhase::FACTORY)
    {
        // Inject the legacy reset phase, not a claim that reboot authorizes it.
        controller.discovery_.phase = DiscoveryPhase::FACTORY;
        controller.discovery_stopped_ = false;
        controller.discovery_io_ = TestController::DiscoveryIO::SEND;
        assert(controller.save_discovery_());
    }
}

static std::vector<uint8_t> decode_control(const std::vector<uint8_t> &packet);

// The command sequence is body[1] of the advertised tail: whitened and
// factory-keyed, at offset 7 (3 magic + 3 address + 1). decode_control starts
// at body[4] and cannot see it.
static uint8_t sequence_of(const std::vector<uint8_t> &packet)
{
    std::vector<uint8_t> rf(15, 0);
    rf.insert(rf.end(), packet.begin(), packet.end());
    WhiteningContext ctx;
    whitening_init(0x25, ctx);
    whitening_encode(rf, ctx);
    return rf[22] ^ DEFAULT_ENCRYPT_KEY[1];
}

// Unique per-run scratch directory so concurrent test runs cannot collide.
static std::string sequence_test_dir()
{
    const char *tmpdir = getenv("TMPDIR");
    std::string template_path = (tmpdir != nullptr && *tmpdir != '\0') ? tmpdir : "/tmp";
    template_path += "/fastcon-seq-XXXXXX";
    const char *dir = mkdtemp(&template_path[0]);
    assert(dir != nullptr);
    return std::string(dir);
}

static void check_sequence_resumed(uint8_t seq, uint8_t first, uint8_t second, const char *message)
{
    // Past the whole recorded window, not merely different from two values.
    assert(seq != first && seq != second && seq > second && message);
}

static void sequence_child_phase2(uint8_t first, uint8_t second, const char *message)
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    const uint8_t seq = sequence_of(controller.generate_command(1, 1, {0x22, 1, 0xff}));
    check_sequence_resumed(seq, first, second, message);
}

static void test_sequence_reboot_phase2()
{
    const char *path = std::getenv("FASTCON_SEQUENCE_STATE");
    assert(path != nullptr);
    std::ifstream state(path, std::ios::binary);
    uint8_t first = 0, second = 0;
    assert(state.read(reinterpret_cast<char *>(&first), 1) && state.read(reinterpret_cast<char *>(&second), 1));
    sequence_child_phase2(first, second, "command sequence reused across reboot");
}

static void test_sequence_save_failure_phase2()
{
    const char *path = std::getenv("FASTCON_SEQUENCE_STATE");
    assert(path != nullptr);
    std::ifstream state(path, std::ios::binary);
    uint8_t first = 0, second = 0;
    assert(state.read(reinterpret_cast<char *>(&first), 1) && state.read(reinterpret_cast<char *>(&second), 1));
    sequence_child_phase2(first, second, "unpersisted reservation block was reused across reboot");
}

static void test_sequence_reboot(const char *executable)
{
    const std::string dir = sequence_test_dir();
    const std::string store = dir + "/sequence.preferences";
    const std::string state = dir + "/sequence.state";
    setenv("FASTCON_TEST_PREFERENCES", store.c_str(), 1);
    setenv("FASTCON_SEQUENCE_STATE", state.c_str(), 1);
    test_preferences.clear();
    std::remove(store.c_str());
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    const uint8_t a = sequence_of(controller.generate_command(1, 1, {0x22, 1, 0xff}));
    const uint8_t b = sequence_of(controller.generate_command(1, 1, {0x22, 1, 0xff}));
    {
        std::ofstream out(state, std::ios::binary);
        assert(out);
        out.put(static_cast<char>(a));
        out.put(static_cast<char>(b));
        out.close();
        assert(out);
    }
    const std::string command = std::string("FASTCON_TEST_PREFERENCES=") + store + " FASTCON_SEQUENCE_STATE=" + state +
                                " " + executable + " sequence-phase2";
    assert(std::system(command.c_str()) == 0);
    std::remove(store.c_str());
    std::remove(state.c_str());
}

static void test_sequence_save_failure(const char *executable)
{
    // The first command's reservation save hits a (transient) NVS failure; the
    // retry before the next command must persist the block so a reboot resumes
    // past it instead of reusing it.
    const std::string dir = sequence_test_dir();
    const std::string store = dir + "/sequence.preferences";
    const std::string state = dir + "/sequence.state";
    setenv("FASTCON_TEST_PREFERENCES", store.c_str(), 1);
    setenv("FASTCON_SEQUENCE_STATE", state.c_str(), 1);
    test_preferences.clear();
    std::remove(store.c_str());
    test_storage_ok = false;
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    const uint8_t a = sequence_of(controller.generate_command(1, 1, {0x22, 1, 0xff}));
    test_storage_ok = true;
    const uint8_t b = sequence_of(controller.generate_command(1, 1, {0x22, 1, 0xff}));
    {
        std::ofstream out(state, std::ios::binary);
        assert(out);
        out.put(static_cast<char>(a));
        out.put(static_cast<char>(b));
        out.close();
        assert(out);
    }
    const std::string command = std::string("FASTCON_TEST_PREFERENCES=") + store + " FASTCON_SEQUENCE_STATE=" + state +
                                " " + executable + " sequence-save-failure";
    assert(std::system(command.c_str()) == 0);
    std::remove(store.c_str());
    std::remove(state.c_str());
}

static void test_sequence_invalid_store()
{
    // Missing, zero, 255 (the reservation-end encoding), and wrong-size values
    // all fall back to a fresh reservation starting at 1.
    struct Case
    {
        uint8_t value;
        bool present;
        bool one_byte;
    };
    const Case cases[] = {
        {0, false, true},
        {0, true, true},
        {255, true, true},
        {7, true, false},
    };
    for (const Case &c : cases)
    {
        const std::string dir = sequence_test_dir();
        setenv("FASTCON_TEST_PREFERENCES", (dir + "/sequence.preferences").c_str(), 1);
        test_preferences.clear();
        if (c.present)
            test_preferences[0x53455131] = c.one_byte ? std::vector<uint8_t>{c.value}
                                                      : std::vector<uint8_t>{c.value, 0xab};
        TestController controller;
        controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
        assert(sequence_of(controller.generate_command(1, 1, {0x22, 1, 0xff})) == 1);
    }
}

static void test_sequence_block_exhaustion()
{
    // A continuous run consumes the reservation in order and re-reserves a
    // fresh block at the end without a gap; the persisted value tracks it.
    const std::string dir = sequence_test_dir();
    setenv("FASTCON_TEST_PREFERENCES", (dir + "/sequence.preferences").c_str(), 1);
    test_preferences.clear();
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    for (int i = 0; i < 34; i++)
        assert(sequence_of(controller.generate_command(1, 1, {0x22, 1, 0xff})) == static_cast<uint8_t>(i + 1));
    uint8_t stored = 0;
    auto preference = global_preferences->make_preference<uint8_t>(0x53455131, false);
    assert(preference.load(&stored) && stored == 64);
}

static void test_restored_slot_conflicts_with_explicit_light()
{
    test_preferences.clear();
    TestController first;
    esp32_ble_tracker::ESP32BLETracker first_tracker;
    FastconLight first_slot(0);
    first_slot.set_slot(1);
    first_slot.set_controller(&first);
    first.register_light(&first_slot);
    prepare(first, first_tracker, 1);
    const auto key = first.mesh_key_;
    const std::vector<uint8_t> factory{0x4e, 1, 2, 3, 0xe8, 0x70, 0x72, 0xf2, 0xe7, 0x70,
                                       0x2a, 0xa8, DEFAULT_ENCRYPT_KEY[0], DEFAULT_ENCRYPT_KEY[1],
                                       DEFAULT_ENCRYPT_KEY[2], DEFAULT_ENCRYPT_KEY[3]};
    round(first, first_tracker, factory);
    round(first, first_tracker, heartbeat(key, 1));
    assert(first.ready() && first_slot.get_light_id() == 1);
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1, true);
    DiscoveryRecord before{};
    assert(pref.load(&before) && before.key == key && before.bulbs[0].claimed && before.bulbs[0].light_id == 1);

    TestController second;
    esp32_ble_tracker::ESP32BLETracker second_tracker;
    FastconLight second_slot(0), explicit_light(1);
    second_slot.set_slot(1);
    second_slot.set_controller(&second);
    explicit_light.set_controller(&second);
    second.register_light(&second_slot);
    second.register_light(&explicit_light);
    prepare(second, second_tracker, 1);
    assert(second.ready() && explicit_light.get_light_id() == 1);
    assert(second_slot.get_light_id() == 0 && second_slot.warning);
    DiscoveryRecord during{};
    assert(pref.load(&during) && during.key == before.key && during.count == before.count &&
           during.bulbs[0].claimed == before.bulbs[0].claimed &&
           during.bulbs[0].light_id == before.bulbs[0].light_id && during.bulbs[0].did == before.bulbs[0].did);
    light::LightState slot_state;
    second_slot.setup_state(&slot_state);
    second_slot.write_state(&slot_state);
    slot_state.current_values.state = true;
    slot_state.remote_values = slot_state.current_values;
    second_slot.write_state(&slot_state);
    assert(second.is_queue_empty());

    TestController third;
    esp32_ble_tracker::ESP32BLETracker third_tracker;
    FastconLight third_slot(0);
    third_slot.set_slot(1);
    third_slot.set_controller(&third);
    third.register_light(&third_slot);
    prepare(third, third_tracker, 1);
    assert(third.ready() && third.mesh_key_ == key && third_slot.get_light_id() == 1 && !third_slot.warning);
}

static std::vector<uint8_t> decode_control(const std::vector<uint8_t> &packet)
{
    std::vector<uint8_t> rf(15, 0);
    rf.insert(rf.end(), packet.begin(), packet.end());
    WhiteningContext ctx;
    whitening_init(0x25, ctx);
    whitening_encode(rf, ctx);
    const std::array<uint8_t, 4> key{0x31, 0x32, 0x33, 0x34};
    for (size_t i = 25; i < 37; i++) rf[i] ^= key[(i - 25) & 3];
    return std::vector<uint8_t>(rf.begin() + 25, rf.begin() + 37);
}

static void test_replaced_color_write()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.set_max_queue_size(1);
    controller.set_repeat_count(1);
    FastconLight bulb(1);
    bulb.set_controller(&controller);
    light::LightState state;
    bulb.setup_state(&state);
    state.current_values.red = 0;
    state.current_values.green = 0;
    state.current_values.blue = 1;
    bulb.write_state(&state); // restore OFF blue
    state.current_values.state = true;
    bulb.write_state(&state);
    bulb.write_state(&state); // explicit resend forces full blue
    assert(decode_control(controller.queue_.front().data)[0] == 0x72);
    controller.loop(); // blue was actually advertised
    esp_ble_gap_cb_param_t started{};
    started.adv_start_cmpl.status = ESP_BT_STATUS_SUCCESS;
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
    test_now += 1000; controller.loop();
    test_now += 1000; controller.loop();
    state.current_values.state = false;
    bulb.write_state(&state);
    controller.loop(); // off was actually advertised
    test_now += 1000; controller.loop();
    test_now += 1000; controller.loop();

    state.current_values.red = 1;
    state.current_values.blue = 0;
    state.current_values.state = true;
    bulb.write_state(&state);
    state.current_values.state = false;
    bulb.write_state(&state);
    state.current_values.state = true;
    bulb.write_state(&state);
    assert(controller.queue_.size() == 1);
    const auto red = decode_control(controller.queue_.front().data);
    assert(red[0] == 0x72 && red[1] == 1 && red[2] == 0xff && red[3] == 0 && red[4] == 0xff && red[5] == 0);
    controller.loop();
    assert(decode_control(std::vector<uint8_t>(test_advertisements.back().begin() + 7,
                                               test_advertisements.back().end())) == red);
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
    test_now += 1000; controller.loop();
    test_now += 1000; controller.loop();
    state.current_values.state = false;
    bulb.write_state(&state);
    controller.loop();
    test_now += 1000; controller.loop();
    test_now += 1000; controller.loop();
    state.current_values.state = true;
    bulb.write_state(&state);
    assert(controller.queue_.size() == 1);
    const auto short_on = decode_control(controller.queue_.front().data);
    assert(short_on[0] == 0x22 && short_on[1] == 1 && short_on[2] == 0xff);
    controller.loop();
    assert(decode_control(std::vector<uint8_t>(test_advertisements.back().begin() + 7,
                                               test_advertisements.back().end())) == short_on);
}

// Capture actual configured advertisements, confirming each start before advancing time.
static std::vector<std::vector<uint8_t>> drain_controls(TestController &controller)
{
    std::vector<std::vector<uint8_t>> frames;
    esp_ble_gap_cb_param_t started{};
    started.adv_start_cmpl.status = ESP_BT_STATUS_SUCCESS;
    for (int i = 0; i < 100; i++)
    {
        const auto before = test_advertisements.size();
        controller.loop();
        if (test_advertisements.size() != before)
        {
            const auto &ad = test_advertisements.back();
            frames.push_back(decode_control(std::vector<uint8_t>(ad.begin() + 7, ad.end())));
            controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
        }
        test_now += 1000;
    }
    return frames;
}

static void test_simultaneous_fade_fairness()
{
    for (uint8_t repeats : {1, 3})
    {
        TestController c;
        c.set_mesh_key({0x31, 0x32, 0x33, 0x34});
        c.set_repeat_count(repeats);
        c.set_max_queue_size(3);
        unsigned starts[4] = {};
        std::array<uint8_t, 4> newest{};
        for (int tick = 0; tick < 1000; ++tick)
        {
            // Simultaneous ESPHome fades write in configuration order every loop.
            for (uint8_t id : {1, 2, 3})
            {
                newest[id] = 0x80 | (1 + (tick + id) % 127);
                assert(c.queueCommand(id, c.single_control(id, {newest[id]})));
            }
            const auto before = test_start_advertise_calls;
            test_now += 10;
            c.loop();
            if (test_start_advertise_calls != before)
            {
                const auto &ad = test_advertisements.back();
                const auto frame = decode_control({ad.begin() + 7, ad.end()});
                assert(frame[1] >= 1 && frame[1] <= 3);
                assert(frame[2] == newest[frame[1]] && "only the newest per-light brightness may start");
                esp_ble_gap_cb_param_t started{};
                c.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
                ++starts[frame[1]];
            }
        }
        std::cout << "Concurrent fade starts (repeat " << unsigned(repeats) << "): "
                  << starts[1] << '/' << starts[2] << '/' << starts[3] << std::endl;
        for (uint8_t id : {1, 2, 3})
            assert(starts[id] >= 20 && "each concurrent fade must repeatedly transmit, not starve");
        const auto frames = drain_controls(c);
        for (const auto &frame : frames)
            assert(frame[2] == newest[frame[1]] && "no stale pending repeat after the fade ends");
        assert(c.is_queue_empty());
    }
}

static void test_fade_rejection_budget_fairness()
{
    TestController c;
    c.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    test_start_advertise_result = 1;
    unsigned attempts[4] = {};
    unsigned first_light2_budget = 0;
    for (int tick = 0; tick < 800; ++tick)
    {
        for (uint8_t id : {1, 2, 3})
            c.queueCommand(id, c.single_control(id, {0xff}));
        const auto before = test_start_advertise_calls;
        c.loop();
        if (test_start_advertise_calls != before)
        {
            const auto &ad = test_advertisements.back();
            const auto frame = decode_control({ad.begin() + 7, ad.end()});
            if (frame[1] == 2 && attempts[2] == 0)
                first_light2_budget = attempts[1];
            ++attempts[frame[1]];
        }
        test_now += 10;
    }
    test_start_advertise_result = ESP_OK;
    assert(attempts[2] > 0 && attempts[3] > 0 && "rejected fades must not starve other lights");
    // New writes AFTER a drop legitimately get a new budget; don't cap total attempts.
    assert(first_light2_budget == 3 && "FAIRNESS: light 1 must exhaust its budget before light 2's first attempt");
}

static void test_single_replacement_group_barrier()
{
    // Unknown membership is not evidence of independence. A replacement must
    // not jump backward across an intervening broadcast, including scene ON.
    for (uint8_t repeats : {1, 3})
        for (uint8_t group : {0, 2})
            for (bool scene : {false, true})
            {
                TestController c;
                c.set_mesh_key({0x31, 0x32, 0x33, 0x34});
                c.set_repeat_count(repeats);
                c.queueCommand(1, c.single_control(1, {0xff}));
                if (scene) assert(c.send_group_scene(group, false, 50, {1, 2}));
                else assert(c.send_group(group, {0x00}, {}));
                c.queueCommand(1, c.single_control(1, {0x81}));
                const auto frames = drain_controls(c);
                assert(frames.size() == (scene ? 3u : 2u) * repeats);
                assert((frames[0][0] & 0x0f) == 3 && frames[0][3] == group);
                assert(frames[scene ? 2 : 1][1] == 1 && frames[scene ? 2 : 1][2] == 0x81);
                assert(frames.back()[1] == 1 && frames.back()[2] == 0x81);
            }
}

static void test_group_replacement_order()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.send_group(0, {0xff}, {1, 2, 3});
    controller.send_group(2, {0xff}, {1, 2});
    controller.send_group(0, {0x00}, {1, 2, 3});
    const auto frames = drain_controls(controller);
    assert(frames.size() == 2);
    assert(frames[0][3] == 2 && frames[0][4] == 0xff);
    assert(frames[1][3] == 0 && frames[1][4] == 0x00);
    bool lights[] = {false, false, false};
    for (const auto &frame : frames)
        for (int i = 0; i < 3; i++)
            if (frame[3] == 0 || (frame[3] == 2 && i < 2)) lights[i] = frame[4] != 0;
    assert(!lights[0] && !lights[1] && !lights[2]);
}

static void test_numbered_group_replacement_order()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.send_group(1, {0xff}, {1, 2});
    controller.send_group(2, {0xff}, {2, 3});
    controller.send_group(1, {0x00}, {1, 2});
    const auto frames = drain_controls(controller);
    assert(frames.size() == 2);
    assert(frames[0][3] == 2 && frames[0][4] == 0xff);
    assert(frames[1][3] == 1 && frames[1][4] == 0x00);
    bool lights[] = {false, false, false};
    for (const auto &frame : frames)
        for (int i = 0; i < 3; i++)
            if ((frame[3] == 1 && i < 2) || (frame[3] == 2 && i > 0)) lights[i] = frame[4] != 0;
    assert(!lights[0] && !lights[1] && lights[2]);
}

static void test_replaced_repeats_and_single_light()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.set_repeat_count(3);
    controller.send_group(0, {0xff}, {1, 2});
    controller.send_group(0, {0x00}, {1, 2});
    auto frames = drain_controls(controller);
    assert(frames.size() == 3);
    for (const auto &frame : frames) assert(frame[3] == 0 && frame[4] == 0);

    // Supersede an already-transmitted ON and its pending round-robin repeat.
    controller.send_group(0, {0xff}, {1, 2});
    controller.loop();
    esp_ble_gap_cb_param_t started{};
    started.adv_start_cmpl.status = ESP_BT_STATUS_SUCCESS;
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
    controller.send_group(0, {0x00}, {1, 2});
    frames = drain_controls(controller);
    assert(frames.size() == 3);
    for (const auto &frame : frames) assert(frame[3] == 0 && frame[4] == 0);

    // Distinct unreplaced commands still repeat in round-robin order.
    controller.set_repeat_count(2);
    controller.send_group(1, {0xff}, {1});
    controller.send_group(2, {0xff}, {2});
    frames = drain_controls(controller);
    assert(frames.size() == 4);
    assert(frames[0][3] == 1 && frames[1][3] == 2 && frames[2][3] == 1 && frames[3][3] == 2);

    controller.set_repeat_count(1);
    FastconLight bulb(1);
    bulb.set_controller(&controller);
    light::LightState state;
    bulb.setup_state(&state);
    bulb.write_state(&state);
    state.current_values.state = true;
    state.current_values.brightness = 0.5f;
    bulb.write_state(&state);
    state.current_values.state = false;
    bulb.write_state(&state);
    frames = drain_controls(controller);
    assert(frames.size() == 1);
    assert(frames[0][1] == 1 && frames[0][2] == 0);
}

class TestLight : public FastconLight
{
public:
    using FastconLight::FastconLight;
    using FastconLight::shown_;
};

static void test_color_in_flight_scope()
{
    // This branch previously checked the global active callback only. Exercise
    // active AND queued commands, with own/member colors retained in full.
    for (bool active : {true, false})
    {
        for (int source : {0, 1, 2, 3, 4}) // unrelated, own, member group, unrelated group, all
        {
            TestController controller;
            controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
            TestLight bulb(1), other(2), group(0), unrelated_group(0);
            light::LightState state, other_state;
            state.output = &bulb;
            other_state.output = &other;
            bulb.set_controller(&controller);
            other.set_controller(&controller);
            bulb.setup_state(&state);
            other.setup_state(&other_state);
            controller.register_light(&bulb);
            controller.register_light(&other);
            group.set_controller(&controller);
            group.set_group_id(1);
            group.add_member(&state);
            controller.register_group(&group);
            unrelated_group.set_controller(&controller);
            unrelated_group.set_group_id(2);
            unrelated_group.add_member(&other_state);
            controller.register_group(&unrelated_group);
            bulb.write_state(&state); // remember restored off color
            controller.clear_queue();
            if (source < 2)
            {
                const auto id = source == 0 ? 2 : 1;
                controller.queueCommand(id, controller.single_control(id, {0xff, 1, 2, 3, 0, 0}), [] {});
            }
            else
            {
                const uint8_t id = source == 2 ? 1 : source == 3 ? 2 : 0;
                controller.send_group(id, {0xff, 1, 2, 3, 0, 0}, source == 3 ? std::vector<uint8_t>{2} :
                                                                                         std::vector<uint8_t>{1}, [] {});
            }
            if (active)
                controller.loop(); // raw confirmed; start still pending
            assert(controller.color_in_flight(&group) == (source == 1 || source == 2 || source == 4));
            assert(controller.color_in_flight(&unrelated_group) == (source == 0 || source == 3 || source == 4));
            state.current_values.state = true;
            bulb.write_state(&state);
            assert(controller.queue_.back().light_id == 1);
            const auto data = decode_control(controller.queue_.back().data);
            const bool related = source == 1 || source == 2 || source == 4;
            assert(data[0] == (related ? 0x72 : 0x22) &&
                   "only this light's own or covering-group pending color can require full on");
        }
    }
}

static void test_color_scope_keeps_send_members()
{
    TestController controller;
    TestLight bulb(1), other(2), all(0);
    light::LightState state;
    state.output = &bulb;
    bulb.set_controller(&controller);
    other.set_controller(&controller);
    all.set_controller(&controller);
    all.set_group_id(0);
    all.add_member(&state); // UI mirrors a subset; the broadcast still covers all bulbs
    controller.queueCommand(2, controller.single_control(2, {0xff, 1, 2, 3, 0, 0}), [] {});
    assert(controller.color_in_flight(&all) && "group 0 overlaps all targets, not just declared mirrors");
    controller.clear_queue();
    controller.send_group(7, {0xff, 1, 2, 3, 0, 0}, {1}, [] {});
    assert(controller.color_in_flight(&bulb) && !controller.color_in_flight(&other) &&
           "send_group membership must be available without a registered group entity");
    controller.loop();
    controller.send_group(7, {0xff, 1, 2, 3, 0, 0}, {2}, [] {});
    assert(controller.color_in_flight(&bulb) && controller.color_in_flight(&other) &&
           "active and replacement commands retain their own membership snapshots");
}

static void test_short_group_on_remembers_brightness()
{
    for (int result : {0, 1, 2}) // success, rejected raw data, rejected start
    {
        TestController controller;
        controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
        controller.auto_raw_completion = false;
        TestLight bulb(1), unknown(2), group(0);
        light::LightState state, unknown_state, group_state;
        state.output = &bulb;
        unknown_state.output = &unknown;
        group_state.output = &group;
        bulb.setup_state(&state);
        unknown.setup_state(&unknown_state);
        group.setup_state(&group_state);
        bulb.set_controller(&controller);
        unknown.set_controller(&controller);
        group.set_controller(&controller);
        group.set_group_id(1);
        group.add_member(&state);
        group.add_member(&unknown_state);
        controller.register_light(&bulb);
        controller.register_light(&unknown);
        controller.register_group(&group);
        state.current_values.brightness = 0.25f;
        state.current_values.red = 0;
        state.remote_values = state.current_values;
        bulb.write_state(&state);
        unknown.write_state(&unknown_state);
        unknown.shown_.clear(); // no confirmed color baseline for this bulb
        controller.clear_queue();
        group_state.current_values.brightness = 0.75f;
        group_state.remote_values = group_state.current_values;
        group.write_state(&group_state); // restore group baseline without broadcasting
        const auto before = bulb.shown_;
        group_state.current_values.state = true;
        group_state.remote_values = group_state.current_values;
        group.write_state(&group_state);
        assert(controller.queue_.size() == 1);
        const auto command = decode_control(controller.queue_.front().data);
        assert(command[0] == 0x43 && "plain group on must be short");
        bulb.write_state(&state); // adapter LightCall::perform does not invoke write_state
        unknown.write_state(&unknown_state);
        assert(controller.queue_.size() == 1 && bulb.shown_ == before);
        assert(!controller.color_in_flight(&bulb) && "short brightness callback is not a pending color");
        controller.loop();
        esp_ble_gap_cb_param_t raw{}, started{};
        raw.adv_data_raw_cmpl.status = result == 1 ? 1 : ESP_BT_STATUS_SUCCESS;
        started.adv_start_cmpl.status = result == 2 ? 1 : ESP_BT_STATUS_SUCCESS;
        controller.gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &raw);
        assert(bulb.shown_ == before && "raw completion alone cannot update baseline");
        controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
        auto expected = before;
        if (result == 0)
            expected[0] = command[4] & 0x7f;
        assert(bulb.shown_ == expected && "confirmed short group on must remember brightness, not group color");
        assert(unknown.shown_.empty() && "short on cannot invent an unknown color baseline");
        if (result == 0)
        {
            state.current_values.state = false;
            bulb.write_state(&state);
            state.current_values.state = true;
            bulb.write_state(&state);
            assert(decode_control(controller.queue_.back().data)[0] == 0x22 &&
                   "plain member off/on after confirmed short group on must stay short");
        }
    }
}

static void test_config_immediate_failure_retry()
{
    TestController controller;
    controller.set_repeat_count(1);
    int sent = 0;
    controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++sent; });
    const auto starts = test_start_advertise_calls;
    test_advertise_result = 1;
    controller.loop();
    assert(sent == 0 && controller.queue_.size() == 1 && "immediate config failure retains command");
    assert(test_start_advertise_calls == starts);
    const auto configs = test_advertisements.size();
    for (int i = 0; i < 10; i++) controller.loop();
    assert(test_advertisements.size() == configs && "config retries are paced");
    test_now += 1000;
    controller.loop();
    assert(test_advertisements.size() == configs + 1 && controller.queue_.size() == 1 && sent == 0);
    test_advertise_result = ESP_OK;
    controller.loop();
    assert(test_start_advertise_calls == starts);
    test_now += 1000;
    const auto frames = drain_controls(controller);
    assert(frames.size() == 1 && sent == 1);

    // A permanently rejected payload must exhaust the same three-attempt budget
    // as rejected starts, including provisional repeats, without starving light 2.
    for (int repeat : {1, 3})
    {
        TestController capped;
        capped.set_mesh_key({0x31, 0x32, 0x33, 0x34});
        capped.set_repeat_count(repeat);
        int dropped_sent = 0;
        capped.queueCommand(1, capped.single_control(1, {0xff}), [&] { ++dropped_sent; });
        capped.queueCommand(2, capped.single_control(2, {0xff}));
        test_advertise_result = 1;
        for (int attempt = 0; attempt < 3; ++attempt)
        {
            capped.loop();
            test_now += 250;
        }
        assert(capped.queue_.size() == 1 && capped.queue_.front().light_id == 2 &&
               "raw-config rejections must drop the failed command and its repeats at the cap");
        test_advertise_result = ESP_OK;
        const auto later = drain_controls(capped);
        assert(later.size() == static_cast<size_t>(repeat) && later.front()[1] == 2 && dropped_sent == 0);
    }
}

static void test_config_async_rejection_cap()
{
    for (bool start_first : {false, true})
    {
        TestController controller;
        controller.auto_raw_completion = false;
        controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
        controller.set_repeat_count(3);
        int sent = 0;
        controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++sent; });
        controller.queueCommand(2, controller.single_control(2, {0xff}));
        // Mix synchronous raw, synchronous start, and asynchronous raw failures.
        test_advertise_result = 1;
        controller.loop();
        test_advertise_result = ESP_OK;
        test_now += 250;
        test_start_advertise_result = 1;
        controller.loop();
        esp_ble_gap_cb_param_t complete{};
        controller.gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &complete);
        test_start_advertise_result = ESP_OK;
        test_now += 250;
        controller.loop();
        esp_ble_gap_cb_param_t raw{};
        raw.adv_data_raw_cmpl.status = 1;
        if (start_first)
            controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &complete);
        controller.gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &raw);
        if (!start_first)
            controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &complete);
        assert(controller.queue_.size() == 1 && controller.queue_.front().light_id == 2 && sent == 0 &&
               "raw failures and start failures must share one rejection cap");
        controller.auto_raw_completion = true;
        const auto frames = drain_controls(controller);
        assert(frames.size() == 3 && frames.front()[1] == 2 && sent == 0);
    }
}

static void test_config_and_start_rejection_share_attempt()
{
    TestController controller;
    controller.auto_raw_completion = false;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.queueCommand(1, controller.single_control(1, {0xff}));
    controller.queueCommand(2, controller.single_control(2, {0xff}));
    test_start_advertise_result = 1;
    controller.loop();
    esp_ble_gap_cb_param_t raw{};
    raw.adv_data_raw_cmpl.status = 1;
    controller.gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &raw);
    assert(controller.queue_.front().start_rejections == 1 &&
           "two failed operations in one advertisement consume one attempt, not two");
    test_start_advertise_result = ESP_OK;
    test_advertise_result = 1;
    test_now += 250;
    controller.loop();
    assert(controller.queue_.front().light_id == 1 && controller.queue_.front().start_rejections == 2);
    test_now += 250;
    controller.loop();
    assert(controller.queue_.size() == 1 && controller.queue_.front().light_id == 2);
    test_advertise_result = ESP_OK;
    controller.auto_raw_completion = true;
    const auto frames = drain_controls(controller);
    assert(frames.size() == 1 && frames.front()[1] == 2);
}

static void test_config_async_failure_no_sent()
{
    for (bool start_first : {false, true})
    {
        TestController controller;
        controller.auto_raw_completion = false;
        TestLight bulb(1);
        bulb.set_controller(&controller);
        light::LightState state;
        bulb.setup_state(&state);
        state.current_values.red = 0;
        bulb.write_state(&state);
        const auto before = bulb.shown_;
        state.current_values.state = true;
        state.current_values.red = 1;
        bulb.write_state(&state);
        assert(controller.queue_.size() == 1);
        int sent = 0;
        auto &cmd = controller.queue_.front();
        auto color_sent = cmd.on_sent;
        assert(color_sent);
        cmd.on_sent = [&] { ++sent; color_sent(); };
        controller.loop();
        esp_ble_gap_cb_param_t raw{};
        raw.adv_data_raw_cmpl.status = 1;
        esp_ble_gap_cb_param_t started{};
        if (start_first)
        {
            controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
            assert(sent == 0 && bulb.shown_ == before);
        }
        controller.gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &raw);
        if (!start_first)
            controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
        assert(sent == 0 && "rejected payload must not trigger on_sent");
        assert(bulb.shown_ == before && "rejected payload must not change sent-color cache");
        assert(controller.queue_.size() == 1 && "asynchronous config failure retains command");
        controller.auto_raw_completion = true;
        const auto frames = drain_controls(controller);
        assert(frames.size() == 1 && sent == 1 && bulb.shown_ != before);
    }
}

static void test_start_rejection_missing_raw_completion()
{
    const auto saved_now = test_now;
    test_now = UINT32_MAX - 100; // exercise unsigned elapsed time across millis() wrap
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.auto_raw_completion = false;
    int dropped_sent = 0;
    controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++dropped_sent; });
    controller.queueCommand(2, controller.single_control(2, {0xff}));
    test_start_advertise_result = 1;
    const auto starts = test_start_advertise_calls;
    const auto stops = test_stop_advertising_calls;
    for (int attempt = 0; attempt < 3; ++attempt)
    {
        controller.loop();
        assert(test_start_advertise_calls == starts + attempt + 1);
        test_now += 999;
        controller.loop();
        assert(test_start_advertise_calls == starts + attempt + 1 && "wait must allow a late raw completion");
        test_now += 1;
        controller.loop();
        assert(!controller.queue_.empty() &&
               (attempt < 2 ? controller.queue_.front().light_id == 1 : controller.queue_.front().light_id == 2) &&
               "lost raw completion after synchronous start rejection must expire and obey the cap");
        // A completion arriving after expiry cannot run the old callback.
        esp_ble_gap_cb_param_t late{};
        controller.gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &late);
        assert(dropped_sent == 0);
        test_now += 250;
    }
    assert(test_stop_advertising_calls == stops && "rejected start needs no stop event for recovery");
    test_start_advertise_result = ESP_OK;
    controller.auto_raw_completion = true;
    const auto frames = drain_controls(controller);
    assert(frames.size() == 1 && frames.front()[1] == 2 && dropped_sent == 0);
    test_now = saved_now;
}

static void test_late_raw_completion_after_retry()
{
    for (int repeat : {1, 3})
    {
        TestController controller;
        controller.auto_raw_completion = false;
        controller.set_repeat_count(repeat);
        controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
        int sent = 0;
        controller.queueCommand(1, controller.single_control(1, {0xff, 1, 2, 3, 0, 0}), [&] { ++sent; });
        controller.queueCommand(2, controller.single_control(2, {0xff}));
        const auto configs = test_advertisements.size();
        const auto starts = test_start_advertise_calls;

        // A: raw accepted, start synchronously rejected, raw completion delayed.
        test_start_advertise_result = 1;
        controller.loop();
        test_now += 1000;
        controller.loop();
        assert(controller.queue_.front().start_rejections == 1 && sent == 0);
        test_now += 249;
        controller.loop();
        assert(test_advertisements.size() == configs + 1 && "timeout retry must respect the backoff");
        test_now += 1;
        test_start_advertise_result = ESP_OK;
        controller.loop(); // B: raw and start requests accepted.
        assert(test_advertisements.size() == configs + 2 && test_start_advertise_calls == starts + 2);

        esp_ble_gap_cb_param_t old_raw{}, failed_raw{}, started{};
        failed_raw.adv_data_raw_cmpl.status = 1;
        controller.gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &old_raw);
        controller.gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &failed_raw);
        controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
        assert(sent == 0 && "A's delayed raw success must not hide B's raw failure or confirm its color");
        assert(controller.queue_.front().light_id == 1 && controller.queue_.front().start_rejections == 2 &&
               "B's raw failure must consume exactly one more attempt under the shared cap");

        // Stop B normally, then reject C's raw request to exhaust the same cap.
        test_now += 250;
        controller.loop();
        test_now += 10;
        controller.loop();
        test_advertise_result = 1;
        controller.loop();
        assert(test_advertisements.size() == configs + 3 && test_start_advertise_calls == starts + 2);
        assert(controller.queue_.size() == 1 && controller.queue_.front().light_id == 2 &&
               "the cap must remove the failed command and provisional repeats, releasing the later light");
        test_advertise_result = ESP_OK;
        controller.auto_raw_completion = true;
        const auto frames = drain_controls(controller);
        assert(frames.size() == static_cast<size_t>(repeat) && frames.front()[1] == 2);
        assert(sent == 0 && controller.is_queue_empty());
    }
}

static void test_start_persistent_rejection()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    const auto first = controller.single_control(1, {0xff});
    const auto second = controller.single_control(2, {0xff});
    controller.queueCommand(1, first);
    controller.queueCommand(2, second);
    test_start_advertise_result = 1;
    const auto starts = test_start_advertise_calls;
    const auto configs = test_advertisements.size();
    for (int i = 0; i < 100; i++)
    {
        controller.loop();
        test_now += 10;
    }
    test_start_advertise_result = ESP_OK;
    assert(test_start_advertise_calls - starts <= 4 && "start rejections must be paced at 250ms or slower");
    unsigned first_attempts = 0, second_attempts = 0;
    for (size_t i = configs; i < test_advertisements.size(); i++)
    {
        const auto &ad = test_advertisements[i];
        const std::vector<uint8_t> payload(ad.begin() + 7, ad.end());
        first_attempts += payload == first;
        second_attempts += payload == second;
    }
    assert(first_attempts > 0 && first_attempts <= 4 && second_attempts > 0 &&
           "persistent rejection must give the later command a start attempt");
}

static void test_start_single_rejection_paced_recovery()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    int sent = 0;
    controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++sent; });
    test_start_advertise_result = 1;
    const auto starts = test_start_advertise_calls;
    controller.loop();
    test_start_advertise_result = ESP_OK;
    test_now += 10;
    controller.loop();
    assert(test_start_advertise_calls == starts + 1 && sent == 0 && "single rejected start must back off");
    test_now += 250;
    const auto frames = drain_controls(controller);
    assert(frames.size() == 1 && frames[0][1] == 1 && sent == 1 && "retry sends exactly once");
}

static void test_group_scene_preeffect_drop_drops_scene()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.set_repeat_count(1);
    assert(controller.send_group_scene(1, false, 50, {0x22}, {1, 2}));
    assert(controller.queue_.size() == 2);
    const auto on = controller.queue_[0].data;
    const auto scene = controller.queue_[1].data;
    const auto configs = test_advertisements.size();
    test_start_advertise_result = 1;
    for (int i = 0; i < 3; i++) {
        controller.loop();
        test_now += 250;
    }
    test_start_advertise_result = ESP_OK;
    assert(controller.queue_.empty() && "dropped group pre-effect must also drop its scene");
    for (size_t i = configs; i < test_advertisements.size(); i++) {
        const auto &ad = test_advertisements[i];
        assert(std::vector<uint8_t>(ad.begin() + 7, ad.end()) == on);
    }
    controller.queueCommand(3, controller.single_control(3, {0xff}));
    const auto frames = drain_controls(controller);
    assert(frames.size() == 1 && frames[0][1] == 3 && controller.queue_.empty());
    for (size_t i = configs; i < test_advertisements.size(); i++) {
        const auto &ad = test_advertisements[i];
        assert(std::vector<uint8_t>(ad.begin() + 7, ad.end()) != scene);
    }
}

static void test_start_mixed_failures_accumulate()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.set_repeat_count(1);
    int sent = 0;
    controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++sent; });
    test_start_advertise_result = 1;
    for (int i = 0; i < 2; i++) {
        controller.loop();
        test_now += 250;
    }
    assert(controller.queue_.size() == 1);
    test_start_advertise_result = ESP_OK;
    controller.loop();
    esp_ble_gap_cb_param_t failed{};
    failed.adv_start_cmpl.status = 1;
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &failed);
    assert(controller.queue_.empty() && sent == 0 &&
           "raw and all start failures must consume the same three-attempt budget");
}

static void test_start_failure_retry()
{
    for (int repeat : {1, 2})
    {
        TestController controller;
        controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
        controller.set_repeat_count(repeat);
        int sent = 0;
        controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++sent; });
        test_start_advertise_result = 1;
        controller.loop();
        test_start_advertise_result = ESP_OK;
        assert(controller.queue_.size() == 1 && controller.queue_.front().sends_left == repeat);
        const auto frames = drain_controls(controller);
        assert(frames.size() == static_cast<size_t>(repeat) && sent == repeat);
    }
}

static void test_async_start_failure_retry()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    int sent = 0;
    controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++sent; });
    controller.loop();
    esp_ble_gap_cb_param_t failed{};
    failed.adv_start_cmpl.status = 1;
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &failed);
    assert(sent == 0 && controller.queue_.size() == 1);
    const auto frames = drain_controls(controller);
    assert(frames.size() == 1 && sent == 1);
}

static void test_key_change_inflight_completion()
{
    for (bool reject : {false, true})
    {
        for (bool failure : {true, false})
        {
            test_preferences.clear();
            TestController controller;
            controller.set_preference_key(1);
            controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
            controller.setup();
            int sent = 0;
            const auto original = controller.single_control(1, {0xff});
            controller.queueCommand(1, original, [&] { ++sent; });
            const auto starts = test_start_advertise_calls;
            controller.loop();
            assert(test_start_advertise_calls == starts + 1);
            test_storage_ok = !reject;
            const bool applied = controller.apply_mesh_key("31323335");
            test_storage_ok = true;
            assert(applied == !reject);
            esp_ble_gap_cb_param_t complete{};
            complete.adv_start_cmpl.status = failure ? 1 : ESP_BT_STATUS_SUCCESS;
            controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &complete);
            if (!reject)
            {
                assert(sent == 0 && controller.queue_.empty());
                controller.loop();
                assert(test_start_advertise_calls == starts + 1);
            }
            else if (failure)
            {
                assert(sent == 0 && controller.queue_.size() == 1 && controller.queue_.front().data == original);
                controller.loop();
                assert(test_start_advertise_calls == starts + 2);
            }
            else
                assert(sent == 1);
        }
    }
}

static void test_failed_inflight_newer_wins()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    int old_sent = 0, new_sent = 0;
    controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++old_sent; });
    controller.loop();
    controller.queueCommand(1, controller.single_control(1, {0x00}), [&] { ++new_sent; });
    esp_ble_gap_cb_param_t failed{};
    failed.adv_start_cmpl.status = 1;
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &failed);
    const auto frames = drain_controls(controller);
    assert(frames.size() == 1 && frames[0][2] == 0 && old_sent == 0 && new_sent == 1);
}

static void test_async_repeat_and_group_supersession()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.set_repeat_count(2);
    int sent = 0;
    controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++sent; });
    controller.loop();
    esp_ble_gap_cb_param_t failed{};
    failed.adv_start_cmpl.status = 1;
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &failed);
    assert(controller.queue_.size() == 1 && controller.queue_.front().sends_left == 2);
    auto frames = drain_controls(controller);
    assert(frames.size() == 2 && sent == 2);

    controller.queueCommand(1, controller.single_control(1, {0xff}), [&] { ++sent; });
    controller.loop();
    controller.send_group(0, {0x00}, {1});
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &failed);
    frames = drain_controls(controller);
    assert(frames.size() == 2 && frames[0][3] == 0 && frames[0][4] == 0 && sent == 2);
}

static void test_failed_command_capacity()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.set_max_queue_size(3);
    controller.queueCommand(1, controller.single_control(1, {0xff}));
    controller.loop();
    controller.queueCommand(2, controller.single_control(2, {0xff}));
    controller.queueCommand(3, controller.single_control(3, {0xff}));
    controller.queueCommand(4, controller.single_control(4, {0xff}));
    assert(controller.queue_.size() == 3);
    esp_ble_gap_cb_param_t failed{};
    failed.adv_start_cmpl.status = 1;
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &failed);
    assert(controller.queue_.size() == 3);
    assert(controller.queue_[0].light_id == 2 && controller.queue_[1].light_id == 3 &&
           controller.queue_[2].light_id == 4);
}

static void test_failed_group_newer_member_single()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.send_group(1, {0xff}, {2, 3});
    controller.loop();
    esp_ble_gap_cb_param_t failed{};
    failed.adv_start_cmpl.status = 1;
    // A newer single to a group member does not supersede a failed in-flight group (the group
    // still applies to the other members): the group is retained ahead of it and both send in
    // chronological order.
    controller.queueCommand(2, controller.single_control(2, {0x80}));
    controller.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &failed);
    assert(controller.queue_.size() == 2 && controller.queue_[0].light_id != 2 &&
           controller.queue_[1].light_id == 2);
    const auto frames = drain_controls(controller);
    assert(frames.size() == 2 && frames[0][3] == 1 && frames[0][4] == 0xff &&
           frames[1][1] == 2 && frames[1][2] == 0x80);
}

static void test_scan_defers_control()
{
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    controller.tracker_ = &tracker;
    controller.discovery_.phase = DiscoveryPhase::DONE;
    // The deferral guard reads discovery_io_ directly; scanner transitions are covered by the scanner tests.
    controller.discovery_io_ = TestController::DiscoveryIO::SCAN;
    controller.queueCommand(1, controller.single_control(1, {0xff}));
    const auto calls = test_start_advertise_calls;
    controller.loop();
    assert(test_start_advertise_calls == calls && controller.queue_.size() == 1);
    controller.discovery_io_ = TestController::DiscoveryIO::REST;
    controller.discovery_io_started_ = test_now;
    const auto frames = drain_controls(controller);
    assert(frames.size() == 1);
}

static void begin_stop_test(TestController &c)
{
    test_stop_advertising_calls = 0;
    test_stop_advertising_result = ESP_OK;
    c.auto_stop_completion = false;
    c.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    c.queueCommand(1, c.single_control(1, {0xff}));
    c.loop();
    esp_ble_gap_cb_param_t started{};
    c.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
    test_now += 50;
    c.loop();
}

static void stop_complete(TestController &c, int status)
{
    esp_ble_gap_cb_param_t p{};
    p.adv_stop_cmpl.status = status;
    c.gap_event_handler(ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT, &p);
}

static void test_stop_rejection_bounded_failure()
{
    for (uint8_t repeats : {1, 3})
        for (bool missing_raw : {false, true})
            for (int mode : {0, 1, 2}) // immediate errors, mixed, accepted with no callback
            {
                test_stop_advertising_calls = 0;
                test_stop_advertising_result = ESP_OK;
                TestController c;
                c.set_mesh_key({0x31, 0x32, 0x33, 0x34});
                c.set_repeat_count(repeats);
                c.auto_stop_completion = false;
                c.auto_raw_completion = !missing_raw;
                unsigned sent = 0;
                c.queueCommand(1, c.single_control(1, {0xff}), [&] { ++sent; });
                c.queueCommand(2, c.single_control(2, {0xff}), [&] { ++sent; });
                const auto starts = test_start_advertise_calls;
                c.loop();
                for (int tick = 0; tick < 6000; ++tick)
                {
                    test_stop_advertising_result = mode == 0 || (mode == 1 && test_stop_advertising_calls % 2 == 0) ? 1 : ESP_OK;
                    test_now += 10;
                    c.loop();
                }
                std::cout << "Stop watchdog (mode " << mode << ", repeat " << unsigned(repeats)
                          << ", missing raw " << missing_raw << "): " << test_stop_advertising_calls
                          << " requests in 60000 simulated ms" << std::endl;
                assert(test_stop_advertising_calls == 24 && "immediate errors and accepted stops share one bounded budget");
                assert(test_start_advertise_calls == starts + 1 && "unknown radio state must never start another transmission");
                assert(c.warning && !c.ready() && c.is_queue_empty() && "report failure and discard blocked commands, not queue them forever");
                assert(!c.queueCommand(3, c.single_control(3, {0xff})) && "new control writes are rejected while radio state is unknown");
                assert(!c.send_group_scene(2, false, 50, {1, 2}));
                const auto sent_before = sent;
                esp_ble_gap_cb_param_t late{};
                c.gap_event_handler(ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT, &late);
                c.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &late);
                assert(sent == sent_before && "a discarded command cannot report sent on a late callback");
                stop_complete(c, 1);
                assert(c.warning && !c.ready());
                stop_complete(c, 0); // Only a confirmed stop can recover without reboot.
                assert(!c.warning && c.ready() && c.adv_state_ == TestController::AdvertiseState::GAP);
                c.auto_stop_completion = true;
                c.auto_raw_completion = true;
                test_stop_advertising_result = ESP_OK;
                c.queueCommand(3, c.single_control(3, {0x81}));
                c.queueCommand(3, c.single_control(3, {0x82}));
                const auto frames = drain_controls(c);
                assert(frames.size() == repeats);
                for (const auto &frame : frames)
                    assert(frame[1] == 3 && frame[2] == 0x82 && "recovery sends only new, newest writes; no discarded commands replay");
                assert(c.is_queue_empty() && sent == sent_before);
            }
    test_stop_advertising_calls = 0;
    test_stop_advertising_result = ESP_OK;
}

static void test_stop_transient_rejection_queue_recovery()
{
    for (uint32_t start : {100u, UINT32_MAX - 1000u})
    {
        test_now = start;
        test_stop_advertising_calls = 0;
        test_stop_advertising_result = ESP_OK;
        TestController c;
        c.set_mesh_key({0x31, 0x32, 0x33, 0x34});
        c.queueCommand(1, c.single_control(1, {0xff}));
        c.queueCommand(2, c.single_control(2, {0x81}));
        const auto starts = test_start_advertise_calls;
        c.loop();
        test_stop_advertising_result = 1;
        for (int tick = 0; tick < 205; ++tick) { test_now += 10; c.loop(); }
        assert(test_stop_advertising_calls == 9 && test_start_advertise_calls == starts + 1);
        assert(c.get_queue_size() == 1 && !c.warning);
        c.queueCommand(2, c.single_control(2, {0x82}));
        test_stop_advertising_result = ESP_OK;
        const auto frames = drain_controls(c);
        assert(frames.size() == 1 && frames[0][1] == 2 && frames[0][2] == 0x82);
        assert(c.is_queue_empty() && c.ready() && !c.warning);
    }
    test_stop_advertising_calls = 0;
}

static void test_stop_rejection_blocks_discovery()
{
    for (bool steady : {false, true})
    {
        test_preferences.clear();
        test_stop_advertising_calls = 0;
        test_stop_advertising_result = ESP_OK;
        TestController c;
        esp32_ble_tracker::ESP32BLETracker tracker;
        prepare(c, tracker);
        // FACTORY is the live in-discovery phase after the recovery WAKE rounds
        // were removed: the interlock must suspend the bounded factory window.
        c.discovery_.phase = steady ? DiscoveryPhase::DONE : DiscoveryPhase::FACTORY;
        c.discovery_.candidate = 123;
        c.discovery_.count = steady ? 1 : 0;
        c.discovery_.bulbs[0].claimed = steady;
        c.discovery_.bulbs[0].light_id = 1;
        c.auto_stop_completion = false;
        if (steady) c.queueCommand(1, c.single_control(1, {0xff}));
        const auto starts = test_start_advertise_calls;
        c.loop();
        test_stop_advertising_result = 1;
        for (int tick = 0; tick < 6000; ++tick) { test_now += 10; c.loop(); tracker.tick(c); }
        assert(test_stop_advertising_calls == 24 && c.warning && !c.ready());
        assert(tracker.starts == 0 && test_start_advertise_calls == starts + 1);
        assert(c.discovery_.candidate == 123 && c.is_queue_empty() && "unknown advertiser must not scan, advance discovery, or queue more probes");
        // A key change must not bypass the failed-radio interlock.
        assert(c.apply_mesh_key("31323334"));
        for (int tick = 0; tick < 2000; ++tick) { test_now += 10; c.loop(); tracker.tick(c); }
        assert(!c.ready() && tracker.starts == 0 && c.is_queue_empty());
        assert(test_start_advertise_calls == starts + 1 && test_stop_advertising_calls == 24);
        stop_complete(c, 0);
        assert(!c.warning);
        c.auto_stop_completion = true;
        test_stop_advertising_result = ESP_OK;
        round(c, tracker);
        assert(tracker.starts > 0 && !c.warning && "discovery resumes only after confirmed stop");
    }
    test_stop_advertising_calls = 0;
    test_stop_advertising_result = ESP_OK;
}

static void test_stop_failed_completion()
{
    TestController c;
    begin_stop_test(c);
    c.queueCommand(2, c.single_control(2, {0xff}));
    const auto starts = test_start_advertise_calls;
    stop_complete(c, 1);
    assert(c.adv_state_ != TestController::AdvertiseState::GAP && c.adv_state_ != TestController::AdvertiseState::IDLE);
    test_now += 250; c.loop();
    assert(test_stop_advertising_calls == 2 && test_start_advertise_calls == starts);
    stop_complete(c, 0);
    assert(c.adv_state_ == TestController::AdvertiseState::GAP);
    test_now += 10; c.loop(); c.loop();
    assert(test_start_advertise_calls == starts + 1);
    test_stop_advertising_result = ESP_OK; test_stop_advertising_calls = 0;
}

static void test_stop_missing_completion()
{
    TestController c;
    begin_stop_test(c);
    for (int i = 0; i < 500; i++) { test_now += 10; c.loop(); }
    assert(test_stop_advertising_calls == 21);
    stop_complete(c, 0);
    assert(c.adv_state_ == TestController::AdvertiseState::GAP);
    test_stop_advertising_result = ESP_OK; test_stop_advertising_calls = 0;
}

static void test_stop_immediate_failure()
{
    TestController c;
    test_stop_advertising_calls = 0; test_stop_advertising_result = ESP_OK;
    c.auto_stop_completion = false;
    c.queueCommand(1, c.single_control(1, {0xff})); c.loop();
    test_stop_advertising_result = 1;
    for (int i = 0; i < 205; i++) { test_now += 10; c.loop(); }
    assert(test_stop_advertising_calls == 9);
    assert(c.adv_state_ == TestController::AdvertiseState::STOPPING);
    test_stop_advertising_result = ESP_OK;
    test_now += 250; c.loop(); stop_complete(c, 0);
    assert(c.adv_state_ == TestController::AdvertiseState::GAP);
    test_stop_advertising_result = ESP_OK; test_stop_advertising_calls = 0;
}

static void test_stop_attempt_cap()
{
    TestController c;
    begin_stop_test(c);
    for (int i = 0; i < 24; i++) { stop_complete(c, 1); test_now += 250; c.loop(); }
    assert(test_stop_advertising_calls == 24 && c.warning && !c.ready() && c.is_queue_empty());
    stop_complete(c, 0);
    assert(c.adv_state_ == TestController::AdvertiseState::GAP && !c.warning);
    test_stop_advertising_result = ESP_OK; test_stop_advertising_calls = 0;
}

static void test_telemetry_scan_defers_to_inflight_control()
{
    test_stop_advertising_calls = 0;
    test_stop_advertising_result = ESP_OK;
    TestController c;
    esp32_ble_tracker::ESP32BLETracker tracker;
    prepare(c, tracker);
    c.set_repeat_count(1);
    c.discovery_.phase = DiscoveryPhase::DONE;
    c.discovery_stopped_ = false;
    c.discovery_.count = 1;
    c.discovery_.bulbs[0].light_id = 1;
    c.discovery_.bulbs[0].claimed = 1;
    c.discovery_io_ = TestController::DiscoveryIO::SEND;
    c.loop();
    assert(c.discovery_io_ == TestController::DiscoveryIO::REST);
    test_now += 9990;
    c.queueCommand(1, c.single_control(1, {0xff}));
    const auto started = test_now;
    c.loop();
    assert(c.adv_state_ == TestController::AdvertiseState::ADVERTISING);
    uint32_t first_stop = 0;
    bool overlap = false;
    for (int i = 0; i < 100 && tracker.starts == 0; i++) {
        test_now += 10;
        c.loop();
        tracker.tick(c);
        if (!first_stop && test_stop_advertising_calls) first_stop = test_now;
        if ((c.discovery_io_ == TestController::DiscoveryIO::SCAN ||
             c.discovery_io_ == TestController::DiscoveryIO::STOPPING) &&
            (c.adv_state_ == TestController::AdvertiseState::ADVERTISING ||
             c.adv_state_ == TestController::AdvertiseState::STOPPING)) overlap = true;
        // Continue past an incorrectly early scan to capture the actual stop request.
        if (tracker.starts && !first_stop) {
            for (int j = 0; j < 40 && !first_stop; j++) {
                test_now += 10; c.loop(); tracker.tick(c);
                if (test_stop_advertising_calls) first_stop = test_now;
            }
        }
    }
    assert(first_stop && first_stop - started == 50);
    assert(!overlap);
    assert(tracker.starts == 1 && c.discovery_io_ == TestController::DiscoveryIO::SCAN);
    assert(c.adv_state_ == TestController::AdvertiseState::IDLE && c.is_queue_empty());
    // Commands arriving during a legitimate scan wait for the scanner to finish.
    c.queueCommand(2, c.single_control(2, {0xff}));
    c.loop();
    assert(!c.is_queue_empty() && c.adv_state_ == TestController::AdvertiseState::IDLE);

    // A command already queued on the exact due tick wins over a new scan.
    TestController queued;
    esp32_ble_tracker::ESP32BLETracker queued_tracker;
    prepare(queued, queued_tracker);
    queued.set_repeat_count(1);
    queued.discovery_.phase = DiscoveryPhase::DONE;
    queued.discovery_stopped_ = false;
    queued.discovery_.count = 1;
    queued.discovery_.bulbs[0].light_id = 1;
    queued.discovery_.bulbs[0].claimed = 1;
    queued.discovery_io_ = TestController::DiscoveryIO::SEND;
    queued.loop();
    test_now += 10000;
    queued.queueCommand(1, queued.single_control(1, {0xff}));
    queued.loop();
    assert(queued_tracker.starts == 0 && queued.adv_state_ == TestController::AdvertiseState::ADVERTISING);
    test_stop_advertising_calls = 0;
    test_stop_advertising_result = ESP_OK;
}

static void test_fresh_done_keeps_passive_telemetry()
{
    test_preferences.clear();
    test_advertisements.clear();
    TestController c;
    esp32_ble_tracker::ESP32BLETracker tracker;
    prepare(c, tracker, 1);
    const std::vector<uint8_t> factory{0x4e, 1, 2, 3, 0xe8, 0x70, 0x72, 0xf2, 0xe7, 0x70,
                                       0x2a, 0xa8, DEFAULT_ENCRYPT_KEY[0], DEFAULT_ENCRYPT_KEY[1],
                                       DEFAULT_ENCRYPT_KEY[2], DEFAULT_ENCRYPT_KEY[3]};
    round(c, tracker, factory);
    assert(c.discovery_.count == 1 && !c.discovery_.bulbs[0].claimed);
    round(c, tracker, state_heartbeat(c.mesh_key_, 1, 0xff));
    assert(c.discovery_.phase == DiscoveryPhase::DONE && c.discovery_.bulbs[0].claimed);
    // Allow the existing completion group command to drain before measuring telemetry.
    for (int i = 0; i < 1000 && (!c.is_queue_empty() || c.adv_state_ != TestController::AdvertiseState::IDLE); i++) {
        test_now += 10;
        c.loop();
        tracker.tick(c);
    }
    assert(c.is_queue_empty() && c.adv_state_ == TestController::AdvertiseState::IDLE);
    const auto scans_before = tracker.starts;
    const auto ads_before = test_advertisements.size();
    for (int i = 0; i < 6000; i++) {
        test_now += 10;
        c.loop();
        tracker.tick(c);
    }
    assert(tracker.starts - scans_before >= 3);
    assert(test_advertisements.size() == ads_before);
}

static void test_mixed_telemetry_matches_registered_lights()
{
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight slot(0), explicit_light(3);
    light::LightState slot_state, explicit_state;
    slot_state.output = &slot;
    explicit_state.output = &explicit_light;
    slot.setup_state(&slot_state);
    explicit_light.setup_state(&explicit_state);
    slot.set_controller(&controller);
    explicit_light.set_controller(&controller);
    slot.set_slot(1);
    slot.bind_slot(2);
    controller.register_light(&slot);
    controller.register_light(&explicit_light);
    controller.set_discovery(&tracker, 1, 30);
    controller.tracker_ = &tracker;
    controller.mesh_key_ = {0x31, 0x32, 0x33, 0x34};
    controller.discovery_.phase = DiscoveryPhase::DONE;
    const auto ads_before = test_advertisements.size();

    receive(controller, state_heartbeat(controller.mesh_key_, 5, 0xff));
    assert(!slot_state.current_values.is_on() && !explicit_state.current_values.is_on());
    assert(controller.is_queue_empty() && test_advertisements.size() == ads_before);

    receive(controller, state_heartbeat(controller.mesh_key_, 2, 0xff));
    assert(slot_state.current_values.is_on() && !explicit_state.current_values.is_on());
    slot.write_state(&slot_state);
    assert(controller.is_queue_empty() && test_advertisements.size() == ads_before);

    receive(controller, state_heartbeat(controller.mesh_key_, 3, 0xff));
    assert(slot_state.current_values.is_on() && explicit_state.current_values.is_on());
    explicit_light.write_state(&explicit_state);
    assert(controller.is_queue_empty() && test_advertisements.size() == ads_before);
}

static void test_explicit_key_telemetry_matches_registered_lights()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    FastconLight first(2), second(3);
    light::LightState first_state, second_state;
    first_state.output = &first;
    second_state.output = &second;
    first.setup_state(&first_state);
    second.setup_state(&second_state);
    first.set_controller(&controller);
    second.set_controller(&controller);
    controller.register_light(&first);
    controller.register_light(&second);
    const auto ads_before = test_advertisements.size();

    receive(controller, state_heartbeat(controller.mesh_key_, 2, 0xff));
    assert(first_state.current_values.is_on() && !second_state.current_values.is_on());
    first.write_state(&first_state);
    assert(controller.is_queue_empty() && test_advertisements.size() == ads_before);
    receive(controller, state_heartbeat(controller.mesh_key_, 3, 0xff));
    assert(first_state.current_values.is_on() && second_state.current_values.is_on());
    second.write_state(&second_state);
    assert(controller.is_queue_empty() && test_advertisements.size() == ads_before);
    receive(controller, state_heartbeat(controller.mesh_key_, 5, 0x00));
    assert(first_state.current_values.is_on() && second_state.current_values.is_on());
    assert(controller.is_queue_empty() && test_advertisements.size() == ads_before);
}

static void test_radio_off_preserves_dim_for_plain_on()
{
    TestController controller;
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    FastconLight bulb(2);
    light::LightState state;
    state.output = &bulb;
    bulb.setup_state(&state);
    bulb.set_controller(&controller);
    controller.register_light(&bulb);
    const float dim = 32.0f / 127.0f;
    const auto ads_before = test_advertisements.size();

    receive(controller, state_heartbeat(controller.mesh_key_, 2, 0xa0));
    assert(state.current_values.is_on());
    assert(state.current_values.get_brightness() == dim);
    bulb.write_state(&state);
    assert(controller.is_queue_empty() && test_advertisements.size() == ads_before);
    receive(controller, state_heartbeat(controller.mesh_key_, 2, 0x00));
    assert(!state.current_values.is_on());
    assert(state.current_values.get_brightness() == dim);
    bulb.write_state(&state);
    assert(controller.is_queue_empty() && test_advertisements.size() == ads_before);

    // The native stub has no turn_on() or zero-to-full promotion. A state-only
    // call models the remembered brightness that the real plain turn-on uses.
    auto call = state.make_call();
    call.set_state(true);
    call.perform();
    assert(state.current_values.is_on());
    assert(state.current_values.get_brightness() == dim);
    assert(controller.get_light_data(state.current_values)[0] == 0xa0);
    bulb.write_state(&state);
    assert(controller.queue_.size() == 1 && controller.queue_.front().light_id == 2);
    const auto command = decode_control(controller.queue_.front().data);
    assert(command[0] == 0x22 && command[1] == 2 && command[2] == 0xa0);
}

static void test_on_air_state()
{
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight bulb(0);
    light::LightState state;
    state.output = &bulb;
    bulb.setup_state(&state);
    bulb.set_controller(&controller);
    bulb.set_slot(1);
    bulb.bind_slot(2);
    controller.register_light(&bulb);
    controller.set_discovery(&tracker, 4, 30);
    controller.tracker_ = &tracker;
    controller.mesh_key_ = {0x31, 0x32, 0x33, 0x34};
    controller.discovery_.phase = DiscoveryPhase::DONE;
    const auto frame = encode_discovery_command(3, 1, {0x34, 2, 0xff, 0, 0, 0, 0, 0}, controller.mesh_key_, controller.mesh_key_[3]);
    esp32_ble_tracker::ESPBTDevice device;
    device.mac = 0x112233445566;
    device.manufacturers.push_back({{0xfff0}, frame});
    assert(controller.parse_device(device));
    assert(state.current_values.is_on() && state.current_values.get_brightness() == 1.0f);
    bulb.write_state(&state);
    assert(controller.is_queue_empty());
    device.manufacturers[0].data = encode_discovery_command(3, 2, {0x34, 2, 0xbf, 0, 0, 0, 0, 0}, controller.mesh_key_, controller.mesh_key_[3]);
    assert(controller.parse_device(device));
    assert(state.current_values.get_brightness() < 1.0f);
    bulb.write_state(&state);
    assert(controller.is_queue_empty());
    const auto brightness = state.current_values.get_brightness();
    for (size_t offset : {size_t(0), size_t(3), size_t(23)}) {
        device.manufacturers[0].data = frame;
        device.manufacturers[0].data[offset] ^= 1;
        assert(!controller.parse_device(device));
        assert(state.current_values.get_brightness() == brightness);
    }
    device.manufacturers[0].data = frame;
    device.mac = 0xaabbccddeeff;
    assert(!controller.parse_device(device));
    assert(state.current_values.get_brightness() == brightness);
    assert(controller.is_queue_empty());
}

static void test_brmesh_advertisement_framing()
{
    test_advertisements.clear();
    TestController c;
    esp32_ble_tracker::ESP32BLETracker tracker;
    prepare(c, tracker);
    c.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    c.queueCommand(1, c.single_control(1, {0x80}));
    c.loop();
    assert(test_adv_type == ADV_TYPE_IND);
    assert(!test_advertisements.empty());
    const auto &ad = test_advertisements.back();
    assert(ad.size() > 3 && ad[0] == 2 && ad[1] == ESP_BLE_AD_TYPE_FLAG && ad[2] == 0x1A);
}

static void test_color_brightness()
{
    TestController c;
    light::LightColorValues values;
    values.state = true;
    values.brightness = 0.5f;
    values.red = 1.0f;
    values.green = 0.0f;
    values.blue = 0.0f;
    values.color_brightness = 1.0f;
    const auto full = c.get_light_data(values);
    values.color_brightness = 0.25f;
    const auto quarter = c.get_light_data(values);
    values.color_brightness = 0.0f;
    const auto zero = c.get_light_data(values);
    values.color_brightness = 0.5f;
    const auto half = c.get_light_data(values);
    assert((full == std::vector<uint8_t>{0xc0, 0, 255, 0, 0, 0}));
    assert((quarter == std::vector<uint8_t>{0xc0, 0, 63, 0, 0, 0}));
    assert((zero == std::vector<uint8_t>{0xc0, 0, 0, 0, 0, 0}));
    assert((half == std::vector<uint8_t>{0xc0, 0, 127, 0, 0, 0}));
    assert(full[0] == half[0] && full[2] != half[2]);
}

static void test_color_brightness_non_rgb()
{
    TestController c;
    light::LightColorValues values;
    values.state = true;
    values.brightness = 0.5f;
    values.color_brightness = 0.0f;
    values.mode = static_cast<light::ColorMode>(0);
    assert((c.get_light_data(values) == std::vector<uint8_t>{0x80}));
    values.mode = light::ColorMode::COLD_WARM_WHITE;
    values.warm_white = 0.5f;
    values.cold_white = 1.0f;
    assert((c.get_light_data(values) == std::vector<uint8_t>{0xc0, 0, 0, 0, 127, 255}));
}

static void test_short_and_group_on_bytes()
{
    TestController c;
    c.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    light::LightColorValues values;
    values.state = true;
    values.brightness = 0.5f;
    values.mode = static_cast<light::ColorMode>(0);
    const auto short_on = c.get_light_data(values);
    assert(short_on.size() == 1 && short_on[0] == 0x80);
    assert(c.send_group_scene(1, false, 50, {0x22}, {1, 2}));
    const auto frames = drain_controls(c);
    assert(!frames.empty() && frames.front()[3] == 1 && frames.front()[4] == 0x80);
}

static void test_done_telemetry_failure_keeps_heartbeats()
{
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight slot(1);
    light::LightState state;
    slot.set_slot(1);
    slot.setup_state(&state);
    slot.set_controller(&controller);
    controller.register_light(&slot);
    prepare(controller, tracker, 4);
    assert(controller.apply_mesh_key("31323334"));
    controller.discovery_.phase = DiscoveryPhase::DONE;
    controller.discovery_stopped_ = false;
    controller.discovery_.count = 1;
    controller.discovery_.bulbs[0].light_id = 1;
    controller.discovery_.bulbs[0].claimed = 1;
    // apply_mesh_key() rebound an empty discovery record; restore the slot mapping
    slot.bind_slot(1);
    controller.discovery_io_ = TestController::DiscoveryIO::SEND;
    controller.loop();
    test_now += 10000;
    controller.loop();
    assert(controller.discovery_io_ == TestController::DiscoveryIO::SCAN);
    tracker.tick(controller);
    receive(controller, state_heartbeat(controller.mesh_key_, 1, 0xff));
    assert(state.current_values.is_on());
    test_now += 200;
    controller.loop();
    tracker.tick(controller);
    controller.loop();
    assert(controller.discovery_io_ == TestController::DiscoveryIO::REST);

    test_now += 10000;
    controller.loop();
    assert(controller.discovery_io_ == TestController::DiscoveryIO::SCAN);
    tracker.fail_start = true;
    tracker.tick(controller);
    tracker.fail_start = false;
    controller.loop();
    assert(controller.discovery_io_ == TestController::DiscoveryIO::STOPPING);
    tracker.tick(controller);
    controller.loop();
    assert(controller.discovery_io_ == TestController::DiscoveryIO::REST);

    for (int burst = 0; burst < 3; burst++)
    {
        test_now += 10000;
        controller.loop();
        assert(controller.discovery_io_ == TestController::DiscoveryIO::SCAN);
        tracker.tick(controller);
        if (burst == 2)
        {
            receive(controller, state_heartbeat(controller.mesh_key_, 1, 0));
            assert(!state.current_values.is_on());
            assert(!controller.discovery_failed_);
        }
        test_now += 200;
        controller.loop();
        tracker.tick(controller);
        controller.loop();
        assert(controller.discovery_io_ == TestController::DiscoveryIO::REST);
    }
}

static void test_lowest_ids_in_one_scan(const std::array<uint8_t, 4> &order)
{
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight first(0), second(0);
    first.set_slot(1); second.set_slot(2);
    first.set_controller(&controller); second.set_controller(&controller);
    controller.register_light(&first); controller.register_light(&second);
    prepare(controller, tracker, 2);
    assert(controller.apply_mesh_key("31323334"));
    controller.discovery_io_ = TestController::DiscoveryIO::SCAN;
    for (uint8_t id : order) receive(controller, heartbeat(controller.mesh_key_, id), id);
    controller.finish_discovery_round_();
    assert(controller.discovery_.phase == DiscoveryPhase::DONE);
    assert(first.get_light_id() == 1 && second.get_light_id() == 2 && "lowest addresses must win");
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1, true);
    DiscoveryRecord saved{};
    assert(pref.load(&saved) && saved.count == 2 && saved.bulbs[0].light_id == 1 &&
           saved.bulbs[1].light_id == 2 && saved.bulbs[0].mac == 1 && saved.bulbs[1].mac == 2);
}

static void test_saved_full_slots_survive_enumeration()
{
    test_preferences.clear();
    DiscoveryRecord seeded{};
    seeded.key = {0x31, 0x32, 0x33, 0x34};
    seeded.key_known = 1;
    seeded.phase = DiscoveryPhase::ENUMERATE;
    seeded.count = 2;
    seeded.bulbs[0].light_id = 2; seeded.bulbs[0].claimed = 1;
    seeded.bulbs[1].light_id = 5; seeded.bulbs[1].claimed = 1;
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1, true);
    assert(pref.save(&seeded));
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight first(0), second(0);
    first.set_slot(1); second.set_slot(2);
    first.set_controller(&controller); second.set_controller(&controller);
    controller.register_light(&first); controller.register_light(&second);
    prepare(controller, tracker, 2);
    assert(first.get_light_id() == 2 && second.get_light_id() == 5);
    controller.discovery_.phase = DiscoveryPhase::ENUMERATE; // explicit legacy round fixture, not boot behavior
    controller.discovery_io_ = TestController::DiscoveryIO::SCAN;
    for (uint8_t id : {4, 3, 1, 2, 5}) receive(controller, heartbeat(controller.mesh_key_, id));
    controller.finish_discovery_round_();
    assert(controller.discovery_.phase == DiscoveryPhase::DONE);
    assert(first.get_light_id() == 2 && second.get_light_id() == 5);
    DiscoveryRecord saved{};
    assert(pref.load(&saved) && saved.bulbs[0].light_id == 2 && saved.bulbs[1].light_id == 5);
}

static void test_saved_slots_survive_enumeration()
{
    test_preferences.clear();
    DiscoveryRecord seeded{};
    seeded.key = {0x31, 0x32, 0x33, 0x34};
    seeded.key_known = 1;
    seeded.phase = DiscoveryPhase::ENUMERATE;
    seeded.count = 2;
    seeded.bulbs[0].light_id = 2; seeded.bulbs[0].claimed = 1;
    seeded.bulbs[1].light_id = 5; seeded.bulbs[1].claimed = 1;
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1, true);
    assert(pref.save(&seeded));
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight first(0), second(0), third(0);
    first.set_slot(1); second.set_slot(2); third.set_slot(3);
    first.set_controller(&controller); second.set_controller(&controller); third.set_controller(&controller);
    controller.register_light(&first); controller.register_light(&second); controller.register_light(&third);
    prepare(controller, tracker, 3);
    assert(first.get_light_id() == 2 && second.get_light_id() == 5);
    controller.discovery_.phase = DiscoveryPhase::ENUMERATE; // explicit legacy round fixture, not boot behavior
    controller.discovery_io_ = TestController::DiscoveryIO::SCAN;
    for (uint8_t id : {4, 2, 5, 1, 3}) receive(controller, heartbeat(controller.mesh_key_, id), id);
    controller.finish_discovery_round_();
    assert(controller.discovery_.phase == DiscoveryPhase::DONE);
    assert(first.get_light_id() == 2 && second.get_light_id() == 5);
    assert(third.get_light_id() == 1 && "new slot takes lowest observed unreserved address");
    DiscoveryRecord saved{};
    assert(pref.load(&saved) && saved.bulbs[0].light_id == 2 && saved.bulbs[1].light_id == 5 &&
           saved.bulbs[2].light_id == 1);
}

static void test_multiple_ids_in_one_scan()
{
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight first(0), second(0);
    first.set_slot(1);
    second.set_slot(2);
    first.set_controller(&controller);
    second.set_controller(&controller);
    controller.register_light(&first);
    controller.register_light(&second);
    prepare(controller, tracker);
    assert(controller.apply_mesh_key("31323334"));
    assert(controller.discovery_.phase == DiscoveryPhase::ENUMERATE);
    constexpr uint64_t mac1 = 0x112233445566ULL, mac2 = 0x998877665544ULL;
    controller.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(controller, heartbeat(controller.mesh_key_, 1), mac1);
    receive(controller, heartbeat(controller.mesh_key_, 2), mac2);
    receive(controller, heartbeat(controller.mesh_key_, 1), mac1);
    controller.finish_discovery_round_();
    assert(controller.discovery_.count == 2);
    assert(controller.discovery_.bulbs[0].light_id == 1 && controller.discovery_.bulbs[0].mac == mac1);
    assert(controller.discovery_.bulbs[1].light_id == 2 && controller.discovery_.bulbs[1].mac == mac2);
    assert(first.get_light_id() == 1 && second.get_light_id() == 2);
    for (int probe = 0; probe < 16; probe++) controller.finish_discovery_round_();
    assert(controller.discovery_.phase == DiscoveryPhase::DONE);
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1, true);
    DiscoveryRecord saved{};
    assert(pref.load(&saved) && saved.phase == DiscoveryPhase::DONE && saved.count == 2);
    assert(saved.bulbs[0].claimed && saved.bulbs[0].light_id == 1 && saved.bulbs[0].mac == mac1);
    assert(saved.bulbs[1].claimed && saved.bulbs[1].light_id == 2 && saved.bulbs[1].mac == mac2);
}

static void test_discovery_exit_no_control_frames()
{
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight bulb(0);
    bulb.set_slot(1);
    bulb.set_controller(&controller);
    bulb.bind_slot(1);
    controller.register_light(&bulb);
    controller.set_preference_key(1);
    controller.set_discovery(&tracker, 4, 30);
    controller.discovery_.phase = DiscoveryPhase::DONE;
    controller.discovery_.count = 1;
    controller.discovery_.bulbs[0].claimed = 1;
    controller.discovery_.bulbs[0].light_id = 1;
    controller.discovery_.key = {0x31, 0x32, 0x33, 0x34};
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    light::LightState state;
    bulb.setup_state(&state);
    controller.finish_discovery_();
    assert(controller.queue_.empty());
    assert(!state.current_values.state);
}

static void test_discovery_exit_optin()
{
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight bulb(0);
    bulb.set_slot(1);
    bulb.set_controller(&controller);
    bulb.bind_slot(1);
    controller.register_light(&bulb);
    controller.set_preference_key(1);
    controller.set_discovery(&tracker, 4, 30, true);
    controller.discovery_.phase = DiscoveryPhase::DONE;
    controller.discovery_.count = 1;
    controller.discovery_.bulbs[0].claimed = 1;
    controller.discovery_.bulbs[0].light_id = 1;
    controller.discovery_.key = {0x31, 0x32, 0x33, 0x34};
    controller.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    light::LightState state;
    bulb.setup_state(&state);
    controller.finish_discovery_();
    assert(controller.queue_.size() == 1);
    const auto frame = decode_control(controller.queue_.front().data);
    assert(frame[3] == 0 && frame[4] == 0xff);
    assert(state.remote_values.is_on() && state.remote_values.get_brightness() == 1.0f);
}

static void test_rejected_key_preserves_factory_retry()
{
    const auto start = test_now;
    auto run = [start](bool reject) {
        test_now = start;
        test_preferences.clear();
        test_advertisements.clear();
        TestController controller;
        esp32_ble_tracker::ESP32BLETracker tracker;
        prepare(controller, tracker, 4, 120);
        const std::vector<uint8_t> factory{0x4e, 1, 2, 3, 0xe8, 0x70, 0x72, 0xf2, 0xe7, 0x70,
                                           0x2a, 0xa8, DEFAULT_ENCRYPT_KEY[0], DEFAULT_ENCRYPT_KEY[1],
                                           DEFAULT_ENCRYPT_KEY[2], DEFAULT_ENCRYPT_KEY[3]};
        round(controller, tracker, factory);
        const auto previous = controller.discovery_;
        const auto key = controller.mesh_key_;
        assert(previous.phase == DiscoveryPhase::FACTORY && previous.count == 1 && !previous.bulbs[0].claimed);
        if (reject) {
            test_storage_ok = false;
            const bool applied = controller.apply_mesh_key("31323334");
            test_storage_ok = true;
            assert(!applied);
            assert(controller.mesh_key_ == key && controller.discovery_.key == previous.key);
            assert(controller.discovery_.phase == previous.phase && controller.discovery_.count == previous.count);
            assert(controller.discovery_.bulbs[0].did == previous.bulbs[0].did &&
                   controller.discovery_.bulbs[0].light_id == previous.bulbs[0].light_id &&
                   !controller.discovery_.bulbs[0].claimed);
        }
        test_advertisements.clear();
        for (int i = 0; i < 8; i++) round(controller, tracker);
        int set_keys = 0;
        for (const auto &ad : test_advertisements) {
            assert(ad.size() == 31);
            std::vector<uint8_t> rf(15, 0);
            rf.insert(rf.end(), ad.begin() + 7, ad.end());
            WhiteningContext ctx;
            whitening_init(0x25, ctx);
            whitening_encode(rf, ctx);
            rf[21] ^= DEFAULT_ENCRYPT_KEY[0];
            if (((rf[21] >> 4) & 7) == 2) set_keys++;
        }
        return set_keys;
    };
    const int control = run(false);
    const int rejected = run(true);
    assert(control == 2);
    assert(rejected == control);
}

static std::string discovery_entity_test_dir()
{
    const char *tmpdir = getenv("TMPDIR");
    std::string template_path = (tmpdir != nullptr && *tmpdir != '\0') ? tmpdir : "/tmp";
    if (template_path.back() != '/')
        template_path += '/';
    template_path += "fastcon-entity-XXXXXX";
    const char *dir = mkdtemp(&template_path[0]);
    assert(dir != nullptr);
    return std::string(dir);
}

static void test_discovery_entities_restore_clear_repair()
{
    const std::string dir = discovery_entity_test_dir();
    const std::string store = dir + "/entities.preferences";
    setenv("FASTCON_TEST_PREFERENCES", store.c_str(), 1);
    test_preferences.clear();
    test_advertisements.clear();

    // Restore a record: two claimed bulbs under a known synthetic key.
    DiscoveryRecord seeded;
    seeded.key = {0x31, 0x32, 0x33, 0x34};
    seeded.phase = DiscoveryPhase::DONE;
    seeded.count = 2;
    seeded.key_known = 1;
    seeded.bulbs[0].light_id = 1;
    seeded.bulbs[0].claimed = 1;
    seeded.bulbs[0].did = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    seeded.bulbs[0].mac = 0x112233445566;
    seeded.bulbs[1].light_id = 2;
    seeded.bulbs[1].claimed = 1;
    seeded.bulbs[1].did = {0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc};
    seeded.bulbs[1].mac = 0x778899aabbcc;
    global_preferences->make_preference<DiscoveryRecord>(1, true).save(&seeded);

    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight slot(0);
    slot.set_slot(1);
    slot.set_controller(&controller);
    controller.register_light(&slot);
    prepare(controller, tracker, 2);
    assert(controller.ready() && controller.discovery_.count == 2);
    assert(slot.get_light_id() == 1); // slot bound to the restored bulb

    FastconMacSensor mac_sensor;
    FastconKeySensor key_sensor;
    FastconClearPairingButton clear_button;
    mac_sensor.set_controller(&controller);
    key_sensor.set_controller(&controller);
    clear_button.set_controller(&controller);
    controller.set_mac_sensor(&mac_sensor);
    controller.set_key_sensor(&key_sensor);

    // The slow polling fallback derives the restored state.
    mac_sensor.refresh();
    key_sensor.refresh();
    assert(mac_sensor.state == "1: 66:55:44:33:22:11 (claimed)\n2: cc:bb:aa:99:88:77 (claimed)");
    assert(key_sensor.state == "31323334");

    // The press clears the record and pushes the new state without any polling.
    clear_button.press();
    assert(controller.discovery_.count == 0 && controller.discovery_.key_known == 0 &&
           controller.discovery_.phase == DiscoveryPhase::RETAINED);
    assert(slot.get_light_id() == 0); // slot unbound; heartbeat adoption no-ops
    assert(mac_sensor.state.empty());
    assert(key_sensor.state == "unknown");

    // The cleared record is visible in the file-backed preference store.
    {
        std::ifstream in(store, std::ios::binary);
        uint32_t entries = 0;
        in.read(reinterpret_cast<char *>(&entries), sizeof(entries));
        bool cleared_record_found = false;
        for (uint32_t i = 0; i < entries; i++)
        {
            uint32_t key = 0, size = 0;
            in.read(reinterpret_cast<char *>(&key), sizeof(key));
            in.read(reinterpret_cast<char *>(&size), sizeof(size));
            std::vector<uint8_t> payload(size);
            in.read(reinterpret_cast<char *>(payload.data()), size);
            if (key != 1 || size != sizeof(DiscoveryRecord))
                continue;
            cleared_record_found = true;
            // DiscoveryRecord: version@0 key@4 configured_key@8 candidate@12 phase@14 count@15 key_known@16
            assert(payload[14] == static_cast<uint8_t>(DiscoveryPhase::RETAINED) && payload[15] == 0 && payload[16] == 0);
        }
        assert(in && cleared_record_found);
    }

    // Exercise the existing explicit re-pair loop after clear.
    const std::vector<uint8_t> factory{0x4e, 1, 2, 3, 0xe8, 0x70, 0x72, 0xf2, 0xe7, 0x70,
                                        0x2a, 0xa8, DEFAULT_ENCRYPT_KEY[0], DEFAULT_ENCRYPT_KEY[1],
                                        DEFAULT_ENCRYPT_KEY[2], DEFAULT_ENCRYPT_KEY[3]};
    test_advertisements.clear();
    controller.pair_next_bulb();
    round(controller, tracker, factory);
    assert(controller.pairing_candidate_count() == 1);
    controller.select_pairing_candidate(1); // A sole responder now needs explicit selection before confirmation.
    controller.pair_next_bulb();
    assert(controller.discovery_.count == 1 && controller.discovery_.bulbs[0].light_id == 1 &&
           !controller.discovery_.bulbs[0].claimed);
    assert(mac_sensor.state == "1: 70:e7:f2:72:70:e8 (pending)");
    round(controller, tracker, heartbeat(controller.mesh_key_, 1));
    // One claimed bulb with max_lights_ = 2 keeps the factory phase open until the
    // window expires; the claim itself is what re-pairing requires.
    assert(controller.discovery_.bulbs[0].claimed && controller.discovery_.key_known == 1 &&
           slot.get_light_id() == 1);
    assert(mac_sensor.state == "1: 70:e7:f2:72:70:e8 (claimed)");
    char expected_key[9];
    snprintf(expected_key, sizeof(expected_key), "%02x%02x%02x%02x", controller.mesh_key_[0],
             controller.mesh_key_[1], controller.mesh_key_[2], controller.mesh_key_[3]);
    assert(key_sensor.state == expected_key);

    unsetenv("FASTCON_TEST_PREFERENCES");
    test_preferences.clear();
    std::remove(store.c_str());
    rmdir(dir.c_str());
}

static void test_clear_pairing_wipes_runtime_override_key()
{
    test_preferences.clear();
    test_advertisements.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight slot(0);
    slot.set_slot(1);
    slot.set_controller(&controller);
    controller.register_light(&slot);
    prepare(controller, tracker, 2);
    const std::vector<uint8_t> factory{0x4e, 1, 2, 3, 0xe8, 0x70, 0x72, 0xf2, 0xe7, 0x70,
                                        0x2a, 0xa8, DEFAULT_ENCRYPT_KEY[0], DEFAULT_ENCRYPT_KEY[1],
                                        DEFAULT_ENCRYPT_KEY[2], DEFAULT_ENCRYPT_KEY[3]};
    round(controller, tracker, factory);
    round(controller, tracker, heartbeat(controller.mesh_key_, 1));
    assert(controller.discovery_.count == 1 && controller.discovery_.bulbs[0].claimed &&
           controller.discovery_.key_known == 1);

    // A configured key becomes the runtime override.
    assert(controller.apply_mesh_key("31323334"));
    assert(controller.discovery_.runtime_override == 1 && controller.discovery_.key_known == 1 &&
           controller.discovery_.phase == DiscoveryPhase::ENUMERATE);

    FastconMacSensor mac_sensor;
    FastconKeySensor key_sensor;
    FastconClearPairingButton clear_button;
    mac_sensor.set_controller(&controller);
    key_sensor.set_controller(&controller);
    clear_button.set_controller(&controller);
    controller.set_mac_sensor(&mac_sensor);
    controller.set_key_sensor(&key_sensor);
    mac_sensor.refresh();
    key_sensor.refresh();
    assert(mac_sensor.state.empty()); // apply_mesh_key already cleared the bulbs
    assert(key_sensor.state == "31323334");

    // Clear wipes the key and does not re-enumerate.
    clear_button.press();
    assert(controller.discovery_.count == 0 && controller.discovery_.clear_notice());
    assert((controller.discovery_.key == std::array<uint8_t, 4>{}));
    assert(controller.discovery_.key_known == 0 && controller.discovery_.runtime_override == 0);
    assert(controller.discovery_.phase == DiscoveryPhase::RETAINED);
    assert((controller.mesh_key_ == std::array<uint8_t, 4>{}));
    assert(mac_sensor.state.empty());
    assert(key_sensor.state == "unknown");

    // No automatic re-enumeration; explicit pair starts the next session.
    test_advertisements.clear();
    for (int i = 0; i < 500; i++) { test_now += 10; controller.loop(); tracker.tick(controller); }
    assert(test_advertisements.empty());
    controller.pair_next_bulb();
    assert(controller.pairing_state() == "searching");
}

// Read the file, not the preference stub's in-memory map, to model a restart.
static void issue41_reload_store(const std::string &path)
{
    test_preferences.clear();
    std::ifstream in(path, std::ios::binary);
    uint32_t count = 0;
    assert(in.read(reinterpret_cast<char *>(&count), sizeof(count)));
    for (uint32_t i = 0; i < count; i++) {
        uint32_t key = 0, size = 0;
        assert(in.read(reinterpret_cast<char *>(&key), sizeof(key)));
        assert(in.read(reinterpret_cast<char *>(&size), sizeof(size)));
        std::vector<uint8_t> bytes(size);
        assert(in.read(reinterpret_cast<char *>(bytes.data()), size));
        test_preferences[key] = bytes;
    }
}

static void test_issue41(const std::string &check)
{
    const std::string dir = sequence_test_dir();
    const std::string path = dir + "/issue41.preferences";
    setenv("FASTCON_TEST_PREFERENCES", path.c_str(), 1);
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight slot(0);
    light::LightState state;
    slot.set_slot(1);
    slot.setup_state(&state);
    slot.set_controller(&controller);
    controller.register_light(&slot);
    prepare(controller, tracker, 1);
    assert(controller.apply_mesh_key("31323334"));
    controller.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(controller, heartbeat(controller.mesh_key_, 1));
    test_fail_done_save = check != "pinned";
    controller.finish_discovery_round_();
    test_fail_done_save = false;
    assert(controller.discovery_.phase == DiscoveryPhase::DONE && slot.get_light_id() == 1);
    issue41_reload_store(path);
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1, true);
    DiscoveryRecord saved{};
    assert(pref.load(&saved) && saved.count == 1 && saved.bulbs[0].claimed);
    if (check == "pinned") {
        // The successful terminal save changes only the phase byte.
        assert(test_before_done_save.size() == sizeof(saved));
        assert(test_before_done_save[14] == static_cast<uint8_t>(DiscoveryPhase::ENUMERATE));
        test_before_done_save[14] = static_cast<uint8_t>(DiscoveryPhase::DONE);
        assert(std::memcmp(&saved, test_before_done_save.data(), sizeof(saved)) == 0);
        std::remove(path.c_str());
        rmdir(dir.c_str());
        unsetenv("FASTCON_TEST_PREFERENCES");
        return;
    }
    assert(saved.phase == DiscoveryPhase::ENUMERATE && controller.discovery_failed_);
    test_advertisements.clear();
    for (int i = 0; i < 6000; i++) {
        test_now += 10;
        controller.loop();
        tracker.tick(controller);
    }
    assert(test_advertisements.empty() && "no re-enumeration traffic after claim");
    assert(pref.load(&saved));
    if (check == "phase" || check == "all")
        assert(saved.phase == DiscoveryPhase::DONE && "final DONE must be persisted");
    if (check == "failure" || check == "all")
        assert(!controller.discovery_failed_ && "persistence recovery must clear failure");
    if (check == "telemetry" || check == "all") {
        receive(controller, state_heartbeat(controller.mesh_key_, 1, 0xff));
        assert(state.current_values.is_on() && "recovered receive gate must adopt telemetry");
    }
    issue41_reload_store(path);
    TestController reboot;
    esp32_ble_tracker::ESP32BLETracker reboot_tracker;
    FastconLight restored(0);
    restored.set_slot(1);
    restored.set_controller(&reboot);
    reboot.register_light(&restored);
    prepare(reboot, reboot_tracker, 1);
    if (check == "reboot" || check == "all") {
        assert(reboot.discovery_.phase == DiscoveryPhase::DONE && "reboot must restore DONE");
        assert(restored.get_light_id() == 1);
        test_advertisements.clear();
        for (int i = 0; i < 6000; i++) {
            test_now += 10;
            reboot.loop();
            reboot_tracker.tick(reboot);
        }
        assert(test_advertisements.empty() && "reboot must not re-enumerate");
    }
    std::remove(path.c_str());
    rmdir(dir.c_str());
    unsetenv("FASTCON_TEST_PREFERENCES");
}

static void test_slot_linked_transitions()
{
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight slot(0);
    slot.set_slot(1);
    binary_sensor::BinarySensor linked;
    slot.set_linked_sensor(&linked);
    slot.set_controller(&controller);
    controller.register_light(&slot);
    prepare(controller, tracker, 1);
    slot.setup();
    assert(!slot.is_linked() && !linked.state && !linked.published.empty());
    controller.discovery_.count = 1;
    controller.discovery_.bulbs[0].light_id = 1;
    controller.confirm_bulb_(0);
    assert(slot.is_linked() && linked.state);
    controller.clear_pairing();
    assert(!slot.is_linked() && !linked.state);
    controller.discovery_.count = 1;
    controller.discovery_.bulbs[0].light_id = 1;
    controller.confirm_bulb_(0);
    assert(slot.is_linked() && linked.state);
    assert(controller.apply_mesh_key("31323334"));
    assert(!slot.is_linked() && !linked.state);
    assert(linked.published.size() >= 5);
}

// Run the real timed radio/scan loop, without injecting any bulb responses.
static void run_quietly(TestController &controller, esp32_ble_tracker::ESP32BLETracker &tracker,
                        uint32_t duration)
{
    const auto start = test_now;
    while (test_now - start < duration) {
        test_now += 10;
        controller.loop();
        tracker.tick(controller);
    }
}

static void test_timeout_without_recovery()
{
    for (bool fail_scan : {false, true}) {
        test_preferences.clear();
        test_advertisements.clear();
        TestController controller;
        esp32_ble_tracker::ESP32BLETracker tracker;
        prepare(controller, tracker, 4, 1);
        tracker.fail_start = fail_scan;
        run_quietly(controller, tracker, 1500);
        assert(controller.discovery_.phase == DiscoveryPhase::FAILED && controller.discovery_stopped_);
        assert(controller.discovery_.candidate == 0 && !controller.ready());
        const auto ads = test_advertisements.size();
        const auto scans = tracker.starts;
        run_quietly(controller, tracker, 120000);
        assert(test_advertisements.size() == ads && tracker.starts == scans);
        assert(controller.is_queue_empty());
        DiscoveryRecord saved{};
        assert(global_preferences->make_preference<DiscoveryRecord>(1, true).load(&saved));
        assert(saved.phase == DiscoveryPhase::FAILED);
        TestController reboot;
        esp32_ble_tracker::ESP32BLETracker reboot_tracker;
        prepare(reboot, reboot_tracker);
        run_quietly(reboot, reboot_tracker, 20000);
        assert(test_advertisements.size() == ads && reboot_tracker.starts == 0);
        // Clear stays quiet; only an explicit Pair press starts a new owner session.
        reboot.clear_pairing();
        run_quietly(reboot, reboot_tracker, 500);
        assert(reboot.discovery_.phase == DiscoveryPhase::RETAINED && test_advertisements.size() == ads);
        const std::vector<uint8_t> factory{0x4e, 1, 2, 3, 1, 2, 3, 4, 5, 6,
                                         0x2a, 0xa8, 0x5e, 0x36, 0x7b, 0xc4};
        reboot.pair_next_bulb();
        round(reboot, reboot_tracker, factory);
        assert(reboot.pairing_candidate_count() == 1);
        // Also start explicitly after timeout scan cleanup on the original controller.
        tracker.fail_start = false;
        controller.clear_pairing();
        controller.pair_next_bulb();
        round(controller, tracker, factory);
        assert(controller.pairing_candidate_count() == 1);
    }
}

static void test_legacy_recovery_inactive(unsigned claimed, bool pending)
{
    test_preferences.clear();
    test_advertisements.clear();
    DiscoveryRecord legacy{};
    legacy.key = app_mesh_key(1234);
    legacy.configured_key = app_mesh_key(5678);
    legacy.phase = DiscoveryPhase::RECOVERY;
    legacy.candidate = 7350;
    legacy.count = claimed + (pending ? 1 : 0);
    legacy.key_known = claimed != 0;
    for (unsigned i = 0; i < legacy.count; i++) {
        legacy.bulbs[i].light_id = i + 2;
        legacy.bulbs[i].claimed = i < claimed;
        legacy.bulbs[i].did = {1, 2, 3, 4, 5, static_cast<uint8_t>(i + 6)};
        legacy.bulbs[i].mac = 100 + i;
    }
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1, true);
    assert(pref.save(&legacy));
    for (unsigned boot = 0; boot < 2; boot++) {
        TestController controller;
        esp32_ble_tracker::ESP32BLETracker tracker;
        std::array<FastconLight, 4> slots{FastconLight(0), FastconLight(0), FastconLight(0), FastconLight(0)};
        std::array<light::LightState, 4> states;
        for (unsigned i = 0; i < 4; i++) {
            slots[i].set_slot(i + 1);
            slots[i].set_controller(&controller);
            slots[i].setup_state(&states[i]);
            states[i].output = &slots[i];
            controller.register_light(&slots[i]);
        }
        controller.set_preference_key(1);
        // Even opt-in exit-state must not emit a group ON during migration.
        controller.set_discovery(&tracker, 4, 30, true);
        controller.setup();
        assert(controller.discovery_.phase != DiscoveryPhase::RECOVERY);
        assert(controller.ready() == (claimed != 0));
        run_quietly(controller, tracker, 35000);
        assert(test_advertisements.empty() && controller.is_queue_empty());
        DiscoveryRecord saved{};
        assert(pref.load(&saved));
        auto expected = legacy;
        expected.phase = saved.phase;
        assert(std::memcmp(&saved, &expected, sizeof(saved)) == 0);
        assert(saved.phase != DiscoveryPhase::FACTORY && saved.phase != DiscoveryPhase::RECOVERY);
        for (unsigned i = 0; i < 4; i++)
            assert(slots[i].get_light_id() == (i < claimed ? i + 2 : 0));
        FastconMacSensor mac;
        FastconKeySensor key;
        mac.set_controller(&controller);
        key.set_controller(&controller);
        mac.refresh(); key.refresh();
        assert(key.state == (claimed ? "31323334" : "unknown"));
        assert((mac.state.find("pending") != std::string::npos) == pending);
        if (claimed) {
            // Scanner failures must remain telemetry failures, not restart provisioning.
            tracker.fail_start = true;
            run_quietly(controller, tracker, 11000);
            assert(!controller.discovery_failed_ && controller.ready());
            tracker.fail_start = false;
            run_quietly(controller, tracker, 11000);
            assert(tracker.starts > 0); // retained claimed bulbs still get passive telemetry
            receive(controller, state_heartbeat(legacy.key, 2, 0xbf));
            slots[0].write_state(&states[0]);
            assert(states[0].current_values.is_on() && states[0].current_values.get_brightness() < 1.0f);
            assert(controller.is_queue_empty() && test_advertisements.empty());
        } else {
            assert(tracker.starts == 0);
        }
    }
}

static void test_empty_enumeration_stops(bool imported)
{
    test_preferences.clear();
    test_advertisements.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    prepare(controller, tracker);
    if (imported)
        assert(controller.apply_mesh_key("31323334"));
    else {
        // OTA from an old tentative candidate match, before enumeration confirmed it.
        controller.discovery_.phase = DiscoveryPhase::ENUMERATE;
        controller.discovery_.key_known = 1;
        controller.discovery_.candidate = 1234;
    }
    run_quietly(controller, tracker, 15000);
    assert(controller.discovery_.phase == DiscoveryPhase::FAILED && controller.discovery_stopped_);
    assert(controller.discovery_.count == 0);
    const auto ads = test_advertisements.size();
    const auto scans = tracker.starts;
    assert(ads == 16 && scans == 16); // explicit enumeration only; no candidate or WAKE rounds
    run_quietly(controller, tracker, 60000);
    assert(test_advertisements.size() == ads && tracker.starts == scans);
    assert(controller.is_queue_empty());
}

static void test_timeout_keeps_claimed_telemetry()
{
    test_preferences.clear();
    test_advertisements.clear();
    DiscoveryRecord saved{};
    saved.key = app_mesh_key(1234);
    saved.key_known = 1;
    saved.count = 1;
    saved.bulbs[0].light_id = 2;
    saved.bulbs[0].claimed = 1;
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&saved));
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight slot(0);
    light::LightState state;
    state.output = &slot;
    slot.set_controller(&controller);
    slot.set_slot(1);
    slot.setup_state(&state);
    controller.register_light(&slot);
    prepare(controller, tracker, 4, 1);
    run_quietly(controller, tracker, 1500);
    assert(controller.discovery_.phase == DiscoveryPhase::DONE && controller.ready());
    const auto ads = test_advertisements.size();
    run_quietly(controller, tracker, 30000);
    receive(controller, state_heartbeat(saved.key, 2, 0xbf));
    slot.write_state(&state);
    assert(state.current_values.is_on() && state.current_values.get_brightness() < 1.0f);
    assert(controller.is_queue_empty() && test_advertisements.size() == ads);
}

static void test_timeout_discards_queued_provisioning()
{
    test_preferences.clear();
    test_advertisements.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    prepare(controller, tracker, 4, 1);
    controller.loop(); // starts one bounded WAKE, then simulate a delayed radio handoff
    controller.send_discovery_round_(); // queued but not on air when the deadline expires
    const auto ads = test_advertisements.size();
    test_now += 1000;
    run_quietly(controller, tracker, 2000);
    assert(controller.discovery_stopped_ && controller.is_queue_empty());
    assert(test_advertisements.size() == ads);
}

static void test_legacy_migration_save_failure()
{
    test_preferences.clear();
    test_advertisements.clear();
    DiscoveryRecord legacy{};
    legacy.phase = DiscoveryPhase::RECOVERY;
    legacy.candidate = 50;
    legacy.key = app_mesh_key(1234);
    legacy.count = 1;
    legacy.bulbs[0].light_id = 3;
    legacy.bulbs[0].did = {1, 2, 3, 4, 5, 6};
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1, true);
    assert(pref.save(&legacy));
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    test_storage_ok = false;
    prepare(controller, tracker);
    run_quietly(controller, tracker, 30000);
    assert(controller.discovery_.phase == DiscoveryPhase::RETAINED && controller.discovery_failed_);
    assert(test_advertisements.empty() && tracker.starts == 0);
    DiscoveryRecord saved{};
    assert(pref.load(&saved) && std::memcmp(&saved, &legacy, sizeof(saved)) == 0);
    test_storage_ok = true;
    run_quietly(controller, tracker, 15000);
    assert(pref.load(&saved) && saved.phase == DiscoveryPhase::RETAINED);
    legacy.phase = DiscoveryPhase::RETAINED;
    assert(std::memcmp(&saved, &legacy, sizeof(saved)) == 0);
    assert(!controller.discovery_failed_ && test_advertisements.empty() && tracker.starts == 0);
}

static void test_control_without_provisioning()
{
    test_preferences.clear();
    test_advertisements.clear();
    DiscoveryRecord saved{};
    saved.phase = DiscoveryPhase::DONE;
    saved.key = app_mesh_key(1234);
    saved.key_known = 1;
    saved.count = 4;
    for (unsigned i = 0; i < 4; i++) {
        saved.bulbs[i].claimed = 1;
        saved.bulbs[i].light_id = i + 1;
    }
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&saved));
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    prepare(controller, tracker);
    run_quietly(controller, tracker, 25000);
    assert(test_advertisements.empty());
    for (const auto &data : std::vector<std::vector<uint8_t>>{{0xff}, {0}, {0xff, 0, 255, 0, 0, 0}}) {
        assert(controller.queueCommand(1, controller.single_control(1, data)));
        run_quietly(controller, tracker, 1000);
    }
    assert(test_advertisements.size() == 3);
    for (const auto &ad : test_advertisements) {
        std::vector<uint8_t> rf(15, 0);
        rf.insert(rf.end(), ad.begin() + 7, ad.end());
        WhiteningContext ctx;
        whitening_init(0x25, ctx);
        whitening_encode(rf, ctx);
        assert((((rf[21] ^ DEFAULT_ENCRYPT_KEY[0]) >> 4) & 7) == 5);
        assert((rf[25] ^ saved.key[0]) % 16 == 2 && (rf[26] ^ saved.key[1]) == 1);
    }
}


// Optional API detection keeps these regressions runnable against the pre-feature
// source, without a production shim. Missing actions fail assertions, not compilation.
template<class T> static auto pair_next(T &c, int = 0) -> decltype(c.pair_next_bulb(), void()) { c.pair_next_bulb(); }
[[maybe_unused]] static void pair_next(FastconController &) { assert(false && "Pair next bulb action missing"); }
template<class T> static auto retry_pair(T &c, int = 0) -> decltype(c.retry_pending(), void()) { c.retry_pending(); }
[[maybe_unused]] static void retry_pair(FastconController &) { assert(false && "Retry pending action missing"); }
template<class T> static auto pair_state(T &c, int = 0) -> decltype(c.pairing_state()) { return c.pairing_state(); }
[[maybe_unused]] static std::string pair_state(FastconController &) { return "missing"; }
template<class T> static auto pair_candidates(T &c, int = 0) -> decltype(c.pairing_candidate_count()) { return c.pairing_candidate_count(); }
[[maybe_unused]] static unsigned pair_candidates(FastconController &) { return 0; }
template<class T> static auto select_pair_candidate(T &c, int32_t index, int = 0) -> decltype(c.select_pairing_candidate(index), void()) { c.select_pairing_candidate(index); }
[[maybe_unused]] static void select_pair_candidate(FastconController &, int32_t) { assert(false && "explicit candidate selection missing"); }

static std::vector<uint8_t> pair_identity(uint8_t n)
{
    return {0x4e, 1, 2, 3, n, 2, 3, 4, 5, 6, 0x2a, 0xa8, 0x5e, 0x36, 0x7b, 0xc4};
}
static DiscoveryRecord pair_mesh(unsigned claimed, bool pending = false)
{
    test_preferences.clear(); test_advertisements.clear();
    DiscoveryRecord r{};
    r.key = app_mesh_key(1234); r.key_known = claimed != 0;
    r.phase = pending ? DiscoveryPhase::FACTORY : DiscoveryPhase::DONE;
    r.count = claimed + pending;
    for (unsigned i = 0; i < r.count; i++) {
        r.bulbs[i].claimed = i < claimed;
        r.bulbs[i].light_id = i + 1;
        r.bulbs[i].did = {static_cast<uint8_t>(i + 1), 2, 3, 4, 5, 6};
        r.bulbs[i].mac = 42; // deliberately shared
    }
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&r));
    return r;
}
static void pair_boot(TestController &c, esp32_ble_tracker::ESP32BLETracker &t)
{
    c.set_preference_key(1); c.set_discovery(&t, 4, 30); c.setup();
}
static void pair_tick(TestController &c, esp32_ble_tracker::ESP32BLETracker &t, uint32_t ms,
                      const std::vector<std::vector<uint8_t>> &frames = {})
{
    const uint32_t start = test_now;
    while (test_now - start < ms) {
        test_now += 10; c.loop(); t.tick(c);
        if (t.scanning) for (const auto &f : frames) receive(c, f, 42);
    }
}
static std::vector<uint8_t> pair_body(const std::vector<uint8_t> &ad,
                                      const std::array<uint8_t, 4> &mesh_key = app_mesh_key(1234))
{
    std::vector<uint8_t> rf(15, 0);
    rf.insert(rf.end(), ad.begin() + 7, ad.end());
    WhiteningContext ctx; whitening_init(0x25, ctx); whitening_encode(rf, ctx);
    std::vector<uint8_t> body(rf.begin() + 21, rf.begin() + 37);
    for (unsigned i = 0; i < 4; i++) body[i] ^= DEFAULT_ENCRYPT_KEY[i];
    const auto key = ((body[0] >> 4) & 7) == 2 ? DEFAULT_ENCRYPT_KEY : mesh_key;
    for (unsigned i = 4; i < 16; i++) body[i] ^= key[(i - 4) & 3];
    return body;
}
static unsigned pair_writes()
{
    unsigned n = 0;
    for (const auto &ad : test_advertisements) n += ((pair_body(ad)[0] >> 4) & 7) == 2;
    return n;
}
static void pair_stable(const DiscoveryRecord &old, const TestController &c)
{
    assert(c.discovery_.key == old.key && c.mesh_key_ == old.key);
    for (unsigned i = 0; i < old.count; i++)
        assert(std::memcmp(&old.bulbs[i], &c.discovery_.bulbs[i], sizeof(DiscoveredBulb)) == 0);
}
static void test_issue61_clear_generated()
{
    pair_mesh(1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    c.clear_pairing();
    assert(sensor.state == "Assignments and key cleared; restore from backup");
    assert((c.discovery_.key == std::array<uint8_t, 4>{} && c.mesh_key_ == std::array<uint8_t, 4>{}));
    assert(c.discovery_.phase == DiscoveryPhase::RETAINED && c.discovery_.count == 0);
    pair_tick(c, t, 5000);
    assert(test_advertisements.empty());
    pair_next(c);
    assert(pair_state(c) == "searching");
}

static void test_issue61_override()
{
    pair_mesh(1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    assert(c.apply_mesh_key("31323334"));
    c.clear_pairing();
    assert((c.discovery_.phase == DiscoveryPhase::RETAINED && !c.discovery_.runtime_override && c.mesh_key_ == std::array<uint8_t, 4>{}));
    pair_tick(c,t,5000); assert(test_advertisements.empty());
    pair_next(c); assert(pair_state(c) == "searching");
    const auto key = c.mesh_key_;
    for (auto b : key) assert(b >= '0' && b <= '9');
    pair_tick(c,t,2000,{pair_identity(4)}); assert(pair_candidates(c) == 1);
    select_pair_candidate(c,1); // A sole responder now needs explicit selection before confirmation.
    pair_next(c); pair_tick(c,t,4000,{pair_identity(4)});
    bool found=false;
    for (const auto &ad : test_advertisements) {
        const auto body=pair_body(ad,key);
        if (((body[0] >> 4) & 7) == 2) {
            found=true; assert(std::equal(body.begin()+12,body.end(),key.begin()));
        }
    }
    assert(found);
}
static void test_issue61_save_failure()
{
    for (int failure : {0, 1}) {
        pair_mesh(1);
        TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
        if (failure == 0) test_fail_save_key=1; else test_sync_fail_after=0;
        test_log_info_lines.clear();
        c.clear_pairing(); test_fail_save_key=0; test_sync_fail_after=-1;
        assert_full_diagnostic_line("clear", "storage_error", {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
        assert(pair_state(c) == "storage_error" && c.warning);
        pair_tick(c,t,1000); assert(test_advertisements.empty());
    }
}
static void test_issue61_boot()
{
    for (const auto phase : {DiscoveryPhase::FACTORY, DiscoveryPhase::RECOVERY, DiscoveryPhase::ENUMERATE, DiscoveryPhase::RETAINED}) {
        auto old = pair_mesh(0); old.phase=phase;
        assert(global_preferences->make_preference<DiscoveryRecord>(1,true).save(&old));
        TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
        assert(c.mesh_key_ == old.key && c.discovery_.key == old.key);
        pair_tick(c,t,35000); assert(test_advertisements.empty());
    }
    auto failed=pair_mesh(1); failed.phase=DiscoveryPhase::FAILED;
    assert(global_preferences->make_preference<DiscoveryRecord>(1,true).save(&failed));
    TestController stopped; esp32_ble_tracker::ESP32BLETracker st;
    stopped.set_preference_key(1); stopped.set_discovery(&st,4,30,true); stopped.setup();
    pair_tick(stopped,st,35000); assert(test_advertisements.empty());
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    c.clear_pairing(); TestController reboot; esp32_ble_tracker::ESP32BLETracker rt; pair_boot(reboot,rt);
    assert((reboot.mesh_key_ == std::array<uint8_t, 4>{} && reboot.discovery_.count == 0));
    pair_tick(reboot,rt,35000); assert(test_advertisements.empty());
}
static void test_issue61_stale_work()
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    bool sent=false;
    assert(c.queueCommand(1, {1,2,3}, [&sent]() { sent=true; }));
    assert(c.queueCommand(2, {4,5,6}));
    c.loop();
    assert(!test_advertisements.empty());
    const auto ads=test_advertisements.size();
    c.clear_pairing();
    esp_ble_gap_cb_param_t started{};
    c.gap_event_handler(ESP_GAP_BLE_ADV_START_COMPLETE_EVT, &started);
    pair_tick(c,t,5000);
    assert(!sent && c.is_queue_empty() && test_advertisements.size() == ads);
    assert(c.discovery_.count == 0);
    pair_next(c);
    for (int i=0; i<1000 && c.discovery_io_ != TestController::DiscoveryIO::SCAN; ++i) {
        test_now+=10; c.loop(); t.tick(c);
    }
    assert(c.discovery_io_ == TestController::DiscoveryIO::SCAN);
    c.clear_pairing();
    pair_next(c); // new owner session can wait for old scan teardown
    receive(c, pair_identity(9));
    assert(c.pairing_candidate_count() == 0); // stale scan data cannot select a target
    pair_tick(c,t,3000,{pair_identity(4)});
    assert(c.pairing_candidate_count() == 1); // new scans do accept identities
}
static void test_issue61_busy()
{
    pair_mesh(3); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); retry_pair(c);
    assert(sensor.state == "Pairing active; press Add light to cancel or confirm");
}

static void test_pair_quiet_boot()
{
    test_preferences.clear(); test_advertisements.clear();
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    pair_boot(c, t); pair_tick(c, t, 60000);
    assert(test_advertisements.empty() && t.starts == 0 && c.is_queue_empty());
    assert(pair_state(c) == "idle");
}
// Issue 62: each distinct factory DID must remain selectable even when all
// frames come from the same scanner address and duplicates are interleaved.
static void test_issue70_single_auto_claim()
{
    const auto saved_key = pair_mesh(0).key;
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    pair_next(c);
    pair_tick(c, t, 4000, {pair_identity(4)});
    assert(pair_writes() == 0 && c.discovery_.count == 0);
    pair_tick(c, t, 2500, {pair_identity(4)});
    DiscoveryRecord persisted{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).load(&persisted));
    assert(persisted.count == 1 && persisted.bulbs[0].pending() && persisted.bulbs[0].did[0] == 4 && persisted.key == saved_key);
    pair_tick(c, t, 5500, {pair_identity(4)});
    assert(pair_writes() > 0 && c.discovery_.count == 1 && !c.discovery_.bulbs[0].claimed);
    pair_tick(c, t, 4000, {heartbeat(saved_key, persisted.bulbs[0].light_id)});
    assert(c.discovery_.bulbs[0].claimed && pair_state(c) == "success");
}

static void test_issue70_grace_and_storage()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,3500,{pair_identity(4)});
    pair_tick(c,t,6000,{pair_identity(4),pair_identity(5)});
    assert(pair_candidates(c) == 2 && c.discovery_.count == 0 && pair_writes() == 0);
    pair_next(c);
    assert(pair_state(c) == "Select a listed DID, then press Add light");
    select_pair_candidate(c,2); pair_next(c); pair_tick(c,t,4000,{pair_identity(5)});
    assert(pair_writes() > 0 && c.discovery_.bulbs[0].did[0] == 5);

    pair_mesh(0); TestController d; esp32_ble_tracker::ESP32BLETracker dt; pair_boot(d,dt);
    pair_next(d); pair_tick(d,dt,2000,{pair_identity(4)});
    test_sync_fail_after = 0;
    pair_tick(d,dt,8000,{pair_identity(4)});
    test_sync_fail_after = -1;
    assert(pair_state(d) == "storage_error" && pair_writes() == 0 && d.discovery_.count == 0);
}

static void test_review_single_unselected()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    pair_next(c); pair_tick(c,t,4000,{pair_identity(4),pair_identity(5)});
    assert(pair_writes() == 0 && c.discovery_.count == 0);
    assert(s.state == "Select a listed DID, then press Add light stage=seen 060504030204 060504030205");
    select_pair_candidate(c,1); pair_next(c); pair_tick(c,t,4000,{pair_identity(4)});
    assert(pair_writes() > 0);
    for (const auto &ad : test_advertisements) {
        auto body=pair_body(ad);
        if (((body[0] >> 4) & 7) == 2) assert(body[4] == 4);
    }
}
static void test_review_stale_index()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    select_pair_candidate(c,1); select_pair_candidate(c,17);
    const std::string invalid_state=pair_state(c);
    pair_next(c); pair_tick(c,t,4000,{pair_identity(4),pair_identity(5)});
    assert(pair_writes() == 0);
    assert(invalid_state == "Invalid index; select then Add light");
    assert(s.state == "Select a listed DID, then press Add light stage=seen 060504030204 060504030205");
    select_pair_candidate(c,2); pair_next(c); pair_tick(c,t,4000,{pair_identity(5)});
    assert(pair_writes() > 0);
    for (const auto &ad : test_advertisements) {
        auto body=pair_body(ad);
        if (((body[0] >> 4) & 7) == 2) assert(body[4] == 5);
    }
}

static void test_review_stale_index_confirmed()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    select_pair_candidate(c,1); pair_next(c); pair_tick(c,t,4000,{pair_identity(4)});
    const auto writes=pair_writes(); assert(writes > 0);
    const auto saved=c.discovery_;
    select_pair_candidate(c,17);
    assert(std::memcmp(&saved,&c.discovery_,sizeof(saved)) == 0);
    assert(s.state == "Selection unchanged. Use Add light to retry selected=060504030204 stage=write attempted; SET_KEY recorded 2 time(s) with this firmware");
    pair_tick(c,t,10000,{pair_identity(4),pair_identity(5)});
    assert(pair_writes() == writes);
    retry_pair(c); pair_tick(c,t,4000,{pair_identity(4),pair_identity(5)});
    assert(pair_writes() > writes);
    for (const auto &ad : test_advertisements) {
        auto body=pair_body(ad);
        if (((body[0] >> 4) & 7) == 2) assert(body[4] == 4);
    }
}
static void test_review_invalid_confirmed()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    select_pair_candidate(c,1); pair_next(c); pair_tick(c,t,4000,{pair_identity(4)});
    const auto writes=pair_writes(); assert(writes > 0);
    select_pair_candidate(c,17);
    assert(pair_state(c) == "Selection unchanged. Use Add light to retry");
    pair_tick(c,t,10000,{pair_identity(4)});
    assert(pair_writes() == writes && c.discovery_.count == 1 && c.discovery_.bulbs[0].did[0] == 4);
}
static void test_review_invalidate_save_failure()
{
    for (bool invalid : {true, false}) {
        pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
        pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
        select_pair_candidate(c,1);
        test_sync_fail_after=0;
        select_pair_candidate(c,invalid ? 17 : 2);
        test_sync_fail_after=-1;
        assert(pair_state(c) == "storage_error");
        pair_next(c); pair_tick(c,t,4000,{pair_identity(4),pair_identity(5),pair_identity(6)});
        assert(pair_writes() == 0 && pair_state(c) == "storage_error");
        select_pair_candidate(c,2); pair_next(c); pair_tick(c,t,4000,{pair_identity(5)});
        assert(pair_writes() > 0);
        for (const auto &ad : test_advertisements) {
            auto body=pair_body(ad);
            if (((body[0] >> 4) & 7) == 2) assert(body[4] == 5);
        }
    }
}
static void test_review_stale_index_reboot()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    select_pair_candidate(c,1); select_pair_candidate(c,17);
    DiscoveryRecord saved{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
    assert(saved.count == 0 && "invalid selection must not survive in the pending record");
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt; pair_boot(reboot,rt);
    assert(reboot.discovery_.count == 0 && pair_writes() == 0);
    pair_next(reboot); pair_tick(reboot,rt,2000,{pair_identity(5)});
    select_pair_candidate(reboot,1); pair_next(reboot); pair_tick(reboot,rt,4000,{pair_identity(5)});
    assert(pair_writes() > 0);
}
static void test_issue64_recovery_stages()
{
    for (bool cancel : {false, true}) {
        pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
        FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
        pair_next(c); pair_tick(c,t,2000,{pair_identity(4)});
        select_pair_candidate(c,1); pair_next(c);
        c.pairing_round_=2; c.clear_queue(); c.send_pairing_round_();
        assert(c.pairing_attempts() == 1);
        if (cancel) {
            pair_next(c);
            assert(s.state == "cancelled_pending selected=060504030204 stage=write attempted; SET_KEY recorded 1 time(s) with this firmware");
        } else {
            test_now += 35000; c.loop(); t.tick(c);
            assert(s.state == "Window expired. Use Identify pending light or retry with Add light selected=060504030204 stage=write attempted; SET_KEY recorded 1 time(s) with this firmware reason=no_confirmation_after_write");
        }
        const auto saved=c.discovery_;
        TestController reboot; esp32_ble_tracker::ESP32BLETracker rt;
        FastconPairingSensor rs; rs.set_controller(&reboot); reboot.set_pairing_sensor(&rs); pair_boot(reboot,rt);
        assert(std::memcmp(&saved,&reboot.discovery_,sizeof(saved)) == 0);
        assert(rs.state == "Selection retained. Use Identify pending light or retry with Add light selected=060504030204 stage=write attempted; SET_KEY recorded 1 time(s) with this firmware");
    }
}
static void test_issue64_adoption_blob_failure()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4)});
    select_pair_candidate(c,1); pair_next(c);
    c.pairing_round_ = 2; c.clear_queue(); c.send_pairing_round_();
    assert(c.pairing_attempts() == 1);
    test_fail_save_key = 1 ^ 0x4154544dU;
    c.confirm_bulb_(0);
    test_fail_save_key = 0;
    assert(c.discovery_.bulbs[0].claimed == 1);
    DiscoveryRecord record{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&record));
    assert(record.bulbs[0].claimed == 1);
    std::array<uint8_t,16> blob{};
    assert((global_preferences->make_preference<std::array<uint8_t,16>>(1 ^ 0x4154544dU,true).load(&blob)));
    assert(blob[0] == 1 && c.pairing_attempts_[0] == blob[0]);
    assert(c.pairing_attempts() == 0); // claimed records never expose a pending stage
}
static void test_issue64_counter_persists()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4)});
    select_pair_candidate(c,1);
    const DiscoveryRecord reserved = c.discovery_;
    pair_next(c);
    c.pairing_round_ = 2;
    c.clear_queue();
    c.send_pairing_round_();
    assert(c.queue_.size() == 1);
    assert(std::memcmp(&reserved, &c.discovery_, sizeof(reserved)) == 0);
    assert(sensor.state == "pairing selected=060504030204 stage=write attempted; SET_KEY recorded 1 time(s) with this firmware");
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt;
    FastconPairingSensor restored; restored.set_controller(&reboot); reboot.set_pairing_sensor(&restored);
    pair_boot(reboot,rt);
    assert(std::memcmp(&reserved, &reboot.discovery_, sizeof(reserved)) == 0);
    assert(restored.state == "Selection retained. Use Identify pending light or retry with Add light selected=060504030204 stage=write attempted; SET_KEY recorded 1 time(s) with this firmware");
    reboot.clear_pairing();
    std::array<uint8_t,16> cleared{};
    assert((global_preferences->make_preference<std::array<uint8_t,16>>(1 ^ 0x4154544dU,true).load(&cleared)));
    assert((cleared == std::array<uint8_t,16>{}));
    TestController after_clear; esp32_ble_tracker::ESP32BLETracker ct; pair_boot(after_clear,ct);
    assert((after_clear.pairing_attempts_ == std::array<uint8_t,16>{}));
}
static void test_issue64_high_light_id()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    std::vector<FastconLight> explicit_lights;
    explicit_lights.reserve(16);
    for (uint8_t id = 1; id <= 16; ++id) explicit_lights.emplace_back(id);
    for (auto &light : explicit_lights) c.register_light(&light);
    pair_boot(c,t);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4)});
    select_pair_candidate(c,1);
    assert(c.discovery_.count == 1 && c.discovery_.bulbs[0].light_id == 17);
}
static void test_issue64_reserved_stage()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4)});
    select_pair_candidate(c,1);
    DiscoveryRecord saved{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
    assert(saved.count == 1 && saved.bulbs[0].did[0] == 4 && saved.bulbs[0].light_id == 1);
    assert(pair_writes() == 0);
    assert(sensor.state == "Selected; press Add light selected=060504030204 stage=reserved");
}
static void test_issue62_four_shared_candidates()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c);
    pair_tick(c,t,2000,{pair_identity(3),pair_identity(1),pair_identity(3),pair_identity(4),pair_identity(2)});
    assert(pair_candidates(c) == 4 && "four distinct shared-address DIDs must be staged");
    assert(pair_writes() == 0 && "discovery alone must not authorize a key write");
    const std::array<uint8_t,4> order{4,2,1,3};
    for (unsigned step=0; step<order.size(); ++step) {
        const uint8_t did=order[step];
        if (step != 0) {
            pair_next(c);
            pair_tick(c,t,2000,{pair_identity(2),pair_identity(4),pair_identity(1),pair_identity(3),pair_identity(2)});
        }
        unsigned idx=0;
        for (unsigned i=0; i<c.pairing_candidates().size(); ++i)
            if (c.pairing_candidates()[i].did[0] == did) idx=i+1;
        assert(idx != 0);
        if (step == 0) assert(idx == 3);
        select_pair_candidate(c,idx);
        DiscoveryRecord saved{};
        assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
        assert(saved.count == step+1 && saved.bulbs[step].did[0] == did && !saved.bulbs[step].claimed);
        for (unsigned i=0;i<step;++i) assert(saved.bulbs[i].did[0] == order[i] && saved.bulbs[i].light_id == i+1);
        const auto before=test_advertisements.size();
        pair_next(c); pair_tick(c,t,4000,{pair_identity(did)});
        bool wrote=false;
        for (unsigned i=before; i<test_advertisements.size(); ++i) {
            const auto body=pair_body(test_advertisements[i]);
            if (((body[0] >> 4) & 7) != 2) continue;
            wrote=true; assert(body[4] == did && body[10] == step+1);
            assert(std::equal(body.begin()+12,body.end(),saved.key.begin()));
        }
        assert(wrote);
        pair_tick(c,t,1500,{heartbeat(saved.key,step+1)});
        assert(c.discovery_.bulbs[step].claimed);
    }
}

static void test_issue62_timeout_without_selection()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); pair_tick(c,t,26000); pair_tick(c,t,9000,{pair_identity(4)});
    assert(c.discovery_.count == 0 && "expiry without selection must not reserve a target");
    assert(pair_writes() == 0);
    assert(sensor.state == "Window expired; press Add light and power-cycle bulbs, then select a DID reason=missed_deadline");
}

static void test_issue62_overflow_candidates()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(5),pair_identity(2),pair_identity(4),pair_identity(1),pair_identity(3)});
    assert(pair_candidates(c) == 5 && "all five responders must be listed even with only four slots");
    assert(pair_writes() == 0);
    for (unsigned step=0; step<4; ++step) {
        const uint8_t did=static_cast<uint8_t>(step+1);
        if (step) {
            pair_next(c);
            pair_tick(c,t,2000,{pair_identity(5),pair_identity(2),pair_identity(4),pair_identity(1),pair_identity(3)});
        }
        unsigned idx=0;
        for (unsigned i=0; i<c.pairing_candidates().size(); ++i)
            if (c.pairing_candidates()[i].did[0] == did) idx=i+1;
        assert(idx);
        select_pair_candidate(c,idx); pair_next(c); pair_tick(c,t,4000,{pair_identity(did)});
        pair_tick(c,t,1500,{heartbeat(app_mesh_key(1234),step+1)});
        assert(c.discovery_.bulbs[step].claimed);
    }
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(5)});
    assert(pair_candidates(c)==1);
    select_pair_candidate(c,1);
    assert(sensor.state.find("No free slot") != std::string::npos);
    assert(c.discovery_.count == 4);
}

static void test_issue62_candidate_bound()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c);
    std::vector<std::vector<uint8_t>> frames;
    for (uint8_t i=1; i<=16; ++i) frames.push_back(pair_identity(i));
    pair_tick(c,t,2000,frames);
    assert(pair_candidates(c)==16 && sensor.state.size() <= 255);
    for (const auto &candidate : c.pairing_candidates()) {
        char did[13];
        snprintf(did,sizeof(did),"%02x%02x%02x%02x%02x%02x",candidate.did[5],candidate.did[4],candidate.did[3],candidate.did[2],candidate.did[1],candidate.did[0]);
        assert(sensor.state.find(did) != std::string::npos);
    }
    select_pair_candidate(c,257);
    assert(pair_state(c) == "Invalid index; select then Add light" && c.discovery_.count == 0 && sensor.state.size() <= 255);
    pair_tick(c,t,1000,{pair_identity(17)});
    assert(pair_state(c) == "Too many candidates; power fewer bulbs and press Add light again" && pair_writes() == 0);
}
// Add light after an idle/failed discovery must still see bulb identities:
// the FAILED phase gate used to reject every frame outside a scan burst.
static void test_issue82_add_after_failed_discovery()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    c.discovery_.phase = DiscoveryPhase::FAILED;
    pair_next(c);
    assert(c.discovery_.phase == DiscoveryPhase::RETAINED);
    pair_tick(c,t,2000,{pair_identity(4)});
    assert(pair_candidates(c) == 1);
}
// Issue 82: a keyed identity arriving after the window closed still confirms
// the pending record; the bulb goes BLE-silent the moment it adopts the key.
static void test_pair_late_keyed_identity_confirms_pending()
{
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    auto cleared = pair_mesh(0); cleared.key = {}; cleared.key_known = 0;
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&cleared));
    pair_boot(c, t);
    pair_next(c);
    pair_tick(c, t, 4000, {pair_identity(4)});
    assert(pair_writes() == 0);
    pair_tick(c, t, 31000, {});
    assert(pair_writes() > 0 && c.discovery_.count == 1 && c.discovery_.bulbs[0].pending());
    std::vector<uint8_t> frame(16, 0);
    frame[0] = 0x4e;
    frame[5] = static_cast<uint8_t>(c.discovery_.bulbs[0].light_id ^ c.mesh_key_[1]);
    for (unsigned i = 0; i < 4; i++) frame[12 + i] = c.mesh_key_[i];
    pair_tick(c, t, 12000, {frame});
    assert(c.discovery_.bulbs[0].claimed);
}

// Issue 82: rekey_all migrates every slot to a new key under the runtime key,
// so silent app-keyed bulbs can be claimed without identity emission.
static void test_pair_rekey_all_migrates_slots()
{
    pair_mesh(1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    c.set_mesh_key(app_mesh_key(9238));
    const auto new_key = app_mesh_key(5678);
    assert(c.rekey_all(new_key) == 4);
    assert(c.mesh_key_ == new_key);
    assert(c.discovery_.count == 4);
    pair_tick(c, t, 5000);
    assert(int(test_advertisements.size()) >= 4);
}

// Issue 82 follow-up: assign_macs seeds real wire-order DIDs so rekey_all's
// SET_KEY carries the MAC the bulbs match on; renumbering keeps slots 1..max.
static void test_pair_assign_macs_seeds_dids()
{
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    c.assign_macs({"e81656e9a937", "e81656e97d7a", "e81656e7be42", "e81656e8a2cd"});
    assert(c.discovery_.count == 4);
    const std::array<uint8_t, 6> want_a937{0x37, 0xa9, 0xe9, 0x56, 0x16, 0xe8};
    assert(c.discovery_.bulbs[0].did == want_a937);
    const auto nk = app_mesh_key(5678);
    assert(c.rekey_all(nk) == 4);
    assert(c.discovery_.bulbs[3].did == c.discovery_.bulbs[3].did);
    assert(c.discovery_.bulbs[0].did == want_a937);
}

static void test_issue62_selection_storage_failure()
{
    for (int failure : {0,1,2}) {
        pair_mesh(0);
        TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
        pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
        const auto before=c.discovery_;
        if (failure == 2) test_fail_save_key=1; else test_sync_fail_after=failure;
        test_log_info_lines.clear();
        select_pair_candidate(c,2);
        test_fail_save_key=0; test_sync_fail_after=-1;
        assert_full_diagnostic_line("pair_next", "rejected:storage_error", {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
        assert(pair_state(c) == "storage_error" && pair_writes() == 0);
        assert(std::memcmp(&before,&c.discovery_,sizeof(before)) == 0);
        assert(global_preferences->sync());
        DiscoveryRecord saved{};
        assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
        assert(std::memcmp(&before,&saved,sizeof(before)) == 0);
    }
}
static void test_issue62_expiry_after_selection()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    select_pair_candidate(c,2); pair_tick(c,t,35000);
    assert(c.discovery_.count == 1 && c.discovery_.bulbs[0].did[0] == 5);
    assert(sensor.state == "Window expired. Use Identify pending light or retry with Add light selected=060504030205 stage=reserved reason=missed_deadline");
}
static void test_issue62_reboot_after_lost_confirmation()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    select_pair_candidate(c,2); pair_next(c); pair_tick(c,t,4000,{pair_identity(5)});
    assert(pair_writes() > 0);
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt;
    FastconPairingSensor sensor; sensor.set_controller(&reboot); reboot.set_pairing_sensor(&sensor);
    const auto count=test_advertisements.size(); pair_boot(reboot,rt); pair_tick(reboot,rt,1000);
    assert(test_advertisements.size() == count);
    assert(sensor.state == "Selection retained. Use Identify pending light or retry with Add light selected=060504030205 stage=write attempted; SET_KEY recorded 2 time(s) with this firmware");
}
static void test_issue62_stale_selection()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    select_pair_candidate(c,1); pair_tick(c,t,35000);
    retry_pair(c); pair_tick(c,t,3000,{pair_identity(5)});
    assert(sensor.state == "stale selection; power-cycle the selected bulb selected=060504030204 stage=reserved");
}
static void test_issue62_selection_survives_restart()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    select_pair_candidate(c,2); pair_tick(c,t,35000);
    assert(sensor.state == "Window expired. Use Identify pending light or retry with Add light selected=060504030205 stage=reserved reason=missed_deadline");
    const auto writes=pair_writes(); retry_pair(c);
    assert(sensor.state == "Retry active; power-cycle selected bulb selected=060504030205 stage=reserved");
    pair_tick(c,t,5000,{pair_identity(5)});
    assert(pair_writes() > writes && "retry must retain the previously selected DID");
    for (const auto &ad : test_advertisements) {
        const auto body=pair_body(ad);
        if (((body[0] >> 4) & 7) == 2) assert(body[4] == 5);
    }
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt;
    FastconPairingSensor restored; restored.set_controller(&reboot); reboot.set_pairing_sensor(&restored);
    pair_boot(reboot,rt);
    assert(restored.state == "Selection retained. Use Identify pending light or retry with Add light selected=060504030205 stage=write attempted; SET_KEY recorded 3 time(s) with this firmware");
    retry_pair(reboot); pair_tick(reboot,rt,35000,{pair_identity(4)});
    assert(pair_state(reboot) == "timeout_pending");
    assert(restored.state == "Window expired. Use Identify pending light or retry with Add light selected=060504030205 stage=write attempted; SET_KEY recorded 3 time(s) with this firmware reason=missed_deadline");
    assert(reboot.discovery_.bulbs[0].did[0] == 5);
}

static void test_issue63_no_eligible_terminal()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); pair_tick(c,t,35000);
    assert(pair_state(c) == "no_eligible_identity");
    assert(sensor.state == "No bulb found; 30 s, 12 WAKE scheduled. Press Add light and power-cycle bulbs reason=no_eligible_reply");
    pair_mesh(0);
    TestController d; esp32_ble_tracker::ESP32BLETracker dt; pair_boot(d,dt);
    pair_next(d); pair_tick(d,dt,26000); pair_tick(d,dt,9000,{pair_identity(4)});
    assert(pair_state(d) == "Window expired; press Add light and power-cycle bulbs, then select a DID");
    pair_mesh(0);
    TestController e; esp32_ble_tracker::ESP32BLETracker et; pair_boot(e,et);
    FastconPairingSensor quiet; quiet.set_controller(&e); e.set_pairing_sensor(&quiet);
    pair_next(e); esp32_ble::test_ble.active = false;
    pair_tick(e,et,35000); esp32_ble::test_ble.active = true;
    assert(pair_state(e) == "no_eligible_identity");
    assert(quiet.state == "No bulb found; 30 s, 0 WAKE scheduled. Press Add light and power-cycle bulbs reason=no_eligible_reply");
}

static void test_pair_shared_mac()
{
    const auto old = pair_mesh(1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4),pair_identity(5)});
    assert(pair_candidates(c) == 2 && pair_writes() == 0);
    pair_next(c); pair_tick(c,t,1000);
    assert(pair_state(c) == "Select a listed DID, then press Add light" && c.warning && pair_writes() == 0);
    assert(c.discovery_.count == 1); pair_stable(old,c);
}
static void pair_stage(TestController &c, esp32_ble_tracker::ESP32BLETracker &t)
{
    pair_next(c); pair_tick(c,t,1500,{pair_identity(4)});
    assert(pair_candidates(c) == 1 && pair_writes() == 0);
    select_pair_candidate(c,1); // A sole responder now needs explicit selection before confirmation.
    pair_next(c); // owner confirms the selected DID, not the advertiser MAC
}
static void test_pair_fourth()
{
    const auto old = pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    FastconLight fourth(0); fourth.set_slot(4); fourth.set_controller(&c); c.register_light(&fourth);
    light::LightState fourth_state; fourth_state.output = &fourth; fourth.setup_state(&fourth_state);
    pair_boot(c,t); test_log_info_lines.clear(); pair_stage(c,t);
    DiscoveryRecord saved{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
    assert(saved.count == 4 && saved.bulbs[3].light_id == 4 && !saved.bulbs[3].claimed);
    assert(saved.key == old.key && saved.bulbs[3].did[0] == 4 && pair_writes() == 0);
    pair_tick(c,t,2500,{pair_identity(4)});
    assert(pair_writes() > 0);
    for (const auto &ad : test_advertisements) {
        const auto body = pair_body(ad);
        if (((body[0] >> 4) & 7) != 2) continue;
        assert(std::equal(body.begin()+4,body.begin()+10,saved.bulbs[3].did.begin()));
        assert(body[10] == 4 && body[11] == 1 && std::equal(body.begin()+12,body.end(),old.key.begin()));
    }
    // Shared MAC with another numbered bulb must not confirm or repair this DID.
    pair_tick(c,t,500,{heartbeat(old.key,1)});
    assert(!c.discovery_.bulbs[3].claimed);
    pair_tick(c,t,1500,{heartbeat(old.key,4)});
    assert(pair_state(c) == "success" && fourth.get_light_id() == 4 && c.ready());
    assert_full_diagnostic_line("pair_next", "success", {{"candidates", "1"}, {"did", "060504030204"}, {"slot", "4"}});
    pair_stable(old,c);
    pair_tick(c,t,1000);
    receive(c,state_heartbeat(old.key,4,0xbf));
    assert(fourth_state.current_values.is_on() && fourth_state.current_values.get_brightness() < 1.0f);
    assert(c.is_queue_empty()); // passive telemetry never writes back
    const auto ads = test_advertisements.size();
    assert(c.queueCommand(4,c.single_control(4,{0x80})));
    pair_tick(c,t,1000); assert(test_advertisements.size() == ads + 1);
}
static void test_pair_repeated()
{
    const auto old = pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,1000,{pair_identity(2)}); pair_tick(c,t,500);
    assert(pair_state(c) == "searching" && pair_candidates(c) == 0 && pair_writes() == 0);
    assert(c.discovery_.count == 3); pair_stable(old,c);
}
static void test_pair_full()
{
    const auto old = pair_mesh(4);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,1500,{pair_identity(5)});
    pair_next(c); // Even a sole responder must be explicitly selected before capacity is checked.
    assert(pair_state(c) == "Select a listed DID, then press Add light" && pair_writes() == 0);
    select_pair_candidate(c,1);
    assert(pair_state(c) == "No free slot; back up and review mappings" && c.warning && pair_writes() == 0);
    assert(c.discovery_.count == 4); pair_stable(old,c);
}
static void test_pair_lost()
{
    const auto old = pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t); pair_stage(c,t);
    pair_tick(c,t,35000,{pair_identity(4)});
    assert(pair_state(c) == "timeout_pending" && c.warning && c.ready());
    assert(pair_writes() > 0 && pair_writes() <= 3);
    const auto n = pair_writes();
    pair_tick(c,t,35000,{pair_identity(4)}); assert(pair_writes() == n);
    DiscoveryRecord saved{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
    assert(saved.count == 4 && saved.key == old.key && saved.bulbs[3].did[0] == 4 && saved.bulbs[3].light_id == 4 && !saved.bulbs[3].claimed);
    test_log_info_lines.clear();
    pair_next(c); assert(pair_state(c) == "retrying");
    pair_tick(c,t,4000,{pair_identity(4)}); assert(pair_writes() > n);
    pair_tick(c,t,1500,{heartbeat(old.key,4)}); assert(pair_state(c) == "success");
    assert_full_diagnostic_line("retry", "success", {{"did", "060504030204"}, {"slot", "4"}});
    pair_stable(old,c);
}
static void test_pair_reboot()
{
    const auto old = pair_mesh(3,true);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t); pair_tick(c,t,60000,{pair_identity(4)});
    assert(test_advertisements.empty() && c.ready() && pair_state(c) == "pending_retry");
    pair_stable(old,c);
    retry_pair(c); pair_tick(c,t,4000,{pair_identity(4)}); assert(pair_writes() > 0);
    pair_tick(c,t,1500,{heartbeat(old.key,4)}); assert(pair_state(c) == "success");
}
static void test_pair_timeout()
{
    const auto old = pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,26000); pair_tick(c,t,9000,{pair_identity(4)});
    assert(pair_state(c) == "Window expired; press Add light and power-cycle bulbs, then select a DID" && c.warning && c.ready() && pair_writes() == 0);
    assert(c.discovery_.count == 3); pair_stable(old,c);
    pair_stage(c,t); pair_tick(c,t,4000,{pair_identity(4)}); assert(pair_writes() > 0);
    pair_tick(c,t,1500,{heartbeat(old.key,4)}); assert(pair_state(c) == "success");
}
static void test_pair_ambiguity()
{
    const auto old = pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,35000,{pair_identity(4),pair_identity(5)});
    assert(pair_candidates(c) == 2 && pair_state(c) == "Window expired; press Add light and power-cycle bulbs, then select a DID" && c.warning && c.ready());
    assert(pair_writes() == 0 && c.discovery_.count == 3); pair_stable(old,c);
}
static void test_pair_interlock()
{
    pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    c.adv_state_ = TestController::AdvertiseState::RADIO_UNKNOWN;
    pair_next(c); retry_pair(c); pair_tick(c,t,35000);
    assert(pair_state(c) == "radio_unknown" && c.warning && test_advertisements.empty() && t.starts == 0);
}
static void test_pair_cancel_storage()
{
    const auto old = pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t); pair_stage(c,t);
    test_log_info_lines.clear();
    pair_next(c); // a third press cancels an already-confirmed session
    assert_full_diagnostic_line("pair_next", "cancelled", {{"slot", "4"}, {"did", "060504030204"}});
    pair_tick(c,t,35000); assert(pair_state(c) == "cancelled_pending" && pair_writes() == 0);
    assert(c.discovery_.count == 4); pair_stable(old,c);
    test_log_info_lines.clear();
    retry_pair(c); test_storage_ok = false; pair_tick(c,t,4000,{pair_identity(4)}); test_storage_ok = true;
    assert_full_diagnostic_line("retry", "storage_error", {{"slot", "4"}, {"did", "060504030204"}});
    assert(pair_writes() == 0 && pair_state(c) == "storage_error");
}


static void test_pair_silence()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c);
    auto ineligible = pair_identity(4); ineligible[12] ^= 1;
    pair_tick(c,t,35000,{ineligible});
    assert(pair_state(c) == "no_eligible_identity" && c.warning && pair_writes() == 0);
    assert(c.discovery_.count == 0 && test_advertisements.size() <= 12);
    const auto ads = test_advertisements.size(); const auto scans = t.starts;
    pair_tick(c,t,35000); assert(test_advertisements.size() == ads && t.starts == scans);
}
static void test_pair_radio_late()
{
    pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t); pair_stage(c,t);
    c.auto_stop_completion = false;
    pair_tick(c,t,15000,{pair_identity(4)});
    assert(c.adv_state_ == TestController::AdvertiseState::RADIO_UNKNOWN);
    pair_tick(c,t,1000);
    assert(pair_state(c) == "radio_unknown" && c.warning && c.discovery_.count == 4);
    const auto n = test_advertisements.size(); const auto scans = t.starts;
    pair_tick(c,t,35000); assert(test_advertisements.size() == n && t.starts == scans);
    esp_ble_gap_cb_param_t stop{};
    c.gap_event_handler(ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT,&stop); c.auto_stop_completion = true;
    pair_tick(c,t,15000,{pair_identity(4)}); assert(test_advertisements.size() == n);
    retry_pair(c); pair_tick(c,t,4000,{pair_identity(4)}); assert(test_advertisements.size() > n);
}
static void test_pair_disabled_wrap()
{
    pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    test_now = UINT32_MAX - 10000;
    pair_next(c); esp32_ble::test_ble.active = false;
    pair_tick(c,t,35000); esp32_ble::test_ble.active = true;
    assert(pair_state(c) == "no_eligible_identity" && c.warning && test_advertisements.empty());
    pair_tick(c,t,1000); assert(c.ready());
}
static void test_pair_pending_dedup()
{
    const auto old = pair_mesh(3,true);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    retry_pair(c); assert(pair_state(c) == "retrying");
    pair_tick(c,t,3000,{pair_identity(4),pair_identity(4)});
    assert(c.discovery_.count == 4 && pair_writes() > 0); pair_stable(old,c);
}

// Port of the independent review's stopped-factory probe: production setup and
// Clear Pairing, not the legacy prepare() fixture or reboot migration.
static void test_stopped_factory_probe()
{
    test_preferences.clear(); test_advertisements.clear();
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    c.set_preference_key(1); c.set_discovery(&t,4,1); c.setup();
    c.clear_pairing();
    pair_tick(c,t,2500,{pair_identity(4)});
    assert(c.discovery_.count == 0 && test_advertisements.empty());
    legacy_factory_fixture(c);
    pair_tick(c,t,2500,{pair_identity(4)});
    assert(c.discovery_.count == 1 && !c.discovery_.bulbs[0].claimed && c.discovery_stopped_);
    retry_pair(c);
    std::cout << "STOPPED FACTORY RETRY observed state=" << pair_state(c)
              << " phase=" << unsigned(c.discovery_.phase) << " stopped=" << c.discovery_stopped_ << std::endl;
    assert(pair_state(c) == "retrying" && "Explicit Retry pending must resume a stopped pending FACTORY record without requiring reboot");
}

// Decode every retry packet: only the selected saved DID/number may be keyed or
// probed. Count the actual advertisements rather than trusting session counters.
static void assert_factory_retry_radio(const DiscoveryRecord &old, unsigned target, bool exhausted = false)
{
    unsigned wakes = 0, writes = 0, probes = 0;
    for (const auto &ad : test_advertisements) {
        const auto body = pair_body(ad, old.key);
        const unsigned type = (body[0] >> 4) & 7;
        if (type == 0) ++wakes;
        else if (type == 2) {
            ++writes;
            assert(std::equal(body.begin()+4, body.begin()+10, old.bulbs[target].did.begin()));
            assert(body[10] == old.bulbs[target].light_id && body[11] == 1);
            assert(std::equal(body.begin()+12, body.end(), old.key.begin()));
        } else {
            ++probes;
            assert(type == 5 && (body[4] & 15) == 2 && body[5] == old.bulbs[target].light_id);
        }
    }
    assert(wakes <= 12 && writes > 0 && writes <= 3 && probes > 0 && probes <= 30);
    if (exhausted) assert(wakes == 12 && writes == 3);
}

static void test_retry_stopped_factory_empty()
{
    test_preferences.clear(); test_advertisements.clear();
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    FastconLight slot(0); slot.set_slot(1); slot.set_controller(&c); c.register_light(&slot);
    c.set_preference_key(1); c.set_discovery(&t,4,1); c.setup();
    legacy_factory_fixture(c);
    const auto key = c.mesh_key_;
    pair_tick(c,t,2500,{pair_identity(4)});
    assert(c.discovery_.phase == DiscoveryPhase::FACTORY && c.discovery_stopped_);
    assert(c.discovery_.count == 1 && !c.discovery_.bulbs[0].claimed && slot.get_light_id() == 0);
    const auto old = c.discovery_;
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1,true);
    DiscoveryRecord saved{};
    assert(pref.load(&saved) && std::memcmp(&saved, &old, sizeof(saved)) == 0);

    // Even a stopped FACTORY state must respect the unknown-radio interlock.
    c.adv_state_ = TestController::AdvertiseState::RADIO_UNKNOWN;
    retry_pair(c);
    assert(pair_state(c) == "radio_unknown" && c.discovery_.phase == DiscoveryPhase::FACTORY);
    pair_stable(old,c);
    c.adv_state_ = TestController::AdvertiseState::IDLE;
    test_advertisements.clear();
    const auto start = test_now;
    const auto scans = t.starts;
    retry_pair(c);
    assert(pair_state(c) == "retrying");
    assert(c.discovery_.phase == DiscoveryPhase::RETAINED && !c.discovery_stopped_);
    pair_stable(old,c);
    pair_tick(c,t,29990,{pair_identity(4),pair_identity(5)});
    assert(pair_state(c) == "retrying");
    pair_tick(c,t,20,{pair_identity(4)});
    assert(test_now - start == 30010 && pair_state(c) == "timeout_pending");
    pair_tick(c,t,1000); // drain the last transport/scan handoff
    assert_factory_retry_radio(old,0,true);
    std::cout << "Stopped factory retry: scans=" << t.starts - scans
              << " records=" << unsigned(c.discovery_.count) << " slot=" << unsigned(slot.get_light_id()) << std::endl;
    // Every confirmed scan consumes the existing 200 ms burst within 30 s.
    assert(t.starts - scans <= 30000 / 200 + 1 && c.discovery_.count == 1 && slot.get_light_id() == 0);
    pair_stable(old,c);
    assert(pref.load(&saved) && saved.key == key && saved.count == old.count);
    assert(std::memcmp(saved.bulbs.data(), old.bulbs.data(), sizeof(saved.bulbs)) == 0);
    const auto ads = test_advertisements.size(); const auto stopped_scans = t.starts;
    pair_tick(c,t,35000,{pair_identity(4)});
    // A pending record keeps the low-duty listener armed for late keyed
    // confirmations; idle factory identities must not re-arm retries or ads.
    assert(test_advertisements.size() == ads && t.starts >= stopped_scans);

    // No reboot, key rotation or slot reassignment is needed for confirmation.
    retry_pair(c); assert(pair_state(c) == "retrying");
    pair_tick(c,t,1500,{heartbeat(key,old.bulbs[0].light_id)});
    assert(pair_state(c) == "success" && c.discovery_.bulbs[0].claimed);
    assert(c.discovery_.count == 1 && c.mesh_key_ == key && c.discovery_.key == key);
    assert(c.discovery_.bulbs[0].did == old.bulbs[0].did && c.discovery_.bulbs[0].light_id == old.bulbs[0].light_id);
    assert(slot.get_light_id() == old.bulbs[0].light_id && c.ready());
    assert(pref.load(&saved) && saved.key == key && saved.bulbs[0].claimed);
    assert(saved.bulbs[0].did == old.bulbs[0].did && saved.bulbs[0].light_id == old.bulbs[0].light_id);
}

static void test_retry_stopped_factory_partial()
{
    // Include two pending targets as well as the requested one-pending case to
    // prove stable record/slot order, not identity-byte or arrival-at-retry order.
    for (unsigned pending : {1u,2u}) {
        test_preferences.clear(); test_advertisements.clear();
        TestController c; esp32_ble_tracker::ESP32BLETracker t;
        FastconLight first(0), second(0), third(0), fourth(0);
        std::vector<FastconLight *> slots{&first,&second,&third,&fourth};
        for (unsigned i = 0; i < slots.size(); ++i) {
            slots[i]->set_slot(i+1); slots[i]->set_controller(&c); c.register_light(slots[i]);
        }
        c.set_preference_key(1); c.set_discovery(&t,4,4); c.setup(); legacy_factory_fixture(c);
        const auto key = c.mesh_key_;
        std::vector<std::vector<uint8_t>> identities{pair_identity(1),pair_identity(2),pair_identity(4)};
        if (pending == 2) identities.push_back(pair_identity(3));
        pair_tick(c,t,1500,identities);
        assert(c.discovery_.count == 2 + pending);
        pair_tick(c,t,1500,{heartbeat(key,1),heartbeat(key,2)});
        pair_tick(c,t,2500);
        assert(c.discovery_.phase == DiscoveryPhase::FACTORY && c.discovery_stopped_);
        assert(c.discovery_.bulbs[0].claimed && c.discovery_.bulbs[1].claimed && !c.discovery_.bulbs[2].claimed);
        assert(first.get_light_id() == 1 && second.get_light_id() == 2 && third.get_light_id() == 0);
        const auto old = c.discovery_;
        test_advertisements.clear();
        retry_pair(c); assert(pair_state(c) == "retrying");
        assert(c.discovery_.phase == DiscoveryPhase::RETAINED); pair_stable(old,c);
        // A later pending number and unrelated DID cannot hijack this retry.
        pair_tick(c,t,4000,{pair_identity(4),pair_identity(5),heartbeat(key,4)});
        assert(pair_state(c) == "retrying" && c.discovery_.count == old.count);
        assert_factory_retry_radio(old,2);
        pair_stable(old,c);
        pair_tick(c,t,1500,{heartbeat(key,3)});
        assert(pair_state(c) == "success" && third.get_light_id() == 3);
        auto expected = old; expected.phase = DiscoveryPhase::RETAINED; expected.bulbs[2].claimed = 1;
        assert(std::memcmp(&c.discovery_, &expected, sizeof(expected)) == 0);
        DiscoveryRecord saved{};
        assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
        assert(std::memcmp(&saved, &expected, sizeof(expected)) == 0);
        pair_tick(c,t,1000);
        const auto ads = test_advertisements.size();
        pair_tick(c,t,35000,identities);
        assert(test_advertisements.size() == ads); // no legacy multi-target resume
        assert(first.get_light_id() == 1 && second.get_light_id() == 2 && fourth.get_light_id() == 0);
        if (pending == 2) {
            assert(!c.discovery_.bulbs[3].claimed);
            test_advertisements.clear();
            retry_pair(c); assert(pair_state(c) == "retrying");
            pair_tick(c,t,4000,{pair_identity(3)});
            assert_factory_retry_radio(expected,3);
            pair_tick(c,t,1500,{heartbeat(key,4)});
            assert(pair_state(c) == "success" && fourth.get_light_id() == 4);
            expected.bulbs[3].claimed = 1;
            assert(std::memcmp(&c.discovery_, &expected, sizeof(expected)) == 0);
        }
    }
}

static void test_retry_active_busy()
{
    test_preferences.clear(); test_advertisements.clear();
    TestController factory; esp32_ble_tracker::ESP32BLETracker tf;
    factory.set_preference_key(1); factory.set_discovery(&tf,4,10); factory.setup(); legacy_factory_fixture(factory);
    pair_tick(factory,tf,1500,{pair_identity(4)});
    const auto old = factory.discovery_;
    assert(old.phase == DiscoveryPhase::FACTORY && old.count == 1 && !factory.discovery_stopped_);
    const auto ads = test_advertisements.size(); const auto scans = tf.starts;
    retry_pair(factory);
    assert(pair_state(factory) == "Factory session active; wait for it to finish" && factory.warning && !factory.discovery_stopped_);
    assert(std::memcmp(&factory.discovery_, &old, sizeof(old)) == 0);
    assert(test_advertisements.size() == ads && tf.starts == scans);

    // The other active-session guard must still hold after the FACTORY fix.
    const auto claimed = pair_mesh(3);
    TestController pairing; esp32_ble_tracker::ESP32BLETracker tp;
    pair_boot(pairing,tp); pair_stage(pairing,tp);
    const auto reserved = pairing.discovery_;
    retry_pair(pairing); assert(pair_state(pairing) == "Pairing active; press Add light to cancel or confirm");
    assert(std::memcmp(&pairing.discovery_, &reserved, sizeof(reserved)) == 0);
    pair_tick(pairing,tp,1500,{heartbeat(claimed.key,4)});
    assert(pair_state(pairing) == "success"); pair_stable(claimed,pairing);
}


// Synthetic independent status; no hardware capture of type 3/opcode 4 exists yet.
static std::vector<uint8_t> independent_status(const std::array<uint8_t, 4> &key, uint8_t id, uint8_t state)
{
    return encode_discovery_command(3, 7, {0x34, id, state}, key, key[3]);
}
static void test_issue64_progression_evidence()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4), pair_identity(4)});
    assert(c.pairing_candidate_count() == 1 && c.discovery_.count == 0);
    assert(sensor.state == "One light found, checking for others stage=seen 060504030204");
    select_pair_candidate(c,1);
    assert(sensor.state == "Selected; press Add light selected=060504030204 stage=reserved");
    const auto record = c.discovery_;
    pair_next(c);
    for (unsigned count=1; count<=3; count++) {
        c.pairing_round_ = 2; c.clear_queue(); c.send_pairing_round_();
        assert(c.queue_.size() == 1 && c.pairing_attempts() == count);
        assert(std::memcmp(&record, &c.discovery_, sizeof(record)) == 0);
        assert(sensor.state == "pairing selected=060504030204 stage=write attempted; SET_KEY recorded " + std::to_string(count) + " time(s) with this firmware");
    }
    c.discovery_io_=TestController::DiscoveryIO::SCAN;
    const auto relay = c.single_control(1,{0xff});
    receive(c,relay,0x112233445566);
    receive(c,pair_identity(4),0x112233445566);
    assert(!c.discovery_.bulbs[0].claimed && c.pairing_attempts() == 3);
    assert(sensor.state == "pairing selected=060504030204 stage=write attempted; SET_KEY recorded 3 time(s) with this firmware");
    receive(c,independent_status(c.mesh_key_,1,0xff),0x112233445566);
    assert(c.discovery_.bulbs[0].claimed && sensor.state == "success");
    assert(c.pairing_attempts_[0] == 0);
}
static void test_relay_exclusion(unsigned mode)
{
    const auto saved = pair_mesh(0, true);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconLight bulb(1); light::LightState state;
    state.output = &bulb; bulb.setup_state(&state); bulb.set_controller(&c); c.register_light(&bulb);
    if (mode == 1) { state.current_values.set_state(true); state.remote_values = state.current_values; }
    const std::vector<uint8_t> data = mode == 2 ? std::vector<uint8_t>{0xff, 1, 2, 3, 0, 0} :
                                                std::vector<uint8_t>{static_cast<uint8_t>(mode == 1 ? 0 : 0xff)};
    const auto relay = c.single_control(1,data); // actual outbound codec, preserved byte-for-byte
    c.discovery_.phase = DiscoveryPhase::FACTORY;
    c.discovery_io_ = TestController::DiscoveryIO::SCAN;
    for (unsigned n = 0; n < 3; n++) {
        test_now += n == 2 ? 900000 : 10;
        receive(c,relay,0x112233445566); // different sender, including placeholder SoC MAC suffix
        assert(!c.discovery_.bulbs[0].claimed && !c.mesh_key_confirmed_);
        assert(state.current_values.is_on() == (mode == 1));
    }
    c.discovery_.phase = DiscoveryPhase::ENUMERATE;
    receive(c,relay,0x112233445566);
    assert(!c.mesh_key_confirmed_); // cannot confirm a candidate key either
    // Reboot: no recent-frame cache, and a delayed relay still cannot prove ownership.
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt; pair_boot(reboot,rt);
    reboot.discovery_.phase = DiscoveryPhase::FACTORY; reboot.discovery_io_ = TestController::DiscoveryIO::SCAN;
    FastconLight rb(1); light::LightState rs; rs.output=&rb; rb.setup_state(&rs); rb.set_controller(&reboot);
    reboot.register_light(&rb); rs.current_values.set_state(mode == 1);
    receive(reboot,relay,0x112233445566);
    assert(!reboot.discovery_.bulbs[0].claimed && !reboot.mesh_key_confirmed_);
    assert(rs.current_values.is_on() == (mode == 1));
    assert(reboot.discovery_.key == saved.key);
}
static void test_independent_confirmation()
{
    const auto saved = pair_mesh(0,true);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconLight bulb(1); light::LightState state; state.output=&bulb; bulb.setup_state(&state);
    bulb.set_controller(&c); c.register_light(&bulb);
    c.discovery_.phase=DiscoveryPhase::FACTORY; c.discovery_io_=TestController::DiscoveryIO::SCAN;
    receive(c,independent_status(saved.key,2,0xff));
    assert(!c.discovery_.bulbs[0].claimed && !state.current_values.is_on());
    receive(c,independent_status(app_mesh_key(1235),1,0xff));
    assert(!c.discovery_.bulbs[0].claimed && !state.current_values.is_on());
    // Fixed synthetic golden body, independently checksum/XOR constructed.
    const std::vector<uint8_t> golden{0x6e,0x31,0x4f,0x9b,0x05,0x33,0x8c,0x34,
                                      0x31,0x32,0x33,0x34,0x31,0x32,0x33,0x34};
    uint8_t id=0, value=0;
    assert(decode_heartbeat_state(golden,saved.key,id,value) && id==1 && value==0xbf);
    // Forwarded type 3 is deliberately not accepted either.
    auto forwarded=golden; forwarded[0]^=0x80; forwarded[3]^=0x80;
    receive(c,forwarded);
    assert(!c.discovery_.bulbs[0].claimed);
    receive(c,golden);
    assert(c.discovery_.bulbs[0].claimed && c.mesh_key_confirmed_);
    assert(state.current_values.is_on() && state.current_values.get_brightness() < 1.0f);
    assert(c.is_queue_empty());
}
static void test_checksum_not_ownership()
{
    pair_mesh(0,true); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    c.discovery_.phase=DiscoveryPhase::FACTORY; c.discovery_io_=TestController::DiscoveryIO::SCAN;
    // Even non-forwarded type-5 is CONTROL, not an independently verified report.
    std::vector<uint8_t> frame{0x50,1,c.mesh_key_[3],0,0x22,1,0xff,0,0,0,0,0,0,0,0,0};
    uint8_t sum=0; for (auto b:frame) sum+=b; frame[3]=sum;
    for (size_t i=0;i<frame.size();i++) frame[i]^=i<4?DEFAULT_ENCRYPT_KEY[i]:c.mesh_key_[(i-4)&3];
    for (unsigned n=0;n<5;n++) receive(c,frame,42);
    assert(!c.discovery_.bulbs[0].claimed && !c.mesh_key_confirmed_);
}


template<class T> static auto manual_confirmation(T &c, uint8_t id, int = 0)
    -> decltype(c.confirm_manual_bulb(id)) { return c.confirm_manual_bulb(id); }
[[maybe_unused]] static bool manual_confirmation(FastconController &, uint8_t) { return false; }
static void test_manual_confirmation()
{
    const auto saved=pair_mesh(0,true); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    assert(!manual_confirmation(c,2));
    test_storage_ok=false; assert(!manual_confirmation(c,1)); test_storage_ok=true;
    assert(c.discovery_.bulbs[0].claimed==0 && c.discovery_.key_known==saved.key_known);
    c.discovery_failed_=false;
    assert(manual_confirmation(c,1));
    assert(c.discovery_.bulbs[0].claimed==2 && !c.mesh_key_confirmed_);
    FastconMacSensor sensor; sensor.set_controller(&c); sensor.refresh();
    assert(sensor.state.find("manual")!=std::string::npos);
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt; pair_boot(reboot,rt);
    assert(reboot.discovery_.bulbs[0].claimed==2 && reboot.discovery_.key==saved.key);
}


template<class T> static auto quiet_import(T &c,const std::string &key,const std::vector<uint8_t> &ids,bool replace=true,int=0)
 -> decltype(c.import_mesh(key,ids,replace)) { return c.import_mesh(key,ids,replace); }
[[maybe_unused]] static bool quiet_import(FastconController &,const std::string &,const std::vector<uint8_t> &,bool=true) { return false; }
template<class T> static auto identify(T &c,uint8_t id,bool confirm=false,int=0)
 -> decltype(c.identify_light(id,confirm)) { return c.identify_light(id,confirm); }
[[maybe_unused]] static bool identify(FastconController &,uint8_t,bool=false) { return false; }
static void test_quiet_import_known()
{
    const auto old=pair_mesh(4); TestController c; esp32_ble_tracker::ESP32BLETracker t;
    FastconLight a(0),b(0),d(0),e(0); std::vector<FastconLight*> lights{&a,&b,&d,&e};
    for(unsigned i=0;i<4;i++) { lights[i]->set_slot(i+1); lights[i]->set_controller(&c); c.register_light(lights[i]); }
    pair_boot(c,t);
    assert(!quiet_import(c,"5E367BC4",{1,2,3,4},false)); // explicit replacement authorization
    assert(c.queueCommand(4,c.single_control(4,{0xff}))); // stale old-key traffic is cancelled only on success
    assert(quiet_import(c,"5E367BC4",{1,2,3,4}));
    const auto key=DEFAULT_ENCRYPT_KEY;
    assert(c.mesh_key_==key && c.discovery_.key==key && c.ready());
    for(unsigned i=0;i<4;i++) {
        assert(std::memcmp(&old.bulbs[i],&c.discovery_.bulbs[i],sizeof(DiscoveredBulb))==0);
        assert(lights[i]->get_light_id()==i+1);
    }
    pair_tick(c,t,60000);
    assert(test_advertisements.empty() && c.is_queue_empty());
    assert(c.queueCommand(3,c.single_control(3,{0xff})));
    pair_tick(c,t,1000);
    assert(test_advertisements.size()==1);
    const auto body=pair_body(test_advertisements.back(),key);
    assert(body[4]==0x22 && body[5]==3 && body[6]==0xff && body[2]==key[3]);
    DiscoveryRecord saved{}; assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
    assert(saved.key==key && saved.count==4);
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt; pair_boot(reboot,rt);
    assert(reboot.mesh_key_==key && reboot.discovery_.bulbs[3].light_id==4);
}
static void test_quiet_import_failure()
{
    const auto old=pair_mesh(4); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    assert(c.queueCommand(2,c.single_control(2,{0xff})));
    const auto data=c.queue_.front().data;
    FastconLight slot(0); slot.set_slot(4); slot.set_controller(&c); c.register_light(&slot); slot.bind_slot(4);
    for(const std::string bad:{"-0000001","0x123456","1234_567","3132333g"})
        assert(!quiet_import(c,bad,{1,2,3,4}));
    assert(!quiet_import(c,"5E367BC4",{1,1}));
    assert(!quiet_import(c,"5E367BC4",{1,2,3,4,5}));
    test_storage_ok=false;
    assert(!quiet_import(c,"5E367BC4",{1,2,3,4})); test_storage_ok=true;
    test_fail_save_key=1;
    assert(!quiet_import(c,"5E367BC4",{1,2,3,4}));
    test_fail_save_key=0;
    for (int fail_after : {0,1}) {
        test_sync_fail_after=fail_after;
        assert(!quiet_import(c,"5E367BC4",{1,2,3,4}));
        test_sync_fail_after=-1;
        pair_stable(old,c);
        DiscoveryRecord durable{};
        assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&durable));
        assert(durable.key==old.key && durable.bulbs[3].light_id==4);
    }
    pair_stable(old,c); assert(c.ready() && c.queue_.size()==1 && c.queue_.front().data==data);
    assert(slot.get_light_id()==4 && slot.is_linked());
    DiscoveryRecord saved{}; assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
    assert(saved.key==old.key && saved.bulbs[3].light_id==4);
    pair_tick(c,t,1000); assert(test_advertisements.size()==1);
}
static void test_quiet_import_listen(bool status)
{
    pair_mesh(4); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    test_log_info_lines.clear();
    assert(quiet_import(c,"31323334",{}));
    assert(pair_state(c)=="import_listening");
    pair_tick(c,t,31000,status?std::vector<std::vector<uint8_t>>{independent_status(c.mesh_key_,7,0xbf)}:
                            std::vector<std::vector<uint8_t>>{c.single_control(1,{0xff})});
    assert(test_advertisements.empty() && c.is_queue_empty() && t.starts>0);
    assert(pair_state(c)==(status?"import_listen_verified":"import_listen_inconclusive"));
    assert_full_diagnostic_line("import", status ? "success" : "no_eligible_reply", {{"elapsed_ms", "30000"}, {"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
    assert(c.discovery_.count==(status?1:0));
    if(status) assert(c.discovery_.bulbs[0].light_id==7 && c.discovery_.bulbs[0].claimed==1);
    const auto scans=t.starts; pair_tick(c,t,60000);
    assert(test_advertisements.empty()); if(!status) assert(t.starts==scans);
}
static void test_issue64_identify_relay()
{
    for (bool status : {false, true}) {
        pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
        FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
        pair_next(c); pair_tick(c,t,2000,{pair_identity(4)});
        select_pair_candidate(c,1); pair_next(c);
        c.pairing_round_=2; c.clear_queue(); c.send_pairing_round_();
        assert(c.pairing_attempts_[0]==1);
        pair_next(c); c.clear_queue(); pair_tick(c,t,2000);
        assert(identify(c,1));
        assert(s.state == "identify_will_light_selected_address");
        const auto relay=c.queue_.front().data;
        pair_tick(c,t,1500,{relay});
        assert(!c.discovery_.bulbs[0].claimed && c.pairing_attempts_[0]==1);
        assert(s.state == "identify_will_light_selected_address");
        assert(!identify(c,2,true));
        if (status) pair_tick(c,t,1500,{independent_status(c.mesh_key_,1,0xff)});
        else assert(identify(c,1,true));
        assert(c.discovery_.bulbs[0].claimed==(status ? 1 : 2));
        assert(s.state==(status ? "identify_verified" : "identify_manual"));
        assert(c.pairing_attempts_[0]==0);
    }
}
static void test_identify_confirmation(bool status)
{
    pair_mesh(0,true); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    assert(!identify(c,1,true)); // cannot confirm without an explicit identify session
    assert(!identify(c,0));
    test_log_lines.clear(); test_log_info_lines.clear();
    assert(identify(c,1));
    assert(pair_state(c)=="identify_will_light_selected_address");
    assert(c.queue_.size()==1);
    const auto echo=c.queue_.front().data;
    pair_tick(c,t,1500,{echo});
    assert(test_advertisements.size()==1 && !c.discovery_.bulbs[0].claimed);
    assert(sensor.state == "identify_will_light_selected_address");
    const auto body=pair_body(test_advertisements.front());
    assert(((body[0]>>4)&7)==5 && body[4]==0x22 && body[5]==1 && body[6]==0xff);
    assert(!identify(c,2,true)); // different address cannot confirm selected address
    if(status) pair_tick(c,t,1000,{independent_status(c.mesh_key_,1,0xff)});
    else assert(identify(c,1,true));
    assert(c.discovery_.bulbs[0].claimed==(status?1:2));
    assert(pair_state(c)==(status?"identify_verified":"identify_manual"));
    assert_full_diagnostic_line("identify", "success", {{"slot", "1"}, {"wakes", "0"}, {"writes", "0"}});
    bool diagnostic = false;
    for (const auto &line : test_log_lines)
        if (line.find("pairing: op=identify ") != std::string::npos && line.find("reason=success") != std::string::npos &&
            line.find("slot=1") != std::string::npos) diagnostic = true;
    assert(diagnostic && "identify confirmation terminal diagnostic missing");
    DiscoveryRecord saved{}; assert(global_preferences->make_preference<DiscoveryRecord>(1,true).load(&saved));
    assert(saved.bulbs[0].claimed==(status?1:2));
    pair_tick(c,t,31000); assert(test_advertisements.size()==1);
}
static void test_identify_timeout()
{
    pair_mesh(0,true); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    assert(identify(c,1)); pair_tick(c,t,31000);
    assert(pair_state(c)=="identify_inconclusive" && !c.discovery_.bulbs[0].claimed);
    assert(!identify(c,1,true));
    assert(test_advertisements.size()==1);
    // Import blocks unsafe session replacement and respects the radio interlock.
    c.adv_state_=TestController::AdvertiseState::RADIO_UNKNOWN;
    assert(!quiet_import(c,"5E367BC4",{1}) && !identify(c,1));
}


static void test_import_sparse_identify()
{
    pair_mesh(4); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    assert(quiet_import(c,"31323334",{0,8,0,9}));
    assert(c.discovery_.bulbs[1].light_id==8 && c.discovery_.bulbs[1].claimed==3);
    assert(c.discovery_.bulbs[0].light_id==0 && c.discovery_.bulbs[3].light_id==9);
    pair_tick(c,t,31000); assert(pair_state(c)=="import_listen_inconclusive" && test_advertisements.empty());
    // Unknown slots are not pending DID assignments and cannot cause an address-zero retry.
    c.retry_pending(); assert(pair_state(c)=="no_pending" && c.is_queue_empty());
    assert(identify(c,8)); pair_tick(c,t,1000,{independent_status(c.mesh_key_,8,0xbf)});
    assert(c.discovery_.bulbs[1].claimed==1 && pair_state(c)=="identify_verified");
    pair_tick(c,t,1000);
    assert(identify(c,7)); pair_tick(c,t,1000);
    assert(identify(c,7,true));
    assert(c.discovery_.bulbs[0].light_id==7 && c.discovery_.bulbs[0].claimed==2);
    assert(test_advertisements.size()==2);
}


static void test_independent_status_shape()
{
    pair_mesh(0,true); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    c.discovery_.phase=DiscoveryPhase::FACTORY; c.discovery_io_=TestController::DiscoveryIO::SCAN;
    // A checksum and opcode nibble without the status payload length is not ownership.
    for (const uint8_t opcode : {0x04,0x14,0xf4})
        for (unsigned n=0;n<3;n++)
            receive(c,encode_discovery_command(3,7,{opcode,1,0xff},c.mesh_key_,c.mesh_key_[3]),42);
    assert(!c.discovery_.bulbs[0].claimed && !c.mesh_key_confirmed_);
}

// Reviewer reproductions: holes are capacity, and rejected owner records must
// never survive a later global sync/reboot. Keep these separate from old bodies.
static void test_import_sparse_pair(bool full_span)
{
    pair_mesh(4); TestController c; esp32_ble_tracker::ESP32BLETracker t;
    FastconLight first(0), known(0); first.set_slot(1); known.set_slot(2);
    for (auto *slot : {&first, &known}) { slot->set_controller(&c); c.register_light(slot); }
    pair_boot(c,t);
    assert(quiet_import(c,"31323334",full_span ? std::vector<uint8_t>{0,8,9,10} : std::vector<uint8_t>{0,8}));
    const auto imported = c.discovery_;
    assert(imported.bulbs[0].light_id == 0 && imported.bulbs[0].claimed == 0);
    pair_tick(c,t,31000);
    assert(pair_state(c) == "import_listen_inconclusive" && test_advertisements.empty());
    // Reboot must not advertise a retry for a slot with neither DID nor number.
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt; pair_boot(reboot,rt);
    retry_pair(c); assert(pair_state(c) == "no_pending");
    pair_next(c); assert(pair_state(c) == "searching");
    assert(pair_state(reboot) != "pending_retry");
    pair_tick(c,t,1500,{pair_identity(4)});
    assert(pair_candidates(c) == 1 && pair_writes() == 0);
    select_pair_candidate(c,1); // A sole responder now needs explicit selection before confirmation.
    pair_next(c);
    assert(pair_state(c) == "pairing" && c.discovery_.count == imported.count);
    DiscoveryRecord saved{};
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1,true);
    assert(pref.load(&saved));
    assert(saved.bulbs[0].light_id == 1 && saved.bulbs[0].did[0] == 4 && saved.bulbs[0].claimed == 0);
    assert(first.get_light_id() == 0 && known.get_light_id() == 8);
    pair_tick(c,t,2500,{pair_identity(4)}); assert(pair_writes() > 0);
    pair_tick(c,t,1500,{independent_status(c.mesh_key_,1,0xff)});
    assert(pair_state(c) == "success" && first.get_light_id() == 1 && known.get_light_id() == 8);
    assert(c.discovery_.bulbs[0].claimed == 1 && c.discovery_.bulbs[1].claimed == 3);
    assert(pref.load(&saved) && saved.bulbs[0].claimed == 1);
    for (unsigned i = 1; i < imported.count; ++i) {
        assert(std::memcmp(&imported.bulbs[i], &c.discovery_.bulbs[i], sizeof(DiscoveredBulb)) == 0);
        assert(std::memcmp(&imported.bulbs[i], &saved.bulbs[i], sizeof(DiscoveredBulb)) == 0);
    }
    if (full_span) {
        const auto ads = test_advertisements.size();
        pair_next(c); assert(pair_state(c) == "full");
        pair_tick(c,t,1000); assert(test_advertisements.size() == ads);
    }
}

static void test_owner_save_rollback(bool listen)
{
    // 0 reproduces the reviewer's next-sync fault; 1 specifically fails the
    // candidate sync after a successful preflush. Also exercise backend-save.
    for (int failure : {0,1,2}) {
        pair_mesh(listen ? 4 : 1); TestController c; esp32_ble_tracker::ESP32BLETracker t;
        FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
        pair_boot(c,t);
        if (listen) assert(quiet_import(c,"31323334",{}));
        const auto before = c.discovery_;
        test_log_info_lines.clear();
        if (failure == 2) test_fail_save_key = 1;
        else test_sync_fail_after = failure;
        if (listen) receive(c,independent_status(c.mesh_key_,7,0xff));
        else assert(!identify(c,7));
        test_sync_fail_after = -1; test_fail_save_key = 0;
        if (listen) {
            assert_full_diagnostic_line("import", "storage_error", {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
            bool found = false;
            for (const auto &line : test_log_info_lines)
                if (line.find("pairing: op=import ") != std::string::npos && line.find("reason=storage_error") != std::string::npos) found = true;
            assert(found && "listen storage terminal diagnostic missing");
        }
        assert(sensor.state == "storage_error" && c.is_queue_empty());
        assert(std::memcmp(&before, &c.discovery_, sizeof(DiscoveryRecord)) == 0);
        DiscoveryRecord durable{};
        auto pref = global_preferences->make_preference<DiscoveryRecord>(1,true);
        assert(pref.load(&durable));
        assert(std::memcmp(&durable, &c.discovery_, sizeof(DiscoveryRecord)) == 0);
        assert(global_preferences->sync()); // rejected staged data cannot resurrect
        assert(pref.load(&durable));
        assert(std::memcmp(&durable, &before, sizeof(DiscoveryRecord)) == 0);
        TestController reboot; esp32_ble_tracker::ESP32BLETracker rt; pair_boot(reboot,rt);
        assert(std::memcmp(&reboot.discovery_, &before, sizeof(DiscoveryRecord)) == 0);
        pair_tick(reboot,rt,31000);
        assert(test_advertisements.empty());
    }
}

static void review_apply_pair()
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
    pair_next(c); assert(!c.apply_mesh_key("31323334"));
    assert(s.state == "Pairing active; press Add light to cancel or confirm");
}
static void review_apply_identify()
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
    assert(c.identify_light(1,false)); assert(!c.apply_mesh_key("31323334"));
    assert(s.state == "Identify active; wait for it to finish");
    assert(!c.identify_light(2,true));
    assert(s.state == "Identify active; confirm selected light or wait");
}
static void review_apply_import()
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
    assert(c.import_mesh("31323334",{0},true)); assert(!c.apply_mesh_key("31323334"));
    assert(s.state == "Import listening; wait for it to finish");
}
static void review_identify_busy(bool radio)
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
    if (radio) c.adv_state_=TestController::AdvertiseState::ADVERTISING; else pair_next(c);
    assert(!c.identify_light(1,false));
    assert(s.state == (radio ? "Radio busy; wait for it to stop, then retry Identify" :
                              "Pairing active; press Add light to cancel or confirm"));
}
static void review_pending_import()
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor s; s.set_controller(&c); c.set_pairing_sensor(&s);
    assert(c.import_mesh("31323334",{0},true));
    c.discovery_.bulbs[0].light_id=1; // pending record coexists with LISTEN
    pair_next(c);
    assert(s.state == "Import listening; wait for it to finish");
}
static void test_full_clear_and_restore()
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconKeySensor sensor; sensor.set_controller(&c); c.set_key_sensor(&sensor);
    c.clear_pairing(); sensor.refresh();
    assert((c.discovery_.key == std::array<uint8_t, 4>{}));
    assert((c.discovery_.configured_key == std::array<uint8_t, 4>{}));
    assert(c.discovery_.count == 0 && c.discovery_.key_known == 0 && c.discovery_.runtime_override == 0);
    for (size_t i = 0; i < 15; ++i) assert(c.discovery_.bulbs[i].empty());
    assert(sensor.state == "unknown");
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt; pair_boot(reboot,rt);
    assert((reboot.discovery_.key == std::array<uint8_t, 4>{}));
    // Legacy non-ASCII keys are restored via import_mesh instead.
    assert(reboot.apply_mesh_key("31323334"));
    assert(reboot.discovery_.key == app_mesh_key(1234));
}

static void review_clear_persist(bool unknown)
{
    pair_mesh(unknown ? 0 : 1); TestController c; esp32_ble_tracker::ESP32BLETracker t;
    FastconPairingSensor s; FastconKeySensor k; s.set_controller(&c); k.set_controller(&c);
    c.set_pairing_sensor(&s); c.set_key_sensor(&k); pair_boot(c,t);
    c.clear_pairing(); k.refresh();
    assert(s.state == "Assignments and key cleared; restore from backup");
    assert(k.state == "unknown");
    TestController reboot; esp32_ble_tracker::ESP32BLETracker rt;
    FastconPairingSensor rs; FastconKeySensor rk; rs.set_controller(&reboot); rk.set_controller(&reboot);
    reboot.set_pairing_sensor(&rs); reboot.set_key_sensor(&rk); pair_boot(reboot,rt); rk.refresh();
    assert(rs.state == "Assignments and key cleared; restore from backup");
    assert(rk.state == "unknown");
    retry_pair(reboot); assert(rs.state == "no_pending");
    TestController again; esp32_ble_tracker::ESP32BLETracker at;
    FastconPairingSensor as; as.set_controller(&again); again.set_pairing_sensor(&as); pair_boot(again,at);
    assert(as.state == "idle"); // dismissed warning must not reappear after another owner action
}

static void assert_full_diagnostic_line(const std::string &op, const std::string &reason,
                                        const std::map<std::string, std::string> &expected)
{
    for (const auto &line : test_log_info_lines) {
        if (line.rfind("pairing: ", 0) != 0) continue;
        std::istringstream stream(line.substr(9));
        std::map<std::string, std::string> fields;
        std::string token;
        while (stream >> token) {
            const auto separator = token.find('=');
            assert(separator != std::string::npos && separator > 0 && separator + 1 < token.size());
            assert(fields.emplace(token.substr(0, separator), token.substr(separator + 1)).second);
        }
        if (fields["op"] != op || fields["reason"] != reason) continue;
        assert(fields.size() == 10);
        assert(fields["rev"] == "testrev");
        for (const auto *name : {"elapsed_ms", "wakes", "writes", "recorded"}) {
            const auto &value = fields[name];
            assert(!value.empty());
            for (unsigned char c : value) assert(std::isdigit(c));
        }
        const auto &candidates = fields["candidates"];
        assert(!candidates.empty());
        if (candidates != "64+") for (unsigned char c : candidates) assert(std::isdigit(c));
        const auto &did = fields["did"];
        if (did != "none") {
            assert(did.size() == 12);
            for (unsigned char c : did) assert(std::isxdigit(c));
        }
        const auto &slot = fields["slot"];
        if (slot != "none") {
            assert(!slot.empty());
            for (unsigned char c : slot) assert(std::isdigit(c));
            assert(std::stoul(slot) >= 1 && std::stoul(slot) <= 16);
        }
        for (const auto &item : expected) {
            if (fields.at(item.first) != item.second)
                std::cerr << "diagnostic field " << item.first << " expected=" << item.second << " actual=" << fields.at(item.first) << '\n';
            assert(fields.at(item.first) == item.second);
        }
        return;
    }
    assert(false && "expected complete diagnostic not found");
}

static void test_revision_setup_log()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    test_log_lines.clear(); test_log_info_lines.clear();
    pair_boot(c, t);
    bool found = false;
    for (const auto &line : test_log_lines)
        found |= line == "fastcon: rev=testrev";
    assert(found && "setup revision missing");
}

static void test_unknown_did_sensor(bool staged)
{
    pair_mesh(0, !staged);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconPairingSensor sensor; sensor.set_controller(&c); c.set_pairing_sensor(&sensor);
    if (staged) {
        auto frame = pair_identity(4);
        std::fill(frame.begin() + 4, frame.begin() + 10, 0);
        pair_next(c); pair_tick(c,t,2000,{frame});
        assert(sensor.state == "One light found, checking for others stage=seen none");
    } else {
        c.discovery_.bulbs[0].did = {};
        retry_pair(c);
        assert(sensor.state == "Retry active; power-cycle selected bulb selected=none stage=reserved");
        test_log_info_lines.clear();
        pair_tick(c,t,30100);
        assert_full_diagnostic_line("retry", "missed_deadline", {{"did", "none"}, {"slot", "1"}});
    }
}

static void test_identify_unknown_did_diagnostic()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    assert(c.import_mesh("31323334", {7}, true));
    assert(c.identify_light(7));
    test_log_info_lines.clear();
    assert(c.identify_light(7, true));
    // Imported address-only records have no factory identity. Zero bytes must
    // not be presented as a real DID in the terminal diagnostic.
    assert_full_diagnostic_line("identify", "success", {{"did", "none"}, {"slot", "1"}, {"wakes", "0"}, {"writes", "0"}});
}

static void test_retry_other_pending_reason()
{
    auto r = pair_mesh(0,true);
    r.count = 2;
    r.bulbs[1].light_id = 2;
    r.bulbs[1].did = {2,2,3,4,5,6};
    assert(global_preferences->make_preference<DiscoveryRecord>(1,true).save(&r));
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    test_log_info_lines.clear();
    retry_pair(c); pair_tick(c,t,2000,{pair_identity(2)});
    assert(pair_state(c) == "pending_retry");
    // Encountering a different saved pending identity is not an owner cancellation.
    assert_full_diagnostic_line("retry", "pending_mismatch");
}

static void test_retry_candidate_overflow_diagnostic()
{
    pair_mesh(3,true); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    std::vector<std::vector<uint8_t>> responses;
    for (unsigned i = 1; i <= 65; ++i) {
        auto frame = pair_identity(static_cast<uint8_t>(i));
        responses.push_back(frame);
    }
    test_log_info_lines.clear();
    retry_pair(c); pair_tick(c,t,30100,responses);
    // The target DID is observed and therefore key-write attempts are possible.
    assert_full_diagnostic_line("retry", "no_confirmation_after_write", {{"candidates", "64+"}, {"did", "060504030204"}, {"slot", "4"}});
}

static void test_owner_session_radio_terminal(const std::string &op)
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    if (op == "identify") assert(c.identify_light(1));
    else assert(c.import_mesh("31323334", {}, true));
    test_log_info_lines.clear();
    c.adv_state_ = TestController::AdvertiseState::RADIO_UNKNOWN;
    pair_tick(c,t,10);
    assert_full_diagnostic_line(op, "radio_error", {{"candidates", "0"}, {"wakes", "0"}, {"writes", "0"}});
}

static void test_extra_identify_rejection_fields(const std::string &scenario)
{
    pair_mesh(scenario == "no_slot" ? 4 : 1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    FastconLight explicit_light(7);
    if (scenario == "address_reserved") { explicit_light.set_controller(&c); c.register_light(&explicit_light); }
    if (scenario == "unavailable") c.tracker_ = nullptr;
    test_log_info_lines.clear();
    assert(!c.identify_light(scenario == "address_reserved" ? 7 : 5));
    assert_full_diagnostic_line("identify", "rejected:" + scenario,
                                {{"candidates", "0"}, {"did", "none"}, {"slot", "none"},
                                 {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
}

static void test_extra_pair_rejection_fields(const std::string &scenario)
{
    pair_mesh(scenario == "full" ? 0 : 1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    if (scenario == "busy") assert(c.identify_light(1));
    else if (scenario == "full") assert(c.import_mesh("31323334", {1,2,3,4}, true));
    else if (scenario == "unavailable") c.tracker_ = nullptr;
    else if (scenario == "no_selection") { pair_next(c); pair_tick(c,t,1500,{pair_identity(5)}); }
    test_log_info_lines.clear();
    pair_next(c);
    assert_full_diagnostic_line("pair_next", "rejected:" + scenario,
                                {{"candidates", "0"}, {"did", "none"}, {"slot", "none"},
                                 {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
}

static void test_pair_counter_full_diagnostic()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_stage(c,t);
    c.pairing_attempts_[0] = 255;
    c.pairing_round_ = 2;
    test_log_info_lines.clear();
    c.send_pairing_round_();
    assert_full_diagnostic_line("pair_next", "counter_full", {{"candidates", "1"}, {"did", "060504030204"}, {"slot", "1"}, {"writes", "0"}, {"recorded", "255"}});
}

static void test_pair_timeout_diagnostic()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    test_log_lines.clear(); test_log_info_lines.clear();
    pair_next(c);
    pair_tick(c, t, 30100);
    assert_full_diagnostic_line("pair_next", "no_eligible_reply", {{"elapsed_ms", "30000"}, {"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"writes", "0"}, {"recorded", "0"}});
    bool found = false;
    for (const auto &line : test_log_lines) {
        if (line.find("pairing: op=pair_next ") == std::string::npos) continue;
        found = true;
        for (const auto *field : {"rev=testrev", "reason=no_eligible_reply", "elapsed_ms=30000",
                                  "candidates=0", "did=none", "slot=none", "wakes=", "writes=", "recorded="})
            assert(line.find(field) != std::string::npos);
    }
    assert(found && "terminal diagnostic missing");
}

static void test_pair_multiple_diagnostic()
{
    pair_mesh(0);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    test_log_lines.clear(); test_log_info_lines.clear();
    pair_next(c);
    pair_tick(c, t, 30100, {pair_identity(4), pair_identity(5)});
    assert_full_diagnostic_line("pair_next", "multiple_awaiting_selection", {{"elapsed_ms", "30000"}, {"candidates", "2"}, {"did", "none"}, {"slot", "none"}, {"writes", "0"}, {"recorded", "0"}});
    bool found = false;
    for (const auto &line : test_log_lines) {
        if (line.find("pairing: op=pair_next ") == std::string::npos) continue;
        found = true;
        for (const auto *field : {"rev=testrev", "reason=multiple_awaiting_selection", "elapsed_ms=30000",
                                  "candidates=2", "did=none", "slot=none", "wakes=", "writes=", "recorded="})
            assert(line.find(field) != std::string::npos);
    }
    assert(found && "terminal diagnostic missing");
}

static void test_pair_other_diagnostics(const std::string &scenario)
{
    pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    test_log_lines.clear(); test_log_info_lines.clear();
    if (scenario == "deadline") {
        pair_next(c); pair_tick(c, t, 26000); pair_tick(c, t, 4100, {pair_identity(4)});
    } else if (scenario == "unconfirmed") {
        pair_stage(c, t); pair_tick(c, t, 30100, {pair_identity(4)});
        assert(pair_writes() > 0);
    } else {
        pair_next(c); c.adv_state_ = TestController::AdvertiseState::RADIO_UNKNOWN;
        pair_tick(c, t, 10);
    }
    const std::string reason = scenario == "deadline" ? "missed_deadline" :
                               scenario == "unconfirmed" ? "no_confirmation_after_write" : "radio_error";
    if (scenario == "unconfirmed")
        assert_full_diagnostic_line("pair_next", reason, {{"candidates", "1"}, {"did", "060504030204"}, {"slot", "4"}});
    else if (scenario == "deadline")
        assert_full_diagnostic_line("pair_next", reason, {{"candidates", "1"}, {"did", "none"}, {"slot", "none"}, {"writes", "0"}, {"recorded", "0"}});
    else
        assert_full_diagnostic_line("pair_next", reason, {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"writes", "0"}, {"recorded", "0"}});
    bool found = false;
    for (const auto &line : test_log_lines) {
        if (line.find("pairing: op=pair_next ") == std::string::npos) continue;
        found = true;
        for (const auto *field : {"rev=testrev", "elapsed_ms=", "candidates=", "did=", "slot=", "wakes=", "writes=", "recorded="})
            assert(line.find(field) != std::string::npos);
        assert(line.find("reason=" + reason) != std::string::npos);
        if (scenario == "unconfirmed") {
            assert(line.find("did=060504030204") != std::string::npos);
            assert(line.find("slot=4") != std::string::npos);
            assert(line.find("writes=0") == std::string::npos);
        }
    }
    assert(found && "terminal diagnostic missing");
}

static void test_retry_diagnostic()
{
    pair_mesh(3, true);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    test_log_lines.clear(); test_log_info_lines.clear();
    retry_pair(c); pair_tick(c, t, 30100);
    assert_full_diagnostic_line("retry", "missed_deadline", {{"elapsed_ms", "30000"}, {"candidates", "0"}, {"did", "060504030204"}, {"slot", "4"}, {"writes", "0"}, {"recorded", "0"}});
    bool found = false;
    for (const auto &line : test_log_lines) {
        if (line.find("pairing: op=retry ") == std::string::npos) continue;
        found = true;
        for (const auto *field : {"rev=testrev", "reason=missed_deadline", "elapsed_ms=30000", "candidates=0",
                                  "did=060504030204", "slot=4", "wakes=", "writes=0", "recorded=0"})
            assert(line.find(field) != std::string::npos);
    }
    assert(found && "retry diagnostic missing");
}

static void test_pair_rejection_evidence(const std::string &scenario)
{
    pair_mesh(scenario == "no_slot" ? 4 : 1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    if (scenario == "selection_locked") pair_stage(c,t);
    else { pair_next(c); pair_tick(c,t,1500,{pair_identity(5)}); }
    test_log_info_lines.clear();
    if (scenario == "deadline") { test_now += 30000; pair_next(c); }
    else select_pair_candidate(c, scenario == "selection_locked" ? 0 : 1);
    const std::string wanted = "reason=rejected:" + scenario;
    assert_full_diagnostic_line("pair_next", "rejected:" + scenario, {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
    if (scenario == "selection_locked") assert_full_diagnostic_line("pair_next", "selection_locked");
    bool found = false;
    for (const auto &line : test_log_info_lines)
        if (line.find("pairing: op=pair_next ") != std::string::npos && line.find(wanted) != std::string::npos &&
            line.find("rev=testrev") != std::string::npos && line.find("elapsed_ms=") != std::string::npos &&
            line.find("candidates=") != std::string::npos && line.find("did=") != std::string::npos &&
            line.find("slot=") != std::string::npos && line.find("wakes=") != std::string::npos &&
            line.find("writes=") != std::string::npos && line.find("recorded=") != std::string::npos) found = true;
    assert(found && "rejection diagnostic missing fields");
}

static void test_select_invalid_diagnostic()
{
    pair_mesh(0); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); pair_tick(c,t,2000,{pair_identity(4)});
    test_log_info_lines.clear(); select_pair_candidate(c,2);
    assert_full_diagnostic_line("pair_next", "rejected:invalid_index", {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
    bool found = false;
    for (const auto &line : test_log_info_lines)
        if (line.find("pairing: op=pair_next ") != std::string::npos && line.find("reason=rejected:invalid_index") != std::string::npos) found = true;
    assert(found && "invalid candidate selection diagnostic missing");
}

static void test_identify_sidecar_storage_terminal()
{
    pair_mesh(0,true); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    c.pairing_attempts_[0] = 1;
    assert(c.identify_light(1));
    test_log_info_lines.clear();
    test_fail_save_key = 1 ^ 0x4154544dU;
    assert(!c.identify_light(1, true));
    test_fail_save_key = 0;
    assert_full_diagnostic_line("identify", "storage_error", {{"wakes", "0"}, {"writes", "0"}, {"slot", "1"}});
    bool found = false;
    for (const auto &line : test_log_info_lines)
        if (line.find("pairing: op=identify ") != std::string::npos && line.find("reason=storage_error") != std::string::npos) found = true;
    assert(found && "identify sidecar failure terminal missing");
    pair_tick(c,t,31000);
    assert(c.pairing_state() == "storage_error");
}

static void test_identify_storage_terminal(bool confirmation)
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    if (confirmation) assert(c.identify_light(1));
    test_log_info_lines.clear();
    test_storage_ok = false;
    const bool accepted = c.identify_light(confirmation ? 1 : 2, confirmation);
    test_storage_ok = true;
    assert(!accepted);
    assert_full_diagnostic_line("identify", "storage_error", {{"wakes", "0"}, {"writes", "0"}});
    bool found = false;
    for (const auto &line : test_log_info_lines)
        if (line.find("pairing: op=identify ") != std::string::npos && line.find("reason=storage_error") != std::string::npos) found = true;
    assert(found && "identify storage failure terminal missing");
    pair_tick(c,t,31000);
    assert(c.pairing_state() == "storage_error" && "storage terminal must not later become an identify timeout");
}

static void test_clear_interrupt_diagnostic(const std::string &op)
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    if (op == "identify") assert(c.identify_light(1));
    else assert(c.import_mesh("31323334", {}, true));
    test_log_info_lines.clear();
    pair_tick(c,t,1000);
    c.clear_pairing();
    assert_full_diagnostic_line(op, "cleared", {{"elapsed_ms", "1000"}, {"wakes", "0"}, {"writes", "0"}});
    bool found = false;
    for (const auto &line : test_log_info_lines)
        if (line.find("pairing: op=" + op + " ") != std::string::npos && line.find("reason=cleared") != std::string::npos &&
            line.find("rev=testrev") != std::string::npos && line.find("elapsed_ms=1000") != std::string::npos &&
            line.find("candidates=") != std::string::npos && line.find("did=") != std::string::npos &&
            line.find("slot=") != std::string::npos && line.find("wakes=") != std::string::npos &&
            line.find("writes=") != std::string::npos && line.find("recorded=") != std::string::npos) found = true;
    assert(found && "interrupted operation diagnostic missing");
}

static void test_pair_pending_rejection()
{
    pair_mesh(3, true); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    test_log_info_lines.clear(); pair_next(c);
    assert(pair_state(c) == "retrying");
    for (const auto &line : test_log_info_lines)
        assert(line.find("reason=rejected:pending_retry") == std::string::npos);
}

static void test_pair_retry_radio_rejection(const std::string &op)
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    c.adv_state_ = TestController::AdvertiseState::RADIO_UNKNOWN;
    test_log_info_lines.clear();
    if (op == "pair_next") pair_next(c); else retry_pair(c);
    assert_full_diagnostic_line(op, "rejected:radio_error", {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
    bool found = false;
    for (const auto &line : test_log_info_lines)
        if (line.find("pairing: op=" + op + " ") != std::string::npos &&
            line.find("reason=rejected:radio_error") != std::string::npos) found = true;
    assert(found && "radio rejection diagnostic missing");
}

static void test_retry_busy_diagnostic()
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    pair_next(c); test_log_info_lines.clear(); retry_pair(c);
    assert_full_diagnostic_line("retry", "rejected:busy", {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
    bool found = false;
    for (const auto &line : test_log_info_lines)
        if (line.find("pairing: op=retry ") != std::string::npos && line.find("reason=rejected:busy") != std::string::npos) found = true;
    assert(found && "busy retry diagnostic missing");
}

static void test_rejected_retry_diagnostic()
{
    pair_mesh(1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    test_log_lines.clear(); test_log_info_lines.clear();
    retry_pair(c);
    assert_full_diagnostic_line("retry", "rejected:no_pending", {{"elapsed_ms", "0"}, {"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
    bool found = false;
    for (const auto &line : test_log_lines) {
        if (line.find("pairing: op=retry ") == std::string::npos) continue;
        found = true;
        for (const auto *field : {"rev=testrev", "reason=rejected:no_pending", "elapsed_ms=0", "candidates=0", "did=none", "slot=none", "wakes=0", "writes=0", "recorded=0"})
            assert(line.find(field) != std::string::npos);
    }
    assert(found && "rejected retry diagnostic missing");
}

static void test_retry_distinct_dids_diagnostic()
{
    pair_mesh(3, true);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    test_log_lines.clear(); test_log_info_lines.clear();
    retry_pair(c);
    pair_tick(c, t, 30100, {pair_identity(4), pair_identity(5), pair_identity(4)});
    assert_full_diagnostic_line("retry", "no_confirmation_after_write", {{"candidates", "2"}, {"did", "060504030204"}, {"slot", "4"}});
    bool found = false;
    for (const auto &line : test_log_lines) {
        if (line.find("pairing: op=retry ") == std::string::npos) continue;
        found = true;
        assert(line.find("candidates=2") != std::string::npos && "distinct observed DIDs were not counted");
    }
    assert(found);
}

static void test_import_rejection_diagnostic(const std::string &scenario)
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c,t);
    test_log_lines.clear(); test_log_info_lines.clear();
    if (scenario == "invalid_key") assert(!c.import_mesh("invalid", {1}, true));
    else if (scenario == "consent") assert(!c.import_mesh("31323334", {1}, false));
    else if (scenario == "duplicate") assert(!c.import_mesh("31323334", {1, 1}, true));
    else { test_storage_ok = false; assert(!c.import_mesh("31323334", {1}, true)); test_storage_ok = true; }
    const auto reason = scenario == "storage" ? "rejected:storage_error" : scenario == "consent" ? "rejected:replacement_required" : "rejected:invalid_input";
    assert_full_diagnostic_line("import", reason, {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
    bool found = false;
    for (const auto &line : test_log_lines)
        if (line.find("pairing: op=import ") != std::string::npos && line.find(std::string("reason=") + reason) != std::string::npos &&
            line.find("rev=testrev") != std::string::npos && line.find("elapsed_ms=") != std::string::npos &&
            line.find("candidates=") != std::string::npos && line.find("did=") != std::string::npos &&
            line.find("slot=") != std::string::npos && line.find("wakes=") != std::string::npos &&
            line.find("writes=") != std::string::npos && line.find("recorded=") != std::string::npos) found = true;
    assert(found && "import rejection diagnostic missing");
}

static void test_other_operation_diagnostic(const std::string &op)
{
    pair_mesh(1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    test_log_lines.clear(); test_log_info_lines.clear();
    if (op == "clear") c.clear_pairing();
    else if (op == "import") assert(c.import_mesh("31323334", {1}, true));
    else if (op == "identify_success") {
        assert(c.identify_light(1)); assert(c.identify_light(1, true));
    } else { assert(c.identify_light(1)); pair_tick(c, t, 30100); }
    const std::string log_op = op == "identify_success" ? "identify" : op;
    const std::string expected_reason = op == "identify" ? "missed_deadline" : "success";
    assert_full_diagnostic_line(log_op, expected_reason, {{"candidates", "0"}, {"wakes", "0"}, {"writes", "0"}});
    bool found = false;
    for (const auto &line : test_log_lines) {
        if (line.find("pairing: op=" + log_op + " ") == std::string::npos) continue;
        found = true;
        for (const auto *field : {"rev=testrev", "elapsed_ms=", "candidates=", "did=", "slot=", "wakes=0", "writes=0", "recorded="})
            assert(line.find(field) != std::string::npos);
        assert(line.find("reason=" + expected_reason) != std::string::npos);
    }
    assert(found && "owner diagnostic missing");
}

static void test_identify_rejection_diagnostics()
{
    for (const std::string scenario : {"radio", "busy", "no_selection"}) {
        pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
        if (scenario == "radio") c.adv_state_ = TestController::AdvertiseState::RADIO_UNKNOWN;
        if (scenario == "busy") pair_next(c);
        test_log_info_lines.clear();
        assert(!c.identify_light(1, scenario == "no_selection"));
        assert_full_diagnostic_line("identify", scenario == "radio" ? "rejected:radio_error" : scenario == "busy" ? "rejected:busy" : "rejected:no_selection", {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
        bool found = false;
        for (const auto &line : test_log_info_lines)
            if (line.find("pairing: op=identify ") != std::string::npos && line.find("reason=rejected:") != std::string::npos)
                found = true;
        assert(found && "rejected identify path lacks diagnostic");
    }
}

static void test_identify_invalid_terminal_diagnostic()
{
    pair_mesh(1);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    test_log_info_lines.clear();
    assert(!c.identify_light(0));
    assert_full_diagnostic_line("identify", "rejected:invalid_id", {{"candidates", "0"}, {"did", "none"}, {"slot", "none"}, {"wakes", "0"}, {"writes", "0"}, {"recorded", "0"}});
    bool terminal = false;
    for (const auto &line : test_log_info_lines)
        if (line.find("pairing: op=identify ") != std::string::npos && line.find("reason=") != std::string::npos)
            terminal = true;
    assert(terminal && "rejected identify must emit terminal diagnostics");
}

static void test_timeout_discovery_silence_with_normal_traffic()
{
    const auto mesh = pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    pair_stage(c, t);
    pair_tick(c, t, 30100, {pair_identity(4)});
    assert(pair_state(c) == "timeout_pending" && c.ready());
    test_advertisements.clear();
    assert(c.queueCommand(1, c.single_control(1, {0x80})));
    pair_tick(c, t, 60000);
    assert(!test_advertisements.empty() && "normal light command did not flow");
    for (const auto &ad : test_advertisements) {
        const auto body = pair_body(ad, mesh.key);
        assert(((body[0] >> 4) & 7) == 5 && "discovery-family frame after timeout");
        assert(body[5] == 1 && "unexpected normal-light target");
    }
}

static void test_full_session_info_no_mesh_key()
{
    // The stub captures every component level; scan INFO/WARN/ERROR only, matching
    // the default INFO threshold. ESPHome core's VERBOSE text-sensor log is not stubbed.
    const auto old = pair_mesh(3);
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    test_log_info_lines.clear();
    pair_boot(c, t);
    pair_stage(c, t);
    pair_tick(c, t, 4000, {pair_identity(4)});
    assert(pair_writes() > 0);
    pair_tick(c, t, 1500, {heartbeat(old.key, 4)});
    assert(pair_state(c) == "success");
    assert(!test_log_info_lines.empty());
    for (const auto &line : test_log_info_lines)
        assert(line.find("31323334") == std::string::npos && "synthetic mesh key leaked at INFO");
}

static void test_confirmation_log_does_not_reveal_mesh_key()
{
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    prepare(controller, tracker, 1);
    controller.mesh_key_ = {0x31, 0x32, 0x33, 0x34};
    controller.discovery_.count = 1;
    controller.discovery_.bulbs[0].light_id = 1;
    test_log_lines.clear(); test_log_info_lines.clear();
    controller.confirm_bulb_(0);
    assert(!test_log_lines.empty());
    for (const auto &line : test_log_lines)
        assert(line.find("31323334") == std::string::npos && "mesh key leaked in log");
}

static void test_saved_key_wins_over_new_config()
{
    test_preferences.clear();
    DiscoveryRecord saved{};
    saved.key = app_mesh_key(1234);
    saved.configured_key = app_mesh_key(1234);
    saved.runtime_override = 1;
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&saved));
    TestController c;
    c.set_mesh_key(app_mesh_key(5678));
    c.set_preference_key(1);
    c.setup();
    assert(c.mesh_key_ == saved.key);
}

static void test_config_key_persistence()
{
    test_preferences.clear();
    TestController first;
    first.set_preference_key(1);
    first.set_mesh_key(app_mesh_key(1234));
    first.setup();
    DiscoveryRecord saved{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).load(&saved));
    assert(saved.key == app_mesh_key(1234));
    saved.key = {0xab, 0xcd, 0xef, 0xab};
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&saved));
    TestController reboot;
    reboot.set_preference_key(1);
    reboot.set_mesh_key(app_mesh_key(5678));
    reboot.setup();
    assert(reboot.mesh_key_ == saved.key);
}

static void test_key_space_runtime()
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    const auto original = c.mesh_key_;
    assert(!c.apply_mesh_key("abcdefab"));
    assert(c.mesh_key_ == original);
    assert(c.apply_mesh_key("31323334"));
}

static void test_import_foreign_key_warning()
{
    pair_mesh(1); TestController c; esp32_ble_tracker::ESP32BLETracker t; pair_boot(c, t);
    test_log_lines.clear();
    assert(c.import_mesh("abcdefab", {1}, true));
    assert((c.mesh_key_ == std::array<uint8_t, 4>{0xab,0xcd,0xef,0xab}));
    DiscoveryRecord stored{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).load(&stored));
    assert(stored.key == c.mesh_key_);
    assert(std::any_of(test_log_lines.begin(), test_log_lines.end(), [](const std::string &s) { return s.find("sweep-reclaimable") != std::string::npos; }));
    test_log_lines.clear();
    assert(c.import_mesh("31323334", {1}, true));
    assert(std::none_of(test_log_lines.begin(), test_log_lines.end(), [](const std::string &s) { return s.find("sweep-reclaimable") != std::string::npos; }));
}

static void test_add_generates_shared_key_after_clear()
{
    test_preferences.clear();
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    pair_boot(c, t);
    c.clear_pairing();
    const std::array<uint8_t, 4> empty{};
    assert(c.discovery_.key == empty);
    pair_next(c);
    for (uint8_t b : c.discovery_.key) assert(b >= '0' && b <= '9');
    assert(c.mesh_key_ == c.discovery_.key);
    const auto first_key = c.discovery_.key;
    TestController reboot; esp32_ble_tracker::ESP32BLETracker reboot_tracker;
    pair_boot(reboot, reboot_tracker);
    assert(reboot.mesh_key_ == first_key && reboot.discovery_.key == first_key);
}

static void test_add_preserves_manual_key_after_clear()
{
    test_preferences.clear();
    TestController c; esp32_ble_tracker::ESP32BLETracker t;
    c.set_mesh_key({0x31, 0x32, 0x33, 0x34});
    pair_boot(c, t);
    c.clear_pairing();
    pair_next(c);
    const std::array<uint8_t, 4> expected{{0x31, 0x32, 0x33, 0x34}};
    assert(c.discovery_.key == expected && c.mesh_key_ == expected);
}

static void test_app_key_generation()
{
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconKeySensor sensor;
    sensor.set_controller(&controller);
    controller.set_key_sensor(&sensor);
    pair_boot(controller, tracker);
    FastconAddLightButton add;
    add.set_controller(&controller);
    assert(sensor.state == "unknown");
    assert((controller.mesh_key_ == std::array<uint8_t, 4>{}));
    add.press();
    assert(controller.pairing_active());
    // The deterministic native random_uint32 stub returns 0x12345678.
    for (auto byte : controller.mesh_key_) assert(byte >= '0' && byte <= '9');
    assert(sensor.state != "unknown" && sensor.state.size() == 8);
    const auto key = controller.mesh_key_;
    TestController reboot;
    esp32_ble_tracker::ESP32BLETracker second_tracker;
    FastconKeySensor reboot_sensor;
    reboot_sensor.set_controller(&reboot);
    reboot.set_key_sensor(&reboot_sensor);
    pair_boot(reboot, second_tracker);
    reboot_sensor.refresh();
    assert(reboot.mesh_key_ == key && reboot_sensor.state == sensor.state);
    DiscoveryRecord legacy{};
    legacy.key = {0xab, 0xcd, 0xef, 0xab};
    legacy.phase = DiscoveryPhase::RETAINED;
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&legacy));
    TestController old;
    esp32_ble_tracker::ESP32BLETracker old_tracker;
    pair_boot(old, old_tracker);
    assert(old.mesh_key_ == legacy.key && !old.ready());
}

static void test_late_plug_in_and_identity()
{
    test_preferences.clear();
    test_advertisements.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    pair_boot(controller, tracker);
    FastconAddLightButton add;
    add.set_controller(&controller);
    add.press();
    pair_tick(controller, tracker, 15000);
    const auto wakes = controller.pairing_wakes_scheduled();
    assert(wakes > 0 && wakes < 12);
    pair_tick(controller, tracker, 2200);
    assert(controller.pairing_wakes_scheduled() > wakes);
    const auto key = controller.mesh_key_;
    auto reply = pair_identity(7);
    std::copy(key.begin(), key.end(), reply.begin() + 12);
    reply[5] = key[1] ^ 1;
    pair_tick(controller, tracker, 3000, {pair_identity(7), reply});
    assert(controller.discovery_.count == 0 && pair_writes() == 0);
    pair_tick(controller, tracker, 3400, {pair_identity(7)});
    assert(pair_writes() > 0 && controller.discovery_.bulbs[0].pending());
    auto wrong_key = reply;
    wrong_key.back() ^= 1;
    auto wrong_number = reply;
    wrong_number[5] ^= 1;
    auto control = reply;
    control[0] = DEFAULT_ENCRYPT_KEY[0] ^ 0x50;
    pair_tick(controller, tracker, 1000, {wrong_key, wrong_number, control});
    assert(controller.discovery_.bulbs[0].pending());
    for (int i = 0; i < 100 && !tracker.scanning; i++)
        pair_tick(controller, tracker, 10);
    assert(tracker.scanning);
    receive(controller, reply, 43);
    assert(controller.discovery_.bulbs[0].pending());
    receive(controller, reply, 42);
    assert(controller.discovery_.bulbs[0].claimed == 1 && pair_state(controller) == "success");
    assert(controller.pairing_wakes_scheduled() <= 12 && pair_writes() <= 3);
}

static void test_add_light_buttons()
{
    test_preferences.clear();
    test_advertisements.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight first(0), second(0);
    first.set_slot(1);
    second.set_slot(2);
    for (auto *slot : {&first, &second}) {
        slot->set_controller(&controller);
        controller.register_light(slot);
    }
    FastconAddLightButton add;
    FastconIdentifyPendingButton identify;
    FastconConfirmPendingButton confirm;
    add.set_controller(&controller);
    identify.set_controller(&controller);
    confirm.set_controller(&controller);
    pair_boot(controller, tracker);
    identify.press();
    confirm.press();
    assert(!controller.identify_light(1));
    assert(controller.is_queue_empty() && controller.discovery_.count == 0);

    test_sync_fail_after = 0;
    add.press();
    test_sync_fail_after = -1;
    assert(pair_state(controller) == "storage_error" && !controller.pairing_active());
    assert((controller.mesh_key_ == std::array<uint8_t, 4>{}));
    assert(test_advertisements.empty());

    add.press();
    const auto key = controller.mesh_key_;
    pair_tick(controller, tracker, 8000, {pair_identity(8)});
    assert(pair_writes() > 0);
    for (const auto &packet : test_advertisements) {
        const auto body = pair_body(packet, key);
        if (((body[0] >> 4) & 7) == 2) {
            assert(body[4] == 8 && body[10] == 1);
            assert(std::equal(key.begin(), key.end(), body.begin() + 12));
        }
    }
    pair_tick(controller, tracker, 1000, {heartbeat(key, 1)});
    assert(pair_state(controller) == "success" && first.get_light_id() == 1);

    add.press();
    pair_tick(controller, tracker, 31000, {pair_identity(9)});
    assert(controller.discovery_.bulbs[1].pending() && controller.mesh_key_ == key);
    assert(first.get_light_id() == 1 && second.get_light_id() == 0);
    confirm.press();
    assert(controller.discovery_.bulbs[1].pending());
    test_advertisements.clear();
    identify.press();
    pair_tick(controller, tracker, 31000);
    confirm.press();
    assert(controller.discovery_.bulbs[1].pending() && test_advertisements.size() == 1);
    const auto probe = pair_body(test_advertisements.front(), key);
    assert(probe[4] == 0x22 && probe[5] == 2 && probe[6] == 0xa0);
    identify.press();
    pair_tick(controller, tracker, 1000);
    confirm.press();
    assert(pair_state(controller) == "identify_manual" && second.get_light_id() == 2);
    assert(test_advertisements.size() == 2);

    TestController reboot;
    esp32_ble_tracker::ESP32BLETracker reboot_tracker;
    pair_boot(reboot, reboot_tracker);
    assert(reboot.mesh_key_ == key && reboot.discovery_.bulbs[0].claimed == 1);
    assert(reboot.discovery_.bulbs[1].claimed == 2);
    add.set_controller(&reboot);
    add.press();
    assert(pair_state(reboot) == "searching" && reboot.mesh_key_ == key);
}

// ---- Manual 10,000-key sweep (#78) ----
static void sweep_send_round(TestController &c)
{
    c.adv_state_ = TestController::AdvertiseState::IDLE;
    c.clear_queue();
    c.key_sweep_loop_(test_now);
}

static void sweep_listen_round(TestController &c)
{
    test_now += c.KEY_SWEEP_LISTEN_MS + 5;
    c.adv_state_ = TestController::AdvertiseState::IDLE;
    c.clear_queue();
    c.key_sweep_loop_(test_now);
}

static void test_key_sweep()
{
    TestController c;
    c.set_preference_key(1);
    c.set_mesh_key(app_mesh_key(1234));
    c.setup();
    assert(c.start_key_sweep());
    assert(c.key_sweep_active_);
    assert(c.key_sweep_candidate_ == 9213);

    // Candidate 9213 % 4 == 1: first round is an all-bulbs ON probe.
    sweep_send_round(c);
    assert(c.key_sweep_phase_ == TestController::KeySweepPhase::LISTEN);
    assert(!c.key_sweep_wake_round_);
    assert(!c.is_queue_empty());

    // The candidate advances after the listen round.
    sweep_listen_round(c);
    assert(c.key_sweep_candidate_ == 9214);
    assert(c.key_sweep_phase_ == TestController::KeySweepPhase::SEND);

    // A heartbeat under candidate 9214's key is adopted and persisted.
    sweep_send_round(c);
    assert(c.mesh_key_ == app_mesh_key(9214));
    receive(c, state_heartbeat(app_mesh_key(9214), 2, 0xff));
    assert(c.key_sweep_heartbeat_);
    sweep_listen_round(c);
    assert(!c.key_sweep_active_);
    assert(c.mesh_key_ == app_mesh_key(9214));
    assert(c.discovery_.key == app_mesh_key(9214));
    assert(c.discovery_.key_known == 1);
    DiscoveryRecord stored{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).load(&stored));
    assert(stored.key == app_mesh_key(9214));
    assert(stored.key_known == 1);
}

// A type-5 reply to the all-bulbs-ON probe must trigger adoption: the strict
// decoder rejects it, only the permissive sweep gate accepts it.
static void test_key_sweep_type5_heartbeat()
{
    TestController c;
    c.set_preference_key(1);
    c.set_mesh_key(app_mesh_key(1234));
    c.setup();
    assert(c.start_key_sweep());
    c.key_sweep_candidate_ = 9214;   // probe candidate within the test window
    sweep_send_round(c);
    assert(!c.key_sweep_wake_round_);
    receive(c, state_heartbeat(app_mesh_key(9214), 2, 0xff, false, 5));
    assert(c.key_sweep_heartbeat_);
    sweep_listen_round(c);
    assert(!c.key_sweep_active_);
    assert(c.mesh_key_ == app_mesh_key(9214));
}

static void test_key_sweep_checkpoint_complete()
{
    TestController c;
    c.set_preference_key(1);
    DiscoveryRecord r{};
    r.version = 1;
    r.candidate = 49;
    r.key = app_mesh_key(1234);
    r.key_known = 1;
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&r));
    c.set_mesh_key(app_mesh_key(1234));
    c.setup();
    assert(c.discovery_.candidate == 49);
    assert(c.start_key_sweep());
    // Start is deliberately pinned to the 9213 hardware-test window regardless of checkpoint.
    assert(c.key_sweep_candidate_ == 9213);

    // 9213 % 4 == 1 -> ON probe; advancing to 9214 checkpoints progress.
    sweep_send_round(c);
    assert(!c.key_sweep_wake_round_);
    sweep_listen_round(c);
    assert(c.key_sweep_candidate_ == 9214);
    DiscoveryRecord stored{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).load(&stored));
    assert(stored.candidate == 49);

    // A fresh controller resumes from the checkpoint.
    TestController c2;
    c2.set_preference_key(1);
    c2.set_mesh_key(app_mesh_key(1234));
    c2.setup();
    assert(c2.discovery_.candidate == 49);
    assert(c2.start_key_sweep());
    assert(c2.key_sweep_candidate_ == 9213);
}

static void test_key_sweep_complete()
{
    TestController c;
    c.set_preference_key(1);
    DiscoveryRecord r{};
    r.version = 1;
    r.candidate = 9999;
    r.key = app_mesh_key(1234);
    r.key_known = 1;
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&r));
    c.set_mesh_key(app_mesh_key(1234));
    c.setup();
    assert(c.start_key_sweep());
    assert(c.key_sweep_candidate_ == 9213);

    // The final candidate in this test window is 9263; exhaustion occurs after it.
    c.key_sweep_candidate_ = 9263;
    sweep_send_round(c);
    assert(!c.key_sweep_wake_round_);
    sweep_listen_round(c);
    assert(!c.key_sweep_active_);
    assert(c.mesh_key_ == app_mesh_key(1234)); // original key restored
    DiscoveryRecord stored{};
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).load(&stored));
    assert(stored.candidate == 0);
}

// The sweep skips discovery_loop_, the only other driver of the scanner, so
// it must open its own scan window during LISTEN or heartbeats are never
// received (continuous scan is off in a non-discovery YAML).
static void test_key_sweep_scans()
{
    TestController c;
    c.set_preference_key(1);
    DiscoveryRecord r{};
    r.version = 1;
    r.candidate = 1;
    r.key = app_mesh_key(1234);
    r.key_known = 1;
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&r));
    c.set_mesh_key(app_mesh_key(1234));
    esp32_ble_tracker::ESP32BLETracker tracker;
    c.set_discovery(&tracker, 4, 30);
    c.setup();
    assert(c.discovery_.candidate == 1);
    assert(c.start_key_sweep());

    // Candidate 1 % 4 == 1: an all-bulbs ON probe, no WAKE round.
    sweep_send_round(c);
    assert(c.key_sweep_phase_ == TestController::KeySweepPhase::LISTEN);
    assert(tracker.starts == 0);

    // Probe finished broadcasting: the sweep opens its own scan window.
    c.adv_state_ = TestController::AdvertiseState::IDLE;
    c.clear_queue();
    c.key_sweep_loop_(test_now);
    assert(tracker.starts == 1);
    assert(c.key_sweep_scanning_);

    // A heartbeat under the candidate key is adopted and stops the scan.
    receive(c, state_heartbeat(app_mesh_key(c.key_sweep_candidate_), 2, 0xff));
    assert(c.key_sweep_heartbeat_);
    c.key_sweep_loop_(test_now);
    assert(!c.key_sweep_active_);
    assert(c.mesh_key_ == app_mesh_key(c.key_sweep_candidate_));
    assert(tracker.stops == 1);
    assert(!c.key_sweep_scanning_);

    // Without a heartbeat, the window elapses: scan stops, candidate advances.
    DiscoveryRecord r2{};
    r2.version = 1;
    r2.candidate = 3;
    r2.key = app_mesh_key(1234);
    r2.key_known = 1;
    assert(global_preferences->make_preference<DiscoveryRecord>(1, true).save(&r2));
    TestController c2;
    c2.set_preference_key(1);
    c2.set_mesh_key(app_mesh_key(1234));
    esp32_ble_tracker::ESP32BLETracker tracker2;
    c2.set_discovery(&tracker2, 4, 30);
    c2.setup();
    assert(c2.discovery_.candidate == 3);
    assert(c2.start_key_sweep());
    sweep_send_round(c2);
    assert(!c2.key_sweep_wake_round_);
    c2.adv_state_ = TestController::AdvertiseState::IDLE;
    c2.clear_queue();
    c2.key_sweep_loop_(test_now);
    assert(tracker2.starts == 1);
    // No start completion: after the bounded timeout, retry the same candidate.
    test_now += 3005;
    c2.key_sweep_loop_(test_now);
    assert(tracker2.stops == 1);
    assert(!c2.key_sweep_scanning_);
    assert(c2.key_sweep_candidate_ == 9213);
    assert(c2.key_sweep_phase_ == TestController::KeySweepPhase::SEND);

    // A separate controller gets a confirmed start, then a full confirmed listen.
    TestController c3;
    c3.set_preference_key(1);
    c3.set_mesh_key(app_mesh_key(1234));
    esp32_ble_tracker::ESP32BLETracker tracker3;
    c3.set_discovery(&tracker3, 4, 30);
    c3.setup();
    assert(c3.start_key_sweep());
    sweep_send_round(c3);
    c3.adv_state_ = TestController::AdvertiseState::IDLE;
    c3.clear_queue();
    c3.key_sweep_loop_(test_now);
    assert(tracker3.starts == 1);
    tracker3.tick(c3);
    assert(c3.scan_started_);
    test_now += c3.KEY_SWEEP_LISTEN_MS;
    c3.key_sweep_loop_(test_now);
    assert(tracker3.stops == 1);
    tracker3.tick(c3);
    c3.key_sweep_loop_(test_now);
    assert(c3.scan_ended_at_ - c3.scan_started_at_ >= c3.KEY_SWEEP_LISTEN_MS);
    assert(c3.key_sweep_candidate_ == 9214);
    assert(c3.key_sweep_phase_ == TestController::KeySweepPhase::SEND);
}

int main(int argc, char **argv)
{
    if (argc == 1) test_late_plug_in_and_identity();
    if (argc == 1) test_add_light_buttons();
    if (argc == 1) { test_add_generates_shared_key_after_clear(); test_add_preserves_manual_key_after_clear(); }
    if (argc > 1 && std::string(argv[1]) == "add-generates-key") { test_add_generates_shared_key_after_clear(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "add-manual-key") { test_add_preserves_manual_key_after_clear(); return 0; }
    if (argc == 1) { test_app_key_generation(); test_saved_key_wins_over_new_config(); test_config_key_persistence(); test_key_space_runtime(); test_key_sweep(); test_key_sweep_type5_heartbeat(); test_key_sweep_checkpoint_complete(); test_key_sweep_complete(); test_key_sweep_scans(); test_import_foreign_key_warning(); }
    if (argc > 1 && std::string(argv[1]) == "key-sweep") { test_key_sweep(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "key-sweep-type5") { test_key_sweep_type5_heartbeat(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "key-sweep-checkpoint") { test_key_sweep_checkpoint_complete(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "key-sweep-complete") { test_key_sweep_complete(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "key-sweep-scans") { test_key_sweep_scans(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "saved-key-wins") { test_saved_key_wins_over_new_config(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "config-key-persistence") { test_config_key_persistence(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "key-space-runtime") { test_key_space_runtime(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "import-foreign-warning") { test_import_foreign_key_warning(); return 0; }
    if (argc > 1 && std::string(argv[1]) == "app-key-generation") { test_app_key_generation(); return 0; }
    if (argc == 1) { test_revision_setup_log(); test_pair_timeout_diagnostic(); test_pair_multiple_diagnostic(); test_retry_diagnostic();
        test_pair_other_diagnostics("deadline"); test_pair_other_diagnostics("unconfirmed"); test_pair_other_diagnostics("radio");
        test_other_operation_diagnostic("clear"); test_other_operation_diagnostic("import"); test_other_operation_diagnostic("identify"); test_other_operation_diagnostic("identify_success"); }
    if (argc == 1) for (const auto *s : {"invalid_key", "consent", "duplicate", "storage"}) test_import_rejection_diagnostic(s);
    if (argc > 1 && std::string(argv[1]).rfind("import-reject-", 0) == 0) {
        test_import_rejection_diagnostic(std::string(argv[1]).substr(14)); return 0;
    }
    if (argc > 1 && std::string(argv[1]).rfind("owner-diag-", 0) == 0) {
        test_other_operation_diagnostic(std::string(argv[1]).substr(11)); return 0;
    }
    if (argc > 1 && std::string(argv[1]).rfind("pair-diag-", 0) == 0) {
        test_pair_other_diagnostics(std::string(argv[1]).substr(10)); return 0;
    }
    if (argc == 1) for (const auto *s : {"no_slot", "deadline", "selection_locked"}) test_pair_rejection_evidence(s);
    if (argc > 1 && std::string(argv[1]).rfind("pair-rejection-evidence-", 0) == 0) {
        test_pair_rejection_evidence(std::string(argv[1]).substr(24)); return 0;
    }
    if (argc == 1) { test_unknown_did_sensor(false); test_unknown_did_sensor(true); }
    if (argc > 1 && std::string(argv[1]) == "unknown-did-selected") { test_unknown_did_sensor(false); return 0; }
    if (argc > 1 && std::string(argv[1]) == "unknown-did-staged") { test_unknown_did_sensor(true); return 0; }
    if (argc == 1) test_identify_unknown_did_diagnostic();
    if (argc > 1 && std::string(argv[1]) == "identify-unknown-did") { test_identify_unknown_did_diagnostic(); return 0; }
    if (argc == 1) test_retry_other_pending_reason();
    if (argc > 1 && std::string(argv[1]) == "retry-other-pending-reason") { test_retry_other_pending_reason(); return 0; }
    if (argc == 1) test_retry_candidate_overflow_diagnostic();
    if (argc > 1 && std::string(argv[1]) == "retry-candidate-overflow") { test_retry_candidate_overflow_diagnostic(); return 0; }
    if (argc == 1) { test_owner_session_radio_terminal("import"); test_owner_session_radio_terminal("identify"); }
    if (argc > 1 && std::string(argv[1]) == "import-radio-terminal") { test_owner_session_radio_terminal("import"); return 0; }
    if (argc > 1 && std::string(argv[1]) == "identify-radio-terminal") { test_owner_session_radio_terminal("identify"); return 0; }
    if (argc == 1) for (const auto *s : {"no_slot", "address_reserved", "unavailable"}) test_extra_identify_rejection_fields(s);
    if (argc > 1 && std::string(argv[1]).rfind("extra-identify-reject-", 0) == 0) { test_extra_identify_rejection_fields(std::string(argv[1]).substr(22)); return 0; }
    if (argc == 1) for (const auto *s : {"busy", "full", "unavailable", "no_selection"}) test_extra_pair_rejection_fields(s);
    if (argc > 1 && std::string(argv[1]).rfind("extra-pair-reject-", 0) == 0) { test_extra_pair_rejection_fields(std::string(argv[1]).substr(18)); return 0; }
    if (argc == 1) test_pair_counter_full_diagnostic();
    if (argc > 1 && std::string(argv[1]) == "pair-counter-full-diagnostic") { test_pair_counter_full_diagnostic(); return 0; }
    if (argc == 1) test_select_invalid_diagnostic();
    if (argc > 1 && std::string(argv[1]) == "select-invalid-diagnostic") { test_select_invalid_diagnostic(); return 0; }
    if (argc == 1) test_identify_sidecar_storage_terminal();
    if (argc > 1 && std::string(argv[1]) == "identify-storage-sidecar") { test_identify_sidecar_storage_terminal(); return 0; }
    if (argc == 1) { test_identify_storage_terminal(false); test_identify_storage_terminal(true); }
    if (argc > 1 && std::string(argv[1]) == "identify-storage-start") { test_identify_storage_terminal(false); return 0; }
    if (argc > 1 && std::string(argv[1]) == "identify-storage-confirm") { test_identify_storage_terminal(true); return 0; }
    if (argc == 1) { test_clear_interrupt_diagnostic("identify"); test_clear_interrupt_diagnostic("import"); }
    if (argc > 1 && std::string(argv[1]) == "clear-interrupt-identify") { test_clear_interrupt_diagnostic("identify"); return 0; }
    if (argc > 1 && std::string(argv[1]) == "clear-interrupt-import") { test_clear_interrupt_diagnostic("import"); return 0; }
    if (argc == 1) test_pair_pending_rejection();
    if (argc > 1 && std::string(argv[1]) == "pair-pending-reject") { test_pair_pending_rejection(); return 0; }
    if (argc == 1) { test_pair_retry_radio_rejection("pair_next"); test_pair_retry_radio_rejection("retry"); }
    if (argc > 1 && std::string(argv[1]) == "pair-radio-reject") { test_pair_retry_radio_rejection("pair_next"); return 0; }
    if (argc > 1 && std::string(argv[1]) == "retry-radio-reject") { test_pair_retry_radio_rejection("retry"); return 0; }
    if (argc == 1) test_retry_busy_diagnostic();
    if (argc > 1 && std::string(argv[1]) == "retry-busy-diagnostic") {
        test_retry_busy_diagnostic(); return 0;
    }
    if (argc == 1) { test_retry_distinct_dids_diagnostic(); test_rejected_retry_diagnostic(); }
    if (argc > 1 && std::string(argv[1]) == "retry-rejected") {
        test_rejected_retry_diagnostic(); return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "retry-distinct-dids") {
        test_retry_distinct_dids_diagnostic(); return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "retry-diagnostic") {
        test_retry_diagnostic(); return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "revision-setup") {
        test_revision_setup_log(); return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "pair-multiple-diagnostic") {
        test_pair_multiple_diagnostic(); return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "pair-timeout-diagnostic") {
        test_pair_timeout_diagnostic(); return 0;
    }
    if (argc == 1) { test_identify_invalid_terminal_diagnostic(); test_identify_rejection_diagnostics(); }
    if (argc > 1 && std::string(argv[1]) == "identify-rejections") {
        test_identify_rejection_diagnostics(); return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "identify-invalid-terminal") {
        test_identify_invalid_terminal_diagnostic(); return 0;
    }
    if (argc == 1) test_timeout_discovery_silence_with_normal_traffic();
    if (argc > 1 && std::string(argv[1]) == "timeout-discovery-silence") {
        test_timeout_discovery_silence_with_normal_traffic(); return 0;
    }
    if (argc == 1) test_full_session_info_no_mesh_key();
    if (argc > 1 && std::string(argv[1]) == "full-session-info-secret") {
        test_full_session_info_no_mesh_key(); return 0;
    }
    if (argc == 1) test_confirmation_log_does_not_reveal_mesh_key();
    if (argc > 1 && std::string(argv[1]) == "confirmation-log-secret") {
        test_confirmation_log_does_not_reveal_mesh_key(); return 0;
    }
    if (argc > 1) {
        const std::string s(argv[1]);
        if (s == "review-apply-pair") { review_apply_pair(); return 0; }
        if (s == "review-apply-identify") { review_apply_identify(); return 0; }
        if (s == "review-apply-import") { review_apply_import(); return 0; }
        if (s == "review-identify-pair") { review_identify_busy(false); return 0; }
        if (s == "review-identify-radio") { review_identify_busy(true); return 0; }
        if (s == "review-pending-import") { review_pending_import(); return 0; }
        if (s == "review-clear-persist") { review_clear_persist(false); return 0; }
        if (s == "review-clear-unknown") { review_clear_persist(true); return 0; }
    } else {
        review_apply_pair(); review_apply_identify(); review_apply_import();
        review_identify_busy(false); review_identify_busy(true); review_pending_import();
        review_clear_persist(false); review_clear_persist(true);
    }
    if (argc == 1) {
        test_import_sparse_pair(false); test_import_sparse_pair(true);
        test_owner_save_rollback(false); test_owner_save_rollback(true);
    }
    if (argc > 1) {
        const std::string regression(argv[1]);
        if (regression == "import-sparse-pair") { test_import_sparse_pair(false); return 0; }
        if (regression == "import-full-span-pair") { test_import_sparse_pair(true); return 0; }
        if (regression == "identify-save-rollback") { test_owner_save_rollback(false); return 0; }
        if (regression == "listen-save-rollback") { test_owner_save_rollback(true); return 0; }
    }
    if (argc > 1) {
        const std::string test(argv[1]);
        if (test == "import-sparse-identify") { test_import_sparse_identify(); return 0; }
        if (test == "status-shape") { test_independent_status_shape(); return 0; }
        if (test == "import-known") { test_quiet_import_known(); return 0; }
        if (test == "import-failure") { test_quiet_import_failure(); return 0; }
        if (test == "import-listen") { test_quiet_import_listen(false); return 0; }
        if (test == "import-status") { test_quiet_import_listen(true); return 0; }
        if (test == "identify-manual") { test_identify_confirmation(false); return 0; }
        if (test == "identify-status") { test_identify_confirmation(true); return 0; }
        if (test == "identify-timeout") { test_identify_timeout(); return 0; }
        if (test == "manual-confirmation") { test_manual_confirmation(); return 0; }
        if (test == "relay-on") { test_relay_exclusion(0); return 0; }
        if (test == "relay-off") { test_relay_exclusion(1); return 0; }
        if (test == "relay-color") { test_relay_exclusion(2); return 0; }
        if (test == "independent-confirmation") { test_independent_confirmation(); return 0; }
        if (test == "checksum-not-ownership") { test_checksum_not_ownership(); return 0; }
    } else {
        test_independent_status_shape();
        test_import_sparse_identify();
        test_quiet_import_known(); test_quiet_import_failure();
        test_quiet_import_listen(false); test_quiet_import_listen(true);
        test_identify_confirmation(false); test_identify_confirmation(true); test_identify_timeout();
        test_manual_confirmation();
        test_relay_exclusion(0); test_relay_exclusion(1); test_relay_exclusion(2);
        test_independent_confirmation(); test_checksum_not_ownership();
    }
    if (argc == 1) {
        test_issue61_clear_generated(); test_issue61_override(); test_issue61_save_failure(); test_issue61_boot(); test_issue61_busy(); test_issue61_stale_work();
        test_stopped_factory_probe();
        test_retry_stopped_factory_empty();
        test_retry_stopped_factory_partial();
        test_retry_active_busy();
        test_pair_silence();
        test_pair_radio_late();
        test_pair_disabled_wrap();
        test_pair_pending_dedup();
        test_pair_quiet_boot();
        test_issue70_single_auto_claim(); test_issue70_grace_and_storage();
        test_review_single_unselected();
        test_review_stale_index();
        test_review_stale_index_reboot();
        test_review_invalidate_save_failure();
        test_review_invalid_confirmed();
        test_review_stale_index_confirmed();
        test_issue64_identify_relay();
        test_issue64_recovery_stages();
        test_issue64_progression_evidence();
        test_issue64_adoption_blob_failure();
        test_issue64_counter_persists();
        test_issue64_high_light_id();
        test_issue64_reserved_stage();
        test_issue62_four_shared_candidates();
        test_issue62_timeout_without_selection();
        test_issue62_overflow_candidates();
        test_issue62_expiry_after_selection();
        test_issue62_selection_storage_failure();
        test_issue82_add_after_failed_discovery();
        test_pair_late_keyed_identity_confirms_pending();
        test_pair_rekey_all_migrates_slots();
        test_pair_assign_macs_seeds_dids();
        test_issue62_candidate_bound();
        test_issue62_reboot_after_lost_confirmation();
        test_issue62_stale_selection();
        test_issue62_selection_survives_restart();
        test_issue63_no_eligible_terminal();
        test_pair_shared_mac();
        test_pair_fourth();
        test_pair_repeated();
        test_pair_full();
        test_pair_lost();
        test_pair_reboot();
        test_pair_timeout();
        test_pair_ambiguity();
        test_pair_interlock();
        test_pair_cancel_storage();
        test_timeout_without_recovery();
        test_timeout_discards_queued_provisioning();
        test_timeout_keeps_claimed_telemetry();
        test_legacy_migration_save_failure();
        test_legacy_recovery_inactive(0, false);
        test_legacy_recovery_inactive(1, true);
        test_legacy_recovery_inactive(4, false);
        test_empty_enumeration_stops(true);
        test_empty_enumeration_stops(false);
        test_control_without_provisioning();
    }
    if (argc > 1) {
        const std::string which(argv[1]);
        if (which == "issue61-stale") { test_issue61_stale_work(); return 0; }
        if (which == "issue61-override") { test_issue61_override(); return 0; }
        if (which == "issue61-save") { test_issue61_save_failure(); return 0; }
        if (which == "issue61-boot") { test_issue61_boot(); return 0; }
        if (which == "issue61-busy") { test_issue61_busy(); return 0; }
        if (which == "issue61-clear-generated") { test_issue61_clear_generated(); return 0; }
        if (which == "stopped-factory") { test_stopped_factory_probe(); return 0; }
        if (which == "retry-stopped-factory-empty") { test_retry_stopped_factory_empty(); return 0; }
        if (which == "retry-stopped-factory-partial") { test_retry_stopped_factory_partial(); return 0; }
        if (which == "retry-active-busy") { test_retry_active_busy(); return 0; }
        if (which == "pair-silence") { test_pair_silence(); return 0; }
        if (which == "pair-radio-late") { test_pair_radio_late(); return 0; }
        if (which == "pair-disabled-wrap") { test_pair_disabled_wrap(); return 0; }
        if (which == "pair-pending-dedup") { test_pair_pending_dedup(); return 0; }
        if (which == "pair-quiet-boot") { test_pair_quiet_boot(); return 0; }
        if (which == "issue70-single-auto-claim") { test_issue70_single_auto_claim(); return 0; }
        if (which == "review-single-unselected") { test_review_single_unselected(); return 0; }
        if (which == "review-stale-index") { test_review_stale_index(); return 0; }
        if (which == "review-stale-index-reboot") { test_review_stale_index_reboot(); return 0; }
        if (which == "review-invalidate-save-failure") { test_review_invalidate_save_failure(); return 0; }
        if (which == "review-invalid-confirmed") { test_review_invalid_confirmed(); return 0; }
        if (which == "review-stale-index-confirmed") { test_review_stale_index_confirmed(); return 0; }
        if (which == "issue64-identify-relay") { test_issue64_identify_relay(); return 0; }
        if (which == "issue64-recovery-stages") { test_issue64_recovery_stages(); return 0; }
        if (which == "issue64-progression-evidence") { test_issue64_progression_evidence(); return 0; }
        if (which == "issue64-adoption-blob-failure") { test_issue64_adoption_blob_failure(); return 0; }
        if (which == "issue64-counter-persists") { test_issue64_counter_persists(); return 0; }
        if (which == "issue64-high-light-id") { test_issue64_high_light_id(); return 0; }
        if (which == "issue64-reserved-stage") { test_issue64_reserved_stage(); return 0; }
        if (which == "issue62-four-candidates") { test_issue62_four_shared_candidates(); return 0; }
        if (which == "issue62-timeout-unselected") { test_issue62_timeout_without_selection(); return 0; }
        if (which == "issue62-overflow-candidates") { test_issue62_overflow_candidates(); return 0; }
        if (which == "issue62-expiry-after-selection") { test_issue62_expiry_after_selection(); return 0; }
        if (which == "issue62-selection-storage-failure") { test_issue62_selection_storage_failure(); return 0; }
        if (which == "issue82-add-after-failed") { test_issue82_add_after_failed_discovery(); return 0; }
        if (which == "pair-late-keyed-identity") { test_pair_late_keyed_identity_confirms_pending(); return 0; }
        if (which == "pair-rekey-all") { test_pair_rekey_all_migrates_slots(); return 0; }
        if (which == "pair-assign-macs") { test_pair_assign_macs_seeds_dids(); return 0; }
        if (which == "issue62-candidate-bound") { test_issue62_candidate_bound(); return 0; }
        if (which == "issue62-reboot-after-lost-confirmation") { test_issue62_reboot_after_lost_confirmation(); return 0; }
        if (which == "issue62-stale-selection") { test_issue62_stale_selection(); return 0; }
        if (which == "issue63-no-eligible-terminal") { test_issue63_no_eligible_terminal(); return 0; }
        if (which == "issue62-selection-survives-restart") { test_issue62_selection_survives_restart(); return 0; }
        if (which == "pair-shared-mac") { test_pair_shared_mac(); return 0; }
        if (which == "pair-fourth") { test_pair_fourth(); return 0; }
        if (which == "pair-repeated") { test_pair_repeated(); return 0; }
        if (which == "full-clear-restore") { test_full_clear_and_restore(); return 0; }
        if (which == "pair-full") { test_pair_full(); return 0; }
        if (which == "pair-lost") { test_pair_lost(); return 0; }
        if (which == "pair-reboot") { test_pair_reboot(); return 0; }
        if (which == "pair-timeout") { test_pair_timeout(); return 0; }
        if (which == "pair-ambiguity") { test_pair_ambiguity(); return 0; }
        if (which == "pair-interlock") { test_pair_interlock(); return 0; }
        if (which == "pair-cancel-storage") { test_pair_cancel_storage(); return 0; }
        if (which == "timeout-idle") { test_timeout_without_recovery(); return 0; }
        if (which == "timeout-queued") { test_timeout_discards_queued_provisioning(); return 0; }
        if (which == "timeout-telemetry") { test_timeout_keeps_claimed_telemetry(); return 0; }
        if (which == "migration-save-failure") { test_legacy_migration_save_failure(); return 0; }
        if (which == "legacy-empty") { test_legacy_recovery_inactive(0, false); return 0; }
        if (which == "legacy-pending") { test_legacy_recovery_inactive(1, true); return 0; }
        if (which == "legacy-four") { test_legacy_recovery_inactive(4, false); return 0; }
        if (which == "import-empty") { test_empty_enumeration_stops(true); return 0; }
        if (which == "enumeration-empty") { test_empty_enumeration_stops(false); return 0; }
        if (which == "control-no-provisioning") { test_control_without_provisioning(); return 0; }
    }
    if (argc == 1) {
        test_slot_linked_transitions();
        test_sequence_reboot(argv[0]);
        test_sequence_save_failure(argv[0]);
        test_sequence_invalid_store();
        test_sequence_block_exhaustion();
        test_brmesh_advertisement_framing();
        test_short_and_group_on_bytes();
        test_discovery_entities_restore_clear_repair();
        test_clear_pairing_wipes_runtime_override_key();
        test_full_clear_and_restore();
    }
    if (argc > 1) {
        const std::string which(argv[1]);
        if (which == "slot-linked") test_slot_linked_transitions();
        else if (which == "issue41-phase") test_issue41("phase");
        else if (which == "issue41-failure") test_issue41("failure");
        else if (which == "issue41-telemetry") test_issue41("telemetry");
        else if (which == "issue41-reboot") test_issue41("reboot");
        else if (which == "issue41-pinned") test_issue41("pinned");
        else if (which == "color-brightness") test_color_brightness();
        else if (which == "color-brightness-non-rgb") test_color_brightness_non_rgb();
        else if (which == "issue37-first") test_lowest_ids_in_one_scan({4, 3, 1, 2});
        else if (which == "issue37-second") test_lowest_ids_in_one_scan({2, 4, 1, 3});
        else if (which == "issue37-restored") test_saved_slots_survive_enumeration();
        else if (which == "issue37-pinned") test_saved_full_slots_survive_enumeration();
        else if (which == "mixed-telemetry") test_mixed_telemetry_matches_registered_lights();
        else if (which == "explicit-key-telemetry") test_explicit_key_telemetry_matches_registered_lights();
        else if (which == "radio-off-preserves-dim") test_radio_off_preserves_dim_for_plain_on();
        else if (which == "group-preeffect-drop") test_group_scene_preeffect_drop_drops_scene();
        else if (which == "start-mixed") test_start_mixed_failures_accumulate();
        else if (which == "start-persistent") test_start_persistent_rejection();
        else if (which == "start-missing-raw") test_start_rejection_missing_raw_completion();
        else if (which == "late-raw-retry") test_late_raw_completion_after_retry();
        else if (which == "start-single") test_start_single_rejection_paced_recovery();
        else if (which == "config-immediate") test_config_immediate_failure_retry();
        else if (which == "config-async") test_config_async_failure_no_sent();
        else if (which == "config-cap") test_config_async_rejection_cap();
        else if (which == "config-start-shared") test_config_and_start_rejection_share_attempt();
        else if (which == "color-scope") test_color_in_flight_scope();
        else if (which == "color-scope-members") test_color_scope_keeps_send_members();
        else if (which == "short-group-brightness") test_short_group_on_remembers_brightness();
        else if (which == "sequence-phase2") test_sequence_reboot_phase2();
        else if (which == "sequence-save-failure") test_sequence_save_failure_phase2();
        else if (which == "done-failure") test_done_telemetry_failure_keeps_heartbeats();
        else if (which == "multi-id") test_multiple_ids_in_one_scan();
        else if (which == "on-air") test_on_air_state();
        else if (which == "fresh-telemetry") test_fresh_done_keeps_passive_telemetry();
        else if (which == "telemetry") test_telemetry_scan_defers_to_inflight_control();
        else if (which == "failed") test_stop_failed_completion();
        else if (which == "missing") test_stop_missing_completion();
        else if (which == "immediate") test_stop_immediate_failure();
        else if (which == "cap") test_stop_attempt_cap();
        else if (which == "stop-bounded") test_stop_rejection_bounded_failure();
        else if (which == "stop-transient") test_stop_transient_rejection_queue_recovery();
        else if (which == "stop-discovery") test_stop_rejection_blocks_discovery();
        else if (which == "fade-fairness") test_simultaneous_fade_fairness();
        else if (which == "fade-budget") test_fade_rejection_budget_fairness();
        else if (which == "fade-group-order") test_single_replacement_group_barrier();
        else if (which == "rejected-key-retry") test_rejected_key_preserves_factory_retry();
        else if (which == "exit-state-off") test_discovery_exit_no_control_frames();
        else if (which == "exit-state-on") test_discovery_exit_optin();
        else return 2;
        return 0;
    }
    test_issue41("all");
    test_issue41("pinned");
    test_color_brightness();
    test_color_brightness_non_rgb();
    test_lowest_ids_in_one_scan({4, 3, 1, 2});
    test_lowest_ids_in_one_scan({2, 4, 1, 3});
    test_saved_slots_survive_enumeration();
    test_saved_full_slots_survive_enumeration();
    test_mixed_telemetry_matches_registered_lights();
    test_explicit_key_telemetry_matches_registered_lights();
    test_radio_off_preserves_dim_for_plain_on();
    test_color_in_flight_scope();
    test_color_scope_keeps_send_members();
    test_short_group_on_remembers_brightness();
    test_config_immediate_failure_retry();
    test_config_async_failure_no_sent();
    test_config_async_rejection_cap();
    test_config_and_start_rejection_share_attempt();
    test_done_telemetry_failure_keeps_heartbeats();
    test_multiple_ids_in_one_scan();
    test_on_air_state();
    test_fresh_done_keeps_passive_telemetry();
    test_telemetry_scan_defers_to_inflight_control();
    test_stop_failed_completion();
    test_stop_missing_completion();
    test_stop_immediate_failure();
    test_stop_attempt_cap();
    test_stop_rejection_bounded_failure();
    test_stop_transient_rejection_queue_recovery();
    test_stop_rejection_blocks_discovery();
    test_rejected_key_preserves_factory_retry();
    test_discovery_exit_no_control_frames();
    test_discovery_exit_optin();
    test_start_rejection_missing_raw_completion();
    test_late_raw_completion_after_retry();
    test_start_persistent_rejection();
    test_start_single_rejection_paced_recovery();
    test_group_scene_preeffect_drop_drops_scene();
    test_start_mixed_failures_accumulate();
    test_start_failure_retry();
    test_async_start_failure_retry();
    test_key_change_inflight_completion();
    test_failed_inflight_newer_wins();
    test_async_repeat_and_group_supersession();
    test_failed_command_capacity();
    test_failed_group_newer_member_single();
    test_scan_defers_control();
    test_simultaneous_fade_fairness();
    test_fade_rejection_budget_fairness();
    test_single_replacement_group_barrier();
    test_group_replacement_order();
    test_numbered_group_replacement_order();
    test_replaced_repeats_and_single_light();
    test_replaced_color_write();
    test_restored_slot_conflicts_with_explicit_light();
    test_advertisements.clear();
    test_preferences.clear();
    TestController waiting;
    esp32_ble_tracker::ESP32BLETracker waiting_tracker;
    prepare(waiting, waiting_tracker);
    esp32_ble::test_ble.active = false;
    test_now += 10000;
    waiting.loop();
    assert(test_advertisements.empty() && waiting_tracker.starts == 0);
    esp32_ble::test_ble.active = true;
    test_preferences.clear();
    TestController controller;
    esp32_ble_tracker::ESP32BLETracker tracker;
    FastconLight slot(0), explicit_light(1);
    slot.set_slot(1);
    slot.set_controller(&controller);
    controller.register_light(&slot);
    controller.register_light(&explicit_light);
    prepare(controller, tracker, 1);
    assert(!controller.ready() && slot.get_light_id() == 0 && slot.warning);
    const auto key = controller.mesh_key_;
    std::vector<uint8_t> factory{0x4e, 1, 2, 3, 0xe8, 0x70, 0x72, 0xf2, 0xe7, 0x70,
                                 0x2a, 0xa8, 0x5e, 0x36, 0x7b, 0xc4};
    round(controller, tracker, factory);
    assert(controller.discovery_.count == 1);
    assert(controller.discovery_.bulbs[0].light_id == 2); // explicit address is never stolen
    assert(!controller.discovery_.bulbs[0].claimed && slot.get_light_id() == 0);
    DiscoveryRecord saved;
    auto pref = global_preferences->make_preference<DiscoveryRecord>(1, true);
    assert(pref.load(&saved) && saved.key == key && saved.bulbs[0].light_id == 2);
    round(controller, tracker, heartbeat(key, 2));
    assert(controller.ready() && slot.get_light_id() == 2 && !slot.warning);
    assert(controller.discovery_.bulbs[0].claimed);
    assert(test_advertisements.front()[3] == 27);
    for (const auto &advertisement : test_advertisements)
        assert(advertisement.size() == 31);

    // Steady-state control, including the final group ON, uses complete ADs too.
    for (int step = 0; step < 20; step++) {
        test_now += 10;
        controller.loop();
    }
    assert(test_advertisements.back()[3] + 4u == test_advertisements.back().size());
    const auto before_control = test_advertisements.size();
    controller.queueCommand(2, controller.single_control(2, {0xff}));
    for (int step = 0; step < 20; step++) {
        test_now += 10;
        controller.loop();
    }
    assert(test_advertisements.size() == before_control + 1);
    assert(test_advertisements.back()[3] == 27);

    // A legacy controller in a discovery-enabled build keeps its historical AD.
    TestController legacy;
    legacy.set_mesh_key(key);
    legacy.setup();
    legacy.queueCommand(1, legacy.single_control(1, {0xff}));
    legacy.loop();
    assert(test_advertisements.back()[3] == 26);

    TestController restored;
    esp32_ble_tracker::ESP32BLETracker restored_tracker;
    prepare(restored, restored_tracker, 1);
    assert(restored.ready() && restored.mesh_key_ == key);
    restored.loop();
    assert(restored_tracker.starts == 0 && restored.is_queue_empty());

    // Saving an unconfirmed SET_KEY is sufficient to recover after power loss.
    restored.discovery_.phase = DiscoveryPhase::FACTORY;
    restored.discovery_.bulbs[0].claimed = 0;
    assert(restored.save_discovery_());
    TestController pending;
    esp32_ble_tracker::ESP32BLETracker pending_tracker;
    prepare(pending, pending_tracker, 4, 120);
    assert(pending.mesh_key_ == key && pending.discovery_.count == 1);
    assert(!pending.discovery_.bulbs[0].claimed && !pending.mesh_key_confirmed_);
    // A late duplicate cannot renew the original deadline.
    pending.loop(); // Initialize the radio deadline before advancing simulated time.
    test_now += 119000;
    round(pending, pending_tracker, factory);
    test_now += 2000;
    pending.loop();
    assert(pending.discovery_stopped_ && !pending.discovery_.bulbs[0].claimed);

    // Partial factory confirmation remains resumable after timeout and reboot.
    test_preferences.clear();
    TestController partial;
    esp32_ble_tracker::ESP32BLETracker partial_tracker;
    prepare(partial, partial_tracker, 2);
    partial.set_discovery(&partial_tracker, 2, 1);
    auto second_factory = factory;
    second_factory[4]++;
    partial.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(partial, factory);
    receive(partial, second_factory);
    receive(partial, heartbeat(partial.mesh_key_, 1));
    const auto confirmed = partial.discovery_.bulbs[0];
    test_now += 2000;
    partial.finish_discovery_round_();
    assert(pref.load(&saved) && saved.phase == DiscoveryPhase::FACTORY);
    assert(saved.bulbs[0].claimed && !saved.bulbs[1].claimed);
    assert(partial.ready());
    partial.discovery_io_ = TestController::DiscoveryIO::REST;
    for (int step = 0; step < 100; step++) { test_now += 10; partial.loop(); }
    assert(partial_tracker.starts == 0); // bounded stop, not continuous retries
    TestController partial_reboot;
    esp32_ble_tracker::ESP32BLETracker partial_reboot_tracker;
    prepare(partial_reboot, partial_reboot_tracker, 2);
    assert(partial_reboot.discovery_.phase == DiscoveryPhase::FACTORY);
    assert(partial_reboot.mesh_key_ == partial.mesh_key_);
    // Even a factory identity for a confirmed bulb must never trigger SET_KEY.
    partial_reboot.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(partial_reboot, factory);
    partial_reboot.discovery_io_ = TestController::DiscoveryIO::SEND;
    for (int step = 0; step < 4; step++) {
        partial_reboot.clear_queue();
        partial_reboot.send_discovery_round_();
        const auto &packet = partial_reboot.queue_.front().data;
        std::vector<uint8_t> rf(15, 0);
        rf.insert(rf.end(), packet.begin(), packet.end());
        WhiteningContext ctx;
        whitening_init(0x25, ctx);
        whitening_encode(rf, ctx);
        assert((((rf[21] ^ DEFAULT_ENCRYPT_KEY[0]) >> 4) & 7) != 2);
    }
    partial_reboot.clear_queue();
    round(partial_reboot, partial_reboot_tracker, heartbeat(partial.mesh_key_, 2));
    assert(partial_reboot.ready() && partial_reboot.discovery_.phase == DiscoveryPhase::DONE);
    assert(partial_reboot.discovery_.bulbs[1].claimed);
    assert(partial_reboot.discovery_.bulbs[0].did == confirmed.did);
    assert(partial_reboot.discovery_.bulbs[0].light_id == confirmed.light_id);
    assert(partial_reboot.discovery_.bulbs[0].claimed == confirmed.claimed);

    // A resumed enumeration must not duplicate previously confirmed addresses.
    pending.discovery_.phase = DiscoveryPhase::ENUMERATE;
    pending.discovery_.count = 1;
    pending.discovery_.bulbs[0].light_id = 1;
    pending.discovery_.bulbs[0].claimed = 1;
    pending.probe_id_ = 1;
    pending.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(pending, heartbeat(key, 1));
    assert(pending.discovery_.count == 1);

    // Even an exhausted legacy checkpoint becomes retained and never starts over.
    pending.clear_queue();
    pending.discovery_.phase = DiscoveryPhase::RECOVERY;
    pending.discovery_.candidate = 10000;
    assert(pending.save_discovery_());
    TestController exhausted;
    esp32_ble_tracker::ESP32BLETracker exhausted_tracker;
    prepare(exhausted, exhausted_tracker);
    assert(exhausted.discovery_.phase == DiscoveryPhase::RETAINED);

    assert(!exhausted.apply_mesh_key("invalid!"));
    assert(exhausted.apply_mesh_key("31323334"));
    assert(exhausted.mesh_key_ == app_mesh_key(1234));
    assert(exhausted.discovery_.phase == DiscoveryPhase::ENUMERATE);
    assert(pref.load(&saved) && saved.runtime_override && saved.key == app_mesh_key(1234));

    // Replacing a key during a scan must restart at ID 1, not finish an old round.
    exhausted.discovery_io_ = TestController::DiscoveryIO::SCAN;
    assert(exhausted.apply_mesh_key("31323334"));
    exhausted.on_scan_end();
    exhausted.loop();
    exhausted.loop();
    assert(exhausted.probe_id_ == 1);

    test_storage_ok = false;
    assert(!exhausted.apply_mesh_key("31323335"));
    assert(exhausted.mesh_key_ == app_mesh_key(1234));
    test_storage_ok = true;

    // Persisted key wins when a later configuration supplies a different key.
    TestController reflashed;
    reflashed.set_mesh_key(app_mesh_key(5678));
    reflashed.set_preference_key(1);
    reflashed.setup();
    assert(reflashed.mesh_key_ == app_mesh_key(1234));

    // A radio API failure must not discard a pending identity or its key.
    test_preferences.clear();
    TestController radio_failure;
    esp32_ble_tracker::ESP32BLETracker failure_tracker;
    prepare(radio_failure, failure_tracker);
    const auto radio_key = radio_failure.mesh_key_;
    radio_failure.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(radio_failure, factory);
    radio_failure.discovery_io_ = TestController::DiscoveryIO::SEND;
    test_advertise_result = 1;
    run_quietly(radio_failure, failure_tracker, 1000);
    test_advertise_result = ESP_OK;
    assert(radio_failure.discovery_failed_ && radio_failure.discovery_.count == 1);
    assert(radio_failure.mesh_key_ == radio_key);
    assert(pref.load(&saved) && saved.count == 1 && saved.key == radio_key && !saved.bulbs[0].claimed);

    // Async scan cleanup is not a full enumeration listen window; retry the ID.
    for (bool fail_start : {true, false}) {
        test_preferences.clear();
        TestController scanner_failure;
        esp32_ble_tracker::ESP32BLETracker scanner_failure_tracker;
        prepare(scanner_failure, scanner_failure_tracker);
        assert(scanner_failure.apply_mesh_key("31323334"));
        scanner_failure_tracker.fail_start = fail_start;
        scanner_failure_tracker.fail_stop = !fail_start;
        run_quietly(scanner_failure, scanner_failure_tracker, 5000);
        assert(scanner_failure_tracker.starts == 1);
        assert(scanner_failure.probe_id_ == 1 && scanner_failure.discovery_failed_);
        assert(pref.load(&saved) && saved.phase == DiscoveryPhase::ENUMERATE);
    }

    // The factory deadline is wall-clock time even when all scan starts fail.
    test_preferences.clear();
    TestController timeout_failure;
    esp32_ble_tracker::ESP32BLETracker timeout_tracker;
    prepare(timeout_failure, timeout_tracker);
    timeout_failure.set_discovery(&timeout_tracker, 4, 1);
    timeout_tracker.fail_start = true;
    const auto timeout_start = test_now;
    while (test_now - timeout_start < 1000) {
        test_now += 10;
        timeout_failure.loop();
        timeout_tracker.tick(timeout_failure);
    }
    assert(timeout_failure.discovery_.phase == DiscoveryPhase::FACTORY);
    test_now += 10;
    timeout_failure.loop();
    timeout_tracker.tick(timeout_failure);
    assert(timeout_failure.discovery_.phase == DiscoveryPhase::FAILED);
    timeout_tracker.fail_start = false;
    const auto timeout_ads = test_advertisements.size();
    run_quietly(timeout_failure, timeout_tracker, 20000);
    assert(timeout_failure.discovery_.candidate == 0 && test_advertisements.size() == timeout_ads);

    // Expiring in the middle of a valid factory scan must not consume key 0.
    test_preferences.clear();
    TestController crossing;
    esp32_ble_tracker::ESP32BLETracker crossing_tracker;
    prepare(crossing, crossing_tracker);
    crossing.set_discovery(&crossing_tracker, 4, 1);
    while (!crossing_tracker.scanning) {
        test_now += 10;
        crossing.loop();
        crossing_tracker.tick(crossing);
    }
    test_now += 1000;
    crossing.loop();
    crossing_tracker.tick(crossing);
    assert(crossing.discovery_.phase == DiscoveryPhase::FAILED);
    for (int step = 0; step < 50; step++) {
        test_now += 10;
        crossing.loop();
        crossing_tracker.tick(crossing);
        if (crossing.discovery_io_ == TestController::DiscoveryIO::REST) break;
    }
    assert(crossing.discovery_.candidate == 0);

    // A pending identity at the deadline stays pending, including on scanner failure.
    test_preferences.clear();
    TestController pending_timeout;
    esp32_ble_tracker::ESP32BLETracker pending_timeout_tracker;
    prepare(pending_timeout, pending_timeout_tracker);
    pending_timeout.set_discovery(&pending_timeout_tracker, 4, 1);
    pending_timeout.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(pending_timeout, factory);
    pending_timeout.discovery_io_ = TestController::DiscoveryIO::SEND;
    pending_timeout_tracker.fail_start = true;
    for (int step = 0; step < 2500; step++) {
        test_now += 10;
        pending_timeout.loop();
        pending_timeout_tracker.tick(pending_timeout);
    }
    assert(pending_timeout.discovery_.phase == DiscoveryPhase::FACTORY);
    assert(pending_timeout.discovery_.count == 1 && !pending_timeout.discovery_.bulbs[0].claimed);
    assert(pref.load(&saved) && saved.phase == DiscoveryPhase::FACTORY && saved.count == 1);
    assert(pending_timeout_tracker.starts == 1 && !pending_timeout.ready());

    // One failed scan must not prevent later factory onboarding.
    test_preferences.clear();
    TestController transient;
    esp32_ble_tracker::ESP32BLETracker transient_tracker;
    prepare(transient, transient_tracker, 1);
    transient.set_discovery(&transient_tracker, 1, 30);
    transient_tracker.fail_start = true;
    while (!transient.discovery_failed_) {
        test_now += 10;
        transient.loop();
        transient_tracker.tick(transient);
    }
    transient_tracker.fail_start = false;
    for (int step = 0; step < 2000 && transient.discovery_.count == 0; step++) {
        test_now += 10;
        transient.loop();
        transient_tracker.tick(transient);
        if (transient_tracker.scanning) receive(transient, factory);
    }
    assert(transient.discovery_.count == 1);
    round(transient, transient_tracker, heartbeat(transient.mesh_key_, 1));
    assert(transient.ready() && transient.discovery_.bulbs[0].claimed);

    // The listen window starts on confirmed scan-start, not the scan request.
    test_preferences.clear();
    TestController delayed_scan;
    esp32_ble_tracker::ESP32BLETracker delayed_tracker;
    prepare(delayed_scan, delayed_tracker);
    assert(delayed_scan.apply_mesh_key("31323334"));
    delayed_tracker.start_delay_ms = 300;
    round(delayed_scan, delayed_tracker);
    assert(delayed_scan.probe_id_ == 2 && !delayed_scan.discovery_failed_);
    assert(test_now - delayed_tracker.requested_at >= 500);

    // An early scan-end cannot become a full listen window during later cleanup.
    test_preferences.clear();
    TestController short_scan;
    esp32_ble_tracker::ESP32BLETracker short_tracker;
    prepare(short_scan, short_tracker);
    assert(short_scan.apply_mesh_key("31323334"));
    while (!short_tracker.scanning) {
        test_now += 10;
        short_scan.loop();
        short_tracker.tick(short_scan);
    }
    test_now += 20;
    short_tracker.scanning = false;
    short_scan.on_scan_end();
    test_now += 1000; // application loop stalled after the early end callback
    for (int step = 0; step < 10; step++) {
        short_scan.loop();
        short_tracker.tick(short_scan);
        test_now += 10;
    }
    assert(short_scan.discovery_failed_ && short_scan.probe_id_ == 1);

    // Boot restoration bookkeeping is independent of transport readiness.
    test_preferences.clear();
    TestController light_boot;
    esp32_ble_tracker::ESP32BLETracker light_boot_tracker;
    prepare(light_boot, light_boot_tracker);
    FastconLight boot_group(0), boot_single(1);
    boot_group.set_group_id(0);
    boot_group.set_controller(&light_boot);
    boot_single.set_controller(&light_boot);
    light::LightState group_state, single_state;
    group_state.output = &boot_group;
    single_state.output = &boot_single;
    boot_group.setup_state(&group_state);
    boot_single.setup_state(&single_state);
    single_state.current_values.green = 0;
    single_state.current_values.blue = 0;
    boot_group.write_state(&group_state);
    boot_single.write_state(&single_state);
    assert(light_boot.is_queue_empty());
    light_boot.discovery_.phase = DiscoveryPhase::DONE;
    group_state.current_values.state = true;
    group_state.remote_values = group_state.current_values;
    boot_group.write_state(&group_state);
    assert(light_boot.get_queue_size() == 1); // the FIRST post-discovery request
    light_boot.clear_queue();
    single_state.current_values.state = true;
    single_state.current_values.red = 0;
    single_state.current_values.blue = 1;
    single_state.remote_values = single_state.current_values;
    boot_single.write_state(&single_state);
    assert(light_boot.get_queue_size() == 1);
    std::vector<uint8_t> single_rf(15, 0);
    const auto &single_packet = light_boot.queue_.front().data;
    single_rf.insert(single_rf.end(), single_packet.begin(), single_packet.end());
    WhiteningContext single_ctx;
    whitening_init(0x25, single_ctx);
    whitening_encode(single_rf, single_ctx);
    assert((single_rf[25] ^ light_boot.mesh_key_[0]) == 0x72); // new color, not short ON

    // Reserved addresses confirm the mesh key without consuming discovery slots.
    for (bool runtime_override : {false, true}) {
        test_preferences.clear();
        TestController reserved;
        esp32_ble_tracker::ESP32BLETracker reserved_tracker;
        FastconLight reserved_light(1), unbound_slot(0);
        reserved_light.set_controller(&reserved);
        unbound_slot.set_controller(&reserved);
        unbound_slot.set_slot(1);
        reserved.register_light(&reserved_light);
        reserved.register_light(&unbound_slot);
        prepare(reserved, reserved_tracker);
        light::LightState reserved_state;
        reserved_light.setup_state(&reserved_state);
        reserved_light.write_state(&reserved_state); // boot restoration during discovery
        const auto recovered_key = app_mesh_key(1234);
        if (runtime_override)
            assert(reserved.apply_mesh_key("31323334"));
        else {
            reserved.discovery_.phase = DiscoveryPhase::ENUMERATE;
            reserved.discovery_.key = recovered_key;
            reserved.mesh_key_ = recovered_key;
        }
        for (int step = 0; step < 16; step++)
            round(reserved, reserved_tracker, heartbeat(recovered_key, 1));
        assert(reserved.discovery_.count == 0 && unbound_slot.get_light_id() == 0 && unbound_slot.warning);
        assert(reserved.discovery_.phase == DiscoveryPhase::DONE && reserved.ready());
        reserved.clear_queue();
        reserved_state.current_values.state = true;
        reserved_state.remote_values = reserved_state.current_values;
        reserved_light.write_state(&reserved_state);
        assert(reserved.get_queue_size() == 1); // explicit entities remain usable
        TestController reserved_reboot;
        esp32_ble_tracker::ESP32BLETracker reserved_reboot_tracker;
        prepare(reserved_reboot, reserved_reboot_tracker);
        assert(reserved_reboot.ready() && reserved_reboot.discovery_.count == 0);
        assert(reserved_reboot.mesh_key_ == recovered_key);
    }

    // A failed first confirmation rolls back the enumeration insertion, so a
    // later valid reply after storage recovery can claim and persist the slot.
    test_preferences.clear();
    TestController write_retry;
    esp32_ble_tracker::ESP32BLETracker write_retry_tracker;
    FastconLight write_retry_slot(0);
    write_retry_slot.set_slot(1);
    write_retry_slot.set_controller(&write_retry);
    write_retry.register_light(&write_retry_slot);
    prepare(write_retry, write_retry_tracker);
    assert(write_retry.apply_mesh_key("31323334"));
    const auto write_retry_key = write_retry.mesh_key_;
    write_retry.discovery_io_ = TestController::DiscoveryIO::SCAN;
    test_storage_ok = false;
    receive(write_retry, heartbeat(write_retry_key, 1));
    write_retry.finish_discovery_round_();
    assert(write_retry.discovery_failed_ && write_retry.discovery_.count == 0);
    test_storage_ok = true;
    // Model the controller's normal storage-recovery retry boundary.
    write_retry.discovery_failed_ = false;
    write_retry.failure_reported_ = false;
    write_retry.discovery_io_ = TestController::DiscoveryIO::SCAN;
    write_retry.send_discovery_round_(); // next round resets the per-round heartbeat guard
    receive(write_retry, heartbeat(write_retry_key, 1));
    receive(write_retry, heartbeat(write_retry_key, 1));
    write_retry.finish_discovery_round_();
    assert(write_retry.discovery_.count == 1 && write_retry.discovery_.bulbs[0].claimed);
    assert(write_retry_slot.get_light_id() == 1);
    assert(pref.load(&saved) && saved.count == 1 && saved.bulbs[0].claimed);
    for (int probe = 0; probe < 16; probe++) write_retry.finish_discovery_round_();
    assert(write_retry.ready());
    TestController write_retry_reboot;
    esp32_ble_tracker::ESP32BLETracker write_retry_reboot_tracker;
    FastconLight write_retry_reboot_slot(0);
    write_retry_reboot_slot.set_slot(1);
    write_retry_reboot_slot.set_controller(&write_retry_reboot);
    write_retry_reboot.register_light(&write_retry_reboot_slot);
    prepare(write_retry_reboot, write_retry_reboot_tracker);
    assert(write_retry_reboot.ready() && write_retry_reboot_slot.get_light_id() == 1);

    // A delayed ID-2 heartbeat during probe 1 must be retained and persisted;
    // finishing the remaining probes may not leave DONE with zero claimed slots.
    test_preferences.clear();
    TestController delayed_id;
    esp32_ble_tracker::ESP32BLETracker delayed_id_tracker;
    FastconLight delayed_slot(0);
    delayed_slot.set_slot(1);
    delayed_slot.set_controller(&delayed_id);
    delayed_id.register_light(&delayed_slot);
    prepare(delayed_id, delayed_id_tracker);
    assert(delayed_id.apply_mesh_key("31323334"));
    delayed_id.discovery_io_ = TestController::DiscoveryIO::SCAN;
    delayed_id.probe_id_ = 1;
    receive(delayed_id, heartbeat(delayed_id.mesh_key_, 2));
    delayed_id.finish_discovery_round_();
    assert(delayed_id.discovery_.count == 1 && delayed_id.discovery_.bulbs[0].light_id == 2);
    assert(delayed_id.discovery_.bulbs[0].claimed && delayed_slot.get_light_id() == 2);
    assert(pref.load(&saved) && saved.bulbs[0].light_id == 2 && saved.bulbs[0].claimed);
    for (int probe = 0; probe < 16; probe++) delayed_id.finish_discovery_round_();
    assert(delayed_id.discovery_.phase == DiscoveryPhase::DONE);
    assert(delayed_slot.get_light_id() == 2);
    TestController delayed_reboot;
    esp32_ble_tracker::ESP32BLETracker delayed_reboot_tracker;
    FastconLight delayed_reboot_slot(0);
    delayed_reboot_slot.set_slot(1);
    delayed_reboot_slot.set_controller(&delayed_reboot);
    delayed_reboot.register_light(&delayed_reboot_slot);
    prepare(delayed_reboot, delayed_reboot_tracker);
    assert(delayed_reboot.ready() && delayed_reboot_slot.get_light_id() == 2);

    // A bulb installs the first SET_KEY but drops its unsolicited confirmation.
    // It responds only to a command addressed to its assigned ID under that key.
    test_preferences.clear();
    test_advertisements.clear();
    TestController lost_confirmation;
    esp32_ble_tracker::ESP32BLETracker lost_tracker;
    FastconLight lost_slot(0);
    lost_slot.set_slot(1);
    lost_slot.set_controller(&lost_confirmation);
    lost_confirmation.register_light(&lost_slot);
    prepare(lost_confirmation, lost_tracker, 1, 30);
    const auto original_key = lost_confirmation.mesh_key_;
    bool identity_sent = false, installed = false, addressed = false;
    uint8_t assigned = 0;
    size_t ad_index = 0;
    const auto lost_start = test_now;
    for (int step = 0; step < 3000 && !lost_confirmation.ready(); step++) {
        test_now += 10;
        lost_confirmation.loop();
        lost_tracker.tick(lost_confirmation);
        while (ad_index < test_advertisements.size()) {
            const auto &ad = test_advertisements[ad_index++];
            assert(ad.size() == 31 && ad[3] == 27);
            std::vector<uint8_t> rf(15, 0);
            rf.insert(rf.end(), ad.begin() + 7, ad.end());
            WhiteningContext ctx;
            whitening_init(0x25, ctx);
            whitening_encode(rf, ctx);
            for (size_t i = 21; i < 25; i++) rf[i] ^= DEFAULT_ENCRYPT_KEY[i - 21];
            const auto type = (rf[21] >> 4) & 7;
            const auto &key = type == 2 ? DEFAULT_ENCRYPT_KEY : original_key;
            for (size_t i = 25; i < 37; i++) rf[i] ^= key[(i - 25) & 3];
            if (type == 2 && !installed) {
                assert(std::equal(rf.begin() + 25, rf.begin() + 31, factory.begin() + 4));
                assigned = rf[31];
                assert(assigned == 1 && rf[32] == 1);
                assert(std::equal(rf.begin() + 33, rf.begin() + 37, original_key.begin()));
                installed = true;
            } else if (type == 5 && installed && rf[25] == 0x22 && rf[26] == assigned &&
                       rf[23] == original_key[3]) {
                uint8_t checksum = 0;
                for (size_t i = 21; i < 37; i++) if (i != 24) checksum += rf[i];
                assert(checksum == rf[24]);
                addressed = true;
            }
        }
        if (lost_tracker.scanning) {
            if (!identity_sent) {
                receive(lost_confirmation, factory);
                identity_sent = true;
            } else if (addressed) {
                receive(lost_confirmation, heartbeat(original_key, assigned));
            }
        }
    }
    assert(test_now - lost_start < 30000);
    assert(installed && addressed && lost_confirmation.ready());
    assert(lost_confirmation.mesh_key_ == original_key && lost_slot.get_light_id() == assigned);
    assert(lost_confirmation.discovery_.bulbs[0].claimed);
    assert(pref.load(&saved) && saved.key == original_key && saved.bulbs[0].light_id == assigned && saved.bulbs[0].claimed);

    // A restored pending bulb identifies itself by its saved advertiser MAC but
    // reports a different number. Only a same-key heartbeat may schedule repair.
    test_preferences.clear();
    TestController repair_seed;
    esp32_ble_tracker::ESP32BLETracker repair_seed_tracker;
    prepare(repair_seed, repair_seed_tracker, 1, 120);
    repair_seed.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(repair_seed, factory, 0x112233445566ULL);
    const auto repair_key = repair_seed.mesh_key_;
    TestController repair;
    esp32_ble_tracker::ESP32BLETracker repair_tracker;
    FastconLight repair_slot(0);
    repair_slot.set_slot(1);
    repair_slot.set_controller(&repair);
    repair.register_light(&repair_slot);
    prepare(repair, repair_tracker, 1, 120);
    repair.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(repair, heartbeat(repair_key, 7), 0x998877665544ULL);
    receive(repair, heartbeat(app_mesh_key(1234), 7), 0x112233445566ULL);
    auto bad_repair_heartbeat = heartbeat(repair_key, 7);
    const uint8_t bad_safe = repair_key[3] == 0x55 ? 0x56 : 0x55;
    const uint8_t old_sum = bad_repair_heartbeat[3] ^ DEFAULT_ENCRYPT_KEY[3];
    bad_repair_heartbeat[2] ^= repair_key[3] ^ bad_safe;
    bad_repair_heartbeat[3] ^= old_sum ^ static_cast<uint8_t>(old_sum - repair_key[3] + bad_safe);
    receive(repair, bad_repair_heartbeat, 0x112233445566ULL);
    assert(!repair.repair_seen_[0]);
    for (int step = 0; step < 4; step++) {
        repair.clear_queue();
        repair.send_discovery_round_();
        std::vector<uint8_t> rf(15, 0);
        const auto &packet = repair.queue_.front().data;
        rf.insert(rf.end(), packet.begin(), packet.end());
        WhiteningContext ctx;
        whitening_init(0x25, ctx);
        whitening_encode(rf, ctx);
        assert((((rf[21] ^ DEFAULT_ENCRYPT_KEY[0]) >> 4) & 7) != 2);
    }
    receive(repair, heartbeat(repair_key, 7), 0x112233445566ULL);
    unsigned repair_count = 0, repair_probes = 0;
    for (int step = 0; step < 32; step++) {
        repair.clear_queue();
        repair.send_discovery_round_();
        std::vector<uint8_t> rf(15, 0);
        const auto &packet = repair.queue_.front().data;
        rf.insert(rf.end(), packet.begin(), packet.end());
        WhiteningContext ctx;
        whitening_init(0x25, ctx);
        whitening_encode(rf, ctx);
        const auto type = ((rf[21] ^ DEFAULT_ENCRYPT_KEY[0]) >> 4) & 7;
        if (type == 2) {
            repair_count++;
            assert((rf[23] ^ DEFAULT_ENCRYPT_KEY[2]) == repair_key[3]);
            for (size_t i = 25; i < 37; i++) rf[i] ^= repair_key[(i - 25) & 3];
            assert(std::equal(rf.begin() + 25, rf.begin() + 31, factory.begin() + 4));
            assert(rf[31] == 1 && rf[32] == 1);
            assert(std::equal(rf.begin() + 33, rf.begin() + 37, repair_key.begin()));
        } else if (type == 5) repair_probes++;
        receive(repair, heartbeat(repair_key, 7), 0x112233445566ULL);
    }
    assert(repair_count == 3 && repair_probes >= 3);
    receive(repair, heartbeat(repair_key, 1), 0x112233445566ULL);
    assert(repair.discovery_.bulbs[0].claimed && repair_slot.get_light_id() == 1);
    assert(pref.load(&saved) && saved.bulbs[0].claimed && saved.key == repair_key);

    // Shared advertiser MAC cannot attribute a heartbeat to either DID. Both
    // restored pending identities may be repaired, but each packet is DID-addressed
    // and each has its own retry budget.
    test_preferences.clear();
    TestController shared_seed;
    esp32_ble_tracker::ESP32BLETracker shared_seed_tracker;
    prepare(shared_seed, shared_seed_tracker, 2, 120);
    shared_seed.discovery_io_ = TestController::DiscoveryIO::SCAN;
    auto shared_second = factory;
    shared_second[4]++;
    constexpr uint64_t shared_mac = 0x112233445566ULL;
    receive(shared_seed, factory, shared_mac);
    receive(shared_seed, shared_second, shared_mac);
    const auto shared_saved = shared_seed.discovery_;
    FastconMacSensor shared_sensor;
    shared_sensor.set_controller(&shared_seed);
    shared_sensor.refresh();
    assert(shared_sensor.state == "1: 70:e7:f2:72:70:e8 (pending)\n2: 70:e7:f2:72:70:e9 (pending)");
    assert(shared_saved.count == 2 && shared_saved.bulbs[0].light_id == 1 &&
           shared_saved.bulbs[1].light_id == 2);
    TestController shared_repair;
    esp32_ble_tracker::ESP32BLETracker shared_repair_tracker;
    prepare(shared_repair, shared_repair_tracker, 2, 120);
    shared_repair.loop(); // initialize the factory timeout
    shared_repair.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(shared_repair, heartbeat(shared_saved.key, 7), shared_mac);
    assert(shared_repair.repair_seen_[0] && shared_repair.repair_seen_[1]);
    unsigned attempts[2] = {}, probes_after_budget[2] = {};
    for (int step = 0; step < 64; step++) {
        shared_repair.clear_queue();
        shared_repair.send_discovery_round_();
        assert(shared_repair.queue_.size() == 1);
        std::vector<uint8_t> rf(15, 0);
        const auto &packet = shared_repair.queue_.front().data;
        rf.insert(rf.end(), packet.begin(), packet.end());
        WhiteningContext ctx;
        whitening_init(0x25, ctx);
        whitening_encode(rf, ctx);
        for (size_t i = 21; i < 25; i++) rf[i] ^= DEFAULT_ENCRYPT_KEY[i - 21];
        const auto type = (rf[21] >> 4) & 7;
        if (type == 2 || type == 5) {
            for (size_t i = 25; i < 37; i++) rf[i] ^= shared_saved.key[(i - 25) & 3];
            if (type == 2) {
                const auto id = rf[31];
                assert(id >= 1 && id <= 2 && rf[32] == 1 && rf[23] == shared_saved.key[3]);
                assert(std::equal(rf.begin() + 25, rf.begin() + 31, shared_saved.bulbs[id - 1].did.begin()));
                assert(std::equal(rf.begin() + 33, rf.begin() + 37, shared_saved.key.begin()));
                assert(++attempts[id - 1] <= 3);
            } else {
                assert(rf[25] == 0x22 && rf[26] >= 1 && rf[26] <= 2);
                if (attempts[rf[26] - 1] == 3) probes_after_budget[rf[26] - 1]++;
            }
        }
        receive(shared_repair, heartbeat(shared_saved.key, 7), shared_mac);
    }
    assert(attempts[0] == 3 && attempts[1] == 3);
    assert(shared_repair.repair_attempts_[0] == 3 && shared_repair.repair_attempts_[1] == 3);
    assert(probes_after_budget[0] > 0 && probes_after_budget[1] > 0);
    assert(shared_repair.mesh_key_ == shared_saved.key && shared_repair.discovery_.count == 2);
    for (int i = 0; i < 2; i++) {
        const auto &bulb = shared_repair.discovery_.bulbs[i];
        assert(!bulb.claimed && bulb.did == shared_saved.bulbs[i].did &&
               bulb.light_id == shared_saved.bulbs[i].light_id && bulb.mac == shared_mac);
    }
    shared_repair.clear_queue();
    shared_repair.discovery_io_ = TestController::DiscoveryIO::REST;
    test_now += 121000;
    shared_repair.loop();
    assert(shared_repair.discovery_stopped_);
    assert(pref.load(&saved) && saved.count == 2 && !saved.bulbs[0].claimed && !saved.bulbs[1].claimed);

    // A differently addressed confirmation changes status, not the saved DID;
    // both identities and statuses survive the next controller restart.
    global_preferences->make_preference<DiscoveryRecord>(1, true).save(&shared_saved);
    TestController shared_confirmed;
    esp32_ble_tracker::ESP32BLETracker confirmed_tracker;
    prepare(shared_confirmed, confirmed_tracker, 2, 120);
    shared_confirmed.discovery_io_ = TestController::DiscoveryIO::SCAN;
    receive(shared_confirmed, heartbeat(shared_saved.key, 1), 0x998877665544ULL);
    assert(shared_confirmed.discovery_.bulbs[0].claimed && shared_confirmed.discovery_.bulbs[0].mac == 0x998877665544ULL);
    shared_sensor.set_controller(&shared_confirmed);
    shared_sensor.refresh();
    assert(shared_sensor.state == "1: 70:e7:f2:72:70:e8 (claimed)\n2: 70:e7:f2:72:70:e9 (pending)");
    TestController restored_shared;
    esp32_ble_tracker::ESP32BLETracker restored_shared_tracker;
    prepare(restored_shared, restored_shared_tracker, 2, 120);
    shared_sensor.set_controller(&restored_shared);
    shared_sensor.refresh();
    assert(shared_sensor.state == "1: 70:e7:f2:72:70:e8 (claimed)\n2: 70:e7:f2:72:70:e9 (pending)");

    // Duplicate factory identities cannot extend the timeout; pending key and
    // identity remain persisted and radio rounds stop at expiry.
    test_preferences.clear();
    TestController bounded;
    esp32_ble_tracker::ESP32BLETracker bounded_tracker;
    prepare(bounded, bounded_tracker, 1, 1);
    const auto bounded_key = bounded.mesh_key_;
    unsigned bounded_scans = 0;
    for (int step = 0; step < 1000 && !bounded.discovery_stopped_; step++) {
        test_now += 10;
        bounded.loop();
        bounded_tracker.tick(bounded);
        if (bounded_tracker.scanning) {
            bounded_scans++;
            receive(bounded, factory);
        }
        if (bounded.discovery_io_ == TestController::DiscoveryIO::STOPPING && !bounded_tracker.scanning)
            bounded.on_scan_end();
    }
    assert(bounded.discovery_stopped_);
    assert(bounded_tracker.starts < 20);
    assert(bounded.discovery_.phase == DiscoveryPhase::FACTORY && bounded.discovery_.count == 1);
    assert(bounded.discovery_.key == bounded_key && bounded.discovery_.bulbs[0].did[0] != 0);
    assert(pref.load(&saved) && saved.key == bounded_key && saved.count == 1 && !saved.bulbs[0].claimed);
    const auto scans_at_expiry = bounded_scans;
    for (int step = 0; step < 100; step++) {
        test_now += 10;
        bounded.loop();
        bounded_tracker.tick(bounded);
    }
    assert(bounded_scans == scans_at_expiry);

    // The primary four-bulb case: one controller key, four distinct identities
    // and four unique numbers, even if the advertiser address is reused/changes.
    test_preferences.clear();
    TestController four;
    esp32_ble_tracker::ESP32BLETracker four_tracker;
    std::array<FastconLight, 4> slots{FastconLight(0), FastconLight(0), FastconLight(0), FastconLight(0)};
    for (size_t i = 0; i < slots.size(); i++) {
        slots[i].set_slot(i + 1);
        slots[i].set_controller(&four);
        four.register_light(&slots[i]);
    }
    prepare(four, four_tracker);
    const auto shared_key = four.mesh_key_;
    four.discovery_io_ = TestController::DiscoveryIO::SCAN;
    for (uint8_t i = 0; i < 4; i++) {
        auto identity = factory;
        identity[4] += i;
        if (i % 2) identity.insert(identity.begin(), {0xf0, 0xff});
        receive(four, identity);
        receive(four, identity); // repeated identity never consumes another slot
    }
    assert(four.discovery_.phase == DiscoveryPhase::FACTORY);
    assert(four.mesh_key_ == shared_key);
    assert(four.discovery_.count == 4);
    unsigned keyed_ids = 0;
    for (int step = 0; step < 8; step++) {
        four.clear_queue();
        four.send_discovery_round_();
        assert(four.queue_.size() == 1);
        std::vector<uint8_t> rf(15, 0);
        const auto &packet = four.queue_.front().data;
        rf.insert(rf.end(), packet.begin(), packet.end());
        WhiteningContext ctx;
        whitening_init(0x25, ctx);
        whitening_encode(rf, ctx);
        for (size_t i = 21; i < 37; i++) rf[i] ^= DEFAULT_ENCRYPT_KEY[(i - 21) & 3];
        if (((rf[21] >> 4) & 7) != 2) continue;
        const uint8_t id = rf[31];
        assert(id >= 1 && id <= 4 && rf[32] == 1);
        assert(std::equal(rf.begin() + 25, rf.begin() + 31, four.discovery_.bulbs[id - 1].did.begin()));
        assert(std::equal(rf.begin() + 33, rf.begin() + 37, shared_key.begin()));
        keyed_ids |= 1 << (id - 1);
    }
    assert(keyed_ids == 0x0f); // per-bulb MAC + number, one shared new key
    // Each of four pending identities alternates independently; a global toggle
    // would starve some bulbs when round-robin cardinality is even.
    unsigned probed_ids = 0, retried_ids = 0;
    for (int step = 0; step < 16; step++) {
        four.clear_queue();
        four.send_discovery_round_();
        std::vector<uint8_t> rf(15, 0);
        const auto &packet = four.queue_.front().data;
        rf.insert(rf.end(), packet.begin(), packet.end());
        WhiteningContext ctx;
        whitening_init(0x25, ctx);
        whitening_encode(rf, ctx);
        const auto type = ((rf[21] ^ DEFAULT_ENCRYPT_KEY[0]) >> 4) & 7;
        if (type == 2) {
            const auto id = rf[31] ^ DEFAULT_ENCRYPT_KEY[2];
            assert(id >= 1 && id <= 4);
            retried_ids |= 1 << (id - 1);
        } else if (type == 5) {
            assert((rf[25] ^ shared_key[0]) == 0x22);
            const auto id = rf[26] ^ shared_key[1];
            assert(id >= 1 && id <= 4);
            probed_ids |= 1 << (id - 1);
        }
    }
    assert(probed_ids == 0x0f && retried_ids == 0x0f);
    four.clear_queue();
    for (uint8_t i = 0; i < 4; i++) {
        assert(four.discovery_.bulbs[i].light_id == i + 1);
        receive(four, heartbeat(shared_key, i + 1), 100 + i);
    }
    four.finish_discovery_round_();
    assert(four.ready());
    for (uint8_t i = 0; i < 4; i++) assert(slots[i].get_light_id() == i + 1);

    // Drive four-bulb onboarding only through timed loop(), advertisements and
    // scanner callbacks. Simulated bulbs install a key only after real SET_KEY.
    test_preferences.clear();
    test_advertisements.clear();
    TestController timed;
    esp32_ble_tracker::ESP32BLETracker timed_tracker;
    std::array<FastconLight, 4> timed_slots{FastconLight(0), FastconLight(0), FastconLight(0), FastconLight(0)};
    for (uint8_t i = 0; i < 4; i++) {
        timed_slots[i].set_slot(i + 1);
        timed_slots[i].set_controller(&timed);
        timed.register_light(&timed_slots[i]);
    }
    FastconLight timed_group(0);
    timed_group.set_group_id(0);
    timed_group.set_controller(&timed);
    light::LightState timed_group_state;
    timed_group.setup_state(&timed_group_state);
    prepare(timed, timed_tracker);
    timed.set_discovery(&timed_tracker, 4, 30);
    timed_group.write_state(&timed_group_state);
    std::array<unsigned, 4> set_keys{};
    std::array<uint8_t, 4> assigned_ids{};
    bool wake_seen = false;
    size_t processed_ads = 0;
    const auto onboarding_started = test_now;
    for (int step = 0; step < 5000 && !timed.ready(); step++) {
        test_now += 10;
        timed.loop();
        timed_tracker.tick(timed);
        while (processed_ads < test_advertisements.size()) {
            const auto &ad = test_advertisements[processed_ads++];
            assert(ad.size() == 31 && ad[3] == 27);
            std::vector<uint8_t> rf(15, 0);
            rf.insert(rf.end(), ad.begin() + 7, ad.end());
            WhiteningContext ctx;
            whitening_init(0x25, ctx);
            whitening_encode(rf, ctx);
            for (size_t i = 21; i < 37; i++) rf[i] ^= DEFAULT_ENCRYPT_KEY[(i - 21) & 3];
            const uint8_t type = (rf[21] >> 4) & 7;
            if (type == 0) wake_seen = true;
            if (type != 2) continue;
            const uint8_t bulb = rf[25] - factory[4];
            assert(bulb < 4 && wake_seen && set_keys[bulb]++ == 0);
            assigned_ids[bulb] = rf[31];
            assert(assigned_ids[bulb] == bulb + 1 && rf[32] == 1);
            assert(std::equal(rf.begin() + 33, rf.begin() + 37, timed.mesh_key_.begin()));
        }
        if (timed_tracker.scanning) {
            for (uint8_t i = 0; i < 4; i++) {
                if (set_keys[i]) receive(timed, heartbeat(timed.mesh_key_, assigned_ids[i]), 100 + i);
                else if (wake_seen) {
                    auto identity = factory;
                    identity[4] += i;
                    receive(timed, identity, 200 + i);
                }
            }
        }
    }
    assert(timed.ready() && timed.discovery_.phase == DiscoveryPhase::DONE);
    for (uint8_t i = 0; i < 4; i++)
        assert(set_keys[i] == 1 && timed_slots[i].get_light_id() == i + 1);
    timed.clear_queue();
    timed_group_state.current_values.state = true;
    timed_group_state.remote_values = timed_group_state.current_values;
    timed_group.write_state(&timed_group_state);
    assert(timed.get_queue_size() == 1); // first real group control after timed discovery
    std::cout << "Simulated timed four-bulb onboarding: " << test_now - onboarding_started
              << " ms; four SET_KEY installs and four confirmed slots\n";

    // State-bearing heartbeats adopt the bound slot's state without transmitting.
    TestController telemetry;
    esp32_ble_tracker::ESP32BLETracker telemetry_tracker;
    FastconLight telemetry_slot(0);
    light::LightState telemetry_state;
    telemetry_state.output = &telemetry_slot;
    telemetry_slot.setup_state(&telemetry_state);
    telemetry_slot.set_controller(&telemetry);
    telemetry_slot.set_slot(1);
    telemetry_slot.bind_slot(2);
    telemetry.register_light(&telemetry_slot);
    telemetry.set_discovery(&telemetry_tracker, 4, 30);
    telemetry.tracker_ = &telemetry_tracker;
    telemetry.mesh_key_ = {0x31, 0x32, 0x33, 0x34};
    telemetry.discovery_.phase = DiscoveryPhase::DONE;
    receive(telemetry, state_heartbeat(telemetry.mesh_key_, 2, 0xff, true));
    assert(telemetry_state.current_values.is_on());
    assert(telemetry_state.current_values.get_brightness() == 1.0f);
    telemetry_slot.write_state(&telemetry_state); // ESPHome's follow-up write must be suppressed
    assert(telemetry.is_queue_empty());
    receive(telemetry, state_heartbeat(telemetry.mesh_key_, 2, 0xff)); // equal-state frame is a no-op
    assert(telemetry_state.current_values.is_on());
    assert(telemetry_state.current_values.get_brightness() == 1.0f);
    assert(telemetry.is_queue_empty());
    receive(telemetry, state_heartbeat(telemetry.mesh_key_, 2, 0xbf));
    assert(telemetry_state.current_values.get_brightness() < 1.0f);
    telemetry_slot.write_state(&telemetry_state);
    assert(telemetry.is_queue_empty());
    receive(telemetry, state_heartbeat(telemetry.mesh_key_, 2, 0x00));
    assert(!telemetry_state.current_values.is_on());
    telemetry_slot.write_state(&telemetry_state);
    assert(telemetry.is_queue_empty());
    receive(telemetry, state_heartbeat(telemetry.mesh_key_, 7, 0xff));
    assert(!telemetry_state.current_values.is_on());
    assert(telemetry.is_queue_empty());

    // A telemetry mirror must not survive an unready write_state early-return.
    TestController leak;
    esp32_ble_tracker::ESP32BLETracker leak_tracker;
    FastconLight leak_slot(0);
    light::LightState leak_state;
    leak_state.output = &leak_slot;
    leak_slot.setup_state(&leak_state);
    leak_slot.set_controller(&leak);
    leak_slot.set_slot(1);
    leak_slot.bind_slot(2);
    leak.register_light(&leak_slot);
    leak.set_discovery(&leak_tracker, 4, 30);
    leak.tracker_ = &leak_tracker;
    leak.mesh_key_ = {0x31, 0x32, 0x33, 0x34};
    leak.discovery_.phase = DiscoveryPhase::ENUMERATE;
    leak.discovery_.count = 1;
    leak.discovery_.bulbs[0].light_id = 2;
    leak.discovery_.bulbs[0].claimed = 1;
    leak.discovery_io_ = TestController::DiscoveryIO::SCAN;
    assert(!leak.ready());
    receive(leak, state_heartbeat(leak.mesh_key_, 2, 0xff));
    assert(leak_state.current_values.is_on());
    leak_slot.write_state(&leak_state); // discovery's unready early-return
    assert(leak.is_queue_empty());
    leak.discovery_.phase = DiscoveryPhase::DONE;
    assert(leak.ready());
    leak_slot.write_state(&leak_state); // matching user write must not be eaten by stale mirror
    assert(!leak.is_queue_empty());

    // A restored DONE controller periodically listens only when it has claimed bulbs.
    TestController steady;
    esp32_ble_tracker::ESP32BLETracker steady_tracker;
    prepare(steady, steady_tracker, 4);
    steady.discovery_.phase = DiscoveryPhase::DONE;
    steady.discovery_stopped_ = false;
    steady.discovery_.count = 1;
    steady.discovery_.bulbs[0].light_id = 2;
    steady.discovery_.bulbs[0].claimed = 1;
    steady.discovery_io_ = TestController::DiscoveryIO::SEND;
    steady.loop(); // enter REST and begin its timer
    assert(steady_tracker.starts == 0);
    test_now += 9999;
    steady.loop();
    assert(steady_tracker.starts == 0);
    test_now += 1;
    steady.loop();
    assert(steady_tracker.starts == 1 && steady.discovery_io_ == TestController::DiscoveryIO::SCAN);
    steady_tracker.tick(steady); // confirm asynchronous scan start
    test_now += 200;
    steady.loop();
    assert(steady.discovery_io_ == TestController::DiscoveryIO::STOPPING);
    steady_tracker.tick(steady); // scan-stop completion calls on_scan_end()
    steady.loop();
    assert(steady.discovery_io_ == TestController::DiscoveryIO::REST);
    test_now += 9999;
    steady.loop();
    assert(steady_tracker.starts == 1);
    test_now += 1;
    steady.loop();
    assert(steady_tracker.starts == 2 && steady.discovery_io_ == TestController::DiscoveryIO::SCAN);

    test_preferences.clear();
    TestController no_claims;
    esp32_ble_tracker::ESP32BLETracker no_claims_tracker;
    prepare(no_claims, no_claims_tracker, 4);
    no_claims.discovery_.phase = DiscoveryPhase::DONE;
    no_claims.discovery_stopped_ = false;
    no_claims.discovery_io_ = TestController::DiscoveryIO::REST;
    no_claims.discovery_io_started_ = test_now;
    test_now += 20000;
    no_claims.loop();
    assert(no_claims_tracker.starts == 0);

    std::cout << "Discovery runtime tests passed\n";
}
