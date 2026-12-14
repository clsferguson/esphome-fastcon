# FastCon BLE lights for ESPHome

[![Compile](https://github.com/clsferguson/esphome-fastcon/actions/workflows/compile.yml/badge.svg)](https://github.com/clsferguson/esphome-fastcon/actions/workflows/compile.yml)

Control compatible BroadLink FastCon (brMesh) lights from Home Assistant through an ESP32. The ESP32 sends Bluetooth Low Energy advertisements directly to the lights. Home Assistant connects through the ESPHome native API. You don't need a Bluetooth proxy, MQTT broker or HACS integration.

This fork of [dennispg/esphome-fastcon](https://github.com/dennispg/esphome-fastcon) adds **Add light**, persistent light assignments and the ability to import an existing mesh. It supports individual lights, groups, brightness, RGB, white, color temperature and built-in flash and fade scenes.

**Pairing is experimental.** Bulb models vary. Some lights accept a new assignment but stay silent afterward. Others may refuse a new key if already paired. [Physical validation of the latest pairing changes](https://github.com/clsferguson/esphome-fastcon/issues/74) is still open. The similarly named brLight app can use a different protocol.

| What you want to do | Start here |
| --- | --- |
| Add a new bulb, or try a bulb with no known key | [Quick start](#quick-start) → [Add a light](#add-a-light) |
| Upgrade a working controller | [Back up and upgrade](#back-up-and-upgrade) |
| Move existing lights to a new ESP32 without changing their keys | [Restore a mesh](#restore-a-mesh) |
| Control known light numbers with a fixed key | [Fixed-key configuration](docs/configuration.md#fixed-key-configuration) |
| Run opposite red/green effects on two pairs of floods | [Four-flood example](examples/four-floods.yaml) and [group setup](#group-control) |
| Resolve a pending assignment or missed command | [Troubleshooting](#troubleshooting) and [diagnostic messages](docs/diagnostics.md) |

<a id="requirements"></a>
<a id="configuration"></a>

## Quick start

Use a Bluetooth-capable ESP32 and ESPHome 2026.3.0 or newer. The example targets a classic NodeMCU-32S with ESP-IDF. An ESP32-S3 is optional. The repository also includes [Arduino build configurations](tests/test-arduino-discovery.yaml).

For a new device, create a YAML file in ESPHome. Set `board` for your hardware. Supply `wifi_ssid`, `wifi_password`, `api_encryption_key` and `ota_password` in your local `secrets.yaml`. Use the native API encryption key and OTA password for your device. If ESPHome has already generated a working encrypted OTA block, keep it in place of the password block below. For an existing node, keep your network, API and OTA settings and merge the component sections into the existing YAML.

```yaml
esphome:
  name: fastcon-lights
  friendly_name: FastCon Lights

esp32:
  board: nodemcu-32s
  framework:
    type: esp-idf

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password

logger:
  level: INFO

api:
  encryption:
    key: !secret api_encryption_key

ota:
  - platform: esphome
    password: !secret ota_password

external_components:
  - source: github://clsferguson/esphome-fastcon@main
    refresh: always

esp32_ble_server:
esp32_ble_tracker:
  scan_parameters:
    continuous: false
    active: false
    duration: 1s
    interval: 50ms
    window: 25ms

fastcon:
  mesh_key: auto
  discovery:
    max_lights: 1

light:
  - platform: fastcon
    name: Flood 1
    slot: 1
    default_transition_length: 0s
```

Validate and install the firmware, then add the ESPHome device to Home Assistant. Open its device page and look under **Configuration** and **Diagnostics**.

- **One slot per bulb.** To add more, increase `max_lights` and declare a light for each unique `slot` from 1 to 16. ESPHome creates the entities when you compile. Pairing fills those slots later. Raising the limit alone won't add entities.
- **Four bulbs.** [four-floods.yaml](examples/four-floods.yaml) is a complete alternative with four slots, two groups and effect buttons. [auto-discovery.yaml](examples/auto-discovery.yaml) uses a local checkout for development.
- **Source updates.** `@main` with `refresh: always` fetches this fork on builds. The running ESP32 changes only when you install a new build. To keep the component version fixed, replace `main` with a tested commit SHA.

<a id="auto-discovery"></a>
<a id="pair-next-bulb-additive-explicit-owner-session"></a>

## Add a light

On a fresh controller, **Mesh Key** starts at `unknown`. The first press of **Add light** saves a random four-digit key in the app's format before attempting pairing. Every subsequent bulb uses the same key. A key appearing in Diagnostics means the controller saved it. Check the bulb separately.

1. Leave the intended bulb unplugged. Close the phone app and leave other unpaired bulbs powered off.
2. Press **Add light** once. When **Pairing State** says `searching`, plug in the bulb promptly. The session lasts **30 seconds from the press**. The bulb may turn on at full brightness.
3. When you see **One light found, checking for others**, wait five seconds. A single eligible responder is selected automatically. If several appear, [choose a candidate](#when-several-bulbs-answer).
4. On `success`, check that the corresponding **Linked** sensor is on. Toggle that light individually and record which physical bulb it controls.
5. Repeat for the next bulb. If the first one remains `pending`, resolve that assignment first. **Add light** always retries the first pending slot before starting a new one.

A second press can cancel a search or an authorized pairing attempt. Leave the button alone while a single bulb pairs. No pairing or key search starts on boot.

### If a light stays pending

An expired window can mean the light accepted its key but sent no usable reply. Leave it powered and wait for the session to finish.

1. Press **Identify pending light (turns on)**. The controller asks that address for about 25% brightness.
2. If you see the intended bulb respond, press **Confirm visible light** within 30 seconds. `identify_manual` records your confirmation. Set the desired brightness afterward. If `identify_verified` appears, the controller has already confirmed the address.
3. If nothing changes or the wrong bulb responds, **do not confirm**. Let Identify expire. Check the saved number and power, then press **Add light** and power-cycle just the intended bulb to retry.

This also applies after a reboot. Retrying keeps the original assignment and other slots. **Clear Pairing** would erase all of them.

### When several bulbs answer

If you can isolate one bulb, let the unselected window expire and try again with only that bulb powered up. For a shared circuit, the [four-flood example](examples/four-floods.yaml) includes this optional action. Merge `actions` under your existing `api` key before installing.

```yaml
api:
  actions:
    - action: fastcon_select_candidate
      variables:
        index: int
      then:
        - fastcon.select_pairing_candidate:
            index: !lambda 'return index;'
```

In Home Assistant's **Developer Tools → Actions**, find the ESPHome action ending in `fastcon_select_candidate`. During the current window, enter the **1-based position** of the intended factory identity in the `stage=seen` list. For the second identity, enter `2`. When the sensor says **Selected**, press **Add light** again to authorize the write. The original 30-second deadline still applies. If you cannot identify the intended bulb, let the session expire without selecting one.

## Home Assistant controls

Auto mode generates these entities. You do not need template buttons for pairing.

| Entity | What it does |
| --- | --- |
| **Add light** | Start a session, retry a pending slot, authorize a manual selection or cancel an active attempt. |
| **Identify pending light (turns on)** | Send one visible brightness request to the first pending address. |
| **Confirm visible light** | Record a visible response for that address during the Identify window. |
| **Clear Pairing** | Immediately forget the controller's key and all assignments. The bulbs keep their settings. |
| **Pairing State** | Show progress or the last outcome. The message can remain after a session ends. |
| **Paired Lights** | List records in slot order. Each line starts with the radio light number, then the factory identity and status. |
| **Mesh Key** | Show the saved key as eight hexadecimal characters. Treat this sensor and its history as private. |
| **Linked** (one per slot) | Indicate that a slot has a usable binding. It can stay on while the lamp is unplugged. |

For example, if the second line of **Paired Lights** reads `7: 06:05:04:03:02:01 (manual)`, slot 2 controls light number 7. The six-byte value is the factory device identity (DID). Several bulbs can share a Bluetooth advertiser address such as `11:22:33:44:55:66`. Use the DID to distinguish them. An imported light can have `identity unknown` and still work.

The labels are `pending` (reserved), `claimed` (radio-confirmed or legacy), `manual` (visually confirmed) and `owner import` (supplied mapping). A Home Assistant light changing color on screen alone does not verify delivery.

<a id="inspecting-and-clearing-pairing-state"></a>
<a id="finding-your-mesh-key-fallback"></a>

## Back up and upgrade

Before an OTA upgrade, flash erase or controller replacement, keep a private copy of the following.

- **Mesh Key**, exactly as displayed, including leading zeroes. The four ASCII digits `1234` appear as `31323334` in hex. This is an example only.
- **Paired Lights** in order, with each slot's radio number, status and physical location. Keep the YAML for names, groups and effects. Record any pending assignment separately.
- The controller's `fastcon.id` if you changed it from `fastcon_controller`. It identifies the saved preferences. Keep it unchanged across builds.

Normal OTA updates generally preserve these preferences. A full erase loses them. Upgrading an older installation does not rotate an existing key. Old recovery checkpoints stay inactive. A legacy **Add light** template with the same name suppresses the generated duplicate. Remove the template when you want the firmware to supply it. You can keep custom group and effect buttons.

> [!WARNING]
> **Clear Pairing acts immediately.** It removes the ESP32's key and mappings for every slot. The bulbs still hold their old key. A power cycle or a fresh controller does not necessarily make a previously paired bulb accept a different key. If you have a backup, restore it before trying to add lights again. Some older log messages incorrectly say Clear keeps the key.

<a id="quiet-transfer-of-an-existing-working-mesh"></a>

## Restore a mesh

If your lights already work, use `fastcon.import_mesh` to transfer the saved key and light numbers. It sends no lighting or pairing commands and accepts older eight-hex keys that contain non-digit bytes.

1. On the destination, configure `mesh_key: auto` and enough slots for your backup. Store the **quoted eight-character hex string** as `fastcon_mesh_key` in your local `secrets.yaml`.
2. Add this temporary button to your existing `button` list or add the whole section if absent. Replace the example numbers with **your saved numbers in slot order**. The example needs at least two slots. Slot 1 addresses light 7 and slot 2 addresses light 3.

```yaml
button:
  - platform: template
    name: Restore mesh and replace all assignments
    entity_category: config
    on_press:
      - fastcon.import_mesh:
          mesh_key: !secret fastcon_mesh_key
          replace_existing: true
          light_ids: [7, 3]
```

**After installing the build**, wait for the controller to become idle and press the button once. **This replaces all destination assignments.** Look for `import_saved`, verify the mapping, then test each light. Remove the temporary button on your next build to prevent accidental replacement.

If you only know the key, omit `light_ids`. Use `0` for a specific unknown slot. The controller listens passively for 30 seconds. `import_listen_inconclusive` means no suitable status arrived. A silent bulb may still have the correct key. See [identifying a known address](docs/configuration.md#identify-a-known-address).

**Already paired with no backup?** Try [Add light](#add-a-light) on one bulb you own. A successful reassignment can stop the old controller or app from working with that bulb. If the bulb never advertises a factory identity, check its manufacturer's reset procedure. This firmware has no 10,000-key sweep button or automatic key search.

<a id="flashing-four-lights-once"></a>

## Group control

The [four-flood example](examples/four-floods.yaml) uses two different group numbers. The group name is for Home Assistant. The number determines which bulbs respond over Bluetooth.

| Group | Members | Effect |
| --- | --- | --- |
| `group_id: 1` | Floods 1 and 2 | Red → Green |
| `group_id: 2` | Floods 3 and 4 | Green → Red |

1. Pair all four floods and verify each individual light. Wait until all four **Linked** sensors are on.
2. With all bulbs powered, press **Assign bulbs to their groups** once. This writes the numbers to the bulbs. The YAML `members` list alone only tells ESPHome which entities belong together. Unbound slots are skipped.
3. Toggle each group separately to verify membership. Reassign after replacing bulbs or moving them between groups. If you remove a member from YAML, [clear or change its stored group](docs/configuration.md#group-actions) too.
4. Press **Start alternating floods**. Use **Stop and turn off floods** to switch both groups off.

Group `0` reaches every bulb using the key, even with a short `members` list. No membership write is needed for group 0. Avoid putting the same bulb in multiple numbered groups because a later assignment may overwrite the earlier one.

### Built-in effects

`fastcon_scene` runs on a group. The controller sends an ON command and the scene, then the bulbs run the sequence locally. The two groups start in separate transmissions, so expect a small offset and possible drift. Reversing the steps gives opposite patterns without guaranteeing exact synchronization.

Change `mode` to `fade` for smooth transitions or use `flash` for jumps. Higher `speed` values run faster. Select **None** on the group to return to its current steady color. Brightness and color changes made during the scene are held until it stops. See [scene options](docs/configuration.md#lights-and-scenes).

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| No **Add light** button | Check the installed revision, the fork URL and `mesh_key: auto`. Look under the ESPHome device's Configuration section. Check for a same-name template, including internal templates. |
| `No bulb found` | Start with one light off. Press **Add light** before powering it. Move the ESP32 closer and close the app. The 30-second window is fixed even with `scan_timeout_s: 120`. |
| **Add light** keeps targeting the same bulb | Check **Paired Lights** for `pending`. [Verify that bulb](#if-a-light-stays-pending) before adding another. |
| The light entity exists but does nothing | Check **Linked**, the slot number and the saved key. An empty slot can appear in Home Assistant. The light's displayed state can be optimistic. |
| Both pairs follow the same effect | Check for duplicate `group_id` values. Verify the two groups individually and write their memberships again. |
| Lights miss commands or respond slowly | Keep `continuous: false` in auto mode. Use `default_transition_length: 0s`. Test one light at a time, then try [radio tuning](docs/configuration.md#radio-tuning). |
| White or color temperature does nothing | Match the light's [capability flags](docs/configuration.md#lights-and-scenes) to its LEDs. Changes made in another app may leave Home Assistant showing an old color. |
| `storage_error` or `radio_unknown` | Preserve diagnostics and avoid clearing. Check [storage and radio errors](docs/diagnostics.md#storage-and-radio-errors). |

<a id="pairing-state-reference"></a>
<a id="field-diagnostics"></a>
<a id="software-tests"></a>
<a id="protocol-notes"></a>
<a id="configuration-variables"></a>

## Reference and support

- [Configuration and actions](docs/configuration.md) covers fixed keys, settings, scene colors, group writes and radio behavior.
- [Diagnostics and testing](docs/diagnostics.md) explains pairing messages, log fields, evidence of a reply and the software tests.
- [Report a problem on this fork](https://github.com/clsferguson/esphome-fastcon/issues). Include the ESPHome version, board, component revision, bulb model, power-on timing, Pairing State and relevant INFO lines. Redact keys, personal network details and identifying data.

## Acknowledgments

Thanks to [Dennis George and upstream contributors](https://github.com/dennispg/esphome-fastcon) for the original ESPHome component and to the projects below for their protocol research, implementation and testing.

### Protocol Reverse Engineering

The foundational protocol reverse engineering work was done by [Mooody](https://mooody.me/posts/2023-04/reverse-the-fastcon-ble-protocol/), who provided detailed analysis of the Fastcon BLE protocol, including packet structure and encryption methods.

The group control, set-group and built-in effect frame formats were decoded by [leon101noel](https://github.com/leon101noel), and the group format was independently confirmed by [oriolfda](https://github.com/oriolfda/esphome-fastcon).

### Contributors

Thank you to everyone who kept this project going with pull requests, forks and bug reports:

- [leon101noel](https://github.com/leon101noel): group control, the bulbs' built-in effects, the plain turn-on and white mode fixes, and the one-command-per-light queue with `repeat_count` (#12, #13, #14)
- [pascal1404](https://github.com/pascal1404): the compile fix for newer ESPHome versions (#8)
- [codeclinic](https://github.com/codeclinic): the Windows mesh key instructions (#5), and detailed bug reports and testing
- [oriolfda](https://github.com/oriolfda/esphome-fastcon): an independent group control implementation that confirmed the frame format
- [brownnath2000](https://github.com/brownnath2000/esphome-fastcon-repeat): per-light color capability flags, the basis for `supports_rgb` / `supports_white`
- [hoogiesngrinderz](https://github.com/hoogiesngrinderz/esphome-fastcon-repeat): sending commands more than once for bulbs that miss them
- [zentik-fr](https://github.com/zentik-fr/esphome-brmesh): research into effects and the white mode payload
- [tofuweasel](https://github.com/tofuweasel/esphome-fastcon), building on [scross01](https://github.com/scross01/esphome-fastcon) and [brett-todd](https://github.com/brett-todd/esphome-fastcon): a fork that kept builds working for many users, plus native pairing work

### Implementation References

- [ArcadeMachinist's brMeshMQTT](https://github.com/ArcadeMachinist/brMeshMQTT) - This work was crucial in helping me understand the practical implementation details of the protocol.

### Discovery References

- **Primary byte-level reference: [AdysTech/br-mesh-controller](https://github.com/AdysTech/br-mesh-controller), especially [protocol.md](https://github.com/AdysTech/br-mesh-controller/blob/main/protocol.md).** Its physical three-bulb captures establish the factory identity layout, WAKE/SET_KEY bytes and boot-window reclaim flow. The discovery codec is cross-checked byte-for-byte against that implementation; its persistent per-bulb architecture also informed this port.
- [dsclee1/BRmesh-esp32-mqtt](https://github.com/dsclee1/BRmesh-esp32-mqtt): generic ESP32 factory scanning, assigning successive light IDs and installing a shared key
- [Zoft123/ha-esp-ble-bridge](https://github.com/Zoft123/ha-esp-ble-bridge): ESPHome-side pairing flow, announced device keys and heartbeat decoding
- [GregoryIvo/brmesh-esphome](https://github.com/GregoryIvo/brmesh-esphome): pairing address pools, persistence and app-free gateway experiments; its documentation distinguishes tested control from unverified gateway pairing
- [Jueff](https://github.com/Jueff) and the [community discussion](https://community.home-assistant.io/t/brmesh-app-bluetooth-lights/473486/95): earlier BRmesh interoperability and key-recovery work

### Community Resources

- [Home Assistant Community Thread](https://community.home-assistant.io/t/brmesh-app-bluetooth-lights/473486/102)

## License

Released under the [MIT License](LICENSE).
