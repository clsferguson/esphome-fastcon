# FastCon configuration and actions

[Setup and pairing](../README.md) · [Four-flood YAML](../examples/four-floods.yaml) · [Diagnostics](diagnostics.md)

## Choose a controller mode

| Feature | Auto mode | Fixed key |
| --- | --- | --- |
| `mesh_key` | `auto` or omitted | Eight hex characters encoding four ASCII digits |
| Individual lights | `slot` or known `light_id` | Known `light_id` |
| `group_id` and `fastcon_scene` | Yes | Yes |
| `esp32_ble_tracker` | Required with `continuous: false` | Optional for receiving status |
| Discovery controls, sensors and import | Generated or available | Unavailable |
| Existing non-digit key | Use [quiet import](../README.md#restore-a-mesh) | Rejected in YAML |

Use one controller per mesh. Keep the same `fastcon.id` (default `fastcon_controller`) for upgrades. The firmware reads its stored key from preferences before falling back to a configured key. Editing the YAML alone may leave a saved key in use.

### Fixed-key configuration

For known addresses, start with the [quick start](../README.md#quick-start). Keep `esp32_ble_server` and the fork's `external_components` source. Remove the tracker for transmit-only control and **replace** the entire `fastcon` and `light` sections with the following. Set `fastcon_mesh_key` in your local secrets file to the quoted encoded value. Replace `7` with a known light number.

```yaml
fastcon:
  mesh_key: !secret fastcon_mesh_key

light:
  - platform: fastcon
    name: Patio light
    light_id: 7
    default_transition_length: 0s
```

An app-format key contains four ASCII digit bytes. For example, the digits `1234` are represented by `"31323334"`. Preserve the eight hexadecimal characters as a string. A fixed-key build with a tracker receives only while the tracker is scanning. It does not schedule its own scans.

### Auto mode settings

The component manages short passive scan windows. Keep `esp32_ble_tracker.scan_parameters.continuous` set to `false`. The `discovery` block is optional in this mode.

| Under `fastcon.discovery` | Default | Effect |
| --- | --- | --- |
| `max_lights` | `4` | 1–16 saved slots. Declare each desired light separately. Do not shrink below your existing mapping. |
| `scan_timeout_s` | `30` | 1–600 seconds for the legacy factory scan path. Add light, Identify and passive import each have their own 30-second deadline. |
| `exit_on_state` | `false` | Legacy discovery completion can send a group ON. Leave this off for normal use. Quiet import sends no lighting commands. |

## Lights and scenes

Set exactly one address field per FastCon light.

| Field | Meaning |
| --- | --- |
| `slot` | Stable ESPHome position, 1 through `max_lights`. Use each slot once. Empty and pending slots do not send light commands. |
| `light_id` | Radio number 1–255. Static addresses reserve their numbers. Avoid duplicating an imported or paired number. |
| `group_id` | Group 0–255. Use 1–192 for ordinary numbered groups to avoid the app's sensor and temporary group ranges. Group 0 is the entire mesh. |

`id` is the ESPHome light identifier for automations and `members`. `name` is the display name. `controller_id` defaults to `fastcon_controller`. To rename a slot's binary sensor, use `linked: {name: "Patio linked"}`. It reports a saved binding, so use it to hide unused slots in a dashboard. It does not test reachability.

### Match the lamp's LEDs

All three capability flags default to `true`. Set these on each light or group to match the hardware.

| Hardware | Change |
| --- | --- |
| RGB plus warm and cool white | Keep the defaults |
| RGB only | `supports_white: false` |
| RGB with one white channel | `supports_color_temperature: false` |
| Tunable white only | `supports_rgb: false` |
| Single white only | `supports_rgb: false` and `supports_color_temperature: false` |

A plain ON or OFF at the existing brightness preserves the lamp's color. A brightness change can resend the selected color. Dimming a group can therefore make all members the same color. A new group state can update the listed member entities without per-bulb transmissions. A group does not broadcast its restored state at boot.

### Scene options

Add `fastcon_scene` under a group light's `effects`. See the [two-group example](../examples/four-floods.yaml) for working syntax.

| Option | Values |
| --- | --- |
| `name` | Defaults to `Scene`. Use a unique name within that light and the same text in `light.turn_on`. |
| `mode` | `fade` (default) or `flash` |
| `speed` | 1–100, default 50. Higher is faster. |
| `steps` | 1–9 entries. Use `"off"`, `red`, `green`, `blue`, `yellow`, `cyan`, `magenta`, `purple`, `white`, `warm_white` or `cold_white`. |

`white` mixes RGB. The warm and cold steps require those dedicated channels. A numeric step from `0x00` to `0x1F` can combine blue (`0x01`), red (`0x02`), green (`0x04`), warm white (`0x08`) and cold white (`0x10`). The controller does not stream each step. Changing one bulb individually can interrupt its scene.

### Group actions

- `fastcon.assign_members` writes all numbered groups with members. `fastcon.assign_members: pair_a` targets the light whose ESPHome `id` is `pair_a`. Both skip unbound members. These actions program the bulbs, so run them after binding the slots.
- `fastcon.set_group` writes one group to a known **radio number**. A value of `0` here removes numbered membership. Sending a light command to `group_id: 0` still controls the whole mesh.
- A group's `members` list accepts individual FastCon light IDs, including slots. Group 0 without a list mirrors state to all individual entities. For other groups a missing list means no member mirroring.

This temporary maintenance button removes the numbered group from the bulb at radio number 7.

```yaml
button:
  - platform: template
    name: Remove light 7 from its numbered group
    on_press:
      - fastcon.set_group:
          light_id: 7
          group_id: 0
```

## Pairing actions

Use the generated controls for normal use. The following ESPHome automation actions are available for custom workflows in auto mode. An action name exposed under `api.actions` is user-defined. Read the `then` block to see which operation it actually calls.

| Action | Behavior |
| --- | --- |
| `fastcon.pair_next_bulb` | Same as Add light, including retry, selection and cancellation behavior. |
| `fastcon.select_pairing_candidate` | Takes `index` from 1 to 16 in the current candidate list. A manual selection reserves the address. Press Add light to authorize it. |
| `fastcon.retry_pending` | Retry the first pending slot only. Returns `no_pending` if none exists. |
| `fastcon.import_mesh` | Quiet replacement. Requires `mesh_key` and `replace_existing: true`. Optional `light_ids` are in slot order. |
| `fastcon.identify` | One deliberate addressed ON followed by a short confirmation window. See [Identify a known address](#identify-a-known-address). |

### Import or apply a key

**Use import to restore a backup.** It accepts any eight hex characters, including legacy non-digit bytes. List up to `max_lights` numbers, using `0` for unknown positions. Duplicate nonzero numbers and conflicts with static addresses are rejected. Leave the list out to listen for independent status. Order of arrival does not identify a bulb's location. Re-importing an already confirmed number in the same slot retains its saved identity and confirmation label. Test the result.

**Use care with `fastcon.set_mesh_key`.** This separate runtime action accepts app-format keys only. In auto mode it clears the slot list and actively probes low light numbers, which may turn lights on. It does not install a new key in the bulbs. It also accepts a templated string. The sample API action called `set_fastcon_mesh_key` in [auto-discovery.yaml](../examples/auto-discovery.yaml) actually calls `fastcon.import_mesh` without numbers. Check your own configuration before invoking similarly named actions.

### Identify a known address

For a saved pending assignment, use the generated [Identify and Confirm buttons](../README.md#if-a-light-stays-pending). For a known number with an existing key, the explicit action below targets **full brightness**. If the address is new, it can reserve a free slot. An unconfirmed reservation stays pending.

```yaml
button:
  - platform: template
    name: Identify light 7 at full brightness
    on_press:
      - fastcon.identify:
          light_id: 7
          acknowledge_light_on: true
  - platform: template
    name: Confirm visible response from light 7
    on_press:
      - fastcon.identify:
          light_id: 7
          acknowledge_light_on: true
          confirm_visible: true
```

Press the second button only if the expected light responds within 30 seconds. It records your observation without another radio command. The light remains at the requested setting until changed.

## Radio tuning

Start near the lights with `default_transition_length: 0s`. Try a group command instead of separate commands for bulbs that should change together. If necessary, try `adv_duration: 100` and `repeat_count: 2` as in the flood example. Longer windows and repeats consume airtime and can slow a large sequence of commands. Change one setting at a time.

| Under `fastcon` | Default | Units and range |
| --- | --- | --- |
| `adv_interval_min` / `adv_interval_max` | `0x20` / `0x40` | BLE interval units of 0.625 ms, giving 20–40 ms. Keep both at least `0x20` and the minimum no higher than the maximum. |
| `adv_duration` | `50` | Milliseconds per normal advertising window |
| `adv_gap` | `10` | Milliseconds between advertising windows |
| `repeat_count` | `1` | 1–5 total sends per ordinary command, including the first. Repeats are interleaved. |
| `max_queue_size` | `100` | At least 2 for group scene startup. Newer pending states can replace earlier ones for the same target. |
| `tx_power` | Bluetooth stack default | Advertising power in dBm. Allowed values are -12, -9, -6, -3, 0, 3, 6 and 9. |

Pairing has separate limits. See [what the radio does](diagnostics.md#what-the-radio-does) before interpreting the transmission counters.
