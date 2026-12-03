# ESPHome Fastcon BLE Light Component

[![Compile](https://github.com/dennispg/esphome-fastcon/actions/workflows/compile.yml/badge.svg)](https://github.com/dennispg/esphome-fastcon/actions/workflows/compile.yml)

This is a custom component for ESPHome that allows you to control Broadlink Fastcon BLE lights, also known as brMesh. It should work with any light that can be controlled by brMesh or Broadlink BLE mobile apps.

Be warned - there is also a brLight app, which might look like brMesh, but the protocol is different.

## Requirements

- ESP32 board (`arduino` or `esp-idf` framework)
- ESPHome 2026.3.0 or newer (CI compiles against the latest stable and beta releases every week)

## Supported Features

- On/Off control
- Brightness control
- RGB color control
- White mode
- Turning on and off keep the bulb's own color, like the brMesh app
- Per-light capabilities for RGB-only, white-only and single-white bulbs
- Group control (all bulbs in a group change at the same instant)
- The bulbs' built-in effects (flash and fade sequences) on group lights

## Configuration

Add the following to your ESPHome configuration:

```yaml
# ESP32 is required
esp32:
  board: esp32-s3-devkitc-1
  framework:
    type: arduino

# Required by the component. Add esp32_ble_tracker only if receiving state
# or another component needs it; see "Bulbs don't respond" under Troubleshooting.
esp32_ble_server:

# Source configuration (pinned to a release; use @main for the latest unreleased changes)
external_components:
  - source: github://dennispg/esphome-fastcon@v1.1.1

# Controller configuration
fastcon:
  mesh_key: "12345678"    # Your mesh key in hex format

  # Optional parameters to control the advertisement protocol with their defaults:
  adv_interval_min: 0x20  # Minimum advertisement interval
  adv_interval_max: 0x40  # Maximum advertisement interval
  adv_duration: 50        # Advertisement duration in milliseconds
  adv_gap: 10             # Gap between advertisements in milliseconds
  max_queue_size: 100     # Maximum number of queued commands
  repeat_count: 1         # How many times each command is broadcast

# Light configuration (add an entry for each light)
light:
  - platform: fastcon
    id: living_room_light
    name: "Living Room Light"
    light_id: 1           # ID of the light (1-255)
    default_transition_length: 0s   # transitions would send a burst of intermediate commands

  # Optional: several bulbs switched together by one command (see Group Control)
  - platform: fastcon
    name: "Living Room"
    group_id: 1
    members: [living_room_light]
    default_transition_length: 0s

# Optional: press once to write each group's number into its member bulbs
button:
  - platform: template
    name: "Assign bulbs to their groups"
    on_press:
      - fastcon.assign_members
```

### Configuration Variables

#### Fastcon Controller

- **mesh_key** (*Required*, string): The mesh key in hexadecimal format (8 characters/4 bytes), or `auto` to opt into [Auto-Discovery](#auto-discovery)
- **id** (*Optional*, ID): The ID to use for this controller component. Defaults to "fastcon_controller"
- **adv_interval_min** (*Optional*, int): Minimum advertisement interval. Defaults to 0x20
- **adv_interval_max** (*Optional*, int): Maximum advertisement interval. Defaults to 0x40
- **adv_duration** (*Optional*, int): Duration of each advertisement in milliseconds. Defaults to 50
- **adv_gap** (*Optional*, int): Gap between advertisements in milliseconds. Defaults to 10
- **max_queue_size** (*Optional*, int): Maximum number of commands that can be queued. Defaults to 100
- **repeat_count** (*Optional*, int, 1-5): How many times each command is broadcast. Repeats go round-robin across the lights, so a bulb that misses one copy catches the next one shortly after. Defaults to 1
- **tx_power** (*Optional*, int, dBm): Advertising transmit power: one of -12, -9, -6, -3, 0, 3, 6 or 9. Try `9` if bulbs far from the controller miss commands. Defaults to the Bluetooth stack's own setting, which the controller logs at boot

If the Bluetooth controller rejects an advertisement, the log shows a `fastcon.controller` warning such as `failed to start advertising (status N)`. Without it, a command that never went out would look the same in the logs as one that did.

Advertising stop requests are retried at 250 ms intervals, up to 24 requests, including immediate API errors and accepted requests whose completion fails or never arrives. Only a successful stop completion confirms idle. If the budget is exhausted, the controller reports a component warning, discards blocked commands and rejects new control writes; discovery scans and transmissions are suspended because the radio state is unknown. A late successful stop completion clears the warning and permits new commands (discarded commands are not replayed). Otherwise reboot the controller to recover. These are local stop API requests, not measured over-the-air packets.

The queue keeps at most one pending command per light: a newer command for a light replaces one that is still waiting (including a pending repeat), so stale states never pile up behind each other and lights always end in the latest state.

### Receiving bulb state

When `esp32_ble_tracker` is present, Fastcon accepts only non-forwarded **type 3 / opcode 4** independent status under the expected key, with a nonzero matching light number, a valid safe-key/number byte and checksum (plus CRC for RF tails). The supported synthetic state payload lengths are `0x34` and `0x74`; state is byte 6 (on bit + 7-bit brightness). Unknown lengths fail closed; color is not reported. This is a **synthetic golden fixture contract**, not a hardware-validated status format: no independent status capture exists yet for these lamps. The observed four-bulb installation was silent for over ten minutes of passive listening.

**Type 5 is CONTROL, never independent status**, including `0x22` ON/OFF and `0x72` color. The controller sets forward on ordinary controls; field relays preserve the entire frame under a different MAC, even after power cycling. All type-5 frames and all forward-set status frames are excluded from pairing confirmation, candidate-key evidence and observed state, independent of sender, repetitions, sequence or delay. There is no expiring echo cache to lose on reboot. The reference's speculative relay-clears-forward model does not change this fail-closed type check. Checksums and repetitions alone do not prove ownership or authenticate a bulb. Ordinary control remains optimistic.

An unconfirmed assignment stays pending. An owner who deliberately identifies one physical light and confirms its visible result can record **MANUAL** confirmation; this is distinct from independent radio evidence. The v1 record layout is unchanged: its existing `claimed` byte is 0=pending, 1=independent or legacy confirmation, 2=MANUAL. Existing nonzero checks remain compatible, and Paired Lights labels manual records accordingly. Legacy claimed records cannot retroactively be distinguished from earlier echo-based confirmation; re-identify them if their provenance matters.

Receiving requires the tracker to actually scan. Explicit-key configurations do not start scans themselves; they receive during scans started by the tracker or other automations. Continuous scanning competes with command advertising, so consider short scheduled scans with `continuous: false`. Discovery manages its own scan windows. Its steady-state listen burst is deferred while a control command is in flight or waiting, avoiding interruptions to active advertising. Without a tracker, the component is transmit-only and entity state is optimistic.

### Tuning for speed and reliability

The defaults are deliberately conservative. With 8 bulbs, this combination made every command land on the first tap while roughly halving the time for all bulbs to change (about 0.26 s for the first copy to reach all 8, versus about 0.42 s with the defaults). It needs a controller that isn't scanning (see [Troubleshooting](#troubleshooting)):

```yaml
fastcon:
  mesh_key: "12345678"
  adv_interval_min: 0x20  # 20 ms, the shortest advertising interval Bluetooth allows
  adv_interval_max: 0x20
  adv_duration: 35        # about 2 advertising events per send
  adv_gap: 2
  repeat_count: 2         # every command twice, round-robin across the lights

light:
  - platform: fastcon
    name: "Light 1"
    light_id: 1
    default_transition_length: 0s   # transitions would queue a burst of intermediate commands
```

If bulbs miss commands with these settings, raise `adv_duration` (100-200 ms) or set `tx_power: 9`. Group lights send one command for the whole group, so even slow settings stay quick for them.

Note: the ESP32's Bluetooth stack rejects advertising intervals below 0x20, so values like 0x06 fail to advertise.

#### Fastcon Light

Each light is a single bulb (`light_id`), a group (`group_id`), or an auto-discovery slot (`slot`). Use exactly one.

- **light_id** (*Optional*, int): The ID of a single bulb (1-255)
- **slot** (*Optional*, int): A runtime-bound discovery slot (1..`discovery.max_lights`); requires `mesh_key: auto`
- **group_id** (*Optional*, int): A group number (0-255), controlled with a single broadcast. `0` is the brMesh app's "All" group. See [Group Control](#group-control)
- **members** (*Optional*, list of light IDs): Group lights only. The single-bulb lights in this group, so their entities follow the group's state. Group `0` without `members` follows every single-bulb light
- **supports_white** (*Optional*, boolean): Set to `false` for RGB-only bulbs, which have no white LEDs. Home Assistant then offers only the color wheel, and white comes from the RGB channels. Defaults to `true`
- **supports_rgb** (*Optional*, boolean): Set to `false` for white-only bulbs, which have only cold/warm white LEDs. Home Assistant then offers only color temperature. Defaults to `true`
- **supports_color_temperature** (*Optional*, boolean): Set to `false` for bulbs with a single white and no adjustable color temperature (the brMesh app offers just one "white"). Home Assistant then offers the color wheel and a white button, but no color temperature slider. Has no effect when `supports_white` is `false`. Defaults to `true`
- **effects** (*Optional*, list): ESPHome light effects. Group lights can also use the bulbs' own effects with `fastcon_scene`. See [Built-in effects](#built-in-effects)
- **name** (*Required*, string): The name for the light entity
- **id** (*Optional*, ID): The ID to use for this light component
- **controller_id** (*Optional*, ID): The ID of the controller to use. Defaults to "fastcon_controller"

Like the brMesh app, turning a light on or off at the brightness it already had doesn't send a color: the bulb keeps whatever color it last had. Changing the brightness (also turning on at a new one) sends the light's color along with it, because some bulbs ignore a brightness sent on its own. On a group light, that means dimming the group also gives every bulb in it the group's color. A color is also sent when you change it, or when you pick the color a light that is already on already has, which re-applies it (for example to a group whose bulbs were changed one by one). If you change a bulb's color in the brMesh app, Home Assistant keeps showing the old color until you set one from Home Assistant.

## Group Control

The bulbs store a group number, and a group command is a single broadcast that every bulb in the group obeys, so they all change at the same instant instead of one after another. Group `0` is the brMesh app's "All" group and reaches every bulb with no setup.

Add a light with `group_id` to control a whole group as one entity:

```yaml
light:
  - platform: fastcon
    id: living_room_1
    name: "Living Room 1"
    light_id: 1
    default_transition_length: 0s
  - platform: fastcon
    id: living_room_2
    name: "Living Room 2"
    light_id: 2
    default_transition_length: 0s

  - platform: fastcon
    name: "Living Room"
    group_id: 1
    members: [living_room_1, living_room_2]
    default_transition_length: 0s
  - platform: fastcon
    name: "All Lights"
    group_id: 0                     # every bulb, no setup needed
    default_transition_length: 0s
```

When a group light changes, its new state is mirrored onto its members' entities without sending anything more to those bulbs, so Home Assistant stays in sync. A group without `members` still controls its bulbs, but their entities won't follow along (except group `0`, which mirrors to every single-bulb light).

At boot, a group light only restores its own entity's state. It doesn't broadcast it, so each bulb keeps its own restored state.

### Putting bulbs in a group

The bulbs decide which group broadcasts they obey: each bulb stores a group number. `members` only tells ESPHome which entities to keep in sync. The bulbs never report their group back, so the two have to match.

Groups you set up in the brMesh app work as they are, as long as you use the same group number. Otherwise, press a button with `fastcon.assign_members` once. It writes each group's number into every bulb in that group's `members`, for all your group lights at once:

```yaml
button:
  - platform: template
    name: "Assign bulbs to their groups"
    on_press:
      - fastcon.assign_members
```

To assign just one group, give its light's `id`:

```yaml
light:
  - platform: fastcon
    id: living_room
    name: "Living Room"
    group_id: 1
    members: [living_room_1, living_room_2]

button:
  - platform: template
    name: "Assign Living Room bulbs to their group"
    on_press:
      - fastcon.assign_members: living_room
```

The bulbs remember their group, so you only need to press it again after changing `members`. Group `0` and groups without `members` are skipped, since there's nothing to write. It isn't known yet whether a bulb can belong to more than one group, so assigning a bulb to a new group may take it out of its old one. The config check warns if a bulb is listed in more than one numbered group. If a bulb doesn't respond, press it again, or set `repeat_count` on the controller.

To write a group into a single bulb, use `fastcon.set_group`. Group `0` removes the bulb from its group:

```yaml
    on_press:
      - fastcon.set_group:
          light_id: 2
          group_id: 1
```

Group numbers 253-255 are reserved by the app (temporary groups), and 193-252 are used for its sensor groups, so pick groups from 1-192.

### Built-in effects

The bulbs have their own flash and fade effects. Starting one takes a single group command, after which the bulbs run it by themselves with no further Bluetooth traffic. Add them to a group light as `fastcon_scene` effects, and pick them from the light's effect list like any other ESPHome effect:

```yaml
light:
  - platform: fastcon
    name: "Living Room"
    group_id: 1
    effects:
      - fastcon_scene:
          name: "Red Flash"
          mode: flash
          speed: 60
          steps: [red, "off"]
      - fastcon_scene:
          name: "Rainbow Fade"
          mode: fade
          steps: [red, yellow, green, cyan, blue, magenta]
```

- **name** (*Optional*, string): The effect's name. Defaults to `Scene`
- **mode** (*Optional*, `flash` or `fade`): `flash` jumps between the steps, `fade` fades between them. Defaults to `fade`
- **speed** (*Optional*, int, 1-100): Higher is faster. Defaults to 50
- **steps** (*Required*, list, 1-9 entries): The colors to go through. Each is one of `off`, `red`, `green`, `blue`, `yellow`, `cyan`, `magenta` (or `purple`), `white`, `warm_white`, `cold_white`, or a number from `0x00` to `0x1F` made by adding `0x01` blue, `0x02` red, `0x04` green, `0x08` warm white and `0x10` cold white. Quote `"off"`, or YAML may read it as `false` (which also works)

`fastcon_scene` only works on group lights (with `group_id`), since the bulbs only accept this command for a group. Starting an effect sends an "on" to the group first, so it also works from off.

While an effect runs, the group light doesn't send color or brightness changes, because any steady-color command ends the effect on the bulbs. Those changes are kept and go out when the effect is stopped: setting the effect back to None sends the group's current color, and turning the light off always goes out. The members' entities aren't changed when an effect starts.

### Protocol notes

These layouts were worked out by analysing the brMesh Android app (5.92), for interoperability with the author's own lights. All use command type 5 and the same packet format as single-light control; only the inner payload differs:

| Command | Inner payload |
|---|---|
| Group control | `((len+3)<<4)\|3`, `2A A8` (light device type), group, then 1- or 6-byte light data |
| Built-in effect | `((k+2)<<4)\|0x0C`, group, speed (in 1/64 s ticks), then k steps (up to 9; first step `\| 0x40`, plus `\| 0x80` for flash) |
| Set a bulb's group | `21`, light id, group (forward bit clear) |

## Auto-Discovery

Auto-discovery is **opt-in and experimental**. Existing hexadecimal `mesh_key` configurations do not initiate scans, pair or change bulb keys. FastCon uses manufacturer-specific BLE **advertisements**, not GATT connections or Bluetooth SIG Mesh. Discovery heartbeats can confirm membership; state-bearing heartbeats are described under [Receiving bulb state](#receiving-bulb-state).

### Flashing four lights once

Flash [`examples/auto-discovery.yaml`](examples/auto-discovery.yaml) from a checkout of this repository: select the ESP32 board, replace the placeholder `wifi_ssid` and `wifi_password` in `examples/secrets.yaml`, and keep your usual API encryption and OTA credentials. It defines four compile-time entities, so no second build is needed after finding bulbs. The test configurations in `tests/` are compile-only and do not configure Wi-Fi or the Home Assistant API; **do not flash those as a ready-to-use bridge**.

For an existing ESPHome device, keep its normal network/API/OTA configuration and add:

```yaml
esp32_ble_server:
esp32_ble_tracker:
  scan_parameters:
    continuous: false
    active: false
    duration: 1s
    interval: 50ms
    window: 25ms

external_components:
  - source: github://dennispg/esphome-fastcon@main

fastcon:
  mesh_key: auto
  discovery:
    max_lights: 4       # 1..16, default 4
    scan_timeout_s: 30  # 1..600, default 30; Clear Pairing factory window only

light:
  - platform: fastcon
    name: "Fastcon 1"
    slot: 1
    default_transition_length: 0s
  - platform: fastcon
    name: "Fastcon 2"
    slot: 2
    default_transition_length: 0s
  - platform: fastcon
    name: "Fastcon 3"
    slot: 3
    default_transition_length: 0s
  - platform: fastcon
    name: "Fastcon 4"
    slot: 4
    default_transition_length: 0s
```

`discovery` is optional with `mesh_key: auto`; its defaults are shown above. It is rejected with an explicit key. Keep all advertising intervals at least `0x20`. The existing advertisement timing, queue, repeat and TX-power options still apply to normal control. Discovery ends at its timeout; it does not start an automatic key-recovery broadcast.

A `slot` is mutually exclusive with `light_id` and `group_id`, must be within `discovery.max_lights`, and cannot be declared twice. Capability flags work as on explicit lights. Slot names/IDs are stable across reboots; rename them in Home Assistant after identifying the physical bulbs. Explicit single-light addresses are reserved during factory assignment. Group `0` still controls all bulbs sharing the controller key, including bulbs beyond the configured slots. Slots can be group members; unbound slots are skipped when assigning groups.

**Slot availability in Home Assistant:** Each configured slot automatically exposes a binary sensor named after the light with ` Linked` appended. ON means the slot has a claimed binding, not that the bulb is currently reachable. ESPHome's native light API cannot mark a single light unavailable, so the original slot light remains visible and inert when unbound. In Home Assistant, create a template light whose availability follows that sensor and use the template light instead (hide the original if desired):

```yaml
# ESPHome: the linked name is optional; this is also its default for Fastcon 1.
light:
  - platform: fastcon
    name: Fastcon 1
    slot: 1
    linked:
      name: Fastcon 1 Linked
```

```yaml
# Home Assistant configuration.yaml; adjust entity IDs to match your installation.
template:
  - light:
      - name: Fastcon 1 Available
        availability: "{{ is_state('binary_sensor.fastcon_1_linked', 'on') }}"
        state: "{{ states('light.fastcon_1') }}"
        turn_on:
          - action: light.turn_on
            target:
              entity_id: light.fastcon_1
        turn_off:
          - action: light.turn_off
            target:
              entity_id: light.fastcon_1
```

Entity IDs may include the ESPHome node name or have been renamed; use the actual IDs in Home Assistant. The wrapper above provides on/off control only; add brightness and color actions if needed. If ESPHome gains per-entity availability, linked state can instead map directly to native availability. A bound slot becomes controllable when discovery completes; a failed search leaves slots inert.

### Fast manual reclaim of app-paired bulbs

The primary protocol reference is [AdysTech's byte-level capture](https://github.com/AdysTech/br-mesh-controller/blob/main/protocol.md), including its boot-window keying lifecycle (§2.9). On those bulbs, **every boot briefly opens a pairing window**: WAKE heard then allows SET_KEY to replace the saved key. There is no physical reset switch. Simply rebooting without WAKE keeps the old key.

For app-free enrollment, start **Pair next bulb**, then **power-cycle only the intended bulb** into its supported factory pairing window (or follow its documented physical reset). Confirm its staged factory DID before installing the controller key. Repeat for each bulb. Hardware timing and the physical reset/window depend on the bulb firmware and still require field validation.

**If the pairing window is missed, the session ends and returns to idle.** It does not broadcast candidate keys or automatically retry. WAKE/SET_KEY rounds exist only inside an explicitly started bounded session (or a deliberate Clear Pairing reset), never in a background key sweep.

The app **rotates its mesh key on add/room changes** (§2.7). An imported app key is only valid until it is changed again. Importing a known key keeps that existing key; power-cycle/WAKE reclaim instead installs a controller-owned key. Close the app during discovery and avoid re-adding/re-grouping the bulbs in it afterwards.

### Pair next bulb (additive, explicit owner session)

An empty controller boots quietly: no advertising and no scans. The shared key is seeded once and saved; starting a session never rotates it. Saved FACTORY and legacy RECOVERY checkpoints become inactive RETAINED records on boot, preserving all DIDs, numbers, keys and pending assignments. Claimed slots remain usable under a known key, with normal short passive telemetry scans. Boot never resumes SET_KEY, even after a lost confirmation.

Add two template buttons (controller `id` may be supplied as `{id: my_controller}`):

```yaml
button:
  - platform: template
    name: Pair next bulb
    on_press:
      - fastcon.pair_next_bulb
  - platform: template
    name: Retry pending
    on_press:
      - fastcon.retry_pending
```

These actions operate only on `mesh_key: auto` controllers; explicit-key controllers remain transmit-only unless a tracker is otherwise configured, and pairing actions do nothing there.

1. **Start → power-cycle → stage.** Press Pair next bulb, then power-cycle the intended bulb. The `Pairing State` sensor reports `searching`, then `confirm_target` with its six-byte factory DID. Only an eligible factory identity is staged. Repeated advertisements are deduplicated by DID against every claimed and pending record, never by advertiser MAC. Two DIDs can share one MAC. A previously claimed DID produces `already_claimed` without re-keying it.
2. **Owner confirms the target.** Check that only the intended bulb was power-cycled and that exactly one DID is staged, then press **Pair next bulb again**. This second press is explicit target confirmation; a repeated packet or MAC match is not confirmation. With two or more candidates the second press or deadline reports `ambiguous` and sends zero SET_KEY writes. Separate/reset the intended bulb and start a new session. Candidate storage is capped at two DIDs, sufficient to prove ambiguity.
3. **Reserve → persist → transmit.** Confirming one DID reserves the next available slot/unused light number and flushes its pending DID, number and the existing shared key before SET_KEY. Existing claimed records remain byte-stable. A full controller reports `full` without sending even WAKE or changing slots. SET_KEY uses the existing factory codec, includes the selected six-byte DID and reserved number, and installs the **same** controller key. A non-forwarded type-3/opcode-4 independent status under that key at the reserved number confirms membership; a shared advertiser MAC alone cannot confirm or repair a pending identity. Success reports `success`, binds that slot and returns to steady behavior. No completion group ON is added by this action.
4. **Bounded lifetime and attempts.** Each action opens a **30-second deadline**, independent of `scan_timeout_s` and never renewed by packets, retries or delayed BLE availability. At most **12 WAKE commands and 3 SET_KEY commands** are scheduled per session, interleaved with saved-key addressed probes and the existing 200 ms passive scan bursts/rests. Each scheduled command also has the transport's bounded raw/start rejection policy; these are software requests, not measured over-air packets. No new provisioning command starts after the deadline; an advertisement already in flight finishes through the existing bounded stop handshake. The RADIO_UNKNOWN interlock blocks session starts, writes and scans; an active session ends on that fault and is not replayed after a late successful stop.
5. **Timeout, silence, cancellation and retry.** Silence/ineligible traffic ends with a warning and `no_eligible_identity`, then idle. A single eligible but unconfirmed staged DID is reserved/persisted at the deadline **without SET_KEY**, reporting `timeout_pending`; explicit Retry pending is the subsequent owner confirmation. An adopted-but-unconfirmed bulb also ends as `timeout_pending`, preserving the same DID/key/number. Press Pair next a third time during a confirmed session to cancel (`cancelled_pending`); pending state is retained. With no staged target, a second press cancels without changing records. Storage/radio failures report `storage_error`/`radio_error` and stop. All failure outcomes are visible in `Pairing State`, component warnings and logs.
6. **Retry pending, never reboot to retry.** Press Retry pending to authorize the oldest unclaimed slot (one target per call). It first probes the saved number under the saved key; if already adopted, the matching heartbeat can finish without another SET_KEY. A factory-key SET_KEY is allowed only after that exact saved DID exposes an eligible factory identity during this retry window. Power-cycle that bulb again if necessary. No MAC-triggered repair or key guessing is used by pair-next/retry. Pair next refuses to open a new adoption session while any pending record exists (`pending_retry`), so it cannot duplicate or strand it. Further pending slots require further explicit retries. `no_pending` means there is nothing to resume.

**Clear Pairing stays separate and destructive.** It clears mappings, keeps a runtime-override key (enumeration) or seeds a fresh key and runs the legacy bounded factory reset flow. It does not start a Pair next session or use its confirmation step. Do not use it to retry an additive enrollment: it discards the saved assignments you are preserving. **Legacy active enumeration** with `fastcon.set_mesh_key` also remains separate (it is **not quiet import**): it clears/re-enumerates addresses 1..16 under the supplied key, never installs a key into bulbs. It is rejected while a pair-next session is active; cancel or wait for its outcome first.

Heartbeat byte 2 must match either the reference safe-key byte (`key[3]`) or the light number in byte 5, as in the captured flood-light layout. Both variants still require the heartbeat opcode, address and checksum checks. This is not authentication and does not guarantee that a candidate key is correct.

**Key recovery is no longer an automatic broadcast.** The former 10,000-key group-0 full-brightness ON sweep, its interleaved WAKE rounds, checkpoint resumption and failed-enumeration fallback have been removed. A group ON can affect every nearby bulb accepting a candidate key, and the weak checksum can make unrelated household traffic look like a match. A missed pairing window is a reason to end the session and let the owner retry, not to begin that traffic.

Provisioning scans stop after completion or failure; a completed controller with claimed bulbs continues short passive telemetry scans. Do not run other scan-start automations during discovery, or turn on continuous scanning: it competes with the advertising used for control. The short listen windows and weak protocol checksum are **not a guarantee of recovery**: missed heartbeats, periodic advertisements, variant firmware and unrelated mesh traffic need testing on real bulbs. Keep the phone app closed while discovering. Key confirmation is independent of slot allocation: a valid heartbeat from an explicitly reserved address (or an address outside the 1..16 slot-probe range) still confirms the mesh key. Explicit lights remain controllable even when no slots bind. An apparent key with no further valid heartbeat during enumeration ends at idle without starting recovery. The provisioning, response timing and four-bulb power-loss/reboot behavior have not been hardware-validated by the software tests.

### Quiet transfer of an existing working mesh

Use **`fastcon.import_mesh`**, not `fastcon.set_mesh_key`, to move a working installation without lighting it. On the **old controller**, copy its **Mesh Key** diagnostic and the light numbers shown in **Paired Lights**, retaining which number belongs to each slot/entity. Transfer these manually to the new controller. The key must already be installed in the bulbs; import never sends SET_KEY.

**Deliberate replacement:** `replace_existing: true` is required. This replaces the new controller's saved key and mappings; it is not an additive enrollment. Check the old diagnostic values before pressing the import button. Treat the Mesh Key as a credential and do not publish it in issues or logs. The example key below is synthetic/public-safe.

```yaml
button:
  - platform: template
    name: "Import mesh - REPLACE saved key and mappings"
    on_press:
      - fastcon.import_mesh:
          mesh_key: "31323334"  # Replace locally with the old Mesh Key.
          replace_existing: true
          light_ids: [1, 2, 3, 4]  # slot 1 -> number 1, slot 2 -> number 2, etc.
```

`light_ids` is slot order (up to `discovery.max_lights`, numbers 1..255). A zero leaves that slot unknown; duplicate nonzero numbers and conflicts with explicit `light_id` entities are rejected. Omit the list when you know only the key. Known mappings are owner assertions, not radio confirmation: new ones are labelled `owner import`. Transferring the same slot/number preserves that record's DID, MAC and confirmation byte exactly, even when replacing the key. Import cannot prove that an owner-supplied number controls the intended physical bulb.

Import sends **zero radio commands**: no group ON, addressed sweep, WAKE or SET_KEY, including with `exit_on_state: true`. Pending old-key commands are discarded **only after the new record saves successfully**. Replacement is rejected during an active advertisement, provisioning or owner session; retry after it is idle. A failed save/sync keeps the old live key, slots and queue usable and restores the old staged preference. Existing passive scans may be torn down safely but never become probes. The key and mappings restore after reboot; there is no automatic import retry or active LISTEN resumption.

If IDs are unknown (empty list or zero entries), import opens a **30-second LISTEN-only** window using passive scan bursts. Only independent status meeting the eligibility rule above can supply a number; the next unknown slot receives it. No number is guessed, and arrival order cannot establish physical identity. `Pairing State` reports `import_listening`, then `import_listen_verified` if independent status was seen or `import_listen_inconclusive` otherwise. A partial verified result does not imply all bulbs were found. Silence is a valid, expected outcome on the field-tested quiet lamps. Known-only imports report `import_saved` and return directly to normal operation. Owners with **no key or mapping information** should instead use **Pair next bulb**, physically power-cycling only the intended light.

### Explicit per-light Identify and visible confirmation

**Identify WILL TURN ON the selected address at full brightness** (keeping its color). Choose the address deliberately and use an owner-visible warning in the button name. It sends exactly one addressed ON under the current key, independent of `repeat_count`; never group 0, a sweep, WAKE or SET_KEY. There is no automatic restore-OFF command: decide the desired final state yourself after identifying it.

```yaml
button:
  - platform: template
    name: "Identify address 2 - WILL TURN ON"
    on_press:
      - fastcon.identify:
          light_id: 2
          acknowledge_light_on: true
  - platform: template
    name: "I saw the intended light at address 2 change"
    on_press:
      - fastcon.identify:
          light_id: 2
          acknowledge_light_on: true
          confirm_visible: true
```

Both phases require the warning acknowledgement. Start with `confirm_visible: false` (default). The Pairing State warning is `identify_will_light_selected_address`. After **personally seeing the intended individual light change**, press the confirmation button for that same address within 30 seconds. This second action sends nothing and saves `MANUAL` confirmation (`identify_manual`). It is not enough to see Home Assistant turn on optimistically or receive a matching relay. If the bulb was already on, deliberately make a visible change first or inspect the physical result; do not attest to an unseen change.

A valid independent status for the selected number and expected key can instead finish as `identify_verified`. Unrelated numbers, wrong keys and all CONTROL echoes cannot complete Identify. Without either kind of confirmation, it ends `identify_inconclusive`; newly reserved entries remain pending. Confirmation before Identify, for another number or after its deadline is rejected. The session and its manual-confirmation permission do not survive reboot. Only the saved mapping/confirmation does. Unknown selected numbers reserve an available slot durably before ON; explicit-light address reservations cannot be stolen. No physical-radio validation has been performed for this feature.

The record remains version 1 with unchanged size/offsets: `claimed` adds value **3=OWNER_IMPORT**, alongside 0=pending, 1=independent/legacy and 2=MANUAL. Old firmware considers all nonzero values claimed. Provenance is not retroactively inferred for old records; independent status can upgrade a manual/imported record to verified. A MANUAL or owner-import record is a usable binding, **not reachability or cryptographic proof**.

### Retained legacy recovery after OTA

A version-1 `RECOVERY` checkpoint now migrates to `RETAINED`, an inactive provisioning state. Only the phase changes: the saved key and its known/override flags, slots, light IDs, factory DIDs, advertiser addresses, claimed flags, pending assignments and legacy candidate counter remain intact. No WAKE, SET_KEY, candidate ON or completion group ON is sent, even with `exit_on_state: true`. A failed preference write leaves the in-memory state inactive and retries persistence only; rebooting never resumes the sweep. Already-adopted bulbs are not reset or re-keyed. With a known saved key, their slots remain controllable and short passive heartbeat listening continues.

The owner sees a `Provisioning inactive` warning in the log. `Paired Lights` still lists the same claimed/pending records; `Mesh Key` still shows the known saved key, or `unknown` if unconfirmed. Unclaimed slots remain unlinked/inert. Rebooting a `RETAINED` controller does **not** restart provisioning. Use Pair next bulb for an additional bulb, or Retry pending for a saved assignment; neither rotates the saved key or clears mappings.

### Retrying a discovery session

- **New bulb / fresh controller:** Pair next bulb → power-cycle → check the sole staged DID → Pair next bulb again to confirm. Silence or ambiguity leaves all bulbs untouched; start a new session when ready.
- **Pending assignments, including after timeout, cancellation or reboot:** use **Retry pending**, which keeps the saved DID/key/number and all other slots. It never runs automatically. Power-cycle only that target if it no longer responds under the saved key.
- **Retained legacy recovery:** keep the saved mappings and use the same explicit actions. A known-key import or Clear Pairing is still a deliberate mapping-reset operation, not a safe retry for an adopted installation.
- **Unsuccessful quiet import/LISTEN:** verify the old controller diagnostics and bulb power. An inconclusive LISTEN is not a wrong-key verdict; use explicit per-address Identify and visible confirmation. The legacy `fastcon.set_mesh_key` action actively probes addresses and should not be used for a quiet transfer.

### Persistence and runtime fallback

Preferences normally survive firmware/OTA updates, **not a full flash erase**. Keep the controller `id` unchanged: it namespaces the record. Erasing flash or changing the ID loses the saved random key and mappings; preserve the one-time INFO discovery lines (`light_id` and eight-hex key) before doing so. App-based re-pairing can change the bulbs' key independently. Saved confirmed bulbs are never re-keyed automatically. Power-cycling other app-keyed bulbs into an active WAKE window explicitly allows reclaiming them with a new key. Mixed meshes need separate controllers or manual setup.

**Legacy active fallback (not quiet import):** `fastcon.set_mesh_key` validates an eight-hex-character key, saves/applies it, drops queued old-key commands, and restarts low-ID enumeration for an auto controller without sending SET_KEY. It also accepts a lambda. For example, add a native API action to accept a recovered key from Home Assistant:

```yaml
api:
  actions:
    - action: set_fastcon_mesh_key
      variables:
        mesh_key: string
      then:
        - fastcon.set_mesh_key:
            mesh_key: !lambda 'return mesh_key;'
```

The API action appears in Home Assistant's device actions (enable user-defined actions in the ESPHome integration if needed). Call it with the key from ADB. Alternatively a template button can run `fastcon.set_mesh_key: {mesh_key: "31323334"}`. Invalid runtime strings leave the current key untouched. Applying a key does **not** install that key into bulbs; it must already match them. Slot bindings are cleared and re-enumerated, so check their physical identities after switching meshes.

In explicit-key configurations, runtime overrides persist when the action is configured and the compiled key is unchanged. Reflashing with a different explicit key takes precedence; configurations without this new action retain the original explicit-key boot/control behavior.

### Inspecting and clearing pairing state

Discovery builds create four entities automatically (no YAML edits): a diagnostic "Pairing State" text sensor showing the last session outcome and staged factory DID(s), a diagnostic text sensor named "Paired Lights" (mdi:lan-connect) listing each recorded bulb as `light number: factory device identity (claimed, manual, owner import or pending)`, a diagnostic text sensor named "Mesh Key" (mdi:key-variant) showing the shared mesh key as eight lowercase hex characters (or `unknown` while no key is confirmed), and a "Clear Pairing" button (mdi:link-off). The factory identity is displayed in conventional address order, reversing the six bytes recorded in wire order (for example, `E8 70 72 F2 E7 70` displays as `70:e7:f2:72:70:e8`); pairing retains the original wire order. Records without a saved factory identity, including independent-status-only records, show `identity unknown` rather than a BLE advertiser address. The sensors update immediately when the record changes and re-derive on a slow polling fallback.

Pressing the button empties the controller's pairing state (memory and stored record), unbinds all slots, and re-enters discovery without a restart or reflash: with a configured runtime-override key it re-enumerates under that key, otherwise it opens a fresh factory window with a new random key. The button only resets the controller side: it does not clear the bulbs' own NVRAM. A bulb that keeps a non-factory key requires a known-key import or a power-cycle during the factory boot window; there is no automatic recovery sweep. Do not use Clear Pairing merely to retry a pending or retained partial installation: it discards the controller's saved key/mappings.

### Software tests

Run `bash tests/run_native_tests.sh` for codec vectors, the discovery state machine with ESPHome/BLE test adapters, and discovery-disabled C++ syntax checks. Use `FASTCON_SANITIZE=1 bash tests/run_native_tests.sh` to exercise the same native tests under AddressSanitizer/UBSan. With ESPHome installed, run `python tests/test_config.py` and `esphome config tests/test-arduino-discovery.yaml` (also the ESP-IDF twin and existing explicit-key configurations). CI cross-compiles all four configs against stable and beta ESPHome. These checks do not exercise an ESP32 radio, real NVS or physical bulbs.

## Finding Your Mesh Key (Fallback)

The mesh key is crucial for controlling your Fastcon BLE lights. To find your light's mesh key, you first need to setup your devices using an Android device. The app generates a unique mesh key that will be used with all lights that are set up in the app.

Once the lights are setup, you can use ADB to connect to your phone and you may use the following command to extract the mesh key.

```bash
adb logcat | { grep -m 1 -o 'jyq_helper: .* payload:.\{24\},[[:space:]]*key:[[:space:]]*.\{8\}' | awk '{print $NF}'; kill -2 $(pgrep -P $$ adb); }
```

or on Windows (PowerShell):

```powershell
adb logcat | Select-String -Pattern 'jyq_helper: .* payload:.{24},\s*key:\s*.{8}' | ForEach-Object {
    if ($_ -match 'key:\s*(\S{8})') { $matches[1] }
} | Select-Object -First 1
```

While running the above, open the app and toggle a light on and off. The command should then output your mesh key. If it keeps running after printing the key, press Ctrl+C.

If more than one device is connected to ADB, add `-s <device>` after `adb` (see `adb devices`).

Use the key exactly as printed: it's already in the hex format `mesh_key` expects.

## Troubleshooting

**Bulbs don't respond**, or only respond some of the time:

- **Remove `esp32_ble_tracker:`** unless another component needs it. By default it scans continuously, which takes radio time away from advertising, so bulbs miss most commands. If you do need it, set `scan_parameters: continuous: false`.
- Check the log for `fastcon.controller` warnings. A warning there means the Bluetooth controller rejected a command, which the log otherwise wouldn't show.
- Give each command more airtime: raise `adv_duration` (try 100-200), set `repeat_count: 2`, or set `tx_power: 9`.
- Make sure the brMesh app still controls the bulbs, and that the mesh key is the one the app uses now. Resetting or re-pairing bulbs can create a new mesh.

**Color temperature or white does nothing.** The bulbs may not have those LEDs. If the brMesh app only shows a color wheel (plus at most one "white" preset), set `supports_color_temperature: false`. If it has no white at all, set `supports_white: false`. See [Fastcon Light](#fastcon-light).

**Which `light_id` is which bulb?** Lights are usually numbered 1, 2, 3, … in the order they were added in the brMesh app. Turning each one on from ESPHome is the quickest way to check.

**An entity shows a different color than the bulb.** Bulbs don't report their state, so Home Assistant shows what ESPHome last sent. A color changed in the brMesh app won't appear in Home Assistant.

## Acknowledgments

This component builds upon the reverse engineering and hard work of several others who must be acknowledged and thanked:

### Protocol Reverse Engineering

The foundational protocol reverse engineering work was done by [Mooody](https://mooody.me/posts/2023-04/reverse-the-fastcon-ble-protocol/), who provided detailed analysis of the Fastcon BLE protocol, including packet structure and encryption methods. https://mooody.me/posts/2023-04/reverse-the-fastcon-ble-protocol/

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

- [ArcadeMachinist's brMeshMQTT](https://github.com/ArcadeMachinist/brMeshMQTT) - This work was crucial in helping me understand the practical implementation details of the protocol. https://github.com/ArcadeMachinist/brMeshMQTT

### Discovery References

- **Primary byte-level reference: [AdysTech/br-mesh-controller](https://github.com/AdysTech/br-mesh-controller), especially [protocol.md](https://github.com/AdysTech/br-mesh-controller/blob/main/protocol.md).** Its physical three-bulb captures establish the factory identity layout, WAKE/SET_KEY bytes and boot-window reclaim flow. The discovery codec is cross-checked byte-for-byte against that implementation; its persistent per-bulb architecture also informed this port.
- [dsclee1/BRmesh-esp32-mqtt](https://github.com/dsclee1/BRmesh-esp32-mqtt): generic ESP32 factory scanning, assigning successive light IDs and installing a shared key
- [Zoft123/ha-esp-ble-bridge](https://github.com/Zoft123/ha-esp-ble-bridge): ESPHome-side pairing flow, announced device keys and heartbeat decoding
- [GregoryIvo/brmesh-esphome](https://github.com/GregoryIvo/brmesh-esphome): pairing address pools, persistence and app-free gateway experiments; its documentation distinguishes tested control from unverified gateway pairing
- [Jueff](https://github.com/Jueff) and the [community discussion](https://community.home-assistant.io/t/brmesh-app-bluetooth-lights/473486/95): earlier BRmesh interoperability and key-recovery work

### Community Resources

- [Home Assistant Community Thread](https://community.home-assistant.io/t/brmesh-app-bluetooth-lights/473486/102)

This ESPHome component adapts and/or takes heavy inspiration from all of these works to run directly on ESP32 devices, allowing for native integration with Home Assistant without requiring additional bridges or MQTT brokers. A huge thank you to all those who contributed to my understanding of the Fastcon BLE protocol.

## License

This project is licensed under the MIT License - see the LICENSE file for details.
