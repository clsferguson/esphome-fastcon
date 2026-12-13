# ESPHome Fastcon BLE Light Component

[![Compile](https://github.com/clsferguson/esphome-fastcon/actions/workflows/compile.yml/badge.svg)](https://github.com/clsferguson/esphome-fastcon/actions/workflows/compile.yml)

This is a custom component for ESPHome that allows you to control Broadlink Fastcon BLE lights, also known as brMesh. It should work with any light that can be controlled by brMesh or Broadlink BLE mobile apps.

Be warned - there is also a brLight app, which might look like brMesh, but the protocol is different.

This repository is a fork of [dennispg/esphome-fastcon](https://github.com/dennispg/esphome-fastcon). Upstream releases contain the basic control features; this fork adds [Auto-Discovery](#auto-discovery), which pairs, re-keys and imports bulbs without the phone app.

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
- Auto-Discovery (experimental; omit `mesh_key` or use `mesh_key: auto`): enroll factory-new or app-paired bulbs without the phone app, take over an existing working mesh without switching a light, and explicitly identify individual bulbs — see [Auto-Discovery](#auto-discovery)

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

# Source configuration (pinned to an upstream release; use @main for the latest
# unreleased changes). Auto-Discovery is not in upstream: for it, use
# github://clsferguson/esphome-fastcon@main instead.
external_components:
  - source: github://dennispg/esphome-fastcon@v1.1.1

# Controller configuration
fastcon:
  mesh_key: "31323334"    # Your mesh key in hex format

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

- **mesh_key** (*Optional*, string): Omit or use `auto` for [Auto-Discovery](#auto-discovery). A concrete value is eight hex characters encoding four ASCII digits (for example, `31323334`).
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
  mesh_key: "31323334"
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

Auto-discovery is **experimental** (omit `mesh_key` or set `mesh_key: auto`). FastCon uses manufacturer-specific BLE **advertisements**, not GATT connections or Bluetooth SIG Mesh. For radio confirmation of membership, only eligible independent status counts; the accepted heartbeat format is still a synthetic, not hardware-validated contract — see [Receiving bulb state](#receiving-bulb-state).

### How auto-discovery works

The controller saves **one shared mesh key** and a record for each slot: the bulb's six-byte factory identity (DID), if known, its assigned light number, and its confirmation provenance (pending, independent/legacy, manual or owner import). A slot is an ESPHome entity; a light number is the address used on the radio. They need not be the same number.

New keys use the app-style 10,000-value ASCII-digit space so a future sweep fallback can search it if a key is lost; this firmware does not currently perform that sweep. Read and securely back up the generated eight-hex value from the **Mesh Key** text sensor, including before pairing any bulbs. Configuration and `fastcon.set_mesh_key` accept only keys in that space. `fastcon.import_mesh` accepts any valid eight-hex key to recover a known foreign mesh, but warns if it is outside the space: that mesh is not sweep-reclaimable until its bulbs are re-keyed. Existing saved keys are honored as-is, including older keys outside the space; no bulbs are automatically re-keyed.

- **You start provisioning.** An empty controller boots with no discovery advertising or scans. A finished controller does not resume provisioning, guess keys or automatically retry; it can still send your normal controls and, with claimed bulbs, run short passive telemetry scans. Reboot never resends unfinished owner-session commands. Persistence-only retries after a storage failure are not radio retries.
- **Owner sessions are bounded.** Pair next bulb and Retry pending have a fixed **30-second deadline**, with at most **12 WAKE and 3 SET_KEY commands scheduled per session**. Sparse-import LISTEN and Identify also have 30-second windows; a known-mapping import finishes immediately. These are software command limits, not measured over-air packet counts. Clear Pairing is local and does not start a session.
- **The saved key is reused.** On a fresh controller with no configured or persisted key, it is randomly seeded once as four ASCII digits (10,000 possible keys), like the app. Pair next bulb, Retry pending and Identify never rotate it. Quiet import deliberately replaces it with the supplied key; Clear Pairing wipes it.
- **Read the outcome, not just the light entity.** Reported owner-session states go to the **Pairing State** sensor and logs; warnings flag failures or deliberate lighting. The sensor retains the last reported state, with staged DID(s) appended, even after the session is operationally idle. An optimistic Home Assistant state is not confirmation from a bulb.
- **An unknown radio stops work.** The `RADIO_UNKNOWN` interlock ends active owner sessions and blocks control writes, provisioning transmissions and discovery scans until a late successful advertising-stop completion clears it or you reboot. Ended sessions and discarded commands are not replayed.

**Controller mode matters:** `fastcon.pair_next_bulb`, `fastcon.retry_pending`, `fastcon.import_mesh` and `fastcon.identify` are registered YAML actions, but function only on `mesh_key: auto` controllers. They do not pair, import or identify on an explicit-key controller, even if it has a tracker for receiving state. Explicit-key controllers do not start scans themselves. `fastcon.set_mesh_key` is different: it supports runtime key overrides in either mode; see [Persistence and runtime fallback](#persistence-and-runtime-fallback).

### Adding bulbs: choose your path

These paths are for **FastCon-compatible bulbs**. If your lights were paired with brMesh/brLight, check the protocol first: the similarly named brLight app can use a different protocol, as noted above. Discovery does not add support for that other protocol.

**Before either route:** Your controller must already be configured for auto-discovery (`mesh_key: auto`, one configured `slot` per light, and `esp32_ble_tracker` with `continuous: false`), as in [Flashing four lights once](#flashing-four-lights-once). Add these two template buttons to your config:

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

| Situation | Action | Result |
| --- | --- | --- |
| Factory-new bulb, never added to an app | Pair next bulb → power on → select its listed DID → Pair next bulb again | Installs the controller's shared key; a confirmed assignment binds one slot. |
| App-paired bulbs; you know the app's current key and numbers | [Get the key with ADB](#finding-your-mesh-key-fallback), then `fastcon.import_mesh` with `replace_existing: true` and `light_ids` | Quiet takeover: saves that existing key and your mappings, with zero radio commands. |
| App-paired bulb; you want to re-pair it without extracting the app key | Close the app; use the same Pair next flow, power-cycling only that bulb | A boot-window attempt may permit SET_KEY to replace its old key; acceptance on the field model still needs validation. |
| Whole working mesh moving to a new controller | Copy the old controller's **Mesh Key** and **Paired Lights** slot/number mapping into `fastcon.import_mesh`, with `replace_existing: true` | Keeps the bulbs' existing key; no bulb re-keying or lighting. See [Quiet transfer](#quiet-transfer-of-an-existing-working-mesh). |
| You know the key/number but not which physical bulb it is | Run [Identify](#explicit-per-light-identify-and-visible-confirmation) for that one address | Turns that address on at full brightness; you can confirm what you personally saw. |
| A saved assignment is pending | Retry pending; power-cycle only that target if needed. If it stays silent after `timeout_pending`, see [Identify and visible confirmation](#explicit-per-light-identify-and-visible-confirmation). | Resumes one saved DID/key/number without clearing other slots. |
| You deliberately want to start over | [Clear Pairing](#inspecting-and-clearing-pairing-state) | Clears controller mappings and the key locally; does not start pairing or erase bulb NVRAM. |

#### Factory-new bulbs (never in any app)

1. Press **Pair next bulb** to start the session.
2. Power-cycle the intended bulb or the shared circuit. All eligible responders are staged by factory DID, not advertiser MAC.
3. If one eligible DID responds, the controller waits five seconds for others, then automatically reserves and authorizes it. Power only the intended bulb: a second bulb first seen after the grace period cannot prevent automatic claiming.
4. If multiple DIDs respond during the grace period, read the indexed **Pairing State** list, select the intended 1-based index with `fastcon.select_pairing_candidate`, and press **Pair next bulb** again. Never guess which physical bulb corresponds to a DID.
5. Eligible independent status under that key at the saved number produces `success` and binds the slot. Without confirmation, the record stays pending: use Retry pending, not a reboot or Clear Pairing.
6. If the selected bulb's window expires, press **Retry pending** and power-cycle the selected bulb or shared circuit again. The DID remains selected; no re-picking is needed. Repeat the process one bulb at a time. A pending record is not proof SET_KEY reached it; use [Identify](#explicit-per-light-identify-and-visible-confirmation) only after personally seeing the selected light change.

#### Bulbs already paired to someone's app — two routes

**Route A — QUIET takeover: keep the app's current key.** Find it using [Finding Your Mesh Key (Fallback)](#finding-your-mesh-key-fallback), then note the light numbers: the app normally numbers bulbs in the order added, **1, 2, 3, …**. Configure `fastcon.import_mesh` with that key, the numbers in slot order as `light_ids`, and **`replace_existing: true`**; use the [Quiet transfer example](#quiet-transfer-of-an-existing-working-mesh). The key must already be installed in these bulbs — import does not install it. Import sends **zero radio commands**: nothing lights up, and no bulb key changes. If you know only the key, omit `light_ids`; the controller listens passively for 30 seconds, but quiet bulbs may reveal nothing.

The app **rotates its mesh key on add/room changes** ([AdysTech's protocol reference](https://github.com/AdysTech/br-mesh-controller/blob/main/protocol.md), §2.7). An imported key stays valid only while the app stops touching/re-keying that mesh. Close the app after extracting the key and avoid re-adding or re-grouping those bulbs in it afterwards. Import replaces the controller's existing key/mappings; it is not an additive operation.

**Route B — RE-PAIR the bulb to the controller: replace its saved key.** The same reference (§2.9) describes a short pairing window on **every power-on**. WAKE heard during that window allows a following SET_KEY to replace the saved key. If your bulb has a documented physical reset, that works too; on the reference bulbs there is no such switch, and a plain reboot **without WAKE keeps the old key**.

Keep the app closed, press **Pair next bulb**, then power-cycle the bulb or its shared circuit. A sole responder is automatically selected after the five-second grace period; if multiple respond, select its DID using the indexed action above and press Pair again. This uses the controller's retained shared key instead of the app's key. The boot-window timing still needs field validation; retry the saved target if necessary.

### Physical reclaim of previously keyed lights

A field capture of a previously keyed flood powered on during a pairing session showed factory-identity frames with the factory key tail. Its boot opportunity is short: the observed WAKE burst ended about 7.6 seconds after power-on; this is not a measurement of the exact factory-window duration. A bulb that missed the window sent no further FastCon frames for hours. Outside that boot window, observed keyed bulbs sent only device-key frames, not factory identity frames (manufacturer ID `0xFFF0`). These observations do not establish that all four floods will accept a new key, nor a precise window duration or a model-specific reset procedure. Physical acceptance and individual control remain to be verified on the field model.

Start Pair before power-cycling the intended bulb or shared circuit. A sole responder is automatically selected after five seconds; if multiple respond, select the intended DID explicitly and press Pair again. If the selected DID is missed, Retry pending retains it and guides another power cycle. If no eligible identity appears, the terminal message gives elapsed seconds and WAKE commands scheduled (software requests, not confirmed over-air transmissions). If a model never exposes an eligible identity or does not accept the write, physical reclaim is not demonstrated; repeated passive listening or a plain reboot outside the window cannot recover its unknown key. A known-key backup is the preferred quiet recovery: use [import_mesh](#quiet-transfer-of-an-existing-working-mesh) with the saved key and mappings, without re-keying or lighting the bulbs. No universal physical reset or recovery method is established for unsupported models.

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
  - source: github://clsferguson/esphome-fastcon@main

fastcon:
  mesh_key: auto
  discovery:
    max_lights: 4       # 1..16, default 4
    scan_timeout_s: 30  # 1..600, default 30; legacy factory session timeout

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

Entity IDs may include the ESPHome node name or have been renamed; use the actual IDs in Home Assistant. The wrapper above provides on/off control only; add brightness and color actions if needed. If ESPHome gains per-entity availability, linked state can instead map directly to native availability. A bound slot becomes controllable when discovery completes; unbound slots stay inert after a failed search, while existing claimed bindings are retained.

### Pair next bulb (additive, explicit owner session)

On boot, legacy RECOVERY checkpoints migrate to inactive RETAINED records. Saved FACTORY checkpoints also become inactive: DONE if there are saved records and all are claimed, otherwise RETAINED. All DIDs, numbers, saved keys and pending assignments are preserved. Claimed slots remain usable under a known key, with normal short passive telemetry scans. Boot never resumes SET_KEY, even after a lost confirmation.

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

Use these buttons on a `mesh_key: auto` controller, as described under [How auto-discovery works](#how-auto-discovery-works). To call selection from Home Assistant, add the following to the existing `api:` configuration (merge it with any existing API settings):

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

When multiple candidates respond during the five-second grace period, call the resulting ESPHome device action with the 1-based position of the DID in the space-separated Pairing State list (count from the left), then press Pair next bulb. The list is shown while choosing and replaced by the selected DID after selection. An index belongs only to the current session; re-read the list after restarting.

No dynamic select entity is provided. ESPHome sends select options with entity information at subscription; already-connected Home Assistant clients may not see runtime option changes until reconnect. Use Pairing State plus `fastcon.select_pairing_candidate`, then Pair next to confirm.

1. **Start → power-cycle → stage.** Press Pair next bulb before cycling the shared circuit. The Pairing State sensor lists up to 16 distinct eligible factory DIDs in index order; duplicate advertisements and already-claimed DIDs do not create entries. The advertiser MAC is not the identity.
2. **Select → confirm.** One responder is automatically selected and authorized five seconds after it is first seen. If another appears during that grace period, select the intended 1-based index and press Pair next bulb. Manual selection before automatic selection remains available. Selection persists the selected DID, slot, number and current key before any SET_KEY. Power only the intended bulb: a later responder cannot undo an automatic claim. Repeat for each bulb.
3. **Reserve → persist → transmit.** Earlier assignments remain stable. A full pairing-created controller can still list responders; selecting one reports no free slot. SET_KEY uses the selected DID and the existing shared key. Independent status under the saved key and number confirms the assignment; a shared advertiser MAC cannot confirm it.
4. **Bounded lifetime and attempts.** Each action opens a **30-second deadline**, independent of `scan_timeout_s` and never renewed by packets, retries or delayed BLE availability. At most **12 WAKE commands and 3 SET_KEY commands** are scheduled per session, interleaved with saved-key addressed probes and the existing 200 ms passive scan bursts/rests. Each scheduled command also has the transport's bounded raw/start rejection policy; these are software requests, not measured over-air packets. No new provisioning command starts after the deadline; an advertisement already in flight finishes through the existing bounded stop handshake. The RADIO_UNKNOWN interlock blocks session starts, writes and scans; an active session ends on that fault and is not replayed after a late successful stop.
5. **Timeout and retry.** Expiry without selection does not reserve a DID: restart Pair and power-cycle again. Expiry after selection retains the pending DID and number; press Retry pending and power-cycle the selected bulb. Storage failures report `storage_error` and do not authorize a write.
6. **Retry pending, never reboot to retry.** Press Retry pending to authorize the first pending slot in slot order (one target per call). It first probes the saved number under the saved key; if already adopted, the matching heartbeat can finish without another SET_KEY. A factory-key SET_KEY is allowed only after that exact saved DID exposes an eligible factory identity during this retry window. Power-cycle that bulb again if necessary. No MAC-triggered repair or key guessing is used by pair-next/retry. Pair next refuses to open a new adoption session while any pending record exists (`pending_retry`), so it cannot duplicate or strand it. Further pending slots require further explicit retries. `no_pending` means there is nothing to resume. Retry of a saved selection can re-send the authorized write to that same selected DID; no re-selection is needed, just as after expiry.

**Clear Pairing stays separate and destructive.** It forgets local mappings and wipes the current key; it does not start any radio provisioning. Back up the key and mappings first. Do not use it to retry an additive enrollment: it discards the saved assignments you are preserving. **Legacy active enumeration** with `fastcon.set_mesh_key` also remains separate (it is **not quiet import**): it clears/re-enumerates addresses 1..16 under the supplied key, never installs a key into bulbs. It is rejected while a pair-next session is active; cancel or wait for its outcome first.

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

- **New bulb / fresh controller:** Pair next → power-cycle → select the intended indexed DID → Pair next to confirm. Expiry without selection leaves slots untouched; restart when ready.
- **Pending assignments, including after timeout, cancellation or reboot:** use **Retry pending**, which keeps the saved DID/key/number and all other slots. It never runs automatically. Power-cycle only that target if it no longer responds under the saved key.
- **Retained legacy recovery:** keep the saved mappings and use the same explicit actions. A known-key import or Clear Pairing is still a deliberate mapping-reset operation, not a safe retry for an adopted installation.
- **Unsuccessful quiet import/LISTEN:** verify the old controller diagnostics and bulb power. An inconclusive LISTEN is not a wrong-key verdict; use explicit per-address Identify and visible confirmation. The legacy `fastcon.set_mesh_key` action actively probes addresses and should not be used for a quiet transfer.

### Persistence and runtime fallback

Preferences normally survive firmware/OTA updates, **not a full flash erase**. Keep the controller `id` unchanged: it namespaces the record. Erasing flash or changing the ID loses the saved random key and mappings; securely back up the Mesh Key and Paired Lights sensors before doing so. INFO discovery lines do not print the key. App-based re-pairing can change the bulbs' key independently. Saved confirmed bulbs are never re-keyed automatically. Power-cycling other app-keyed bulbs into an active WAKE window explicitly allows reclaiming them with a new key. Mixed meshes need separate controllers or manual setup.

**Legacy active fallback (not quiet import):** `fastcon.set_mesh_key` validates an eight-hex-character key encoding four ASCII digits, saves/applies it, drops queued old-key commands, and restarts low-ID enumeration for an auto controller without sending SET_KEY. It also accepts a lambda. For example, add a native API action to accept a recovered key from Home Assistant:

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

A concrete configuration key seeds the preference when no key has been saved. On later boots the saved key takes precedence, even if the configured value changes; this avoids silently losing access to already-keyed bulbs. Use a deliberate runtime action to change it.

### Inspecting and clearing pairing state

Discovery builds create four entities automatically (no YAML edits): a diagnostic "Pairing State" text sensor showing the last session outcome and staged factory DID(s), a diagnostic text sensor named "Paired Lights" (mdi:lan-connect) listing each recorded bulb as `light number: factory device identity (claimed, manual, owner import or pending)`, a diagnostic text sensor named "Mesh Key" (mdi:key-variant) showing the shared mesh key as eight lowercase hex characters (or `unknown` while no key is confirmed), and a "Clear Pairing" button (mdi:link-off). The factory identity is displayed in conventional address order, reversing the six bytes recorded in wire order (for example, `E8 70 72 F2 E7 70` displays as `70:e7:f2:72:70:e8`); pairing retains the original wire order. Records without a saved factory identity, including independent-status-only records, show `identity unknown` rather than a BLE advertiser address. The sensors update immediately when the record changes and re-derive on a slow polling fallback.

Clear is immediate and local, not a two-step confirmation: the actionable **Pairing State** warning is the completed-clear message, which remains visible across reboot until another owner action. After a successful clear, **Mesh Key** reports `unknown`; the transient `Clearing assignments...` message is only an in-progress marker.

**Before pressing Clear Pairing**, securely back up the Mesh Key and the Paired Lights slot/number mappings. Clear forgets controller-side assignments, unbinds slots, and wipes the generated or runtime-override key. With `mesh_key: auto`, the controller may hold the only copy of that key; clearing, a full erase or loss of the controller can discard it. See [Quiet transfer](#quiet-transfer-of-an-existing-working-mesh) for backing up and restoring key and mappings using `fastcon.import_mesh` without radio commands. Clear does not erase bulb NVRAM or send WAKE, SET_KEY, enumeration or ON commands; an advertisement already in flight finishes its stop handshake. Reboot is passive. Restore a backed-up key before pairing; `fastcon.set_mesh_key` accepts app-style ASCII-digit keys, while `fastcon.import_mesh` also accepts legacy non-ASCII keys. A storage failure reports `storage_error`, not a successful clear. Do not clear merely to retry a pending installation.

### Field diagnostics

At setup the controller logs `fastcon: rev=<short-hash|unknown>`. Code generation stamps the HEAD of the Git repository that tracks the component. A GitHub-sourced build stamps its cloned commit; an untracked component copy, a non-Git checkout or unavailable Git reports `unknown`. The revision does not describe uncommitted local changes.

Terminal diagnostics use one INFO line:

```text
pairing: op=<operation> rev=<short-hash|unknown> reason=<reason> elapsed_ms=<n> candidates=<n|64+> did=<identity|none> slot=<n|none> wakes=<n> writes=<n> recorded=<n>
```

Operations are `pair_next`, `retry`, `clear`, `import`, and `identify`. `candidates` counts distinct factory DIDs observed during a pairing session, including already-owned responders; duplicate advertisements do not increase it. Tracking is bounded at 64 and `64+` indicates overflow. `did` uses the reversed display order; an all-zero/unknown DID is displayed as `none` in the diagnostic line and in staged or selected Pairing State text. `slot` is one-based. `wakes` and `writes` are scheduled in the current session, not evidence of radio delivery; `recorded` is the separate durable per-slot write-attempt counter and may reflect earlier sessions. Rejected actions use `reason=rejected:<why>` and zero session counts. Clear interrupts an active import or identify with `reason=cleared`.

| Existing terminal outcome | Diagnostic category |
| --- | --- |
| `no_eligible_identity` | `no_eligible_reply` |
| Expired unselected window with multiple DIDs, or candidate overflow | `multiple_awaiting_selection` |
| Expired unselected window with one DID; `timeout_pending` without a session write | `missed_deadline` |
| `timeout_pending` after a session write | `no_confirmation_after_write` |
| `radio_error`, `radio_unknown` | `radio_error` |
| `success`, manual Identify or verified import | `success` |
| `storage_error`, full attempt counter, owner cancellation | `storage_error`, `counter_full`, `cancelled` respectively |
| `pending_retry` after another saved pending DID appears | `pending_mismatch` |
| `Selection unchanged; Retry pending to confirm or Clear Pairing to discard` | `selection_locked` |
| Invalid, busy or otherwise rejected action | `rejected:<why>` |

At logger level VERBOSE, ESPHome logs published sensor states, including the Mesh Key sensor; at the default INFO level it does not.

### Pairing State reference

The table lists the **base value**; staged factory DID(s) can follow it in the sensor text. A terminal value stays visible after the operation stops — operational idle does not automatically change it to `idle`. This is not a bulb reachability sensor. Some invalid or out-of-sequence calls are rejected without a new sensor value; a stale value is not evidence that your latest call succeeded.

Terminal sensor changes retain the base text and add a reason suffix: `No bulb found; ...` becomes `No bulb found; ... reason=no_eligible_reply`; `Window expired; press Pair and power-cycle bulbs, then select a DID` adds `reason=missed_deadline` for one candidate or `reason=multiple_awaiting_selection` for multiple candidates; and `Window expired; press Retry pending and power-cycle selected bulb` adds `reason=missed_deadline` when no write was scheduled in this session or `reason=no_confirmation_after_write` after a write. The selected DID and recorded-attempt stage, when present, come before that reason suffix. Identify states are unchanged.

The stage suffix is `stage=seen` for staged identities, `selected=<DID> stage=reserved` for a persisted selection without recorded attempts, `selected=<DID> stage=write attempted; SET_KEY recorded <N> time(s) with this firmware` after recorded attempts, and `success` after independent confirmation. Counts record queued attempts, not delivery; a crash between persistence and queueing may leave the count one ahead. For records predating the counter blob, prior attempts unknown before this firmware.

| Value | Meaning | What to do next |
| --- | --- | --- |
| `stage=seen <DID>...` | Appended to an active candidate-list base value; identities are staged, not reserved. | Select an index, then press Pair. |
| `selected=<DID> stage=reserved` | Appended to a pending assignment's base value; no attempt is recorded by this firmware. | Follow the base value: press Pair if selected, or Retry pending after expiry. |
| `selected=<DID> stage=write attempted; SET_KEY recorded <N> time(s) with this firmware` | Appended to a pending assignment's base value after N recorded queue attempts. | Wait for independent confirmation; if inconclusive, Retry pending and power-cycle the selected bulb. |
| `Selection unchanged; Retry pending to confirm or Clear Pairing to discard selected=<DID> stage=write attempted; SET_KEY recorded <N> time(s) with this firmware` | The selection remains reserved after an invalid change; attempts do not prove delivery. | Retry the selected target or back up and clear mappings. |
| `Attempt counter full; clear pairing after backup` | The per-slot counter cannot represent another attempt. | Back up mappings and key before clearing assignments. |
| `idle` | Initial owner-session state. | Choose your onboarding path. |
| `Assignments and key cleared; restore from backup` | Clear completed locally; no pairing session started. | Restore the key and mappings from a secure backup. |
| `Assignments cleared; key retained. Back up; restore with import_mesh` | A clear performed by older firmware retained the key. | Back up the key before clearing again or restoring mappings. |
| `searching` | A Pair next session is looking for eligible factory DIDs. | Power-cycle the intended bulb or shared circuit. |
| `Select index; then press Pair` | Eligible DIDs are listed in 1-based order. | A singleton is selected automatically after five seconds; for multiple candidates, select an index then press Pair. |
| `Slots limited; select index` | Responders exceed free slots. | Select an intended DID; preserve existing mappings. |
| `Selected; press Pair` | The displayed selected DID is durably pending. | Press Pair to authorize its write. |
| `Select a listed DID, then press Pair` | Pair was pressed with one or more candidates and no selection. | Select by index, then press Pair. |
| `No free slot; back up and review mappings` | Selection could not reserve capacity. | Back up mappings before clearing or adjusting capacity. |
| `Invalid index; select then Pair` | The requested index is invalid; any unconfirmed selection was removed. | Select a current listed DID, then press Pair. |
| `Stale index; restart Pair` | No selection session is available, or the window expired. | Restart and use the current list. |
| `Selection unchanged; Retry pending to confirm or Clear Pairing to discard` | An invalid selection request arrived after authorization; the saved assignment is unchanged and the active session was stopped. | Retry the saved target, or back up and clear the local mappings and key. |
| `stale selection; power-cycle the selected bulb` | Other DIDs appeared during retry, but the saved target has not appeared. | Power-cycle the selected bulb. |
| `Selected bulb seen; wait for pairing` | The selected target has appeared during retry. | Wait for confirmation. |
| `Too many candidates; power fewer bulbs and press Pair again` | More than 16 unique candidates responded. | Reduce responders and restart. |
| `Window expired; press Pair and power-cycle bulbs, then select a DID` | No target was selected before expiry. | Restart Pair, then select. |
| `Window expired; press Retry pending and power-cycle selected bulb` | The selected target remains pending. | Retry and power-cycle it. |
| `Selection retained; press Retry pending and power-cycle selected bulb` | A pending selection was restored. | Retry and power-cycle it. |
| `Retry active; power-cycle selected bulb` | A retry window is open. | Power-cycle the selected bulb. |
| `No bulb found; <seconds> s, <count> WAKE scheduled; press Pair and power-cycle bulbs` | No eligible DID appeared; counts are software requests, not confirmed transmissions. | Restart Pair and power-cycle. |
| `pairing` | You confirmed one DID and its pending slot/number is saved. Keying/probing is authorized within the remaining session. | Wait for `success` or a terminal outcome; another Pair next press cancels. |
| `success` | Eligible independent status confirmed the saved key/number and the slot was bound. | Use the light or start Pair next for another bulb. |
| `cancelled` | You cancelled before any target was staged; records are unchanged. | Start again when ready. |
| `cancelled_pending` | You cancelled a confirmed Pair next/retry session; its pending record is retained. | Use Retry pending, not Clear Pairing, to continue. |
| `pending_retry` | A pending assignment needs explicit retry; new enrollment is refused. Also reported for pending records restored at boot. | Press Retry pending for the first pending slot in slot order. |
| `no_pending` | Retry pending found no saved unconfirmed assignment. | Use Pair next for a new bulb. |
| `full` | An imported mapping fills all slots; no WAKE was sent. | Back up and review mappings and capacity. |
| Session-specific busy message | Another owner or legacy session is active, or the radio is still stopping. | Follow the action named in the message. |
| `storage_error` | A required preference save/sync failed; the requested step was not completed. | Inspect logs/storage, preserve existing diagnostics and retry deliberately after the fault is resolved. |
| `radio_error` | A discovery/radio failure ended a Pair next/retry session. | Inspect Bluetooth/scan warnings, resolve the fault, then retry the saved target if pending. |
| `radio_unknown` | An owner session was ended/refused because advertising stop is unconfirmed. Radio work is interlocked. | Wait for a late successful stop completion, or reboot; restart the operation explicitly afterwards. |
| `import_requires_deliberate_replacement` | Import was refused without explicit replacement permission (the YAML schema also requires it). | Check the key/mappings and supply `replace_existing: true` only if replacement is intended. |
| `Radio busy; wait for it to stop, then retry import` | Import was refused while the radio is occupied. | Wait for idle, then explicitly import again. |
| `import_saved` | The supplied key and known slot/number mappings were saved without radio commands. These are owner assertions. | Use those mappings or Identify individual addresses to check physical identity. |
| `import_listening` | An import with unknown slots is in its 30-second passive LISTEN window. | Wait; no probe or key-guessing command will be sent. |
| `import_listen_verified` | LISTEN saw eligible independent status under the imported key. Available unknown slots may have been filled. | Inspect Paired Lights; this does not mean every bulb was found or physically identified. |
| `import_listen_inconclusive` | LISTEN ended without eligible independent status; the imported key/mappings remain saved. | Silence is not a wrong-key verdict. Verify your source key/numbers or deliberately Identify one address. |
| `identify_will_light_selected_address` | Identify has reserved/found the selected number and queued one full-brightness addressed ON. This is intent, not delivery confirmation. | Observe the physical bulb; confirm that same address within 30 seconds only if you saw the intended result. |
| `identify_manual` | Your visible-result confirmation was saved as MANUAL; the confirmation action sent nothing. | Use the binding; set the desired final light state yourself. |
| `identify_verified` | Eligible independent status confirmed the selected number under the current key. | Use the binding; this remains protocol evidence, not cryptographic authentication. |
| `identify_inconclusive` | Identify's window ended without visible or independent-status confirmation; a new reservation remains pending. | Check key/number and the physical result, then deliberately Identify again if appropriate. |

The boot warning **`Provisioning inactive` is a log line, not a Pairing State sensor value**. It describes retained provisioning records, not an active session.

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

Use the key exactly as printed for `fastcon.import_mesh`. Import accepts any eight-hex key, including foreign keys outside the four-ASCII-digit space.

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
