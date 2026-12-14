# Pairing diagnostics

[Pairing walkthrough](../README.md#add-a-light) · [Configuration](configuration.md) · [Message reference](#pairing-state-reference)

## Read a pairing attempt

Look at **Pairing State** while you work. Use the last `pairing:` line in the ESPHome INFO log to understand why a session ended. For example, this simulated log shows a controller that saw a bulb, reserved slot 1 and tried to write its key, but did not see confirmation.

```text
pairing: op=pair_next rev=abc1234 reason=no_confirmation_after_write elapsed_ms=30000 candidates=1 did=060504030201 slot=1 wakes=7 writes=2 recorded=2
```

Here, start with [Identify pending light](../README.md#if-a-light-stays-pending). A second key is unnecessary. With `reason=no_eligible_reply` and `writes=0`, focus on power-on timing, compatibility and distance instead.

| Field | How to interpret it |
| --- | --- |
| `rev` | Short Git revision of the component checkout, also logged at startup as `fastcon: rev=…`. A copied component can show `unknown`. Uncommitted edits don't change the revision. |
| `op` | `pair_next`, `retry`, `clear`, `import` or `identify` |
| `reason` | Outcome or `rejected:<why>`. An action rejected before starting can leave the previous sensor text in place. |
| `elapsed_ms` | Time spent in this session, including time waiting for Bluetooth |
| `candidates` | Distinct factory identities observed, including known ones. `64+` means the diagnostic counter overflowed. Only eligible identities appear for selection. |
| `did` / `slot` | Factory identity in display order and 1-based ESPHome slot. An unknown or all-zero identity appears as `none`. |
| `wakes` / `writes` | Requests scheduled this session. These counters cannot establish that an advertisement went out or reached a lamp. |
| `recorded` | Persisted write-attempt count for this slot, including earlier attempts. It is saved before queueing, so a power loss can leave it one ahead. Older firmware did not record this count. |

Use INFO for troubleshooting. VERBOSE logging can include the Mesh Key text sensor. Review logs and screenshots before posting. Include timing, status, model, board and revision in a [fork issue](https://github.com/clsferguson/esphome-fastcon/issues). Never post your mesh key, Wi-Fi secrets, API or OTA credentials or raw advertisements.

## What the radio does

- **At boot**, the controller restores its preferences. Old FACTORY, RECOVERY and ENUMERATE checkpoints do not restart provisioning. `Provisioning inactive` in a log is expected with retained records. Pending slots still need owner action.
- **During Add light**, the controller schedules up to 12 WAKE requests and three selected-device SET_KEY requests within 30 seconds. WAKE requests initially occur about two seconds apart. Leave time for five seconds of single-candidate selection and the write. The session can also send addressed full-brightness probes. The counters do not include every radio transmission.
- **After selection**, the controller stores the key, DID, slot and light number before assignment. A matching post-write identity during the active scan can confirm the binding. The check uses a non-forwarded identity, the selected advertiser, full expected non-factory key and assigned radio number. An advertiser address alone is insufficient. The identity does not supply brightness or color.
- **During normal use**, the controller interleaves short passive scans with control work. Received status can update power and brightness. Changes to color in the phone app may never appear in Home Assistant.

The post-write check follows [AdysTech's pairing callback](https://github.com/AdysTech/br-mesh-controller/blob/52daed4/src/MeshController.cpp#L431-L458) with additional checks. Both this check and independent status handling have simulated test coverage. Confirmation on the target floods needs [field testing](https://github.com/clsferguson/esphome-fastcon/issues/74).

### Receiving bulb state

The status decoder accepts non-forwarded type 3, opcode 4 under the expected key. It checks the nonzero light number, a matching safe-key or number byte, checksum and, for RF-wrapped frames, CRC. The tested layouts use `0x34` or `0x74` with power and 7-bit brightness in byte 6. Other lengths are ignored. Type 5 control frames, including relayed ON and color commands from another advertiser, cannot confirm a binding. A checksum alone does not authenticate a device.

A [four-flood field report](https://github.com/dennispg/esphome-fastcon/pull/26#issuecomment-7345176777) describes long periods without independent status. A light that receives commands but stays quiet may need manual confirmation. Older `claimed` records retain their previous label after upgrading, so test individual lights if their identity is uncertain.

## Storage and radio errors

- **Storage error.** Preserve the current diagnostics and inspect preference save or sync errors. A failed save can interrupt provisioning. Verify the restored key and assignments after reboot before attempting another write. Avoid clearing the only copy of a working mesh.
- **Advertising rejected.** Check `fastcon.controller` for a start failure or invalid interval. Keep `continuous: false` in auto mode. A successful advertising request alone provides no evidence that a bulb received it.
- **Radio unknown.** The stop watchdog allows up to 24 local stop requests at 250 ms intervals. If no stop succeeds, the component discards blocked commands and suspends scans and writes. A late successful stop can restore operation. Otherwise reboot the ESP32. Resend the desired command after recovery. Stop API requests do not measure packets on the air.

## Pairing State reference

The sensor can retain the last outcome after the controller becomes idle. Look for `stage=seen` (candidate list), `stage=reserved` (assignment saved) or `stage=write attempted` (at least one attempt recorded). A final `reason` can follow the selection and count. The table groups messages by the action you can take.

| State or message | What to do |
| --- | --- |
| `idle`, `searching` | Press Add light if idle. Power up the target when searching. |
| `One light found, checking for others` | Wait for automatic selection. |
| `Select index`, `Select a listed DID`, `Slots limited` | Select a 1-based index from the current list. Choose only a bulb you recognize. |
| `Selected; press Add light` | Press once to authorize the selected assignment. |
| `Invalid index`, `Stale index` | Use a current selection. Start a new session if the previous one expired. |
| `Too many candidates`, `multiple_awaiting_selection` | Power fewer unpaired bulbs. At most 16 candidates can be listed. |
| `pairing`, `Selected bulb seen` | Let the controller finish. The bulb may turn on. |
| `success` | Check Linked and test the physical light. |
| `cancelled` | Start over when ready. |
| `No bulb found`, `no_eligible_reply` | No eligible factory identity arrived during Add light. Check power-on timing and whether the lamp supports this pairing mode. |
| `missed_deadline` | No assignment write was scheduled before expiry. Check for an existing reservation before trying another light. |
| `Window expired`, `Selection retained`, `cancelled_pending`, `Selection unchanged` | Check for a pending assignment. Verify a lamp that may have accepted the key, or retry the saved target with Add light. |
| `no_confirmation_after_write` | Try Identify pending light. A write was scheduled but the controller saw no eligible confirmation. |
| `Retry active`, `stale selection`, `pending_mismatch` | Power-cycle the saved target. Another responder cannot replace it during retry. |
| `no_pending` | Use Add light to start a new assignment. |
| `full`, `No free slot` | Check the slot list and `max_lights`. Back up before changing capacity. |
| `Attempt counter full` | Stop retrying. The saved count reached its limit. Back up all working assignments and inspect the affected slot. |
| `identify_will_light_selected_address` | Watch the target and confirm only if it visibly responds. |
| `Identify pending light first`, `Use Add light or import a mesh first` | There is no active Identify window or no usable key yet. Follow the requested step. |
| `identify_verified`, `identify_manual` | The slot was verified by status or by your visible confirmation, respectively. |
| `identify_inconclusive` | The window ended without confirmation. Check the number and bulb power. |
| `import_requires_deliberate_replacement` | Review the destination backup before enabling replacement. |
| `import_saved` | Verify imported numbers against the physical lights. |
| `import_listening` | Allow up to 30 seconds for independent status with unknown numbers. |
| `import_listen_verified` | At least one eligible report arrived. Verify every mapping, including any still missing. |
| `import_listen_inconclusive` | The key and supplied numbers remain stored. Silence alone cannot establish that the key is wrong. |
| `Assignments and key cleared` | Restore your backup if you want to keep using the bulbs' existing key. |
| `Assignments cleared; key retained` | An older build left a key behind. Save it before further changes. |
| Busy or active-session warning | Wait for the current operation and advertising stop to finish. |
| `storage_error`, `radio_error`, `radio_unknown` | See [storage and radio errors](#storage-and-radio-errors). |

## Group protocol notes

The group messages use command type 5. These layouts come from the existing brMesh 5.92 protocol work credited in the [acknowledgments](../README.md#acknowledgments).

| Command | Inner payload |
|---|---|
| Group control | `((len+3)<<4)\|3`, `2A A8` (light device type), group, then 1- or 6-byte light data |
| Built-in effect | `((k+2)<<4)\|0x0C`, group, speed (in 1/64 s ticks), then k steps (up to 9; first step `\| 0x40`, plus `\| 0x80` for flash) |
| Set a bulb's group | `21`, light id, group (forward bit clear) |

## Software tests

From the repository root with ESPHome, Python and a C++17 compiler installed, run the following checks. The optional sanitizer run uses AddressSanitizer and UBSan.

```bash
bash tests/run_native_tests.sh
python tests/test_config.py
esphome config examples/auto-discovery.yaml
esphome compile tests/test-esp-idf-discovery.yaml
FASTCON_SANITIZE=1 bash tests/run_native_tests.sh
```

The [build workflow](../.github/workflows/compile.yml) defines Arduino and ESP-IDF builds with and without discovery. The native suite simulates Bluetooth events and preferences. Successful compilation and simulated responses cannot validate actual BLE timing, flash persistence on the board or the bulb firmware.

### Field check

Use one spare or unpaired lamp. Start with a clean test controller, verify `unknown` before Add light, then try a prompt plug-in. Record the outcome, check the linked slot and restart to test persistence. On another unpaired light, test powering up about 15 seconds after pressing Add light. Check whether verification was automatic or manual, and verify the first slot still controls the original lamp. Keep the working installation backed up throughout.
