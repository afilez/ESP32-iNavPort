# Fix List — OSD, mixer, HIL, tooling

Recorded: 2026-11-04
Target: `FC_C6_GY87` (ESP32-C6), firmware commit `5604e8b`
Status values: **fixed+verified** = re-tested and evidence recorded;
**fixed, bench pending** = code and host tests pass, hardware re-test not done;
**reverted** = proposal withdrawn after source review.

## Summary

| ID | Area | Symptom | Status | Evidence |
|---|---|---|---|---|
| FIX-001 | OSD layout read | Configurator OSD page had no layout data | fixed+verified | `msp_fc.c:3816-3825` returns `(OSD_LAYOUT_COUNT, OSD_ITEM_COUNT)` for an empty payload; hardware read-back `04 9f` recorded in this document, no serial log archived |
| FIX-002 | OSD layout save | `EEPROM SAVED`, then the page showed factory elements after reboot | fixed+verified | PG block 57 (`pg.h:143`), storage v21 (`storage.h:41`), `osdInit()` before `storageLoad()` (`fc_main.c:885-889`); item 15 `c5 21` write -> save -> reboot -> read-back recorded here, no serial log archived |
| FIX-003 | Mixer table | Output 3 pinned to throttle; `mix_*` params duplicated the servo mixer | fixed+verified | Mechanism in `docs/fc/components/o2-mixer.md` §4.3; `mix_*` (54 params) and `importMixerFromParams()` removed; MSP `0x2021` write -> save -> reboot kept `target=2 input=ROLL`; ctest 72/72 |
| FIX-004 | HIL reply | X-Plane received attitude angles where it expects control values | fixed, XP12 pending | reply `[0..7]` now `INPUT_STABILIZED_*` (`msp_fc.c:3432-3437`), throttle `-500` when disarmed. Code path verified; no test asserts the returned values (the earlier `-300/+100/-200/+300` claim had no supporting test) |
| FIX-005 | HIL outputs | Servos still driven while HIL owns the simulator | fixed, bench pending | `rcOutputWriteChannel()` returns early when `hilIsActive()`; mirrors iNav `fc_core.c:955-968` |
| FIX-006 | Build/verify | Every change rebuilt every target and platform | fixed+verified | `tools/target.sh` (one TARGET per build) and `tools/verify-change.sh` (set derived from `git diff`) |
| FIX-007 | Serial bridge | Unplug/replug left the bridge on a stale device path | fixed+verified | `--device '/dev/ttyACM*'` re-resolved after loss; pty plug/unplug test passed all six checks |

## Reverted cleanup proposals — do not repeat

These were proposed as "shadow parameter" removals and withdrawn after source
review. Each would have broken a live path.

| Proposal | Why reverted | Evidence |
|---|---|---|
| Delete `mode_activation_*` parameters | They are the 1..12 read/write interface, not a mirror; PG 41 is the 1..39 runtime array | `main/fc/rc_modes.c` `loadCondition()` uses `paramGet("mode_activation_<n>_*")`; `main/fc/rc_modes.h` states the table owns twelve conditions and slots 12..39 come from PG 41 |
| Delete `serial_port_N_function/baud` | Compatibility mirrors still read by the port layer | `main/config/port_config.c:44-46`; AGENTS.md "read-only mirror" |
| Delete `rx_map_0..3` | Mapped to PG 44 by the registry; duplication not proven | `main/config/pg_registry.c:167`; `main/rx/rx.c` uses `channelMap` |
| Delete `feature_beeper/status_led/led_strip` | Direct runtime sources, not derived from `feature_mask` | `main/beep/feature_config.c` `readBool`/`paramSet`; `main/led/led_config.c` |

## Open

| ID | Item | Note |
|---|---|---|
| OPEN-001 | HIL end-to-end on X-Plane 12 | XP12 must open `/dev/ttyACM0` directly; the TCP bridge is for Configurator/MSP only and was ruled out for HIL testing |
| OPEN-002 | CRC deduplication | `main/bridge/msp_to_crsf.c:calculate_crc` and `mspCrc8DvbS2` are both CRC8-DVB-S2 (0xD5); consolidate under `main/common/`, not `hw/` |
| OPEN-003 | IBUS header duplication | `ibus_api.h` and `ibus_protocol.h` declare the same four functions |
| OPEN-004 | Python surface tests | 2 pre-existing drifts unrelated to this work: `MAX_MODE_ACTIVATION_CONDITION_COUNT` is 40 vs `iv.AUX_SLOTS` 12; `MIXER_MAX_CHANNELS` no longer exists in `mixer.h` |
| OPEN-005 | OSD renderer coverage | The element enum matches iNav 8.0.0 index for index (160 entries, 0 differences), but `renderItem()` implements only **14 of 159** items. `OSD_ROLL_PIDS`/`OSD_PITCH_PIDS`/`OSD_YAW_PIDS` (16-18) and `OSD_MESSAGES` (55) have no data source and are never drawn; the same applies to the remaining 145 items. This is renderer coverage, not an element-table mismatch. |
| OPEN-006 | `dump` omits `mmix` | iNav 8.0 emits `mmix reset` plus `printMotorMix()` inside the mixer_profile block (`src/main/fc/cli.c:3599-3606`, format at `:1156-1160`, stops at the first `throttle == 0.0`). The project's `dumpBlock_t` has no `DUMP_BLOCK_MMIX` (`main/cli/console.c:124-141`) and `dumpNextMixerProfile()` writes only `mixer_profile N` (`console.c:2977-2999`). A `dump` backup therefore loses all 12 motor-mixer rules. |
| OPEN-007 | `dump` omits `mixer_config` values | iNav dumps `platform_type`, `model_preview_type`, `has_flaps`, `motorstop_on_low` and `motor_direction_inverted` via `dumpAllValues(MIXER_CONFIG_VALUE)` (`cli.c:3604`). The project writes none of them in the mixer_profile block, so backup/restore silently resets the platform. |
| OPEN-008 | `MSP2_COMMON_MOTOR_MIXER` second segment is all zeros | iNav encodes a value as `(v + 2.0) * 1000`, so zero is wire `2000` (`src/main/fc/fc_msp.c:605-611`). The project memsets the whole 192-byte reply and fills only the first 96 bytes (`main/protocol/msp/msp_fc.c:1065-1076`); the second profile therefore reads as `-2.0` on the wire. |
| OPEN-009 | `appliedMixerPreset` hard-coded to 24 | iNav 8.0 defaults `model_preview_type` to `-1` and documents it as Configurator-preview only (`src/main/fc/settings.yaml:1396-1401`). The project sets 24 in `pg.c:183` and exposes it through `MSP2_INAV_MIXER`; a Configurator may then render a preset view instead of the stored table. |
| OPEN-010 | Outputs motor table row offset | Located. `MSP2_INAV_MIXER` (0x2010) must report `MAX_SUPPORTED_MOTORS` (12) in the motorCount byte — iNav `fc_msp.c:1541`. The project reports the physical MOTOR slot count, which is 1 on `FC_C6_GY87` (`msp_fc.c:1117-1124`). The Configurator combines that field with the fixed 0x1005 dump, so the row count and entry position cannot match. `mmix 0 1000 0 0 0` confirms the rule itself is stored at index 0, so the write path is not at fault. OPEN-008 (second segment zeroed) and OPEN-009 (preset 24) are additional deviations on the same reply. |
| OPEN-011 | feature storage and `dump` are not iNav-shaped | iNav keeps a `featureConfig` bitmask, configures it through `feature [+/-]NAME`, and dumps one line per feature (`cli.c:3042-3054`, block at `:4409`). The project stores a `feature_mask` parameter (`param_defaults.c:455`), has no `feature` dump lines (`# master` is header-only, `console.c:2916-2925`), and routes BEEPER/STATUS_LED through separate parameters. Under `HANDOFF-2026-11-02-surface-alignment.md` §1 (data model, storage location, naming, three-axis rule) this is a defect, not a format preference; the value surviving as `set feature_mask` does not make it aligned. |
| OPEN-012 | `dump` omits the LED strip and colors | iNav dumps `led` rows (`cli.c:1796`, block at `:4429`), `color` rows (`:1834`, block at `:4432`) and `mode_color` (`:1868`, block at `:4435`). The project stores `ledConfig` (geometry, colors, mode colors) in its own blob, not in the parameter table (`param_defaults.c:289-297`; blob at `storage.c:442-458,491-495`), and `dumpBlock_t` has no LED block (`console.c:124-141`). `led_enable`, `led_brightness` and `feature_led_strip` are parameters and survive, but the geometry and colors are lost on backup. |
| OPEN-013 | `dump` omits the OSD layout | iNav dumps `osd_layout` (`cli.c:4461`). The project has PG block 57 and MSP 0x2012/0x2013, but `osd_layout` is registered as `cmdStub` (`console.c:329`-ish) and there is no dump block, so a backup cannot restore layouts. |
| OPEN-014 | `dump` omits battery/control profiles, resources, timer overrides and waypoints | iNav emits `control_profile` (`cli.c:3541`), `battery_profile` (`:3570`), `resources` (`:4389`), timer overrides (`:4392`) and `wp` (`:4455`). The project's `dumpBlock_t` (`console.c:124-141`) has none of these; `cmdWp` exists without a dump block. `beeper` is not listed: the project has no beeper-sound table, and `feature_beeper`/`beeper_pin` are parameters already emitted by `dumpNextSet()`. |

## Alignment debt — software model choices, not hardware limits

These are self-invented structures. No hardware constraint requires any of them.
Per `HANDOFF-2026-11-02-surface-alignment.md` §1, the declared version's
contract must match in data model, storage location, naming, ranges, defaults,
wire bytes, timing and error behaviour; "it works" is not the criterion.

The order matters: each step is a prerequisite for the next, so filling in the
surface first would produce another invented layer.

| Step | Change | iNav 8.0 reference | Local defect |
|---|---|---|---|
| 1 | Move motor rules from the standalone `motorProfile` into `mixerProfiles[].MotorMixers`; update `mmixApply`, CLI `mmix`, MSP 0x1005/0x1006 and the storage blob. `MSP2_INAV_MIXER` must report `MAX_SUPPORTED_MOTORS` in the motorCount byte, not the physical MOTOR slot count | `src/main/flight/mixer_profile.h:25`; `src/main/fc/fc_msp.c:1533-1544` | `main/config/pg.c:40`, `main/control/mixer.c:330`, `main/protocol/msp/msp_fc.c:1117-1124` |
| 2 | Replace the `feature_mask` parameter with the `featureConfig` bitmask model; make `feature` and `dump` behave like iNav | `src/main/config/feature.h:22-26`; `src/main/fc/cli.c:3042-3054`, `:4409` | `main/config/feature_map.c:74`; `console.c:2916-2925` |
| 3 | Add dump blocks: `mmix`, `mixer_config`, `LED`, `color`, `mode_color`, `osd_layout`, `battery_profile`, `control_profile`, `resources`, timer overrides, `wp` | `src/main/fc/cli.c:4372-4461` | `main/cli/console.c:124-141` |
| 4 | Implement `osd_layout` CLI (currently `cmdStub`) and the missing `renderItem()` cases | `src/main/io/osd.c`, `src/main/fc/cli.c:4461` | `console.c` stub; `main/osd/osd.c` 14/159 |
| 5 | `appliedMixerPreset = -1`; encode the second 0x1005 segment with `(v + 2.0) * 1000` | `src/main/fc/settings.yaml:1396-1401`; `src/main/fc/fc_msp.c:605-611` | `main/config/pg.c:183`; `main/protocol/msp/msp_fc.c:1065-1076` |

## Reference correction

| Fact | Value |
|---|---|
| Authoritative tree | `/home/felix/Downloads/inav`, `CMakeLists.txt` declares `project(INAV VERSION 8.0.0)` |
| `inav-6.0` tree | actually **iNav 7.1.0-RC1** (`git describe`), despite the directory name |
| Project OSD enum vs iNav 8.0.0 | 160 entries each, **0 index differences** |
| Configurator OSD element table | not in this repository; page-side mapping still needs a live check against the 8.0.1 build |


## Environment notes

- XP12 HIL: direct `/dev/ttyACM0`, 115200 8N1. Do not insert the bridge.
- Configurator/MSP: `python3 tools/tcp_serial_bridge.py --device '/dev/ttyACM*'`
  survives unplug/replug.
- Build one board: `tools/target.sh build FC_C6_GY87`.
- Verify a change: `tools/verify-change.sh` (host ctest + the changed platform
  only; `build-all` is the release gate).