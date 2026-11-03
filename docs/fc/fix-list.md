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
