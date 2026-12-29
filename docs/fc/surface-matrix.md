# Configuration surface matrix — kernel / CLI / MSP

Recorded: 2026-11-02, board `/dev/ttyACM1` (`FW: INAV/FC_C6_GY87 8.0.0`).
Updated: 2026-12-29 (current storage/version/parameter counts and implemented
surfaces; older bench cells marked `待验` remain historical).
Reference: `tools/reference/inav` (iNav 8.0.0).

Status vocabulary: `✓` verified on the bench or by an automated test, `✗`
absent, `待验` implemented but not re-measured in this round.

The three axes are, for every configuration item:

1. **kernel** — the persisted store (parameter table and/or PG block);
2. **CLI** — a `set`/`get`/dedicated command that reaches that store;
3. **MSP** — the iNav 8.0 command that reads and writes the same store.

A row is only complete when a write on one axis is visible on the other two
after `save` + reboot (see `msp-conformance.md` 19.3).

| Item | Kernel | CLI | MSP | Readback evidence |
|---|---|---|---|---|
| Rate dynamics (6) | ✓ PG 12, storage v20 | ✓ `rate_dynamics_*` | ✓ 0x2060 / 0x2061 | CLI `set` + `save` -> 0x2060 `7b 64 0a 0a 00 07`; 0x2061 + EEPROM_WRITE -> CLI `get` 130 / 45 |
| Control-rate profile (17 fields) | ✓ PG 12 | ✓ same 17 names | ✓ 0x2007 / 0x2008 | profile 12 B dump re-read; params mirror on write |
| Servo travel (16) | ✓ PG 42 | ✓ `servo` | ✓ 0x2200 / 0x2201 (7 B each) | CLI `servo 3 1100 1900 1500 80` -> MSP `4c 04 6c 07 dc 05 50`; MSP index 5 -> CLI `servo 5 1200 1800 1550 55` |
| Servo mixer rules | ✓ PG 20 | ✓ `smix` | ✓ 0x2020 / 0x2021 | 384 B dump (this round: 待验) |
| Output mapping | ✓ candidate S TARGET tables / boot plan | ✓ `resource output` | ✓ 0x200A / 0x200D / 0x210D | host tests across NOGYRO/GY87/S3: 14/12/7 physical slots in sourceS order with holes; EXT2 adds trailing compatibility padding (max 168/144/84 bytes); timerId uses virtual timer group |
| Timer output modes | ✓ PG 1032 `timer_overrides` (7 u8, storage block 60, current storage v39) | ✓ `timer_output_mode` | ✓ 0x200E / 0x200F | host tests; armed guard rejects; boot snapshot changes after reboot; board pending |
| Status / boxes | ✓ runtime | ✓ `status` | ✓ 0x2000 (22 B), 113 (8 B) | lengths 22 / 8 measured |
| GPS statistics | ✓ GNSS stats snapshot | ✗ | ✓ 166 (20 B) | handler reads `gnssStatsSnapshot()` + current fix; zeros when no GNSS/fix |
| OSD layout / renderer | ✓ PG OSD layouts + `OSD_ITEM_COUNT=167` | ✓ `osd_layout` | ✓ OSD MSP surface | renderer covers 109/167 slots; see `docs/fc/osd-renderer-gap.md` |
| Motor test | ✓ `motor_disarmed[]` | ✓ `motor` | ✓ 104 read / 214 write | unit test; ACK on bench |
| PID gains | ✓ PG 14 | ✓ `pid` (read) | ✓ 0x2030 / 0x2031, 219 reset | 44 B dump (this round: 待验) |
| Features | ✓ param block | ✓ `feature` | ✓ 36 / 37 | feature table readback |
| LED strip / colors | ✓ LED blocks | ✓ `led` / `color` | ✓ 48/49/127/221, 0x2022/0x2023 | 512 / 64 / 135 / 640 B replies (D1 fix) |
| Min/max throttle | ✓ params | ✓ `set` | ✓ `MSP_MISC`, `ADVANCED_CONFIG` | 9 B `01 01 01 00 80 3e 32 00 00` |
| Serial ports | ✓ port config | ✓ `serial` | ✓ 0x1009 / 0x100F | 待验 (this round) |
| Board / mag alignment | ✓ params | ✓ `set` | ✓ `CALIBRATION_DATA`, `SET_ALIGNMENT` | 待验 (this round) |
| MAG zero/gain | ✓ `magzero_*`/`maggain_*` I16 raw | ✓ `set`/`get` integers | ✓ 14 / 15 | raw zero/gain round-trip; `MSP_RAW_IMU` MAG is physical Q15 gauss |
| GPS configuration (8) | ✓ PG 30 | ✓ `set` | ✓ 0x1003/0x1004 | 待验 (this round) |
| Craft name | ✓ PG 18 `systemConfig.craftName[17]` | ✓ `get name` / `set name=` | ✓ 10 / 11 | byte stream up to NUL; `MSP_SET_NAME` persists, CLI uppercases |
| Debug slots | — no collector | ✗ | ✓ 0x2019 (32 B) | 32 zero bytes |
| Motor/ESC configuration (4) | ✓ C1 `motor_poles` (index 1132, 387-row table, storage v39; row 385) + PG 11/20 profile fields | ✓ `set`/`get`/`dump`/`diff` (`throttle_idle`, `throttle_scale`, `motor_poles`, `motorstop_on_low`) | ✓ 0x1007 / 0x1003 / 0x1004; `0x2010`/`0x2011` byte 2 | host `test_msp_fc` / `test_console` / `test_esc_sensor_poles` / `test_ibus_telemetry` passed; C6 CLI/MSP round-trip and save/reboot verified; Configurator GUI BENCH-PENDING (headless); see `fix-list.md` 2026-12-25 record |
| JETI EX Bus / report cell voltage | ✓ `report_cell_voltage` C1 row 387, PG 2039; storage v39 | ✓ `set`/`get`/`dump` | ✓ 0x1007 / 0x1003 / 0x1004 | host tests; JETI link bench unverified; see `jeti-exbus-telemetry-design.md` |

## Items deliberately absent (not defects)

| Item | Reason |
|---|---|
| `MSP_SET_RAW_RC` (200) | No MSP receiver provider; the receiver is serial (CRSF/iBUS). |
| `MSP2_ADSB_VEHICLE_LIST` (0x2090) | No ADSB receiver. |
| DShot / OneShot / MultiShot | Out of scope by project decision; `motor_pwm_protocol` is STANDARD only. |
| Blackbox / VTX | Out of scope by project decision. OSD layout/MSP and a partial renderer are implemented; see `docs/fc/osd-renderer-gap.md`. |

## Persistence

`STORAGE_VERSION 39` (`PARAM_TABLE_VERSION 18`), PG 12 = 78 bytes; the current
parameter table has **387 rows** including `motor_poles`, `servo_protocol` and
`report_cell_voltage`, and the PG block set has 20 blocks (64 registry groups,
including PG 1032 `timer_overrides` persisted as block 60, 7 bytes). Only the
current exact format is accepted; older blobs (including version 38 and older
row counts) are rejected wholesale. Configuration recovery is Configurator
re-import / `docs/fc/provisioning.md` re-provisioning, not a storage migration.

Timer output modes: kernel PG 1032 `timer_overrides` (7 u8, default `AUTO`) in
storage block 60; CLI `timer_output_mode [<timer> [<AUTO|MOTORS|SERVOS|LED>]]`;
MSP 0x200E read / 0x200F set. Host tests: `test_msp_fc`,
`test_msp_fc_nogyro`, `test_msp_fc_s3`, `test_console`, `test_pg`,
`test_nogyro_storage`, `test_output_model_nogyro`; board verification pending.
