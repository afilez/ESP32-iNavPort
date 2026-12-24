# Configuration surface matrix — kernel / CLI / MSP

Recorded: 2026-11-02, board `/dev/ttyACM1` (`FW: INAV/FC_C6_GY87 8.0.0`).
Reference: `/home/felix/Downloads/inav` (iNav 8.0.0).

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
| Output mapping | ✓ TARGET fixed | ✓ `mode` | ✓ 0x200A / 0x210D | 0x210D = 30 B (5 x {timer, TIM_USE_SERVO, 0}) |
| Status / boxes | ✓ runtime | ✓ `status` | ✓ 0x2000 (22 B), 113 (8 B) | lengths 22 / 8 measured |
| GPS statistics | — no GPS driver | ✗ | ✓ 166 (20 B) | 20 zero bytes |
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
| Motor/ESC configuration (4) | ✓ C1 `motor_poles` (index 1132, 385-row table, storage v36) + PG 11/20 profile fields | ✓ `set`/`get`/`dump`/`diff` (`throttle_idle`, `throttle_scale`, `motor_poles`, `motorstop_on_low`) | ✓ 0x1007 / 0x1003 / 0x1004; `0x2010`/`0x2011` byte 2 | host `test_msp_fc` / `test_console` / `test_esc_sensor_poles` / `test_ibus_telemetry` passed (108/108 host ctest); C6 CLI/MSP round-trip and save/reboot verified; Configurator GUI BENCH-PENDING (headless); see `fix-list.md` 2026-12-25 record |

## Items deliberately absent (not defects)

| Item | Reason |
|---|---|
| `MSP2_INAV_SET_TIMER_OUTPUT_MODE` (0x200F) | Output mapping is fixed by the TARGET; no timer-override state exists. |
| `MSP_SET_RAW_RC` (200) | No MSP receiver provider; the receiver is serial (CRSF/iBUS). |
| `MSP2_ADSB_VEHICLE_LIST` (0x2090) | No ADSB receiver. |
| DShot / OneShot / MultiShot | Out of scope by project decision; `motor_pwm_protocol` is STANDARD only. |
| OSD / blackbox / VTX | Out of scope by project decision. |

## Persistence

`STORAGE_VERSION 36` (`PARAM_TABLE_VERSION 16`), PG 12 = 78 bytes; the current
parameter table has 385 rows including `motor_poles`.  Only the current format
is accepted; older blobs (including version 35 and the 384-row table) are
rejected wholesale.  Configuration recovery is Configurator re-import /
`docs/fc/provisioning.md` re-provisioning, not a storage migration.
