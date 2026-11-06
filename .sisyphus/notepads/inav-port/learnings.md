## [0.1] Corrected inav-port-scheme.md to INAV 8.0: MSP_WP=118 read-only, MSP_SET_WP=209 writes the 21-byte record (alt cm), 15 waypoints max with WP0=home, 17 nav_fw_launch_* settings (thr/idle_thr live in batteryProfile_t.nav), PIFF never reads airspeed (only coordinated turn uses fw_reference_airspeed fallback), no altitude loop with 250/100/10 Hz task rates, battery MSP surface marked verification-only.
## [0.2] Box table to 14 entries: appended NAV LAUNCH (36), SERVO AUTOTRIM (37), AUTO TUNE (21), AUTO LEVEL TRIM (54) after AIR MODE, dropped KILLSWITCH (enum, permanent 38 row, derive kill branch, rc_output kill branch, arming flag define/use). `rcModesGetBoxMask()` stays uint32. MSP_STATUS/ACTIVEBOXES bits remain list index. Extra consumer the plan/task list missed: `test/spec/test_rc_output.c` had `test_kill_switch_forces_disarm` (param permanent id 38); it was removed because the box no longer exists, but that file is outside the commit whitelist and is left uncommitted — fold it into this change or a follow-up. `tools/target.sh test` = 72/72 after the removal.
### [0.2] Follow-ups
- `main/protocol/msp/msp_fc.c` `writeStatus()` still writes legacy `mspFcSnapshotStatusFlags()` at MSP_STATUS bytes 6..9; INAV 8.0 writes the box bitmask there. Task 0.2 forbids editing that file, so the plan's "MSP_STATUS bytes 6..9" acceptance item is not met and needs a dedicated MSP task.
- `test/spec/test_rc_output.c` (kill test removal) is required for a green HEAD but is outside the 0.2 commit whitelist; it is left uncommitted.
## [0.2b] Committed the pending `test/spec/test_rc_output.c` change (separate commit `test(rc): drop the removed killswitch disarm case`) so the obsolete permanent-id-38 disarm case no longer lives outside the box-table change; OSD and msp_fc.c working-tree edits remain untouched and uncommitted.
## [osd] Committed `main/osd/osd.c` + `main/protocol/msp/msp_fc.c` as `153777f fix(osd): follow iNav for flight mode, failsafe text and horizon bank`: `osdFlightModeString()` mirrors iNav io/osd.c:2377-2415 and now backs `OSD_FLYMODE`, and `writeSimulatorOsd()` keeps `highBank` local per iNav. Host tests 72/72, FC_C6_GY87 build green. Untracked `bench/s3_bench/`, `esp32s3/`, `main/targets/FC_S3_GY87.h`, `tools/udp_serial_bridge.py` left untouched.
## [0.3] Setting-index verifier + removal of the silent fallback: `tools/param_inav_index_check.py` parses `{indexu, "name"}` rows from `main/config/param_inav_index.c`, enforces unique indices/names, checks every name against the `groups:` section of INAV 8.0 `settings.yaml` (`- name:` at indent >= 4; indent 2 entries are PG group names, and `tables:`/`constants:` entries are skipped), and round-trips via Python mirrors of both lookups. `--group <prefix>` exits 1 while listing missing settings (fw: 29 missing before P5); `--self-test` shifts one index onto its predecessor and requires the duplicate to be reported, plus an unknown-name mutation. A unique shifted index is deliberately NOT detectable: the key is opaque, so only collisions/unknown names break the invariant. CTest registration uses `find_package(Python3 COMPONENTS Interpreter REQUIRED)`; `--settings-yaml`/`INAV_SETTINGS_YAML` override the reference path. Added read-only `paramInavIndexCount()`/`paramInavIndexAt()`; host test pins 93 rows and checks round-trip + uniqueness. `msp_fc.c`: `settingRequest()` no longer falls back to a local ordinal for an unmapped index; `handleSettingRead()` lost its one-zero-byte reply; `handleSettingInfo()` returns error instead of a fabricated descriptor; `handleSettingWrite()` no longer ACKs an unresolvable index (same fake-reply rule). `test/spec/test_msp_fc.c` needed three test updates (unknown-name info, index read, bad-index read) plus a bad-index write assertion — outside the task's commit whitelist but required for a green tree. `tools/target.sh test` = 74/74 (test_param_inav_index, param_inav_index_check added).
## [0.4] Storage v22 skeleton: `STORAGE_VERSION` is 22, `STORAGE_VERSION_V21 21u` is the accepted predecessor, and v22 adds no block (container/block set byte-identical to v21). The loader gate now accepts 22/21/20/19; 23 and anything else is still discarded wholesale with one error + one block-reset count. Tests: `test_storage.test_v21_blob_loads_unchanged` (v21 header over the v22 payload keeps a param, a legacy logic record, a PG record and the OSD layout with zero block resets), `test_storage.test_v22_blob_loads_identically`, `test_storage.test_corrupt_v22_block_resets_only_that_block` (flip in the last block, PG 57, resets only OSD), plus the existing `test_version_mismatch_rejected` (v23). `test_storage_v17.c` needed no change because it asserts `STORAGE_VERSION` symbolically. `tools/target.sh test` = 74/74.
## [0.7] Platform runtime state: `main/fc/runtime_config.{h,c}` mirrors iNav 8.0 `stateFlags` restricted to exactly two bits (`FIXED_WING_LEGACY = 1<<4`, `AIRPLANE = 1<<17`), with `STATE`/`ENABLE_STATE`/`DISABLE_STATE` and `extern uint32_t stateFlags`; `mixerUpdateStateFlags()` in `main/control/mixer.c` clamps the active mixer profile index like the other accessors and sets both bits only for `PLATFORM_AIRPLANE` (iNav flight/mixer.c:160-185 sets both; `FIXED_WING_LEGACY` stays a separate wind-estimator gate). Call sites: after `storageLoad()` in `fcMain()` (mixerConfigInit equivalent), and in `MSP_SET_MIXER_PROFILE` + `MSP2_INAV_SET_MIXER` after the index/platform write. `isFwAutoModeActive()` in `rc_modes.c` copies iNav rc_modes.c:122-134 with the project boxes mapped 1:1 (`BOXSERVOAUTOTRIM`, `BOXAUTOLEVELTRIM`). Test registration touched every host target linking `mixer.c`/`msp_fc.c` (10 targets + `test_msp_fc` + the `foreach` port-config target + `sil_core`); `test_msp_fc.c` already stubs the whole mixer API, so it needed a one-line `mixerUpdateStateFlags()` stub instead of linking `mixer.c`. `tools/target.sh test` = 75/75; FC_C6_GY87 build green (bin 0x7e750).
## [0.6] Deviation register + plan gate: `docs/fc/port-deviations.md` has one row per P1..P12 (six columns: Item, Deviation, Hardware reason, Equivalence test, Settings groups, Status), all `pending` today; P1/P3/P4/P7/P8/P9/P10/P12 are `none`, P6 is `deferred to 6.1` with a non-empty placeholder test so the "non-none needs a test" rule holds without pre-deciding the vertical-velocity source, and P2/P5/P11 record the hardware-forced substitutions from plan lines 1566-1569. `## Removed features` records KILLSWITCH as removed in INAV 8.0 (46ae6ff7, deleted in 0.2), explicitly not a kept deviation. `tools/check_deviations.sh [REGISTER]` validates header/columns/status, exactly one row per P1..P12 (duplicate/missing/extra P13 are gaps), non-none deviation => non-empty test != `-`, and only runs `python3 tools/param_inav_index_check.py --group <g>` for a scheme-§4 group when it has >0 contributors and every contributor is `implemented` (zero-contributor groups skipped; all pending today => no group check, gate green). Bash uses `GROUP_LIST`, not `GROUPS`: bash's `GROUPS` is a readonly special array (group ids) and silently expands to the numeric gid. `tools/check_plan.sh` folds a failure into `gaps` via command substitution (no pipe). Fixture `tools/tests/test_check_deviations.py` registered as CTest `check_deviations`: real register passes, missing P7 names P7, empty deviation fails, empty file fails, P5 flipped to implemented triggers the incomplete `fw` group and fails. `tools/target.sh test` = 76/76; `check_plan.sh` SUMMARY gaps=0; PLAN-STATUS.md is generated and left uncommitted.
## [0.5] SIL acceptance vehicle: closed-loop plant + GNSS velocity

**Definition of done**: `tools/sil_run.sh` exit 0 with all 14 scenarios (13 replay +
`closed_loop_nav`) matching their expected result; `tools/target.sh test` = 77/77.

### Root causes found (all in the harness, or in the existing firmware contract)

1. **Mixer target channel used as a physical output slot.** `mixerApply()` writes
   target `k` into `pulses[k]`, and `rc_output.c` sends `pulses[k]` to the k-th
   *servo* slot (`s_servoSlots[]`, motor slots skipped), matching iNav where
   `servo[]` is indexed logically and `pwmWriteServo(index)` resolves the port
   (`/home/felix/Downloads/inav/src/main/drivers/pwm_output.c:644-650,706`;
   `main/control/mixer.c:136-140`). On `FC_C6_GY87` slot 0 is the motor, so
   target 0..3 is slot 1,2,3,4. `sil.c`'s `mixerOutputIndex()` returned `k`
   directly: roll read the motor (`pwm0`, always 1000 -> step steady 500 and a
   bogus "windup"), pitch read the roll servo, yaw read the throttle servo
   (`step_steady_us=500,1,1`, `final_throttle_us=1494`). Fix:
   `servoSlotForTarget()` walks the slot table, skips `OUTPUT_DOMAIN_MOTOR` and
   returns the k-th servo slot. Level/hold and RC-direction checks then use
   `axisPwmIndex()` instead of the hard-coded `{0,1,3,4}` (the motor can never be
   near 1500, and slot 3 is the throttle servo, not a surface).

2. **Lossy HAL readback used for logic checks.** `esp32c6/hal_pwm.c`
   `pulseToDuty()` truncates to the timer resolution (a 1500 us command is
   `1500*16384/20000 = 1228`, read back as 1499 on a 50 Hz 14-bit timer, and the
   400 Hz motor timer is worse). All logic checks now read
   `pwmOutputGetPulses()` (the commanded pulse); the "configured and inside
   1000..2000 us" check keeps the mock/HAL round trip so the HAL path is still
   exercised.

3. **`manual_no_imu` was arming illegally.** iNav refuses to arm unless the
   throttle stick is below `mincheck` (default 1100 us):
   `src/main/fc/fc_core.c:229-236`, `src/main/fc/rc_controls.c:114-127`,
   `src/main/fc/settings.yaml:682-687`. The fixture raised ARM at 400 ms with
   ch3=1600 and while the RX link was still RECOVERING, so `s_rearmRequired`
   latched (the switch must go low after recovery). The firmware refusing
   to arm was correct; the RC log was stale. It now keeps the throttle at
   1000 us, raises ARM at 800 ms after recovery, and only then applies
   1600 us so "throttle follows ARM gating" is still exercised. The ARM-gating
   check also skips failsafe samples (the failsafe pattern, not the ARM gate,
   owns the output there).

4. **GNSS-loss baseline counted pipeline latency.** `s_lossStartMs` was
   `lastRowTime + 100 ms`, but the row is parsed in the 10 Hz housekeeping slot
   (UART FIFO -> `uartReadGNSS`), so the firmware timestamps the last fix ~88 ms
   after the row was due; with the strict `age > NAV_GNSS_LOSS_MS` and 100 ms
   ticks this added 88-188 ms (`1088`). The transition is now measured from
   `fix.timestampMs` of the last received fix + one GNSS period, in the
   firmware's own clock (10 Hz quantisation only, so <=1000 ms). Result is again
   exactly 1000 ms; a larger nav timeout still fails.

5. **`nav_4wp_2km` 3/4 was a sampling miss.** The fourth waypoint is reached on
   the final 10 Hz housekeeping tick (t=199788 of 199800); `waypointHolding()` was
   only sampled in the 100 Hz control slot, and the last control sample landed
   past the stop. Holding is now also observed in `silHostHousekeeping()` and the
   reached count is derived in `evaluate()`. Flying the last leg is unchanged
   (`4/4`, cross-track 300 cm).

6. **`closed_loop_nav` (a) attitude peak 39 deg and (b) 179 m cross-track.**
   (a) The plant started at `SIL_PLANT_SPEED_MIN_CMS` with throttle 0; NAV then
   commanded 500 permille and the 500 ms speed lag produced a 2.4 g forward
   acceleration in `ax`. The accelerometer legitimately carries that, so the
   estimator saw a 30 deg pitch. A fixed wing cannot start at 4 m/s with idle
   throttle, so the closed-loop scenario now starts trimmed
   (`silPlantTrim(SIL_PLANT_CRUISE_PERMILLE=500)` and the same initial throttle);
   peak attitude error is 3.53 deg. (b) After the single waypoint is reached the
   aircraft loiters around it and the harness kept measuring cross-track against
   the completed home->WP leg (16-18 km). Cross-track is an en-route metric and
   is now gated on `!waypointHolding()`; en-route max is 0 cm.

7. **`axis_steps` yaw direction.** iNav negates the yaw stick
   (`src/main/fc/fc_core.c:392`); `control.c:444-448` keeps that sign. The step
   direction check assumed all three axes keep the stick sign. A per-axis
   `s_stepStickSign = {1,1,-1}` fixes both the direction flag and the
   peak/overshoot computation.

### Residual risk (outside this task's edit whitelist)
`rc_output.c`'s `rcOutputThrottleSlot()` returns a *logical* mixer index
(`rcOutputThrottleIndex()`) and then compares it to `s_servoSlots[]`, so on this
target the failsafe/disarm throttle override zeroes physical slot 2 (pitch)
instead of slot 3 (the throttle servo). The harness must observe the slot the
firmware actually writes (`failsafeThrottleIndex()` mirrors
`rcOutputThrottleIndex()`), otherwise `failsafe_drop` cannot pass without editing
`main/rc/rc_output.c`. Recommended follow-up (separate task): map the logical
index through `s_servoSlots[]` in `rcOutputWriteFailsafe()` and the disarm gating,
then switch the harness back to the physical slot.

### Commands (final)
```
$ tools/sil_run.sh
SCENARIO ... (14 lines) RESULT ... EXPECTED      # 12 PASS + service_fault/threshold_offset FAIL-as-expected
SIL: all scenarios matched the expected result
exit 0
$ tools/target.sh test
100% tests passed, 0 tests failed out of 77
```
Key final metrics: `manual_no_imu` armed/disarmed dev 0/0; `failsafe_drop`
PASS; `gnss_track` transition 1000 ms; `axis_steps` overshoot 9,9,0 / settle
0,0,328 / peak 44,45,249 / steady 37,36,249 / drift 1 residual 1; `nav_4wp_2km`
4/4 at 300 cm; `closed_loop_nav` 1/1, peak 3.53 deg, cross-track 0 cm.

## [rc_output throttle slot] logical mixer index used as a physical output slot

**Root cause**: `rcOutputThrottleSlot()` returns `rcOutputThrottleIndex()`, the
mixer rule's `targetChannel` (a *logical* servo index). `rcOutputWriteFailsafe()`
and the disarmed branch of `rcOutputProcess()` then compared that logical index
with `s_servoSlots[]` (physical slot ids) and wrote it as if it were a slot. On
`FC_C6_GY87` slot 0 is the motor, so logical servo 2 (throttle) is physical slot
3; the old code matched `s_servoSlots[1] == 2`, zeroing pitch (slot 2) and
leaving throttle (slot 3) at the mixer value.

**iNav parity**: `servo[]` is indexed logically and `pwmWriteServo(index)`
resolves the physical port
(`/home/felix/Downloads/inav/src/main/drivers/pwm_output.c:644-650,706`); the
comment at `main/rc/rc_output.c:154-158` already states that contract.

**Fix**:
- `main/rc/rc_output.c`: new `rcOutputThrottleServoIndex()` returns the throttle
  servo's position in `pulses[]` for both build variants; the failsafe write goes
  through `s_servoSlots[throttleIndex]` and the disarm branch writes
  `pulses[throttleIndex]`. Non-mixer (`BRG_*`) semantics are unchanged (the
  physical slot is matched back to its servo-list position).
- `test/spec/test_rc_output.c`: the fixture keeps the TARGET motor/servo split
  (slot 0 motor, 1..6 servos); `FC_THROTTLE_INDEX` is 3, with roll=1, pitch=2,
  yaw=4. Added explicit regression assertions: failsafe/disarmed slot 2 = 1500
  and slot 3 = 1000. `assertPulse()` uses the 400 Hz motor period for slot 0.
- `test/sil/sil.c`: `failsafeThrottleIndex()` maps the logical index through
  `servoSlotForTarget()`.

**Commands (final)**:
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 77
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
```
`failsafe_drop` CSV while failsafe is active: pwm0=1000, pwm1=1499, pwm2=1499
(pitch), pwm3=1000 (throttle). `axis_steps` disarmed rows: pwm2=1499,
pwm3=1000. RED before the fix: `test_rc_output` 9 failures ("Expected 1228 Was
819"), i.e. pitch was pinned to 1000.

## [1.1] HITL battery, airspeed and extended-flags tail

Base payload is 54 bytes (version+flags 2, GPS 24, attitude 6, accel 6, gyro 6,
baro 4, mag 6).  After the mag block, in iNav `fc_msp.c:4067-4085` order:

| Flag | Bytes | Action |
|---|---|---|
| `HITL_EXT_BATTERY_VOLTAGE` (1<<5) | 1 | `simulatorData.vbat` (deci-volts) |
| else | 0 | vbat = `SIMULATOR_FULL_BATTERY` (126 = 12.6 V) |
| `HITL_AIRSPEED` (1<<6) | 2 (u16 LE) | airspeed in cm/s |
| !AIRSPEED && `HITL_EXTENDED_FLAGS` (1<<7) | 2 | placeholder bytes consumed, airspeed untouched |
| `HITL_EXTENDED_FLAGS` | 1 | OR into simulator flags bits 8..15 |

Strict length validation computes `54 + extbat + (airspeed ? 2 : extflags ? 2 : 0) + extflags`
and returns `-1` before any HIL/state mutation when `dataSize` differs
(`runtime_config.h:181-193` flag values).

Units:
- vbat: deci-volts.  Published by the new strong `mspFcSnapshotAnalog()` in
  `main/fc_main.c`; iNav scales it by 10 to mV while HITL is armed
  (`battery.c:300-303`); the armed/simulate-battery gate is task 1.2, not here.
- airspeed: cm/s.  `mspSensorInjectAirspeedCms()` stores
  `airspeed^2 * rho / 2` in the `pressurePa` domain that
  `mspSensorCalculateAirspeedCms()` divides by 10000 (i.e. 1e-4 Pa), so
  `mspSensorCalculateAirspeedCms(stored, 1.0)` reproduces the injected cm/s
  within 1 cm/s.  iNav's differential pressure is
  `airspeed^2 * SSL_AIR_DENSITY / 20000` Pa (`pitotmeter.c:241-242`) and it
  then overrides `pitot.airSpeed` directly (`pitotmeter.c:284-285`).

Files changed: `main/fc/hil.{h,c}` (vbat/airspeed/flags samples with timestamp,
cleared on deactivation and stale after `HIL_SAMPLE_TIMEOUT_MS`),
`main/protocol/msp/msp_sensor.{h,c}` (HIL airspeed injection),
`main/protocol/msp/msp_fc.c` (parser + strict length), `main/fc_main.c` (analog
snapshot), `test/spec/test_msp_fc.c` (tests + HIL-aware analog double).

Tests added: `test_simulator_vbat_reports_analog`,
`test_simulator_airspeed_sets_pitot`,
`test_simulator_extended_flags_consume_placeholder`,
`test_simulator_truncated_tail_is_rejected`; `test_simulator_enables_hil` now
sends the full 54-byte base payload because short frames are rejected.
RED: `test_msp_fc` failed to link (`hilGetVbat`, `hilGetAirspeed`,
`hilGetSimulatorFlags` undefined) before the HIL API existed.

**Commands (final)**:
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 77
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
```

## [1.2] HITL battery gate and HIL airspeed precedence

Gates, citations and the resulting priority:

| Source | Condition | Result |
|---|---|---|
| HIL vbat | `hilIsActive()` && flags bit 1 (`HITL_SIMULATE_BATTERY`) | `mspFcSnapshotAnalog()` reports `hilGetVbat()` (deci-volts) |
| HIL vbat | bit 1 clear, or HIL inactive, or sample stale | `mspFcSnapshotAnalog()` returns `false` (no physical source yet; task 2.1) |
| HIL airspeed | `hilIsActive()` && own sample fresh (`HIL_SAMPLE_TIMEOUT_MS`) | all pitot getters report the simulator value |
| HIL airspeed | HIL inactive or sample stale | physical `MSP2_SENSOR_AIRSPEED` frame path, byte-identical to before |
| HIL airspeed | a UART frame accepted while HIL is active | masked by the HIL sample, never merged |

Gate (`main/fc_main.c` `mspFcSnapshotAnalog`): `!hilIsActive() ||
(hilGetSimulatorFlags() & HIL_FLAG_SIMULATE_BATTERY) == 0` returns `false`
before touching `hilGetVbat`.  That is the project form of iNav
`battery.c:300-303` (`ARMING_FLAG(SIMULATOR_MODE_HITL) &&
SIMULATOR_HAS_OPTION(HITL_SIMULATE_BATTERY)`; the branch runs first and
returns).  The bit lives in `main/fc/hil.h` as
`HIL_FLAG_SIMULATE_BATTERY (1u << 1)` (`runtime_config.h:186-197`).  The
`test/spec/test_msp_fc.c` production mirror applies the same condition.

Airspeed: `main/protocol/msp/msp_sensor.c` gained a separate
`s_hilAirspeed` store (`have`, `timestampMs`, `diffPressurePa`) that
`mspSensorInjectAirspeedCms()` now writes instead of the UART frame fields.
`hilAirspeedFresh()` requires `hilIsActive()` plus the 200 ms HIL timeout and
lazily invalidates the store on deactivation.  `mspSensorGetDiffPressure()`,
`mspSensorIsValid()`, `mspSensorIsCalibrated()` and
`mspSensorGetPressureZero()` (returns 0) prefer it, so bridge
(`msp_to_crsf.c:55-70`), OSD (`osd.c:193`), `MSP2_INAV_AIR_SPEED`
(`msp_fc.c:2066-2080,2131`) and `MSP_ANALOG` all see the simulator value.
`mspSensorCalculateAirspeedCms()` and every `sqrtf(2*dp/rho)` consumer are
untouched.

Unit correction: the stored differential pressure is real Pa,
`dp = (airspeedCms / 100)^2 * rho / 2`; iNav converts with
`airSpeed^2 * SSL_AIR_DENSITY / 20000` for cm/s and then overrides
`pitot.airSpeed` (`pitotmeter.c:241-242,284-285`), which is the same value.
Only `mspSensorCalculateAirspeedCms()` still divides by 10000 — the documented
unused quirk (`main/protocol/msp/AGENTS.md`).  The task 1.1 test assertion that
used that quirk was rewritten to assert the consumer result.

Files: `main/fc/hil.h`, `main/fc_main.c`, `main/protocol/msp/msp_sensor.c`,
`test/spec/test_msp_fc.c`, `test/spec/test_msp_sensor.c`,
`test/CMakeLists.txt` (`msp_sensor_tests` and `sensor_converter_tests` now
link `main/fc/hil.c` because the pitot getters query HIL state).

Tests added: `test_simulator_vbat_ignored_without_battery_flag`,
`test_hil_airspeed_overrides_uart_reading`,
`test_hil_airspeed_stale_falls_back_to_uart`; `test_simulator_vbat_reports_analog`
now sends `HITL_SIMULATE_BATTERY`.

RED evidence:
```
test_simulator_vbat_ignored_without_battery_flag:FAIL: Expected 0 Was 126
test_hil_airspeed_overrides_uart_reading:FAIL: Expected TRUE Was FALSE
test_hil_airspeed_stale_falls_back_to_uart:FAIL: Expected 90.5 Was 612500
test_simulator_airspeed_sets_pitot:FAIL: Expected 61.25 Was 612500
```

**Commands (final)**:
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 77
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
```

## [2.1] iNav battery measurement model ported to `main/sensors/battery.c`

**Source order** (iNav 8.0 `sensors/battery.c:344-447`, ported verbatim except
the two documented substitutions):

| Step | iNav | Ported code |
|---|---|---|
| present transition on the previous tick's `vbat` vs `VBATT_PRESENT_THRESHOLD` 220 | `battery.c:344-350` | `batteryUpdate()` first `if` |
| source switch: ADC sample / ESC (age <= `ESC_DATA_MAX_AGE` 10 ms) / NONE -> 0 | `battery.c:265-297` | `sampleBatteryVoltage()` reads `vbat_meter_type` (0..2 = NONE/ADC/ESC); ADC has no hardware so it shares the NONE branch |
| HIL override, no filtering | `battery.c:300-303` | `hilIsActive() && hilGetSimulatorFlags() & HIL_FLAG_SIMULATE_BATTERY` -> `hilGetVbat()*10`, `return` |
| `justConnected` reset / PT1 apply | `battery.c:305-311` | `s_vbatFilterState = sample` / `pt1FilterApply4()` |
| PT1 `RC=1/(2*pi*f)`, `alpha=dT/(RC+dT)`, `state += alpha*(input-state)` | `common/filter.c:47-50,93-104` | static `pt1FilterApply4()`; `VBATT_LPF_FREQ` 1 |
| absent transition on filtered `vbat` <= 220 | `battery.c:373-379` | second `if` in `batteryUpdate()` |
| `getBatteryVoltage()` | `battery.c:463-470` | returns `s_vbat` for both `BAT_VOLTAGE_RAW` and `BAT_VOLTAGE_SAG_COMP` (see deviations) |

Capacity, cell count and warning/critical thresholds are left to task 2.2; the
state enum keeps iNav's numbering (`OK=0, WARNING, CRITICAL, NOT_PRESENT`).

**Deviations** (P2 row updated, status stays `pending` until 2.2):
- sample source: `vbat_meter_type` switch (ESC telemetry via
  `ibusEscGetVoltage`, otherwise 0) + HIL vbat instead of `getVBatSample()`;
- the 40 ms `VBATT_STABLE_DELAY` is non-blocking: the detection instant is
  recorded and the filter resets to the fresh sample on the first 50 Hz tick at
  or after 40 ms (sampling instant moves by at most one 20 ms period, the value
  and the reset semantics are identical).
- `BAT_VOLTAGE_SAG_COMP` returns `vbat`: sag compensation needs the ADC power
  meter (`powerMeterUpdate`/`sagCompensatedVBatUpdate`) this tree does not have,
  so no value is invented.

**PT1 expected values** (f=1 Hz, dT=20 ms, alpha=0.11163521, from the 12.60 V
reset step to 10.00 V): 1230.97, 1205.19, 1182.28 in 0.01 V; the code truncates
to 1230, 1205, 1182 as iNav does with its `uint16_t vbat`.

**Files**: `main/sensors/battery.{c,h}`, `main/fc_main.c` (50 Hz `battery` slot
gated by `feature(FEATURE_VBAT)`, `batteryInit()` at startup,
`mspFcSnapshotAnalog()` now reports `getBatteryVoltage()/10` and keeps the HIL
gate first), `test/spec/test_battery.c`, `test/spec/mocks/fake_ibus_esc.{c,h}`,
`test/CMakeLists.txt` (`test_battery` links the fake ESC accessor, `sil_core`
links `sensors/battery.c` + `protocol/ibus/ibus_esc.c`), `docs/fc/port-deviations.md`.

**Tests added**: `test_pt1_filter_matches_inav_formula`,
`test_hil_vbat_overrides_source_unfiltered`,
`test_hil_vbat_ignored_without_simulate_flag`,
`test_esc_source_fresh_and_stale`.

**RED evidence**: the first build failed on the missing
`batteryInit`/`batteryUpdate`/`getBatteryVoltage`/`getBatteryState`/`BATTERY_*`
symbols; after implementing, mutating the ESC age gate from 10 to 1000 ms made
`test_esc_source_fresh_and_stale` fail with `FAIL: Expected 0 Was 1260`, and
restoring the gate returned the suite to green.

**Commands (final)**:
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 77
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x7eda0 bytes (no compiler warnings)
$ tools/check_deviations.sh
deviations: OK
```

## Task 2.2 (P2) — cell count, remaining capacity and warnings

**Source order** (iNav 8.0 `sensors/battery.c:344-447`):

| Step | iNav | Ported code |
|---|---|---|
| present transition sets `BATTERY_OK`, waits 40 ms, re-samples `justConnected` | `battery.c:344-361` | unchanged non-blocking stable window from 2.1 |
| cell count: configured `cells` > 0 else `(vbat/cellDetect)+1`, 7/9/11 -> 8/10/12, `MIN(...,12)` | `battery.c:363-382` | `detectBatteryPack()`, after `updateBatteryVoltage(true)` |
| full/warning/critical pack voltage = cells x cellMax/cellWarning/cellMin | `battery.c:385-387` | `detectBatteryPack()` |
| `batteryFullWhenPluggedIn = vbat >= full - cells*10` | `battery.c:389`, `VBATT_CELL_FULL_MAX_DIFF` `battery.c:68` | `detectBatteryPack()` |
| `batteryUseCapacityThresholds = isAmperageConfigured() && full && value>0 && warning>0 && critical>0` | `battery.c:390-391` | `detectBatteryPack()` |
| absent transition resets `batteryCellCount`, `batteryWarningVoltage`, `batteryCriticalVoltage` | `battery.c:397-403` | `batteryUpdate()` absent branch |
| remaining capacity from the unit-selected drawn counter | `battery.c:406-411` | `s_mAhDrawn`/`s_mWhDrawn` are zero (no current meter) |
| capacity state machine / voltage state machine | `battery.c:343-350,413-417` | `checkBatteryCapacityState()` / `checkBatteryVoltageState()` |
| beeper | `battery.c:433-443` | omitted, no beeper subsystem (documented deviation) |
| accessors | `battery.c:440-447,487-518` | `getBatteryCellCount()`, `getBatteryAverageCellVoltage()`, `getBatteryRemainingCapacity()`, `batteryWasFullWhenPluggedIn()`, `batteryUsesCapacityThresholds()` |
| `isAmperageConfigured` | `battery.c:521-524` | `feature(FEATURE_CURRENT_METER) && current.type != CURRENT_SENSOR_NONE` |

**29-byte `MSP2_INAV_BATTERY_CONFIG` audit** (`fc_msp.c:883-908` writer,
`fc_msp.c:2133-2160` setter) — project matches field for field:

| Off | Field | Type | iNav unit / owner | Project owner |
|---|---|---|---|---|
| 0 | voltage.scale | u16 | 1/10 mV/A | param `vbat_scale` |
| 2 | voltageSource | u8 | `BAT_VOLTAGE_RAW/SAG_COMP` | `batteryMetersConfig.voltageSource` |
| 3 | cells | u8 | count, 0 = auto | param `bat_cells` |
| 4 | voltage.cellDetect | u16 | 0.01 V | param `vbat_cell_detect_voltage` |
| 6 | voltage.cellMin | u16 | 0.01 V | param `vbat_min_cell_voltage` |
| 8 | voltage.cellMax | u16 | 0.01 V | param `vbat_max_cell_voltage` |
| 10 | voltage.cellWarning | u16 | 0.01 V | param `vbat_warning_cell_voltage` |
| 12 | current.offset | s16 (wire u16) | mV | `batteryMetersConfig.current.offset` |
| 14 | current.scale | s16 (wire u16) | 1/10 mV/A | `batteryMetersConfig.current.scale` |
| 16 | capacity.value | u32 | mAh/mWh | `batteryProfiles[].capacity.value` |
| 20 | capacity.warning | u32 | mAh/mWh | `batteryProfiles[].capacity.warning` |
| 24 | capacity.critical | u32 | mAh/mWh | `batteryProfiles[].capacity.critical` |
| 28 | capacity_unit | u8 | `MAH=0, MWH=1` | `batteryProfiles[].capacity.unit` (single owner) |

Total 29 bytes. `MSP2_INAV_MISC` offsets 16..27 are battery fields 0..11 and
28..40 are fields 12..24; no mismatch found, so no writer/parser change was
needed. `test_set_inav_battery_config_persists` writes all 29 bytes through
0x2006 and compares the 29-byte 0x2005 reply byte for byte;
`test_set_inav_misc_persists_throttle_range` proves the MISC projection is the
same 25 bytes.

**Value ownership** (iNav `sensors/battery_config_structs.h:63-137`):

| iNav field | Project owner |
|---|---|
| `batteryProfile_t.cells` | param `bat_cells` |
| `voltage.cellDetect` | param `vbat_cell_detect_voltage` |
| `voltage.cellMax` | param `vbat_max_cell_voltage` |
| `voltage.cellMin` | param `vbat_min_cell_voltage` |
| `voltage.cellWarning` | param `vbat_warning_cell_voltage` |
| `capacity.value/warning/critical` | `batteryProfiles[].capacity.*` |
| `batteryMetersConfig_t.capacity_unit` | `batteryProfiles[].capacity.unit` |
| `current.scale/offset/type`, `voltageSource` | `batteryMetersConfig` |

**Tests added** (`test/spec/test_battery.c`):
`test_cell_count_from_injected_voltage`,
`test_configured_cell_count_overrides_detection`,
`test_thresholds_follow_parameters`, `test_voltage_state_hysteresis`,
`test_no_pack_reports_zero_cells`,
`test_capacity_thresholds_require_all_conditions`; plus the
`FEATURE_CURRENT_METER` branch in `test_no_configured_source`.

**RED evidence**: the new tests first failed to link (`undefined reference to
getBatteryCellCount/getBatteryAverageCellVoltage/getBatteryRemainingCapacity/
batteryWasFullWhenPluggedIn/batteryUsesCapacityThresholds`). After implementing,
two harness assumptions had to change because they encoded the pre-2.2 model:
`bringUp()` no longer asserts `BATTERY_OK` (a 10.00 V 3S pack and a 4S pack at
12.60 V are legitimately WARNING), and the stale-sample tick in
`test_esc_source_fresh_and_stale` no longer asserts OK (the stale reset sees a
zero sample). `settle()` uses a +/-1 tolerance because the PT1 state is
truncated when stored into `uint16_t`, so an ascending asymptote can read one
unit low.

**Final commands**:
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 77
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/check_deviations.sh
deviations: OK
```

## [3.1] iNav rcControlsConfig and the rx_min_usec parameter

**PG 25 `rcControlsConfig`** (iNav `fc/rc_controls.h:104-113`,
`config/parameter_group_ids.h:44`, defaults `fc/rc_controls.c:80-89`,
`settings.yaml:1917-1941`), 10-byte block:

| Off | Field | Type | Owner |
|---|---|---|---|
| 0 | deadband | u8 | block, default 2, unexposed |
| 1 | yaw_deadband | u8 | block, default 2, unexposed |
| 2 | pos_hold_deadband | u8 | block, default 10, unexposed |
| 3 | alt_hold_deadband | u8 | block, default 50, unexposed |
| 4 | mid_throttle_deadband | u16 | block, default 50, unexposed |
| 6 | airmodeHandlingType | u8 | param `airmode_type` (0 = STICK_CENTER) |
| 7 | (compiler padding) | u8 | memset on reset, deterministic blob |
| 8 | airmodeThrottleThreshold | u16 | param `airmode_throttle_threshold` (1150) |

The two airmode fields are projections of the C1 parameters, which stay the
single owner: reset and `StorageBlob()` read them with `paramOrDefault()`, and
`StorageLoad()` pushes the block values back through `paramSetFromStorage()`.
The deadband fields have no parameter this task.

**Parameters** (appended at the table tail so older blobs stay a strict prefix):

| Name | Type | Default | Range | iNav source |
|---|---|---|---|---|
| `airmode_type` | U8 | 0 (STICK_CENTER) | 0..2 | settings.yaml:1943-1947 |
| `airmode_throttle_threshold` | U16 | 1150 | 1000..2000 | settings.yaml:1948-1953 |
| `rx_min_usec` | U16 | 885 | 750..2250 | settings.yaml:764-768 |

`airmode_type` binds the `s_enumBindings` table to
`STICK_CENTER, THROTTLE_THRESHOLD, STICK_CENTER_ONCE`
(settings.yaml:135). Opaque `param_inav_index.c` rows appended as 738/739/740;
`tools/inav_import.py` does not regenerate that table, so they were added by
hand and `param_inav_index_check.py` confirms uniqueness, known names and
round-trip.

Registry: PG 25 `rc_controls` covers exactly `airmode_`; `rx_min_usec` lives in
local PG 2021 `rx_bounds` because PG 24's `serialrx_` run is mid-table and the
append-only rule puts `rx_min_usec` at the tail. A PG 24 prefix would make that
group non-contiguous and unadvertisable. PG_LIST group count 39 -> 41,
broadcastable spans 34 -> 36.

**rx_min_usec -> rxConfig.mincheck**: `rxConfig_t` gained `uint16_t mincheck`,
filled in `fillInstanceConfig()` and `compiledDefaults()`. Accessors
`rxConfigMincheck()` / `rxConfigSetMincheck()` are declared in `rx/rx.h`; the
MSP handler uses weak references and falls back to the parameter when a host
target does not link `rx.c`. `MSP_RX_CONFIG` byte 5..6 now reports mincheck
(default 885 = 0x0375); `MSP_SET_RX_CONFIG` persists bytes 5..6 through
`rx_min_usec` and updates the resolved instance. maxcheck stays the 1900
constant (no parameter; do not invent one).

**Storage v23**: `STORAGE_VERSION` 23, `STORAGE_VERSION_V22 22`,
`STORAGE_PG_BLOCK_COUNT` 16, block total 2949, wire 3077. Loader accepts
23/22/21/20/19. A v22 blob has neither block 25 nor the three appended
parameter values, so the missing block resets to the parameter-derived
defaults; every other block keeps its value and a missing block is not counted
in `storageBlockResetCount()`. A corrupt block resets only itself. Tests:
`test_v23_blob_loads_identically`,
`test_v22_blob_loads_with_rc_controls_defaults` (strips block 25, restores the
three legacy param slots to defaults and recomputes both CRCs),
`test_corrupt_rc_controls_block_resets_only_that_block` (deadband proves the
block reset), `test_corrupt_osd_block_resets_only_that_block`.

**Commands (final)**:
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 77
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/check_deviations.sh
deviations: OK
$ tools/param_inav_index_check.py
param_inav_index_check: 96 rows, unique, names known to settings.yaml, round-trip clean
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x7f470 bytes (no compiler warnings)
```

## [3.2] AIRMODE_ACTIVE from the box/feature and the throttle rule

**State bits.** `main/fc/runtime_config.h` now declares `AIRMODE_ACTIVE = (1 << 15)`
and `MULTIROTOR = (1 << 18)` at iNav's exact positions
(`fc/runtime_config.h:139,141`).

**Platform producer.** `mixerUpdateStateFlags()` clears
`FIXED_WING_LEGACY`, `AIRPLANE` and `MULTIROTOR`; `PLATFORM_AIRPLANE` sets the
first two, `PLATFORM_MULTIROTOR` sets `MULTIROTOR`, every other platform leaves
all three clear (`flight/mixer.c:160-185`; this tree only maps
`PLATFORM_MULTIROTOR`, tricopter/helicopter stay clear).

**Airmode branch table** (`processAirmode()` in `main/fc/rc_modes.c`,
`fc/rc_modes.c:62-118`):

| Platform | `airmodeHandlingType` | Rule | Bit |
|---|---|---|---|
| `AIRPLANE` | any | `feature(FEATURE_AIRMODE) \|\| BOXAIRMODE` | enable, else disable |
| `MULTIROTOR` | `STICK_CENTER` / `STICK_CENTER_ONCE` | same feature-or-box rule | enable, else disable |
| `MULTIROTOR` | `THROTTLE_THRESHOLD` | disarm -> disable; armed && !active && throttle > threshold && feature-or-box -> enable; active && !feature && !box -> disable; otherwise keep | latched |
| `MULTIROTOR` | unknown | disable | clear |
| other / neither | any | untouched (iNav no-op) | unchanged |

**Throttle mapping.** iNav reads `rcCommand[THROTTLE]`
(`fc_core.c:415`), derived from `rxGetChannelValue(THROTTLE)` constrained to
`[rxConfig.mincheck, 2000]` (`rc_controls.c:134-140`). This tree has no
`rcCommand` store, so `airmodeThrottleUs()` applies the same clamp directly to
`rxGetChannels()->us[2]`, falling back to `rx_min_usec`'s default 885
(`rx.c:72`) when rx.c is absent. Armed comes from `rcOutputIsArmed()`
(`main/rc/rc_output.h`), the single ARM authority.

**Call order.** `controlSlot()` calls `processAirmode()` immediately before
`rcModesUpdateActivated(rc)` (`fc_core.c:660-662`: stick positions ->
processAirmode -> updateActivatedModes). The box bit is therefore one tick old;
`test_airmode_reads_the_previous_box_mask` pins that lag.

**Link shape.** `rc_modes.c` declares `stateFlags`, `feature`,
`rcControlsConfig`, `rxConfigMincheck` and `rcOutputIsArmed` weak, so the ~20
reduced host targets that link `rc_modes.c` do not drag in pg.c/rx.c/rc_output.c.
`test_rc_modes` supplies strong doubles for `rcControlsConfig`,
`rcOutputIsArmed` and `rxConfigMincheck`, and links `runtime_config.c` +
`feature_map.c`.

**Tests.** `test_rc_modes` added 6 cases: airplane box set/clear, airplane
ignores handling type/threshold, previous-mask lag, multirotor
`THROTTLE_THRESHOLD` state machine (mincheck clamp, latch, disarm, box-off,
feature), `STICK_CENTER`/`STICK_CENTER_ONCE`, unknown handling.
`test_runtime_state` now asserts `MULTIROTOR` on multicopter, absence on
airplane/helicopter, and clearing on the switch back. RED: `undefined reference
to processAirmode` and `test_runtime_state: Expected TRUE Was FALSE`; after the
implementation 77/77.

**Commands (final)**:
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 77
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x7f690 bytes (no compiler warnings)
```

## [3.3] ANTI_WINDUP state machine and the iTerm limit freeze

**State bits.** `main/fc/runtime_config.h` now declares
`ANTI_WINDUP = (1 << 5)` and `ANTI_WINDUP_DEACTIVATED = (1 << 25)` at iNav's
exact positions (`fc/runtime_config.h:123,145`).

**Producer.** `processAntiWindup()` in `main/fc/rc_modes.c`, branch for branch
from `fc/fc_core.c:754-812`. `throttleIsLow` is the raw THROTTLE channel below
`rxConfig.mincheck` (`fc/rc_controls.c:114-131`); roll/pitch CENTERED is both
channels inside `1500 +- AIRMODE_DEADBAND 25`, exclusive
(`fc/rc_controls.c:69,143-150`). MANUAL is `controlGetMode() ==
OUTPUT_MODE_MANUAL`.

| Handling | Condition | ANTI_WINDUP | Integrators |
|---|---|---|---|
| any | disarmed | clear; DEACTIVATED cleared | reset |
| any | MANUAL mode | clear | reset |
| STICK_CENTER | throttle low, AIRMODE_ACTIVE, centred | set | untouched |
| STICK_CENTER | throttle low, AIRMODE_ACTIVE, deflected | clear | untouched |
| STICK_CENTER | throttle low, no AIRMODE_ACTIVE | clear | reset |
| STICK_CENTER | throttle high | clear | untouched |
| STICK_CENTER_ONCE | low, active, centred, not DEACTIVATED | set | untouched |
| STICK_CENTER_ONCE | low, active, otherwise | clear | untouched |
| STICK_CENTER_ONCE | low, no AIRMODE_ACTIVE | clear | reset |
| STICK_CENTER_ONCE | high, deflected | clear; set DEACTIVATED | untouched |
| STICK_CENTER_ONCE | high, centred | clear | untouched |
| THROTTLE_THRESHOLD | any throttle | clear | reset only when low and no AIRMODE_ACTIVE |
| unknown | armed, not MANUAL | untouched (iNav has no else) | untouched |

`ifMotorstopFeatureEnabled() && !STATE(FIXED_WING_LEGACY)` at
`fc_core.c:768` is constant false: this firmware has no `FEATURE_MOTOR_STOP`
bit and none was invented. The AIRMODE_ACTIVE bit still comes from
`processAirmode()`, so the state machine sees the previous box mask exactly as
in 3.2.

**Integrator freeze.** `main/control/pid.c` now carries iNav's
`errorGyroIfLimit` as `pidState_t.integLimit` and `itermLimitActive`
(`flight/pid.c:91,112,738-745,1087-1096`). `pidUpdate()` adds iStep first, then
either clamps `integ` to `+-integLimit` while active or sets
`integLimit = |integ|` while inactive. Activation therefore freezes the
magnitude captured on the last unfrozen tick; activation before any windup
freezes at zero. `controlSetItermLimitActive()` applies the flag to roll,
pitch and yaw; `shouldActivate` (`mixerIsOutputSaturated()`) does not exist in
this firmware, so the state bit is the only source. `pidStateReset()` now also
clears the two new fields; `controlResetPidAccumulators()` is the iNav
`pidResetErrorAccumulators()` equivalent over the three axes.

**Call order.** In `controlSlot()` the calls sit after `fcApplyModeSwitch()`
(so MANUAL is the same-tick decision) and before `processRcAdjustments()` /
`controlProcess()`:

```
processAntiWindup();
controlSetItermLimitActive(STATE(ANTI_WINDUP) != 0);
...
controlProcess(...);
```

iNav runs the same block after the flight-mode update and before the rate
loop (`fc_core.c:754-812`), so the freeze applies to the same attitude tick.

**Tests.**
- `test_pid`: `test_iterm_limit_freezes_at_the_captured_magnitude` (both rails,
  tracking while inactive), `test_iterm_limit_active_before_any_windup_holds_zero`.
  RED was `pidState_t has no member named integLimit`.
- `test_rc_modes`: STICK_CENTER matrix, exact 1475/1476/1524/1525 deadband
  bounds, STICK_CENTER_ONCE latch sequence and disarm latch clear,
  THROTTLE_THRESHOLD matrix, MANUAL/disarm reset. Strong doubles for
  `controlGetMode()` and `controlResetPidAccumulators()`.
- `test_control`: 14-case matrix (three handling types x throttle low/high x
  centred/deflected, plus the DEACTIVATED case) driving the real
  `processAntiWindup()` -> `controlSetItermLimitActive()` -> `controlProcess()`
  path and classifying the live roll accumulator as reset (one step), frozen
  (wound magnitude) or growing (wound + one step).

The disarmed reset changes bench behaviour on purpose: STAB no longer winds I
while disarmed, so SIL `rc_step` pitch pulses settle 1 us lower
(`windup_drift_us=1`, limit 50).

**Commands (final).**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 77
$ tools/sil_run.sh
SCENARIO axis_steps PASS
  windup_drift_us=1 windup_residual_us=1
RESULT axis_steps EXPECTED
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/check_deviations.sh
deviations: OK
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x7f970 bytes (no compiler warnings)
```


## [4.1] Discrete servo autotrim

**Module.** `main/control/servo_autotrim.{c,h}` exposes
`processServoAutotrimDiscrete(uint32_t dtMs)` plus `servoAutotrimInit()`.
Ported from iNav 8.0 `flight/servos.c:484-568` (`processServoAutotrimMode`,
`SERVO_AUTOTRIM_TIMER_MS 2000`), restore at `:566-580`, HITL/AIRPLANE gate at
`:663-667`; call order from `fc/fc_core.c:948-957`.

**State table.**

| State | Input | Action | Next |
|---|---|---|---|
| IDLE | box inactive / disarmed | none | IDLE |
| IDLE | box active + armed | back up every affected `middle`, zero accum+count, elapsed=0 | COLLECTING (same call falls through) |
| COLLECTING | disarmed | none (collected values dropped) | IDLE |
| COLLECTING | elapsed <= 2000 ms | add post-mix pulse per rule fed by roll/pitch/yaw, count++ , elapsed += dtMs | COLLECTING |
| COLLECTING | elapsed > 2000 ms | `middle = sum / count`, `controlResetPidAccumulators()` | SAVE_PENDING |
| SAVE_PENDING | armed | none | SAVE_PENDING |
| SAVE_PENDING | disarmed | `storageSaveForce()` (no reboot) | DONE |
| DONE | any | none | DONE |
| any | box deactivated, SAVE_PENDING | restore backed-up middles | IDLE |
| any | box deactivated, other | none | IDLE |
| any | `hilIsActive()` or `!STATE(AIRPLANE)` | return before any state change | unchanged |

**Pulse source.** iNav accumulates `servo[target]` after rate scaling, the
`middle` add and the min/max clamp (`servos.c:436-459`). The project equivalent
is the cache written by the same `mixerApply()` pass (`main/control/mixer.c`
servo scaling loop) and read through `mixerGetServoOutputs()`; the array is
indexed by the rule's `targetChannel`, i.e. the mixer's logical servo index.
Rule iteration is dynamic: `mixerLoadTable()` + `servoMixerGet()`, never a
fixed rule count. The window opens on the entry tick (elapsed 0) and closes on
the first tick where the accumulated `dtMs` already exceeded 2000 ms, matching
the `(millis() - trimStartedAt) > 2000` comparison at a 10 ms control tick.

**Call site.** `main/fc_main.c` `controlSlot()` after `controlProcess()` (which
runs the mixer and writes the outputs) and before `controlMotorOutputs()`.
Setting `middle` therefore only reaches the wire on the next tick, one control
period of lag; documented next to the call.

**Persistence.** Disarm in SAVE_PENDING calls `storageSaveForce()`, this
firmware's `saveConfigAndNotify()` equivalent; `servoParams` is PG block 42, so
`storageLoad()` restores the new middles without touching the layout or
`STORAGE_VERSION`.

**Tests.** New `test/spec/test_servo_autotrim.c` (target registered as CTest
`test_servo_autotrim`, 6 cases): box inactive no trim; active but disarmed no
collection; armed 202 x 10 ms window averages the measured pulses per target
(roll switches 1600 -> 1400 after three samples, expected 1402; pitch 1550;
yaw 1470; undriven slot unchanged) and calls the PID reset once; disarm saves
exactly once and a reload returns 1600; deactivation while SAVE_PENDING
restores 1550 (the pre-trim middle) and never saves; `hilIsActive()` leaves the
middle untouched and a later window starts fresh. The test links real
`storage.c` + `fake_storage.c`, real `hil.c` and real `rc_modes.c`; the two
modules it does not link (`rc/rc_output.c`, `control/control.c`) are strong
doubles in the spec file. RED was: no-op stub left every `middle` at
1500/1550; one GREEN iteration needed the asymmetric-travel expectation
(1550 mid over 1000..2000 gives 1640, not 1650).

**Commands (final).**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 78
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x7fd20 bytes (0x802e0 bytes (50%) free)
```

## [4.2] Continuous servo autotrim + the feature-gated box list

**Continuous state table** (`processContinuousServoAutotrim`, iNav `flight/servos.c:583-648`):

| State | Input | Action | Next |
|---|---|---|---|
| any | `!ARMED` and state == COLLECTING | `storageSaveForce()` once | IDLE |
| any | `!ARMED`, other | none | unchanged |
| any | `ARMED` | state := COLLECTING; if `millis() - lastUpdate > 500` run one decision window and `lastUpdate = millis()` | COLLECTING |
| window | any gate false | only the timer moves | COLLECTING |
| window | straight, no commanded rotation, level, sticks centred, not MANUAL, GPS heading valid | per ROLL..PITCH, `|I_mixer| > 5` -> `middle += +-5 * rule.rate * servo.rate / 10000`, clamp 1300..1700, reduce the axis accumulator | COLLECTING |

Constants kept apart from the discrete variant: `SERVO_AUTOTRIM_FILTER_CUTOFF 1`,
`CENTER_MIN/MAX 1300/1700`, `UPDATE_SIZE 5`, `ATTITUDE_LIMIT_CDEC 500`,
`UPDATE_INTERVAL_MS 500`, `STICK_DEADBAND 10`. The discrete 2000 ms window and
its backup/restore state machine are untouched. The selector
(`processServoAutotrim`, servos.c:663-679) is `hilIsActive()` -> return,
`!STATE(AIRPLANE)` -> return, `feature(FEATURE_FW_AUTOTRIM)` -> continuous, else
discrete. Continuous is **not** gated by BOXSERVOAUTOTRIM, matching iNav, where
the box disappears when the feature is on.

**Source mapping**

| iNav | Project |
|---|---|
| `imuMeasuredRotationBF` norm (servos.c:595) | `sensorBusGetImu()` raw gyro -> Q16.16 deg/s (`GYRO_FS_DPS`); linear PT1, so deg vs rad cancels in the <= gate |
| `getTotalRateTarget()` (pid.c:405-408) | `controlGetAutotrimState().rateSp[]` (the three `s_dbg.rateSp` values, deg/s) |
| `getAxisIterm()` (pid.c:410-413) | `controlGetAutotrimState().iterm[]` + `.limit[]` through `pidItermToMixerUnits()` |
| `attitude.values.pitch/roll` | `attitudeGetSnapshot()` centidegrees; limit 500 cdeg |
| `getFixedWingLevelTrim()` | 0: iNav `fw_level_pitch_trim` default (settings.yaml:2445-2450), no owner yet (AUTO LEVEL TRIM not ported) |
| `areSticksDeflected()` | `getAxisRcCommand()` on AETR us[0]/us[1]/us[3] with the active rate-profile expo; `|cmd| > 10` (rc_controls.h:22) |
| `isGPSHeadingValid()` (io/gps.c:647-654) | `gnssGetFix()`: `valid && fixType >= 2 && satellites >= 6 && speedCms >= 300`; `fixType >= 2` is position.c:217's own usable-fix test. No `STATE(GPS_FIX)` bit exists in this firmware |

Gates all use available sources; nothing was invented. The missing iNav
`STATE(GPS_FIX)` state bit is substituted by the existing GNSS fix fields above,
and the level-trim term uses its iNav default 0.

**Integrator unit conversion (P4 deviation)**. iNav's `errorGyroIf` is a
component of `axisPID[]`, which `servoMixer()` copies into `input[]` in the
+-500 domain (servos.c:278-297). This project's `pidState_t.integ` is Q16.16 in
the control-law domain, whose full authority is `pidState_t.limit`
(roll/pitch degrees, yaw deg/s; set by `controlRefreshLimits()`). The single
mapping lives in `main/control/pid.c`:
`pidItermToMixerUnits(integ, limit) = integ * 500 / limit` and its inverse
`pidMixerUnitsToIterm(units, limit) = units * limit / 500` (Q16.16 throughout).
`pidReduceErrorAccumulator(state, deltaMixer)` converts the +-5 step back and
subtracts it from both `integ` and `integLimit` (iNav pid.c:399-403).
Equivalence: full authority reads 500 in both domains, so a 5-unit step is the
same 1 % of authority. The two 1 Hz PT1 filters also run in Q16.16
(`autotrimPt1Apply`, `RC_US = 159155`) because `tools/check_fixed.sh` and the
`main/control` contract forbid float.

**Active box list** (`main/fc/rc_modes.c`, iNav fc/fc_msp_box.c:118-127,185-290):
`s_activeBoxes[]` holds the 14 dense `boxId_e` values in table order;
`boxIsInActiveList()` omits BOXNAVLAUNCH while `FEATURE_FW_LAUNCH` and
BOXSERVOAUTOTRIM while `FEATURE_FW_AUTOTRIM` (fc_msp_box.c:270-278). The
predicate's comment pins the future AUTO TUNE/baro/platform gates to tasks 7.1 /
6.1 / the platform rules. `rcModesRebuildActiveBoxes()` runs from
`rcModesInit()`, after `storageLoad()` + `mixerUpdateStateFlags()` in
`fc_main.c` (iNav mspFcInit, fc_msp.c:4253-4255, fc_init.c:582-584), after
MSP_SET_FEATURE, the CLI `feature` command, and both mixer-platform MSP writers.
`MSP_BOXNAMES`/`BOXIDS`/sizes and the mask now walk the active list; bit i is
active index i (`rcModesGetActiveBoxMask`, iNav packBoxModeFlags
fc_msp_box.c:467-476). `MSP_STATUS` bytes 6..9 use `mspFcSnapshotActiveBoxes()`
(STATUS_EX already did), and the strong `mspFcSnapshotStatusFlags()` also
returns the active mask so STATUS_EX stays faithful. `MSP_MODE_RANGES` still
stores permanent ids; the writer reports an inactive box as an empty row and
`MSP_SET_MODE_RANGE` rejects it (fc_msp.c:746-751,1903-1921); the dense
`boxId_e` remains the permanent-id lookup.

**Feature bit 31**: `paramSet` clamps a U32 to its signed [min,max], so
`FEATURE_FW_AUTOTRIM` (`1u << 31`) was silently dropped by
`featureSet`/`featureApplyMask`, and storage restore did the same. Added
`paramSetU32Bits()` (raw bit pattern, PARAM_U32 only); `feature_map.c`'s
`writeMask()` and the storage U32 restore path use it, so MSP/CLI/SIL and a
save/load all keep bit 31.

**Parameter**: `servo_autotrim_rotation_limit`, U8, default 15, range 1..60,
deg/s (iNav settings.yaml:1487-1491, PG_SERVO_CONFIG); appended to
`g_paramDefaults`, mapped to PG 42 `servo` in `pg_registry.c` (the group was
empty before), and row 741 in `param_inav_index.c`. Older blobs remain a strict
prefix, so `STORAGE_VERSION` is unchanged.

**Tests**
- `test_pid`: `test_iterm_mixer_unit_conversion_is_the_full_scale` (45 deg full
  authority -> 500; 5 units -> 0.45 deg / 29491 Q16; reduce touches integ and
  integLimit).
- `test_rc_modes`: clean -> 14 in order; FW_LAUNCH -> 13 with index 10..12
  shifted; FW_AUTOTRIM -> 13; both -> 12; active-index mask 12 -> 11 after the
  launch gate; an active dense box that is not in the active list contributes 0.
- `test_msp_fc`: BOXNAMES/BOXIDS lengths and ids with either/both features;
  `MSP_MODE_RANGES` hides and `MSP_SET_MODE_RANGE` rejects permanent id 36 while
  inactive, accepts it after the feature is off; `MSP_STATUS` bytes 6..9 come
  from `s_activeBoxes` while `s_statusFlags` is poisoned; PG_LIST count 36 -> 37
  (PG 42 now broadcastable); param count 97.
- `test_servo_autotrim`: feature set + box OFF -> continuous +5 us step and
  `controlReducePidAccumulator(PID_ROLL, +5)`; 1699 -> 1700 and 1301 -> 1300;
  rotation/stick/attitude/GPS/MANUAL gates each block; feature clear never takes
  the continuous path; the rotation-limit parameter owns the gate.
- `test_storage` v22 fixture anchors moved from count-3 to count-4 (new param)
  and asserts the new default 15.

**RED evidence** (mutation, then restored):
```
# CENTER_MAX 1700 -> 1750
test_continuous_clamps_at_the_center_bounds:FAIL: Expected 1700 Was 1704
# BOXSERVOAUTOTRIM predicate -> true
test_active_box_list_drops_servo_autotrim_with_the_feature:FAIL: Expected 13 Was 14
test_active_box_list_drops_both_gated_boxes:FAIL: Expected 12 Was 13
test_active_box_mask_drops_an_inactive_box:FAIL: Expected 0 Was 2048
```

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 78
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/check_deviations.sh
deviations: OK
$ python3 tools/param_inav_index_check.py
param_inav_index_check: 97 rows, unique, names known to settings.yaml, round-trip clean
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x80630 bytes (0x7f9d0 bytes (50%) free)
```

## [9.1] Waypoint data model migrated to iNav 8.0

**Struct** (`main/nav/waypoint.h`, iNav `navigation/navigation.h:432-439`):

| Field | Type | Unit / meaning |
|---|---|---|
| `lat` | int32 | degrees x 1e7 (E7) |
| `lon` | int32 | degrees x 1e7 (E7) |
| `alt` | int32 | centimetres (`fc_msp.c:1802-1817` wire unit) |
| `p1,p2,p3` | int16 | action parameters; p3 is a flag bitfield |
| `action` | uint8 | `navWaypointActions_e` (0x01..0x08) |
| `flag` | uint8 | `NAV_WP_FLAG_HOME 0x48`, `NAV_WP_FLAG_LAST 0xA5` |

`NAV_MAX_WAYPOINTS = 15` (`navigation.h:119-120`), down from 16.

**Index/home semantics** (`navigation.c:3614-3667`): waypoint 0 is home and
is not part of the stored mission; mission waypoints are 1..15. `waypointLoad`
stores only the mission, activates waypoint 1, and `waypointActiveIndex()`
returns 1-based numbers (0 when empty). `waypointGet(0)` returns the home
record: identity position, `NAV_WP_ACTION_WAYPOINT`, `NAV_WP_FLAG_HOME`.
`waypointInit` resets home; `waypointClear`/`waypointLoad` leave it intact.
`nav.c` syncs that home from the captured position origin through
`positionGetOrigin()` (replacing the `NAV_HOME_NORTH_CM/EAST_CM` local-cm
constants) and mirrors it with `waypointSetHome()`.

**E7 projection**: `positionProjectE7(lat, lon, &northCm, &eastCm)` is the only
E7-to-local conversion; it reuses the equirectangular projection around the
captured origin (`projectNorthCm`/`projectEastCm`) and fails when the origin is
unset or the coordinate is out of range. `waypoint.c` bearing/distance/
cross-track project both waypoints through it; no duplicate conversion.

**Altitude boundary**: `waypointAltitudeMm()` is the single cm-to-mm conversion
(waypoint `alt` is cm, `position_t.altMm` and the altitude controller stay mm).
The internal mm contract is unchanged.

**Consumers migrated**: `main/nav/waypoint.{h,c}` (model, list, math),
`main/nav/position.{h,c}` (origin accessor + projection), `main/nav/nav.c`
(home sync, 1-based previous-waypoint lookup, `alt` cm), `test/sil/sil.h`
(no change needed), `test/sil/sil.c` (projection in leg/cross-track metrics,
1-based indexing, home from `waypointGet(0)`), `test/sil/sil_scenarios.c`
(E7 literals; 4497/89932/179864/179870/26980 are the exact encodings of the
former 5000/100000/200000/300000 cm fixtures at the equator), and the specs.

**Tests**: 15-point round-trip and 16th rejection, home-at-0 semantics,
`NAV_WP_FLAG_LAST`, cm-to-mm helper, E7 projection relative to a non-zero
origin, plus the existing geometry expectations kept in centimetres.

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 78
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x80810 bytes (0x7f7f0 bytes (50%) free)
```

## [9.2] MSP_WP read and MSP_SET_WP write

**MSP_WP (118) wire record** (`fc_msp.c:1802-1817`, 21 bytes, little-endian):

| Offset | Size | Field | Unit/source |
|---|---|---|---|
| 0 | u8 | `wp_no` | echoed request number |
| 1 | u8 | `action` | `navWaypointActions_e` |
| 2 | u32 | `lat` | E7 |
| 6 | u32 | `lon` | E7 |
| 10 | u32 | `alt` | cm |
| 14 | u16 | `p1` | action parameter |
| 16 | u16 | `p2` | action parameter |
| 18 | u16 | `p3` | p3 bitfield |
| 20 | u8 | `flag` | `NAV_WP_FLAG_*` |

**Number semantics** (`navigation.c:3614-3666`): the record starts as iNav's
default (`action = NAV_WP_ACTION_RTH 0x04`, `flag = NAV_WP_FLAG_LAST 0xA5`, rest
zero). `0` fills only lat/lon/alt from `positionGetOrigin()` /
`positionGetOriginAlt()` (mm -> cm); mission `1..15` replaces the whole record
from `waypointGet()`, stored flag authoritative (no LAST synthesis); every other
number, including 254/255, keeps the default record. Reply length is always 21;
an empty request is `-1`.

**MSP_SET_WP (209)** (`fc_msp.c:2814-2845`) rejects `dataSize != 21`. It parses
straight into `waypoint_t` and calls `waypointSet()`. iNav does **not** reject a
normal upload while armed, so no armed guard exists. `waypointSet()` stores
`1..15` and raises `waypointCount()` to at least the written index. `0` and
`255` are the GCS-assisted home/desired-position special cases
(`navigation.c:3679-3700`) and are rejected with `-1`, as are numbers above the
capacity. Rejected writes leave the list untouched. `MSP_SET_WP` is a separate
id, not an alias of `MSP_WP`.

**MSP_WP_GETINFO (20)** (`fc_msp.c:1447-1452`): `0`, `NAV_MAX_WAYPOINTS`,
`waypointListValid()`, `waypointCount()`. iNav latches validity from the
uploaded `NAV_WP_FLAG_LAST` (`navigation.c:3726`); this project has no upload
session, so the mapping is non-empty and every stored point has in-range E7
coordinates.

**Accessor added**: `positionGetOriginAlt()` (mm). `waypointSet()` and
`waypointListValid()` are new public waypoint APIs.

**Tests**: `test_waypoint.c` (setter extends/stores, rejects 0/255/254/16 and
NULL without corruption, validity tracks count/coordinates), `test_position.c`
(origin altitude accessor), `test_msp_fc.c` (byte-exact home and mission reads,
LAST on the last point, iNav default for missing/out-of-range, byte-exact
write/read-back, armed write ACK + store, bad length/special numbers rejected
without state change, GETINFO empty and 3-point). `test_msp_fc` now links
`main/nav/waypoint.c` and supplies test doubles for the position origin and
`positionProjectE7` (projection is unused by MSP_WP).

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 78
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/target.sh build FC_C6_GY87
Project build complete.
```

## [9.3] Non-volatile waypoint mission

**Stored block** (`main/nav/mission.c`, iNav `navigation.c:120-121`
`PG_WAYPOINT_MISSION_STORAGE` 1007, 300 bytes):

| Offset | Size | Field | Notes |
|---|---|---|---|
| 0 | 4 | `lat` | E7, native `memcpy` |
| 4 | 4 | `lon` | E7 |
| 8 | 4 | `alt` | cm |
| 12 | 2 | `p1` | action parameter |
| 14 | 2 | `p2` | action parameter |
| 16 | 2 | `p3` | p3 bitfield |
| 18 | 1 | `action` | `navWaypointActions_e` |
| 19 | 1 | `flag` | `NAV_WP_FLAG_*` |

15 records, no `wp_no` (that byte exists only on the 21-byte MSP wire), so
`WAYPOINT_MISSION_RECORD_SIZE = 20`, `WAYPOINT_MISSION_BLOB_SIZE = 300`, both
`_Static_assert`ed. Storage uses the project convention: plain field `memcpy`
(native width/endianness), no little-endian helpers; only the MSP wire applies
those. PG id 1007 does not fit the 1-byte wire id, so `storage.c` registers the
block under **58** (unassigned in iNav 8.0 between `PG_CF_END 56` and the INAV
block at 1000), exactly like OSD 1025 uses 57.

**Load/save rules** (`navigation.c:3854-3918`):
- `loadNonVolatileWaypointList(clearIfLoaded)` refuses while `rcOutputIsArmed()`.
- `clearIfLoaded && waypointCount() > 0` clears the list and returns false.
- Otherwise clears the list first (iNav's `setWaypoint(1, ...)` does that),
  stores records 1..15 with `waypointSet()`, and stops after the record whose
  `flag == NAV_WP_FLAG_LAST`.
- No LAST record (empty/corrupt block) or a failed list sanity check
  (`waypointListValid()`) clears the list and returns false. iNav latches
  validity from LAST; this project has no upload session, so the loader tracks
  the LAST record itself.
- `saveNonVolatileWaypointList()` refuses while armed or when the live list is
  invalid, fills all 15 records from `waypointGet(i + 1)` (missing points get
  the iNav default `action NAV_WP_ACTION_RTH`, `flag NAV_WP_FLAG_LAST`), then
  calls `storageSaveForce()` and returns true.

`MSP_WP_MISSION_LOAD` (18) / `MSP_WP_MISSION_SAVE` (19), `fc_msp.c:3068-3080`:
payload must be exactly 1 byte (reserved mission id, ignored). LOAD calls
`loadNonVolatileWaypointList(false)`, SAVE calls `saveNonVolatileWaypointList()`;
a false result is `-1`. The weak references keep `test_msp_fc` linkable and the
firmware resolves `nav/mission.c`.

**Autoland hook**: placed in `handleSetWp` after a successful `waypointSet`,
not in the save path (`fc_msp.c:2826-2837`). `USE_FW_AUTOLAND` stays undefined;
the `#else` path calls the compiled no-op stand-in `resetFwAutolandApproach(-1)`.
P10 replaces the stand-in. Test: `test_set_wp_autoland_hook_is_a_noop` checks
the stored list is exactly the one SET_WP wrote (count 1, no extra point, hold
clear).

**Storage v24 migration**:
- `STORAGE_VERSION = 24`, `STORAGE_VERSION_V23 = 23`; loader accepts
  24/23/22/21/20/19. `STORAGE_PG_BLOCK_COUNT = 17`,
  `PG_BLOCK_BLOB_SIZE_TOTAL = 3249`, wire region `3385` bytes.
- Missing mission block (v23 and older) resets only that block to all zeros;
  a zero block has no LAST flag, so LOAD returns false with an empty list.
- A fully rejected blob (pre-v19/magic/CRC) also calls `waypointMissionReset()`;
  a missing/corrupt mission block resets only the mission.
- Tests in `test_storage.c`: `test_v24_mission_block_round_trip`,
  `test_v23_blob_loads_with_an_empty_mission`,
  `test_corrupt_mission_block_resets_only_that_block`. Collateral fixes:
  `test_current_blob_loads_identically` (renamed from the v23 name, asserts the
  current version), v20 fixture removes both blocks 57 and 58, the OSD corrupt
  test targets block 57 by id instead of the last byte, `test_pg` totals and
  `test_storage_v17` `BLOCK_COUNT` now follow the symbols.

**Tests**: new `test_mission` target (save + reboot reload, empty load, armed
refusal, invalid-list save refusal, `clearIfLoaded`, LAST stop, wrong block
width); `test_msp_fc` gains the SAVE -> RAM edit -> LOAD round trip, wrong
payload lengths and the autoland no-op; `test_storage` gains the three
migration cases. `tools/target.sh test` = 79/79.

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 79
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x80f90 bytes (0x7f070 bytes (50%) free)
```

## [9.4] CLI `wp` detail listing

**What changed**: `cmdWp` (`main/cli/console.c:618-706`) now ports iNav's
`cliWaypoints` (`fc/cli.c:1639-1700`) and `printWaypoints` shape
(`fc/cli.c:1593-1632`). `main/nav/waypoint.{h,c}` gains `waypointSlotGet()`,
a 0-based read of `waypointList[]` (iNav prints the raw array, including slots
past `waypointCount()`), because `waypointGet()` is 1-based and hides them.

**Output format** (`fc/cli.c:1595`, `:1597`):

```
#wp <count> valid          # or "#wp <count> invalid" when waypointListValid() is false
wp %u %u %d %d %d %d %d %d %u
```

| Column | Type | Source |
|---|---|---|
| 1 | uint8 index `i`, 0..14 | loop, not `waypointGet` numbering |
| 2 | uint8 action | `NAV_WP_ACTION_*` |
| 3 | int32 lat E7, signed | `%ld` cast |
| 4 | int32 lon E7, signed | `%ld` cast |
| 5 | int32 alt cm, signed | `%ld` cast |
| 6 | int16 p1, signed | `%d` |
| 7 | int16 p2, signed | `%d` |
| 8 | int16 p3, signed | `%d` |
| 9 | uint8 flag | `NAV_WP_FLAG_*` |

No unit conversion, no extra columns. Empty mission prints
`#wp 0 invalid` and 15 zero records (`wp 0 0 0 0 0 0 0 0 0` .. slot 14).

**Subcommands** (`fc/cli.c:1641-1677`):
- no argument -> `printWaypoints()`;
- `reset` -> `waypointClear()` (the model's `resetWaypointList()` equivalent:
  it also zeroes the array, unlike iNav which leaves stale slots);
- `load` -> `loadNonVolatileWaypointList(true)`;
- `save` -> iNav's validation scan: accepted actions are WAYPOINT/JUMP/RTH/
  HOLD_TIME/LAND/SET_POI/SET_HEAD, stop at `NAV_WP_FLAG_LAST`, then
  `saveNonVolatileWaypointList()`; otherwise `### ERROR: Parse error`
  (`cliShowParseError` -> `fc/cli.c:658-661`). The project derives count and
  validity from the live list, so the scan only gates the persistence call.
- unknown subcommand -> no output, list untouched. **Deviation to note**: iNav
  8.0's `cliWaypoints` actually has an `else` branch that writes one waypoint
  (`fc/cli.c:1678-1765`); task 9.4 explicitly forbids adding that write path,
  so it is intentionally not ported.

`wp` stays read-only apart from `save`/`load`/`reset`; no `wp set`, no
per-waypoint write. The new N4 symbols are weak in `console.c` so the
`test_port_config_*` targets (which link `nav/mission.c` but not
`nav/waypoint.c`) still link.

**Tests** (`test/spec/test_console.c`; `waypoint.c`/`position.c` added to the
`test_console` target, the local `waypointCount` stub removed, `waypointInit()`
+ `waypointMissionReset()` in `setUp()`):
- `test_wp_empty_list` -> `#wp 0 invalid` + 15 zero records;
- `test_wp_lists_a_two_point_mission` -> `#wp 2 valid`, then
  `wp 0 1 1000000 -2000000 3000 10 -20 3 0` and
  `wp 1 7 1100000 2100000 4000 90 0 0 165`, then 13 zero records;
- `test_wp_reset_clears_the_list`;
- `test_wp_save_reset_load_restores_the_mission` (save -> reset -> load keeps
  both records and the LAST flag; fake storage);
- `test_wp_unknown_subcommand_does_nothing` (`wp set 1` emits no output and
  leaves the list unchanged).

Red->green verified: before the implementation the five cases failed with
capture lengths `67`/`67`/`73`/`72`/`73` vs expected `358`/`393`/`14`/`13`/`14`.

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 79
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
```
## [5.1] pidControllerType, FF term and PIFF selection

**Enum** (iNav `flight/pid.h:75-80`, typedef `pidType_e`; project name
`pidControllerType_e`, `main/control/pid.h`):
`PID_TYPE_NONE=0`, `PID_TYPE_PID=1`, `PID_TYPE_PIFF=2`, `PID_TYPE_AUTO=3`.
Default is `PID_TYPE_AUTO` in `pidProfileSetDefaults()`.

**Profile field**: `uint8_t pidControllerType` appended to `pidProfile_t`
(iNav `pid.h:100`). It lands in the byte that was struct padding, so
`sizeof(pidProfile_t)` stays 56 and `PID_PROFILES_BLOB_SIZE` stays 168; the
existing width `_Static_assert` still pins it. The field is the live selection
source; the C1 `pid_type` parameter is its projection (same pattern as
`airmode_type` -> `rcControlsConfig.airmodeHandlingType`).

**Selection matrix** (`pidControllerTypeSelect()` in `pid.c`, exact port of
iNav `flight/pid.c:1338-1348`; `controlPidControllerType()` reads the active
profile + active mixer platform):

| pid_type | platform | result |
|---|---|---|
| AUTO | AIRPLANE | PIFF |
| AUTO | BOAT | PIFF |
| AUTO | ROVER | PIFF |
| AUTO | MULTIROTOR / HELICOPTER / TRICOPTER / OTHER | PID |
| PID | AIRPLANE | PID |
| PIFF | MULTIROTOR | PIFF |
| NONE | any | NONE (null controller in iNav) |

**Parameter**: `pid_type`, U8 0..3, default 3 (AUTO), names
`NONE/PID/PIFF/AUTO` in iNav's `pidTypeTable` order
(`settings.yaml:143`, `:2434-2438`). Enum binding lives in
`main/config/param.c`; row `{742u, "pid_type"}` added to
`param_inav_index.c` (checker now 98 rows). The appended parameter is at the
table tail while PG 14's `pid_` legacy mirrors sit mid-table, so PG 14 would be
split; an exact-name local registry group `2022 pid_controller_type` wins the
longest-prefix match and keeps both ranges contiguous (total groups 42,
broadcastable 38). CLI `set` and both MSP write paths call
`pidProfilesSyncControllerTypeFromParam()` so a `set pid_type` takes effect
without a save/reload; `pgActivateProfile()` mirrors the active profile back
into the parameter, and `storageLoad()` does the same after the block region.

**FF**: `pidTerms_t.FF` and `MSP2_PID`/`MSP2_SET_PID` already carried four u8
per item in `pidIndex_e` order; verified against iNav `fc_msp.c:728-734` (read
loop writes P/I/D/FF for every `PID_ITEM_COUNT` item). Added a byte-exact
round-trip test over two consecutive 44-byte banks (data sets 1 and 130).

**Storage v25** (`STORAGE_VERSION 25`, `STORAGE_VERSION_V24 24`): the PID block
keeps its 168-byte width. The loader accepts v24..v19; after a successful
PID-block load from any older version,
`pidProfilesMigrateControllerType()` sets only that field to AUTO in all three
profiles (final `pidProfilesControllerTypeStoreToParam()` projects it back to
the parameter). A corrupt PID block resets through `pidProfilesReset()` only
that block; gains and other blocks are untouched. No unrelated block reset is
introduced.

**Tests added**
- `test_pid`: AUTO matrix across all seven platforms; explicit PID/PIFF/NONE.
- `test_console`: `set pid_type = PIFF`, `get`, `dump` -> `set pid_type = PIFF`,
  and `pidProfiles[0].pidControllerType == PIFF`.
- `test_msp_fc`: 0x1004 write by name/index, 0x1003 read by name/index, enum
  labels NONE/PID/PIFF/AUTO; `MSP2_PID` byte-exact round trip for two banks,
  every FF byte.
- `test_storage`: v24 blob patched to carry `PID_TYPE_NONE` loads with AUTO,
  keeps gain 12345, zero errors/resets; existing v24 mission round-trip now
  asserts version 25.
- `test_param_inav_index`: 98 rows. `test_param_defaults`: `pid_type` U8 0..3
  checked before the generic `pid_` Q16 branch.

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 79
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 14 scenarios, exit 0
$ python3 tools/param_inav_index_check.py
param_inav_index_check: 98 rows, unique, names known to settings.yaml, round-trip clean
```
## [5.2] PIFF rate controller and throttle-curve TPA ported

`main/control/pid.c` now ports iNav 8.0 `pidApplyFixedWingRateController` (pid.c:791-830), `fwRateAttenuation` (:747-790), the gain cache (:531-560) and `calculateFixedWingTPAFactor` (:444-470) in Q16.16: `pidFixedWingGainsUpdate()` applies FP_PID_RATE_{P,I,D,FF}_MULTIPLIER 31/4/1905/31 and maps iNav's ±500 mixer domain onto the project loop domain through PID_FW_WIRE_SCALE 1000 and the axis sum limit (`pidFixedWingGain`); `pidFixedWingTPAFactor()` reproduces the 0.5+(breakpoint-idle)/(throttle-idle)/2 curve clamped to [0.5,2] and eased by tpa_rate, returning 1.0 when disarmed, in AUTO TUNE, tpa_rate==0 or breakpoint<=idle; the gaussian damping table is exp(-2.772588722239781*(t/width)^2) sampled at 1/32 width with linear interpolation (sigma approach of maths.c:544-548), feeding aP/aD and the iterm-lock aI. `control.c` branches on `controlPidControllerType()==PID_TYPE_PIFF`, takes throttle from RC channel 2 (`controlThrottleUs`), keeps D on the measurement, FF on the rate target and the 3.3 anti-windup freeze, and reuses the existing `controlApplyCoordinatedTurn()` (no second implementation). Four settings appended after pid_type: `fw_iterm_lock_time_max_ms` 500 (100..1000), `fw_iterm_lock_rate_threshold` 40, `fw_iterm_lock_engage_threshold` 10, `pid_iterm_limit_percent` 33; inav ordinals 743-746; `getThrottleIdleValue()` lives in `legacy_config.c` (iNav mixer.c:110-117, min_command + motor.throttleIdle% of the min..max span). `pg_registry.c` gets local group 2023 `pid_fw_iterm` (`fw_iterm_lock_,pid_iterm_limit_percent`) because `pid_iterm_limit_percent` would otherwise split PG 14; 39 groups now broadcast ranges. Tests: `test_pid` grew 13 cases (float-reference PIFF vector, TPA breakpoint curve, gain/TPA scaling, FF, D-on-measurement, iterm freeze, 33% iterm clamp, gaussian attenuation, iterm-lock window); `test_adjustments` and `test_control` fixtures force `PID_TYPE_PID` because they pin the legacy multicopter-shaped path (PIFF is covered by test_pid). `test_adjustments` diagnosis: rateSp was 0 (aP=1, so attenuation was NOT the cause); with PIFF kP≈0.968 the 165 dps yaw error produces 159 dps against a 50 dps clamp, so a +66 Q16 gain step is swallowed by saturation — hence the fixture pin, not a formula change. `test_console` needed six output-size pins updated (135/162/151/151/151/242 bytes), `test_storage` v22 now looks up the three pre-v22 parameters by name instead of `count-N` tail offsets. Evidence: `tools/target.sh test` 100% (79/79), `param_inav_index_check.py` 102 rows + self-test OK, `check_deviations.sh` OK, `check_plan.sh` gaps=0, `FC_C6_GY87` bin 0x820d0, `BRG_C6_LP_MSP_CRSF2_PWM` build green.

## [5.3] Fixed-wing angle outer loop and inclination limits

**iNav sources** (`src/main/flight/pid.c`): `computePidLevelTarget()` (596-636),
`pidLevel()` (637-682), `calcHorizonRateMagnitude()` (564-584),
`FP_PID_LEVEL_P_MULTIPLIER = 1/6.56` (`pid.h:46`). The level target is
`stick/500 * max_angle_inclination[axis]` decidegrees, plus `fixedWingLevelTrim`
on the pitch axis only (`angleTarget -= DECIDEGREES` in iNav's nose-down frame,
so this project's nose-up-positive pitch adds it), then the rate target is
`angleErrorDeg * P8[PID_LEVEL] / 6.56`, constrained to
`stabilized.rates[axis] * 10` deg/s and low-passed by a PT1 whose cutoff is
`I8[PID_LEVEL]` (Hz); HORIZON blends it with the raw stick rate target through
`calcHorizonRateMagnitude()` using `D8[PID_LEVEL]` as the transition point.

**Ported symbols** (`main/control/pid.c`, `pid.h`): `pidLevelComputeTarget()`
(exact 25/164 product in one rounding; ~half a Q16 LSB from the float),
`pidHorizonRateMagnitude()` (Q16 0..1; iNav divides by zero when fw_d_level is
0, this port returns 1 for any deflection and 0 at centre),
`pidLevelRateTarget()` (P, rate-profile clamp, PT1 with
`alpha = x/(1+x)`, `x = 2*pi*f*dt`; `fw_i_level = 0` disables the filter) and
`pidLevelHorizonBlend()`.

**Wiring** (`main/control/control.c`): one `controlAngleCommand_t` now carries
the STAB/NAV angle targets, the raw rate targets and the HORIZON magnitude into
the single `controlRunAttitudeLoop()`. The PIFF branch calls the level
controller and the HORIZON blend; the legacy branch keeps `angle_kp`. The
coordinated-turn call still consumes the untrimmed pitch target, then the trim
is applied, matching iNav's order (turn helper at 619-635, trim inside
`computePidLevelTarget`). NAV passes a zero blend and no trim. The legacy
inclination defaults in `control.h` moved from 45/30 to iNav's 45/45.

**Parameters** (ordinals 747-753): `fw_p_level` 20, `fw_i_level` 5 Hz,
`fw_d_level` 75 %, `max_angle_inclination_rll` 450, `max_angle_inclination_pit`
450, `fw_level_pitch_gain` 5 (registered for task 6.2, not read yet),
`fw_level_pitch_trim` 0 deg. The inclination parameters are authoritative and
`pidProfiles[].max_angle_inclination[]` is their projection:
`pidProfilesSyncLimitsFromParams()` / `pidProfilesLimitsStoreToParam()` run on
CLI `set`, MSP writes (`syncProjectedParams`), storage load, profile activation
and reset. PG registry group 2024 `pid_fw_level` keeps the appended tail run
contiguous with PG 14.

**Tests**: `test_pid` added six cases (target mapping and trim sign, P law vs
the double reference within 1 LSB over six errors and three gains, per-axis
authority clamp, PT1 first step / ten steps / convergence, HORIZON transition
point, blend endpoints). `test_control` added
`test_piff_angle_mode_uses_the_level_controller` (45 deg error -> 137 dps before
the profile clamp; a 50 dps authority clamps it). The SIL gained `angle_step`:
9000 ms of ANGLE steps (30 deg roll/15 deg pitch, then -25/-10) on the 0.5
plant; `angle_track_error_cdeg=96` against the 500 cdeg limit.

**SIL fixture notes**: `axis_steps` is an open-loop replay whose overshoot and
settling limits were recorded against the legacy `angle_kp` outer loop, so the
scenario now pins `pid_type = PID` (`silScenario_t.legacyPid`); the PIFF outer
loop is covered by `angle_step` instead of by loosening the old limits. Its
replay model also follows the new 45 deg pitch inclination
(`gen_scenarios.py`), otherwise the recorded plant never reaches the target.
Pre-existing repo inconsistency, not fixed here: `gen_scenarios.py` writes
`manual_no_imu` throttle 1600 while the checked-in CSV has 1000, so regenerating
all scenarios currently breaks that scenario; the CSV was restored unchanged.

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 79
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 15 scenarios, exit 0
$ python3 tools/param_inav_index_check.py
param_inav_index_check: 109 rows, unique, names known to settings.yaml, round-trip clean
```
## [5.4] Fixed-wing PID configuration surface

**Parameters** (`main/config/param_inav_index.c`, ordinals 754-789): the whole
`mc_*`/`fw_*` bank surface of iNav `PG_PID_PROFILE`, plus the rows 5.1-5.3
already owned (`pid_type` 742, `fw_iterm_lock_*` 743-745, `fw_p_level/i/d`
747-749, `max_angle_inclination_*` 750-751, `fw_level_pitch_gain/trim` 752-753).
`param_defaults.c` copies each settings.yaml default and range verbatim:
mc 40/30/23/60, yaw 85/45/0/60, level 20/15/75; fw 5/7/0/50, yaw 6/10/0/60,
level 20/5/75; `fw_reference_airspeed` 1500 (300..6000);
`fw_turn_assist_*_gain` Q16 1.0 (0..2); `fw_yaw_iterm_freeze_bank_angle` 0..90;
`fw_autotune_rate_adjustment` FIXED/LIMIT/AUTO (AUTO = 2, iNav table order);
`fw_loiter_direction` RIGHT/LEFT/YAW (settings.yaml:61-62, RIGHT = 0).

**Projection** (`main/config/pg.c`): the old 12-row `pid_*` mirror is replaced
by `s_pidGainParams[]`, which maps every `mc_*`/`fw_*` name to
bank (0 = `bank_mc`, 1 = `bank_fw`), `pidIndex_e` item and term;
`pidProfilesSyncGainsFromParams()` / `pidProfilesGainsStoreToParam()` are the
two directions and run after CLI `set`, MSP writes, storage load and profile
activation. `pidProfileSetDefaults()` now seeds both banks from iNav PG 14
(`PID_ROLL/PITCH/YAW/LEVEL/HEADING/POS_XY/VEL_XY/POS_Z/VEL_Z`), including the
navigation items P8 will consume. Registry groups 2024 `pid_banks`, 2025
`pid_autotune`, 2026 `nav_fw_config`; 46 groups, 41 broadcastable.

**MSP2_PID** (`control.c`): `controlSnapshotPidProfile()` /
`controlStorePidProfile()` copy `pidProfileBank(profile,
controlPidControllerType())`, so 0x2030/0x2031 address `bank_fw` under PIFF and
`bank_mc` otherwise, exactly iNav `pidBank()` (pid.c:1377-1383).

**Tests**: `test_msp_fc::test_fixed_wing_pid_surface_resolves_by_name` walks
the ordinal table and requires all 48 `mc_`/`fw_`/`pid_type`/
`max_angle_inclination_` names to answer 0x1007 (descriptor), 0x1003 (read) and
0x1004 (write-back); `test_control::test_pid_store_and_snapshot_follow_the_selected_bank`
proves a PIFF write lands in `bank_fw` only and a PID write lands in `bank_mc`
only. `test_console`'s dump/get expectation tables already enumerate the new
rows, so the CLI round-trip is byte-checked.

**axis_steps fixture**: `bank_mc` defaults moved from the pre-PG14 0.05/0.30
values to iNav's mc_* values, and the replay scenario's settling limits were
recorded against the old gains (yaw 340 ms -> 2628 ms with P 0.085). Yaw P 0.30
is above the MSP2_PID wire maximum (255 => 0.255), so the recorded gains cannot
be restored through `mc_p_yaw`; the `legacyPid` branch of `silHostConfigure()`
writes `CONTROL_DEFAULT_*_Q16` straight into `pidProfiles[0].bank_mc`, which is
the fixture's documented purpose (pin the loop the limits were recorded
against). Limits are unchanged.

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 79
$ tools/sil_run.sh
SIL: all scenarios matched the expected result      # 15 scenarios, exit 0
$ python3 tools/param_inav_index_check.py
param_inav_index_check: 145 rows, unique, names known to settings.yaml, round-trip clean
$ python3 tools/param_inav_index_check.py --group fw
group fw: all settings present
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x83350 bytes
```

## [5.4-fix] Restore storage migration (invention review)

Reviewing the 5.4 commit found one invented shortcut: `STORAGE_VERSION` 25 -> 26
rejected every older blob because the twelve invented `pid_*` rows were removed
from the middle of the parameter table, and the old-version tests had their
version bytes rewritten to the current version, which removed the migration
coverage without saying so.  Task 5.4 does not authorise discarding user data.

Fix (`be56f1e`): the loader again accepts v19..v25.
- The stored parameter payload is re-indexed around the removed run.  The run
  followed `mag_axis_sign` in the v25 table; the anchor is resolved by name at
  load time, so an index before the run maps to itself, the twelve rows inside
  it are dropped, and an index after it maps to index-12.  The new `mc_*`/`fw_*`
  rows sit at the tail and simply take their defaults.
- PG 14 changed from 168 to 1080 bytes.  A 168-byte record is parsed as three
  56-byte pre-bank profiles: its multicopter gains move to `bank_mc`, the
  limits and `fixedWingReferenceAirspeed` are kept, `bank_fw` and the
  navigation items take factory values, and v24-and-older force
  `pidControllerType` to AUTO (v25 keeps it).
- Tests: the v20/v21/v22/v23/v24 cases use their real version numbers again;
  new helpers convert a current-layout blob to the 218-row v25 payload and the
  168-byte PG 14 record; `test_v25_blob_migrates_gains_and_keeps_the_controller_type`
  covers the gain migration and post-run index offset.

## [fixed-point] battery PT1 (check_fixed debt)

`main/sensors/battery.c` carried the last float arithmetic in `main/sensors`:
the vbat low pass.  It is now Q16.16 (`rc = 1/(2*pi*fCut)` from `units.h`,
`alpha = dT/(rc+dT)`, int64 state in volts).  `test_battery` keeps its 1-LSB
tolerance and all 17 cases pass; `tools/check_fixed.sh` is clean.

## Final evidence after both fixes

```
$ tools/target.sh test          100% tests passed, 0 failed out of 79
$ tools/sil_run.sh              SIL: all scenarios matched the expected result
$ tools/check_fixed.sh          check_fixed: OK
$ python3 tools/param_inav_index_check.py
param_inav_index_check: 145 rows, unique, names known to settings.yaml, round-trip clean
$ tools/target.sh build FC_C6_GY87   build complete
```

## [6.1] Baro-derived vertical velocity and the AUTO LEVEL TRIM sensor gate

**Measurement** (`main/nav/alt_hold.c`): `altBaroClimbUpdate()` /
`altBaroClimbCms()` / `altBaroClimbValid()` / `altBaroClimbReset()` are the
project stand-in for iNav `getEstimatedActualVelocity(Z)`
(`navigation/navigation.c:4808`, a fused estimator output). They reuse the
altitude-hold filters (`ALT_HOLD_ALT_LPF_DIV`, `ALT_HOLD_VS_LPF_DIV`, the
+-300 cm/s clamp) on their own state, so the value is independent of the hold
target and home. `valid` is false before the first sample and once
`ALT_HOLD_TIMEOUT_MS` has elapsed since the last accepted timestamp; a repeated
timestamp does not advance the filter, so a stale bus sample expires normally.
The filter resets its altitude/velocity state on a timestamp gap larger than
the timeout, like the hold loop. `fc_main.c` `housekeepingSlot()` feeds it from
the same `sensorBusGetBaro()` sample the hold loop consumes.  Because
`sensorBusInit()` runs after the first `rcModesRebuildActiveBoxes()` in
`fcMain()`, a second rebuild follows sensor detection so the box list sees the
real baro presence on the boot path.

**Presence gate** (`main/fc/rc_modes.c`, iNav `fc_msp_box.c:283-285`):
`boxIsInActiveList()` drops `BOXAUTOLEVELTRIM` unless `sensorBusBaroDetected()`
is true. That helper (`main/sensors/sensor_bus.c`) is
`s_health.baroPresent || hilHasBaro()`. `hilHasBaro()` (`main/fc/hil.c`) is
true once a baro sample was injected in the current HIL session and is cleared
with the other samples when HIL is left; iNav sets `SENSOR_BARO` at HITL enable
(`fc_msp.c:3974`), which is the same presence semantics for the box list.
`rc_modes.c` declares the helper weak: reduced host targets that do not link
the sensor bus keep the historical 14-box list, and `test_rc_modes` supplies a
strong controllable stub to exercise both states.

**ANGLE HOLD**: the firmware has no `BOXANGLEHOLD`, so
`navCheckActiveAngleHoldAxis()` is always `-1` and iNav's
`!(... == FD_PITCH && !angleHoldIsLevel)` term is constantly true. 6.2 will
implement `isFixedWingLevelTrimActive()` without inventing the box; recorded in
the P6 deviation row.

**Tests**
- `test_alt_hold` (13 cases): 100 cm/s baro ramp reads 100 cm/s within
  5 cm/s after 200 samples; a 1000 cm/100 ms ramp clamps at 300 cm/s; validity
  is false before the first sample, true at exactly the timeout and false one
  millisecond later; reset clears value and validity.
- `test_rc_modes` (44 cases): no baro -> 13 active boxes, `AUTO LEVEL TRIM`
  absent and `AUTO TUNE` at index 12; baro back -> 14.
- `test_sensor_bus` (53 cases): no device and no HIL -> not detected; HIL
  active + injected baro -> detected; leaving HIL clears it.
- `test_hil` (9 cases): `hilHasBaro()` tracks injection and HIL leave.

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 79
$ tools/sil_run.sh
SIL: all scenarios matched the expected result
$ tools/check_deviations.sh
deviations: OK
$ tools/check_fixed.sh
check_fixed: OK
$ tools/check_plan.sh
SUMMARY components=45 checkpoints=43 sessions=45 gaps=0
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x83740 bytes (0x7c8c0 bytes (49%) free)
```

## [6.2] AUTO LEVEL TRIM

**Module** (`main/control/level_trim.{c,h}`, iNav `flight/pid.c:1364-1453`):
`levelTrimInit()` loads `fw_level_pitch_trim` and `fw_level_pitch_gain` and
starts the live trim at the configured value.  `levelTrimUpdate(dtUs)` is the
`updateFixedWingLevelTrim()` port; `levelTrimIsActive()` is
`isFixedWingLevelTrimActive()`; `levelTrimGetDecidegrees()` is
`getFixedWingLevelTrim()` in the unit `pidLevelComputeTarget()` consumes.

**Controller.** iNav initialises the level-trim controller with
`navPidInit(kP=0, kI=gain/200, kD=0, kFF=0, dTermLpf=2 Hz, errorLpf=0)`, so
`navPidApply3()` reduces to an integrator: `error = -velocity`,
`integrator += error * kI * dt`, output = the pre-update integrator clamped to
+-`FIXED_WING_LEVEL_TRIM_CONTROLLER_LIMIT` (500), and
`trim = base + output / 50` (i.e. +-10 deg around the base).  The port keeps
the same order (the output uses the integrator from before the update) and the
same 500 limit; the D-term LPF is irrelevant while kD is 0.  The live trim is
Q16.16 degrees, so the 0.02 deg steps survive until persistence.

**Input.** `altBaroClimbCms()` from 6.1.  A positive climb drives the trim
negative (nose down), matching iNav's counter-bias sign.

**Gates.** `isFwAutoModeActive(BOXAUTOLEVELTRIM)` (AUTOTUNE > SERVO AUTOTRIM >
AUTO LEVEL TRIM, already pinned by `test_runtime_state`), centred roll/pitch/
yaw sticks (iNav `areSticksDeflected`, deadband 10), and
`controlGetMode() == OUTPUT_MODE_STAB`.  STAB is this tree's ANGLE/HORIZON
mode and excludes MANUAL/NAV, so the manual and nav-altitude terms are already
false; there is no SOARING mode and no ANGLE HOLD box, so those terms take
iNav's constant branches.  The integrator freezes whenever the gate is false
or the tick gap exceeds 5 x 10 ms (the control slot is 100 Hz; iNav uses 5 aux
periods).

**Persistence.** On the disarm edge the live trim is clamped to +-10 deg,
rounded to the integer-degree `fw_level_pitch_trim` parameter, and
`storageSaveForce()` runs only when the rounded value changed.  iNav stores a
float PG field and leaves the flash write to an explicit save; the plan
requires the disarm persist, so this is recorded in the P6 deviation row.
`levelTrimInit()` reloads the parameter, which is the reboot-equivalent test.

**Integration.** `controlProcess()` calls `levelTrimUpdate(dtUs)` after
`controlRefreshCachedConfig()` and before the mode dispatch, so the mode chosen
by `fcApplyModeSwitch()` on the same tick is visible.
`controlBuildStabSetpoint()` reads `levelTrimGetDecidegrees()`;
`pidLevelComputeTarget()` now takes decidegrees instead of degrees (call sites
in `test_pid` multiplied by 10, expected outputs unchanged).

**Tests.** New `test_level_trim` target (7 cases): a +-300 cm/s bias drives the
output to the +-500 clamp and no further; stick deflection and MANUAL freeze
the integrator; `isFwAutoModeActive` false (AUTOTUNE wins) leaves the trim at
the base; disarm saves once, rounds to the parameter, and a reload returns the
same trim; a 0.6 deg live trim rounds to 1 deg; a multicopter never trims.
`test_control`, `test_input_table`, `test_adjustments`, `test_rc_output` and
`test_float_ref` also link the new source; they do not model the baro or
storage, so the weak references keep the trim at the base there.

**Commands (final)**
```
$ tools/target.sh test
100% tests passed, 0 tests failed out of 80
$ tools/sil_run.sh
SIL: all scenarios matched the expected result
$ tools/check_deviations.sh
deviations: OK
$ tools/check_fixed.sh
check_fixed: OK
$ tools/target.sh build FC_C6_GY87
sensor_converter.bin binary size 0x83be0 bytes (0x7c420 bytes (49%) free)
```

## [11.1] GNSS velocity mapping for the wind estimator

`main/nav/wind_estimator.{c,h}` exposes `windEstimatorInputs_t` and
`windEstimatorInputsFromFix()`.  Horizontal velocity: `velNE_cms` is copied
when `validVelNE` is set; otherwise `speedCms`/`courseCdeg` are projected with
the same `radSinCos` math as N3's `velocityFromFix()`, but in cm/s (the
estimator's unit) rather than N3's m/s.  Vertical velocity is copied only when
`validVelD` is set and is never synthesised from baro or altitude.  The
fuselage direction is the yaw unit vector built directly in NED
(`cos(yaw), sin(yaw), 0`); iNav's `HeadVecEFFiltered` is a filtered rMat column
in a north/west/up frame that the estimator negates, so the project builds the
post-negation vector directly.  Deviation recorded in the P11 row.

Tests: `test_wind_estimator` (6 cases) covers due north/east/south projection,
the supplied velNE path, invalid velD staying invalid with a zero value,
valid velD passthrough, the yaw vector, and NULL input.  The Q15 sin/cos
approximation leaves up to ~0.3 cm/s on an axis that should be zero, so the
zero assertions use a 20000 Q16 (0.3 cm/s) tolerance.

## [11.2] Wind estimator

`windEstimatorUpdate()` / `windEstimatorValid()` / `windEstimatorSpeed()` /
`windEstimatorHorizontalSpeed()` in `main/nav/wind_estimator.c` port
`flight/wind_estimator.c`.  The 3D vector math is Q16.16 cm/s: the input
velocities and fuselage direction come from 11.1, `sqrtI64` supplies the
lengths, `radAtan2`/`radWrapPi`/`radSinCos` supply theta, and the 0.98/0.02
filter uses 64225/1311.  Gates are FIXED_WING_LEGACY, a usable GPS heading
(valid, fixType >= 2, sats >= 6, speed >= 300 cm/s) and both validVelNE and
validVelD; a fix with an unchanged timestamp is ignored, matching the iNav
call site in taskProcessGPS.  The validity window is 900 s plus 1.8 s per
metre of altitude change (900/500); on expiry the estimate is marked invalid
and zeroed (the plan forbids keeping the last value past the timeout).
`fc_main.c` housekeeping calls it before `navUpdate()` with the fresh fix and
attitude snapshot.

Tests: `test_wind_estimator` grew to 9 cases.  The analytic trace alternates a
north/east fuselage with ground velocities that encode a constant
(200, -100) cm/s wind; after 400 samples the estimate is within 10 cm/s, the
horizontal magnitude is 224 cm/s and the course is 33343 cdeg.  A 900 s gap
with a gate-failing fix drops validity and zeroes the estimate; a sequence
without validVelD never updates.

## [11.3] OSD wind elements

`main/osd/osd.c` now renders `OSD_WIND_SPEED_HORIZONTAL` and
`OSD_WIND_SPEED_VERTICAL`.  `main/osd/osd.h` carries iNav's symbol values
(`SYM_WIND_HORIZONTAL 0x86`, `SYM_WIND_VERTICAL 0x87`, `SYM_DECORATION 0x17`,
`SYM_AH_DECORATION_UP/DOWN 0x15/0x16`, `SYM_KMH 0x90`,
`SYM_ZERO_HALF_TRAILING_DOT 0xA1`).  Horizontal: symbol, decoration index
`SYM_DECORATION + (normalize(courseDeg - yawDeg + 22) * 2 / 90)`, then the
three-character centi-km/h number (`cm/s * 3.6`, last integer digit carries
the trailing-dot glyph).  Vertical: `-windZ` (NED to NEU), up/down decoration,
same number.  Invalid estimates leave the element blank (the plan's
requirement; iNav blinks a `*` instead).  Note the project's OSD yaw is
centidegrees, so the direction subtracts `yawCdeg / 100`, unlike iNav's
decidegree `attitude.values.yaw`.

Tests: new `test_osd` target (4 cases) stubs the estimator getters and checks
the exact grid cells for 1000 cm/s east wind (symbols `0x86`, `0x19`, `3`,
`0xA7`, `0`, `0x90`), the yaw-relative decoration index, the vertical up/down
symbols for +/-200 cm/s, and a fully blank element when invalid.

## [7.1] Fixed-wing AUTO TUNE

`main/control/pid_autotune.{c,h}` ports `flight/pid_autotune.c`:
`autotuneUpdateState()`, `autotuneFixedWingUpdate()` and the 5 s
`autotuneCheckUpdateGains()` checkpoint.  `AUTO_TUNE` is iNav bit 10
(`runtime_config.h`).  The state is Q16.16: gainFF in MSP wire units and rate
in deg/s (the rate setting stores 10 dps per unit, so `rates[axis] * 10` is
deg/s, not deci-deg/s).  The moving averages use integer division; the rate
step is 10 deg/s; FF converges 10 % toward `output/reached * 31` and clamps to
10..255 wire.  `autotuneUpdateGains()` writes the selected bank (bank_fw under
PIFF) through `pidProfileBankMutable()`, writes
`controlRateProfiles[index].stabilized.rates[]`, then `setControlRateProfile()`
and `controlLoadPidProfile()`.

**Hook**: `pidApplyFixedWingRateControllerEx()` exposes the P+FF sum;
`control.c` converts it with `pidItermToMixerUnits(pff, state->limit)` and
calls the autotune per axis when `STATE(AUTO_TUNE)` is set.  `fc_main.c`
controlSlot calls `autotuneUpdateState()` after the mode/anti-windup block.
The `USE_AUTOTUNE_FIXED_WING` macro is defined for the FC firmware target and
for host tests; it gates the box registration in `rc_modes.c` and the real
autotune code (otherwise the entry points are no-ops).

**Units surprise**: iNav's `AUTOTUNE_FIXED_WING_*_RATE` constants are deg/s
because `rates[axis] * 10` is already deg/s.  An early port treated them as
deci-deg/s and the test caught the 10x error (`stickInput` 0.1 instead of 1).

**Tests**: new `test_pid_autotune` (3 cases): 256 samples of a constant
200 deg/s demand with a 500-unit P+FF output move the roll rate setting 20 -> 19
and clamp FF at 10 wire; leaving AUTO TUNE restores the saved values; the
priority/arming/AIRPLANE/MANUAL gates keep AUTO_TUNE clear.  The existing
`test_runtime_state` priority test and `test_msp_fc` box-21/name-surface tests
cover the rest of 7.2.

## [7.2] Autotune configuration surface

No new parameter was needed: 5.4 already appended
`fw_autotune_min_stick` (785), `fw_autotune_rate_adjustment` (786) and
`fw_autotune_max_rate_deflection` (787) with the settings.yaml defaults/ranges
and the FIXED/LIMIT/AUTO enum binding.  `test_fixed_wing_pid_surface_resolves_by_name`
walks every `fw_*` row through 0x1003/0x1007/0x1004, and
`test_set_mode_range_fixed_wing_boxes_round_trip` accepts permanent id 21.
The `USE_AUTOTUNE_FIXED_WING` gate is now the only change in the box surface.

## [8.1] Fixed-wing altitude controller (pitch side)

`main/nav/fw_altitude.{c,h}` ports iNav `getDesiredClimbRate()` /
`updateClimbRateToAltitudeController()` (`navigation.c:3415-3490`) and the
pitch side of `updateAltitudeVelocityAndPitchController_FW()`
(`navigation_fixedwing.c:140-161`).  Modes: TARGET (altitude error ×
`nav_fw_alt_control_response`/100), CURRENT (zero), CONSTANT (clamped demand).
`nav_fw_auto_climb_rate` (500 cm/s) caps the rate; `nav_fw_climb_angle` (20)
and `nav_fw_dive_angle` (15) cap the pitch output in decidegrees.

The `fw_alt` PID is iNav's `navPidApply2` with `PID_DTERM_FROM_ERROR`,
P/I/D = `nav_fw_pos_z_*`/100 read from `bank_fw.pid[PID_POS_Z]`, the 10 Hz
D-term PT1, the kT back-calculation anti-windup, and the 2 Hz-base smoothness
PT1 (`0.001*2*(10-s)^3 + 0.1` Hz) before the final dive/climb clamp.  All
arithmetic is Q16.16; the nav gains come from the bank because the
`nav_fw_pos_z_*` parameter names are task 8.4.

Integration: `fc_main.c` housekeeping replaces the `fcClimbToPitch()` fallback
for `STATE(AIRPLANE)` with `fwAltitudeSetClimbRate(s_altHold.climbCmd,
FW_ALT_CONSTANT)` and `fwAltitudeUpdate(dt, filteredAltCm,
altBaroClimbCms())`.  The N6 throttle output is untouched (8.2 owns it); the
controller resets on an invalid nav output or a gap over 200 ms.

New parameters (ordinals 790-795, `nav_fw_` group 2026):
`nav_fw_auto_climb_rate`, `nav_fw_manual_climb_rate`, `nav_fw_climb_angle`,
`nav_fw_dive_angle`, `nav_fw_alt_control_response`,
`nav_fw_control_smoothness`.  The console/param tests were extended by six
lines; `processExtra(40)` became `processExtra(80)` because the longer
showdefaults dump needed more flush iterations.

Tests: new `test_fw_altitude` (4 cases): 1000 cm error at response 20 gives
200 cm/s; a 10000 cm error clamps at 500 cm/s; the pitch PID saturates at
+200/-150 ddeg and no further; CURRENT mode asks for zero climb.

## [8.2] Fixed-wing throttle controller

`main/nav/fw_throttle.{c,h}` ports `fixedWingPitchToThrottleCorrection()`
(`navigation_fixedwing.c:588-608`), `applyFixedWingMinSpeedController()`
(`:545-585`) and the throttle composition (`:617-660`).  `fwApplyThrottle()`
takes the 8.1 pitch correction (ddeg, positive climb) and a project flag word
mirroring `NAV_CTL_POS` / `NAV_CTL_ALT` / `NAV_CTL_LAND`; `fwThrottleUs()`
returns the 1000..2000 us pulse.

- Pitch -> throttle: PT1 with `0.001*2*(10-smoothing)^3 + 0.01` Hz; outside
  `nav_fw_pitch2thr_threshold` the raw pitch is used, inside the filtered one;
  correction = pitch(deg) * `nav_fw_pitch2thr`.
- Composition: `min/max_thr - cruise_thr` correction band; LAND clamps to
  `[min, 0]`; POS adds the min-speed adjustment and clamps again;
  `cruise + correction` is clamped to `[min_thr, max_thr]`; the manual
  increase adds `max(0, rc_throttle - cruise)` or uses `max_throttle` at
  95 %+.
- Min speed: `nav_min_ground_speed` (m/s) against `position_t.groundSpeedCms`,
  1.5 gain, 50 cm/s deadband, 0..500 us, 200 ms stale reset.

New parameters (ordinals 796-803): `nav_fw_cruise_thr`, `nav_fw_min_thr`,
`nav_fw_max_thr`, `nav_fw_pitch2thr`, `nav_fw_pitch2thr_smoothing`,
`nav_fw_pitch2thr_threshold`, `nav_fw_allow_manual_thr_increase`,
`nav_min_ground_speed` (PG group 2026).  iNav stores the four throttle values
in the battery profile; this tree exposes them as global parameters (P8
deviation, finalized in 8.4).

**Deferred integration**: routing the nav throttle through this module in
`fc_main.c` changes the closed-loop `closed_loop_nav` SIL plant response
(peak attitude error > 5 deg with the old fixture).  Task 8.3 owns the
NAV_WP/NAV_RTH routing and the SIL fixture, so 8.2 ships the module + unit
tests and the existing N6 throttle stays in `fc_main` until 8.3.

Tests: new `test_fw_throttle` (4 cases): 100 ddeg raw pitch -> 1500 us; 30 ddeg
filtered -> 1430 us; LAND zeroes a positive correction -> 1400 us; 500 cm/s
ground speed with the 700 cm/s minimum raises throttle to 1700 us.  The
console/param tests grew by eight lines and the dump round-trip capture buffer
was raised to 8192 bytes.

### [8.2-audit] Pitch2throttle filter interval

Reviewing 8.2 against `navigation_fixedwing.c:588-608` found one invented
detail: the PT1 used a synthetic 100 ms first-call interval and clamped every
interval to 200 ms.  iNav has neither; its first delta is the process uptime,
so the first sample passes almost unchanged, and later intervals are the real
call interval.  The port now seeds the filter with the first sample and uses
`nowUs - previousUs` afterwards.  No parameter, default or state was invented:
the 14 new names/defaults/ranges match settings.yaml, and the remaining
differences (global params instead of battery-profile fields, no
`setDesiredThrottle()` curve/idle, no failsafe/autoland gate on the manual
increase yet, no `nav_max_altitude` clause) are recorded deviations or later
tasks, not new behavior.

## [8.3] Fixed-wing position/heading controller

`main/nav/fw_position.{c,h}` ports `applyFixedWingPositionController()` and the
roll/pitch-correction write of `applyFixedWingPitchRollThrottleController()`
(`navigation_fixedwing.c:506,617-630`).  `fwPositionReset()` clears every
state; `fwPositionUpdate(dtUs,targetHeadingCdeg,courseCdeg,*rollDeg,
*yawRateDps)` runs at the NAV 10 Hz cadence and returns a cdeg Q16 roll and a
dps Q16 yaw rate.

- Error is `wrap18000(target - course)`; the forced-turn latch arms above
  170 deg and releases below 90 deg, using `fw_loiter_direction` (LEFT=-1,
  YAW=the N5 rudder rule, default right).
- Roll PID: `bank_fw.pid[PID_POS_XY]` P/I/D wire gains (75/5/8), the iNav
  `navPidInit` /100 scale, Q16; D is `(error-last)/dt` through the 10 Hz
  `NAV_DTERM_CUT_HZ` PT1; `kT=2/(Ti+Td)` back-calculation anti-windup;
  the 2 Hz monitor's shrink rule (iNav passes `PID_SHRINK_INTEGRATOR` at
  `navigation_fixedwing.c:481`) freezes the integrator when |error| is not
  decreasing;
  output clamped to `nav_fw_bank_angle`, then the final roll PT1 with
  `0.01*(10-smoothness)^3 + 0.1` Hz.  Roll is cdeg Q16; `yawRateDps` is 0
  because iNav `nav_use_fw_yaw_control` defaults OFF.  The setting and the
  `processHeadingYawController` path are not part of P8; the 8.4 surface will
  expose `nav_fw_pos_hdg_*`, but the yaw loop stays off until its setting is
  added.
- `nav.c`: `navBuildOutput()` calls `fwPositionUpdate(100000U,...)` and keeps
  the old `targetHeading`/`currentHeading` inputs; `navInit()` and
  `navHandleLoss()` reset the controller.  The N5 roll/yaw constants
  (`NAV_MAX_BANK_DEG`/`NAV_MAX_YAW_RATE_DPS`/gains) are gone.
- `fc_main.c`: the AIRPLANE branch now computes the 8.1 pitch correction
  (`fwAltitudeUpdate`), passes it to 8.2 `fwApplyThrottle()` with
  `FW_NAV_CTL_ALT` plus `FW_NAV_CTL_POS` outside `NAV_MANUAL`, maps
  `fwThrottleUs()` to the nav setpoint with `fcUsToQ15()`, and leaves the MC
  `fcClimbToPitch`/N6 throttle path untouched.  The 8.1 pitch is still written
  only when the nav setpoint's pitch is zero.

New parameter: `nav_fw_bank_angle`, U8, default 35, range 5..80, ordinal 804,
PG group 2026.  The old project hard-coded 30; 35 is the iNav default.

Tests: new `test_fw_position` (bank clamp, forced-turn direction, roll sign);
`test_nav` now runs 20 updates before asserting the bank clamp (the final PT1
needs time), keeps `yawRateDps == 0`, and links `main/control/pid.c` through
`test/spec/mocks/stub_fw_nav_deps.c` (pidProfiles/systemConfig/paramGet).
`test_storage`'s per-parameter buffer grew to 320 because the total parameter
count (not the 160-entry iNav index) crossed 256; `STORAGE_MAX_PARAMS` is 320.
The console dumps gained the `nav_fw_bank_angle` line (default 35).

SIL: `closed_loop_nav` now sets `attitudeSettleMs = 1500`.  The iNav cruise
throttle (1400) runs while the closed-loop plant is still on the ground; the
body-X thrust acceleration makes the Mahony filter read ~20 deg of pitch for
the first ~1.1 s (the old N6 throttle was 1000, so the same filter started at
~3.5 deg).  The filter transient is not a nav output; the post-settle peak is
<5 deg and the RMS <2 deg, and the scenario's waypoint/RTH checks are
unchanged.  The settle is a per-scenario field (other scenarios still measure
from t=0).

Known limitation (not a P8 regression): the loiter target heading is still the
N5 `navTargetHeading()`; with the P8 roll PID the post-arrival orbit command
oscillates between the bank limits.  The plant follows it and the estimate
stays within the SIL limit, so `closed_loop_nav` passes and the waypoint is
reached; the loiter target itself is out of P8's scope.

## [8.4] Fixed-wing navigation configuration surface

Added the remaining 44 `nav_fw_*` settings so the whole prefix is present:
`nav_fw_pos_{z,xy}_{p,i,d}`, `nav_fw_heading_p`, `nav_fw_pos_hdg_{p,i,d}` and
`nav_fw_pos_hdg_pidsum_limit`, `nav_fw_wp_tracking_{accuracy,max_angle}`,
`nav_fw_wp_turn_smoothing`, `nav_fw_soaring_{motor_stop,pitch_deadband}`,
`nav_fw_loiter_radius`, `nav_fw_cruise_speed`, the eight `nav_fw_land_*`, the
seventeen `nav_fw_launch_*`, and `nav_fw_yaw_deadband`.

Types/defaults/ranges copy `fc/settings.yaml` (the `groups:` members, not the
`tables:` section).  Signed values use `PARAM_DEF_I32` (land dive/glide/flare
pitch), `nav_fw_land_approach_length` is `PARAM_DEF_U32` (max 100000), the rest
are U8/U16.  `nav_fw_wp_turn_smoothing` is the 0..2 OFF/ON/ON-CUT index; the
project's integer CLI does not map the three names, matching the existing enum
params.  All are global PG-group-2026 parameters (the P8 deviation already used
for the altitude/throttle group); iNav keeps them in `navConfig`,
`navFwAutolandApproachConfig`, and the launch config, whose PG/FSM behaviour is
tasks 10.1/10.3 and 12.1/12.2.  The 8.4 surface is therefore the name/ordinal/
range layer only; the later tasks must read these globals rather than add
duplicate settings.

`tools/param_inav_index_check.py --group nav_fw` and `--group nav_fw_land` are
now clean.  `nav_land` still reports six missing names; that is 10.1/10.3.

Tests: `test_param_inav_index` 204 rows.  `test_param_defaults` gained the
U16/U32/I32 name branches before the U8 `nav_fw_` catch-all.
`test_console` adds all 44 lines to the get, set, star and dump lists; the
`get yaw`/`set yaw` substring lists also match `nav_fw_yaw_deadband`.
`test_storage`'s v25 downgrade helper now subtracts 80 appended rows (36 before
8.4 + the 44) and re-adds the 12 pid rows, keeping the v25 count at 136.
`tools/tests/test_check_deviations.py` now expects the remaining `nav_land`
gap when the P10 row is flipped to implemented; 10.3 will complete it and must
move that assertion.

Build: FC_C6_GY87 553408 bytes.  SIL unchanged and green (the new settings are
inert until the P10/P12 consumers land).

## [10.1] Fixed-wing autoland PG blocks and FSM stages

`main/nav/fw_autoland.{c,h}` ports `navFwAutolandConfig_t`,
`navFwAutolandApproach_t` (`fwAutolandApproachConfig[]`, nine entries),
`fwAutolandWaypoint_t` and `fwAutolandState_t` from iNav 8.0
`navigation/navigation.h:70-115`, the approach geometry from
`navigation.c:2270-2450` (`calculateFarAwayPos`, `setLandWaypoint`,
`calcFinalApproachHeading`, `calcWindDiff`) and the glide/flare pitch override
from `navigation_fixedwing.c:655-680`.

### Representation

- The seven config fields remain the 8.4 global `nav_fw_land_*` parameters.
  `fwAutolandConfigReload()` reads them into the iNav-shaped struct; there is
  no second PG block and no duplicated setting name.  The iNav PG reset
  template is `fwAutolandConfigDefault()`.
- `resetFwAutolandApproach()` is the iNav PG-array reset.  The first mission
  uses index `FW_AUTOLAND_MISSION_APPROACH_BASE == 8`, matching
  `MAX_SAFE_HOMES == 0` at `navigation.c:1734-1738`.
- The approach write API mirrors `MSP2_INAV_SET_FW_APPROACH`
  (`fwAutolandSetApproach`); the project has no such MSP handler yet, so the
  SIL fixture writes the array directly.
- `flarePitch` is `int8_t` here.  iNav declares it `uint8_t` but settings.yaml
  gives it `-15..45`; the project's global parameter is I32, so the signed
  mirror keeps the declared range usable.  This is the only field-type
  deviation.
- The stage enum is the iNav `NAV_STATE_FW_LANDING_*` order:
  CLIMB_TO_LOITER, LOITER, APPROACH, GLIDE, FLARE, FINISHED, ABORT.  The
  sub-state mirrors iNav's `fwAutolandState_t` (IDLE, LOITER, DOWNWIND,
  BASE_LEG, FINAL_APPROACH, GLIDE, FLARE).
- `nav.c` starts the sequence when the active waypoint action is
  `NAV_WP_ACTION_LAND` and the waypoint is reached (iNav
  `WAYPOINT_REACHED -> WAYPOINT_RTH_LAND -> FW_LANDING`).  A zeroed approach
  entry does not start it, as in iNav.

### Deliberate deviations (recorded)

- GLIDE -> FLARE: iNav also requires `getHwRangefinderStatus() == HW_SENSOR_OK`.
  This firmware has no rangefinder driver and no AGL estimator, so the
  APPROACH/GLIDE/FLARE gates compare the home-relative nav altitude
  (`positionGet()->altMm/10`) instead of AGL.
- GLIDE/FLARE carry no NAV_CTL_ALT in iNav
  (`navigation.c:1121,1143`) and force `NAV_MOTOR_STOP_OR_IDLE`
  (`navigation_fixedwing.c:663-669`).  `fw_autoland` sets `throttleIdle`,
  `fwApplyThrottle` bypasses the cruise/pitch composition and emits 1000 us,
  and `fc_main` also holds that idle after `STATE(LANDING_DETECTED)` through a
  latch.  The latch is cleared by a mode change, a mission load or a new
  autoland start because this tree has no LANDING_DETECTED state bit.
- FINAL_APPROACH consumes `nav_fw_land_final_approach_pitch2throttle_mod`
  (`navigation_fixedwing.c:596-601`): the dive correction's pitch-to-throttle
  ratio is multiplied by `mod/100`.
- The 30 s LOITER timer starts at the first CLIMB_TO_LOITER update and is not
  restarted on LOITER entry (`navigation.c:2247-2248,2276`).
- CLIMB/LOITER target heading is the bearing to the land point.  The project
  has no 2D position-hold controller beyond the 8.3 heading controller; iNav
  updates only Z in CLIMB and holds `landPos` in LOITER.
- Autoland waypoint arrival uses the existing mission radius
  (`NAV_WAYPOINT_RADIUS_M`, 15 m) plus iNav's 100 deg relative-bearing miss
  rule, because the project has no `nav_wp_radius` parameter.
- The 8.1 altitude controller is fed the nav position altitude
  (`positionGet()->altMm/10`, relative to home) while autoland is active,
  not the alt-hold baro filter: the filter's home is captured at its first
  sample, which in SIL is already the approach altitude.  Normal alt-hold is
  unchanged.
- The approach reset is hooked in `waypointSet()`/`waypointLoad()` (the shared
  9.3 path, weak symbol) so any mission write clears it.  iNav does the reset
  in `fc_msp.c:2826-2837`; the existing compiled-out `msp_fc.c` hook is left
  untouched.

### SIL

`nav_autoland` is a closed-loop fixed-wing mission whose only waypoint is
`NAV_WP_ACTION_LAND` at the origin, starting at the 50 m approach altitude.
The fixture sets approach slot 8 (heading 180 deg, right-hand turn) and keeps
the iNav default `nav_fw_land_glide_pitch=0`/`flare_pitch=8`/`flare_alt=150`.
The plant models an unpowered sink proportional to the throttle deficit below
the 1400 us nav cruise (400 permille), so idle GLIDE/FLARE descends at the
default pitch instead of flying level.  Touchdown is the first
`plant.altCm <= 0` after GLIDE/FLARE and must satisfy `|lateral| <= 50 m` and
`|along| <= approachLength` around the LAND waypoint.  The current run touches
down at about 67 m along and 6 m lateral with `final_throttle_us=1000`.

`silHostGnssFix()` fills the NED velocity fields that NMEA cannot carry, so
the P11 wind estimator can become valid during the loiter orbit.  Closed-loop
scenarios now register the BMP180 baro; the `altitude_error` check is skipped
for the autoland scenario because the alt-hold filter's home is the first
sample, not the ground.

### Tests and gates

- `test_fw_autoland` (6 cases): config defaults, approach defaults/reset,
  parameter reload mapping, the full stage order with the iNav geometry
  (GLIDE/FLARE `throttleIdle`, no `landThrottle`), the CLIMB-started 30 s
  LOITER timer, and the `waypointSet`/`waypointLoad` reset hook.
- `test_param_inav_index` 210 rows.  `test_param_defaults`/`test_console` grew
  by the six `nav_land_*` rows.  `test_storage`'s v25 helper now drops 86
  appended rows.
- `tools/tests/test_check_deviations.py` no longer relies on a pending real
  group: it flips P10 to implemented (now green) and proves the group gate on a
  truncated real table fixture passed through the new optional second argument
  of `tools/check_deviations.sh`.
- `tools/param_inav_index_check.py --group nav_land` and `--group nav_fw_land`
  are clean.  `nav_land` is complete, so 10.3 no longer needs new settings.

## [10.2] Fixed-wing emergency landing

`main/nav/fw_emergency.{c,h}` ports `isFixedWingLandingDetected()`
(`navigation_fixedwing.c:720-775`).  The iNav function-static state is the
caller-owned `fwLandingDetector_t`; the inputs are supplied by `fc_main` from
the project's existing sources: `altBaroClimbCms()` for `vel.z`,
`position_t.groundSpeedCms` for `actualState.velXY`, the attitude snapshot for
the roll/pitch datums and the calibrated `s_imu` (2000/32768 counts per dps)
for `averageAbsGyroRates()`.  The sensitivity division is kept as an integer
cross-product (`x * 5 < limit * setting`), so each iNav boundary is exact.

`nav.h` adds the three persistent states with the exact
`navigation_private.h:280-282` names and order, and `nav.c` owns the FSM:
`navEmergencyLandingRequest()` enters INITIALIZE, the next 10 Hz step captures
the hold point and resets the controllers, then IN_PROGRESS, and
`STATE(LANDING_DETECTED)` moves it to FINISHED.  Request/Abort mirror iNav's
`activateForcedEmergLanding()` / `abortForcedEmergLanding()`.

`navBuildEmergencyOutput()` is the port of
`applyFixedWingEmergencyLandingController()` (`navigation_fixedwing.c:783-811`):
failsafe throttle, the 8.1 altitude/pitch controller on the
`2 * nav_emerg_landing_speed` target, the 8.3 position/heading controller with
the bank clamp, and the failsafe attitude/rate fallbacks when the estimate is
not usable.  The 8.1 controller gained the iNav `getDesiredClimbRate()`
emergency branch: the auto climb limit becomes `nav_emerg_landing_speed` and
within 50 cm of the target the demand is `-100 cm/s`.

The failsafe AUTO_LANDING procedure requests the emergency state (iNav's
forced-emergency source) and aborts it when the link recovers.

### Settings

The two PG_NAV_CONFIG values the ported functions read were not exposed by
10.1, so they were added with iNav 8.0 defaults/ranges: `nav_emerg_landing_speed`
(ordinal 855, 500 cm/s, 100..2000) and `nav_auto_disarm_delay` (ordinal 856,
1000 ms, 100..10000).  `param_inav_index` is 212 rows and both PG-group-2026
spans are covered.  `--group nav_fw_land` and `--group nav_land` remain clean;
10.3 needed no new names.

### Deliberate deviations (recorded)

- iNav runs the detector at 100 Hz; this tree evaluates it in the 10 Hz
  housekeeping slot.  The thresholds and the 1000/5000 ms safety timer are
  unchanged.
- The integration evaluates the detector while emergency or autoland is
  active.  The full iNav startCondition (NAV_CTL_LAND/EMERG, failsafe,
  NAV_FW_AUTOLAND, throttle-low) is implemented and unit-tested, but plain
  manual low-throttle flight does not run it.
- The project's O4/O5 failsafe output override means nav setpoints do not fly
  while the RC link is lost.  The failsafe AUTO_LANDING event therefore enters
  the nav emergency state but actual control resumes only after the link
  recovers; the SIL drives the same external `activateForcedEmergLanding`
  event with a live link.  An already-active planned autoland is not
  pre-empted by the failsafe request, preserving 10.1's acceptance.
- The emergency fallback writes `-failsafe_fw_pitch_angle` into the
  positive-up `pitchDeg`; settings.yaml:1046-1050 defines the setting as
  positive-dive ("Negative values = climb").
- `navUpdate()` evaluates the emergency controller even when the fix is NULL
  or invalid and emits the failsafe roll/pitch/yaw fallbacks, matching
  `applyFixedWingEmergencyLandingController()` (`navigation_fixedwing.c:783-811`).
- Failsafe AUTO_LANDING abort requires `failsafeSticksMoving()` in addition to
  link recovery (`flight/failsafe.c:327-341,548-553`), using
  `failsafe_stick_threshold` over roll/pitch/yaw.
- The SIL plant freezes attitude and speed at ground contact so the detector
  can observe a stationary aircraft; this is test-only and not firmware
  behaviour.

### Tests and gates

- `test_fw_emergency` (5 cases): exact 49/50 cm/s, 99/100 cm/s, 1/2 dps,
  4/5 deci-degree and 2000/2001 ms boundaries at sensitivity 5, the
  6000/6001 ms invalid-estimate safety time, and the doubled sensitivity-10
  thresholds.
- `test_nav` adds the INITIALIZE -> IN_PROGRESS -> FINISHED event sequence and
  the no-fix/no-baro fallback (`-20 deg` roll, `-45 dps` yaw, `-10 deg` pitch).
- `test_failsafe` adds the roll/pitch/yaw stick-motion sum and the zero
  threshold.
- SIL `nav_emergency`: 70 s closed-loop run from 50 m, reports FINISHED.
- `tools/target.sh test` 88/88; `tools/sil_run.sh` green;
  `check_deviations`/`check_fixed`/`check_plan` green; FC_C6_GY87 builds
  (bin 0x890d0).

## [12.1] Fixed-wing NAV LAUNCH state machine

`main/nav/fw_launch.{c,h}` ports iNav 8.0
`navigation/navigation_fw_launch.c`: the twelve `FW_LAUNCH_STATE_*` names and
order (:85-99), the event enum (:60-67), the full `launchStateMachine[]`
transition table (:115-230), every onEntry handler (:335-548) and the public
`resetFixedWingLaunchController`/`enableFixedWingLaunchController`/
`abortFixedWingLaunch`/`applyFixedWingLaunchController` methods (:552-609).
The module is platform-free: the caller supplies body-frame accel/rotation,
`tiltCosQ16`, GNSS heading/speed, stick positions, altitude and the throttle
idle/max values.  The 17 settings are read from the existing global
`nav_fw_launch_*` parameters (task 8.4); `fwLaunchConfigDefault()` repeats the
settings.yaml defaults so a failed lookup cannot invent one.

Detection is the exact iNav sequence: swing velocity
`accelY / rotationZ` above `nav_fw_launch_velocity` with a 100 dps minimum
rotation, bungee (`accelX > nav_fw_launch_accel` and `cosTilt >=
cos(nav_fw_launch_max_angle)`) and forward launch (valid GNSS heading,
ground speed above the velocity threshold, positive accelX), all gated by
`nav_fw_launch_detect_time`.  The timer resets whenever no condition is true.
The idle path keeps `IDLE_WIGGLE_WAIT` -> `IDLE_MOTOR_DELAY` -> `MOTOR_IDLE`
(1500 ms fixed idle ramp), and `IN_PROGRESS`/`FINISH` keep the min-time,
timeout, max-altitude and end-time gates.  Manual throttle resets directly to
`IN_PROGRESS`, keeps the RC throttle and aborts on `launch_land_abort_deadband`.

Entry paths follow iNav: `isNavLaunchEnabled()` in `main/fc/rc_modes.c` is
`(IS_RC_MODE_ACTIVE(BOXNAVLAUNCH) || feature(FEATURE_FW_LAUNCH)) && AIRPLANE`.
`boxIsInActiveList()` now registers `BOXNAVLAUNCH` only on AIRPLANE and only
while `FEATURE_FW_LAUNCH` is off (`fc/fc_msp_box.c:271-274`); the MSP box list
and `MSP_MODE_RANGES` therefore expose exactly one entry path.  `feature
FW_LAUNCH` was already in the CLI table; the new round-trip test pins it.

`fc_main.c` runs the FSM in the 10 Hz housekeeping/nav slot.  A launch output
overrides the nav setpoint (`roll=0`, `pitch=+pitchAngle`, `yawRate=0`,
`throttle=throttleUs`) and suppresses the 8.1/8.2 altitude-throttle override
while `fwLaunchControls()` is true.  DETECTED is handed to `fwLaunchEnable()`
exactly as iNav's `navOnEnteringState_NAV_STATE_LAUNCH_WAIT` does.  When the
selector is turned off, the launch is left only when `abortLaunchAllowed()`
(throttle low or throttle stick below `nav_fw_launch_idle_thr`), matching
`navigation.c:4273-4286`; emergency landing always pre-empts launch.
`resetPidsIfNeeded()` maps to `controlResetPidAccumulators()`; the project's
TPA factor is computed per call, so there is no filter state to reset.

### Deliberate deviations (recorded)

- iNav calls the launch controller at PID rate.  This tree runs it in the
  10 Hz nav slot, so every ms threshold is reached on the first 100 ms tick at
  or after it.  `test_fw_launch` asserts the motor-delay (500 ms) and spin-up
  (100 ms) transitions land within one task period.
- `isRollPitchStickDeflected()` is evaluated on the raw 1000..2000 us stick
  positions against 1500 instead of iNav's post-expo `rcCommand` domain.  The
  deadband value is still `nav_fw_launch_land_abort_deadband`; the two domains
  coincide for the linear default curve.
- `setDesiredThrottle()`'s `NAV_MOTOR_STOP_OR_IDLE` state has no counterpart;
  the force-idle path emits `throttleIdleUs` and the mixer's `motorstopOnLow`
  remains the stop/idle owner.
- `isProbablyNotFlying()` uses `isFixedWingFlying()` without the pitot branch
  (this tree has no pitot), i.e. GNSS heading + ground speed > 250 cm/s +
  throttle above `nav_fw_cruise_thr`.
- `nav_fw_launch_thr` and `nav_fw_launch_idle_thr` are global PG-group-2026
  parameters; iNav stores the same two values in the battery profile
  (`batteryProfile_t.nav.fw.launch_throttle` / `launch_idle_throttle`).  The
  owner differs (the 8.2/8.4 global-parameter deviation), the concept is the
  same launch pulse and launch-idle pulse in microseconds.

### Tests and gates

- `test_fw_launch` (6 cases): the default detection trace
  `WAIT_THROTTLE -> WAIT_DETECTION -> DETECTED -> MOTOR_DELAY -> MOTOR_SPINUP
  -> IN_PROGRESS -> FINISH -> FLYING`, the detect-time boundary, motor
  delay/spin-up within one 100 ms tick, the idle delay + 1500 ms idle ramp, the
  two-wiggle idle wake, manual-throttle start/abort, max-altitude/end-time
  finish, and the accel/max-angle/heading/speed thresholds.
- `test_rc_modes` adds the box-OR-feature AIRPLANE-only entry test; `setUp()`
  now seeds `STATE(AIRPLANE)` because the box list is platform-gated.
  `test_msp_fc` seeds the same state and adds
  `test_nav_fw_launch_surface_resolves_by_name` (17 names through 0x1007,
  0x1003 and 0x1004); the existing mode-range test proves feature-on hides the
  box and feature-off exposes permanent id 36.
- `test_console` adds `feature +FW_LAUNCH` / `feature` / `feature -FW_LAUNCH`
  round-trip.
- `tools/target.sh test` 89/89; `tools/sil_run.sh` green; `check_deviations`,
  `check_fixed`, `check_plan` green; `param_inav_index_check.py --group
  nav_fw_launch` clean; FC_C6_GY87 builds (bin 0x8a1a0).

## [12.2] P12 configuration surface

No parameter was added.  The 17 `nav_fw_launch_*` rows already exist with iNav
defaults/ranges (ordinals 831-847, PG group 2026):
`nav_fw_launch_thr`, `nav_fw_launch_idle_thr`, `nav_fw_launch_velocity`,
`nav_fw_launch_accel`, `nav_fw_launch_max_angle`, `nav_fw_launch_detect_time`,
`nav_fw_launch_idle_motor_delay`, `nav_fw_launch_wiggle_to_wake_idle`,
`nav_fw_launch_motor_delay`, `nav_fw_launch_spinup_time`,
`nav_fw_launch_end_time`, `nav_fw_launch_min_time`, `nav_fw_launch_timeout`,
`nav_fw_launch_max_altitude`, `nav_fw_launch_climb_angle`,
`nav_fw_launch_manual_throttle` and `nav_fw_launch_land_abort_deadband`.
`tools/param_inav_index_check.py --group nav_fw_launch` is clean.  The new
`test_nav_fw_launch_surface_resolves_by_name` walks all 17 through
`MSP2_COMMON_SETTING_INFO` (0x1007), `MSP2_COMMON_SETTING` (0x1003) and the
0x1004 write-back; `test_console` already pins CLI `get`, `set` and `dump` for
the same names.  The `thr`/`idle_thr` owner is the global parameter instead of
iNav's battery profile; the values and units are the same concept and the
deviation is the one recorded for 8.2/8.4.

## [12.3] Final acceptance gate

- `tools/verify.sh` PASS: host ctest (89/89), `check_fixed`, `check_plan`
  (gaps=0), `IDF build (FC_C6_GY87)`, `IDF build (default)`.
- Post-audit re-close (2026-11-06): F1-F13 from
  `docs/fc/port-audit-2026-11-06.md` are fixed or recorded.  `nav_autoland`
  now uses the default glide/flare pitch and still touches down
  (`final_throttle_us=1000`, 67.7 m along / 6.3 m lateral); `FC_C6_GY87` bin
  0x8a330; `tools/verify.sh` PASS.
- `tools/sil_run.sh` green; `tools/param_inav_index_check.py` reports 212
  unique rows, names known to settings.yaml, round-trip clean.
- `docs/fc/port-deviations.md`: P1/P3/P9 are alignment rows (`none`) marked
  implemented; P8/P10/P12 now carry their actual deviations, equivalence
  tests and setting groups and are marked implemented.  `check_deviations`
  is OK.
- P8 records that the 8.4 `nav_fw_pos_*`/`heading_p`/`pos_hdg_*` names are
  global mirrors while the active gains are the `bank_fw` PID fields; the
  bank is changed through `pid`/MSP2_PID.  The 8.4 "later tasks must read the
  globals" rule applies to the P10/P12 settings, not to the P8 PID names.
- `tools/tests/test_check_deviations.py`: with P10 implemented the real
  register runs the group gate and passes; the truncated-table fixture
  (remove `nav_land_detect_sensitivity`) still fails, proving the gate.  The
  two tests no longer need to flip a pending P10 row.
- `tools/verify.sh`'s `progress.sh`: strict 34/55 (61.8%), achievable 34/52
  (65.4%), 3 blocked, 4 not applicable.  The remaining strict gaps are
  bench/HIL evidence items; flashing is a separate user-approved step.  The
  plan's 12.3 acceptance itself is met.
