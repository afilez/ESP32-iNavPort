# O5 / Control service

Input revision: `docs/fc/components/o5-control-service.md` (draft, 97 lines),
`main/control/pid.h`, `main/control/mixer.h`, `main/control/setpoint.h`,
`main/rc/rc_output.h`, `main/rc/failsafe.h`, `main/attitude/attitude.h`,
`main/fc_main.c`.

Produced:

- `main/control/control.h/.c`: mode dispatch, STAB angle/rate cascade, three
  rate PID instances and the single output call.
- `test/spec/test_control.c` (10 tests, links the real control -> rc_output ->
  mixer -> pwm_output -> hal_pwm chain against the H5 mock).
- `test/CMakeLists.txt`: `test_control` target and ctest entry.
- `main/CMakeLists.txt`: `control/control.c` in SRCS.
- `main/fc_main.c`: `controlInit()` at boot; the 100 Hz slot now computes the
  elapsed dt, snapshots the attitude, runs `failsafeUpdate`, passes the RC
  frame, attitude snapshot, verdict and dt to the control service, and lets the
  service call `rcOutputProcess`. The direct output call and the direct
  failsafe latch in that slot were removed.

## Behaviour implemented

- MANUAL: `rcOutputProcess(rc, NULL, OUTPUT_MODE_MANUAL)`, so O3 builds the RC
  axes and runs the mixer. The control service never writes PWM.
- STAB:
  - stick roll/pitch -> desired angle, clamped to the angle limit (roll 45 deg,
    pitch 30 deg default);
  - angle error x angle gain -> rate setpoint, clamped to the rate limit
    (roll/pitch 200 dps);
  - rate error -> per-axis rate PID;
  - stick yaw -> yaw rate setpoint, clamped to 100 dps; rate PID only, no
    heading hold;
  - throttle is the Q15 stick value copied into `axis[3]`.
- The rate PID output is written to the documented `rollDeg`, `pitchDeg` and
  `yawRateDps` fields and clamped there, because O3's setpoint has no separate
  surface-command field.
- The measured rate is derived from successive M4 Euler snapshots over the
  scheduler dt. The M4 snapshot does not carry angular rates.
- Integrators reset on `controlSetMode` changes, on leaving STAB, on an
  armed/disarmed transition and when the attitude is unavailable.
- Invalid attitude in STAB: `ctl.valid = false`; O3 fails safe (surfaces
  centred, throttle zero, disarm).
- Invalid RC in STAB: the mode falls back to MANUAL, a `rcLost` failsafe
  request is latched, and the output layer fails safe instead of using a stale
  STAB setpoint. A fresh RC frame does not silently restore STAB.
- Active failsafe verdict: wins over every mode. The request is latched, the
  integrators reset, and the output layer writes the failsafe pulses.
- NAV: accepted by the mode enum but rejected in V4 (no N5 setpoint), so it
  builds an invalid setpoint and O3 fails safe.
- `dtUs == 0` is passed unchanged to the PID (integrator and derivative state
  held); the attitude rate keeps its previous value on a zero-dt step.
- No dynamic allocation; PID state is three static instances. No float or
  double in `main/control`.

## Parameter names

C1 has no rate PID entries in the current defaults table. O5 therefore loads
these names when present and otherwise uses the built-in conservative
defaults; the C1 table was not modified.

| Name | Default |
|---|---|
| `angle_kp` | 4.0 dps per deg |
| `angle_limit_roll` | 45 deg |
| `angle_limit_pitch` | 30 deg |
| `yaw_rate_limit` | 100 dps |
| `rate_limit_roll` | 200 dps |
| `rate_limit_pitch` | 200 dps |
| `pid_roll_kp` / `pid_roll_ki` / `pid_roll_kd` | 0.05 / 0.10 / 0 |
| `pid_pitch_kp` / `pid_pitch_ki` / `pid_pitch_kd` | 0.05 / 0.10 / 0 |
| `pid_yaw_kp` / `pid_yaw_ki` / `pid_yaw_kd` | 0.30 / 0.10 / 0 |

## Build and test evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_control

$ cd test/build && ctest --output-on-failure
...
24/25 Test #24: test_failsafe ....................   Passed    0.00 sec
25/25 Test #25: test_control .....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 25
Total Test time (real) =   1.94 sec
```

`test_control`: 10 tests, 0 failures.

```
test_manual_passes_rc_to_output_layer:PASS
test_stab_level_holds_surfaces_near_neutral:PASS
test_stab_roll_command_sign_and_saturation:PASS
test_stab_without_attitude_fails_safe:PASS
test_invalid_rc_falls_back_to_manual:PASS
test_failsafe_verdict_overrides_stab:PASS
test_mode_change_resets_integrators:PASS
test_arming_transition_resets_integrators:PASS
test_zero_dt_holds_control_state:PASS
test_armed_and_disarmed_throttle_gating:PASS
10 Tests 0 Failures 0 Ignored
OK
```

```
$ source tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
[3/9] Building C object .../fc_main.c.obj
[4/9] Building C object .../control/control.c.obj
[5/9] Linking C static library esp-idf/main/libmain.a
[7/9] Linking CXX executable sensor_converter.elf
sensor_converter.bin binary size 0x492b0 bytes. Smallest app partition is
0x100000 bytes. 0xb6d50 bytes (71%) free.
Project build complete.
```

Exit code 0; no warnings for `control.c` or `fc_main.c`.

## Deviations

- **Process signature.** The component document lists `controlProcess(void)`.
  The task requires the 100 Hz slot to pass the RC frame, attitude snapshot,
  failsafe verdict and dt. `controlProcess(rc, attitude, failsafe, dtUs)` is
  used; the setpoint type and the mode API from section 3 are unchanged.
  Keeping the void form would force hidden global state and would not satisfy
  the integration requirement.
- **Rate source.** M4 publishes Euler angles but no angular rates. The rate PID
  therefore differentiates successive angle snapshots over the scheduler dt
  (wrap-safe for roll/yaw). A future M4 rate field can replace this without
  changing the control interface.
- **PID output mapping.** `controlSetpoint_t` has no surface-command field, so
  the rate PID output is written to `rollDeg`/`pitchDeg`/`yawRateDps` and
  clamped to the documented limits. It is a degree-equivalent command consumed
  by the mixer, not a direct angle measurement.
- **C1 gains.** The current C1 table has no rate PID gains. O5 reads the names
  above and falls back to built-in defaults; no config file was modified.
  Adding those entries to C1 later will take effect without a code change.
- **Mode selection.** `controlSetMode` is the only selector; `controlInit`
  defaults to MANUAL. No mode channel was invented because section 9 of the
  component document leaves it open.
- **NAV.** Implemented as an explicit rejection in V4, as required by the task's
  "no navigation" boundary.

## Next

Component complete. Bench work still required: stick-to-surface direction,
STAB level hold, failsafe injection and a real rate source check.

## Open questions

- Mode channel and switch positions (component section 9 open question 1).
- Whether the rate PID should read a future M4 angular-rate field instead of
  the differentiated Euler angles.

## Resolution: NAV setpoint input

N5 now hands its setpoint to the control service instead of dispatching it
directly from `fc_main.c`.

API added to `main/control/control.h`:

```c
#define CONTROL_NAV_TIMEOUT_MS 250U
void controlSetNavSetpoint(const controlSetpoint_t *setpoint);
```

- The 10 Hz slot calls it after `navUpdate`; a refresh resets the age and a
  NULL/invalid setpoint clears validity.
- NAV consumes `rollDeg`/`pitchDeg` as desired angles, `yawRateDps` as a
  desired rate and `axis[3]` as throttle. The STAB rate/attitude PID helper is
  shared, so both modes use one cascade and one output call.
- Stale (older than 250 ms of control time) or invalid NAV setpoints fall back
  to MANUAL. MANUAL and STAB paths are unchanged.
- `test_control` grew from 10 to 15 tests; all 31 ctest targets pass and the
  FC firmware builds (0x4d680 bytes, exit 0).

## Resolution: gyro rate source and C1 PID parameters

### Rate source

- The rate PID measurement now comes from the latest S4 sample:
  `sensorBusGetImu()`, consumed from the bus with no I2C access.
- Raw MPU6050 gyro values are Q15 ratios of `GYRO_FS_DPS` (2000 dps, FS_SEL
  `0x18`), matching `main/attitude`. Conversion:
  `dps_q16 = raw * GYRO_FS_DPS * 65536 / 32768`; `gx/gy/gz` map to
  roll/pitch/yaw rate.
- A sample older than 20 ms (`platformMillis()` minus `timestampMs`), or a
  failed/absent `sensorBusGetImu()`, invalidates the STAB/NAV setpoint and the
  existing output-layer failsafe path runs. Exactly 20 ms remains fresh.
- The Euler snapshot is now used only by the outer angle loop. The Euler
  difference rate path and its state were removed.

### C1 parameters added

Exactly these nine `PARAM_DEF_Q16` entries were added to
`main/config/param_defaults.c` inside the existing
`PARAM_DEFAULTS_NO_MIXER` guard, so the host console fixture still sees its
four attitude entries:

| Name | Default | Unit |
|---|---|---|
| `pid_roll_kp` | 3277 | Q16.16 |
| `pid_roll_ki` | 6554 | Q16.16 |
| `pid_roll_kd` | 0 | Q16.16 |
| `pid_pitch_kp` | 3277 | Q16.16 |
| `pid_pitch_ki` | 6554 | Q16.16 |
| `pid_pitch_kd` | 0 | Q16.16 |
| `pid_yaw_kp` | 19661 | Q16.16 |
| `pid_yaw_ki` | 6554 | Q16.16 |
| `pid_yaw_kd` | 0 | Q16.16 |

- No angle-loop P gains were added: the O5 control document does not name
  them. `controlInit()` still reads `angle_kp` when present and otherwise uses
  the built-in 4.0 dps/deg fallback.
- `controlInit()` loads the nine gains with `paramGet`; the compiled constants
  remain only as the missing-parameter fallback.
- Rate-limit and angle clamps are unchanged (roll 45 deg, pitch 30 deg, yaw
  rate 100 dps, roll/pitch rate 200 dps).
- `PARAM_TABLE_VERSION` bumped 2 -> 3 because the table layout changed.
- Adding nine entries raises the normal table from 57 to 66 entries. The
  fixed 64-entry capacities in `param.c` and `storage.c` were therefore raised
  to 80, and `test_storage.c`'s fixed 64-entry round-trip array/bound was
  raised to 80. The blob layout and storage format are unchanged. Without
  this capacity change `paramInit()` and `storageSave()` reject the table.
- `test_param.c` and `test_param_defaults.c` counts updated 57 -> 66, with
  exact-default and round-trip coverage for the new names.

### Tests

`test_control` grew from 15 to 17 tests. Two new tests:

- `test_stab_rate_comes_from_gyro` injects a synthetic S4 sample of
  `gx = gy = gz = 1638` (~100 dps) while the Euler snapshot stays level and
  static. The resulting roll/pitch/yaw pulses are 1458/1458/1425 us; the
  removed Euler-difference path would have produced 1500 us.
- `test_stale_imu_fails_safe` checks the 20 ms boundary, a 21 ms old sample
  and an absent sample; stale/absent input produces the failsafe pulses and
  disarms.

### Build and test evidence

```text
$ cmake --build test/build -j
[100%] Built target test_control

$ cd test/build && ctest --output-on-failure
...
100% tests passed, 0 tests failed out of 35
Total Test time (real) =   2.00 sec
```

`test_control`: 17 tests, 0 failures.

```text
$ source tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
Project build complete.
sensor_converter.bin binary size 0x4eee0 bytes.
Smallest app partition is 0x100000 bytes. 0xb1120 bytes (69%) free.
Exit code 0
```

