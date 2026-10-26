# T3 / SIL harness

Input revision: `docs/fc/components/t3-sil-harness.md` (draft, 113 lines),
`main/fc_main.c`, `main/sched/scheduler.h`, `main/sensors/sensor_bus.h`,
`main/rc/rc_source.h`, `main/rc/rc_output.h`, `main/control/control.h`,
`main/nav/nav.h`, `test/spec/mocks/*`.

## Produced

- `test/sil/sil.h`: `silScenario_t` unchanged from section 3 and
  `silResult_t` with the documented peak/RMS attitude error, cross-track max,
  RTH distance, altitude error and first failure reason.
- `test/sil/sil.c`: validation, fixed-step driver, metrics, threshold
  evaluation and CSV trace writer.
- `test/sil/sil_input.c/.h`: CSV replay for IMU/baro, RC and GNSS rows,
  missing-sample counter and NMEA rendering.
- `test/sil/sil_platform.c`: fake microsecond clock and the real scheduler
  timer seam; injects I2C samples before each 1 ms tick.
- `test/sil/sil_stubs.c`: console, UART transport, CRSF telemetry and
  `fc_bridge` plumbing stubs.
- `test/sil/sil_scenarios.c/.h`: checked-in scenario table.
- `test/sil/sil_runner.c`: one-scenario-per-process runner and report printer.
- `test/sil/sil_self_test.c`: failing-input contract tests (section 7).
- `test/sil/gen_scenarios.py`: deterministic input generator (fixed seed).
- `test/sil/scenarios/*.csv`: checked-in scenario inputs.
- `test/sil/reports/*.csv`, `test/sil/reports/*.txt`: run output.
- `test/CMakeLists.txt`: `sil_core`, `sil_runner`, `sil_self_test`, `sil_check`
  targets. None is registered with `add_test`, so the default ctest suite is
  unchanged.
- `tools/sil_run.sh`: builds the host tree and runs every scenario.
- `main/fc_main.c`: three host-only hooks behind `SIL_HOST` (see below).

## Production seams

`SIL_HOST` is never defined by a firmware build. The hooks only observe or
load scenario data and do not change ordering or decisions.

1. `silHostConfigure()` after `navInit()`:
   sets the local origin to (0, 0) through `positionInit()` and loads
   `scenario->waypoints` through `navLoadWaypoints()`.
2. `silHostHousekeeping()` after `navUpdate()`:
   exposes the 10 Hz navigation state so the GNSS-loss transition is measured
   at the rate at which N5 changes it.
3. `silHostTelemetry(...)` after `controlProcess()` in the 100 Hz slot:
   forwards the attitude snapshot, N5 setpoint, control mode, nav state,
   failsafe state and N6 altitude state to the recorder. PWM is read from the
   existing H5 mock after the output layer has written it.

No production module, driver, protocol, config, CLI, target/Kconfig, `hw/*` or
`esp32c6/*` file was changed.

## How the loop is driven

`fcMain()` is called unchanged. The fake platform advances in 1 ms steps for
input injection and fires the real scheduler callback at the registered base
period (2 ms). Scheduler deadlines (2 ms / 10 ms / 100 ms) are not changed, so
the run is a pure function of the input logs. The fake clock starts at 1,000,000 us
and a scenario stops at its exact `durationMs` (a multiple of 2 ms).

Inputs:

- IMU: each CSV row is written into the mock MPU6050 registers; the production
  S1 driver, S4 bus and Mahony/M4 attitude service run normally.
- Barometer: the BMP180 calibration registers are primed and the data
  registers are updated when the production driver writes a conversion
  command. `bmp180.c` performs the compensation.
- RC: the `fc_bridge` source returns the latest replayed 16-channel frame.
  A missing row holds the last frame; link age is still measured by O4/O3.
- GNSS: each row is rendered as GGA+RMC and fed through the production N1
  parser and N3 position estimator. The origin is (0, 0) as above.
- PWM: the existing H5 mock records the LEDC duty written by O3.

## Input CSV format

`imuFile` (required header):
`time_ms,ax,ay,az,gx,gy,gz,truth_roll_cdeg,truth_pitch_cdeg,i2c_present`
plus optional `baro_ut,baro_raw24,baro_truth_alt_cm`. Barometer samples ride in
the same sensor log because section 3 defines only `imuFile`, `gnssFile` and
`rcFile`; the interface was not extended.

`rcFile`: `time_ms,ch1..ch16` (20 ms replay period).
`gnssFile`: `time_ms,lat_e7,lon_e7,alt_mm,speed_cms,course_cdeg` (100 ms).
Trace CSV: one row per 100 Hz control tick with relative time, validity,
attitude, nav setpoint, nav/control/failsafe states, baro pressure, 5 PWM
pulses and N6 altitude state.

## Scenarios and results

`./tools/sil_run.sh` (exit 0):

| Scenario | Result | Evidence |
|---|---|---|
| `level_hover` | PASS | peak 4 cdeg, RMS 1 cdeg, all surfaces 1500 us |
| `rc_step` | PASS | roll step 1500 -> 1800 us; final roll PWM 1806 us, opposite 1194 us |
| `imu_tilt` | PASS | 30 deg roll / 8 deg pitch ramp; peak 26 cdeg, RMS 10 cdeg |
| `gnss_track` | PASS | cross-track max 198 cm (< 10 m); WP -> RTH at 1000 ms after loss |
| `failsafe_drop` | PASS | final state FAILSAFE, throttle 1000 us, other outputs 1500 us |
| `baro_step` | PASS | 291 cm pressure step; max altitude error 2960 mm (< 5 m) |
| `rth_return` | PASS | RTH distance 500 cm (< 15 m), final state LOITER |
| `service_fault` | FAIL as expected | attitude invalid at 600 ms; 150 samples kept |
| `threshold_offset` | FAIL as expected | injected 6 deg reference offset; peak 600 cdeg > 5 deg |

Failing-input contract (`sil_self_test`, 7 tests, 0 failures): missing IMU
file (file named, no step), zero length, odd length, 17 waypoints, non-zero
count with NULL list, latitude out of range, longitude out of range.

`rc_step` also contains one missing RC row (40 ms gap): `missing_rc = 1`, the
last frame is held and the scenario still passes.

## Build and verification evidence

```
$ ./tools/sil_run.sh
7 Tests 0 Failures 0 Ignored
OK
... nine scenarios ...
SIL: all scenarios matched the expected result
```

```
$ cd test/build && ctest --output-on-failure
100% tests passed, 0 tests failed out of 35
Total Test time (real) =   1.94 sec
```

Strict host compile of every new SIL file and `fc_main.c` with
`-Wall -Wextra -Werror`: `STRICT_OK`.

Firmware build with the host hooks compiled out:

```
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
sensor_converter.bin binary size 0x4eee0 bytes. ... (69%) free.
Project build complete.
```

## Deviations and limits

- Section 9 open question 3 is implemented as "reject" for a `durationMs`
  that is not a whole multiple of the 2 ms step.
- The barometer is not a separate scenario field; its samples use optional
  columns in `imuFile` so that section 3 remains normative.
- The RC source is stubbed at the `fc_bridge` boundary instead of replaying a
  wire protocol; the canonical `rcChannels_t` and all downstream policy are
  production code.
- GNSS rows are rendered to NMEA with the standard GGA quality field set to 2
  because N1 rejects GGA quality 1 as "no fix" (N1 uses the field as fix type).
- The GNSS-loss transition is measured from the first missing GNSS sample
  (last row + 100 ms) and observed in the 10 Hz housekeeping slot: 1000 ms.
- One scenario per process because production modules keep static state.
- The default ctest count is unchanged at 35; the SIL targets are separate.
