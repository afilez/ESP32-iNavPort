# Airspeed PT1, accelerometer and magnetometer calibration parity — 2026-11-10

Recorded: 2026-11-10
Reference: iNav 8.0.0 at `/home/felix/Downloads/inav`
Scope: host tests and ESP-IDF builds only.

**Status: not flashed / hardware unverified.** Nothing was flashed and no serial
port was opened. Physical six-face IMU calibration, physical magnetometer
calibration, the Configurator GUI flow and every runtime behaviour remain
unverified.

## 1. Airspeed PT1

iNav reference: `src/main/sensors/pitotmeter.c:73-74,213,253-271` and
`src/main/common/filter.c:86-91`.

- The cutoff is iNav's `pitot_lpf_milli_hz` default **350 mHz**. This step keeps
  it as a constant (`PITOT_LPF_MILLI_HZ`); no new persisted parameter is added.
- The filter update is iNav's `pt1FilterApply3()` recurrence
  `state += dt / (RC + dt) * (input - state)`, applied to the differential
  pressure at the **100 Hz** `bridgeMspToCrsfProcess()` path.
- The filter is applied only **after** the existing pitot zero calibration
  completes. The filter state starts at zero, and the first post-calibration
  `dt` does not span the calibration window.
- The HIL pressure bypass is unchanged: a fresh simulator sample still
  overrides the physical estimate, and a UART frame accepted during HIL stays
  masked.
- `pitot_scale` remains unimplemented, and the project still zeroes the airspeed
  after 500 ms without a fresh sample instead of retaining the last estimate.
  Both remain open.

## 2. Accelerometer calibration

iNav reference: `src/main/sensors/acceleration.c:358-512`,
`src/main/common/calibration.c:25-110`, `src/main/common/maths.c:392-535`.

- Per-face window: **500 ms** (`src/main/sensors/sensors.h:45`,
  `CALIBRATING_ACC_TIME_MS`).
- Per-face acceptance: **5% of 1 g** standard deviation, started with
  `acc.dev.acc_1G * 0.05f`; `allowFailure=true`, so a failed face invalidates the
  run instead of committing a partial result.
- Face detection: iNav `getPrimaryAxisIndex()` with the `/1.5` tolerance. The
  face order is +Z, -Z, +X, -X, +Y, -Y.
- A **+Z start is a top-up**: it clears every collected face and the calibrated
  state, then restarts the 500 ms window. A repeated start while the accel run
  is active is accepted, not rejected as busy.
- There is **no motion gate** for the accelerometer run; face detection is the
  only start condition. The stationary check belongs to gyro calibration.
- Offset and scale use iNav's Gauss LR solve, not a two-face mean.
- `MSP_CALIBRATION_DATA` byte 0 uses iNav's per-face
  `accGetCalibrationAxisFlags()` bit order with bitMap `{0,1,3,5,2,4}`;
  `0x3F` is reported only when a non-neutral stored trim is in effect.
- `MSP_ACC_CALIBRATION` (0x00CD) now has the iNav armed guard and no payload
  length gate. `MSP_STATUS_EX` (0x0096) byte 15 carries the same face mask.
- Persistence uses the existing C1/C2 save path on completion.
- The beeper is omitted because this project has no beeper subsystem; this is
  the same omission already recorded for battery beeps. The q15 gain saturates
  at unity (`32767`), which is the documented representation.

## 3. Magnetometer calibration

iNav reference: `src/main/sensors/compass.c:360-470` and
`src/main/fc/fc_msp.c:2598-2602`.

- Flow: iNav's `CALIBRATE_MAG` state machine.
- Window: **30 s**, iNav's default `mag_calibration_time`
  (`src/main/fc/settings.yaml:606-611`). It remains the fixed iNav default; no
  new parameter is added.
- Rotation gate: **8 degrees**, implemented as
  `avgMag > 0.01 && diffMag / avgMag > 0.14^2` (`tan(8 deg) ≈ 0.14`).
- Offset: iNav's Gauss LR solve (`sensorCalibrationSolveForOffset()`).
- Gain: `magGain = ABS(deviation - zero)` per axis, with **1024** as unity.
- Mapping to the project's q15 scale:
  `mag_scale = round(32768 * 1024 / gain)`.
- `MSP_CALIBRATION_DATA` reports the mag gain in iNav's 1024-unity form.
- The neutral rule matches iNav: all-zero offsets plus all-1024 gains mean not
  calibrated.
- Persistence follows the iNav save-on-completion behaviour through the
  existing C1/C2 path.
- `mag_calibration_time` is not exposed; the 30 s default is fixed. No new
  parameter was added.
- A physical magnetometer run is pending, and the bench has no magnetometer
  configured per `acceptance.yaml` V3-4.

## 4. Tests

- Full host suite: **`ctest` 89/89**.
- Focused counts reported by the implementation:
  - `test_calibration` **29/29**;
  - `test_mag_cal` **13/13**;
  - `test_msp_fc` **272/272**.
- Airspeed adds `test_msp_sensor_pt1_filters_after_calibration` and updates the
  bridge/serial convergence tests (`test_fc_bridge_airspeed`,
  `test_msp_serial`).

## 5. Builds

| TARGET | Binary size | Hex | Result |
|---|---|---|---|
| `FC_C6_GY87` | 599072 bytes | `0x92420` | exit 0 |
| `FC_S3_GY87` | 576464 bytes | `0x8cbd0` | exit 0 |

## 6. Not flashed / hardware unverified

- Physical six-face IMU calibration was not run.
- Physical magnetometer calibration was not run; the bench has no magnetometer
  configured per `acceptance.yaml` V3-4.
- The Configurator GUI calibration flow was not run.
- No runtime behaviour was observed.
- Nothing was flashed; no serial port was opened.
- V3-2/V3-4 hardware acceptance is not claimed.

## 7. Files changed in the code work (not edited by this record)

- `main/protocol/msp/msp_sensor.c`, `main/protocol/msp/msp_sensor.h`
- `main/bridge/msp_to_crsf.c`
- `main/protocol/msp/msp_fc.c`
- `main/sensors/calibration.c`, `main/sensors/calibration.h`
- `main/sensors/mag_cal.c`, `main/sensors/mag_cal.h`
- Tests: `test/spec/test_msp_sensor.c`, `test/spec/test_fc_bridge_airspeed.c`,
  `test/spec/test_msp_serial.c`, `test/spec/test_msp_fc.c`,
  `test/spec/test_calibration.c`, `test/spec/test_mag_cal.c`

## 8. Unchanged

`MSP_SET_CALIBRATION_DATA` (0x000F) was not changed; its documented edge
differences (stricter range checks, no mag/opflow tail storage) remain.
