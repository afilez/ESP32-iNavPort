# C4 — Magnetometer Calibration

Status: implemented, host-tested; physical magnetometer run pending
Layer: L3
Milestone: V3
Depends on: S3, C1

## 1. Purpose

Remove the hard-iron zero from the magnetometer so heading is usable when the
device is present. iNav's `CALIBRATE_MAG` flow solves the raw zero and a
per-axis raw gain; it does not fit a soft-iron matrix.

## 2. Responsibilities

- Collect raw samples during a rotation over iNav's 30 s window.
- Accept a sample only when the 8-degree rotation gate passes.
- Solve the raw hard-iron zero with the Gauss LR solver.
- Derive the per-axis raw `magGain` from the largest deviation.
- Store zero and gain through C1/C2.

## 3. Interface

`main/sensors/mag_cal.h`:

```c
typedef struct {
    int16_t zero[3];   /* raw hard-iron zero, chip counts */
    int16_t gain[3];   /* raw per-axis gain, 1024 unity */
    bool    valid;
} magCalib_t;

bool magCalibInit(void);
bool magCalibIsNeutral(const magCalib_t *c);
bool magCalibLoadParams(magCalib_t *c);
bool magCalibStoreParams(const magCalib_t *c);
```

Runtime mounting is not part of this interface. `main/sensors/sensor_bus.c`
applies iNav's `align_mag` 90-degree steps when no external mount angles are
set, or the continuous `align_mag_roll/pitch/yaw` rotation when any is non-zero;
the latter also suppresses board alignment. There is no project mount-map
parameter layer.

Both arrays are raw sensor counts. `zero` is the hard-iron centre and `gain` is
iNav's `magGain` with 1024 unity (`src/main/sensors/compass.c:455-475`).

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `zero[3]` | `int16_t`, raw counts | -32768 | 32767 | 1 count | `lrintf()` result saturated to INT16 |
| `gain[3]` | `int16_t`, raw counts | 1 | 32767 | 1 | 1024 is unity; `gain <= 0` is rejected and the persisted trim restored |
| `valid` | `bool` | 0 | 1 | — | only 0 and 1 are assigned |
| Calibration window | `uint32_t`, ms | 30000 | 30000 | 1 ms | fixed iNav `mag_calibration_time` default (`settings.yaml:606-611`); no new parameter |
| Rotation gate | ratio | 0.0196 | — | — | accept only when `avgMag > 0.01` and `diffMag / avgMag > 0.14^2` (8 degrees) |
| Mag gain | `int16_t` | 1 | 32767 | 1 | iNav `magGain = ABS(deviation - zero)`; 1024 is unity |

## 4. Behaviour

- The flow is iNav's `CALIBRATE_MAG` state machine
  (`src/main/sensors/compass.c:360-470`). On start the zero is set to 0, the
  gain to 1024, and the rotation gate and the offset solve are reset. A
  repeated start re-arms the 30 s window.
- The window is 30 s, iNav's `mag_calibration_time` default
  (`settings.yaml:606-611`). It remains a fixed default; no new parameter is
  added.
- A sample is accepted only when the rotation gate passes:
  `avgMag > 0.01 && diffMag / avgMag > 0.14^2` (about 8 degrees between
  samples). The signed raw sample with the largest absolute value per axis is
  tracked alongside.
- At the end, the zero is solved with iNav's Gauss LR
  (`sensorCalibrationSolveForOffset()`) and saturated to int16. Each axis gain
  is `magGain = ABS(deviation - zero)`, clamped to 32767. Both terms are
  already raw chip counts, so no unit conversion is applied.
- Runtime physical view: `clamp(round((raw - zero) * 32768 / lsbPerGauss))`
  Q15 gauss. Normalized view: `trunc((raw - zero) * 1024 / gain)` int32. Both
  apply the configured mount exactly once, after zero/gain
  (`src/main/sensors/sensor_bus.c`).
- `MSP_CALIBRATION_DATA` reports the raw zero and gain (1024 unity); it does
  not convert to a q15 scale.
- `MSP_MAG_CALIBRATION` refuses while armed (`fc_msp.c:2598-2602`).
- The neutral rule matches iNav: zero all 0 and gain all 1024 mean not
  calibrated.
- Results are persisted on completion through the existing C1/C2 save path,
  matching iNav `saveConfigAndNotify()`.
- Applied before the attitude filter uses the sample.

## 5. Error handling

- No magnetometer: start returns `false`; no error storm.
- A non-finite solve, a zero/negative gain, or an unrepresentable value restores
  the previously persisted zero/gain, sets `CALIB_ERROR` and does not write or
  save.
- A neutral stored config reports not calibrated; yaw is not treated as
  mag-aided until a real run completes.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | Gauss LR accumulator and per-axis deviation state; no sample buffer |
| Flash | < 4 KB |
| CPU | housekeeping only; no new periodic task |

## 7. Tests

- `test_calibration`: T3 asserts the exact raw zero/gain from a known integer
  sphere; T4 covers a singular/non-finite solve restoring the persisted trim
  without writes, the constant-X zero-deviation rejection, the 32767 max
  boundary and gain-0 policy rejection.
- `test_mag_cal`: raw `zero[3]`/`gain[3]` load/store, neutral 0/1024, the
  table's 1..32767 gain clamp and the corrupt-slot read-side guard.
- Full host suite: `ctest` 91/91.
- Physical magnetometer run: **pending**; the bench has no magnetometer
  configured per `acceptance.yaml` V3-4, and nothing was flashed.

## 8. Acceptance evidence

Host evidence (2026-11-12): `test_calibration` and `test_mag_cal` pass, full
`ctest` 91/91, `FC_C6_GY87` and `FC_S3_GY87` builds exit 0. See
`docs/fc/evidence/integration/calibration-airspeed-parity-2026-11-10.md` for
the earlier calibration evidence. The 2026-11-11 bench observations were
produced by the pre-v31 Q15/scale path and are invalid for v31; see
`docs/fc/evidence/C4/mag-bench-2026-11-11.md`.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether soft-iron fit is required | not in iNav `CALIBRATE_MAG`; this flow solves raw zero and per-axis gain only |
| 2 | Calibration window | fixed 30 s iNav default; no parameter |
