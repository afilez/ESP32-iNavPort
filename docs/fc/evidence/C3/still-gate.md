# C3 / stationary gate and gyro bias

## Problem

`calibStart()` and `processGyro()` used a per-sample gate of
`GYRO_STILL_LIMIT_Q15 = 33` (about 2 dps). The fitted IMU reports a measured
bias of about **-3.5 dps on X (about -57 LSB)** at rest. That bias is well
inside the documented calibration clamp of +-5 dps (`CALIB_GYRO_BIAS_LIMIT_Q15`
= 81, i.e. floor(5 * 32768 / 2000)), so it is exactly what `calib gyro` is
supposed to remove. Instead every sample was rejected as motion, `calibStart`
returned `motion detected`, and the bias could never be measured or removed.

## Decision

The gate now evaluates the mean of an 8-sample gyro window
(`GYRO_STILL_WINDOW = 8`) per axis instead of a single sample:

| Threshold | Value | Meaning |
|---|---|---|
| `GYRO_MOTION_LIMIT_Q15` | 82 | 5 dps, the documented calibration clamp (+1 LSB over the 81 q15 floor) |
| `GYRO_STILL_LIMIT_Q15` | 33 | 2 dps, used only until the window has 8 samples |

Rationale:

- A rotation the calibration can remove (bias at or below 5 dps) must not be
  classified as motion. The mean threshold is the calibration clamp, so the
  gate and the clamp cannot deadlock.
- The 8-sample mean averages zero-mean noise to roughly 1/sqrt(8) of its
  per-sample amplitude, so a 3.5 dps bias with 1 dps noise reads about 57 LSB
  and passes, while a sustained 8 dps rotation reads about 131 LSB and fails.
- Until the window fills (boot, immediately after `calibInit()`), the old
  conservative 2 dps limit applies. In normal operation the window is full
  long before an operator can issue `calib gyro`; the fallback only keeps the
  gate defined for the first samples.
- Accelerometer magnitude bounds (`0.9..1.1 g`) are unchanged.

## Tests

`test/spec/test_calibration.c`:

- `test_gyro_bias_above_legacy_limit_is_accepted`: 3.5 dps (57 LSB) with
  alternating 1 dps (16 LSB) noise completes `CALIB_DONE` and stores a bias
  within 2 LSB of 57.
- `test_sustained_rotation_is_rejected`: 8 dps (131 LSB) over a full window is
  refused with `motion detected`.
- `test_start_refused_when_moving` still passes: a single 41 LSB sample after
  `calibInit()` is rejected by the pre-window 2 dps fallback.

Host result (2026-10-23):

```
test_calibration -> 12 Tests 0 Failures 0 Ignored

ctest: 100% tests passed, 0 tests failed out of 51
```

No IDF build was run in this work copy. Hardware verification of `calib gyro`
with the fitted IMU remains pending.
