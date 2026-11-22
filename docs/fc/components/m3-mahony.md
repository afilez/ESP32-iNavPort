# M3 — Mahony Complementary Filter

Status: implemented; current contract
Layer: L2
Milestone: V1
Depends on: F1, M2

## 1. Purpose

Correct roll and pitch drift using the accelerometer and yaw drift using an
optional body-frame magnetometer, while integrating gyro rates. The magnetic
step is iNav's `imuMahonyAHRSupdate()` structure: the field sample is a
continuous correction, never a direct heading rewrite.

## 2. Responsibilities

- Low-pass the normalized accelerometer input.
- Compute the accelerometer correction from the predicted gravity direction.
- Optionally rotate the body magnetometer sample into the earth frame, remove
  the vertical component, and compute the yaw error against magnetic north.
- Apply proportional and integral terms to the gyro rates.
- Skip correction when the accelerometer is not trustworthy.
- Clamp both integral biases.

## 3. Interface

`main/attitude/mahony.h`:

```c
typedef struct {
    q16_t kp;             /* Q16.16 */
    q16_t ki;             /* Q16.16 */
    q15_t accelLpf;       /* Q15 alpha, 0..32767 */
    q16_t integral[3];    /* accel bias, dps Q16.16 */
    q16_t magIntegral[3]; /* mag drift, dps Q16.16 */
    q15_t accelFilt[3];   /* normalized g, Q15 */
} mahonyState_t;

void mahonyInit(mahonyState_t *s, q16_t kp, q16_t ki, q15_t accelLpf);
void mahonyUpdate(mahonyState_t *s, const q15_t gyro[3],
                  const q15_t accel[3], uint32_t dtUs, quat_t *q);
void mahonyUpdateWithMag(mahonyState_t *s, const q15_t gyro[3],
                         const q15_t accel[3], const int32_t mag[3],
                         uint32_t dtUs, quat_t *q);
void mahonyReset(mahonyState_t *s);
```

`mahonyUpdate()` is the no-magnetometer path. `mahonyUpdateWithMag()` accepts
the normalized body-frame sample from `sensorBusGetMagNormalized()` (`x`
forward, `y` left, `z` up), i.e. `(raw-zero)*1024/gain` in int32. `NULL`, an
all-zero vector, or a vector with no horizontal earth-frame component performs
no magnetic correction. `sensorBusGetMag()` was deleted; callers choose the
physical or normalized accessor explicitly.

### 3.1 Numeric ranges

| Parameter | Type | Range | Meaning |
|---|---|---|---|
| `gyro[i]` | `q15_t` | [-1, 1) | `dps / GYRO_FS_DPS` |
| `accel[i]` | `q15_t` | [-1, 1) | `g / ACCEL_FS_G` |
| `mag[i]` | `int32_t` | full int32 | normalized body field, `(raw-zero)*1024/gain` |
| `dtUs` | `uint32_t` | 1..50000 | 2 ms nominal |
| `integral[i]` | `q16_t` | +-5 dps | accelerometer clamp |
| `magIntegral[i]` | `q16_t` | +-0.4 dps | iNav magnetic anti-windup |
| `kp`, `ki` | `q16_t` | 0 .. 32767 (0.49998 in Q16.16) | defaults 13107 (`kp`), 328 (`ki`) |

## 4. Behaviour

- Low-pass the accelerometer with `q15Lpf` at `accelLpf`.
- `|accel|^2` is compared with the band 0.25..2.25 g^2 in normalized units
  (0.5..1.5 g); outside the band, skip correction for this sample.
- Accelerometer error vector = measured gravity x predicted gravity, body
  frame, computed with `q30MulQ15`.
- Accelerometer integral accumulates `ki * error * dt`, converted with
  `q16MulQ15`, clamped to +-5 dps.
- Magnetometer step (iNav `flight/imu.c:378-399`, `:464-477`):
  1. rotate the body sample into the earth frame with the inverse orientation
     (`quatRotate`);
  2. zero the earth-frame Z component and normalize the horizontal vector;
  3. cross it with the corrected magnetic-north vector `(1,0,0)`
     (`vMag x north`) and rotate the error back into the body frame
     (`quatRotateInverse`);
  4. accumulate `ki_mag * error * dt` and add `kp_mag * error` to the gyro
     rotation, then integrate the quaternion.
- Magnetic gains are iNav 8.0 defaults, compile-time constants, not user
  parameters: `ahrs_dcm_kp_mag = 0.20`, `ahrs_dcm_ki_mag = 0.005`
  (`settings.yaml`), stored as `MAHONY_MAG_KP_Q16 = 376` and
  `MAHONY_MAG_KI_Q16 = 18775` for `GYRO_FS_DPS = 2000`.
- The magnetic integral uses iNav's anti-windup limit
  `2 deg * (dcm_kp_acc + dcm_kp_mag) / 2 = 0.4 deg/s`; the accelerometer
  integral keeps the existing 5 deg/s clamp.
- `magBodyError()` rotates the int32 vector with `quatRotateI32()` (Q30
  matrix, int64 accumulation, int32 output), drops the earth-frame Z component
  and normalizes the horizontal direction in int64; there is no per-axis int16
  clamp. The resulting q15 error is rotated back with `quatRotateInverse()`.
- Correction is applied continuously; yaw is never snapped to a measured
  heading.
- Gains are iNav's accelerometer AHRS gains: `ahrs_dcm_kp` 2000 and
  `ahrs_dcm_ki` 50 (`src/main/fc/settings.yaml:1488-1497`), divided by 10000 at
  configure time → 0.20 and 0.005 (`src/main/flight/imu.c:163-164`). In Q16.16
  the project defaults are `ATTITUDE_KP_DEFAULT = 13107` and
  `ATTITUDE_KI_DEFAULT = 328` (`main/attitude/attitude.c:28-29`), overridable
  by the `att_kp` / `att_ki` parameters. The Q16.16 field tops out just below
  0.5, while iNav's setting allows `UINT16_MAX` raw (6.5535); the factory value
  is far inside the representable range.

References: `src/main/fc/settings.yaml:1488-1497`,
`src/main/flight/imu.c:163-164`, `:123-124`.

### 4.1 Magnetic declination

The filter keeps iNav's corrected magnetic north reference in Q15. `attitudeInit()`
and the attitude parameter-change reload read `mag_declination` (centi-degrees,
positive east) and call `mahonySetMagDeclination()`. iNav computes
`declinationRad = -DEGREES_TO_RADIANS(deg + min/60)` and builds
`(cos(declinationRad), sin(declinationRad), 0)`; the project uses `radSinCos()`
with integer centi-degree conversion, no floating point. The zero-declination
reference remains exactly `(32767, 0)` and preserves the old `-unit.y` error.
Startup attitude is identity: `attitudeInit()` calls `quatIdentity(&s_q)` and
does not derive roll/pitch from the first accelerometer sample. The first
non-zero accel sample only opens the validity gate and runs the normal Mahony
update; yaw is also not seeded from the first magnetometer sample. Mahony
converges from identity, matching iNav.

## 5. Error handling

- Zero or invalid `dtUs`: no update.
- Zero-length accel vector: accelerometer correction skipped; gyro still
  integrates.
- Zero or vertical-only magnetometer vector: magnetic correction skipped;
  attitude output is never blocked.
- Saturated accel is rejected by the band check.
- A NaN is impossible: all inputs are integers.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | ~200 per update with magnetometer |
| RAM | 36 B state |

## 7. Tests

- `test_mahony`: static convergence from a 20 deg initial error, < 2 deg in
  2 s.
- Bias rejection: 2 dps gyro bias, residual tilt < 0.5 deg after 10 s.
- Band check: 2 g manoeuvre does not corrupt the estimate.
- Zero dt and zero accel paths.
- Magnetometer: north at level holds yaw, body `+y`/`-y` converge to compass
  90/270, a small yaw gyro bias is cancelled, and NULL/all-zero samples are
  bit-identical to the no-mag path.
- `test_quat`: `quatRotateInverse()` round-trips `quatRotate()`.
- `test_attitude`: a QMC sample injected through the sensor bus converges yaw
  inside `attitudeUpdate()`; HIL truth ignores a present magnetometer.
- SIL: replay recorded data, compare with T4.

## 8. Acceptance evidence

Test output, convergence plots, and SIL peak/RMS error.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Gain schedule for high rates | fixed gains in V1 |
| 2 | Accel LPF cut-off | code default `ATTITUDE_ACCEL_LPF_DEFAULT 7282` (`main/attitude/attitude.c:31`); whether 7282 still equals a 20 Hz cut-off at the current 250 Hz rate is unverified (open check) |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| 1 | init, reset, update, band check, integral clamp | `fixed.h`, `attitude_math.h`, `quat.h` | `test_mahony` | 220 |
