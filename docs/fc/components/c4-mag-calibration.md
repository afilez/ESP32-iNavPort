# C4 — Magnetometer Calibration

Status: draft
Layer: L3
Milestone: V3
Depends on: S3, C1

## 1. Purpose

Remove hard-iron offset (and optionally soft-iron distortion) from the
magnetometer so heading is usable when the device is present.

## 2. Responsibilities

- Collect samples over a rotation (sphere coverage check).
- Fit a sphere for the offset.
- Optionally fit a 3x3 soft-iron matrix.
- Report the residual field magnitude.
- Store offsets and matrix through C1/C2.

## 3. Interface

`main/calibration/mag_calib.h`:

```c
typedef struct {
    q15_t offset[3];
    q15_t matrix[9];
    q15_t fieldMagnitude;
    bool  valid;
} magCalib_t;

bool magCalibInit(void);
void magCalibStart(void);
void magCalibSample(const magSample_t *s);
bool magCalibFinish(magCalib_t *out);
void magCalibAbort(void);
void magCalibApply(const magCalib_t *c, magSample_t *inout);
```

### 3.1 Numeric ranges

`q15_t` is `int16` in [-1, 1); magnetometer values use the configured
QMC5883L range of +-2 gauss (`S3`), so 1 LSB = 2 / 32768 gauss.

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `offset[3]` | `q15_t`, gauss | -2.00000 | +1.99994 | 2 / 32768 = 6.1e-5 Ga | clips at the +-2 gauss configured range |
| `matrix[9]` | `q15_t`, ratio | -1.0 | +0.99997 | 2^-15 = 3.05e-5 | saturates at the Q15 limits; an identity diagonal stores as 0.99997 |
| `fieldMagnitude` | `q15_t`, gauss | 0 | +1.99994 | 6.1e-5 Ga | a magnitude is non-negative; it saturates at the Q15 maximum |
| `valid` | `bool` | 0 | 1 | — | only 0 and 1 are assigned |
| Samples per fit | `uint16_t`, samples | 300 | 300 | 1 sample | the buffer holds 300; samples beyond 300 are discarded |
| Post-fit magnitude spread | `q15_t`, ratio | 0 | 0.10 | 3.05e-5 | fixed 10% threshold; above it `valid` is false |
| Sphere residual trigger | `q15_t`, ratio | 0 | 0.10 | 3.05e-5 | fixed 10% threshold; above it the ellipsoid fit is enabled |

## 4. Behaviour

- Minimum 300 samples covering all octants; reject if coverage is poor.
- Sphere fit: least squares for the centre; scale is the mean radius.
- Matrix starts as identity; a full ellipsoid fit is optional and only
  enabled if the sphere residual exceeds 10%.
- `valid` requires the post-fit magnitude spread within 10%.
- Applied before the attitude filter uses the sample.

## 5. Error handling

- Poor coverage: `magCalibFinish` returns `false`.
- Disturbed field (large residual): invalid, yaw stays gyro-only.
- No magnetometer: start returns `false`; no error storm.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 300 samples x 3 x 2 B < 2 KB |
| Flash | < 4 KB |
| CPU | < 2% at 10 Hz |

## 7. Tests

- `test_mag_calib`: synthetic sphere with known offset recovers within 5%.
- Ellipsoid with scale 0.8/1.2/1.0; matrix recovers within 10%.
- Poor coverage rejected.
- Apply: a rotated sample maps to the expected corrected vector.
- Failure: 299 samples, or all samples confined to one octant, make
  `magCalibFinish` return `false` with `out->valid` false and `out` untouched.
- Failure: residual above the 10% spread threshold yields `valid == false`,
  so the caller keeps yaw gyro-only.

## 8. Acceptance evidence

Test output and a bench capture of field magnitude before/after.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether soft-iron fit is required | no; sphere first |
| 2 | Sample count | 300 |
