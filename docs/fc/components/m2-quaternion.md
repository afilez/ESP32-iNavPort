# M2 — Quaternion

Status: implemented; current contract
Layer: L2
Milestone: V1
Depends on: F1

## 1. Purpose

Represent attitude as a Q30 unit quaternion and integrate body rates into it.

## 2. Responsibilities

- Identity, normalise, rotate a body vector to the earth frame.
- Integrate gyro rates with a first-order update.
- Convert to Euler angles for MSP and control.

## 3. Interface

`main/attitude/quat.h`:

```c
typedef struct {
    q30_t w, x, y, z;
} quat_t;

void quatIdentity(quat_t *q);
void quatNormalize(quat_t *q);
void quatRotate(const quat_t *q, const q15_t v[3], q15_t out[3]);
void quatIntegrate(const quat_t *q, const q15_t gyroDps[3], uint32_t dtUs,
                   quat_t *out);
void quatToEuler(const quat_t *q, int32_t *rollCdeg, int32_t *pitchCdeg,
                 int32_t *yawCdeg);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `q->w`, `q->x`, `q->y`, `q->z` | `q30_t` | -2147483648 | 2147483647 | 2^-30 (~9.3e-10) | saturates in `q30Mul`/`q30MulQ16`; the Q30 value range is [-2, 2), i.e. -2.0 to 2.0 - 2^-30 |
| `norm2 = w^2 + x^2 + y^2 + z^2` | `int64_t` (Q60) | 0 | 4611686018427387903 (2^62 - 1) | 2^-60 | `q30SqrtFromSq` saturates above 2^62; `norm2 == 0` yields identity |
| `norm = sqrt(norm2)` | `q30_t` | 0 | 2147483647 | 2^-30 | saturates at 2.0; a unit quaternion has `norm = 2^30` (1.0) |
| `v[i]` in, `out[i]` out (`quatRotate`) | `q15_t` | -32768 | 32767 | 2^-15 | saturates in the F1 multiply chain; the Q15 value range is [-1, 1) |
| `gyroDps[i]` | `q15_t` | -32768 | 32767 | 2^-15 | saturates at the S1/S4 boundary; the Q15 value range is [-1, 1) |
| `dtUs` | `uint32_t` | 1 | 10000 | 1 us | clamped to 1..10000; 0 and values above 10000 are ignored |
| `out->w..z` (`quatIntegrate`) | `q30_t` | -2147483648 | 2147483647 | 2^-30 | saturates; the result range is [-2, 2) and is renormalised on the next call |
| `rollCdeg` | `int32_t` | -18000 | 18000 | 0.01 deg | wrapped to [-18000, 18000) by `cdegWrap180` |
| `pitchCdeg` | `int32_t` | -8999 | 8999 | 0.01 deg | clamped at +-8999 to avoid the gimbal-lock singularity |
| `yawCdeg` | `int32_t` | 0 | 35999 | 0.01 deg | wrapped to [0, 35999] by `cdegWrap360` |

## 4. Behaviour

- `quatNormalize` uses an integer inverse square root and one Newton step.
- `quatIntegrate` uses F1 radian helpers for the deg/s to rad/s boundary and
  `q30MulQ16` for `dq = 0.5 * q * omega * dt`; it defines no local constant.
- `dtUs` is clamped to 1..10000 us; a zero or absurd delta is ignored.
- `quatToEuler` returns roll in -180..+180, pitch in -90..+90, yaw in 0..359.99
  degrees, in centidegrees.
- Gimbal-lock singularity: pitch is clamped to +-89.99 deg.

## 5. Error handling

Normalise of a zero quaternion returns identity. No function allocates or
returns an error code.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | integrate ~40, normalise ~50 |
| RAM | 16 B per quaternion |

## 7. Tests

- `test_quat`: identity, 90 deg rotations about each axis, composition,
  normalise drift over 10^6 steps.
- Golden vectors from `02-coordinate-and-units.md` §9.
- Integration: 90 dps for 1 s about x yields roll +90 +-0.5 deg.
- Failure paths: `dtUs = 0` and `dtUs = 10001` leave `out` equal to `q` and
  integrate nothing, while `dtUs = 1` and `dtUs = 10000` integrate normally;
  `quatNormalize` on an all-zero quaternion returns identity; `quatToEuler` at
  pitch +-90 deg returns +-8999 centidegrees instead of overflowing; an input
  driven to `INT32_MIN` saturates and never wraps sign.

## 8. Acceptance evidence

Test output and a drift trace (norm error < 1e-3 after 10^6 steps).

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to renormalise every sample or every N | every sample; cost is acceptable |
