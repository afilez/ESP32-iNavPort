# M3 — Mahony Complementary Filter

Status: draft
Layer: L2
Milestone: V1
Depends on: F1, M2

## 1. Purpose

Correct roll and pitch drift using the accelerometer while integrating gyro
rates. Yaw is free until calibration and magnetometer support exist.

## 2. Responsibilities

- Low-pass the normalized accelerometer input.
- Compute the accelerometer correction from the predicted gravity direction.
- Apply proportional and integral terms to the gyro rates.
- Skip correction when the accelerometer is not trustworthy.
- Clamp the integral bias.

## 3. Interface

`main/attitude/mahony.h`:

```c
typedef struct {
    q16_t kp;             /* Q16.16 */
    q16_t ki;             /* Q16.16 */
    q15_t accelLpf;       /* Q15 alpha, 0..32767 */
    q16_t integral[3];    /* bias, dps Q16.16 */
    q15_t accelFilt[3];   /* normalized g, Q15 */
} mahonyState_t;

void mahonyInit(mahonyState_t *s, q16_t kp, q16_t ki, q15_t accelLpf);
void mahonyUpdate(mahonyState_t *s, const q15_t gyro[3],
                  const q15_t accel[3], uint32_t dtUs, quat_t *q);
void mahonyReset(mahonyState_t *s);
```

### 3.1 Numeric ranges

| Parameter | Type | Range | Meaning |
|---|---|---|---|
| `gyro[i]` | `q15_t` | [-1, 1) | `dps / GYRO_FS_DPS` |
| `accel[i]` | `q15_t` | [-1, 1) | `g / ACCEL_FS_G` |
| `dtUs` | `uint32_t` | 1..10000 | 2 ms nominal |
| `integral[i]` | `q16_t` | +-5 dps | clamped |
| `kp`, `ki` | `q16_t` | 0..1 | defaults 32768, 1311 |

## 4. Behaviour

- Low-pass the accelerometer with `q15Lpf` at `accelLpf`.
- `|accel|^2` is compared with the band 0.25..2.25 g^2 in normalized units
  (0.5..1.5 g); outside the band, skip correction for this sample.
- Error vector = measured gravity x predicted gravity, body frame, computed
  with `q30MulQ15`.
- Integral accumulates `ki * error * dt`, converted with `q16MulQ15`, clamped
  to +-5 dps.
- Correction is applied to roll and pitch only; `gz` integrates freely.
- Gains are Q16.16; `kp = 0.5` (32768), `ki = 0.02` (1311).

## 5. Error handling

- Zero or invalid `dtUs`: no update.
- Zero-length accel vector: correction skipped.
- Saturated accel is rejected by the band check.
- A NaN is impossible: all inputs are integers.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | ~150 per update |
| RAM | 24 B state |

## 7. Tests

- `test_mahony`: static convergence from a 20 deg initial error, < 2 deg in
  2 s.
- Bias rejection: 2 dps gyro bias, residual tilt < 0.5 deg after 10 s.
- Band check: 2 g manoeuvre does not corrupt the estimate.
- Zero dt and zero accel paths.
- SIL: replay recorded data, compare with T4.

## 8. Acceptance evidence

Test output, convergence plots, and SIL peak/RMS error.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Gain schedule for high rates | fixed gains in V1 |
| 2 | Accel LPF cut-off | 20 Hz, alpha 7282 at 500 Hz |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| 1 | init, reset, update, band check, integral clamp | `fixed.h`, `attitude_math.h`, `quat.h` | `test_mahony` | 220 |
