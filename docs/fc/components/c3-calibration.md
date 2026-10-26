# C3 — Calibration

Status: draft
Layer: L3
Milestone: V3
Depends on: S4, C1

## 1. Purpose

Estimate gyro bias at boot, track it while disarmed, and calibrate the
accelerometer on six faces.

## 2. Responsibilities

- L1: stationary gyro bias at boot.
- L2: runtime bias tracking while disarmed.
- L3: six-face accelerometer offset and scale.
- State machine: start, progress, abort, timeout, result.
- Persist results through C1/C2.

## 3. Interface

`main/calibration/calib.h`:

```c
typedef enum {
    CALIB_IDLE, CALIB_GYRO, CALIB_ACCEL, CALIB_MAG, CALIB_DONE, CALIB_ERROR
} calibState_t;

typedef struct {
    q15_t gyroBias[3];
    q15_t accelOffset[3];
    q15_t accelScale[3];
    q15_t magOffset[3];
    q15_t magMatrix[9];
    uint8_t validMask;
} calibResult_t;

bool calibInit(void);
bool calibStart(calibState_t kind);
void calibAbort(void);
void calibProcess(const imuSample_t *imu, const magSample_t *mag);
calibState_t calibGetState(void);
uint8_t calibGetProgress(void);
const calibResult_t *calibGetResult(void);
void attitudeApplyCalibration(const calibResult_t *r);
```

### 3.1 Numeric ranges

`GYRO_FS_DPS = 2000` and `ACCEL_FS_G = 16` are the configured full scales
(`S1`); `q15_t` is `int16` in [-1, 1), 1 LSB = 2^-15 of full scale.
Magnetometer values use the configured QMC5883L range of +-2 gauss (`S3`).

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `gyroBias[3]` | `q15_t`, dps | -5.0 | +5.0 | 2000 / 32768 = 0.061 dps | clamped to +-5 dps before the store, far below the Q15 type bound of +-2000 dps |
| `accelOffset[3]` | `q15_t`, g | -1.0000 | +1.0000 | 16 / 32768 = 4.88e-4 g | each face mean is within +-1 g, so the pair mean bounds the offset; the type bound is +-16 g |
| `accelScale[3]` | `q15_t`, ratio | -1.0 | +0.99997 | 2^-15 = 3.05e-5 | saturates at 32767, so unity scale stores as 0.99997 |
| `magOffset[3]` | `q15_t`, gauss | -2.00000 | +1.99994 | 2 / 32768 = 6.1e-5 Ga | clips at the +-2 gauss configured range; C4 owns the value |
| `magMatrix[9]` | `q15_t`, ratio | -1.0 | +0.99997 | 2^-15 = 3.05e-5 | saturates at the Q15 limits |
| Start acceptance, gyro per axis | `q15_t`, dps | 0 | 2 | 0.061 dps | at or above 2 dps `calibStart` refuses; the bound is a fixed threshold |
| Start motion band, accel magnitude | `q15_t`, g | 0.9 | 1.1 | 4.88e-4 g | fixed acceptance band; outside it `calibStart` refuses |
| Samples per face | `uint16_t`, samples | 200 | 200 | 1 sample | the counter stops at 200; extra samples are not accumulated |
| Six-face residual per axis | `q15_t`, g | TBD | TBD | 4.88e-4 g | diagnostic only; gates acceptance, never saturates |
| Calibration window | `uint32_t`, ms | 60000 | 60000 | 1 ms | fixed 60 s; elapsed time is a `uint32` ms difference and cannot overflow inside one run |

## 4. Behaviour

- `calibStart` refuses while the board moves: each gyro axis < 2 dps and
  `|accel|` within 0.9..1.1 g.
- Six faces: +Z up, +Z down, +Y up, +Y down, +X up, +X down; 200 samples per
  face at 10 Hz.
- Offset and scale are solved per axis from the two opposing means.
- Results are written to the parameter group only on `CALIB_DONE`.
- A 60 s timeout aborts and keeps the previous valid result.
- `calibProcess` runs in housekeeping, never in the 500 Hz callback.

## 5. Error handling

- Motion detected: start refused, CLI prints the reason.
- Insufficient samples: abort, previous result kept.
- Invalid result written: rejected on load, warning logged.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 200 samples x 3 axes x 2 B < 2 KB |
| Flash | < 6 KB |
| CPU | < 5% at 10 Hz |

## 7. Tests

- `test_calib`: synthetic six-face data with known bias and scale.
- Refusal when moving; timeout; abort.
- Persistence: result survives a simulated power cycle.
- Failure: `calibStart(CALIB_GYRO)` with one axis at 2.5 dps returns `false`,
  the state stays `CALIB_IDLE` and the previous result is unchanged.
- Failure: fewer than 200 samples on one face aborts with `CALIB_ERROR` and
  `calibGetResult()` still returns the previous valid result.
- Failure: the 60 s window expires mid-sequence; abort with `CALIB_ERROR` and
  the previous `validMask` retained.
- Failure: a stored result with `gyroBias` outside +-5 dps is rejected on load
  and the warning counter increments.

## 8. Acceptance evidence

Test output, bench residuals, and a power-cycle capture.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Sample count per face | 200 |
| 2 | Stationary thresholds | 2 dps, 0.9-1.1 g |
| 3 | Acceptance bound for the six-face residual per axis (g), currently `TBD` | TBD |
