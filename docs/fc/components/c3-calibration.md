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

typedef struct {
    q15_t offset[3];
    q15_t scale[3];
} calibAccelCalibration_t;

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
- The stored trim is the calibration state.  A neutral group (all offsets 0,
  all scales at `CALIB_ACCEL_SCALE_UNITY`) is reported as *not calibrated*,
  the same rule as iNav `accSetCalibrationValues()` (`acceleration.c:652-661`);
  no separate persisted flag exists.
- A 60 s timeout aborts and keeps the previous valid result.
- `calibProcess` runs in housekeeping, never in the 500 Hz callback.
- `calibSetAccelCalibration()` validates both arrays against the C1 ranges
  (offset +-2048, scale 1..32767) before changing anything. On success it sets
  the live `calibResult_t`, keeps `CALIB_VALID_ACCEL` and writes the
  `accel_ofs_*`/`accel_scale_*` parameters through `calibStoreParams()`; it
  never saves. The IMU path (`calibApplyImu(calibGetResult(), ...)`) uses the
  new trim immediately; the attitude service's cached copy is refreshed at the
  next boot or calibration completion.

### 4.1 MSP calibration mapping

`MSP_CALIBRATION_DATA` (14) and `MSP_SET_CALIBRATION_DATA` (15) are handled in
`main/protocol/msp/msp_fc.c` and use `calibGetResult()` /
`calibSetAccelCalibration()`.

| MSP field | Wire type | Project field | Conversion |
|---|---|---|---|
| axis flags (read only) | `uint8` | `calibAccelFaceMask()` | during a run, the completed faces use iNav `accGetCalibrationAxisFlags()` bit order (`acceleration.c:324-339`); `0x3F` only when a non-neutral stored trim is in effect; `0` otherwise |
| accel zero | `int16` | `accelOffset[3]` q15 g | identity: 1 wire LSB is 1/2048 g, the same as the q15 LSB at the +-16 g scale |
| accel gain | `uint16` | `accelScale[3]` q15 ratio | `scale = round(wire * 32767 / 4096)`; inverse `wire = round(scale * 4096 / 32767)` |
| mag zero, mag gain, opflow scale | `uint16` | none | reads zero, writes ignored |

The write requires at least 18 bytes (the six accel fields, no flag byte) and
rejects a zero outside +-2048 or a gain outside 1..4096 before touching the
result; iNav's optional mag/opflow tail is consumed and ignored. Persistence is
the C1/C2 path: the write changes RAM only and `MSP_EEPROM_WRITE` saves it.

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
- Neutral state: factory defaults report axis flags `0` and no
  `CALIB_VALID_ACCEL`; a neutral `MSP_SET_CALIBRATION_DATA` write clears the
  state while still storing the neutral values.
- Face bits: a partial run reports the iNav wire bit for each completed face
  and `0x3F` only after the run completes with a non-neutral trim.
- MSP mapping: an 18-byte `MSP_SET_CALIBRATION_DATA` reaches
  `calibGetResult()` and the C1 parameters, `calibApplyImu()` uses the new
  offset/scale, `MSP_CALIBRATION_DATA` reads the same values back, and the trim
  survives `storageSaveForce()` + `storageLoad()` + `calibInit()`.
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
Board `MSP_CALIBRATION_DATA` capture (2026-11-09): neutral defaults -> flags
`00`; non-neutral write (offset X 100) -> `3f`, `64 00`; neutral write -> `00`.
A physical six-face run is still pending.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Sample count per face | 200 |
| 2 | Stationary thresholds | 2 dps, 0.9-1.1 g |
| 3 | Acceptance bound for the six-face residual per axis (g), currently `TBD` | TBD |
