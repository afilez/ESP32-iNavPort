# C3 — Calibration

Status: implemented, host-tested; physical six-face run pending
Layer: L3
Milestone: V3
Depends on: S4, C1

## 1. Purpose

Store a gyro bias and accelerometer trim, apply the stored result at boot,
run the iNav boot gyro window, and calibrate the accelerometer on six faces.
Explicit `calib gyro` / MSP calibration remains available; no background bias
tracking runs while disarmed.

## 2. Responsibilities

- L1: apply the stored result at boot, then run the iNav `init_gyro_cal` boot window unless disabled.
- L2: explicit `calib gyro` / MSP calibration remains available; no runtime bias tracking.
- L3: six-face accelerometer offset and scale (iNav 500 ms per-face windows).
- State machine: start, per-face progress, abort, result.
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
    int16_t magZero[3];   /* raw counts, C4-owned */
    int16_t magGain[3];   /* raw counts, 1024 unity */
    uint8_t validMask;
} calibResult_t;

typedef struct {
    q15_t offset[3];
    q15_t scale[3];
} calibAccelCalibration_t;

typedef struct {
    int16_t zero[3];
    int16_t gain[3];
} calibMagCalibration_t;

bool calibInit(void);
bool calibStart(calibState_t kind);
void calibAbort(void);
void calibProcess(const imuSample_t *imu, const magRawSample_t *mag);
calibState_t calibGetState(void);
uint8_t calibGetProgress(void);
const calibResult_t *calibGetResult(void);
void attitudeApplyCalibration(const calibResult_t *r);
```

### 3.1 Numeric ranges

`GYRO_FS_DPS = 2000` and `ACCEL_FS_G = 16` are the configured full scales
(`S1`); `q15_t` is `int16` in [-1, 1), 1 LSB = 2^-15 of full scale.
Magnetometer calibration is C4-owned and uses raw chip counts, not q15 gauss:
`magZero[3]` is `int16` raw counts and `magGain[3]` is raw counts with 1024
unity (range 1..32767).

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `gyroBias[3]` | `q15_t`, dps | -5.0 | +5.0 | 2000 / 32768 = 0.061 dps | clamped to +-5 dps before the store, far below the Q15 type bound of +-2000 dps |
| `accelOffset[3]` | `q15_t`, g | -1.0000 | +1.0000 | 16 / 32768 = 4.88e-4 g | each face mean is within +-1 g, so the pair mean bounds the offset; the type bound is +-16 g |
| `accelScale[3]` | `q15_t`, ratio | -1.0 | +0.99997 | 2^-15 = 3.05e-5 | saturates at 32767, so unity scale stores as 0.99997 |
| `magZero[3]` | `int16_t`, raw counts | -32768 | 32767 | 1 count | C4 owns the value; saturated from the raw solve |
| `magGain[3]` | `int16_t`, raw counts | 1 | 32767 | 1 | C4 owns the value; 1024 unity; `gain <= 0` rejected |
| Gyro start, per-axis rate | `q15_t`, dps | 0 | 2 | 0.061 dps | gyro-only gate; at or above 2 dps `calibStart(CALIB_GYRO)` refuses |
| Gyro start, accel magnitude | `q15_t`, g | 0.9 | 1.1 | 4.88e-4 g | gyro-only stationary band; outside it the gyro start refuses |
| Gyro samples | `uint16_t`, samples | 200 | 200 | 1 sample | `CALIB_GYRO_SAMPLES`; extra samples are not accumulated |
| Gyro timeout | `uint32_t`, ms | 60000 | 60000 | 1 ms | `CALIB_TIMEOUT_MS` aborts gyro only; elapsed time is a `uint32_t` ms difference |
| Accelerometer face window | `uint32_t`, ms | 500 | 500 | 1 ms | fixed iNav `CALIBRATING_ACC_TIME_MS` (`sensors/sensors.h:45`); one window per face |
| Accelerometer face acceptance | `float`, g | 0 | 102.4 | 4.88e-4 g | standard deviation above 5% of 1 g fails the face; `allowFailure=true` |
| Accelerometer start motion gate | — | — | — | — | none; face detection is the only start condition |

## 4. Behaviour

- `fcMain()` calls `calibStartBootGyro()` after `calibInit()` when
  `init_gyro_cal` is on. The window follows iNav `gyroStartCalibration()`
  (`fc_init.c:1277`), `CALIBRATING_GYRO_TIME_MS` 2000 ms and the 32 LSB
  variance threshold. `calib gyro` remains an explicit operation.
- The explicit `calibStart(CALIB_GYRO)` refuses while the board moves: each gyro axis < 2 dps
  and `|accel|` within 0.9..1.1 g. The accelerometer run has **no motion gate**;
  face detection is the only start condition.
- The accelerometer flow follows iNav `accStartCalibration()`
  (`src/main/sensors/acceleration.c:358-512`). Face detection is
  `getPrimaryAxisIndex()` with the `/1.5` tolerance; the faces are +Z, -Z, +X,
  -X, +Y, -Y.
- Each face is a 500 ms `zeroCalibrationStartV()` window with a 5% of 1 g
  standard-deviation limit and `allowFailure=true`
  (`src/main/sensors/sensors.h:45`, `acceleration.c:392`).
- A +Z start is a **top-up**: it clears every collected face and the calibrated
  state and restarts the 500 ms window. A repeated start while the run is
  active is accepted.
- Offset and scale are solved with iNav's Gauss LR
  (`src/main/common/calibration.c:25-110`, `src/main/common/maths.c:392-535`)
  from the six face means; the q15 gain saturates at unity.
- Results are committed to the result and C1 only after every axis validates,
  then persisted through the existing C1/C2 save path.
- The stored trim is the calibration state.  A neutral group (all offsets 0,
  all scales at `CALIB_ACCEL_SCALE_UNITY`) is reported as *not calibrated*,
  the same rule as iNav `accSetCalibrationValues()` (`acceleration.c:652-661`);
  no separate persisted flag exists.
- The iNav completion beep is omitted because this project has no beeper
  subsystem (the same omission as battery beeps).
- `calibProcess` runs in the `control` slot (configured `looptime`, default 200 Hz), not in the 250 Hz `imu` slot.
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

`MSP_ACC_CALIBRATION` (0x00CD) refuses while armed and does not gate on payload
length, matching iNav. `MSP_STATUS_EX` (0x0096) byte 15 carries the same face
mask as `MSP_CALIBRATION_DATA` byte 0. `MSP_SET_CALIBRATION_DATA` (0x000F) is
unchanged; its documented edge differences (stricter range checks, no
mag/opflow tail storage) remain.

## 5. Error handling

- Motion detected: start refused, CLI prints the reason.
- Insufficient samples: abort, previous result kept.
- Invalid result written: rejected on load, warning logged.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | gyro: 200 samples x 3 axes x 2 B < 2 KB; accelerometer: per-face mean/stddev accumulator and the Gauss LR state only, no sample buffer |
| Flash | < 6 KB |
| CPU | housekeeping only; no new periodic task |

## 7. Tests

- `test_calibration` (29/29): synthetic six-face data with known bias and
  scale; `getPrimaryAxisIndex()` face detection and the +Z top-up reset; no
  accelerometer motion gate; 500 ms / 5% of 1 g per-face windows; the Gauss LR
  solve; the per-face iNav bitMap `{0,1,3,5,2,4}`; the neutral rule; the MSP
  mapping and persistence.
- `test_msp_fc` (272/272): `MSP_ACC_CALIBRATION` armed guard and
  payload-length tolerance; `MSP_STATUS_EX` byte 15; `MSP_CALIBRATION_DATA`
  mapping.
- Full host suite: `ctest` 89/89.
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
- Failure: the 60 s gyro window expires; abort with `CALIB_ERROR` and the
  previous `validMask` retained.
- Failure: a stored result with `gyroBias` outside +-5 dps is rejected on load
  and the warning counter increments.
- Physical six-face run: **pending**; no hardware was used for this record.

## 8. Acceptance evidence

Host evidence (2026-11-10): `test_calibration` 29/29, `test_msp_fc` 272/272,
full `ctest` 89/89; `FC_C6_GY87` build 599072 B (`0x92420`) and `FC_S3_GY87`
build 576464 B (`0x8cbd0`), both exit 0. See
`docs/fc/evidence/integration/calibration-airspeed-parity-2026-11-10.md`.
Board `MSP_CALIBRATION_DATA` capture (2026-11-09): neutral defaults -> flags
`00`; non-neutral write (offset X 100) -> `3f`, `64 00`; neutral write -> `00`.
A physical six-face run, the Configurator GUI flow and all runtime behaviour
are still pending; nothing was flashed.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Accelerometer face window | 500 ms (iNav `CALIBRATING_ACC_TIME_MS`) |
| 2 | Gyro stationary thresholds | 2 dps, 0.9-1.1 g |
| 3 | Accelerometer face acceptance | 5% of 1 g standard deviation (iNav), no separate residual bound |
| 4 | Accelerometer start motion gate | none (iNav `accStartCalibration()`) |
