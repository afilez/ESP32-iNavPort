> Historical record. Superseded; not a current source.

# V3 — Calibration

Status: draft for approval
Parent: `docs/fc_development_scheme.md` §6 V3 (program scheme)
Predecessor: V2 (parameters and persistence)
Successor: V4 (control output)

This is the implementation-level scheme for V3. It fixes the calibration
layers, the result formats, the CLI triggers and the persistence of results.

---

## 1. Goal and runnable increment

At the end of V3:

- gyro bias is estimated at boot while the board is still,
- bias is tracked at runtime while disarmed,
- the accelerometer is calibrated on six faces,
- the magnetometer is calibrated (hard/soft iron) when present,
- all results survive a power cycle and are applied before the attitude task
  starts.

Runnable increment: run `calibrate accel`, turn the board through six faces,
`calibration status` reports residuals, unplug, replug, and attitude is level
without re-running calibration.

---

## 2. Scope boundary

### 2.1 In scope

| Area | Included |
|---|---|
| L1 | boot gyro bias, stationary window |
| L2 | runtime gyro bias tracking while disarmed |
| L3 | six-face accelerometer calibration |
| Magnetometer | hard/soft iron offset when the device is present |
| State machine | start, progress, abort, timeout, result |
| Persistence | results stored as a parameter group |
| CLI | `calibrate <gyro\|accel\|mag>`, `calibration status`, `calibration abort` |

### 2.2 Out of scope

| Excluded | Reason |
|---|---|
| In-flight calibration | cannot separate bias from manoeuvre |
| Temperature compensation | no temperature model in this program |
| Auto-detection of board orientation | six-face is explicit and sufficient |
| Magnetometer heading fusion | V3 stores the fit; V5 uses GNSS course, fusion is optional |

---

## 3. Interface contracts

### 3.1 Calibration service (`main/calibration/calib.h`)

```c
typedef enum {
    CALIB_IDLE,
    CALIB_GYRO,
    CALIB_ACCEL,
    CALIB_MAG,
    CALIB_DONE,
    CALIB_ERROR
} calibState_t;

typedef struct {
    q16_t gyroBias[3];        /* dps Q16.16 */
    q16_t accelOffset[3];     /* g Q16.16 */
    q15_t accelScale[3];      /* Q15, 1.0 = 32768 */
    q16_t magOffset[3];       /* sensor LSB, Q16.16 */
    q15_t magMatrix[9];       /* soft-iron correction, Q15 */
    uint8_t validMask;        /* bit0 gyro, bit1 accel, bit2 mag */
} calibResult_t;

bool calibInit(void);
bool calibStart(calibState_t kind);
void calibAbort(void);
void calibProcess(const imuSample_t *imu, const magSample_t *mag);
calibState_t calibGetState(void);
uint8_t calibGetProgress(void);        /* 0..100 */
const calibResult_t *calibGetResult(void);
```

Rules:

- `calibStart` refuses to start while `|gyro|` or `|accel - 1g|` indicates
  motion; it returns `false` and the CLI prints the reason.
- `calibProcess` is called from the housekeeping task at 10 Hz; it buffers
  samples, it does not block the attitude path.
- The result is written to the parameter group only on `CALIB_DONE`.
- A timeout (60 s) aborts and keeps the previous valid result.

### 3.2 Application of results (`main/attitude/attitude.c`)

```c
void attitudeApplyCalibration(const calibResult_t *r);
```

Rules:

- Called once after `paramLoad` and before the attitude callback starts.
- Gyro bias is subtracted before integration.
- Accelerometer offset and scale are applied before the Mahony correction.
- Magnetometer correction is applied only when `validMask` has bit 2.

### 3.3 Six-face procedure

| Step | Expected axis | Prompt |
|---|---|---|
| 1 | +Z up | `place level, press enter` |
| 2 | +Z down | `flip, press enter` |
| 3 | +Y up | `nose down, press enter` |
| 4 | +Y down | `nose up, press enter` |
| 5 | +X up | `right side up, press enter` |
| 6 | +X down | `left side up, press enter` |

Each step collects 200 samples (~20 s at 10 Hz) and computes the mean. Scale
and offset are solved per axis from the two opposing means.

---

## 4. Work breakdown

| ID | Change | Files | Verification |
|---|---|---|---|
| V3.1 | L1 boot gyro bias | `main/calibration/calib.c/.h`, `main/fc_main.c` | stationary gyro < 0.5 deg/s over 60 s |
| V3.2 | L2 runtime bias tracking | `main/calibration/calib.c`, `main/attitude/attitude.c` | disarmed drift reduced versus V1 |
| V3.3 | Six-face accelerometer | `main/calibration/calib.c`, `main/cli/cli.c`, `test/spec/test_calib.c` | each face residual < 0.05 g |
| V3.4 | Magnetometer fit | `main/calibration/mag_calib.c/.h` | field magnitude within 10% |
| V3.5 | Persist and reload | `main/config/param.c`, `main/calibration/calib.c` | power cycle keeps all results |

Gate for every row: build exit 0, host tests exit 0, and the row's
verification captured.

---

## 5. Resource budget

| Resource | Budget | Basis |
|---|---|---|
| RAM | < 3 KB (sample buffer + result) | 200 samples x 3 axes x 2 bytes |
| Flash | < 10 KB added | math plus prompts |
| CPU during calibration | < 5% at 10 Hz | 10 Hz housekeeping |
| Persistence | one parameter blob | fits the V2 storage format |

The sample buffer is static. Calibration runs only while disarmed and never
allocates.

---

## 6. Failure modes and rollback

| Failure | Behaviour | Rollback |
|---|---|---|
| Board moved during gyro calibration | start refused or result rejected | rerun `calibrate gyro` |
| Six-face step timeout | abort, previous result kept | rerun from step 1 |
| Magnetometer field check fails | result marked invalid; yaw stays gyro-only | disable the mag parameter |
| Stored result corrupt | `calibInit` rejects the blob, attitude uses no calibration | rerun calibration |
| Calibration while armed | refused by the state machine | disarm first |

---

## 7. Open questions

| # | Question | Needed by | Default |
|---|---|---|---|
| 1 | Gyro stationary threshold | V3.1 | each axis < 2 deg/s and |accel| 0.9-1.1 g |
| 2 | Six-face sample count | V3.3 | 200 samples per face |
| 3 | Magnetometer fit algorithm | V3.4 | sphere fit for offset only; matrix left identity until data demands more |

---

## 8. Build cost

| Item | Value |
|---|---|
| Components | C3, C4 (2) |
| Layers | L3 |
| Acceptance items | 5 |
| Code | 500-800 lines including tests |

Cost is counted in components and layers. The six-face procedure is accepted
against synthetic data in L3 before the bench run.
