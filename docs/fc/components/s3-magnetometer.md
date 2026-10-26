# S3 — Magnetometer Driver (QMC5883L / HMC5883L)

Status: implemented (host tests); HIL pending
Layer: L2
Milestone: V0
Depends on: H1

## 1. Purpose

Detect and read the magnetometer on the GY-87 board. The board may carry
either a QMC5883L or an HMC5883L; both are supported behind one interface.

## 2. Responsibilities

- Probe QMC5883L at 0x0D by ACK (no usable ID register).
- Probe HMC5883L at 0x1E, `ID_A` (0x0A) == 0x48.
- Configure continuous measurement.
- Burst-read 6 bytes and convert to Q15 body-frame values.
- Report which device is present.

## 3. Interface

`main/sensors/mag.h` (shared):

```c
typedef struct {
    int16_t mx, my, mz;   /* Q15, normalized */
    uint32_t timestampMs;
} magSample_t;

typedef enum {
    MAG_NONE = 0,
    MAG_QMC5883L,
    MAG_HMC5883L
} magType_t;

bool magInit(void);
magType_t magGetType(void);
bool magRead(magSample_t *out);
uint32_t magErrorCount(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `mx`, `my`, `mz` (QMC5883L) | `int16` Q15 ratio | -1.00000 | +0.99997 | 1 / 32768 | Saturates at the `int16` limit; full scale is +-2 gauss |
| `mx`, `my`, `mz` (HMC5883L) | `int16` Q15 ratio | -1.00000 | +0.99997 | 1 / 32768 | Saturates at the `int16` limit; full scale is +-1.3 gauss |
| `timestampMs` | `uint32`, ms | 0 | 4294967295 | 1 ms | Wraps at 2^32 ms (~49.7 days); age arithmetic must be modular |

## 4. Behaviour

- Probe order: QMC5883L first (0x0D), then HMC5883L (0x1E).
- QMC5883L: set OSR/range/ODR in `CTRL1`, continuous mode in `CTRL2`.
- HMC5883L: config A/B and mode registers for continuous measurement.
- Output is normalized to Q15 using the configured range; no hard-iron
  correction here (C4 owns calibration).
- Axis mapping matches `02-coordinate-and-units.md`.

## 5. Error handling

- No device: `magInit` returns `false`, `magGetType` returns `MAG_NONE`.
- Read timeout: `false`, error counter, previous sample kept.
- The FC continues without a magnetometer; yaw stays gyro-only.

## 6. Resource budget

| Item | Value |
|---|---|
| I2C time | 6 B ~0.20 ms |
| RAM | < 32 B |
| CPU | < 0.5% at 50 Hz |

## 7. Tests

- `test_mag`: mock ACK maps for 0x0D, 0x1E and neither.
- Burst decode for both register layouts.
- Failure: NACK returns `false` and does not change the type.
- Failing input: NACK at 0x0D while 0x1E ACKs selects `MAG_HMC5883L`; the failed probe does not abort init.
- Failing input: NACK at both 0x0D and 0x1E leaves `magInit` false, `magGetType` at `MAG_NONE`, and `magRead` false.
- Failing input: a short burst (5 of 6 bytes) returns `false`, keeps the previous sample, and leaves the detected type unchanged.

## 8. Acceptance evidence

Test output plus `sensors` showing the detected type and changing values when
the board is rotated.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Actual device on the purchased module | probe both |
| 2 | Range setting | +-2 gauss for QMC, +-1.3 gauss for HMC |
