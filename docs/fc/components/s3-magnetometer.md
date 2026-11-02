# S3 — Magnetometer Driver (QMC5883L / HMC5883L / AK8963)

Status: implemented (host tests); HIL pending
Layer: L2
Milestone: V0
Depends on: H1

## 1. Purpose

Detect and read the magnetometer. The GY-87 board carries a QMC5883L or an
HMC5883L; the GY-91 board carries an MPU-9250 whose die embeds an AK8963
magnetometer. All three are supported behind one interface.

## 2. Responsibilities

- Probe QMC5883L at 0x0D: soft reset (`CTRL2` 0x80), 30 ms, id 0xFF, then
  `CTRL1` must read 0x00 (standby) before the part is claimed
  (`compass_qmc5883l.c:104-137`). Initialization writes 0x0B = 0x01 and
  `CTRL1` = 0x1D (continuous, 200 Hz, OSR512, +-8 G).
- Probe HMC5883L at 0x1E, `ID_A` (0x0A) == 'H' (`compass_hmc5883l.c:214-231`).
  Initialization writes `CONF_A` 0x78 (8 samples, 75 Hz), `CONF_B` 0x20
  (+-1.3 G) and mode 0, with 5/5/100 ms settles.
- Probe AK8963 at 0x0C, `WHO_AM_I` (0x00) == 0x48. The address is only
  reachable after the MPU enables `INT_PIN_CFG.I2C_BYPASS_EN`; the sensor bus
  does that before probing, because the compass driver does not own the MPU
  bus handle.
- Configure continuous measurement (QMC/HMC) or single 16-bit measurement
  (AK8963).
- AK8963 only: read the Fuse ROM sensitivity values (0x10..0x12) once at init
  and apply `(raw * (ASA + 128)) / 256`; read HXL..HZH with ST2 last to release
  the data latch, then re-arm the next conversion.
- Burst-read and convert to Q15 body-frame values.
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

- Probe order: QMC5883L (0x0D), HMC5883L (0x1E), then AK8963 (0x0C). The
  AK8963 is last because it depends on the MPU bypass and must not outrank a
  directly addressed part.
- QMC5883L: 0x0B = 0x01, then OSR/range/ODR/mode in `CTRL1` (0x1D).
- HMC5883L: config A 0x78, config B 0x20, mode 0x00.
- The QMC/HMC drivers are owned by `mag.c`; `hmc5883l.c` and `qmc5883l.c`
  keep the same register semantics for the standalone API.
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
- `test_sensor_bus`: the QMC init sequence (reset 0x80, 0x0B = 0x01,
  `CTRL1` = 0x1D) and the HMC sequence (0x78 / 0x20 / 0x00) are asserted from
  the mock event log. AK8963 at 0x0C reads the Fuse ROM block, applies ASA
  0xB0, reads the 7-byte data frame ending at ST2 and re-arms the next
  conversion; the transaction order (bypass write, Fuse ROM read, data burst,
  re-arm) is asserted from the mock log. A missing AK8963 leaves the IMU
  running and the compass absent.
- Burst decode for both register layouts.
- Declared deviations: the read path does not poll the QMC `STATUS` DRDY bit
  and the HMC probe reads once after the bus ACK instead of iNav's 200 x 10 ms
  retry loop; both are host-fixture constraints, not register differences.
- Failure: NACK returns `false` and does not change the type.
- Failing input: NACK at 0x0D while 0x1E ACKs selects `MAG_HMC5883L`; the failed probe does not abort init.
- Failing input: NACK at both 0x0D and 0x1E leaves `magInit` false, `magGetType` at `MAG_NONE`, and `magRead` false.
- Failing input: a short burst (5 of 6 bytes) returns `false`, keeps the previous sample, and leaves the detected type unchanged.
- Failing input: AK8963 `ST2` overflow bit (0x08) rejects the sample.
- Bench status: AK8963 is host-tested only. On the bench 0x0C does not ACK
  because the MPU bypass has never been enabled on this module; the owner also
  states the magnetometer may not be fitted. "Both absent, IMU fine" is a
  normal outcome.

## 8. Acceptance evidence

Test output plus `sensors` showing the detected type and changing values when
the board is rotated.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Actual device on the purchased module | probe all three; bench has no magnetometer |
| 2 | Range setting | +-2 gauss for QMC, +-1.3 gauss for HMC |
