# S4 — Sensor Bus

Status: draft
Layer: L3
Milestone: V0
Depends on: S1, S2, S3, H3

## 1. Purpose

Own the sensor schedule: read the IMU at 500 Hz, poll the barometer state
machine, sample the magnetometer at 50 Hz, and publish samples plus health
counters.

## 2. Responsibilities

- Initialise S1, S2, S3 in order.
- Provide the 500 Hz entry point used by the attitude callback.
- Poll the barometer without blocking.
- Sample the magnetometer at a lower rate on the same bus.
- Maintain per-device counters: samples, errors, last timestamp.
- Publish the latest samples through getters.

## 3. Interface

`main/sensors/sensor_bus.h`:

```c
typedef struct {
    uint32_t imuSamples;
    uint32_t imuErrors;
    uint32_t baroSamples;
    uint32_t baroErrors;
    uint32_t magSamples;
    uint32_t magErrors;
    bool imuPresent;
    bool baroPresent;
    bool magPresent;
} sensorHealth_t;

bool sensorBusInit(void);
void sensorBusProcess500Hz(void);
void sensorBusProcess10Hz(void);
bool sensorBusGetImu(imuSample_t *out);
bool sensorBusGetBaro(baroSample_t *out);
bool sensorBusGetMagRaw(magRawSample_t *out);
bool sensorBusGetMagPhysical(magSample_t *out);
bool sensorBusGetMagNormalized(magNormalizedSample_t *out);
const sensorHealth_t *sensorBusHealth(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `imuSamples`, `imuErrors`, `baroSamples`, `baroErrors`, `magSamples`, `magErrors` | `uint32_t` | 0 | 4294967295 | 1 sample / 1 error | wraps modulo 2^32; counters are diagnostic and a wrap does not affect scheduling |
| `imuPresent`, `baroPresent`, `magPresent` | `bool` | 0 | 1 | — | never overflows; only 0 or 1 is assigned |
| 500 Hz callback period | `uint32_t` us | 2000 | 2000 | 1 us | fixed; a late callback is counted as a missed deadline by M4, not accumulated here |
| 10 Hz callback period | `uint32_t` us | 100000 | 100000 | 1 us | fixed |
| Magnetometer slot | `uint32_t` us | 20000 | 20000 | 1 us | fixed; 50 Hz, serviced inside the 500 Hz cycle |
| Device retry interval | `uint32_t` ms | 1000 | 1000 | 1 ms | fixed; at most one retry per second per device |
| `imuSample_t.gx..az` | `int16_t` Q15 | -32768 | 32767 | 2^-15 of full scale | saturates in S1; the getter copies the value unchanged; the Q15 value range is [-1, 1) |
| `imuSample_t.tempCentiC` | `int16_t` | -32768 | 32767 | 0.01 C | saturates in S1 |
| `baroSample_t.pressurePa` | `int32_t` | -2147483648 | 2147483647 | 1 Pa | not reachable from the sensor range; the int32 compensation product cannot overflow |
| `baroSample_t.temperatureCentiC` | `int16_t` | -32768 | 32767 | 0.01 C | saturates in S2 |
| `magRawSample_t.mx..mz` | `int16_t` raw counts | -32768 | 32767 | 1 count | post axis map/sign, pre zero/gain/mount |
| `magSample_t.mx..mz` | `int16_t` Q15 physical gauss | -32768 | 32767 | 1 / 32768 G | `q15FromRat(raw-zero, lsb)`, then mount; saturates at INT16 |
| `magNormalizedSample_t.x/y/z` | `int32_t` normalized | -2147483648 | 2147483647 | 1 | `(raw-zero)*1024/gain` int64 truncation, int32 clamp after mount |
| `timestampMs` (all samples) | `uint32_t` | 0 | 4294967295 | 1 ms | wraps; age is computed by subtraction, so a wrap is harmless |

## 4. Behaviour

- `sensorBusProcess500Hz` reads the IMU first, then advances the barometer
  state machine, then samples the magnetometer if its 20 ms slot elapsed.
- The IMU sample is the one used by the attitude callback in the same cycle.
- Bus access order is fixed to keep worst-case timing predictable.
- A failed device is not retried more than once per second.
- The IMU/mag body frame is unchanged by the iNav pitch migration. Rate and
  accel sign conversions are explicit adapters in `main/control/control.c` and
  `main/protocol/msp/msp_fc.c`, never in S4; the physical axes still need a
  board-level test.

### 4.1 Hardware selection

`acc_hardware`, `baro_hardware` and `mag_hardware` are read once in
`sensorBusInit()` and drive the probe:

| Parameter value | Effect |
|---|---|
| 0 | the class is skipped: no probe, no bus traffic, and the service does not retry |
| 1 | the existing detect chain runs (AUTODETECT) |
| supported part id | only that part is probed; for the accelerometer a set id overrides `imu_type` |
| anything else | the class is treated as a configuration error, reported as `wrong-id` in the probe summary with a log line |

Supported ids are the same set the MSP validation accepts (see
`main/sensors/sensor_bus.h`): acc 2/3/4/11 (MPU6000, MPU6500, MPU9250,
MPU6050), baro 2 (BMP180/BMP085), mag 2/7 (HMC5883, QMC5883). The BMP180 path
calls `bmp180BaroDetect()`/`bmp180BaroInit()` directly; a forced compass type is
selected by `magDetectAndInitType()`, which reports `SENSOR_PROBE_ABSENT` for an
address that cannot carry the requested part without touching the bus.

### 4.2 I2C speed

`i2c_speed` is an index, not a frequency. After the three probe chains finish,
`sensorBusInit()` calls `halI2cSetSpeed()` once with the mapped rate: index 0 =
400 kHz, 1 = 800 kHz, 2 = 100 kHz, 3 = 200 kHz. It runs last because the part
drivers switch the clock themselves while initialising, so the configured rate
is then the rate the sample reads use. A rejected switch is logged and does not
abort the sensors that are already up.

## 5. Error handling

- Individual device failure marks it absent but does not stop the others.
- IMU absent means attitude cannot run; the attitude service reports invalid.
- Barometer absent means altitude hold degrades (N6).
- Magnetometer absent means yaw is gyro-only. The raw accessor returns the
  post-axis-map/sign counts, the physical accessor the Q15 gauss view and the
  normalized accessor the int32 iNav view consumed by M3 as an iNav-style yaw
  correction. `sensorBusGetMag()` was deleted so callers choose explicitly.
- The mount (external continuous rotation, or `align_mag` steps plus board
  rotation) is applied exactly once per physical/normalized view.
- In HIL, `sensorBusGetMagNormalized()` returns the injected normalized
  body-frame sample; raw and physical return false and no calibration/mount is
  applied.
- An unsupported hardware id is an explicit error: the class stays absent,
  `sensorBusProbeStatus()` reports `SENSOR_PROBE_WRONG_ID` and one
  `sensor: <name>=<id> unsupported` line is logged. A valid id selecting a part
  that is not fitted reports `absent`, not an error.
- A failed `halI2cSetSpeed()` is logged once and leaves the bus on the previous
  rate; the other classes keep running.

## 6. Resource budget

| Item | Value |
|---|---|
| Bus | ~26% at 500 Hz with barometer and mag |
| RAM | < 256 B |
| CPU | < 3% |

## 7. Tests

- `test_sensor_bus`: fake clock plus mock I2C; verifies read order, counters,
  and absent-device behaviour.
- Deadline test: worst-case cycle under 1.5 ms.
- Failure paths: all three devices NACK at init -> `sensorBusInit` returns
  `false` and every `*Present` flag stays false; a getter called with `out ==
  NULL` returns `false`; a getter for an absent device returns `false` and
  leaves the caller buffer untouched; a read failing mid-run increments the
  matching `*Errors` counter and keeps the last sample; two failures inside one
  second produce exactly one retry; a counter at `UINT32_MAX` increments to 0
  without a trap.
- Hardware selection: all three parameters at 0 produce no bus access at all
  and an absent class; a forced acc/baro/mag id selects that part while an
  autodetect-only part at the same address is rejected; an unsupported id
  reports `wrong-id` without blocking the other classes.
- I2C speed: indices 0..3 issue exactly one `halI2cSetSpeed()` call each with
  400000, 800000, 100000 and 200000 Hz.
- HIL: 10-minute run, sample count within 1%.

## 8. Acceptance evidence

Test output, `sensors` counters over 10 minutes, and a timing trace of the
500 Hz cycle.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Magnetometer slot rate | 50 Hz (every 20 ms) |
| 2 | Retry policy | once per second per device |
