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
bool sensorBusGetMag(magSample_t *out);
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
| `magSample_t.mx..mz` | `int16_t` Q15 | -32768 | 32767 | 2^-15 of full scale | saturates in S3; the Q15 value range is [-1, 1) |
| `timestampMs` (all samples) | `uint32_t` | 0 | 4294967295 | 1 ms | wraps; age is computed by subtraction, so a wrap is harmless |

## 4. Behaviour

- `sensorBusProcess500Hz` reads the IMU first, then advances the barometer
  state machine, then samples the magnetometer if its 20 ms slot elapsed.
- The IMU sample is the one used by the attitude callback in the same cycle.
- Bus access order is fixed to keep worst-case timing predictable.
- A failed device is not retried more than once per second.

## 5. Error handling

- Individual device failure marks it absent but does not stop the others.
- IMU absent means attitude cannot run; the attitude service reports invalid.
- Barometer absent means altitude hold degrades (N6).
- Magnetometer absent means yaw is gyro-only.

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
- HIL: 10-minute run, sample count within 1%.

## 8. Acceptance evidence

Test output, `sensors` counters over 10 minutes, and a timing trace of the
500 Hz cycle.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Magnetometer slot rate | 50 Hz (every 20 ms) |
| 2 | Retry policy | once per second per device |
