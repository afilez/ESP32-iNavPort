# M4 — Attitude Service

Status: implemented; current contract
Layer: L3
Milestone: V1
Depends on: F1, M3, S4, H3

## 1. Purpose

Run the attitude loop at 250 Hz and publish a consistent snapshot to control,
MSP and telemetry.

## 2. Responsibilities

- Initialise the filter with calibrated bias and the first valid sample.
- Run `sensorBusProcessImu` then `attitudeUpdate` in the `imu` task.
- Publish roll, pitch, yaw, quaternion, timestamp and validity.
- Apply calibration results once before the loop starts.
- Count missed deadlines.

## 3. Interface

`main/attitude/attitude.h`:

```c
typedef struct {
    int32_t rollCentideg;
    int32_t pitchCentideg;
    int32_t yawCentideg;
    quat_t  q;
    uint32_t timestampMs;
    bool    valid;
} attitudeSnapshot_t;

bool attitudeInit(void);
void attitudeUpdate(void);                       /* 250 Hz imu task callback */
bool attitudeGetSnapshot(attitudeSnapshot_t *out);
uint32_t attitudeMissedDeadlines(void);
void attitudeApplyCalibration(const q16_t gyroBias[3],
                              const q16_t accelOffset[3],
                              const q15_t accelScale[3]);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `rollCentideg` | `int32_t` | -18000 | 18000 | 0.01 deg | wrapped to [-18000, 18000) by M2 |
| `pitchCentideg` | `int32_t` | -8999 | 8999 | 0.01 deg | clamped by M2 before publication |
| `yawCentideg` | `int32_t` | 0 | 35999 | 0.01 deg | wrapped to [0, 35999] by M2 |
| `q.w..q.z` | `q30_t` | -2147483648 | 2147483647 | 2^-30 (~9.3e-10) | saturates in the M2/F1 multiply chain; the Q30 value range is [-2, 2) |
| `timestampMs` | `uint32_t` | 0 | 4294967295 | 1 ms | wraps; sample age is computed by subtraction |
| `valid` | `bool` | 0 | 1 | — | never overflows; only 0 or 1 is assigned |
| seqlock `seq` | `uint32_t` | 0 | 4294967295 | 1 | wraps; the reader retries on an odd or changed value, so a wrap cannot produce a torn snapshot |
| Callback period | `uint32_t` us | 4000 | 4000 | 1 us | fixed at 250 Hz by the `imu` task registration |
| Deadline | `uint32_t` us | 2000 | 2000 | 1 us | overrun increments `attitudeMissedDeadlines` once and the snapshot is still published |
| Sample validity age | `uint32_t` us | 0 | 20000 | 1 us | an older sample sets `valid = false`; the age value itself is not stored |
| `gyroBias[i]` | `q16_t` | -2147483648 | 2147483647 | 2^-16 dps | saturates; usable range is [-32768, 32768) dps |
| `accelOffset[i]` | `q16_t` | -2147483648 | 2147483647 | 2^-16 g | saturates; usable range is [-32768, 32768) g |
| `accelScale[i]` | `q15_t` | -32768 | 32767 | 2^-15 | saturates; 1.0 = 32768 is not representable, so 32767 is unity-minus-one-LSB |

## 4. Behaviour

- Snapshot publication uses a seqlock: writer increments `seq` before and
  after the copy; reader retries if `seq` is odd or changed.
- `valid` is true only when the IMU is present and the last sample is younger
  than 20 ms.
- Yaw starts at 0 on the first valid sample.
- `pitchCentideg` is iNav **nose-down positive**. The stored quaternion keeps
  the project nose-up `quatToEuler()` convention; publication negates the
  quaternion pitch at the estimator boundary. HIL truth is stored directly in
  iNav pitch and the quaternion is rebuilt with the opposite pitch
  (`docs/fc/02-coordinate-and-units.md` §2.1).
- The callback never blocks, allocates or prints.
- Deadline measurement uses `platformMicros` at entry and exit.

## 5. Error handling

- No IMU: `valid = false`, snapshot timestamp frozen, `control` falls back to
  failsafe.
- Missed deadline: counter increments; the snapshot is still published with
  the last good value.

## 6. Resource budget

| Item | Value |
|---|---|
| CPU at 250 Hz | < 10% (expected ~2%) |
| RAM | < 128 B |
| Deadline | 2 ms |

## 7. Tests

- `test_attitude`: seqlock reader/writer stress with a fake clock.
- SIL: replay, compare with T4, peak < 5 deg, RMS < 2 deg.
- Failure paths: `attitudeInit` with the IMU absent returns `false` and the
  getter then reports `valid = false`; a sample older than 20 ms invalidates
  the snapshot while `timestampMs` stays frozen at the last good value;
  `attitudeGetSnapshot(NULL)` returns `false`; a 3 ms callback overruns the
  2 ms deadline, increments `attitudeMissedDeadlines` by exactly one and still
  publishes the last good snapshot; a reader preempted by the writer sees
  either the old or the new snapshot, never a torn one.
- HIL: Configurator orientation; 10-minute run without invalidation.

## 8. Acceptance evidence

Test output, SIL error report, deadline histogram, Configurator capture.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Yaw reference at boot | 0 on first valid sample |
| 2 | Whether to expose quaternion over MSP | no in V1 |
