> Historical record. Superseded; not a current source.

# V1 — Fixed-Point Attitude and MSP Attitude

Status: draft for approval
Parent: `docs/fc_development_scheme.md` §6 V1 (program scheme)
Predecessor: V0 (board bring-up)
Successor: V2 (parameters and persistence)

This is the implementation-level scheme for V1. It fixes the numeric formats,
the module interfaces, the checkpoint breakdown and the acceptance evidence.

---

## 1. Goal and runnable increment

At the end of V1 the board:

- samples the MPU6050 at 500 Hz,
- estimates roll, pitch and yaw in fixed point,
- serves `MSP_ATTITUDE`, `MSP_RAW_IMU`, `MSP_STATUS`, `MSP_API_VERSION` and
  `MSP_FC_VARIANT` to iNav Configurator over USB Serial/JTAG,
- shows the correct 3D orientation in Configurator.

There is no control output. V1 is an attitude sensor that happens to speak
MSP.

Runnable increment: connect Configurator, rotate the board by hand, and see the
model follow within the acceptance tolerances for 10 minutes without an MSP
timeout.

Mounting orientation is not an acceptance prerequisite. The board may be
upright, inverted, sideways or tilted; those are different reference frames,
not acceptance failures. No sensor alignment is applied: the intentional inverted chip mounting is
preserved. The airframe/board orientation uses the standard iNav
`align_board_roll/pitch/yaw`. The invented `imu_axis_*` layer was removed on
2026-11-11. V1 acceptance compares attitude deltas from the bench's starting
orientation. No V1 checkpoint requires a levelled board.

---

## 2. Scope boundary

### 2.1 In scope

| Area | Included |
|---|---|
| Fixed point | Q15 / Q30 / Q16.16 types, saturating add/mul/mac, sqrt, atan2, sin/cos |
| Quaternion | Q30 unit quaternion, normalise, rotate vector |
| Filter | Mahony complementary filter, accelerometer correction on roll/pitch |
| Scheduling | 500 Hz attitude callback, seqlock snapshot publication |
| MSP | v1 command dispatch on the existing parser/encoder |
| Diagnostics | console `attitude` command, loop timing counters |
| SIL | float reference implementation and replay harness |

### 2.2 Out of scope

| Excluded | Reason |
|---|---|
| Magnetometer yaw correction | V3, after calibration exists |
| Gyro bias estimation | V3; V1 uses a fixed zero-bias constant |
| PID and PWM output | V4 |
| Parameter tuning UI | V2; V1 gains are compile-time defaults |
| Dynamic notch, Kalman filter | feasibility study trimmed them out |

---

## 3. Interface contracts

### 3.1 Fixed-point math (`main/math/fixed.h`, F1)

Types and transcendental functions are owned by F1
(`docs/fc/components/f1-fixed-point-core.md`): libfixmath provides `sqrt`,
`atan2`, `sin` and `cos`; Q15/Q30/Q16.16 mul, mac, clamp and normalise are
hand-written and exhaustively verified.

Attitude-specific helpers are owned by M1 in `main/math/attitude_math.h`
(degree/radian conversion, wrap, first-order LPF, rate limit). V1 adds no
arithmetic primitives of its own.

### 3.2 Quaternion (`main/attitude/quat.h`)

```c
typedef struct {
    q30_t w, x, y, z;
} quat_t;

void quatIdentity(quat_t *q);
void quatNormalize(quat_t *q);
void quatRotate(const quat_t *q, const q15_t v[3], q15_t out[3]);
void quatIntegrate(const quat_t *q, const q15_t gyroDps[3], uint32_t dtUs,
                   quat_t *out);
```

Units: gyro Q15 normalized (`dps / GYRO_FS_DPS`), `dtUs` in microseconds.
`quatIntegrate` uses F1's radian helpers; it does no local angle arithmetic.

### 3.3 Mahony filter (`main/attitude/mahony.h`)

```c
typedef struct {
    q16_t kp;          /* proportional gain, Q16.16 */
    q16_t ki;          /* integral gain, Q16.16 */
    q15_t accelLpf;    /* 0..32767 */
    q16_t integral[3]; /* accel bias estimate, dps Q16.16 */
    q16_t magIntegral[3]; /* mag drift estimate, dps Q16.16 */
} mahonyState_t;

void mahonyInit(mahonyState_t *s, q16_t kp, q16_t ki, q15_t accelLpf);
void mahonyUpdate(mahonyState_t *s, const q15_t gyro[3],
                  const q15_t accel[3], uint32_t dtUs, quat_t *q);
void mahonyUpdateWithMag(mahonyState_t *s, const q15_t gyro[3],
                         const q15_t accel[3], const q15_t mag[3],
                         uint32_t dtUs, quat_t *q);
```

Rules:

- `mahonyUpdate` corrects roll/pitch only; yaw integrates freely.
- `mahonyUpdateWithMag` adds iNav's magnetic yaw correction: body sample ->
  earth frame, earth Z removed and normalized, crossed with north `(1,0,0)`,
  error rotated back to body, then proportional and integral gyro terms.
  Gains are iNav defaults (`kp_mag = 0.20`, `ki_mag = 0.005`), not user
  parameters. There is no magnetic-declination source, so north is the
  zero-declination reference.
- If `|accel|` is outside 0.5 g .. 1.5 g, the accelerometer correction is
  skipped for that sample (the gyro integration continues).
- The accelerometer integral term is clamped to +-5 deg/s; the magnetic
  integral uses iNav's anti-windup limit of 0.4 deg/s.

### 3.4 Attitude service (`main/attitude/attitude.h`)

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
void attitudeUpdate(void);                       /* 500 Hz callback */
bool attitudeGetSnapshot(attitudeSnapshot_t *out);
uint32_t attitudeMissedDeadlines(void);
```

Publication uses a sequence counter: the writer increments before and after
the copy, the reader retries if the counter changed. No lock.

### 3.5 MSP handlers (`main/protocol/msp/msp_fc.h`)

```c
bool mspFcHandle(const mspPacket_t *request, uint8_t *reply, int replySize,
                 int *replyLen);
```

Commands in V1:

| Command | Reply |
|---|---|
| `MSP_API_VERSION` | protocol version, API major/minor |
| `MSP_FC_VARIANT` | four-character variant string |
| `MSP_ATTITUDE` | roll and pitch in 0.1 deg, yaw in whole degrees (`DECIDEGREES_TO_DEGREES`, `tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:612-616`) |
| `MSP_RAW_IMU` | accel, gyro, mag raw values from the last sample |
| `MSP_STATUS` | cycle time, sensor mask, flight mode flags |

The handler only fills the payload. `mspEncodePacket()` does framing and CRC;
`console.c` routes `$M` / `$X` streams to the parser.

---

## 4. Work breakdown

| ID | Change | Files | Verification |
|---|---|---|---|
| V1.1 | F1 gate and attitude math helpers | `main/math/fixed.c/.h` (F1), `main/math/attitude_math.c/.h`, `test/spec/test_attitude_math.c` | G-F1a report; `test_attitude_math` passes |
| V1.2 | Quaternion | `main/attitude/quat.c/.h`, `test/spec/test_quat.c` | normalise, rotate, integrate cases pass |
| V1.3 | Mahony on synthetic data | `main/attitude/mahony.c/.h`, `test/spec/test_mahony.c` | static convergence < 2 deg in SIL |
| V1.4 | 500 Hz attitude task | `main/attitude/attitude.c/.h`, `main/fc_main.c`, `hw/platform.h`, `esp32c6/platform.c` | console `attitude` updates at 500 Hz |
| V1.5 | MSP handlers and routing | `main/protocol/msp/msp_fc.c/.h`, `main/cli/console.c`, `test/spec/test_msp_fc.c` | Configurator connects, shows orientation |
| V1.6 | SIL replay vs float reference | `test/sil/attitude_ref.c`, `test/sil/attitude_replay.c` | peak < 5 deg, RMS < 2 deg |

Gate for every row: build exit 0, host tests exit 0, no `float`/`double` in
`main/math/` or `main/attitude/`, verification captured.

---

## 5. Resource budget

| Resource | Budget | Basis |
|---|---|---|
| CPU at 500 Hz | < 10% (expected ~2%) | feasibility study §6 |
| Per-iteration cost | ~3000 cycles attitude + ~600 filtering | feasibility study §6 |
| RAM | < 1 KB (quat, filter, snapshot) | static |
| Flash | < 15 KB added | fixed-point code is compact |
| Stack | attitude callback < 512 B | no recursion, no printf |

The attitude callback must not call `printf`, allocate memory, or take a
blocking lock. Diagnostics use counters read by the housekeeping task.

---

## 6. Failure modes and rollback

| Failure | Behaviour | Rollback |
|---|---|---|
| Fixed-point overflow in integration | saturation keeps the quaternion finite | widen to Q31 with int64 helpers; interface unchanged |
| Mahony drift on yaw | bounded by the magnetic correction when a mag sample is present; gyro-only without one | accept for V1; M3 adds the iNav mag correction |
| Accel correction during vibration | correction skipped when `|accel|` is out of band | lower `accelLpf`; add a notch only if SIL demands it |
| 500 Hz deadline missed | counter increments; attitude holds last value for one cycle | move barometer reads off the attitude path; check `esp_timer` jitter |
| MSP timeout in Configurator | no reply, console still alive | check `console.c` routing; MSP is independent of the attitude task |
| SIL error above threshold | acceptance fails | inspect the float reference first; do not tune gains to hide a math bug |

---

## 7. Open questions

| # | Question | Needed by | Default |
|---|---|---|---|
| 1 | Mahony `kp` / `ki` defaults for a 500 Hz loop | V1.3 | kp = 0.5, ki = 0.02, tuned in SIL |
| 2 | Accelerometer LPF cut-off | V1.3 | 20 Hz, first-order |
| 3 | Yaw reference at boot | V1.4 | yaw = 0 at first valid sample |
| 4 | Configurator variant string | V1.5 | `INAV` on `MSP_FC_VARIANT` (`tools/reference/inav-7.1.0-rc1/src/main/msp/msp_protocol.h:70`); the console banner and `version` command use `INAV` too |

---

## 8. Build cost

| Item | Value |
|---|---|
| Components | F1, M1-M4, P1, T3, T4 (8) |
| Layers | L-1 .. L4 |
| Acceptance items | 6 |
| Code | 800-1200 lines including tests and SIL |

Cost is counted in components and layers. T4 (float reference) is generated
with the math layer, not after it, so the fixed-point implementation is
validated as it lands.
