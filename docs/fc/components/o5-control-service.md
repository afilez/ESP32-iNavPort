# O5 — Control Service

Status: draft
Layer: L3
Milestone: V4
Depends on: O1, O2, O3, M4

## 1. Purpose

Run the control loop at 100 Hz: rate PID, angle cascade, mode selection, and
hand the result to the single output layer.

## 2. Responsibilities

- Read the attitude snapshot and the RC channels.
- Select MANUAL, STAB or NAV.
- Run rate PID on roll/pitch/yaw; angle cascade on roll/pitch.
- Build a `controlSetpoint_t` and call `rcOutputProcess`.
- Reset integrators on mode change and disarm.

## 3. Interface

Types live in `main/control/setpoint.h`; service functions in
`main/control/control.h`:

```c
typedef struct {
    q16_t rollDeg;
    q16_t pitchDeg;
    q16_t yawRateDps;
    q16_t throttle;
    bool  valid;
} controlSetpoint_t;

bool controlInit(void);
void controlProcess(void);                  /* 100 Hz */
void controlSetMode(outputMode_t mode);
outputMode_t controlGetMode(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `rollDeg` | `q16_t`, Q16.16 deg | -45 | 45 | 1.5e-5 deg | Clamped to the angle limit (§5) |
| `pitchDeg` | `q16_t`, Q16.16 deg | -30 | 30 | 1.5e-5 deg | Clamped to the angle limit (§5) |
| `yawRateDps` | `q16_t`, Q16.16 dps | -100 | 100 | 1.5e-5 dps | Clamped to the yaw rate limit |
| `throttle` | `q16_t`, Q16.16 ratio | 0 | 1 (exclusive) | 1.5e-5 | Clamped to [0, 1) |
| `controlProcess` period | `uint32`, ms | 10 | 10 | 1 ms | Overrun is a §6 budget violation; the call never blocks |

## 4. Behaviour

- MANUAL: passes the RC channels to the output layer with `ctl = NULL`.
- STAB:
  - stick roll/pitch -> desired angles;
  - angle error -> rate setpoint;
  - rate error -> PID output;
  - throttle from the stick.
- NAV: setpoint comes from N5.
- Yaw: rate damping only; no heading hold in V4.
- Integrators reset when leaving STAB or disarming.
- The service never writes PWM.

## 5. Error handling

- Invalid attitude: `ctl->valid = false`; the output layer fails safe.
- Invalid RC: mode falls back to MANUAL; output layer fails safe.
- Angle limit parameter clamps the desired angle.

## 6. Resource budget

| Item | Value |
|---|---|
| CPU at 100 Hz | < 5% |
| RAM | 3 PID instances < 128 B |
| Deadline | 10 ms |

## 7. Tests

- `test_control`: mode dispatch, cascade math, integrator reset.
- Failing input: a `controlSetpoint_t` with `valid == false` stays invalid and the
  output layer fails safe without a stale setpoint.
- Failing input: invalid RC channels force the mode back to MANUAL and a fail-safe
  request instead of a stale STAB setpoint.
- SIL: step response per axis.
- HIL: stick to surface direction, then bench flight.

## 8. Acceptance evidence

SIL step-response table, HIL direction check, bench flight log.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Angle limits | roll 45 deg, pitch 30 deg |
| 2 | Rate limits | roll/pitch 200 dps, yaw 100 dps |
