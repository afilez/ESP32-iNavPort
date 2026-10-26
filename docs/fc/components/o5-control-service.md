# O5 — Control Service

Status: draft
Layer: L3
Milestone: V4
Depends on: O1, O2, O3, M4

## 0. Provenance

`outputMode_t { OUTPUT_MODE_MANUAL, OUTPUT_MODE_STAB, OUTPUT_MODE_NAV }`
(`main/control/setpoint.h:24-28`) has **no iNav counterpart**. iNav does not
carry an output-mode enum: it activates any number of independent `boxId_e`
bits and lets each consumer ask whether its box is active.

The iNav mechanism is:

- `boxId_e` enumerates the selectable behaviours
  (`src/main/fc/rc_modes.h:28-86`), including `BOXARM = 0` (`:29`),
  `BOXANGLE = 1` (`:30`), `BOXNAVALTHOLD = 3` (`:32`), `BOXNAVRTH = 8`
  (`:37`), `BOXMANUAL = 10` (`:39`) and `BOXNAVWP = 19` (`:48`).
- `updateActivatedModes()` evaluates the configured
  `modeActivationConditions` ranges and fills one activation bitmask
  (`src/main/fc/rc_modes.c:154-195`); the mask is described as "one bit per
  mode defined in `boxId_e`" at `rc_modes.c:44`.
- Consumers query a box through `IS_RC_MODE_ACTIVE()` /
  `bitArrayGet(rcModeActivationMask, boxId)` (`rc_modes.h:133`,
  `rc_modes.c:125-128`), not through a single selected mode.

`outputMode_t` is therefore a **declared, deliberate local projection**: the
project collapses the activated box set into exactly one of MANUAL, STAB or
NAV for the single output layer. The mapping lives in
`rcModesDeriveOutputMode()` (`main/fc/rc_modes.c:367-386`): no attitude or NAV
box means MANUAL, an active `BOXANGLE`/`BOXHORIZON` means STAB, and a valid NAV
box takes priority for NAV. This is a deviation from iNav, not alignment with
it; the type and its enumerator values are not claimed as iNav-derived.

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
