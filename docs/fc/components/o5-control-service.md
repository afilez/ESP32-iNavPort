# O5 — Control Service

Status: implemented; current contract (control rate follows `looptime`, verified 2026-12-29)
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

Run the control loop in the `control` scheduler slot at the configured
`looptime` (default 5000 us = 200 Hz; 1 kHz ceiling): rate PID, angle cascade,
mode selection, and hand the result to the single output layer.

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
    q15_t axis[4];      /* roll, pitch, yaw, throttle; MANUAL path */
    q16_t rollDeg;      /* desired roll, Q16.16 deg */
    q16_t pitchDeg;     /* desired pitch, Q16.16 deg */
    q16_t yawRateDps;   /* desired yaw rate, Q16.16 deg/s */
    bool  axesValid;    /* true: use axis[]; false: use the angle fields */
    bool  valid;
} controlSetpoint_t;

bool controlInit(void);
void controlProcess(const rcChannels_t *rc,
                    const attitudeSnapshot_t *attitude,
                    uint32_t dtUs);          /* control slot; nominal period from looptime */
void controlSetMode(outputMode_t mode);
outputMode_t controlGetMode(void);
```

The `control` slot supplies the RC frame and the M4 attitude snapshot; `rc` or
`attitude` may be NULL, and the O4 service is consulted through its public
phase/control queries. The slot calls
`controlProcess(rc, attitude, s_controlPeriodUs)`, where `s_controlPeriodUs`
is derived at boot from `looptime` (default 5000 us = 200 Hz; clamped to the
1 kHz scheduler ceiling and 9000 us). The control law always sees that nominal
period, so tick jitter cannot change the gains or recompute the servo filters.
The measured interval is used only to count late ticks (`dtUs > 1.5 ×
s_controlPeriodUs`); it is not forwarded to the PID.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `rollDeg` | `q16_t`, Q16.16 deg | -45 | 45 | 1.5e-5 deg | Clamped to `angle_limit_roll` |
| `pitchDeg` | `q16_t`, Q16.16 deg | -30 | 30 | 1.5e-5 deg | Clamped to `angle_limit_pitch` |
| `yawRateDps` | `q16_t`, Q16.16 dps | -100 | 100 | 1.5e-5 dps | Clamped to `yaw_rate_limit` |
| `axis[3]` throttle | `q15_t`, normalized | 0 | 32767 | 3.1e-5 | Negative values clamped to 0; the mixer clamps above 1.0 |
| `dtUs` | `uint32`, us | 0 | 4294967295 | 1 us | PID clamps 0 to "hold" and >100000 us to 100 ms |
| `controlProcess` period | `looptime` (default 5000 us = 200 Hz) | 1000 us (1 kHz ceiling) | 9000 us | 1 us | Overrun is a §6 budget violation; the call never blocks |

## 4. Behaviour

- MANUAL: passes the RC channels to the output layer with `ctl = NULL`.
- STAB:
  - stick roll/pitch -> desired angle, clamped to `angle_limit_roll` (45 deg
    default) and `angle_limit_pitch` (30 deg default);
  - stick yaw -> desired rate, clamped to `yaw_rate_limit` (100 dps default);
  - angle error * `angle_kp` -> rate setpoint, clamped to
    `rate_limit_roll` / `rate_limit_pitch` (200 dps default);
  - rate error -> PID output; D acts on the measured rate;
  - throttle from the stick.
- NAV: the N5 setpoint supplies the same desired angle/rate fields; a NULL,
  invalid or older-than-`CONTROL_NAV_TIMEOUT_MS` setpoint falls back to MANUAL.
- Yaw: rate damping only; no heading hold in V4.
- Units: the outer loop uses `rollCentideg`/`pitchCentideg` converted to Q16.16
  degrees. Pitch is iNav **nose-down positive** in both the snapshot and the
  setpoints. The rate PID uses the Q15 gyro sample scaled by `GYRO_FS_DPS`
  (2000 dps) to Q16.16 deg/s, with the project sensor frame mapped to iNav
  rates by `pitchRate = -gy` and `yawRate = -gz` (`gx` unchanged). No float is
  used.
- Saturation: desired angle/rate, rate setpoint and PID output are each clamped.
  `pidStateSetLimit()` gives every axis its own output/integrator limit
  (roll 45, pitch 30, yaw 100), so conditional integration stops at the same
  clamp the mixer receives and a saturated command cannot charge the integrator
  to the module-wide 100.
- Integrators reset on entering or leaving STAB/NAV, on disarm, on failsafe, on
  invalid attitude or a stale IMU, and when `controlSetPidBank()` changes an
  axis' gains. `controlSetMode()` resets only on an actual mode change, so a
  repeated identical mode call does not disturb a running loop.
- The service never writes PWM.

## 5. Error handling

- Invalid attitude (`attitude == NULL` or `valid == false`): `ctl->valid =
  false`, the PID state is reset and the output layer uses the manual path for
  that frame. No stale STAB setpoint is applied.
- Stale IMU (no sample or older than 20 ms): the same manual fallback; the
  outer loop does not use an old Euler angle with a fresh gyro.
- Invalid RC (NULL, `valid == false` or fewer than four channels): the mode
  falls back to MANUAL, a failsafe request is latched and the output layer emits
  the failsafe pulses.
- Failsafe request active: the PID state is reset, `ctl` is NULL and the output
  layer emits the failsafe pulses; no PID output reaches the mixer.
- Angle/rate limit parameters clamp the desired angle and yaw rate.

## 6. Resource budget

| Item | Value |
|---|---|
| CPU | budget measured per control slot; historical 100 Hz capture 12.6–12.9% (`h3-scheduler.md` §8.2), no current 200 Hz capture |
| RAM | 3 PID instances < 128 B |
| Deadline | configured control period (default 5 ms at 200 Hz) |

## 7. Tests

- `test_control`: mode dispatch, cascade math, integrator reset.
- Step response and direction per axis (iNav `fc_core.c:391-392`): positive
  roll stick -> positive roll pulse (right roll); positive pitch stick ->
  positive pitch pulse (iNav nose-down); positive yaw stick -> negative yaw
  pulse (iNav negates the manual yaw stick); the other two surfaces stay at
  neutral. A nose-up attitude with centred sticks commands nose-down, i.e. a
  positive `INPUT_STABILIZED_PITCH` and a pulse above neutral.
- Saturation: roll at 45 deg / 60 deg mixer normalisation (+375 us), pitch at
  30 deg (+250 us), yaw at 100 dps (+250 us).
- Anti-windup: after a 4 s saturated roll command, reversing the stick leaves
  the rail within 1 s and crosses neutral within 2 s; the pitch axis does the
  same with its 30 deg authority.
- Mode switch: switching STAB -> MANUAL applies the sticks immediately, never
  the last STAB command; re-entering STAB with centred sticks is neutral.
- Invalid attitude: a wound STAB loop drops to the manual stick value and the
  integrator is cleared before the next valid frame.
- Failsafe: failsafe pulses are held and the PID state is cleared, so the next
  arm starts neutral.
- `test_pid`: per-axis limit clamps both rails and the integrator, survives
  `pidStateReset`, rejects an out-of-range limit and applies to a zero-dt update.
- SIL: `axis_steps` binds ANGLE to a free aux condition, runs in STAB and records
  roll/pitch/yaw step, overshoot, settling and direction metrics. The replay is
  open loop (the gyro trace is pre-recorded), so the anti-windup proof is the
  host test above, not the SIL windup metric.
- HIL: stick to surface direction, then bench flight.

## 8. Acceptance evidence

SIL `axis_steps` report (`test/sil/reports/axis_steps.txt`), host test output,
HIL direction check, bench flight log.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Angle limits | roll 45 deg, pitch 30 deg |
| 2 | Rate limits | roll/pitch 200 dps, yaw 100 dps |
