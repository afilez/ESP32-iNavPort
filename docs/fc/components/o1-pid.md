# O1 — PID

Status: draft
Layer: L1
Milestone: V4
Depends on: F1

## 0. Provenance

| Public symbol | iNav 7.1.0-RC1 source | Note |
|---|---|---|
| `pidIndex_e` | `inav-6.0/src/main/flight/pid.h:58-72` | same 11 items, same order, plus `PID_ITEM_COUNT` |
| `pidTerms_t` | `inav-6.0/src/main/flight/pid.h:82-87` | `pid8_t {P,I,D,FF}`; the `uint16_t` wire range widened to Q16.16 |
| `pidBank_t` | `inav-6.0/src/main/flight/pid.h:89-91` | one `pidTerms_t` per `pidIndex_e` item |
| `pidState_t` | `inav-6.0/src/main/flight/pid.c:68-110` | runtime state split out of the configuration, as iNav splits `pidProfile_t` from `pidState_t` |
| `PID_TERM_LIMIT_Q16` | `inav-6.0/src/main/flight/pid.c:780` | iNav constrains the sum to ±`pidSumLimit`; the module limit plays that role |
| `pidStateReset` | `inav-6.0/src/main/flight/pid.c:380` | iNav `pidResetErrorAccumulators` |
| `pidUpdate` | `inav-6.0/src/main/flight/pid.c:688-798` | project-specific decomposition of iNav's per-axis controller; the algorithm is out of provenance scope |
| `pidGainToWire`, `pidGainFromWire` | `inav-6.0/src/main/fc/fc_msp.c:716-727` | `MSP2_PID` writes `constrain(value, 0, 255)`; the Q16.16 ↔ u8 scale is documented in §3.1 |
| `MSP2_PID` id | `inav-6.0/src/main/msp/msp_protocol_v2_inav.h:73` | `0x2030`, 44-byte payload |

## 1. Purpose

Provide the rate PID used by the control service, in Q16.16, in iNav's term
and bank shape, with clamping and anti-windup.

## 2. Responsibilities

- Proportional, integral, derivative and feed-forward terms per item.
- Integrator clamp before output computation.
- Output (term sum) clamp.
- Reset for mode changes and disarm.

## 3. Interface

`main/control/pid.h`:

```c
typedef enum {
    PID_ROLL, PID_PITCH, PID_YAW, PID_POS_Z, PID_POS_XY, PID_VEL_XY,
    PID_SURFACE, PID_LEVEL, PID_HEADING, PID_VEL_Z, PID_POS_HEADING,
    PID_ITEM_COUNT
} pidIndex_e;

typedef struct {
    q16_t P, I, D, FF;
} pidTerms_t;

typedef struct {
    q16_t integ;
    q16_t prevError;
    q16_t prevMeasurement;
    q16_t prevDterm;
    q16_t limit;       /* per-axis clamp; 0 = PID_TERM_LIMIT_Q16 */
    bool  initialised;
} pidState_t;

typedef struct {
    pidTerms_t pid[PID_ITEM_COUNT];
} pidBank_t;

#define PID_TERM_LIMIT_Q16 ((q16_t)(100L << 16))

void pidStateReset(pidState_t *state);
void pidStateSetLimit(pidState_t *state, q16_t limit);
q16_t pidUpdate(pidState_t *state, const pidTerms_t *terms, q16_t error,
                q16_t rate, uint32_t dtUs);

uint8_t pidGainToWire(q16_t gain);
q16_t pidGainFromWire(uint8_t wire);
```

`pidBank_t` is configuration; `pidState_t` is the runtime state of one axis.
The state carries no gains. Its output and integrator clamp defaults to
`PID_TERM_LIMIT_Q16`; `pidStateSetLimit()` lowers it to the per-axis authority
the consumer actually applies. The control service fills
`PID_ROLL`, `PID_PITCH` and `PID_YAW`; the other eight items stay zero until
their controllers exist. Values are persisted as `pid_roll_p` … `pid_yaw_ff`
(Q16.16) and read into the bank at init.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `terms->P`, `I`, `D`, `FF` | `q16_t` Q16.16 | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 | Q16.16 multiply from F1 with a wide intermediate; the sum saturates at `±PID_TERM_LIMIT_Q16` |
| `state->integ` | `q16_t` Q16.16 | -limit | limit | 1.526e-5 | clamped to `±limit` every update |
| `state->limit` | `q16_t` Q16.16 | 0 | `PID_TERM_LIMIT_Q16` | 1.526e-5 | 0 means the module default; values outside `(0, PID_TERM_LIMIT_Q16]` are stored as 0 |
| `state->prevError` | `q16_t` loop unit | -32768 | 32767.99998 | 1.526e-5 | stored as-is |
| `state->prevMeasurement` | `q16_t` deg/s | -32768 | 32767.99998 | 1.526e-5 | stored as-is |
| `state->prevDterm` | `q16_t` loop unit | -32768 | 32767.99998 | 1.526e-5 | stored as-is (the term sum is clamped, not the stored term) |
| `error` | `q16_t` loop unit (deg or deg/s) | -32768 | 32767.99998 | 1.526e-5 | input only; P, I and FF use the wide intermediate |
| `rate` | `q16_t` deg/s | -32768 | 32767.99998 | 1.526e-5 | input only |
| `dtUs` | `uint32` us | 0 | 4294967295 (used 1..100000) | 1 us | 0 returns the P + I part; above 100000 us clamped |
| return | `q16_t` Q16.16 | -limit | limit | 1.526e-5 | saturated to `±limit` (default `±PID_TERM_LIMIT_Q16`) |

`PID_TERM_LIMIT_Q16` is 100, the largest per-axis authority in the control
service (yaw rate 100 deg/s). The control service calls `pidStateSetLimit()`
with its own authority (roll 45, pitch 30, yaw 100), so conditional integration
stops at the clamp the mixer actually receives. Without that, the integrator
could charge to 100 while the service clamped the output to 45 or 30 and then
needed several seconds to unwind after a stick reversal.

#### Q16.16 ↔ `uint8` (`MSP2_PID`)

```
wire = clamp(round(gain_q16 * 1000 / 65536), 0, 255)
gain = round(wire * 65536 / 1000)
```

Wire 50 is gain 0.050 (`3277` in Q16.16); wire 255 is 0.255. The round-trip is
stable for every wire value 0..255. Gains above 0.255 saturate to wire 255, so
the shipped yaw default `19661` (0.300) reads as 255 on the wire; the stored
gain is unchanged.

### 3.2 Control service set/get contract

`main/control/control.h` exposes the live bank next to the PID module:

```c
bool controlGetPidBank(pidBank_t *out);
bool controlSetPidBank(const pidBank_t *bank);
```

`controlGetPidBank` writes the whole `PID_ITEM_COUNT` array. `PID_ROLL`,
`PID_PITCH` and `PID_YAW` carry the gains the control loop is using; every
other `pidIndex_e` item is zero because the service has no controller for it.
This is the faithful mirror of `MSP2_PID` (0x2030).

`controlSetPidBank` is the `MSP2_SET_PID` (0x2031) sink. It applies only the
three live axes and ignores the rest of the array, so a full-bank write cannot
enable an axis the service does not run. The gains are Q16.16 as decoded by
`pidGainFromWire`; no second scale is applied here.

Per-axis consistency follows the service's existing configure rule
(`controlInit` calls `controlConfigurePid`, which assigns the terms and calls
`pidStateReset`):

- an axis whose terms differ from the live values is reconfigured and its
  runtime state (including `integ`) is reset, so no stale integral term
  contradicts the new gains;
- an axis whose terms are unchanged keeps its runtime state, so rewriting the
  same bank does not disturb a running loop.

Both functions return `false` for a NULL bank/output or before `controlInit()`;
a rejected set leaves the live bank untouched. The per-axis authority clamps
(roll 45, pitch 30, yaw 100) and `PID_TERM_LIMIT_Q16` still bound the output;
they are not part of the gain bank.

## 4. Behaviour

- P = `P * error`.
- I accumulates `I * error * dt`, clamped to `±limit`, where `dt` is Q16.16
  seconds computed once as `dtUs * 65536 / 1000000`.
- D = `-D * rate`: derivative on **measurement**, so a setpoint step does not
  kick the D term. D is not divided by `dt`; it is a rate feedback gain, the
  behaviour the project already had. `prevMeasurement` and `prevDterm` record
  the last rate and applied term for a future filtered differentiator.
- FF = `FF * (error + rate)` = `FF * rate setpoint`, matching iNav
  `newFFTerm = rateTarget * kFF` (`inav-6.0/src/main/flight/pid.c:764`).
- Output = clamp(P + I + D + FF, ±`limit`).
- Conditional integration: the integrator is held when the output is already at
  the axis limit in the direction the error pushes. This bounds windup both when
  the PID reaches `PID_TERM_LIMIT_Q16` and when the control service lowers the
  limit to its own authority.
- `dtUs` is clamped to 1..100000 us.
- A zero `dtUs` returns `P + I` and leaves every state field untouched.
- `pidStateReset` clears `integ`, `prevError`, `prevMeasurement`, `prevDterm`
  and sets `initialised`; it keeps `limit`, so a mode change does not widen the
  axis authority. A zero-initialised state is reset lazily on first use.
- `pidStateSetLimit` accepts `(0, PID_TERM_LIMIT_Q16]`; anything else stores 0
  (the module default).

## 5. Error handling

No error codes. `pidUpdate` returns 0 for a NULL state or NULL terms.
Saturation is reported through the output clamp; the service may count
saturation for diagnostics.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | < 80 per update (four Q16.16 multiplies more than the P/I/D build) |
| RAM | 20 B per `pidState_t`, 176 B per `pidBank_t` |

## 7. Tests

- `test_pid`: P-only proportionality, output saturation on both rails,
  integrator accumulation and windup clamp, anti-windup recovery, D on a rate
  ramp, FF on the setpoint, `pidStateReset`, per-item `pidBank_t` independence,
  the wire round-trip for 0/1/50/255 and every value in between, zero dt, step
  response against a double reference, closed-loop overshoot, dt jitter, and
  the 100 ms dt clamp.
- `test_msp_fc`: 44-byte `MSP2_PID` payload, item order (roll P first,
  pos_heading FF last), gain clamping above 0.255 and a too-small reply buffer.
- `test_control`: `controlSetPidBank` → `controlGetPidBank` round-trips the
  live axes and reports zero for the unimplemented ones; a written gain changes
  the next control step; changing a gain clears that axis' integrator; writing
  the unchanged bank keeps it; a NULL bank is rejected without a change.
- Saturation: output never exceeds `±limit`; with the default that is
  `±PID_TERM_LIMIT_Q16`.
- Per-axis limit: a lowered limit clamps both rails and the integrator; a reset
  preserves it; an out-of-range limit falls back to the module default; a zero
  dt update also respects it.
- Failure: `dtUs = 0` returns `P + I` unchanged and leaves `integ` untouched;
  `dtUs = 100000` uses the clamped period without arithmetic overflow.

## 8. Acceptance evidence

Test output and a step-response table per axis.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Derivative on measurement vs error | measurement |
| 2 | Filtered D term using `prevMeasurement` | not in V4 |
| 3 | Per-axis term limit instead of the module-wide 100 | implemented: `pidStateSetLimit()` lowers the output/integrator clamp to the control service's 45/30/100 authority; 0 keeps the module-wide 100 |
| 4 | `MSP2_SET_PID` write path | implemented: `controlSetPidBank` applies the three live axes and ignores the other eight; only those three axes persist across reboot |
