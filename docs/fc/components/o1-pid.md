# O1 — PID

Status: implemented; current contract
Layer: L1
Milestone: V4
Depends on: F1

## 0. Provenance

All symbol and behaviour rows cite `tools/reference/inav/src/main/`
(iNav 8.0.0, `CMakeLists.txt` `project(INAV VERSION 8.0.0)`).

| Public symbol | iNav reference (path:line) | Difference |
|---|---|---|
| `pidIndex_e` | `src/main/flight/pid.h:58-72` | `same`: 11 items, same order, plus `PID_ITEM_COUNT` |
| `pidTerms_t` | `src/main/flight/pid.h:82-87` (`pid8_t`) | `rename`: `pid8_t {P,I,D,FF}`, spelling kept as `pidTerms_t`; the `uint16_t` wire range widened to Q16.16 |
| `pidBank_t` | `src/main/flight/pid.h:89-91` | `same`: one `pidTerms_t` per `pidIndex_e` item |
| `pidState_t` | `src/main/flight/pid.c:77-120` | `reshape`: runtime state split out of the configuration, as iNav splits `pidProfile_t` from `pidState_t`; Q16.16 fields, no `float` |
| rate-loop form (`P`, `D`, `FF`, `I`) | `src/main/flight/pid.c:791-843` (`pidApplyFixedWingRateController`) | `reshape`: Q16.16 fixed point, one axis per state |
| `dTermProcess` branching | `src/main/flight/pid.c:721-736` | `reshape`: `kD == 0` short-circuit, measurement delta, LPF, `* kD * dT_inv`; the port drops the `dT_inv` factor (deviation, §4) |
| I-term freeze | `src/main/flight/pid.c:806-808`, `:1098-1112` | `reshape`: iNav freezes accumulation through `itermFreezeActive`; the port has no freeze input |
| `pidItermLimitPercent` | `src/main/fc/settings.yaml:2027-2032`, applied at `src/main/flight/pid.c:814-816` | `reshape`: the port carries the boolean `integLimit`/`itermLimitActive` path (`src/main/flight/pid.c:738-745`) without the percentage setting |
| `PID_TERM_LIMIT_Q16` | `src/main/flight/pid.c:1451-1457` (`getPidSumLimit`) | `reshape`: named for the historical 100-unit limit but now 500 mixer units, the fixed-wing `pidSumLimit` |
| `pidStateReset` | `src/main/flight/pid.c:390` (`pidResetErrorAccumulators`) | `same` intent: clears the accumulators; the port also keeps `limit` |
| `pidUpdate` | `tools/reference/inav/src/main/flight/pid.c:685-795` (iNav 8.0.0) | project decomposition of the iNav per-axis controller; one axis per call, iNav 8.0.0 form at `src/main/flight/pid.c:791-843` |
| nav/common PID form | `src/main/common/fp_pid.c:36-130` (`navPidApply3`), `:132-135` (`navPidApply2`), `:137-148` (`navPidReset`) | `reshape`: iNav navigation uses this controller; §3.1 applies to the rate loop only |
| `pidGainToWire`, `pidGainFromWire` | `src/main/fc/fc_msp.c:726-736` (`MSP2_PID`) | `MSP2_PID` writes `constrain(value, 0, 255)`; the Q16.16 ↔ u8 scale is documented in §3.1 |
| `MSP2_PID` id | `src/main/msp/msp_protocol_v2_inav.h:74` | `0x2030`, 44-byte payload (11 items x 4 u8); write id `MSP2_SET_PID` `0x2031` at `:75` |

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

#define PID_MIXER_FULL_AUTHORITY_Q16 ((q16_t)(500L << 16))
#define PID_TERM_LIMIT_Q16 PID_MIXER_FULL_AUTHORITY_Q16

void pidStateReset(pidState_t *state);
void pidStateSetLimit(pidState_t *state, q16_t limit);
q16_t pidUpdate(pidState_t *state, const pidTerms_t *terms, q16_t error,
                q16_t rate, uint32_t dtUs);

uint8_t pidGainToWire(q16_t gain);
q16_t pidGainFromWire(uint8_t wire);
```

`pidBank_t` is configuration; `pidState_t` is the runtime state of one axis.
The state carries no gains. Its output and integrator clamp defaults to
`PID_TERM_LIMIT_Q16` (500 mixer units); `pidStateSetLimit()` narrows it when a
consumer applies less than full authority. The control service fills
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

`PID_TERM_LIMIT_Q16` is 500 mixer units, iNav's fixed-wing `pidSumLimit`
(`src/main/flight/pid.c:1451-1457`: 500 on roll and pitch, 500 on yaw for a
fixed wing, 400 on yaw for a multirotor). It is the full authority the mixer
receives, not a tuning value: iNav constrains the same sum with the same
number (`src/main/flight/pid.c:812`, `:819`). Every fixed-wing axis runs at
that authority, so no axis loses range; a narrower limit is an explicit
per-consumer choice, not a default.

References: `src/main/flight/pid.c:812`, `:819`, `:1451-1457`.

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
a rejected set leaves the live bank untouched. `PID_TERM_LIMIT_Q16`
(500 mixer units, `src/main/flight/pid.c:1451-1457`) bounds the output and is
not part of the gain bank. The control service runs every axis at that full
authority (`main/control/control.c:1267-1273`, `PROJECT_INTEGRATION`).

## 4. Behaviour

The rate loop is iNav `pidApplyFixedWingRateController`
(`src/main/flight/pid.c:791-843`). The project form is:

- `rateTarget` is the caller's setpoint; `rateError = rateTarget - rate`.
- P = `P * error`; iNav `pTermProcess()` multiplies `rateError * kP` and then
  runs the per-axis P filter, which is a PT1 only on the yaw axis when a yaw
  LPF is configured and a null filter otherwise
  (`src/main/flight/pid.c:685-689`, `:1327-1334`), called at `:799`.
- D: iNav branches on `kD == 0` and returns 0 without touching the filter
  (`src/main/flight/pid.c:724-726`); otherwise `delta = previousRateGyro -
  gyroRate` (`:728`), the delta is low-passed by `dterm_lpf_hz` (`:730`), and
  `D = delta * kD * dT_inv` (`:733`). The port keeps `D = -D * rate`
  (derivative on measurement, no `dT` division): that is a **deviation** from
  `src/main/flight/pid.c:733`, has no `D<n>` decision, and is `UNRESOLVED`
  (§9). Derivative on measurement means a setpoint step does not kick the D
  term; `prevMeasurement` and `prevDterm` record the last rate and applied term
  for a filtered differentiator.
- I accumulates `I * error * dt`, clamped to `±limit`, where `dt` is Q16.16
  seconds computed once as `dtUs * 65536 / 1000000`. iNav skips the
  accumulation while `itermFreezeActive` is set
  (`src/main/flight/pid.c:806-808`); it is set only for the fixed-wing yaw bank
  freeze, whose threshold `fw_yaw_iterm_freeze_bank_angle` defaults to 0
  (disabled) (`src/main/flight/pid.c:1098-1112`,
  `src/main/fc/settings.yaml:2015-2020`). The port has no freeze input.
- FF = `FF * rateTarget`; the project writes `FF * (error + rate)`, which is
  the same quantity. iNav: `newFFTerm = rateTarget * kFF`
  (`src/main/flight/pid.c:801`).
- Output = clamp(P + I + D + FF, ±`limit`); iNav applies `getPidSumLimit()`
  (`src/main/flight/pid.c:812`, `:819`).
- iNav applies `pidItermLimitPercent` (default 33, 0 disables) as a separate
  integrator clamp of `limit * percent / 100` before the sum
  (`src/main/flight/pid.c:814-816`, `src/main/fc/settings.yaml:2027-2032`).
  The port carries the boolean accumulator hold instead
  (`src/main/flight/pid.c:738-745`), driven by `pidStateSetItermLimitActive()`.
- Windup: iNav holds the accumulator while `itermLimitActive` at the magnitude
  captured on the last unfrozen update (`applyItermLimiting`,
  `src/main/flight/pid.c:738-745`) and, with `pidItermLimitPercent` non-zero,
  clamps it to `limit * percent / 100` (`:814-816`). The port additionally holds
  the integrator when the output is already saturated in the direction the
  error pushes — an Extra with no `D<n>` record (§9).
- `dtUs` is clamped to 1..100000 us.
- A zero `dtUs` returns `P + I` and leaves every state field untouched.
- `pidStateReset` clears `integ`, `prevError`, `prevMeasurement`, `prevDterm`
  and sets `initialised`; it keeps `limit`, so a mode change does not widen the
  axis authority. A zero-initialised state is reset lazily on first use.
- `pidStateSetLimit` accepts `(0, PID_TERM_LIMIT_Q16]`; anything else stores 0
  (the module default).

The navigation PID is a different controller: iNav applies `navPidApply2()` /
`navPidApply3()` for every navigation loop, with P on `setpoint - measurement`,
a D term selectable from error or measurement (`PID_DTERM_FROM_ERROR`), an
optional `dTermLpfHz` and `errorLpfHz`, and back-calculation anti-windup that
can only shrink the integrator (`src/main/common/fp_pid.c:36-130`;
wrapper `:132-135`; reset `:137-148`). §3.1 (Q16.16, ±500 mixer units) does
not apply to the navigation loops.

References: `src/main/flight/pid.c:721-736`, `:738-745`, `:791-843`,
`:1098-1112`, `:1451-1457`; `src/main/common/fp_pid.c:36-148`;
`src/main/fc/settings.yaml:2015-2020`, `:2027-2032`.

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
| 1 | Derivative on measurement vs error | measurement (`src/main/flight/pid.c:728-733`) |
| 2 | Filtered D term using `prevMeasurement` | `dterm_lpf_hz` in iNav (`src/main/flight/pid.c:730`); not in V4 |
| 3 | D term omits the `dT_inv` factor that iNav applies (`src/main/flight/pid.c:733`) | `UNRESOLVED`: keep the project form as a recorded deviation with its own `D<n>` row, or divide by `dt` |
| 4 | `pidItermLimitPercent` (iNav default 33) is not implemented; the port has only the boolean accumulator hold | `UNRESOLVED`: add the setting (`src/main/flight/pid.c:814-816`) or record the omission |
| 5 | `fw_yaw_iterm_freeze_bank_angle` (iNav default 0 = disabled) has no freeze input in the port | `UNRESOLVED`: needs a decision only if the feature is enabled |
| 6 | The port's conditional-integration hold is not in iNav 8.0.0 (`src/main/flight/pid.c:738-745`, `:814-816` are the only windup paths) | `UNRESOLVED`: keep it as a recorded deviation or align with `applyItermLimiting()` alone |
| 7 | `MSP2_SET_PID` write path | implemented: `controlSetPidBank` applies the three live axes and ignores the other eight; only those three axes persist across reboot |
