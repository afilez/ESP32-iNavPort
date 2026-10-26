# O1 — PID

Status: draft
Layer: L1
Milestone: V4
Depends on: F1

## 0. Provenance

| Public symbol | iNav 6.0 source | Note |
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
    bool  initialised;
} pidState_t;

typedef struct {
    pidTerms_t pid[PID_ITEM_COUNT];
} pidBank_t;

#define PID_TERM_LIMIT_Q16 ((q16_t)(100L << 16))

void pidStateReset(pidState_t *state);
q16_t pidUpdate(pidState_t *state, const pidTerms_t *terms, q16_t error,
                q16_t rate, uint32_t dtUs);

uint8_t pidGainToWire(q16_t gain);
q16_t pidGainFromWire(uint8_t wire);
```

`pidBank_t` is configuration; `pidState_t` is the runtime state of one axis.
The state carries no gains and no limits. The control service fills
`PID_ROLL`, `PID_PITCH` and `PID_YAW`; the other eight items stay zero until
their controllers exist. Values are persisted as `pid_roll_p` … `pid_yaw_ff`
(Q16.16) and read into the bank at init.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `terms->P`, `I`, `D`, `FF` | `q16_t` Q16.16 | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 | Q16.16 multiply from F1 with a wide intermediate; the sum saturates at `±PID_TERM_LIMIT_Q16` |
| `state->integ` | `q16_t` Q16.16 | -100 | 100 | 1.526e-5 | clamped to `±PID_TERM_LIMIT_Q16` every update |
| `state->prevError` | `q16_t` loop unit | -32768 | 32767.99998 | 1.526e-5 | stored as-is |
| `state->prevMeasurement` | `q16_t` deg/s | -32768 | 32767.99998 | 1.526e-5 | stored as-is |
| `state->prevDterm` | `q16_t` loop unit | -32768 | 32767.99998 | 1.526e-5 | stored as-is (the term sum is clamped, not the stored term) |
| `error` | `q16_t` loop unit (deg or deg/s) | -32768 | 32767.99998 | 1.526e-5 | input only; P, I and FF use the wide intermediate |
| `rate` | `q16_t` deg/s | -32768 | 32767.99998 | 1.526e-5 | input only |
| `dtUs` | `uint32` us | 0 | 4294967295 (used 1..100000) | 1 us | 0 returns the P + I part; above 100000 us clamped |
| return | `q16_t` Q16.16 | -100 | 100 | 1.526e-5 | saturated to `±PID_TERM_LIMIT_Q16` |

`PID_TERM_LIMIT_Q16` is 100, the largest per-axis authority in the control
service (yaw rate 100 deg/s). The control service still clamps roll (45) and
pitch (30) tighter on the returned value, so no axis gains range.

#### Q16.16 ↔ `uint8` (`MSP2_PID`)

```
wire = clamp(round(gain_q16 * 1000 / 65536), 0, 255)
gain = round(wire * 65536 / 1000)
```

Wire 50 is gain 0.050 (`3277` in Q16.16); wire 255 is 0.255. The round-trip is
stable for every wire value 0..255. Gains above 0.255 saturate to wire 255, so
the shipped yaw default `19661` (0.300) reads as 255 on the wire; the stored
gain is unchanged.

## 4. Behaviour

- P = `P * error`.
- I accumulates `I * error * dt`, clamped to `±PID_TERM_LIMIT_Q16`, where `dt`
  is Q16.16 seconds computed once as `dtUs * 65536 / 1000000`.
- D = `-D * rate`: derivative on **measurement**, so a setpoint step does not
  kick the D term. D is not divided by `dt`; it is a rate feedback gain, the
  behaviour the project already had. `prevMeasurement` and `prevDterm` record
  the last rate and applied term for a future filtered differentiator.
- FF = `FF * (error + rate)` = `FF * rate setpoint`, matching iNav
  `newFFTerm = rateTarget * kFF` (`inav-6.0/src/main/flight/pid.c:764`).
- Output = clamp(P + I + D + FF, ±`PID_TERM_LIMIT_Q16`).
- Conditional integration: the integrator is held when the output is already at
  the term limit in the direction the error pushes.
- `dtUs` is clamped to 1..100000 us.
- A zero `dtUs` returns `P + I` and leaves every state field untouched.
- `pidStateReset` clears `integ`, `prevError`, `prevMeasurement`, `prevDterm`
  and sets `initialised`. A zero-initialised state is reset lazily on first use.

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
- Saturation: output never exceeds `±PID_TERM_LIMIT_Q16`.
- Failure: `dtUs = 0` returns `P + I` unchanged and leaves `integ` untouched;
  `dtUs = 100000` uses the clamped period without arithmetic overflow.

## 8. Acceptance evidence

Test output and a step-response table per axis.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Derivative on measurement vs error | measurement |
| 2 | Filtered D term using `prevMeasurement` | not in V4 |
| 3 | Per-axis term limit instead of the module-wide 100 | module-wide 100; the service clamps the output |
| 4 | `MSP2_SET_PID` write path | not implemented; only the read direction exists |
