# O4 — Failsafe

Status: draft
Layer: L2
Milestone: V4
Depends on: `rc_channels.h`

## 1. Purpose

Aggregate health inputs into one failsafe request. It does not write PWM and
does not arm anything.

## 2. Responsibilities

- Detect RC loss from `rcChannels_t`.
- Detect IMU loss from the attitude snapshot.
- Detect navigation fault (V5) as an input.
- Produce a request consumed by O3.

## 3. Interface

`main/control/failsafe.h`:

```c
typedef struct {
    bool rcLost;
    bool imuUnhealthy;
    bool navFault;
} failsafeRequest_t;

failsafeRequest_t failsafeEvaluate(const rcChannels_t *rc,
                                   uint32_t nowMs,
                                   bool imuValid,
                                   uint32_t imuTimestampMs);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `rc->valid` | `bool` | 0 | 1 | boolean | N/A |
| `rc->lastUpdateMs` | `uint32`, ms | 0 | 4294967295 | 1 ms | Wrap-safe unsigned subtraction from `nowMs` |
| `nowMs` | `uint32`, ms | 0 | 4294967295 | 1 ms | Wrap-safe unsigned subtraction from `lastUpdateMs` |
| `TARGET_RC_FAILSAFE_MS` | `uint32`, ms | 100 | 100 | 1 ms | Fixed by B1; compared after unsigned subtraction |
| `imuValid` | `bool` | 0 | 1 | boolean | N/A |
| `imuTimestampMs` | `uint32`, ms | 0 | 4294967295 | 1 ms | Wrap-safe unsigned subtraction from `nowMs` |
| IMU age limit | `uint32`, ms | 200 | 200 | 1 ms | Fixed constant 200; no arithmetic overflow |
| `navFault` | `bool` | 0 | 1 | boolean | N/A |

## 4. Behaviour

- `rcLost`: `!rc->valid` or `now - rc->lastUpdateMs > TARGET_RC_FAILSAFE_MS`.
- `imuUnhealthy`: `!imuValid` or `nowMs - imuTimestampMs > 200`.
- `imuUnhealthy` is **advisory**. It is reported in the request so STAB/NAV can
  fall back to MANUAL, but it is never a failsafe trigger on its own. MANUAL is
  sensor-independent: a valid RC link arms and flies with no IMU.
- `navFault`: set by the navigation FSM in V5; false otherwise. It is only
  considered while the active mode is NAV.
- Failsafe triggers are `rcLost` and `navFault` (NAV only).
- Pure function of inputs and time; no state, no side effects.
- Any failsafe trigger true means "fail safe". IMU-only faults do not.
- STAB/NAV with an invalid attitude or stale IMU sample fall back to MANUAL in
  the output layer instead of failing safe or disarming.

## 5. Error handling

NULL RC input is treated as lost; the function never blocks. A missing or stale
IMU is advisory only and never disarms a MANUAL aircraft.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | < 20 per call |
| RAM | none |

## 7. Tests

- `test_failsafe`: RC valid/expired/invalid, IMU valid/stale/invalid, nav flag.
- Boundary: exactly at the timeout.
- NULL inputs.
- Injection matrix: RC lost / invalid / stale, IMU invalid / stale, nav fault,
  and every pairwise combination; any true field must produce one safe output
  and no oscillation between states.
- Failing input: `rc->valid == false` with a fresh `lastUpdateMs` (zero age) must
  still set `rcLost`.
- Failing input: `imuValid == true` with `imuTimestampMs` 201 ms in the past must
  still set `imuUnhealthy`.

## 8. Acceptance evidence

Test output and a bench capture: pull the RC link, measure time to safe output.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether different failures get different delays | no; one delay in V4 |
