# O4 — Failsafe

Status: **superseded by the target design; consumer component only**
Target: `docs/fc/failsafe-chain-design.md`
Ownership: failsafe owns the phase machine, procedures, arming latch and
publication. It does **not** own GNSS providers, position estimation or
`GPS_ESTIMATED_FIX`. The historical iNav 6.0 notes below are retained for
provenance only; implementation must follow the target design.

Layer: L2
Milestone: V4
Depends on: `rc_channels.h`

## 0. Provenance

The fail-safe *configuration* is now modelled on iNav 6.0 rather than invented.
`failsafeConfig_t` in `main/rc/failsafe.h` mirrors
`src/main/flight/failsafe.h:32-46` field for field (names, order and units),
and `failsafeProcedure_e` mirrors `src/main/flight/failsafe.h:119-123`.
iNav's `PG_REGISTER` storage (`failsafe.c:70`) is replaced by the project
parameter store; the live instance is `s_failsafeConfig`.

iNav fields are consumed as follows (line numbers read from the 6.0 tree):

| iNav field | Consumed at | Project mapping |
|---|---|---|
| `failsafe_delay` | `flight/failsafe.c:153` (`rxDataFailurePeriod`) | RC-loss age gate and `LINK_LOST` confirmation window, tenths of a second |
| `failsafe_recovery_delay` | `flight/failsafe.c:154` (`rxDataRecoveryPeriod`) | `RECOVERING` window before `OK`, tenths of a second |
| `failsafe_off_delay` | `flight/failsafe.c:226,240` | stored and persisted; motor-stop timer is not implemented here |
| `failsafe_throttle_low_delay` | `flight/failsafe.c:391-396,564-567` | stored and persisted; "just disarm" is not implemented here |
| `failsafe_procedure` | `flight/failsafe.c:163` (`activeProcedure`) | latched at confirmation and dispatched by procedure: `AUTO_LANDING` -> forced emergency landing/NAV, `DROP_IT` -> neutral pulses, `RTH` -> forced NAV RTH, `NONE` -> do-nothing hold |
| `failsafe_fw_roll_angle` / `failsafe_fw_pitch_angle` / `failsafe_fw_yaw_rate` | `flight/failsafe.c:78-80` defaults | stored and persisted; fixed-wing landing attitude is not implemented here |
| `failsafe_stick_motion_threshold` | `flight/failsafe.c:320-327` | stored and persisted; stick-motion recovery gate is not implemented here |
| `failsafe_min_distance` / `failsafe_min_distance_procedure` | `flight/failsafe.c:353-362` | stored and persisted; distance-based procedure selection is not implemented here |
| `failsafe_mission_delay` | `flight/failsafe.c:336-341` | stored and persisted; WP-mission delay is not implemented here |

`PERIOD_RXDATA_FAILURE = 200 ms` (`flight/failsafe.h:26`) is the fixed iNav
detector on top of `failsafe_delay`; the project keeps a single configurable
window instead of that fixed term so the default timing is unchanged.

`failsafeGetActiveProcedure()` reports the configured value until the
`LINK_LOST -> FAILSAFE` transition latches it, matching iNav
`failsafeSetActiveProcedure()` (`flight/failsafe.c:234-236`). RTH source
precedence is recorded by `failsafeResolveNavOwner()`: a confirmed failsafe
RTH or AUTO_LANDING owns NAV over a simultaneous `BOXNAVRTH`; DROP_IT never
owns NAV; NONE does not take control.

**Declared NONE deviation.** iNav replays the last good RC command
(`failsafeApplyControlInput()`, `flight/failsafe.c:263-282`). This output model
does not retain a held-RC frame, so after confirmation `NONE` holds the last
written pulses and arm state in `rcOutputProcess()` instead of emitting new
safe pulses, disarming, or entering RTH. Because `LINK_LOST` still holds safe
output during the confirmation window, the held state can be the safe-pulse
state rather than the pre-loss flight inputs. Replaying the last good RC
command is the remaining missing piece.

### 0.1 Parameter set

Registered in `main/config/param_defaults.c` with the iNav names from
`fc/settings.yaml:784-846` and the ranges declared there. `failsafe_stick_threshold`
(`fc/settings.yaml:812-816`) is the wire name for the field
`failsafe_stick_motion_threshold`.

| Parameter | Type | Default | Min | Max | Unit |
|---|---|---|---|---|---|
| `failsafe_delay` | U8 | 1 | 0 | 200 | 0.1 s |
| `failsafe_recovery_delay` | U8 | 1 | 0 | 200 | 0.1 s |
| `failsafe_off_delay` | U8 | 200 | 0 | 200 | 0.1 s |
| `failsafe_throttle_low_delay` | I32 | 0 | 0 | 300 | 0.1 s |
| `failsafe_procedure` | U8 | 0 (LAND) | 0 | 3 | enum |
| `failsafe_stick_threshold` | I32 | 50 | 0 | 500 | RC delta |
| `failsafe_fw_roll_angle` | I32 | -200 | -800 | 800 | deci-deg |
| `failsafe_fw_pitch_angle` | I32 | 100 | -800 | 800 | deci-deg; positive = dive, written directly to the iNav nose-down pitch setpoint |
| `failsafe_fw_yaw_rate` | I32 | -45 | -1000 | 1000 | deg/s |
| `failsafe_min_distance` | I32 | 0 | 0 | 65000 | cm |
| `failsafe_min_distance_procedure` | U8 | 1 (DROP) | 0 | 3 | enum |
| `failsafe_mission_delay` | I32 | 0 | -1 | 600 | s |

**Declared deviation.** iNav defaults both delay fields to 5 (0.5 s;
`fc/settings.yaml:790,795`). This project boots with 1 (0.1 s) so the
link-loss, confirmation and recovery windows stay at the pre-parameter
100 ms and the disarmed/armed behaviour is unchanged. Every other default
matches iNav. The ranges are identical to iNav. Changing the two values in
the parameter store tunes the new behaviour without a rebuild.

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
