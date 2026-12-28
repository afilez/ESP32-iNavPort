# O4 — Failsafe

Status: **implemented; bench validation in progress**
Layer: L2
Milestone: V4
Depends on: R1 (RX link hooks), R2 (`BOXFAILSAFE`/`BOXARM`, throttle-low), O3 (arm state, disarm, idle throttle), O5 (control-tick command), N3 (fix / estimated-fix producer), N5 (forced RTH / emergency landing), C1 (live configuration), P1 (MSP publication), H3 (`platformMillis`)
Target design: `docs/fc/failsafe-chain-design.md`
Implementation: `main/rc/failsafe.c/.h`

## 0. Provenance

This service ports iNav 8.0.0 `tools/reference/inav/src/main/flight/failsafe.h` and
`tools/reference/inav/src/main/flight/failsafe.c`. Project bindings, including the weak
external hooks used by reduced host targets, are specified in
`docs/fc/failsafe-chain-design.md` §5.3 and §9. Every public symbol in §3 is
listed here.

| Public symbol | iNav reference (path:line) | Difference |
|---|---|---|
| `USE_GPS_FIX_ESTIMATION` | `tools/reference/inav/src/main/target/common.h:75` | same compile-time default (1) |
| `FAILSAFE_POWER_ON_DELAY_US` | `tools/reference/inav/src/main/flight/failsafe.h:22` | same |
| `MILLIS_PER_TENTH_SECOND` | `tools/reference/inav/src/main/flight/failsafe.h:23` | same |
| `MILLIS_PER_SECOND` | `tools/reference/inav/src/main/flight/failsafe.h:24` | same |
| `PERIOD_OF_1_SECONDS` | `tools/reference/inav/src/main/flight/failsafe.h:25` | same value; literal 1000 ms |
| `PERIOD_OF_3_SECONDS` | `tools/reference/inav/src/main/flight/failsafe.h:26` | same value; literal 3000 ms |
| `PERIOD_OF_30_SECONDS` | `tools/reference/inav/src/main/flight/failsafe.h:27` | same value; literal 30000 ms |
| `PERIOD_RXDATA_FAILURE` | `tools/reference/inav/src/main/flight/failsafe.h:28` | same |
| `PERIOD_RXDATA_RECOVERY` | `tools/reference/inav/src/main/flight/failsafe.h:29` | same |
| `failsafeConfig_t` | `tools/reference/inav/src/main/flight/failsafe.h:32` | same field set and order |
| `failsafeConfig_t.failsafe_throttle_low_delay` | `tools/reference/inav/src/main/flight/failsafe.h:33` | same |
| `failsafeConfig_t.failsafe_delay` | `tools/reference/inav/src/main/flight/failsafe.h:34` | same |
| `failsafeConfig_t.failsafe_recovery_delay` | `tools/reference/inav/src/main/flight/failsafe.h:35` | same |
| `failsafeConfig_t.failsafe_off_delay` | `tools/reference/inav/src/main/flight/failsafe.h:36` | same |
| `failsafeConfig_t.failsafe_procedure` | `tools/reference/inav/src/main/flight/failsafe.h:37` | same |
| `failsafeConfig_t.failsafe_fw_roll_angle` | `tools/reference/inav/src/main/flight/failsafe.h:39` | same |
| `failsafeConfig_t.failsafe_fw_pitch_angle` | `tools/reference/inav/src/main/flight/failsafe.h:40` | same |
| `failsafeConfig_t.failsafe_fw_yaw_rate` | `tools/reference/inav/src/main/flight/failsafe.h:41` | same |
| `failsafeConfig_t.failsafe_stick_motion_threshold` | `tools/reference/inav/src/main/flight/failsafe.h:42` | same |
| `failsafeConfig_t.failsafe_min_distance` | `tools/reference/inav/src/main/flight/failsafe.h:43` | same |
| `failsafeConfig_t.failsafe_min_distance_procedure` | `tools/reference/inav/src/main/flight/failsafe.h:44` | same |
| `failsafeConfig_t.failsafe_mission_delay` | `tools/reference/inav/src/main/flight/failsafe.h:45` | same |
| `failsafeConfig_t.failsafe_gps_fix_estimation_delay` | `tools/reference/inav/src/main/flight/failsafe.h:47` | same (under `USE_GPS_FIX_ESTIMATION`) |
| `s_failsafeConfig` | `tools/reference/inav/src/main/flight/failsafe.h:51` | `rename`; `s_` static/global prefix convention over iNav `failsafeConfig` |
| `failsafePhase_e` | `tools/reference/inav/src/main/flight/failsafe.h:53` | same names and order |
| `FAILSAFE_IDLE` | `tools/reference/inav/src/main/flight/failsafe.h:54` | same |
| `FAILSAFE_RX_LOSS_DETECTED` | `tools/reference/inav/src/main/flight/failsafe.h:59` | same |
| `FAILSAFE_RX_LOSS_IDLE` | `tools/reference/inav/src/main/flight/failsafe.h:68` | same |
| `FAILSAFE_RETURN_TO_HOME` | `tools/reference/inav/src/main/flight/failsafe.h:76` | same |
| `FAILSAFE_LANDING` | `tools/reference/inav/src/main/flight/failsafe.h:84` | same |
| `FAILSAFE_LANDED` | `tools/reference/inav/src/main/flight/failsafe.h:96` | same |
| `FAILSAFE_RX_LOSS_MONITORING` | `tools/reference/inav/src/main/flight/failsafe.h:103` | same |
| `FAILSAFE_RX_LOSS_RECOVERED` | `tools/reference/inav/src/main/flight/failsafe.h:109` | same |
| `failsafeRxLinkState_e` | `tools/reference/inav/src/main/flight/failsafe.h:116` | same names and order |
| `FAILSAFE_RXLINK_DOWN` | `tools/reference/inav/src/main/flight/failsafe.h:117` | same |
| `FAILSAFE_RXLINK_UP` | `tools/reference/inav/src/main/flight/failsafe.h:118` | same |
| `failsafeProcedure_e` | `tools/reference/inav/src/main/flight/failsafe.h:121` | same names and order |
| `FAILSAFE_PROCEDURE_AUTO_LANDING` | `tools/reference/inav/src/main/flight/failsafe.h:122` | same |
| `FAILSAFE_PROCEDURE_DROP_IT` | `tools/reference/inav/src/main/flight/failsafe.h:123` | same |
| `FAILSAFE_PROCEDURE_RTH` | `tools/reference/inav/src/main/flight/failsafe.h:124` | same |
| `FAILSAFE_PROCEDURE_NONE` | `tools/reference/inav/src/main/flight/failsafe.h:125` | same |
| `failsafeState_t` | `tools/reference/inav/src/main/flight/failsafe.h:140` | `reshape`; `timeMs_t` fields are `uint32_t`, other fields same name/order |
| `failsafeRcCommand_t` | `tools/reference/inav/src/main/fc/rc_controls.c:76` | `CUSTOM`; PROJECT_INTEGRATION per `failsafe-chain-design.md` §5.3/§9.4, aggregates iNav `rcCommand[]` |
| `failsafeRcCommand_t.roll` | `tools/reference/inav/src/main/fc/rc_controls.c:76` | `CUSTOM`; same units, struct field per `failsafe-chain-design.md` §9.4 |
| `failsafeRcCommand_t.pitch` | `tools/reference/inav/src/main/fc/rc_controls.c:76` | `CUSTOM`; same units, struct field per `failsafe-chain-design.md` §9.4 |
| `failsafeRcCommand_t.yaw` | `tools/reference/inav/src/main/fc/rc_controls.c:76` | `CUSTOM`; same units, struct field per `failsafe-chain-design.md` §9.4 |
| `failsafeRcCommand_t.throttleUs` | `tools/reference/inav/src/main/fc/rc_controls.c:76` | `CUSTOM`; same units, struct field per `failsafe-chain-design.md` §9.4 |
| `failsafeInit` | `tools/reference/inav/src/main/flight/failsafe.h:164` | same |
| `failsafeReset` | `tools/reference/inav/src/main/flight/failsafe.h:165` | same |
| `failsafeStartMonitoring` | `tools/reference/inav/src/main/flight/failsafe.h:167` | same |
| `failsafeUpdateState` | `tools/reference/inav/src/main/flight/failsafe.h:168` | same |
| `failsafePhase` | `tools/reference/inav/src/main/flight/failsafe.h:170` | same |
| `failsafeIsMonitoring` | `tools/reference/inav/src/main/flight/failsafe.h:171` | same |
| `failsafeIsActive` | `tools/reference/inav/src/main/flight/failsafe.h:172` | same |
| `failsafeIsReceivingRxData` | `tools/reference/inav/src/main/flight/failsafe.h:173` | same |
| `failsafeOnRxSuspend` | `tools/reference/inav/src/main/flight/failsafe.h:174` | same |
| `failsafeOnRxResume` | `tools/reference/inav/src/main/flight/failsafe.h:175` | same |
| `failsafeMayRequireNavigationMode` | `tools/reference/inav/src/main/flight/failsafe.h:176` | same |
| `failsafeApplyControlInput` | `tools/reference/inav/src/main/flight/failsafe.h:177` | `reshape`; takes `failsafeRcCommand_t *out` instead of writing iNav's global `rcCommand` (`failsafe-chain-design.md` §5.3) |
| `failsafeRequiresAngleMode` | `tools/reference/inav/src/main/flight/failsafe.h:178` | same |
| `failsafeShouldApplyControlInput` | `tools/reference/inav/src/main/flight/failsafe.h:179` | same |
| `failsafeBypassNavigation` | `tools/reference/inav/src/main/flight/failsafe.h:180` | same |
| `failsafeUpdateRcCommandValues` | `tools/reference/inav/src/main/flight/failsafe.h:181` | `reshape`; takes `const failsafeRcCommand_t *cmd` instead of reading the global (`failsafe-chain-design.md` §5.3) |
| `failsafeOnValidDataReceived` | `tools/reference/inav/src/main/flight/failsafe.h:183` | same |
| `failsafeOnValidDataFailed` | `tools/reference/inav/src/main/flight/failsafe.h:184` | same |
| `failsafeArmingDisabledBySystem` | `tools/reference/inav/src/main/fc/runtime_config.h:27` | `CUSTOM`; PROJECT_INTEGRATION getter for the `ARMING_DISABLED_FAILSAFE_SYSTEM` latch (`failsafe-chain-design.md` §5.3/§6.9) |
| `failsafeArmingDisabledByRxLink` | `tools/reference/inav/src/main/fc/runtime_config.h:38` | `CUSTOM`; PROJECT_INTEGRATION live getter for `ARMING_DISABLED_RC_LINK` (`failsafe-chain-design.md` §6.13) |
| `checkGPSFixFailsafe` | `tools/reference/inav/src/main/flight/failsafe.c:381` | same; project also declares it in `failsafe.h` under `USE_GPS_FIX_ESTIMATION` |

## 1. Purpose

Failsafe owns the RX-link judgement, the eight-phase machine, procedure
selection/execution, the arming latch, and the published phase/active views.
It does not own GNSS providers, position estimation, `GPS_ESTIMATED_FIX`, or
PWM writing.

Target design: `docs/fc/failsafe-chain-design.md`.
Layer gate: L2 (composite tests and bridge regression).

## 2. Responsibilities

Owned:

- RX-link judgement from the RX aggregation hooks
  `failsafeOnValidDataReceived()` / `failsafeOnValidDataFailed()` and the
  suspend/resume hooks; `rxLinkState` is service state.
- The eight-phase state machine
  (`FAILSAFE_IDLE`, `RX_LOSS_DETECTED`, `RX_LOSS_IDLE`, `RETURN_TO_HOME`,
  `LANDING`, `LANDED`, `RX_LOSS_MONITORING`, `RX_LOSS_RECOVERED`).
- Procedure selection and execution: `BOXFAILSAFE` as a trigger, JustDisarm,
  stick-motion recovery, RTH/landing forced-navigation bindings,
  `failsafe_off_delay` and `!armed` exits.
- `FAILSAFE_MODE`, the `ARMING_DISABLED_FAILSAFE_SYSTEM` latch, and
  `rcOutputForceDisarm()`.
- Both `checkGPSFixFailsafe()` insertion points and the min-distance
  estimated-fix branch (consumer side only).
- Procedure control policy: hold/neutral per axis, `forceAngleMode`,
  `bypassNavigation`, and last-good capture while inactive.
- Live config reload from the parameter store while inactive; reset is refused
  while active.

Not owned:

- GNSS protocol providers, position estimation, `GPS_FIX`,
  `GPS_FIX_HOME` and `GPS_ESTIMATED_FIX` producer state. The navigation
  data-provision and estimated-fix producer contract is in
  `docs/fc/components/n3-position.md` §2.1; the GNSS provider documents cover
  measured data and transport only.
- PWM writing, the arming switch state machine, or a second failsafe state.
  MSP, OSD, LED, IBUS and HIL consume the service's published views.

## 3. Interface

`main/rc/failsafe.h`:

```c
#ifndef USE_GPS_FIX_ESTIMATION
#define USE_GPS_FIX_ESTIMATION 1
#endif

#define FAILSAFE_POWER_ON_DELAY_US (1000 * 1000 * 5)
#define MILLIS_PER_TENTH_SECOND 100
#define MILLIS_PER_SECOND 1000
#define PERIOD_OF_1_SECONDS 1000
#define PERIOD_OF_3_SECONDS 3000
#define PERIOD_OF_30_SECONDS 30000
#define PERIOD_RXDATA_FAILURE 200
#define PERIOD_RXDATA_RECOVERY 200

typedef struct {
    uint16_t failsafe_throttle_low_delay;       /* tenths of a second */
    uint8_t failsafe_delay;                     /* tenths of a second */
    uint8_t failsafe_recovery_delay;            /* tenths of a second */
    uint8_t failsafe_off_delay;                 /* tenths of a second */
    uint8_t failsafe_procedure;                 /* failsafeProcedure_e */
    int16_t failsafe_fw_roll_angle;             /* deci-degrees */
    int16_t failsafe_fw_pitch_angle;            /* deci-degrees */
    int16_t failsafe_fw_yaw_rate;               /* degrees per second */
    uint16_t failsafe_stick_motion_threshold;   /* RC stick motion delta */
    uint16_t failsafe_min_distance;             /* centimetres; 0 = off */
    uint8_t failsafe_min_distance_procedure;    /* failsafeProcedure_e */
    int16_t failsafe_mission_delay;             /* seconds; -1 = never */
#ifdef USE_GPS_FIX_ESTIMATION
    int16_t failsafe_gps_fix_estimation_delay;  /* seconds; -1 = never */
#endif
} failsafeConfig_t;

typedef enum {
    FAILSAFE_IDLE = 0,
    FAILSAFE_RX_LOSS_DETECTED,
    FAILSAFE_RX_LOSS_IDLE,
    FAILSAFE_RETURN_TO_HOME,
    FAILSAFE_LANDING,
    FAILSAFE_LANDED,
    FAILSAFE_RX_LOSS_MONITORING,
    FAILSAFE_RX_LOSS_RECOVERED
} failsafePhase_e;

typedef enum {
    FAILSAFE_RXLINK_DOWN = 0,
    FAILSAFE_RXLINK_UP
} failsafeRxLinkState_e;

typedef enum {
    FAILSAFE_PROCEDURE_AUTO_LANDING = 0,
    FAILSAFE_PROCEDURE_DROP_IT,
    FAILSAFE_PROCEDURE_RTH,
    FAILSAFE_PROCEDURE_NONE
} failsafeProcedure_e;

typedef struct {
    int16_t events;
    bool monitoring;
    bool suspended;
    bool active;
    bool controlling;
    uint32_t rxDataFailurePeriod;
    uint32_t rxDataRecoveryPeriod;
    uint32_t validRxDataReceivedAt;
    uint32_t validRxDataFailedAt;
    uint32_t throttleLowPeriod;
    uint32_t landingShouldBeFinishedAt;
    uint32_t receivingRxDataPeriod;
    uint32_t receivingRxDataPeriodPreset;
    uint32_t wpModeDelayedFailsafeStart;
#ifdef USE_GPS_FIX_ESTIMATION
    uint32_t wpModeGPSFixEstimationDelayedFailsafeStart;
#endif
    failsafeProcedure_e activeProcedure;
    failsafePhase_e phase;
    failsafeRxLinkState_e rxLinkState;
    int16_t lastGoodRcCommand[4];
} failsafeState_t;

typedef struct {
    int16_t roll;       /* -500..+500 */
    int16_t pitch;      /* -500..+500 */
    int16_t yaw;        /* -500..+500 */
    uint16_t throttleUs; /* 1000..2000 us */
} failsafeRcCommand_t;

extern failsafeConfig_t s_failsafeConfig;

void failsafeInit(void);
void failsafeReset(void);
void failsafeStartMonitoring(void);
void failsafeUpdateState(void);
failsafePhase_e failsafePhase(void);
bool failsafeIsMonitoring(void);
bool failsafeIsActive(void);
bool failsafeIsReceivingRxData(void);
bool failsafeArmingDisabledBySystem(void);
bool failsafeArmingDisabledByRxLink(void);
void failsafeOnRxSuspend(void);
void failsafeOnRxResume(void);
bool failsafeMayRequireNavigationMode(void);
void failsafeApplyControlInput(failsafeRcCommand_t *out);
bool failsafeRequiresAngleMode(void);
bool failsafeShouldApplyControlInput(void);
bool failsafeBypassNavigation(void);
void failsafeUpdateRcCommandValues(const failsafeRcCommand_t *cmd);
void failsafeOnValidDataReceived(void);
void failsafeOnValidDataFailed(void);
#ifdef USE_GPS_FIX_ESTIMATION
bool checkGPSFixFailsafe(void);
#endif
```

Live configuration is exposed as the single `s_failsafeConfig` instance;
`failsafeReset()` reloads it from the parameter store (C1) and recomputes the
two periods. `failsafeState_t` is the module-private state instantiated as one
static object.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution / unit | Out-of-range / overflow behaviour |
|---|---|---|---|---|---|
| `FAILSAFE_POWER_ON_DELAY_US` | constant | 5000000 | 5000000 | us | power-on delay is fixed 5 s |
| `PERIOD_RXDATA_FAILURE` | constant | 200 | 200 | ms | base failure period before the configured delay |
| `PERIOD_RXDATA_RECOVERY` | constant | 200 | 200 | ms | base recovery period before the configured delay |
| `failsafe_delay` | `uint8_t` / U8 | 0 | 200 | 0.1 s | registered range 0..200 ds; `rxDataFailurePeriod` = 200 ms + value x 100 ms (200..20200 ms), compared with wrap-safe elapsed time |
| `failsafe_recovery_delay` | `uint8_t` / U8 | 0 | 200 | 0.1 s | registered range 0..200 ds; `rxDataRecoveryPeriod` = 200 ms + value x 100 ms (200..20200 ms) |
| `failsafe_throttle_low_delay` | `uint16_t` / I32 | 0 | 300 | 0.1 s | 0 disables the throttle-low timer path; `NAV_MOTOR_STOP_OR_IDLE` still triggers JustDisarm; 0..30 s |
| `failsafe_off_delay` | `uint8_t` / U8 | 0 | 200 | 0.1 s | 0 = no timeout; `landingShouldBeFinishedAt = now + value x 100 ms`; 0..20 s |
| `failsafe_procedure` | `uint8_t` (`failsafeProcedure_e`) | 0 | 3 | 1 enum | 0 AUTO_LANDING, 1 DROP_IT, 2 RTH, 3 NONE; parameter layer bounds the field |
| `failsafe_min_distance_procedure` | `uint8_t` (`failsafeProcedure_e`) | 0 | 3 | 1 enum | same enum; default 1 (DROP_IT); parameter layer bounds the field |
| `failsafe_fw_roll_angle` | `int16_t` / I32 | -800 | 800 | 0.1 deg | deci-degrees; negative = left roll; default -200 |
| `failsafe_fw_pitch_angle` | `int16_t` / I32 | -800 | 800 | 0.1 deg | deci-degrees; negative = climb, positive = dive; default 100 |
| `failsafe_fw_yaw_rate` | `int16_t` / I32 | -1000 | 1000 | 1 deg/s | negative = left turn; default -45 |
| `failsafe_stick_motion_threshold` | `uint16_t` / I32 | 0 | 500 | RC delta | 0 disables the motion test (returns true); otherwise `abs(roll - 1500) + abs(pitch - 1500) + abs(yaw - 1500)` (0..1500) must reach the threshold; default 50 |
| `failsafe_min_distance` | `uint16_t` / I32 | 0 | 65000 | cm | 0 = off; distance-to-home is compared squared as `uint32_t`; when `minimum > 0xFFFF / minimum` (minimum >= 256) the squared threshold saturates to `UINT32_MAX`, otherwise `minimum x minimum` |
| `failsafe_mission_delay` | `int16_t` / I32 | -1 | 600 | s | 0 = no mission delay; -1 = never trigger; comparison is `MILLIS_PER_SECOND x (uint16_t)value` |
| `failsafe_gps_fix_estimation_delay` | `int16_t` / I16 | -1 | 600 | s | default 7; -1 = never trigger; values 0..6 use the 7 s minimum; comparison is `elapsed > 1000 x max(value, 7)` |
| `PERIOD_OF_1_SECONDS` / `PERIOD_OF_3_SECONDS` / `PERIOD_OF_30_SECONDS` | constant | - | - | ms | 1000 / 3000 / 30000 ms; 3 s and 30 s are the monitoring presets |
| `failsafeRcCommand_t.roll/pitch/yaw` | `int16_t` | -500 | 500 | RC command | iNav command domain; neutral is 0 |
| `failsafeRcCommand_t.throttleUs` | `uint16_t` | 1000 | 2000 | us | neutral is the idle source (`rcOutputThrottleIdleUs()`, or 1500 for reversible motors, or 1000 fallback) |
| `failsafeState_t.validRxDataReceivedAt` etc. | `uint32_t` | 0 | 4294967295 | ms | wraps modulo 2^32 ms (49.7 days); `elapsedMs()` returns 0 for a non-positive signed delta, so a bad clock cannot trip a timeout |

## 4. Behaviour

- The two configured periods are the only delay applications:
  failure = `200 ms + failsafe_delay * 100 ms`, recovery =
  `200 ms + failsafe_recovery_delay * 100 ms`. `failsafeOnValidDataReceived()`
  records the receive time and raises `rxLinkState` after the recovery period;
  `failsafeOnValidDataFailed()` records the failure time and drops
  `rxLinkState` after the failure period. Strict `>` comparisons are used.
- `failsafeInit()` resets the events/monitoring/suspended flags;
  `failsafeReset()` reloads live configuration and clears state, but returns
  immediately while `active` is true. `failsafeUpdateState()` is a no-op until
  `failsafeStartMonitoring()` and while suspended.
- Phase machine (`failsafeUpdateState()`):
  - `FAILSAFE_IDLE`: armed branch tracks the throttle-low timer and enters
    `RX_LOSS_DETECTED` on link loss/`BOXFAILSAFE`, or enters `LANDED` directly
    as JustDisarm when the throttle-low timer expired or
    `NAV_MOTOR_STOP_OR_IDLE` is set; disarmed branch sets/clears
    `FAILSAFE_MODE` from the link predicate.
  - `RX_LOSS_DETECTED`: if the link returned, goes to `RX_LOSS_RECOVERED`;
    otherwise selects the procedure and activates the matching phase:
    AUTO_LANDING → `LANDING` + forced emergency landing, DROP_IT → `LANDED`
    (3 s preset), RTH → `RETURN_TO_HOME` + forced RTH, NONE → `RX_LOSS_IDLE`.
  - `RX_LOSS_IDLE`: recovered by receiving data plus stick motion, or moves
    to `RX_LOSS_DETECTED` if the selected procedure changes; in the remaining
    `NONE` branch calls `checkGPSFixFailsafe()`.
  - `RETURN_TO_HOME`: recovered by receiving data plus stick motion (aborts
    forced RTH); otherwise polls forced-RTH state, with the `RTH_IDLE`
    fallback switching to AUTO_LANDING/`LANDING`; `RTH_HAS_LANDED` or
    `!armed` enters `LANDED` (30 s preset).
  - `LANDING`: recovered by receiving data plus stick motion (aborts forced
    emergency landing); otherwise polls forced emergency landing state, with
    the `EMERG_LAND_IDLE` fallback switching to DROP_IT/`LANDED`;
    `EMERG_LAND_HAS_LANDED`, `failsafeShouldHaveCausedLandingByNow()`, or
    `!armed` enters `LANDED` (30 s preset).
  - `LANDED`: sets the arming latch, forces disarm through
    `rcOutputForceDisarm()`, sets `receivingRxDataPeriod = now + preset`,
    clears `controlling`, and moves to `RX_LOSS_MONITORING`.
  - `RX_LOSS_MONITORING`: while receiving, after the period and with
    `BOXARM` off, clears the arming latch and moves to
    `RX_LOSS_RECOVERED`; link loss restarts the period.
  - `RX_LOSS_RECOVERED`: re-arms the throttle-low timer, clears
    active/controlling, clears `FAILSAFE_MODE`, and returns to `IDLE`.
- `BOXFAILSAFE` is part of the link predicate in every phase and remains an
  independent arming blocker; the service only reads the pilot box.
- Procedure selection order: (1) WP mission delay, where `-1` never triggers;
  (2) `LANDING_DETECTED` or manual emergency landing → `NONE`; (3) nonzero
  `failsafe_min_distance` with a fix or `GPS_ESTIMATED_FIX` and
  `GPS_FIX_HOME`, distance below the minimum → `failsafe_min_distance_procedure`;
  (4) configured `failsafe_procedure`.
- `checkGPSFixFailsafe()` is called at exactly the armed `IDLE` and
  `RX_LOSS_IDLE` points; it acts only with `GPS_ESTIMATED_FIX`, `NAV_WP`, and
  a nonnegative delay, using a 7 s floor and no duplicate forced-RTH request.
- Procedure control policy (`s_procedureLogic`):

  | Procedure | Roll / Pitch / Yaw | Throttle | `forceAngleMode` | `bypassNavigation` |
  |---|---|---|---|---|
  | AUTO_LANDING | neutral | hold | true | false |
  | DROP_IT | neutral | neutral | true | true |
  | RTH | neutral | hold | true | false |
  | NONE | hold | hold | false | false |

  Neutral RPY is 0; neutral throttle is the idle source. Last-good values are
  captured only while the service is inactive. `failsafeRequiresAngleMode()`
  and `failsafeBypassNavigation()` require `active && controlling`.
- Arming/publication: `FAILSAFE_MODE` lives in the flight-mode flags;
  `ARMING_DISABLED_FAILSAFE_SYSTEM` is a service latch set at `LANDED` and
  cleared only in `MONITORING` under the full recovery condition.
  `ARMING_DISABLED_RC_LINK` is the live `failsafeArmingDisabledByRxLink()`
  predicate while disarmed. `failsafeMayRequireNavigationMode()` is true when
  either configured procedure is RTH. MSP, OSD, LED, IBUS and HIL consume the
  service; no second failsafe state exists.
- Live config: `paramChangeCount()` changes trigger `failsafeReset()`; the
  `active` guard keeps a mid-flight write from resetting the chain.

## 5. Error handling

- Invalid configuration: parameter bounds (C1) reject out-of-range writes for
  every failsafe setting; the service assumes `failsafe_procedure` and
  `failsafe_min_distance_procedure` are 0..3 (enum table bounds). Missing
  parameter reads fall back to the built-in defaults; a NULL `paramGet` weak
  hook also leaves defaults in place.
- Missing fix/home/estimate: procedure selection skips the min-distance branch
  and falls back to the configured procedure; `checkGPSFixFailsafe()` returns
  false with no state change. Failsafe never synthesizes a fix and never treats
  communication as a fix.
- `failsafe_mission_delay == -1` and `failsafe_gps_fix_estimation_delay == -1`
  never trigger. `failsafe_gps_fix_estimation_delay` values 0..6 use the 7 s
  minimum.
- `failsafe_off_delay == 0` means no landing timeout and never satisfies
  `failsafeShouldHaveCausedLandingByNow()`.
- `failsafe_stick_motion_threshold == 0` disables the motion requirement.
- `failsafeReset()` while active is refused (state and phase are preserved).
- Missing navigation hooks (NULL weak functions): `navGetMode` absent means
  not a WP mission, `navGetDistanceToHomeSq` absent skips the min-distance
  test, and absent forced-navigation requests leave the phase machine in its
  fallback branches.
- Invalid/stale RX: the RX core owns frame validity and calls the hooks; a
  driver failsafe status may drop an existing link but must not raise one.
- Bad/backwards clock: `elapsedMs()` returns 0 for a non-positive signed
  delta, so a clock glitch cannot trip a timeout or satisfy a deadline.
- NULL arguments: `failsafeApplyControlInput(NULL)` and
  `failsafeUpdateRcCommandValues(NULL)` are no-ops.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | one static `failsafeConfig_t` and one static `failsafeState_t` (order of 100 B); no heap |
| CPU | O(1) per `failsafeUpdateState()` call; one bounded reprocess loop, no per-tick allocation |
| Blocking | none; reads `platformMillis()` and the parameter store, does not read UART or write PWM |

## 7. Tests

- Host: `test_failsafe`, `test_control`, `test_rc_output`, `test_msp_fc`,
  `test_osd`, `test_ibus_telemetry`, `test_rx`, `test_rx_sbus`.
- `test_failsafe` (fake-clock host test) covers enum order; reset/reload of
  periods and last-good throttle; link-hook boundaries and recovery;
  suspend/resume; monitoring gate; disarmed `FAILSAFE_MODE`; DROP/LAND/RTH
  phases; arming latch and `BOXARM`-off monitoring; JustDisarm and motor-stop
  trigger; procedure selection (mission delay, landing/manual emergency, min
  distance); RTH/LANDING fallbacks; control policy per procedure; stick-motion
  sum; GPS estimated-fix failsafe; reset refusal; live config reload.
- Failure: `test_link_hook_boundaries_and_recovery` — at the exact
  `200 ms + 5 x 100 ms` boundary the link stays up at 700 ms and drops only
  after it; recovery behaves symmetrically (699 ms still down, 701 ms up).
- Failure: `test_gps_fix_failsafe_minus_one_never_triggers` and
  `test_procedure_selection_mission_delay_minus_one_never_fires` — a `-1`
  delay never triggers even after 600 s; invalid/missing GPS fix or home
  falls back to the configured procedure
  (`test_procedure_selection_landing_and_manual_emergency_are_none`,
  `test_procedure_selection_min_distance_and_estimated_fix`).
- Failure: `test_gps_fix_failsafe_minimum_delay_and_no_duplicate` — a
  configured delay below 7 s uses the 7 s minimum, and a second tick does not
  duplicate forced RTH; `test_autolanding_has_landed_and_off_delay` — the
  `off_delay == 0` no-timeout path stays in `LANDING` after 600 s.
- Failure: `test_reset_is_refused_while_active` — `failsafeReset()` during
  an active procedure is rejected and state is preserved;
  `test_rth_idle_fallback_switches_to_landing` — missing forced-RTH state
  falls back to `LANDING`.
- Failure: `test_stick_motion_zero_disables_and_sum_is_used` — threshold 0
  disables motion gating and a delta below the configured sum does not
  recover; `test_live_config_change_reloads_while_inactive` verifies a
  parameter change reloads only when inactive.
- Parameter-range rejection for the `PG_FAILSAFE_CONFIG` values is owned by
  C1 (`test_param_defaults` / CLI/MSP validation); `test_failsafe` supplies
  the parameters directly through its host double.

## 8. Acceptance evidence

- Host: the test binaries listed in §7 pass; firmware build `FC_C6_GY87`
  passes.
- Bench: see `docs/fc/evidence/FAILSAFE/`. The 2026-11-13 HIL bench and final
  smoke records confirm the phase machine reaches `LANDED`/disarmed, the
  arming latch clears in monitoring, and `FAILSAFE_MODE` agrees with the MSP
  box packer on the target. Real receiver cable loss, RTH with GNSS/home,
  GNSS estimated-fix timeout and Configurator icon rendering remain pending.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Real receiver cable-loss path (SBUS/CRSF/IBUS) on the target | pending; HIL injection only so far |
| 2 | RTH with a valid GNSS fix/home and forced-RTH state polling on the target | pending |
| 3 | GNSS estimated-fix timeout on a live provider | pending |
| 4 | Configurator icon rendering on a real link | pending |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| O4 | `main/rc/failsafe.c`, `main/rc/failsafe.h`, host doubles and `test_failsafe` | `rc_channels.h`, `config/feature_map.h`, `config/param.h`, `fc/rc_modes.h`, `fc/runtime_config.h`, `nav/nav.h`, `platform.h`, `rx/rx.h` | `test_failsafe`, `test_control`, `test_rc_output`, `test_msp_fc`, `test_osd`, `test_ibus_telemetry`, `test_rx`, `test_rx_sbus` | implemented |
