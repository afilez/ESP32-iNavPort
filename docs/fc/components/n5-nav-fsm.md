# N5 — Navigation State Machine

Status: implemented (host/build; bench pending)
Layer: L4
Milestone: V5
Depends on: N3 (selected fix and position data), N4, O5

## 1. Purpose

Turn position and waypoints into a control setpoint. It never writes PWM and
never changes attitude directly.

## 2. Responsibilities

- States: MANUAL, WP, RTH, LOITER.
- Follow the waypoint list, advance on arrival, loiter after the last.
- RTH towards home.
- Handle GNSS loss and reacquisition.
- Consume the selected fix state (`GPS_FIX` or `GPS_ESTIMATED_FIX`) from N3;
  do not run the estimator or parse a GNSS provider.
- Produce `controlSetpoint_t` for O5.

## 3. Interface

`main/nav/nav.h`:

```c
typedef enum {
    NAV_MANUAL, NAV_WP, NAV_RTH, NAV_LOITER
} navState_t;

bool navInit(void);
bool navSetMode(navState_t mode);
navState_t navGetMode(void);
void navUpdate(const gnssFix_t *fix, const attitudeSnapshot_t *att,
               const baroSample_t *baro, controlSetpoint_t *out);
bool navLoadWaypoints(const waypoint_t *list, uint8_t count);
bool navGetAltitudeTargetCm(int32_t *targetAltCm);
int32_t navWaypointRadiusCm(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `mode` | `navState_t` enum | NAV_MANUAL (0) | NAV_LOITER (3) | one state | TBD: an out-of-range cast is unspecified |
| `count` | `uint8` waypoints | 0 | 15 (`NAV_MAX_WAYPOINTS`) | 1 waypoint | counts above 15 are rejected |
| `fix->latE7` | `int32` E7 degrees | -900000000 | 900000000 | 1e-7 deg | invalid fix: `out->valid = false`, state holds |
| `fix->lonE7` | `int32` E7 degrees | -1800000000 | 1800000000 | 1e-7 deg | as the latitude row |
| `fix->altMm` | `int32` mm | -2147483648 | 2147483647 | 1 mm | invalid fix: output invalid |
| `fix->speedCms` | `int32` cm/s | 0 | 2147483647 | 1 cm/s | input only; feeds the look-ahead floor `MAX(velXY, 100 cm/s)` |
| `fix->courseCdeg` | `int32` centidegrees | 0 | 35999 | 0.01 deg | input only; wrap normalised by N1 |
| `fix->timestampMs` | `uint32` ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (49.7 days) |
| `att->rollCentideg` | `int32` centidegrees | -18000 | 18000 | 0.01 deg | input only |
| `att->pitchCentideg` | `int32` centidegrees | -9000 | 9000 | 0.01 deg | input only; iNav nose-down positive |
| `att->yawCentideg` | `int32` centidegrees | 0 | 35999 | 0.01 deg | input only; wrap normalised by M4 |
| `att->timestampMs` | `uint32` ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (49.7 days) |
| `baro->pressurePa` | `int32` Pa | -2147483648 | 2147483647 | 1 Pa | input only; the physical range is S2's contract |
| `baro->timestampMs` | `uint32` ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (49.7 days) |
| `out->rollDeg` | `q16_t` Q16.16 deg | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 deg | saturates at +-32768 deg |
| `out->pitchDeg` | `q16_t` Q16.16 deg | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 deg | saturates at +-32768 deg; iNav nose-down positive, so climb/glide/flare values are negated at this boundary |
| `out->yawRateDps` | `q16_t` Q16.16 deg/s | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 deg/s | saturates at +-32768 deg/s |
| `out->throttle` | `q16_t` Q16.16 | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 | saturates at the Q16.16 limits |
| `out->valid` | `bool` | 0 | 1 | - | no arithmetic; set from fix validity and state |
| `navGetAltitudeTargetCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | relative to home; false when the state has no target |

## 4. Behaviour

- MANUAL: `out->valid = false`, O5 keeps manual control.
- WP: the heading command comes from iNav's fixed-wing position controller, not
  from a direct bearing:
  1. a **virtual look-ahead target** is placed on the line to the active
     waypoint at `trackingPeriod * MAX(velXY, 100 cm/s)` — the forward velocity
     is floored at 1 m/s, so the target never collapses onto the aircraft when
     ground speed is low (`navigation/navigation_fixedwing.c:274`, `:342-343`);
  2. the heading error is the bearing to that virtual target against **course
     over ground**, not against the waypoint bearing
     (`navigation/navigation_fixedwing.c:405`, `:458`);
  3. cross-track correction is **gated**, not unconditional:
     - `nav_fw_wp_tracking_accuracy` must be non-zero; the default is 0, which
       disables the whole correction (`src/main/fc/settings.yaml:2575-2580`);
     - no circular loiter may be active (`!needToCalculateCircularLoiter`);
     - the bearing to the virtual target must be within 90 degrees of course
       over ground, or the waypoint closer than 10 m;
     - the absolute cross-track error must exceed the
       `nav_fw_wp_tracking_accuracy` deadband (metres converted to centimetres).
     Only then is the virtual bearing adjusted toward the course line, limited
     by `nav_fw_wp_tracking_max_angle` (default 60 deg, valid 30..80) and by a
     convergence rate of `crossTrackError / 3 s`, floored at 50 cm/s and capped
     at `velXY * sin(max_angle)`
     (`navigation/navigation_fixedwing.c:420-450`;
     `src/main/fc/settings.yaml:2575-2586`).
  The desired altitude follows iNav's leg profile: the altitude captured on
  waypoint entry ramps linearly to the waypoint altitude over the last 90% of
  the leg.
- Arrival: advance at `nav_wp_radius` (cm), or when the bearing to the
  waypoint has deviated more than 100 degrees from the leg's initial bearing
  (iNav `isWaypointReached()`, `navigation/navigation.c:2852-2875`; no
  turn-smoothing 60-degree variant).  After the last waypoint, switch to
  LOITER.  `nav_wp_enforce_altitude > 0` holds the active waypoint and
  commands its altitude until the aircraft is within that tolerance.
- Mission actions (`navigation/navigation.c:1857-1910`, `:1940-2000`,
  `:2826-2835`):
  - `WAYPOINT`: fly to the point, then advance.
  - `HOLD_TIME`: on arrival hold the active waypoint and its altitude for
    `p1` seconds, then advance.  The timer starts once per arrival.
  - `JUMP`: `p1` is the 0-based target mission index, `p2` the repeat count
    (`-1` infinite, `0` none).  `p3` is the project's user-flag field and is
    never used as the counter.  Self and out-of-range targets are skipped
    instead of looping (project guard).
  - `RTH`: switch to `NAV_RTH`.
  - `LAND`: existing fixed-wing autoland path.
  - `SET_HEAD` / `SET_POI`: iNav applies these only in `MULTIROTOR` state;
    this fixed-wing target has no multicopter heading/POI state, so the
    waypoint is skipped.
  Jump and hold state is dropped on `navLoadWaypoints()`, on a mode change,
  and when `waypointMissionGeneration()` reports a mission edit
  (`waypointClear()`/`waypointSet()` from the CLI/MSP loaders).
- RTH: target home; on arrival, LOITER.  The desired altitude comes from the
  iNav RTH phase target.
- LOITER: a circular hold, not a direct heading to the centre. The centre is the
  hold position; a circular target is only computed when the aircraft is inside
  angular visibility (distance <= `nav_fw_loiter_radius / tan 15 deg` and more
  than 50 cm away) or the state has `NAV_CTL_HOLD`
  (`navigation/navigation_fixedwing.c:284-288`). The target sits on the circle
  at **45 degrees** ahead of the bearing to the centre, on the turn-direction
  side: `loiterAngle = atan2(-posErrorY, -posErrorX) +
  loiterTurnDirection * 45 deg` (`navigation/navigation_fixedwing.c:331-334`),
  and the look-ahead point is then rebuilt from that target
  (`:342-343`). `nav_fw_loiter_radius` default 7500 cm
  (`src/main/fc/settings.yaml:2931-2936`). A non-RTH loiter holds the altitude
  captured when the mode was entered, an RTH loiter keeps the RTH phase target.
- GNSS loss > 1 s: WP -> RTH.  N3 keeps the horizontal position valid by dead
  reckoning, so N5 continues to build a valid output while the time since the
  last valid fix is within `nav_position_timeout` seconds.
- When that timeout expires and `nav_position_timeout` is nonzero, N5 calls
  `navEmergencyLandingRequest(NAV_EMERG_CAUSE_FAILSAFE)` once, latches
  `s_forcedEmergLanding`, and runs the existing emergency output path
  (iNav 8.0 `navigation.c:1496`, `:2601-2615`).  `nav_position_timeout = 0`
  disables this transition.
- The selected fix and estimated-fix state come from N3; N5 does not create
  either.
- There is no low-speed heading-source switch: the heading error is always
  taken against course over ground (`navigation/navigation_fixedwing.c:458`).
  iNav has one 3 m/s test, and it gates the whole position/altitude controller
  behind the compile-time flag `NAV_FW_LIMIT_MIN_FLY_VELOCITY`
  (`navigation/navigation_fixedwing.c:67` commented out, `:838-841`); it is
  disabled by default and is not a bearing fallback.
- `out->valid` is true when the state is not MANUAL and either the fix is
  fresh or N3 still has a dead-reckoned position inside the position timeout.

References: `navigation/navigation_fixedwing.c:67`, `:274`, `:284-288`,
`:331-334`, `:342-343`, `:405`, `:420-450`, `:458`, `:838-841`;
`src/main/fc/settings.yaml:2575-2586`, `:2931-2936`.

## 5. Error handling

- Empty waypoint list: WP rejected, stays MANUAL.
- Invalid fix inside the position timeout: state holds, output stays valid on
  the dead-reckoned position.  After the timeout the forced emergency landing
  takes over (unless `nav_position_timeout = 0`); O4 may raise `navFault`.
- Attitude invalid: output invalid.
- Altitude unavailable: climb command zero.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | state plus waypoint index < 64 B |
| CPU | < 2% at 10 Hz |
| Deadline | 100 ms |

## 7. Tests

- `test_nav`: every transition, radius arrival, passed-by arrival,
  HOLD_TIME timing, JUMP target/repeat/zero/infinite and self-jump guard,
  RTH action, SET_HEAD/SET_POI skip, last waypoint, RTH, GNSS loss inside
  the position timeout, emergency landing after it,
  `nav_position_timeout = 0`, reacquisition, empty list.
- SIL: four-waypoint mission, cross-track < 10 m; RTH < 15 m (acceptance
  tolerance; arrival itself uses `nav_wp_radius`).
- Timeout behaviour.
- Failure: `navLoadWaypoints(NULL, 0)` returns false and `navSetMode(NAV_WP)`
  leaves the state MANUAL with `out->valid = false`.
- Failure: invalid fix (`fix->valid = false`) inside the position timeout:
  state holds, `out->valid = true` from dead reckoning.
- Failure: GNSS loss past 1 s then past `nav_position_timeout`: WP -> RTH,
  then forced emergency landing with `NAV_EMERG_CAUSE_FAILSAFE`; there is no
  30 s RTH -> LOITER rule.  With `nav_position_timeout = 0` the state stays in
  RTH and no emergency landing is requested; reacquisition recovers output.

## 8. Acceptance evidence

Test output, SIL mission/RTH plots, flight log.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Waypoint radius | `nav_wp_radius`, default 100 cm |
| 2 | Loiter radius | `nav_fw_loiter_radius` default 7500 cm |
| 3 | Altitude source in WP | waypoint altitude, linear over the last 90% |
| 4 | Out-of-range mode or waypoint count: reject (return false) or clamp | TBD |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| N5a | state machine, MANUAL/WP, arrival, waypoint advance | `position.h`, `waypoint.h`, `setpoint.h` | `test_nav` transitions | 240 |
| N5b | RTH, LOITER, GNSS loss and timeout, output validity | N5a header, `position.h`, `waypoint.h` | SIL mission and RTH | 260 |

## 11. 2026-11-17 changes

- SEND_TO is an internal FSM phase (`navSendToPhase_t`, `navSendToTarget()`),
  not a `navState_t`. `navSetMode()` still accepts exactly
  `NAV_MANUAL/WP/RTH/LOITER`.
- `navSendToActivate()` sets only the phase and the start time. The caller
  owns `lockSticks`/`lockStickTimeMs`, matching official `activateSendTo()`,
  which leaves the lock fields untouched.
- Forced pos-hold captures the current altitude (`navHoldCurrentAltitude()`),
  so leaving the hold keeps the altitude target instead of dropping it.
- `navGetForcedRthState()` exposes the forced-RTH state to the runtime-flag
  publisher in `fc_main.c`.
