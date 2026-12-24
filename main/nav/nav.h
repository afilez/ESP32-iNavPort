/*
 * N5 - navigation state machine.
 *
 * Contract: docs/fc/components/n5-nav-fsm.md sections 3, 4 and 5.
 *
 * Turns the local position (N3) and the waypoint list (N4) into one
 * controlSetpoint_t for the control service. It never writes PWM and never
 * changes the attitude directly.
 *
 * States follow section 2 exactly: MANUAL, WP, RTH and LOITER. MANUAL leaves
 * the control service in charge. WP follows the active waypoint and advances
 * on arrival; the last waypoint switches to LOITER. RTH targets home (the
 * local origin, north/east = 0) and switches to LOITER on arrival.
 *
 * GNSS loss (a valid fix older than 1 s) moves WP to RTH.  While N3 can
 * dead-reckon the position within nav_position_timeout seconds the state keeps
 * producing output; when that timeout expires (and the parameter is nonzero)
 * the forced emergency-landing controller takes over.  nav_position_timeout=0
 * disables the emergency transition.  Output stays invalid while no usable
 * position or attitude is available.  Reacquisition makes the output valid
 * again in the current state.
 *
 * Units: positions and waypoints are centimetres, headings centidegrees,
 * setpoint angles Q16.16 degrees and rates Q16.16 degrees per second. All
 * arithmetic is integer; no float or double is used.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "attitude/attitude.h"
#include "control/setpoint.h"
#include "nav/fw_autoland.h"
#include "nav/nmea.h"
#include "nav/waypoint.h"
#include "sensors/bmp180.h"

#define NAV_GNSS_LOSS_MS       1000U

typedef enum {
    NAV_MANUAL,
    NAV_WP,
    NAV_RTH,
    NAV_LOITER
} navState_t;

/*
 * iNav 8.0 RTH FSM phases (navigation.c:576-740): the state machine enters
 * RTH_INITIALIZE, then RTH_CLIMB_TO_SAFE_ALT or directly RTH_HEAD_HOME, then
 * RTH_LOITER_PRIOR_TO_LANDING and RTH_LANDING.  This project keeps the public
 * mode as NAV_RTH/NAV_LOITER and exposes the altitude-flow phase separately.
 * LANDING follows navOnEnteringState_NAV_STATE_RTH_LANDING
 * (navigation.c:1803-1880): a fixed wing hands over to FW autoland when the
 * safehome approach is configured (navigation.c:1826-1857), otherwise it
 * descends towards the RTH_HOME_FINAL_LAND elevation.  FINISHED is
 * RTH_FINISHING/RTH_FINISHED (navigation.c:1883-1905), entered on
 * STATE(LANDING_DETECTED).
 */
typedef enum {
    NAV_RTH_PHASE_IDLE = 0,
    NAV_RTH_PHASE_INITIALIZE,
    NAV_RTH_PHASE_CLIMB,
    NAV_RTH_PHASE_HEAD_HOME,
    NAV_RTH_PHASE_LOITER,
    NAV_RTH_PHASE_LANDING,
    NAV_RTH_PHASE_FINISHED
} navRthPhase_t;

/*
 * iNav 8.0 NAV_STATE_SEND_TO_INITALIZE / _IN_PROGESS / _FINISHED
 * (navigation.c:1196-1245, 2567-2635).  SEND_TO is activated only by the
 * internal fence actions; it is an internal FSM phase, never a navState_t and
 * never selectable through navSetMode().  The official misspelling
 * "INITALIZE" is not copied here because this enum is a project surface.
 */
typedef enum {
    SEND_TO_IDLE = 0,
    SEND_TO_INITIALIZE,
    SEND_TO_IN_PROGRESS,
    SEND_TO_FINISHED
} navSendToPhase_t;

/*
 * iNav 8.0 posControl.sendTo (navigation_private.h "sendTo" block): the
 * target the internal action state machine fills in before it calls
 * navSendToActivate().  Positions are local centimetres (northCm/eastCm),
 * altCm is centimetres above home (positive up), ranges are centimetres and
 * lockStickTimeMs is milliseconds.
 */
typedef struct navSendToState_s {
    int32_t northCm;
    int32_t eastCm;
    int32_t altCm;
    bool lockSticks;
    uint32_t lockStickTimeMs;
    int32_t targetRangeCm;
    int32_t altitudeTargetRangeCm;
} navSendToState_t;

/*
 * iNav 8.0 navigation_private.h:280-282, exact names and order.  The three
 * states are only meaningful while navEmergencyLandingActive() is true.
 */
typedef enum {
    NAV_STATE_EMERGENCY_LANDING_INITIALIZE = 0,
    NAV_STATE_EMERGENCY_LANDING_IN_PROGRESS,
    NAV_STATE_EMERGENCY_LANDING_FINISHED
} navEmergencyLandingState_t;

/* iNav navigation_private.h: activation cause.  PROJECT_INTEGRATION name. */
typedef enum {
    NAV_EMERG_CAUSE_NONE = 0,
    NAV_EMERG_CAUSE_MANUAL,
    NAV_EMERG_CAUSE_RTH,
    NAV_EMERG_CAUSE_FAILSAFE
} navEmergencyCause_e;

/* iNav flight/failsafe.h:128-139. */
typedef enum {
    RTH_IDLE = 0,
    RTH_IN_PROGRESS,
    RTH_HAS_LANDED
} rthState_e;

typedef enum {
    EMERG_LAND_IDLE = 0,
    EMERG_LAND_IN_PROGRESS,
    EMERG_LAND_HAS_LANDED
} emergLandState_e;

bool navInit(void);

/* iNav navigation.c:4457-4460: GNSS fix, local position and home all valid. */
bool navigationPositionEstimateIsHealthy(void);

/*
 * iNav navigation.c:4462-4481.  True when a configured navigation mode (or an
 * RTH failsafe procedure) needs a healthy estimate and none is available.  The
 * iNav default nav_extra_arming_safety = ALLOW_BYPASS lets a high yaw stick
 * bypass the block.
 */
bool navigationIsBlockingArming(void);

/* iNav navigation.c:4466-4480 navArmingBlocker_e bits, reduced to what this
 * build can report. */
#define NAV_ARMING_BLOCKER_MISSING_GPS_FIX (1u << 0)
/* navigation.h:295 NAV_ARMING_BLOCKER_FIRST_WAYPOINT_TOO_FAR. */
#define NAV_ARMING_BLOCKER_FIRST_WAYPOINT_TOO_FAR (1u << 1)
/* navigation.h:294 NAV_ARMING_BLOCKER_NAV_IS_ALREADY_ACTIVE. */
#define NAV_ARMING_BLOCKER_NAV_IS_ALREADY_ACTIVE (1u << 2)

/*
 * Bitmask form of the arming gate.  Zero when no navigation mode is configured
 * and failsafe cannot require one, when the position estimate is healthy, or
 * when the high-yaw bypass applies; otherwise the missing-GPS-fix bit.
 */
uint32_t navArmingBlockerMask(void);

/*
 * Select a state. NAV_WP is rejected while the waypoint list is empty; the
 * state then stays MANUAL and false is returned. An out-of-range enum is
 * rejected. RTH and LOITER are accepted without a mission.
 */
bool navSetMode(navState_t mode);
navState_t navGetMode(void);

/*
 * One 10 Hz navigation step. `fix` may be NULL or invalid; `att` and `baro`
 * may be NULL. `out` is always written: fields are cleared and `valid` is set
 * only when the fix and attitude are fresh and the state is not MANUAL.
 *
 * The fix is forwarded to N3 so the local position is current.  The desired
 * altitude of the active state is exposed through navGetAltitudeTargetCm()
 * and consumed by the fixed-wing altitude controller in the housekeeping slot.
 */
void navUpdate(const gnssFix_t *fix, const attitudeSnapshot_t *att,
               controlSetpoint_t *out);

/*
 * Replace the mission. NULL is rejected, including NULL with count 0
 * (section 7). A non-NULL empty list clears the mission. Loading a mission
 * resets the leg origin to home and puts a WP state back to MANUAL when the
 * list becomes empty.
 */
bool navLoadWaypoints(const waypoint_t *list, uint8_t count);

/*
 * RTH altitude flow.  Returns true while an RTH flow owns the navigation mode
 * and a target is available (climb, head-home, home-loiter or landing).  The
 * target is centimetres above home, computed with iNav's nav_rth_alt_mode and
 * nav_rth_home_altitude rules (navigation.c:2898-2960, 1590-1697).
 */
bool navRthGetAltitudeTarget(int32_t *targetAltCm);
navRthPhase_t navRthGetPhase(void);

/*
 * navigation.c:1868-1876: the no-approach RTH landing ramp.  Returns a
 * positive descent speed for an altitude above home.
 */
int32_t navRthLandingDescentRateCmS(int32_t altitudeCm);

/*
 * True only on the no-approach RTH landing path: RTH active, LANDING phase,
 * FW autoland not active.  Reports the positive descent speed stored by the
 * last navUpdate(); the caller feeds -rate to the climb controller.
 */
bool navGetLandingDescentRateCmS(int32_t *descentCms);

/*
 * iNav posControl.desiredState.pos.z for the active navigation state.  RTH
 * returns the RTH phase target; NAV_WP returns the leg altitude profile; a
 * non-RTH NAV_LOITER returns the altitude captured at entry.  False means the
 * current state has no altitude target (MANUAL) or none has been captured.
 */
bool navGetAltitudeTargetCm(int32_t *targetAltCm);

/* navigation.c:3674-3689: nav_max_altitude clamps a climb-rate request.
 * RTH and waypoint-enforced altitude are exempt.  Returns climbCms
 * unchanged when the limit is off or does not apply. */
int32_t navLimitClimbRateCms(int32_t climbCms, int32_t currentAltCm);

/* iNav nav_wp_radius in centimetres (default 100). */
int32_t navWaypointRadiusCm(void);

/* Live bound values owned by nav.c for fw_autoland. */
uint16_t navWpEnforceAltitudeCm(void);
uint16_t navFwLoiterRadiusCm(void);

/*
 * P10 fixed-wing autoland outputs.  The landing stages reuse the 8.1 altitude
 * controller (target altitude), the 8.2 throttle composition (land clamp) and
 * the 8.3 position controller (target heading) instead of owning a second
 * controller.
 */
fwAutolandStage_t navAutolandGetStage(void);
fwAutolandState_t navAutolandSubState(void);
bool navAutolandAltitudeTarget(int32_t *targetAltCm, bool *holdCurrent);
bool navAutolandPitchOverride(int16_t *pitchDdeg);
/*
 * iNav NAV_CTL_LAND request consumed as the fixed-wing throttle land clamp
 * (navigation_fixedwing.c:637-648).  True in the autoland land sub-states and
 * in the RTH landing phase (navigation.c:708).
 */
bool navAutolandLandThrottle(void);
/*
 * Persistent iNav NAV_MOTOR_STOP_OR_IDLE latch after STATE(LANDING_DETECTED).
 * This tree has no LANDING_DETECTED state bit, so the latch is cleared by a
 * mode change, a mission load or a new autoland start.
 */
bool navAutolandThrottleIdleLatched(void);
int32_t navAutolandLandingDirectionCdeg(void);
int32_t navAutolandApproachLengthCm(void);

/*
 * P10 emergency landing, iNav's activateForcedEmergLanding() /
 * abortForcedEmergLanding() external event pair.  Request enters the iNav
 * INITIALIZE state; the FSM advances to IN_PROGRESS on the next navigation
 * step and to FINISHED on the STATE(LANDING_DETECTED) event.
 */
void navEmergencyLandingRequest(navEmergencyCause_e cause);
void navEmergencyLandingAbort(void);
bool navEmergencyLandingActive(void);
bool navManualEmergLandingActive(void);
navEmergencyCause_e navEmergencyLandingCause(void);
navEmergencyLandingState_t navEmergencyLandingGetState(void);
void navEmergencyLandingSetLandingDetected(bool detected);

/*
 * iNav navigation.c:4821-4887 forced-navigation entry points.  The forced
 * flags distinguish a pilot RTH/emergency request from the failsafe request;
 * the state getters are what failsafe polls.
 */
void navActivateForcedRth(void);
void navAbortForcedRth(void);
rthState_e navGetForcedRthState(void);
void navActivateForcedEmergLanding(void);
void navAbortForcedEmergLanding(void);
emergLandState_e navGetForcedEmergLandingState(void);

/*
 * iNav navigation.c:5097-5122 internal "send to" / forced position hold entry
 * points.  They are called only by the internal action state machine, never by
 * a user mode selector: the send-to target lives in the internal FSM and
 * navSetMode() keeps accepting exactly NAV_MANUAL/NAV_WP/NAV_RTH/NAV_LOITER.
 *
 * navSendToTarget() returns the mutable target the caller fills in before
 * navSendToActivate() (iNav writes posControl.sendTo fields directly).
 * navSendToIsActive() is iNav posControl.flags.sendToActive: the internal
 * action state machine ends its action when this goes false.
 * navSendToGetPhase() keeps reporting SEND_TO_FINISHED after arrival, exactly
 * as iNav stays in NAV_STATE_SEND_TO_FINISHED until a new event; IDLE is the
 * never-activated / aborted phase.
 */
navSendToState_t *navSendToTarget(void);
void navSendToActivate(void);
void navSendToAbort(void);
bool navSendToIsActive(void);
navSendToPhase_t navSendToGetPhase(void);
void navForcedPosHoldActivate(void);
void navForcedPosHoldAbort(void);
bool navForcedPosHoldActive(void);

/*
 * iNav endFenceAction() ends an action with
 * setDesiredPosition(&posControl.sendTo.targetPos, 0, NAV_POS_UPDATE_Z) when
 * the pilot's box is ALTHOLD.  The project equivalent re-captures the active
 * mode's altitude target from the actual position (NAV_LOITER entry value and
 * the NAV_WP desired altitude).
 */
void navHoldCurrentAltitude(void);

/*
 * iNav STATE(NAV_MOTOR_STOP_OR_IDLE) equivalent.  This tree has no motor-stop
 * box, so the persistent autoland idle latch is the single producer.
 */
bool navMotorStopOrIdleRequested(void);

/*
 * Distance from the current local position to the captured origin, squared and
 * saturated.  False when the position is unusable.  The failsafe minimum
 * distance procedure compares against failsafe_min_distance squared.
 */
bool navGetDistanceToHomeSq(uint32_t *distanceSqCm2);
