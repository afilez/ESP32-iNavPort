/*
 * N5 - navigation state machine.
 *
 * Contract: docs/fc/components/n5-nav-fsm.md sections 3, 4 and 5.
 * All arithmetic is integer; headings wrap in 0..35999 centidegrees.
 */

#include "nav/nav.h"

#include "config/param.h"
#include "sensors/battery.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "nav/alt_hold.h"
#include "nav/fw_altitude.h"
#include "nav/fw_position.h"
#include "nav/wind_estimator.h"
#include "rc/failsafe.h"

#include <stddef.h>
#include <string.h>

#include "fixed.h"
#include "nav/alt_estimator.h"
#include "nav/position.h"
#include "platform.h"

#pragma weak windEstimatorValid
#pragma weak windEstimatorHorizontalSpeed

/*
 * Reduced host targets link N5 without the RC-mode table, the failsafe
 * configuration or the receiver service.  Every access below is guarded so the
 * navigation library still links there; the firmware always provides all
 * three.
 */
extern modeActivationCondition_t
    modeActivationConditions[MAX_MODE_ACTIVATION_CONDITION_COUNT]
        __attribute__((weak));
extern uint16_t rxGetChannelValue(uint8_t channel) __attribute__((weak));
extern bool failsafeMayRequireNavigationMode(void) __attribute__((weak));
extern const batteryProfile_t *currentBatteryProfile(void) __attribute__((weak));

/* iNav navigation.c:4798-4801 loads the stored mission during navigationInit
 * when nav_wp_load_on_boot is ON.  Reduced host targets do not link the
 * mission service. */
extern bool loadNonVolatileWaypointList(bool clearIfLoaded)
    __attribute__((weak));

/* iNav rc_controls.h:95 YAW_HI; project criterion is the same stick window. */
#define NAV_YAW_HIGH_US 1750u

#define NAV_CDEG_PER_REV      36000L
#define NAV_CDEG_HALF_REV     18000L
#define NAV_LOW_SPEED_CMS     300

#define NAV_CROSS_TRACK_GAIN  2L              /* cdeg per cm of cross-track */
#define NAV_CROSS_TRACK_LIMIT 9000L
#define NAV_LOITER_GAIN       1L
#define NAV_LOITER_LIMIT      9000L
#define NAV_LOITER_INNER_CM   100L
#define NAV_LOITER_DIRECT_CM  2000L

#define NAV_CRUISE_THROTTLE_Q15 ((q15_t)16384)

/*
 * iNav 8.0 navigation.h:136-145, 147-149, 164-167, 190-193.  The names and
 * values are iNav's enums; the parameter table stores the enum index.
 */
typedef enum {
    NAV_RTH_NO_ALT = 0,
    NAV_RTH_EXTRA_ALT = 1,
    NAV_RTH_CONST_ALT = 2,
    NAV_RTH_MAX_ALT = 3,
    NAV_RTH_AT_LEAST_ALT = 4
} navRthAltMode_e;

typedef enum {
    NAV_RTH_CLIMB_OFF = 0,
    NAV_RTH_CLIMB_ON = 1,
    NAV_RTH_CLIMB_ON_FW_SPIRAL = 2
} navRthClimbFirst_e;

typedef enum {
    NAV_RTH_CLIMB_STAGE_AT_LEAST = 0,
    NAV_RTH_CLIMB_STAGE_EXTRA = 1
} navRthClimbStageMode_e;

typedef enum {
    NAV_RTH_ALLOW_LANDING_NEVER = 0,
    NAV_RTH_ALLOW_LANDING_ALWAYS = 1,
    NAV_RTH_ALLOW_LANDING_FS_ONLY = 2
} navRTHAllowLanding_e;

/* navigation.c:77-84: same margins for the fixed-wing climb hand-off. */
#define NAV_RTH_CLIMB_MARGIN_MIN_CM 100
#define NAV_RTH_CLIMB_MARGIN_PERCENT 15
#define NAV_RTH_MAX_PARAM_CM 65000
#define NAV_RTH_MAX_LINEAR_START_DISTANCE_M 10000

static navState_t s_mode;
static bool s_initialized;
static bool s_lossActive;
static bool s_positionEverValid;
static waypoint_t s_home;
static waypoint_t s_prevWp;
static waypoint_t s_loiterCenter;
static int32_t s_lastHeadingCdeg;
static bool s_haveHeading;
static bool s_autolandActive;
static fwAutolandOutput_t s_autolandOutput;
static bool s_autolandIdleLatched;

/* WP altitude flow, iNav navigation.c:1918-1940 and 2011-2022. */
static int32_t s_wpInitialAltCm;
static int32_t s_wpInitialDistanceCm;
static int32_t s_wpDesiredAltCm;
static uint16_t s_wpSegmentIndex;
static bool s_wpSegmentValid;
static bool s_wpAltValid;
static bool s_wpAltHold;

/* iNav ALTHOLD/POSHOLD/WP-finished altitude target at loiter entry. */
static int32_t s_loiterAltCm;
static bool s_loiterAltValid;

static bool s_emergencyActive;
static navEmergencyLandingState_t s_emergencyState;
static navEmergencyCause_e s_emergencyCause;
static bool s_manualEmergLandActive;
static bool s_forcedEmergLanding;
static bool s_forcedRth;
static waypoint_t s_emergencyHold;
static bool s_emergencyHoldSet;

/*
 * RTH altitude flow.  iNav keeps these in posControl.rthState and recomputes
 * them from the live altitude (navigation.c:2898-2960, 1590-1697).
 */
static bool s_rthActive;
static navRthPhase_t s_rthPhase;
static int32_t s_rthInitialAltCm;
static int32_t s_rthFinalAltCm;
static int32_t s_rthClimbStageAltCm;
static int32_t s_rthInitialDistanceCm;
static int32_t s_rthHomeAltitudeCm;
static int32_t s_rthLinearStartDistanceCm;
static bool s_rthLinearDescent;
static int32_t s_rthMaxAltCm;
static int32_t s_rthLastDistanceCm;
static bool s_rthAbortLatched;
static uint32_t s_rthOverrideHoldStartMs[2];
static waypoint_t s_rthClimbCenter;
static bool s_rthClimbCenterSet;

static int32_t navParamOr(const char *name, int32_t fallback)
{
    int32_t value;

    if (paramGet(name, &value)) {
        return value;
    }
    return fallback;
}

static int32_t navParamCm(const char *name, int32_t fallback)
{
    int32_t value = navParamOr(name, fallback);

    if (value < 0) {
        return 0;
    }
    if (value > NAV_RTH_MAX_PARAM_CM) {
        return NAV_RTH_MAX_PARAM_CM;
    }
    return value;
}

static int32_t navNormalizeCdeg(int32_t cdeg)
{
    cdeg %= NAV_CDEG_PER_REV;
    if (cdeg < 0) {
        cdeg += NAV_CDEG_PER_REV;
    }
    return cdeg;
}

static int32_t navClampI32(int32_t value, int32_t limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

static void navClearOutput(controlSetpoint_t *out)
{
    memset(out, 0, sizeof(*out));
}

static void navSyncHome(void)
{
    int32_t latE7;
    int32_t lonE7;

    if (!positionGetOrigin(&latE7, &lonE7)) {
        return;
    }
    s_home.lat = latE7;
    s_home.lon = lonE7;
    s_home.alt = 0;
    s_home.action = NAV_WP_ACTION_WAYPOINT;
    s_home.flag = NAV_WP_FLAG_HOME;
    waypointSetHome(&s_home);
}

static int32_t navAbsI32(int32_t value)
{
    return value < 0 ? -value : value;
}

int32_t navWaypointRadiusCm(void)
{
    return navParamCm("nav_wp_radius", 100);
}

static bool navWaypointReached(const position_t *pos,
                               const waypoint_t *wp)
{
    return waypointReachedCm(pos, wp, navWaypointRadiusCm());
}

static void navEnterLoiterAt(const waypoint_t *center, int32_t altCm,
                             bool haveAltitude)
{
    s_mode = NAV_LOITER;
    if (center != NULL) {
        s_loiterCenter = *center;
    }
    s_loiterCenter.alt = altCm;
    s_loiterAltCm = altCm;
    s_loiterAltValid = haveAltitude;
}

static void navEnterLoiter(const waypoint_t *center)
{
    const position_t *pos = positionGet();
    const bool haveAltitude = pos != NULL && pos->valid;

    navEnterLoiterAt(center, haveAltitude ? pos->altMm / 10 : 0,
                     haveAltitude);
}

/*
 * iNav calculateAndSetActiveWaypoint()/WAYPOINT_PRE_ACTION captures the
 * current altitude and leg distance when the active waypoint is entered.
 */
static void navCaptureWpSegment(const position_t *pos)
{
    const waypoint_t *wp = waypointActive();

    s_wpAltHold = false;
    if (pos == NULL || !pos->valid || wp == NULL) {
        s_wpSegmentValid = false;
        s_wpAltValid = false;
        return;
    }
    s_wpInitialAltCm = pos->altMm / 10;
    s_wpInitialDistanceCm = waypointDistanceCm(pos, wp);
    s_wpDesiredAltCm = s_wpInitialAltCm;
    s_wpSegmentIndex = waypointActiveIndex();
    s_wpSegmentValid = true;
    s_wpAltValid = true;
}

static bool navWpAltitudeReached(const position_t *pos,
                                 const waypoint_t *wp)
{
    const int32_t tolerance = navParamCm("nav_wp_enforce_altitude", 0);

    if (tolerance <= 0 || pos == NULL || !pos->valid || wp == NULL) {
        return false;
    }
    return navAbsI32(pos->altMm / 10 - wp->alt) < tolerance;
}

/*
 * iNav navigation.c:1918-1940: during the last 90% of the leg the desired Z
 * moves linearly from the entry altitude to the waypoint altitude.
 */
static void navUpdateWpAltitude(const position_t *pos)
{
    const waypoint_t *wp = waypointActive();
    int32_t distanceCm;
    int32_t lowerCm;
    int32_t desiredCm;

    if (pos == NULL || !pos->valid || wp == NULL) {
        s_wpAltValid = false;
        return;
    }
    if (s_wpAltHold) {
        s_wpDesiredAltCm = wp->alt;
        s_wpAltValid = true;
        return;
    }
    if (s_wpInitialDistanceCm <= 0) {
        s_wpDesiredAltCm = wp->alt;
        s_wpAltValid = true;
        return;
    }

    distanceCm = waypointDistanceCm(pos, wp);
    lowerCm = s_wpInitialDistanceCm / 10;
    if (distanceCm >= s_wpInitialDistanceCm) {
        desiredCm = s_wpInitialAltCm;
    } else if (distanceCm <= lowerCm) {
        desiredCm = wp->alt;
    } else {
        const int64_t span = s_wpInitialDistanceCm - lowerCm;
        const int64_t travelled = s_wpInitialDistanceCm - distanceCm;

        desiredCm = (int32_t)(
            s_wpInitialAltCm +
            ((int64_t)(wp->alt - s_wpInitialAltCm) * travelled) / span);
    }
    s_wpDesiredAltCm = desiredCm;
    s_wpAltValid = true;
}

static void navRthReset(void)
{
    s_rthActive = true;
    s_rthPhase = NAV_RTH_PHASE_INITIALIZE;
    s_rthInitialAltCm = 0;
    s_rthFinalAltCm = 0;
    s_rthClimbStageAltCm = 0;
    s_rthInitialDistanceCm = 0;
    s_rthHomeAltitudeCm = 0;
    s_rthLinearStartDistanceCm = 0;
    s_rthLinearDescent = false;
    s_rthLastDistanceCm = 0;
    s_rthAbortLatched = false;
    s_rthOverrideHoldStartMs[0] = 0U;
    s_rthOverrideHoldStartMs[1] = 0U;
    s_rthClimbCenterSet = false;
}

static void navEnterRth(void)
{
    s_mode = NAV_RTH;
    navRthReset();
}

static void navHandleLoss(void)
{
    if (s_autolandActive) {
        s_autolandActive = false;
        fwAutolandReset();
    }
    if (!s_lossActive) {
        s_lossActive = true;
        fwPositionReset();
    }

    if (s_mode == NAV_WP) {
        navEnterRth();
    }
}

static int32_t navLoiterHeadingAround(const position_t *pos,
                                      const waypoint_t *center)
{
    int32_t distanceCm = waypointDistanceCm(pos, center);
    int32_t bearing = waypointBearingCdeg(pos, center);
    int32_t radiusCm = navParamCm("nav_fw_loiter_radius", 7500);
    int32_t heading;
    int32_t radialCm;
    int32_t correction;

    if (distanceCm < NAV_LOITER_INNER_CM) {
        return s_haveHeading ? s_lastHeadingCdeg : 0;
    }
    if (distanceCm > radiusCm + NAV_LOITER_DIRECT_CM) {
        return bearing;
    }

    heading = navNormalizeCdeg(bearing + 9000L);
    radialCm = distanceCm - radiusCm;
    correction = navClampI32(radialCm * NAV_LOITER_GAIN, NAV_LOITER_LIMIT);
    return navNormalizeCdeg(heading - correction);
}

static int32_t navLoiterHeading(const position_t *pos)
{
    return navLoiterHeadingAround(pos, &s_loiterCenter);
}

/*
 * iNav navigation.c:2898-2960 updateDesiredRTHAltitude().  Home altitude is
 * zero in the local frame because N3 subtracts the origin altitude.
 */
static void navRthInitialize(const position_t *pos, const gnssFix_t *fix)
{
    const int32_t homeAltCm = 0;
    int32_t currentAltCm = pos->altMm / 10;
    int32_t rthAltCm = navParamCm("nav_rth_altitude", 1000);
    int32_t mode = navParamOr("nav_rth_alt_mode", NAV_RTH_AT_LEAST_ALT);
    int32_t climbFirst = navParamOr("nav_rth_climb_first", NAV_RTH_CLIMB_ON);
    int32_t stageMode = navParamOr("nav_rth_climb_first_stage_mode",
                                   NAV_RTH_CLIMB_STAGE_AT_LEAST);
    int32_t stageAltCm = navParamCm("nav_rth_climb_first_stage_altitude", 0);
    int32_t homeAltitudeCm = navParamCm("nav_rth_home_altitude", 0);
    int32_t startDistanceM = navParamOr(
        "nav_rth_linear_descent_start_distance", 0);
    bool useLinear = navParamOr("nav_rth_use_linear_descent", 0) != 0;

    switch (mode) {
    case NAV_RTH_NO_ALT:
        s_rthInitialAltCm = currentAltCm;
        break;
    case NAV_RTH_EXTRA_ALT:
        s_rthInitialAltCm = currentAltCm + rthAltCm;
        break;
    case NAV_RTH_MAX_ALT:
        /* iNav tracks the maximum altitude seen, not just the current one. */
        s_rthInitialAltCm = s_rthMaxAltCm > currentAltCm ? s_rthMaxAltCm
                                                         : currentAltCm;
        if (rthAltCm > 0 && homeAltCm + rthAltCm > s_rthInitialAltCm) {
            s_rthInitialAltCm = homeAltCm + rthAltCm;
        }
        break;
    case NAV_RTH_AT_LEAST_ALT:
        s_rthInitialAltCm = homeAltCm + rthAltCm;
        if (currentAltCm > s_rthInitialAltCm) {
            s_rthInitialAltCm = currentAltCm;
        }
        break;
    case NAV_RTH_CONST_ALT:
    default:
        s_rthInitialAltCm = homeAltCm + rthAltCm;
        break;
    }
    s_rthFinalAltCm = s_rthInitialAltCm;

    s_rthHomeAltitudeCm = homeAltitudeCm;
    if (startDistanceM < 0) {
        startDistanceM = 0;
    } else if (startDistanceM > NAV_RTH_MAX_LINEAR_START_DISTANCE_M) {
        startDistanceM = NAV_RTH_MAX_LINEAR_START_DISTANCE_M;
    }
    s_rthLinearStartDistanceCm = startDistanceM * 100;
    s_rthLinearDescent = useLinear && homeAltitudeCm > 0;
    if (s_rthLinearDescent && s_rthLinearStartDistanceCm == 0) {
        s_rthFinalAltCm = homeAltCm + homeAltitudeCm;
    }
    s_rthInitialDistanceCm = waypointDistanceCm(pos, &s_home);
    s_rthLastDistanceCm = s_rthInitialDistanceCm;

    if (stageAltCm > 0) {
        if (stageMode == NAV_RTH_CLIMB_STAGE_EXTRA) {
            s_rthClimbStageAltCm = currentAltCm + stageAltCm;
        } else {
            s_rthClimbStageAltCm = homeAltCm + stageAltCm;
        }
    } else {
        s_rthClimbStageAltCm = 0;
    }

    s_rthPhase = (climbFirst == NAV_RTH_CLIMB_OFF)
                     ? NAV_RTH_PHASE_HEAD_HOME
                     : NAV_RTH_PHASE_CLIMB;

    if (fix != NULL) {
        memset(&s_rthClimbCenter, 0, sizeof(s_rthClimbCenter));
        s_rthClimbCenter.lat = fix->latE7;
        s_rthClimbCenter.lon = fix->lonE7;
        s_rthClimbCenter.action = NAV_WP_ACTION_WAYPOINT;
        s_rthClimbCenterSet = true;
    }
}

static bool navRthClimbComplete(const position_t *pos)
{
    int32_t currentAltCm = pos->altMm / 10;
    int64_t difference = (int64_t)s_rthInitialAltCm;
    int32_t margin;

    if (difference < 0) {
        difference = -difference;
    }
    margin = (int32_t)((difference * NAV_RTH_CLIMB_MARGIN_PERCENT) / 100);
    if (margin < NAV_RTH_CLIMB_MARGIN_MIN_CM) {
        margin = NAV_RTH_CLIMB_MARGIN_MIN_CM;
    }
    if (currentAltCm >= s_rthInitialAltCm - margin) {
        return true;
    }
    return s_rthClimbStageAltCm > 0 &&
           currentAltCm >= s_rthClimbStageAltCm;
}

/*
 * iNav navigation.c:1590-1640: the proportional head-home target interpolates
 * between rthInitialAltitude and rthFinalAltitude, and home altitude is the
 * loiter target once the craft is home.  Integer division only.
 */
static int32_t navRthEnrouteAltitude(const position_t *pos)
{
    int32_t distanceCm;
    int32_t spanCm;
    int64_t target;

    if (!s_rthLinearDescent) {
        return s_rthFinalAltCm;
    }

    distanceCm = waypointDistanceCm(pos, &s_home);
    spanCm = s_rthLinearStartDistanceCm > 0 ? s_rthLinearStartDistanceCm
                                            : s_rthInitialDistanceCm;
    if (spanCm <= 0) {
        return s_rthFinalAltCm;
    }
    if (s_rthLinearStartDistanceCm > 0 && distanceCm > spanCm) {
        return s_rthInitialAltCm;
    }
    if (distanceCm < 0) {
        distanceCm = 0;
    } else if (distanceCm > spanCm) {
        distanceCm = spanCm;
    }
    target = (int64_t)s_rthFinalAltCm +
             ((int64_t)(s_rthInitialAltCm - s_rthFinalAltCm) * distanceCm) /
                 spanCm;
    return (int32_t)target;
}

/* iNav navigation.c:4925-4940 navigationRTHAllowsLanding(). */
static bool navRthLandingAllowed(void)
{
    int32_t allow = navParamOr("nav_rth_allow_landing",
                                NAV_RTH_ALLOW_LANDING_ALWAYS);

    if (allow == NAV_RTH_ALLOW_LANDING_NEVER) {
        return false;
    }
    if (allow == NAV_RTH_ALLOW_LANDING_ALWAYS) {
        return true;
    }
    if (allow == NAV_RTH_ALLOW_LANDING_FS_ONLY) {
        return navGetForcedRthState() != RTH_IDLE;
    }
    return false;
}

static void navRthLand(const position_t *pos)
{
    (void)pos;
    s_rthPhase = NAV_RTH_PHASE_LANDING;
    if (!navEmergencyLandingActive()) {
        navEmergencyLandingRequest(NAV_EMERG_CAUSE_RTH);
    }
}

/*
 * iNav navigation.c:3210-3242 rthAltControlStickOverrideCheck().  Only the
 * fixed-wing PITCH/ROLL axes are modelled; the stick must stay above
 * maxcheck for 1..2 seconds.  Forced RTH is never overridden.
 */
static bool navRthStickOverride(uint8_t axis, const position_t *pos,
                                uint32_t nowMs)
{
    uint16_t value;
    uint32_t heldMs;

    if (navParamOr("nav_rth_alt_control_override", 0) == 0 ||
        navGetForcedRthState() != RTH_IDLE) {
        if (axis < 2U) {
            s_rthOverrideHoldStartMs[axis] = 0U;
        }
        return false;
    }
    value = rxGetChannelValue != NULL ? rxGetChannelValue(axis) : 1500U;
    if (value <= 1900U) {
        s_rthOverrideHoldStartMs[axis] = 0U;
        return false;
    }
    if (s_rthOverrideHoldStartMs[axis] == 0U) {
        s_rthOverrideHoldStartMs[axis] = nowMs;
        return false;
    }
    heldMs = nowMs - s_rthOverrideHoldStartMs[axis];
    if (heldMs < 1000U || heldMs > 2000U) {
        return false;
    }
    if (axis == 1U) {
        int32_t currentAltCm = pos->altMm / 10;

        s_rthInitialAltCm = currentAltCm;
        s_rthFinalAltCm = currentAltCm;
        return true;
    }
    return true;
}

static void navRthStep(const position_t *pos, const gnssFix_t *fix)
{
    uint32_t nowMs = platformMillis();

    if (s_rthPhase == NAV_RTH_PHASE_CLIMB ||
        s_rthPhase == NAV_RTH_PHASE_HEAD_HOME) {
        (void)navRthStickOverride(1U, pos, nowMs);
        if (s_rthPhase == NAV_RTH_PHASE_CLIMB &&
            navRthStickOverride(0U, pos, nowMs)) {
            s_rthPhase = NAV_RTH_PHASE_HEAD_HOME;
        }
    }
    if (s_rthPhase == NAV_RTH_PHASE_LOITER ||
        s_rthPhase == NAV_RTH_PHASE_LANDING) {
        if (s_rthPhase == NAV_RTH_PHASE_LOITER && s_mode == NAV_RTH) {
            navEnterLoiter(&s_home);
        }
        /* Landing is owned by the forced emergency-landing controller. */
        if (s_rthPhase == NAV_RTH_PHASE_LANDING &&
            !navEmergencyLandingActive()) {
            s_rthPhase = NAV_RTH_PHASE_LOITER;
            navEnterLoiter(&s_home);
        }
        return;
    }
    if (s_rthPhase == NAV_RTH_PHASE_INITIALIZE) {
        navRthInitialize(pos, fix);
    }
    if (s_rthPhase == NAV_RTH_PHASE_CLIMB && navRthClimbComplete(pos)) {
        s_rthPhase = NAV_RTH_PHASE_HEAD_HOME;
    }
    if (s_rthPhase == NAV_RTH_PHASE_HEAD_HOME && !s_rthAbortLatched) {
        int32_t distanceCm = waypointDistanceCm(pos, &s_home);
        int32_t thresholdCm = navParamCm("nav_rth_abort_threshold", 50000);

        s_rthLastDistanceCm = distanceCm;
        if (thresholdCm > 0 &&
            distanceCm > s_rthInitialDistanceCm + thresholdCm) {
            s_rthAbortLatched = true;
            navRthLand(pos);
            return;
        }
    }
    if (s_rthPhase == NAV_RTH_PHASE_HEAD_HOME &&
        navWaypointReached(pos, &s_home)) {
        if (navRthLandingAllowed()) {
            navRthLand(pos);
        } else {
            s_rthPhase = NAV_RTH_PHASE_LOITER;
            navEnterLoiter(&s_home);
        }
    }
}

static int32_t navTargetHeading(const position_t *pos)
{
    if (s_mode == NAV_WP) {
        const waypoint_t *active = waypointActive();
        int32_t bearing;
        int32_t crossTrackCm;
        int32_t correction;

        if (active == NULL) {
            return 0;
        }
        bearing = waypointBearingCdeg(pos, active);
        crossTrackCm = waypointCrossTrackCm(pos, &s_prevWp, active);
        correction = navClampI32(crossTrackCm * NAV_CROSS_TRACK_GAIN,
                                 NAV_CROSS_TRACK_LIMIT);
        return navNormalizeCdeg(bearing - correction);
    }

    if (s_mode == NAV_RTH) {
        if (s_rthPhase == NAV_RTH_PHASE_CLIMB) {
            int32_t climbFirst = navParamOr("nav_rth_climb_first",
                                            NAV_RTH_CLIMB_ON);

            if (climbFirst == NAV_RTH_CLIMB_ON_FW_SPIRAL &&
                s_rthClimbCenterSet) {
                return navLoiterHeadingAround(pos, &s_rthClimbCenter);
            }
            /* Linear climb: keep the current course instead of turning home. */
            return s_haveHeading ? s_lastHeadingCdeg : 0;
        }
        return waypointBearingCdeg(pos, &s_home);
    }

    return navLoiterHeading(pos);
}

static int32_t navCurrentHeading(const gnssFix_t *fix,
                                 const attitudeSnapshot_t *att)
{
    if (fix != NULL && fix->speedCms >= NAV_LOW_SPEED_CMS) {
        return navNormalizeCdeg(fix->courseCdeg);
    }
    return navNormalizeCdeg(att->yawCentideg);
}

static bool navTryStartAutoland(const position_t *pos,
                                const waypoint_t *active, uint32_t nowMs)
{
    const navFwAutolandApproach_t *approach;
    int32_t landNorthCm;
    int32_t landEastCm;
    int32_t homeAltCm = 0;
    int32_t originAltMm;
    int32_t landAltAgl;
    int32_t approachAltAgl;

    if (active == NULL || active->action != NAV_WP_ACTION_LAND) {
        return false;
    }
    if (!navWaypointReached(pos, active)) {
        return false;
    }
    if (!positionProjectE7(active->lat, active->lon, &landNorthCm,
                           &landEastCm)) {
        return false;
    }

    approach = fwAutolandApproach(FW_AUTOLAND_MISSION_APPROACH_BASE);
    if (approach == NULL ||
        (approach->landApproachHeading1 == 0 &&
         approach->landApproachHeading2 == 0)) {
        return false;
    }
    if (approach->isSeaLevelRef && positionGetOriginAlt(&originAltMm)) {
        homeAltCm = originAltMm / 10;
    }
    landAltAgl = approach->landAlt - homeAltCm;
    approachAltAgl = approach->approachAlt - homeAltCm;

    fwAutolandStart(landNorthCm, landEastCm, active->alt,
                    FW_AUTOLAND_MISSION_APPROACH_BASE, landAltAgl,
                    approachAltAgl, nowMs);
    s_autolandIdleLatched = false;
    s_autolandActive = true;
    return true;
}

static void navRunAutoland(const position_t *pos, uint32_t nowMs)
{
    bool windValid =
        windEstimatorValid != NULL && windEstimatorValid();
    int32_t windCourseCdeg = 0;
    int32_t windSpeedCms = 0;
    fwAutolandStage_t stage;

    if (windValid && windEstimatorHorizontalSpeed != NULL) {
        windSpeedCms =
            (int32_t)(windEstimatorHorizontalSpeed(&windCourseCdeg) /
                      Q16_ONE);
    }

    stage = fwAutolandUpdate(pos, windValid, windSpeedCms, windCourseCdeg,
                             nowMs, STATE(LANDING_DETECTED) != 0u,
                             (uint16_t)((navWaypointRadiusCm() + 99) / 100),
                             &s_autolandOutput);
    if (stage == FW_AUTOLAND_STAGE_ABORT) {
        s_autolandActive = false;
        s_autolandIdleLatched = false;
        fwAutolandReset();
        navEnterRth();
    } else if (stage == FW_AUTOLAND_STAGE_FINISHED ||
               stage == FW_AUTOLAND_STAGE_NONE) {
        s_autolandIdleLatched = s_autolandOutput.throttleIdle;
        s_autolandActive = false;
        fwAutolandReset();
        navEnterLoiter(&s_home);
    }
}

static void navEmergencyStep(const position_t *pos, const gnssFix_t *fix)
{
    switch (s_emergencyState) {
    case NAV_STATE_EMERGENCY_LANDING_INITIALIZE:
        s_autolandActive = false;
        fwAutolandReset();
        fwPositionReset();
        fwAltitudeReset();
        s_emergencyHoldSet = false;
        if (pos != NULL && pos->valid && fix != NULL) {
            memset(&s_emergencyHold, 0, sizeof(s_emergencyHold));
            s_emergencyHold.lat = fix->latE7;
            s_emergencyHold.lon = fix->lonE7;
            s_emergencyHold.action = NAV_WP_ACTION_WAYPOINT;
            s_emergencyHoldSet = true;
        }
        s_emergencyState = NAV_STATE_EMERGENCY_LANDING_IN_PROGRESS;
        break;
    case NAV_STATE_EMERGENCY_LANDING_IN_PROGRESS:
        if (STATE(LANDING_DETECTED)) {
            s_emergencyState = NAV_STATE_EMERGENCY_LANDING_FINISHED;
        }
        break;
    case NAV_STATE_EMERGENCY_LANDING_FINISHED:
    default:
        break;
    }
}

static q15_t navThrottleUsToQ15(uint16_t pulseUs)
{
    int32_t value = (int32_t)pulseUs - 1000;

    if (value <= 0) {
        return 0;
    }
    if (value >= 1000) {
        return (q15_t)(Q15_ONE - 1);
    }
    return (q15_t)(value * Q15_ONE / 1000);
}

/*
 * iNav navigation_fixedwing.c:783-811 applyFixedWingEmergencyLandingController:
 * failsafe throttle, the 8.1 altitude/pitch controller on the 2 x emergency
 * descent-rate target, the 8.3 position/heading controller with the bank
 * clamp, and the failsafe attitude fallbacks when the estimate is unusable.
 */
static void navBuildEmergencyOutput(const position_t *pos, const gnssFix_t *fix,
                                    const attitudeSnapshot_t *att,
                                    controlSetpoint_t *out)
{
    int32_t targetHeading = s_lastHeadingCdeg;
    int32_t currentHeading = navCurrentHeading(fix, att);
    q16_t rollDeg = 0;
    q16_t yawRateDps = 0;
    const batteryProfile_t *profile = currentBatteryProfile != NULL
                                         ? currentBatteryProfile()
                                         : NULL;
    int32_t throttleUs = profile != NULL ? profile->failsafe_throttle : 1000;

    if (pos != NULL && pos->valid) {
        if (s_emergencyHoldSet &&
            waypointDistanceCm(pos, &s_emergencyHold) >= NAV_LOITER_INNER_CM) {
            targetHeading = waypointBearingCdeg(pos, &s_emergencyHold);
        }
        fwPositionUpdate(100000U, targetHeading, currentHeading, &rollDeg,
                         &yawRateDps);
    } else {
        int32_t rollDdeg = navParamOr("failsafe_fw_roll_angle", -200);
        int32_t yawDps = navParamOr("failsafe_fw_yaw_rate", -45);

        rollDeg = (q16_t)((int64_t)rollDdeg * Q16_ONE / 10);
        yawRateDps = (q16_t)((int64_t)yawDps * Q16_ONE);
    }

    out->rollDeg = rollDeg;
    out->pitchDeg = 0;
    if (pos != NULL && pos->valid && altBaroClimbValid()) {
        int32_t descentCms = navParamOr("nav_emerg_landing_speed", 500);
        int16_t pitchDdeg;

        fwAltitudeSetEmergencyActive(true);
        fwAltitudeSetClimbRate(0, 2 * descentCms, FW_ALT_TARGET);
        pitchDdeg = fwAltitudeUpdate(100000U, pos->altMm / 10,
                                     altBaroClimbCms());
        /* fwAltitudeUpdate() is positive-climb; pitchDeg is nose-down +. */
        out->pitchDeg = (q16_t)(-(int64_t)pitchDdeg * Q16_ONE / 10);
    } else {
        /*
         * iNav settings.yaml:1046-1050: failsafe_fw_pitch_angle is
         * positive-dive ("Negative values = climb"), which is already the
         * positive nose-down pitchDeg frame, so it is written directly.
         */
        int32_t pitchDdeg = navParamOr("failsafe_fw_pitch_angle", 100);

        fwAltitudeSetEmergencyActive(false);
        out->pitchDeg = (q16_t)((int64_t)pitchDdeg * Q16_ONE / 10);
    }

    if (throttleUs < 1000) {
        throttleUs = 1000;
    } else if (throttleUs > 2000) {
        throttleUs = 2000;
    }
    out->yawRateDps = yawRateDps;
    out->axis[0] = 0;
    out->axis[1] = 0;
    out->axis[2] = 0;
    out->axis[3] = navThrottleUsToQ15((uint16_t)throttleUs);
    out->axesValid = false;
    out->valid = true;

    s_lastHeadingCdeg = targetHeading;
    s_haveHeading = true;
}

static void navBuildOutput(const position_t *pos, const gnssFix_t *fix,
                           const attitudeSnapshot_t *att,
                           controlSetpoint_t *out)
{
    int32_t targetHeading;
    int32_t currentHeading;
    q16_t rollDeg;
    q16_t yawRateDps;

    targetHeading = s_autolandActive ? s_autolandOutput.targetHeadingCdeg
                                     : navTargetHeading(pos);
    currentHeading = navCurrentHeading(fix, att);
    fwPositionUpdate(100000U, targetHeading, currentHeading, &rollDeg,
                     &yawRateDps);

    out->rollDeg = rollDeg;
    out->pitchDeg = 0;
    if (s_autolandActive && s_autolandOutput.havePitchOverride) {
        /*
         * iNav navigation_fixedwing.c:669-675 negates the positive-nose-up
         * glide/flare pitch into the nose-down-positive rcCommand frame.
         */
        out->pitchDeg = (q16_t)(-(int32_t)s_autolandOutput.pitchOverrideDdeg *
                                Q16_ONE / 10);
    }
    out->yawRateDps = yawRateDps;
    out->axis[0] = 0;
    out->axis[1] = 0;
    out->axis[2] = 0;
    out->axis[3] = NAV_CRUISE_THROTTLE_Q15;
    out->axesValid = false;
    out->valid = true;

    s_lastHeadingCdeg = targetHeading;
    s_haveHeading = true;
}

bool navInit(void)
{
    memset(&s_home, 0, sizeof(s_home));
    s_home.action = NAV_WP_ACTION_WAYPOINT;
    s_home.flag = NAV_WP_FLAG_HOME;
    s_prevWp = s_home;
    s_loiterCenter = s_home;
    s_mode = NAV_MANUAL;
    s_lossActive = false;
    s_positionEverValid = false;
    s_lastHeadingCdeg = 0;
    s_haveHeading = false;
    s_autolandActive = false;
    memset(&s_autolandOutput, 0, sizeof(s_autolandOutput));
    s_autolandIdleLatched = false;
    s_wpInitialAltCm = 0;
    s_wpInitialDistanceCm = 0;
    s_wpDesiredAltCm = 0;
    s_wpSegmentIndex = 0U;
    s_wpSegmentValid = false;
    s_wpAltValid = false;
    s_wpAltHold = false;
    s_loiterAltCm = 0;
    s_loiterAltValid = false;
    s_emergencyActive = false;
    s_emergencyState = NAV_STATE_EMERGENCY_LANDING_INITIALIZE;
    s_emergencyCause = NAV_EMERG_CAUSE_NONE;
    s_manualEmergLandActive = false;
    s_forcedEmergLanding = false;
    s_forcedRth = false;
    DISABLE_STATE(LANDING_DETECTED);
    s_emergencyHoldSet = false;
    memset(&s_emergencyHold, 0, sizeof(s_emergencyHold));
    s_rthActive = false;
    s_rthPhase = NAV_RTH_PHASE_IDLE;
    s_rthInitialAltCm = 0;
    s_rthFinalAltCm = 0;
    s_rthClimbStageAltCm = 0;
    s_rthInitialDistanceCm = 0;
    s_rthHomeAltitudeCm = 0;
    s_rthLinearStartDistanceCm = 0;
    s_rthLinearDescent = false;
    s_rthMaxAltCm = 0;
    s_rthClimbCenterSet = false;
    memset(&s_rthClimbCenter, 0, sizeof(s_rthClimbCenter));
    fwAltitudeSetEmergencyActive(false);
    fwPositionReset();
    fwAutolandReset();
    altEstimatorReset();
    s_initialized = true;
    waypointInit();
    if (navParamOr("nav_wp_load_on_boot", 0) != 0 &&
        loadNonVolatileWaypointList != NULL) {
        (void)loadNonVolatileWaypointList(false);
    }
    return true;
}

static bool navBoxConfigured(boxId_e box)
{
    uint8_t index;

    if (modeActivationConditions == NULL) {
        return false;
    }
    for (index = 0; index < MAX_MODE_ACTIVATION_CONDITION_COUNT; index++) {
        if (modeActivationConditions[index].modeId == box &&
            IS_RANGE_USABLE(&modeActivationConditions[index].range)) {
            return true;
        }
    }
    return false;
}

static bool navUsesNavigationModes(void)
{
    return navBoxConfigured(BOXNAVRTH) || navBoxConfigured(BOXNAVWP) ||
           navBoxConfigured(BOXNAVPOSHOLD) || navBoxConfigured(BOXNAVALTHOLD);
}

static bool navFailsafeMayRequireNavigationMode(void)
{
    return failsafeMayRequireNavigationMode != NULL &&
           failsafeMayRequireNavigationMode();
}

/* iNav navigation.c:4457-4460. */
bool navigationPositionEstimateIsHealthy(void)
{
    gnssFix_t fix;
    const position_t *pos = positionGet();
    int32_t latE7;
    int32_t lonE7;

    if (!gnssGetFix(&fix) || !fix.valid) {
        return false;
    }
    if (pos == NULL || !pos->valid) {
        return false;
    }
    return positionGetOrigin(&latE7, &lonE7);
}

/*
 * iNav navigation.c:4462-4481.  This project has no
 * nav_extra_arming_safety parameter, so the iNav default ALLOW_BYPASS applies:
 * holding yaw high bypasses the check (settings.yaml:2688-2692).
 */
uint32_t navArmingBlockerMask(void)
{
    if (!navUsesNavigationModes() && !navFailsafeMayRequireNavigationMode()) {
        return 0u;
    }
    if (navigationPositionEstimateIsHealthy()) {
        return 0u;
    }
    if (rxGetChannelValue != NULL &&
        rxGetChannelValue(3) > NAV_YAW_HIGH_US) {
        return 0u;
    }
    return NAV_ARMING_BLOCKER_MISSING_GPS_FIX;
}

bool navigationIsBlockingArming(void)
{
    return navArmingBlockerMask() != 0u;
}

bool navSetMode(navState_t mode)
{
    navState_t previousMode = s_mode;
    bool wasRthActive = s_rthActive;
    uint16_t activeIndex;

    if (mode != NAV_MANUAL && mode != NAV_WP && mode != NAV_RTH &&
        mode != NAV_LOITER) {
        return false;
    }
    navSyncHome();
    if (mode == NAV_WP && waypointCount() == 0U) {
        s_mode = NAV_MANUAL;
        s_autolandActive = false;
        s_rthActive = false;
        s_rthPhase = NAV_RTH_PHASE_IDLE;
        fwAutolandReset();
        return false;
    }

    s_mode = mode;
    if (mode != NAV_RTH) {
        s_rthActive = false;
        s_rthPhase = NAV_RTH_PHASE_IDLE;
        /* Leaving RTH ends the forced request; RTH_HAS_LANDED was already
         * consumed by the failsafe phase machine. */
        s_forcedRth = false;
    }
    if (mode != previousMode) {
        s_autolandActive = false;
        s_autolandIdleLatched = false;
        DISABLE_STATE(LANDING_DETECTED);
        fwAutolandReset();
    }
    s_lossActive = false;

    if (mode == NAV_WP) {
        activeIndex = waypointActiveIndex();
        if (activeIndex > 0U) {
            (void)waypointGet((uint16_t)(activeIndex - 1U), &s_prevWp);
        } else {
            s_prevWp = s_home;
        }
        if (previousMode != NAV_WP) {
            s_wpSegmentValid = false;
            s_wpAltValid = false;
            s_wpAltHold = false;
        }
    } else if (mode == NAV_LOITER) {
        if (previousMode != NAV_LOITER) {
            if (waypointActive() != NULL) {
                navEnterLoiter(waypointActive());
            } else {
                navEnterLoiter(&s_home);
            }
        }
    } else if (mode == NAV_RTH) {
        if (!wasRthActive) {
            navRthReset();
        }
        s_loiterCenter = s_home;
    }

    return true;
}

navState_t navGetMode(void)
{
    return s_mode;
}

bool navRthGetAltitudeTarget(int32_t *targetAltCm)
{
    const position_t *pos;
    int32_t value;

    if (!s_rthActive) {
        return false;
    }

    switch (s_rthPhase) {
    case NAV_RTH_PHASE_CLIMB:
        value = s_rthInitialAltCm;
        break;
    case NAV_RTH_PHASE_HEAD_HOME:
        pos = positionGet();
        value = (pos != NULL && pos->valid) ? navRthEnrouteAltitude(pos)
                                            : s_rthFinalAltCm;
        break;
    case NAV_RTH_PHASE_LOITER:
        value = s_rthHomeAltitudeCm > 0 ? s_rthHomeAltitudeCm
                                        : s_rthFinalAltCm;
        break;
    case NAV_RTH_PHASE_LANDING:
        /* Home altitude is zero in the local frame. */
        value = 0;
        break;
    case NAV_RTH_PHASE_INITIALIZE:
    default:
        return false;
    }

    if (targetAltCm != NULL) {
        *targetAltCm = value;
    }
    return true;
}

/*
 * iNav's fixed-wing altitude controller consumes posControl.desiredState.pos.z.
 * RTH owns that Z through navRthGetPhase(); WP uses the waypoint leg profile;
 * LOITER holds the altitude captured when the mode was entered (iNav
 * ALTHOLD/POSHOLD setDesiredPosition(..., NAV_POS_UPDATE_Z)).
 */
bool navGetAltitudeTargetCm(int32_t *targetAltCm)
{
    if (targetAltCm == NULL) {
        return false;
    }
    if (s_rthActive) {
        return navRthGetAltitudeTarget(targetAltCm);
    }
    if (s_mode == NAV_WP && s_wpAltValid) {
        *targetAltCm = s_wpDesiredAltCm;
        return true;
    }
    if (s_mode == NAV_LOITER && s_loiterAltValid) {
        *targetAltCm = s_loiterAltCm;
        return true;
    }
    return false;
}

navRthPhase_t navRthGetPhase(void)
{
    return s_rthActive ? s_rthPhase : NAV_RTH_PHASE_IDLE;
}

static uint32_t navPositionTimeoutMs(void)
{
    int32_t seconds = navParamOr("nav_position_timeout", 5);

    if (seconds <= 0) {
        return 0U;
    }
    if (seconds > 10) {
        seconds = 10;
    }
    return (uint32_t)seconds * 1000U;
}

static bool navPositionTimeoutExpired(uint32_t nowMs)
{
    const position_t *pos = positionGet();
    uint32_t timeoutMs = navPositionTimeoutMs();

    if (timeoutMs == 0U || !s_positionEverValid || pos == NULL || pos->valid) {
        return false;
    }
    return (uint32_t)(nowMs - pos->timestampMs) > timeoutMs;
}

/*
 * iNav 8.0 navigation.c:1496 checks checkForPositionSensorTimeout() from the
 * RTH states and switches to emergency landing.  The project keeps the same
 * forced-landing surface: request it once, latch the forced state and run the
 * existing emergency controller.
 */
static bool navRunPositionTimeoutEmergency(const position_t *pos,
                                           const gnssFix_t *fix,
                                           const attitudeSnapshot_t *att,
                                           controlSetpoint_t *out,
                                           uint32_t nowMs)
{
    if (!navPositionTimeoutExpired(nowMs)) {
        return false;
    }
    if (!s_forcedEmergLanding && !s_emergencyActive) {
        s_forcedEmergLanding = true;
        navEmergencyLandingRequest(NAV_EMERG_CAUSE_FAILSAFE);
    }
    if (att != NULL && att->valid) {
        navEmergencyStep(pos, fix);
        navBuildEmergencyOutput(pos, fix, att, out);
    }
    return true;
}

void navUpdate(const gnssFix_t *fix, const attitudeSnapshot_t *att,
               controlSetpoint_t *out)
{
    const position_t *pos;
    uint32_t nowMs;
    uint32_t ageMs;

    if (out == NULL) {
        return;
    }
    navClearOutput(out);

    if (!s_initialized) {
        return;
    }

    nowMs = platformMillis();
    positionSetValidTimeoutMs(navPositionTimeoutMs());

    /*
     * iNav's applyFixedWingEmergencyLandingController() still produces the
     * failsafe attitude when the position/altitude estimate is unusable
     * (navigation_fixedwing.c:783-811).  Keep that output on GNSS loss
     * instead of returning before the emergency state is evaluated.
     */
    if (s_emergencyActive && att != NULL && att->valid) {
        if (fix != NULL) {
            positionUpdate(fix);
            altEstimatorUpdate(nowMs);
            if (!fix->valid &&
                (uint32_t)(nowMs - fix->timestampMs) > NAV_GNSS_LOSS_MS) {
                navHandleLoss();
            }
        } else {
            positionUpdate(NULL);
            altEstimatorUpdate(nowMs);
        }
        pos = positionGet();
        if (pos != NULL && pos->valid) {
            s_positionEverValid = true;
        }
        navEmergencyStep(pos, fix);
        navBuildEmergencyOutput(pos, fix, att, out);
        return;
    }

    if (fix == NULL) {
        positionUpdate(NULL);
        altEstimatorUpdate(nowMs);
        pos = positionGet();
        if (pos != NULL && pos->valid) {
            s_positionEverValid = true;
        }
        (void)navRunPositionTimeoutEmergency(pos, fix, att, out, nowMs);
        return;
    }

    ageMs = (uint32_t)(nowMs - fix->timestampMs);

    if (!fix->valid || ageMs > NAV_GNSS_LOSS_MS) {
        positionUpdate(fix);
        altEstimatorUpdate(nowMs);
        pos = positionGet();
        if (pos != NULL && pos->valid) {
            s_positionEverValid = true;
        }
        if (ageMs > NAV_GNSS_LOSS_MS) {
            navHandleLoss();
        }
        if (!fix->valid) {
            fix = NULL;
        }
        if (navRunPositionTimeoutEmergency(pos, fix, att, out, nowMs)) {
            return;
        }
        if (pos == NULL || !pos->valid) {
            return;
        }
    } else {
        s_lossActive = false;
        positionUpdate(fix);
        altEstimatorUpdate(nowMs);
        navSyncHome();
        pos = positionGet();
        if (pos == NULL || !pos->valid) {
            return;
        }
        s_positionEverValid = true;
    }

    if (pos->altMm / 10 > s_rthMaxAltCm) {
        s_rthMaxAltCm = pos->altMm / 10;
    }
    if (att == NULL || !att->valid) {
        return;
    }
    if (s_mode == NAV_MANUAL) {
        return;
    }

    if (s_mode == NAV_WP) {
        const waypoint_t *active = waypointActive();
        waypoint_t previous;

        if (active == NULL) {
            s_mode = NAV_MANUAL;
            s_autolandActive = false;
            fwAutolandReset();
            return;
        }
        if (!s_autolandActive &&
            !navTryStartAutoland(pos, active, nowMs)) {
            previous = *active;
            if (!s_wpSegmentValid ||
                s_wpSegmentIndex != waypointActiveIndex()) {
                navCaptureWpSegment(pos);
            }
            navUpdateWpAltitude(pos);
            if (s_wpAltHold) {
                if (navWpAltitudeReached(pos, active) &&
                    waypointAdvanceCm(pos, navWaypointRadiusCm())) {
                    s_wpAltHold = false;
                    s_prevWp = previous;
                    if (waypointHolding()) {
                        navEnterLoiterAt(waypointActive(), previous.alt, true);
                    } else {
                        navCaptureWpSegment(pos);
                    }
                }
            } else if (navWaypointReached(pos, active)) {
                if (navParamCm("nav_wp_enforce_altitude", 0) > 0 &&
                    !navWpAltitudeReached(pos, active)) {
                    s_wpAltHold = true;
                    s_wpDesiredAltCm = active->alt;
                    s_wpAltValid = true;
                } else if (waypointAdvanceCm(pos,
                                             navWaypointRadiusCm())) {
                    s_prevWp = previous;
                    if (waypointHolding()) {
                        navEnterLoiterAt(waypointActive(), previous.alt,
                                         true);
                    } else {
                        navCaptureWpSegment(pos);
                    }
                }
            }
        }
        if (s_autolandActive) {
            navRunAutoland(pos, nowMs);
        }
    } else if (s_mode == NAV_RTH) {
        navRthStep(pos, fix);
    }

    navBuildOutput(pos, fix, att, out);
}

bool navLoadWaypoints(const waypoint_t *list, uint8_t count)
{
    if (list == NULL) {
        return false;
    }
    if (count > NAV_MAX_WAYPOINTS) {
        return false;
    }
    if (!waypointLoad(list, (uint16_t)count)) {
        return false;
    }

    navSyncHome();
    s_prevWp = s_home;
    s_lossActive = false;
    s_autolandActive = false;
    s_autolandIdleLatched = false;
    s_wpSegmentValid = false;
    s_wpAltValid = false;
    s_wpAltHold = false;
    s_loiterAltValid = false;
    fwAutolandReset();

    if (count == 0U && s_mode == NAV_WP) {
        s_mode = NAV_MANUAL;
    }
    return true;
}

fwAutolandStage_t navAutolandGetStage(void)
{
    return fwAutolandStage();
}

fwAutolandState_t navAutolandSubState(void)
{
    return s_autolandActive ? s_autolandOutput.subState
                            : FW_AUTOLAND_STATE_IDLE;
}

bool navAutolandThrottleIdleLatched(void)
{
    return s_autolandIdleLatched;
}

bool navAutolandAltitudeTarget(int32_t *targetAltCm, bool *holdCurrent)
{
    if (!s_autolandActive || !s_autolandOutput.active ||
        !s_autolandOutput.haveAltitudeTarget) {
        return false;
    }
    if (targetAltCm != NULL) {
        *targetAltCm = s_autolandOutput.targetAltCm;
    }
    if (holdCurrent != NULL) {
        *holdCurrent = s_autolandOutput.holdCurrentAlt;
    }
    return true;
}

bool navAutolandPitchOverride(int16_t *pitchDdeg)
{
    if (!s_autolandActive || !s_autolandOutput.active ||
        !s_autolandOutput.havePitchOverride) {
        return false;
    }
    if (pitchDdeg != NULL) {
        *pitchDdeg = s_autolandOutput.pitchOverrideDdeg;
    }
    return true;
}

bool navAutolandLandThrottle(void)
{
    return s_autolandActive && s_autolandOutput.active &&
           s_autolandOutput.landThrottle;
}

int32_t navAutolandLandingDirectionCdeg(void)
{
    return s_autolandActive ? s_autolandOutput.landingDirectionCdeg : -1;
}

int32_t navAutolandApproachLengthCm(void)
{
    return (int32_t)fwAutolandConfig()->approachLength;
}

void navEmergencyLandingRequest(navEmergencyCause_e cause)
{
    bool manual = cause == NAV_EMERG_CAUSE_MANUAL;

    s_emergencyCause = cause;
    s_manualEmergLandActive = manual;

    if (s_emergencyActive) {
        return;
    }
    s_emergencyActive = true;
    s_emergencyState = NAV_STATE_EMERGENCY_LANDING_INITIALIZE;
    DISABLE_STATE(LANDING_DETECTED);
    s_emergencyHoldSet = false;
    s_autolandActive = false;
    s_autolandIdleLatched = false;
    fwAutolandReset();
    fwPositionReset();
    fwAltitudeReset();
}

void navEmergencyLandingAbort(void)
{
    s_emergencyActive = false;
    s_emergencyCause = NAV_EMERG_CAUSE_NONE;
    s_manualEmergLandActive = false;
    s_forcedEmergLanding = false;
    DISABLE_STATE(LANDING_DETECTED);
    s_emergencyHoldSet = false;
    fwAltitudeSetEmergencyActive(false);
    fwAltitudeReset();
    fwPositionReset();
}

bool navEmergencyLandingActive(void)
{
    return s_emergencyActive;
}

bool navManualEmergLandingActive(void)
{
    return s_emergencyActive && s_manualEmergLandActive;
}

navEmergencyCause_e navEmergencyLandingCause(void)
{
    return s_emergencyCause;
}

navEmergencyLandingState_t navEmergencyLandingGetState(void)
{
    return s_emergencyState;
}

void navEmergencyLandingSetLandingDetected(bool detected)
{
    if (detected) {
        ENABLE_STATE(LANDING_DETECTED);
    } else {
        DISABLE_STATE(LANDING_DETECTED);
    }
}

void navActivateForcedRth(void)
{
    s_forcedRth = true;
    (void)navSetMode(NAV_RTH);
}

void navAbortForcedRth(void)
{
    s_forcedRth = false;
    if (s_mode == NAV_RTH) {
        (void)navSetMode(NAV_MANUAL);
    }
}

rthState_e navGetForcedRthState(void)
{
    if (!s_forcedRth) {
        return RTH_IDLE;
    }
    if (STATE(LANDING_DETECTED) ||
        (s_emergencyCause == NAV_EMERG_CAUSE_RTH &&
         s_emergencyState == NAV_STATE_EMERGENCY_LANDING_FINISHED)) {
        return RTH_HAS_LANDED;
    }
    return RTH_IN_PROGRESS;
}

void navActivateForcedEmergLanding(void)
{
    s_forcedEmergLanding = true;
    navEmergencyLandingRequest(NAV_EMERG_CAUSE_FAILSAFE);
}

void navAbortForcedEmergLanding(void)
{
    s_forcedEmergLanding = false;
    navEmergencyLandingAbort();
}

emergLandState_e navGetForcedEmergLandingState(void)
{
    if (!s_forcedEmergLanding) {
        return EMERG_LAND_IDLE;
    }
    if (s_emergencyState == NAV_STATE_EMERGENCY_LANDING_FINISHED) {
        return EMERG_LAND_HAS_LANDED;
    }
    return EMERG_LAND_IN_PROGRESS;
}

bool navMotorStopOrIdleRequested(void)
{
    return navAutolandThrottleIdleLatched();
}

bool navGetDistanceToHomeSq(uint32_t *distanceSqCm2)
{
    const position_t *pos = positionGet();
    int64_t north;
    int64_t east;
    int64_t distanceSq;

    if (pos == NULL || !pos->valid ||
        !positionGetOrigin(NULL, NULL)) {
        return false;
    }
    north = pos->northCm;
    east = pos->eastCm;
    distanceSq = north * north + east * east;
    if (distanceSq < 0) {
        distanceSq = -distanceSq;
    }
    if (distanceSq > (int64_t)UINT32_MAX) {
        distanceSq = (int64_t)UINT32_MAX;
    }
    if (distanceSqCm2 != NULL) {
        *distanceSqCm2 = (uint32_t)distanceSq;
    }
    return true;
}
