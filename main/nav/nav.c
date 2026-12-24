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
#include "nav/fw_launch.h"
#include "nav/fw_position.h"
#include "nav/wind_estimator.h"
#include "rc/failsafe.h"

#include <stddef.h>
#include <string.h>

#include "fixed.h"
#include "nav/alt_estimator.h"
#include "nav/position.h"
#include "nav/safehome.h"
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
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern const rcChannels_t *rxGetChannels(void) __attribute__((weak));
/* Reduced host targets do not link the RC-mode table. */
extern bool IS_RC_MODE_ACTIVE(boxId_e boxId) __attribute__((weak));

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

/*
 * navigation_private.h:30 MIN_POSITION_UPDATE_RATE_HZ = 5 and
 * navigation_fixedwing.c:526 trackingPeriod = 2 / MIN_POSITION_UPDATE_RATE_HZ.
 * navigation_fixedwing.c:274 trackingDistance = trackingPeriod *
 * MAX(velXY, 100 cm/s).  A virtual target on the straight leg has the same
 * bearing as the leg target, so the ported bearing differs only through the
 * cross-track term below.
 */
#define NAV_FW_MIN_TRACKING_VEL_CMS   100L
/* navigation_fixedwing.c:426-450 cross-track correction. */
#define NAV_FW_CROSS_TRACK_PERIOD_MS  50L    /* HZ2US(20) */
#define NAV_FW_CROSS_TRACK_MIN_STEP_CM 10L
#define NAV_FW_CROSS_TRACK_MAX_STEP_CM 500L
#define NAV_FW_CROSS_TRACK_FILTER_MILLIHZ 3000L /* pt1FilterApply4(..., 3 Hz, dt) */
/* navigation_fixedwing.c:292 TAN_15DEG = 0.26795. */
#define NAV_FW_LOITER_TAN15_X100000   26795L
#define NAV_LOITER_INNER_CM   100L

/* navigation_fixedwing.c:301-331 waypoint turn smoothing. */
#define NAV_FW_TURN_SMOOTH_MIN_CDEG    3000L
#define NAV_FW_TURN_SMOOTH_MAX_CDEG    16000L
/* navigation.c:3050-3055: smoothing lowers the passed-by limit to 60 deg. */
#define NAV_WP_PASSED_BY_CDEG          10000L
#define NAV_WP_PASSED_BY_SMOOTH_CDEG   6000L

#define NAV_CRUISE_THROTTLE_Q15 ((q15_t)16384)

/*
 * iNav rc_controls.c:104-107 areSticksDeflected() uses CONTROL_DEADBAND 10 on
 * rcCommand; this tree's command domain is 1 us of stick travel per command
 * unit (500 us = 500 units), so the SEND_TO abort deadband is 10 us per
 * roll/pitch/yaw axis.
 */
#define NAV_STICK_DEADBAND_US 10
#define NAV_LAUNCH_LAND_ABORT_DEADBAND_DEFAULT 100

extern const fwLaunchConfig_t *fwLaunchConfig(void) __attribute__((weak));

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
static int32_t s_homeHeadingCdeg;      /* iNav homePosition.heading */
static bool s_homeHeadingValid;
static int32_t s_landingHeadingCdeg;   /* heading fixed on RTH arrival */
static int32_t s_lastAttYawCdeg;
static waypoint_t s_prevWp;
static waypoint_t s_loiterCenter;
static int32_t s_lastHeadingCdeg;
static bool s_haveHeading;
static bool s_autolandActive;
static fwAutolandOutput_t s_autolandOutput;
static bool s_autolandIdleLatched;
static bool s_autolandLanded;

/* WP altitude flow, iNav navigation.c:1918-1940 and 2011-2022. */
static int32_t s_wpInitialAltCm;
static int32_t s_wpInitialDistanceCm;
static int32_t s_wpDesiredAltCm;
static uint16_t s_wpSegmentIndex;
static bool s_wpSegmentValid;
static bool s_wpAltValid;
static bool s_wpAltHold;
static int32_t s_wpInitialBearingCdeg;
static bool s_wpInitialBearingValid;
/* navigation.c:4176-4183 nextTurnAngle and navigation_fixedwing.c:301
 * wpTurnSmoothingActive. */
static int32_t s_wpNextTurnAngleCdeg;
static bool s_wpNextTurnAngleValid;
static int32_t s_wpLegCourseCdeg;
static bool s_wpTurnSmoothingActive;

/*
 * Mission action state, iNav navigation.c:1857-1910 (PRE_ACTION), 1978-2030
 * (REACHED/HOLD_TIME), 2826-2835 (JUMP) and 3524-3546 (jump counters).
 * iNav keeps the volatile jump repeat counter in waypoint p3 and the hold
 * start time in posControl; this project's p3 is the user flag field, so the
 * counters live here, keyed by the 1-based active waypoint number.
 */
static uint32_t s_wpMissionGeneration;
static uint16_t s_wpHoldIndex;
static uint32_t s_wpHoldStartMs;
static bool s_wpHoldActive;
static uint16_t s_wpJumpIndex;
static int32_t s_wpJumpRemaining;
static bool s_wpJumpValid;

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
static uint32_t s_rthOverrideHoldStartMs[2];
static waypoint_t s_rthClimbCenter;
static bool s_rthClimbCenterSet;
/* navigation.c:3148-3190 rthSanityChecker_t, sampled at 10 Hz. */
static uint32_t s_rthSanityLastCheckMs;
static int32_t s_rthSanityMinDistanceCm;
static bool s_rthSanityOk;
static bool s_rthSanityInitialized;
/* navigation.c:1811, 2560: fwLandState.landAborted gates the RTH handover. */
static bool s_rthAutolandAborted;

/*
 * navigation.c:1862-1877: the no-approach RTH landing ramp.  The four
 * nav_land_* parameters are string-keyed, so they are cached and refreshed
 * by paramChangeCount() instead of being read in the 100 Hz nav slot.
 */
typedef struct {
    uint16_t minaltVspd;
    uint16_t maxaltVspd;
    uint16_t slowdownMinaltCm;
    uint16_t slowdownMaxaltCm;
} navLandingRamp_t;

static navLandingRamp_t s_landingRamp = {50, 200, 500, 2000};
static int32_t s_rthLandingDescentCms;

/*
 * Internal SEND_TO action state.  SEND_TO is not a navState_t: the caller
 * fills navSendToTarget() and calls navSendToActivate(); while either flag is
 * set navUpdate() flies the target and reports it as the altitude target,
 * without changing s_mode.
 */
static navSendToPhase_t s_sendToPhase;
static navSendToState_t s_sendToTarget;
static bool s_sendToActive;
static uint32_t s_sendToStartMs;
static bool s_forcedPosHoldActive;
static waypoint_t s_posHoldCenter;
static bool s_posHoldCenterValid;
static int32_t s_posHoldAltCm;
static bool s_posHoldAltValid;

static int32_t navWrap18000(int32_t cdeg);
static int32_t navBearingBetweenLocalCdeg(int32_t fromNorthCm,
                                          int32_t fromEastCm,
                                          int32_t toNorthCm,
                                          int32_t toEastCm);
static int32_t navBearingBetweenWaypointsCdeg(const waypoint_t *from,
                                              const waypoint_t *to);
static bool navNextWpLocalCm(int32_t *northCm, int32_t *eastCm);
static void navWpTurnSmoothingStep(const position_t *pos);
static int32_t navLoiterTargetBearingLocalDir(const position_t *pos,
                                              int32_t centerNorthCm,
                                              int32_t centerEastCm,
                                              bool forceCircular,
                                              int8_t direction);

static int32_t navParamOr(const char *name, int32_t fallback)
{
    int32_t value;

    if (paramGet(name, &value)) {
        return value;
    }
    return fallback;
}

/*
 * Navigation parameters read by the 100 Hz nav path.  Each field is bound to
 * its parameter in navBindParams(); the static initialisers are the old
 * fallback values used when the parameter table is unavailable (reduced test
 * targets), so no string lookup remains in the periodic path.
 */
typedef struct {
    uint16_t wpRadiusCm;
    uint8_t fwWpTurnSmoothing;
    uint16_t wpEnforceAltitudeCm;
    uint16_t rthAbortThreshold;
    uint16_t fwLoiterRadiusCm;
    uint8_t fwWpTrackingAccuracy;
    uint8_t fwWpTrackingMaxAngle;
    uint16_t rthAltitudeCm;
    uint8_t rthAltMode;
    uint8_t rthClimbFirst;
    uint8_t rthClimbFirstStageMode;
    uint16_t rthClimbFirstStageAltitudeCm;
    uint16_t rthHomeAltitudeCm;
    uint16_t rthLinearDescentStartDistance;
    uint8_t rthUseLinearDescent;
    uint8_t rthAllowLanding;
    uint8_t rthAltControlOverride;
    int32_t failsafeFwRollAngle;
    int32_t failsafeFwYawRate;
    int32_t failsafeFwPitchAngle;
    uint16_t wpMaxSafeDistance;
    uint16_t maxAltitudeCm;
    uint8_t positionTimeout;
} navCfg_t;

static navCfg_t s_navCfg = {
    .wpRadiusCm = 100,
    .fwWpTurnSmoothing = 0,
    .wpEnforceAltitudeCm = 0,
    .rthAbortThreshold = 50000,
    .fwLoiterRadiusCm = 7500,
    .fwWpTrackingAccuracy = 0,
    .fwWpTrackingMaxAngle = 60,
    .rthAltitudeCm = 1000,
    .rthAltMode = NAV_RTH_AT_LEAST_ALT,
    .rthClimbFirst = NAV_RTH_CLIMB_ON,
    .rthClimbFirstStageMode = NAV_RTH_CLIMB_STAGE_AT_LEAST,
    .rthClimbFirstStageAltitudeCm = 0,
    .rthHomeAltitudeCm = 0,
    .rthLinearDescentStartDistance = 0,
    .rthUseLinearDescent = 0,
    .rthAllowLanding = NAV_RTH_ALLOW_LANDING_ALWAYS,
    .rthAltControlOverride = 0,
    .failsafeFwRollAngle = -200,
    .failsafeFwYawRate = -45,
    .failsafeFwPitchAngle = 100,
    .wpMaxSafeDistance = 100,
    .maxAltitudeCm = 0,
    .positionTimeout = 5,
};

static void navBindParams(void)
{
    (void)paramBind("nav_wp_radius", &s_navCfg.wpRadiusCm);
    (void)paramBind("nav_fw_wp_turn_smoothing", &s_navCfg.fwWpTurnSmoothing);
    (void)paramBind("nav_wp_enforce_altitude", &s_navCfg.wpEnforceAltitudeCm);
    (void)paramBind("nav_rth_abort_threshold", &s_navCfg.rthAbortThreshold);
    (void)paramBind("nav_fw_loiter_radius", &s_navCfg.fwLoiterRadiusCm);
    (void)paramBind("nav_fw_wp_tracking_accuracy",
                    &s_navCfg.fwWpTrackingAccuracy);
    (void)paramBind("nav_fw_wp_tracking_max_angle",
                    &s_navCfg.fwWpTrackingMaxAngle);
    (void)paramBind("nav_rth_altitude", &s_navCfg.rthAltitudeCm);
    (void)paramBind("nav_rth_alt_mode", &s_navCfg.rthAltMode);
    (void)paramBind("nav_rth_climb_first", &s_navCfg.rthClimbFirst);
    (void)paramBind("nav_rth_climb_first_stage_mode",
                    &s_navCfg.rthClimbFirstStageMode);
    (void)paramBind("nav_rth_climb_first_stage_altitude",
                    &s_navCfg.rthClimbFirstStageAltitudeCm);
    (void)paramBind("nav_rth_home_altitude", &s_navCfg.rthHomeAltitudeCm);
    (void)paramBind("nav_rth_linear_descent_start_distance",
                    &s_navCfg.rthLinearDescentStartDistance);
    (void)paramBind("nav_rth_use_linear_descent", &s_navCfg.rthUseLinearDescent);
    (void)paramBind("nav_rth_allow_landing", &s_navCfg.rthAllowLanding);
    (void)paramBind("nav_rth_alt_control_override",
                    &s_navCfg.rthAltControlOverride);
    (void)paramBind("failsafe_fw_roll_angle", &s_navCfg.failsafeFwRollAngle);
    (void)paramBind("failsafe_fw_yaw_rate", &s_navCfg.failsafeFwYawRate);
    (void)paramBind("failsafe_fw_pitch_angle", &s_navCfg.failsafeFwPitchAngle);
    (void)paramBind("nav_wp_max_safe_distance", &s_navCfg.wpMaxSafeDistance);
    (void)paramBind("nav_max_altitude", &s_navCfg.maxAltitudeCm);
    (void)paramBind("nav_position_timeout", &s_navCfg.positionTimeout);
    (void)paramBind("nav_land_minalt_vspd", &s_landingRamp.minaltVspd);
    (void)paramBind("nav_land_maxalt_vspd", &s_landingRamp.maxaltVspd);
    (void)paramBind("nav_land_slowdown_minalt", &s_landingRamp.slowdownMinaltCm);
    (void)paramBind("nav_land_slowdown_maxalt", &s_landingRamp.slowdownMaxaltCm);
    safehomeBindParams();
}

/*
 * navigation.c:1868-1876: scale the descent speed between the slowdown
 * altitudes and clamp it to the configured min/max.  The result is positive;
 * the caller feeds -rate to the climb controller.
 */
int32_t navRthLandingDescentRateCmS(int32_t altitudeCm)
{
    const navLandingRamp_t *ramp;
    int32_t span;
    int32_t rate;

    ramp = &s_landingRamp;
    if (altitudeCm <= ramp->slowdownMinaltCm) {
        return ramp->minaltVspd;
    }
    if (altitudeCm >= ramp->slowdownMaxaltCm) {
        return ramp->maxaltVspd;
    }
    span = ramp->slowdownMaxaltCm - ramp->slowdownMinaltCm;
    if (span <= 0) {
        return ramp->minaltVspd;
    }
    rate = ramp->minaltVspd +
           (int32_t)(((int64_t)(ramp->maxaltVspd - ramp->minaltVspd) *
                      (altitudeCm - ramp->slowdownMinaltCm)) /
                     span);
    /* constrainf(descentVelScaled, minalt_vspd, maxalt_vspd). */
    if (rate < ramp->minaltVspd) {
        rate = ramp->minaltVspd;
    } else if (rate > ramp->maxaltVspd) {
        rate = ramp->maxaltVspd;
    }
    return rate;
}

static int32_t navNormalizeCdeg(int32_t cdeg)
{
    cdeg %= NAV_CDEG_PER_REV;
    if (cdeg < 0) {
        cdeg += NAV_CDEG_PER_REV;
    }
    return cdeg;
}

static void navClearOutput(controlSetpoint_t *out)
{
    memset(out, 0, sizeof(*out));
}

static void navSyncHome(void)
{
    static int32_t s_safehomeOriginLatE7;
    static int32_t s_safehomeOriginLonE7;
    static bool s_safehomeOriginValid;
    int32_t latE7;
    int32_t lonE7;

    if (!positionGetOrigin(&latE7, &lonE7)) {
        return;
    }
    /*
     * iNav captures the nearest safehome when home (the origin) is set
     * (navigation.c:3385-3387) and applies safehome_usage_mode on every
     * navigation pass (checkSafeHomeState, navigation.c:3261-3291).
     */
    if (!s_safehomeOriginValid || latE7 != s_safehomeOriginLatE7 ||
        lonE7 != s_safehomeOriginLonE7) {
        s_safehomeOriginLatE7 = latE7;
        s_safehomeOriginLonE7 = lonE7;
        s_safehomeOriginValid = true;
        (void)safehomeFindNearest();
    }
    safehomeCheckState(s_rthActive || s_forcedRth, s_forcedRth);
    (void)safehomeAppliedHomeE7(&latE7, &lonE7);
    s_home.lat = latE7;
    s_home.lon = lonE7;
    s_home.alt = 0;
    s_home.action = NAV_WP_ACTION_WAYPOINT;
    s_home.flag = NAV_WP_FLAG_HOME;
    waypointSetHome(&s_home);
    if (!s_homeHeadingValid) {
        /* navigation.c:1722 keeps homePosition.heading as the desired
         * heading once the aircraft arrives; the heading is the yaw at the
         * moment home was captured (setHomePosition). */
        s_homeHeadingCdeg = s_lastAttYawCdeg;
        s_homeHeadingValid = true;
    }
}

static int32_t navAbsI32(int32_t value)
{
    return value < 0 ? -value : value;
}

/* iNav calculateDistanceToDestination() (navigation.c:2964-2971), horizontal. */
static int32_t navDistanceToLocalCm(const position_t *pos, int32_t northCm,
                                    int32_t eastCm)
{
    int64_t north = (int64_t)northCm - pos->northCm;
    int64_t east = (int64_t)eastCm - pos->eastCm;

    return sqrtI64(north * north + east * east);
}

/* calculateBearingToDestination() in the local frame, centidegrees. */
static int32_t navBearingToLocalCmCdeg(const position_t *pos, int32_t northCm,
                                       int32_t eastCm)
{
    int32_t deltaNorth = northCm - pos->northCm;
    int32_t deltaEast = eastCm - pos->eastCm;
    int32_t maxAxis = navAbsI32(deltaNorth) > navAbsI32(deltaEast)
                          ? navAbsI32(deltaNorth)
                          : navAbsI32(deltaEast);
    q15_t y;
    q15_t x;

    if (maxAxis == 0) {
        return s_haveHeading ? s_lastHeadingCdeg : 0;
    }
    y = (q15_t)(((int64_t)deltaEast * 32767) / maxAxis);
    x = (q15_t)(((int64_t)deltaNorth * 32767) / maxAxis);
    return navNormalizeCdeg(radToCdeg(radAtan2(y, x)));
}

/* iNav areSticksDeflected(): roll/pitch/yaw per-axis deadband in the canonical
 * AERT order, so yaw is channel 2. */
static bool navSticksDeflected(void)
{
    if (rxGetChannelValue == NULL) {
        return false;
    }
    return navAbsI32((int32_t)rxGetChannelValue(0) - 1500) >
               NAV_STICK_DEADBAND_US ||
           navAbsI32((int32_t)rxGetChannelValue(1) - 1500) >
               NAV_STICK_DEADBAND_US ||
           navAbsI32((int32_t)rxGetChannelValue(RC_CHANNEL_YAW) - 1500) >
               NAV_STICK_DEADBAND_US;
}

int32_t navWaypointRadiusCm(void)
{
    return s_navCfg.wpRadiusCm;
}

uint16_t navWpEnforceAltitudeCm(void)
{
    return s_navCfg.wpEnforceAltitudeCm;
}

uint16_t navFwLoiterRadiusCm(void)
{
    return s_navCfg.fwLoiterRadiusCm;
}

static bool navWaypointReached(const position_t *pos,
                               const waypoint_t *wp)
{
    return waypointReachedCm(pos, wp, navWaypointRadiusCm());
}

static void navResetWpActions(void)
{
    s_wpHoldActive = false;
    s_wpHoldIndex = 0U;
    s_wpHoldStartMs = 0U;
    s_wpJumpValid = false;
    s_wpJumpIndex = 0U;
    s_wpJumpRemaining = 0;
}

static void navInvalidateWpSegment(void)
{
    s_wpSegmentValid = false;
    s_wpAltValid = false;
    s_wpAltHold = false;
    s_wpHoldActive = false;
    s_wpHoldIndex = 0U;
    s_wpTurnSmoothingActive = false;
    s_wpNextTurnAngleValid = false;
}

static bool navWpArrived(const position_t *pos, const waypoint_t *wp)
{
    const bool haveBearing =
        s_wpInitialBearingValid && s_wpSegmentValid &&
        s_wpSegmentIndex == waypointActiveIndex();
    int32_t limit = NAV_WP_PASSED_BY_CDEG;

    if (wp == NULL) {
        return false;
    }
    if (s_mode == NAV_WP && s_wpTurnSmoothingActive) {
        /* navigation.c:3047-3056: ON-CUT reaches the waypoint when the turn
         * starts; otherwise the passed-by limit drops to 60 degrees. */
        if (s_navCfg.fwWpTurnSmoothing == 2) {
            s_wpTurnSmoothingActive = false;
            return true;
        }
        limit = NAV_WP_PASSED_BY_SMOOTH_CDEG;
    }
    if (waypointReachedCm(pos, wp, navWaypointRadiusCm())) {
        return true;
    }
    if (!haveBearing) {
        return false;
    }
    return navAbsI32(navWrap18000(waypointBearingCdeg(pos, wp) -
                                  s_wpInitialBearingCdeg)) > limit;
}

static void navEnterLoiterAt(const waypoint_t *center, int32_t altCm,
                             bool haveAltitude)
{
    navResetWpActions();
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
 * iNav navOnEnteringState_NAV_STATE_POSHOLD_3D_INITIALIZE holds the position
 * the aircraft is at when the forced pos-hold activates.  This tree has no
 * position controller, so the hold is flown as a loiter around the captured
 * point (the same heading primitive NAV_LOITER uses).
 */
static void navCapturePosHold(void)
{
    const position_t *pos = positionGet();

    memset(&s_posHoldCenter, 0, sizeof(s_posHoldCenter));
    s_posHoldCenter.action = NAV_WP_ACTION_WAYPOINT;
    s_posHoldCenter.flag = NAV_WP_FLAG_HOME;
    s_posHoldCenterValid = false;
    s_posHoldAltCm = 0;
    s_posHoldAltValid = false;
    if (pos == NULL || !pos->valid) {
        return;
    }
    s_posHoldAltCm = pos->altMm / 10;
    s_posHoldAltValid = true;
    s_posHoldCenter.alt = s_posHoldAltCm;
    s_posHoldCenterValid = positionUnprojectCm(
        pos->northCm, pos->eastCm, &s_posHoldCenter.lat, &s_posHoldCenter.lon);
}

/*
 * iNav navOnEnteringState_NAV_STATE_SEND_TO_IN_PROGRESS (navigation.c:2589-2614).
 * The lock timer protects the activation from a pilot input that was already
 * present, then any stick deflection aborts.  Arrival needs the horizontal
 * range and, when altitudeTargetRangeCm is set, the vertical window.
 */
static void navSendToStep(const position_t *pos, uint32_t nowMs)
{
    int32_t distance;

    if (!s_sendToActive) {
        return;
    }
    if (s_sendToPhase == SEND_TO_INITIALIZE) {
        s_sendToStartMs = nowMs;
        s_sendToPhase = SEND_TO_IN_PROGRESS;
        return;
    }
    if (s_sendToPhase != SEND_TO_IN_PROGRESS) {
        return;
    }
    if (s_sendToTarget.lockSticks &&
        (uint32_t)(nowMs - s_sendToStartMs) > s_sendToTarget.lockStickTimeMs) {
        s_sendToTarget.lockSticks = false;
    }
    if (!s_sendToTarget.lockSticks && navSticksDeflected()) {
        navSendToAbort();
        return;
    }
    distance = navDistanceToLocalCm(pos, s_sendToTarget.northCm,
                                    s_sendToTarget.eastCm);
    if (distance <= s_sendToTarget.targetRangeCm) {
        if (s_sendToTarget.altitudeTargetRangeCm > 0) {
            int32_t delta = pos->altMm / 10 - s_sendToTarget.altCm;

            if (navAbsI32(delta) < s_sendToTarget.altitudeTargetRangeCm) {
                s_sendToTarget.lockSticks = false;
                s_sendToActive = false;
                s_sendToPhase = SEND_TO_FINISHED;
            }
        } else {
            s_sendToTarget.lockSticks = false;
            s_sendToActive = false;
            s_sendToPhase = SEND_TO_FINISHED;
        }
    }
}

navSendToState_t *navSendToTarget(void)
{
    return &s_sendToTarget;
}

void navSendToActivate(void)
{
    /* iNav activateSendTo() aborts fixed-wing launch before the FSM switch. */
    s_forcedPosHoldActive = false;
    s_sendToActive = true;
    s_sendToPhase = SEND_TO_INITIALIZE;
    s_sendToStartMs = platformMillis();
}

void navSendToAbort(void)
{
    s_sendToActive = false;
    s_sendToPhase = SEND_TO_IDLE;
    s_sendToTarget.lockSticks = false;
}

bool navSendToIsActive(void)
{
    return s_sendToActive;
}

navSendToPhase_t navSendToGetPhase(void)
{
    return s_sendToPhase;
}

void navForcedPosHoldActivate(void)
{
    s_sendToActive = false;
    s_sendToPhase = SEND_TO_IDLE;
    s_forcedPosHoldActive = true;
    navCapturePosHold();
}

void navForcedPosHoldAbort(void)
{
    s_forcedPosHoldActive = false;
}

bool navForcedPosHoldActive(void)
{
    return s_forcedPosHoldActive;
}

void navHoldCurrentAltitude(void)
{
    const position_t *pos = positionGet();

    if (pos == NULL || !pos->valid) {
        return;
    }
    if (s_mode == NAV_LOITER) {
        s_loiterAltCm = pos->altMm / 10;
        s_loiterAltValid = true;
    } else if (s_mode == NAV_WP) {
        s_wpDesiredAltCm = pos->altMm / 10;
        s_wpAltValid = true;
    }
}

/* Forced RTH and emergency landing outrank every fence action. */
static void navAbortFenceActions(void)
{
    s_sendToActive = false;
    s_sendToPhase = SEND_TO_IDLE;
    s_sendToTarget.lockSticks = false;
    s_forcedPosHoldActive = false;
}

/*
 * iNav calculateAndSetActiveWaypoint()/WAYPOINT_PRE_ACTION captures the
 * current altitude and leg distance when the active waypoint is entered.
 */
static void navCaptureWpSegment(const position_t *pos)
{
    const waypoint_t *wp = waypointActive();

    s_wpAltHold = false;
    s_wpTurnSmoothingActive = false;
    s_wpNextTurnAngleCdeg = -1;
    s_wpNextTurnAngleValid = false;
    if (pos == NULL || !pos->valid || wp == NULL) {
        s_wpSegmentValid = false;
        s_wpAltValid = false;
        s_wpInitialBearingValid = false;
        return;
    }
    s_wpInitialAltCm = pos->altMm / 10;
    s_wpInitialDistanceCm = waypointDistanceCm(pos, wp);
    s_wpInitialBearingCdeg = waypointBearingCdeg(pos, wp);
    s_wpInitialBearingValid = true;
    s_wpDesiredAltCm = s_wpInitialAltCm;
    s_wpSegmentIndex = waypointActiveIndex();
    s_wpSegmentValid = true;
    s_wpAltValid = true;
    s_wpLegCourseCdeg = navBearingBetweenWaypointsCdeg(&s_prevWp, wp);
    if (s_navCfg.fwWpTurnSmoothing != 0) {
        int32_t wpNorthCm;
        int32_t wpEastCm;
        int32_t nextNorthCm;
        int32_t nextEastCm;

        /* navigation.c:4176-4183: nextTurnAngle is the signed angle between
         * the leg into this waypoint and the leg to the next one. */
        if (positionProjectE7(wp->lat, wp->lon, &wpNorthCm, &wpEastCm) &&
            navNextWpLocalCm(&nextNorthCm, &nextEastCm)) {
            s_wpNextTurnAngleCdeg = navWrap18000(
                navBearingBetweenLocalCdeg(wpNorthCm, wpEastCm, nextNorthCm,
                                           nextEastCm) -
                s_wpLegCourseCdeg);
            s_wpNextTurnAngleValid = true;
        }
    }
}

static bool navWpAltitudeReached(const position_t *pos,
                                 const waypoint_t *wp)
{
    const int32_t tolerance = s_navCfg.wpEnforceAltitudeCm;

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
    s_rthOverrideHoldStartMs[0] = 0U;
    s_rthOverrideHoldStartMs[1] = 0U;
    s_rthClimbCenterSet = false;
    /* navigation.c:1505-1507 clears landAborted when RTH_INITIALIZE is
     * entered from a state other than FW_LANDING_ABORT.  This reset runs only
     * on a fresh RTH activation (navSetMode with !wasRthActive), so the latch
     * survives the abort->RTH re-entry, which is the iNav behaviour. */
    s_rthAutolandAborted = false;
    s_rthSanityInitialized = false;
    s_rthSanityOk = true;
    s_rthSanityLastCheckMs = 0U;
    s_rthSanityMinDistanceCm = 0;
    s_autolandActive = false;
    s_autolandIdleLatched = false;
    s_autolandLanded = false;
    s_rthLandingDescentCms = 0;
    if (fwAutolandStage() != FW_AUTOLAND_STAGE_NONE) {
        fwAutolandReset();
    }
}

/* navigation.c:3148-3156 initializeRTHSanityChecker(). */
static void navRthSanityInit(const position_t *pos)
{
    s_rthSanityLastCheckMs = platformMillis();
    s_rthSanityOk = true;
    s_rthSanityMinDistanceCm =
        (pos != NULL && pos->valid) ? waypointDistanceCm(pos, &s_home) : 0;
}

/* navigation.c:3158-3190 validateRTHSanityChecker(): 10 Hz, compares the
 * current distance to the closest distance seen so far. */
static bool navRthSanityValidate(const position_t *pos, uint32_t nowMs)
{
    const int32_t thresholdCm = s_navCfg.rthAbortThreshold;
    int32_t distanceCm;

    if (thresholdCm == 0) {
        return true;
    }
    /* navigation.c:3161-3175: an estimated fix may jump after the real fix
     * returns, so the checker is bypassed and rescheduled 5 s later. */
    if (STATE(GPS_ESTIMATED_FIX)) {
        s_rthSanityMinDistanceCm = INT32_MAX;
        s_rthSanityLastCheckMs = nowMs + 5000U;
        return true;
    }
    if ((int32_t)(nowMs - s_rthSanityLastCheckMs) <= 100) {
        return s_rthSanityOk;
    }
    s_rthSanityLastCheckMs = nowMs;
    if (pos == NULL || !pos->valid) {
        return s_rthSanityOk;
    }
    distanceCm = waypointDistanceCm(pos, &s_home);
    if (distanceCm < s_rthSanityMinDistanceCm) {
        s_rthSanityMinDistanceCm = distanceCm;
    } else {
        s_rthSanityOk =
            (distanceCm - s_rthSanityMinDistanceCm) < thresholdCm;
    }
    return s_rthSanityOk;
}

/*
 * The RTH enroute target is the initial altitude target unchanged; no zone
 * altitude coupling applies in this reduced navigation model.
 */
static int32_t navRthSafeAltitudeTarget(int32_t targetAltCm)
{
    return targetAltCm;
}

static void navEnterRth(void)
{
    navResetWpActions();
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

static int32_t navWrap18000(int32_t cdeg)
{
    cdeg %= NAV_CDEG_PER_REV;
    if (cdeg > NAV_CDEG_HALF_REV) {
        cdeg -= NAV_CDEG_PER_REV;
    } else if (cdeg < -NAV_CDEG_HALF_REV) {
        cdeg += NAV_CDEG_PER_REV;
    }
    return cdeg;
}

static q15_t navSinCdeg(int32_t cdeg)
{
    q15_t sine;
    q15_t cosine;

    radSinCos(cdegToRad(navNormalizeCdeg(cdeg)), &sine, &cosine);
    return sine;
}

typedef struct {
    int32_t previousCm;
    uint32_t previousMs;
    q16_t rateCms; /* Q16.16 cm/s, filtered */
} navCrossTrackState_t;

static navCrossTrackState_t s_crossTrack;

static void navCrossTrackReset(void)
{
    memset(&s_crossTrack, 0, sizeof(s_crossTrack));
}

/*
 * navigation_fixedwing.c:426-450: the cross-track rate is sampled at 20 Hz,
 * ignores steps of 10 cm or less, rejects steps of 500 cm or more and is
 * smoothed with a 3 Hz PT1 filter.
 */
static void navCrossTrackUpdate(uint32_t nowMs, int32_t crossTrackCm)
{
    int32_t delta;
    uint32_t elapsed;
    q16_t dt;
    q16_t rate;
    q16_t rc;
    q16_t alpha;

    if (s_crossTrack.previousMs == 0U) {
        s_crossTrack.previousCm = crossTrackCm;
        s_crossTrack.previousMs = nowMs;
        return;
    }
    elapsed = nowMs - s_crossTrack.previousMs;
    if (elapsed < (uint32_t)NAV_FW_CROSS_TRACK_PERIOD_MS) {
        return;
    }
    delta = s_crossTrack.previousCm - crossTrackCm;
    if (navAbsI32(delta) <= NAV_FW_CROSS_TRACK_MIN_STEP_CM) {
        return;
    }
    dt = (q16_t)(((int64_t)elapsed * Q16_ONE) / 1000);
    rate = s_crossTrack.rateCms;
    if (navAbsI32(delta) < NAV_FW_CROSS_TRACK_MAX_STEP_CM) {
        rate = (q16_t)(((int64_t)delta * 1000 * Q16_ONE) / elapsed);
    }
    rc = (q16_t)(((int64_t)1000 * Q16_ONE * Q16_ONE) /
                 ((int64_t)RAD_2PI * NAV_FW_CROSS_TRACK_FILTER_MILLIHZ));
    alpha = (rc + dt > 0)
                ? (q16_t)(((int64_t)dt * Q16_ONE) / (rc + dt))
                : (q16_t)Q16_ONE;
    s_crossTrack.rateCms =
        (q16_t)((int64_t)s_crossTrack.rateCms +
                q16Mul(alpha, rate - s_crossTrack.rateCms));
    s_crossTrack.previousCm = crossTrackCm;
    s_crossTrack.previousMs = nowMs;
}

/*
 * navigation_fixedwing.c:396-412: the virtual course point is the active
 * waypoint shifted back along the leg course by the remaining waypoint
 * distance; the cross-track error is the distance from the aircraft to it.
 */
static int32_t navWpCrossTrackCm(const position_t *pos, const waypoint_t *wp,
                                 int32_t courseCdeg, int32_t wpDistanceCm)
{
    int32_t wpNorth;
    int32_t wpEast;
    q15_t sine;
    q15_t cosine;
    int64_t virtualNorth;
    int64_t virtualEast;

    if (!positionProjectE7(wp->lat, wp->lon, &wpNorth, &wpEast)) {
        return 0;
    }
    radSinCos(cdegToRad(courseCdeg), &sine, &cosine);
    virtualNorth = (int64_t)wpNorth - ((int64_t)wpDistanceCm * cosine) / 32768;
    virtualEast = (int64_t)wpEast - ((int64_t)wpDistanceCm * sine) / 32768;
    return navDistanceToLocalCm(pos, (int32_t)virtualNorth,
                                (int32_t)virtualEast);
}

static int32_t navBearingBetweenLocalCdeg(int32_t fromNorthCm,
                                          int32_t fromEastCm,
                                          int32_t toNorthCm,
                                          int32_t toEastCm)
{
    int64_t deltaNorth = (int64_t)toNorthCm - fromNorthCm;
    int64_t deltaEast = (int64_t)toEastCm - fromEastCm;
    int64_t scale = navAbsI32((int32_t)deltaNorth);
    q15_t x;
    q15_t y;

    if (navAbsI32((int32_t)deltaEast) > scale) {
        scale = navAbsI32((int32_t)deltaEast);
    }
    if (scale <= 0) {
        return 0;
    }
    x = (q15_t)((deltaNorth * 32767) / scale);
    y = (q15_t)((deltaEast * 32767) / scale);
    return navNormalizeCdeg(radToCdeg(radAtan2(y, x)));
}

/* Bearing between two stored waypoints, centidegrees (leg course). */
static int32_t navBearingBetweenWaypointsCdeg(const waypoint_t *from,
                                              const waypoint_t *to)
{
    int32_t fromNorth;
    int32_t fromEast;
    int32_t toNorth;
    int32_t toEast;

    if (from == NULL || to == NULL ||
        !positionProjectE7(from->lat, from->lon, &fromNorth, &fromEast) ||
        !positionProjectE7(to->lat, to->lon, &toNorth, &toEast)) {
        return 0;
    }
    return navBearingBetweenLocalCdeg(fromNorth, fromEast, toNorth, toEast);
}

/*
 * navigation.c:3007-3030 getLocalPosNextWaypoint(): the next geographic
 * waypoint.  The project does not resolve JUMP chains and gives up like the
 * official "too complicated" branch (navigation.c:3023); SET_POI and SET_HEAD
 * are not geographic targets.
 */
static bool navNextWpLocalCm(int32_t *northCm, int32_t *eastCm)
{
    const uint16_t next = (uint16_t)(waypointActiveIndex() + 1U);
    waypoint_t wp;

    if (next > waypointCount() || !waypointGet(next, &wp)) {
        return false;
    }
    if (wp.action == NAV_WP_ACTION_SET_POI ||
        wp.action == NAV_WP_ACTION_SET_HEAD ||
        wp.action == NAV_WP_ACTION_JUMP ||
        wp.action == NAV_WP_ACTION_RTH ||
        wp.action == NAV_WP_ACTION_LAND) {
        return false;
    }
    return positionProjectE7(wp.lat, wp.lon, northCm, eastCm);
}

/*
 * navigation_fixedwing.c:301-331: turn smoothing is armed once the distance
 * to the waypoint drops below velXY + navLoiterRadius * turnStartFactor.
 * ON uses turnAngle / 6000 as the factor, ON-CUT the tangent factor clamped
 * to 1..2.  Matches turns wider than 30 deg and narrower than 160 deg.
 */
static void navWpTurnSmoothingStep(const position_t *pos)
{
    const waypoint_t *active = waypointActive();
    const int32_t mode = s_navCfg.fwWpTurnSmoothing;
    int32_t angleCdeg;
    int32_t radiusCm;
    int32_t factorQ16;
    int64_t triggerCm;

    s_wpTurnSmoothingActive = false;
    if (mode == 0 || s_mode != NAV_WP || pos == NULL || !pos->valid ||
        active == NULL || !s_wpNextTurnAngleValid) {
        return;
    }
    if (active->action != NAV_WP_ACTION_WAYPOINT &&
        active->action != NAV_WP_ACTION_HOLD_TIME) {
        return;
    }
    angleCdeg = navAbsI32(s_wpNextTurnAngleCdeg);
    if (angleCdeg <= NAV_FW_TURN_SMOOTH_MIN_CDEG ||
        angleCdeg >= NAV_FW_TURN_SMOOTH_MAX_CDEG) {
        return;
    }
    radiusCm = s_navCfg.fwLoiterRadiusCm;
    if (mode == 1) {
        factorQ16 = (int32_t)(((int64_t)angleCdeg * Q16_ONE) / 6000);
    } else {
        q15_t sine;
        q15_t cosine;

        radSinCos(cdegToRad(angleCdeg / 2), &sine, &cosine);
        factorQ16 = cosine > 0
                        ? (int32_t)(((int64_t)sine * Q16_ONE) / cosine)
                        : 2 * Q16_ONE;
        if (factorQ16 < Q16_ONE) {
            factorQ16 = Q16_ONE;
        } else if (factorQ16 > 2 * Q16_ONE) {
            factorQ16 = 2 * Q16_ONE;
        }
    }
    triggerCm = (int64_t)pos->groundSpeedCms +
                ((int64_t)radiusCm * factorQ16) / Q16_ONE;
    if ((int64_t)waypointDistanceCm(pos, active) < triggerCm) {
        s_wpTurnSmoothingActive = true;
    }
}

/*
 * navigation_fixedwing.c:312-321: the loiter centre sits one radius from the
 * waypoint on the bisector of the turn, and the turn direction follows the
 * sign of nextTurnAngle (positive = right).
 */
static int32_t navWpSmoothedHeading(const position_t *pos,
                                    const waypoint_t *active)
{
    int32_t wpNorthCm;
    int32_t wpEastCm;
    int32_t radiusCm = s_navCfg.fwLoiterRadiusCm;
    int32_t centerBearingCdeg;
    int32_t centerNorthCm;
    int32_t centerEastCm;
    q15_t sine;
    q15_t cosine;

    if (!positionProjectE7(active->lat, active->lon, &wpNorthCm,
                           &wpEastCm)) {
        return waypointBearingCdeg(pos, active);
    }
    centerBearingCdeg = navNormalizeCdeg(
        navWrap18000(s_wpNextTurnAngleCdeg - NAV_CDEG_HALF_REV) / 2 +
        s_wpLegCourseCdeg + NAV_CDEG_HALF_REV);
    radSinCos(cdegToRad(centerBearingCdeg), &sine, &cosine);
    centerNorthCm =
        wpNorthCm + (int32_t)(((int64_t)radiusCm * cosine) / 32768);
    centerEastCm =
        wpEastCm + (int32_t)(((int64_t)radiusCm * sine) / 32768);
    return navLoiterTargetBearingLocalDir(
        pos, centerNorthCm, centerEastCm, true,
        s_wpNextTurnAngleCdeg > 0 ? 1 : -1);
}

/*
 * navigation_fixedwing.c:405-463: waypoint tracking is off unless
 * nav_fw_wp_tracking_accuracy is non-zero; the aircraft is then pulled toward
 * the course line with a rate-matched convergence that is clipped to the
 * cross-track error and to nav_fw_wp_tracking_max_angle.
 */
static int32_t navWaypointHeading(const position_t *pos,
                                  const waypoint_t *active, int32_t cogCdeg,
                                  uint32_t nowMs)
{
    int32_t wpDistanceCm = waypointDistanceCm(pos, active);
    int32_t bearing = waypointBearingCdeg(pos, active);
    int32_t accuracy = s_navCfg.fwWpTrackingAccuracy;
    int32_t courseBearing;
    int32_t crossTrackCm;
    int32_t angleLimit;
    int32_t maxApproachCms;
    int32_t desiredCms;
    int64_t factor;
    int32_t limit;

    /* navigation_fixedwing.c:311-330: ON flies the loiter turn, ON-CUT keeps
     * the normal target and only changes the arrival test. */
    if (s_wpTurnSmoothingActive &&
        s_navCfg.fwWpTurnSmoothing == 1) {
        return navWpSmoothedHeading(pos, active);
    }
    if (accuracy <= 0) {
        return bearing;
    }
    courseBearing = navBearingBetweenWaypointsCdeg(&s_prevWp, active);
    crossTrackCm = navWpCrossTrackCm(pos, active, courseBearing, wpDistanceCm);
    navCrossTrackUpdate(nowMs, crossTrackCm);

    if (!(navAbsI32(navWrap18000(bearing - cogCdeg)) < 9000 ||
          wpDistanceCm < 1000) ||
        crossTrackCm <= accuracy * 100) {
        return bearing;
    }

    angleLimit = s_navCfg.fwWpTrackingMaxAngle * 100;
    maxApproachCms = (int32_t)(((int64_t)pos->groundSpeedCms *
                                navSinCdeg(angleLimit)) / 32768);
    desiredCms = crossTrackCm / 3;
    if (desiredCms < 50) {
        desiredCms = 50;
    }
    if (desiredCms > maxApproachCms) {
        desiredCms = maxApproachCms;
    }
    if (desiredCms <= 0) {
        return bearing;
    }

    factor = ((int64_t)crossTrackCm *
              ((int64_t)desiredCms * Q16_ONE - s_crossTrack.rateCms)) /
             ((int64_t)desiredCms * Q16_ONE);
    if (factor < 0) {
        factor = -factor;
    }
    if (navWrap18000(courseBearing - bearing) < 0) {
        factor = -factor;
    }
    limit = crossTrackCm < 1000 ? 1000 : crossTrackCm;
    if (limit > angleLimit) {
        limit = angleLimit;
    }
    if (factor > limit) {
        factor = limit;
    } else if (factor < -limit) {
        factor = -limit;
    }
    return navNormalizeCdeg(courseBearing - (int32_t)factor);
}

/*
 * navigation_fixedwing.c:284-340: the loiter target sits on the loiter circle
 * 45 degrees ahead of the aircraft in the turn direction; outside the
 * radius / TAN_15DEG capture distance the aircraft heads straight at the
 * center.
 */
static int32_t navLoiterTargetBearingLocalDir(const position_t *pos,
                                               int32_t centerNorthCm,
                                               int32_t centerEastCm,
                                               bool forceCircular,
                                               int8_t direction)
{
    int32_t distanceCm = navDistanceToLocalCm(pos, centerNorthCm, centerEastCm);
    int32_t radiusCm = s_navCfg.fwLoiterRadiusCm;
    int64_t captureCm;
    int32_t wpNorth = centerNorthCm;
    int32_t wpEast = centerEastCm;
    int64_t offsetNorth;
    int64_t offsetEast;
    int64_t scale;
    q15_t x;
    q15_t y;
    int32_t angleCdeg;
    int32_t targetNorth;
    int32_t targetEast;
    q15_t sine;
    q15_t cosine;

    if (!forceCircular) {
        captureCm = ((int64_t)radiusCm * 100000) / NAV_FW_LOITER_TAN15_X100000;
        if (distanceCm <= 50 || (int64_t)distanceCm > captureCm) {
            return navBearingToLocalCmCdeg(pos, wpNorth, wpEast);
        }
    }
    if (distanceCm <= 50) {
        return s_haveHeading ? s_lastHeadingCdeg : 0;
    }

    offsetNorth = (int64_t)pos->northCm - wpNorth;
    offsetEast = (int64_t)pos->eastCm - wpEast;
    scale = navAbsI32((int32_t)offsetNorth);
    if (navAbsI32((int32_t)offsetEast) > scale) {
        scale = navAbsI32((int32_t)offsetEast);
    }
    if (scale <= 0) {
        return navBearingToLocalCmCdeg(pos, wpNorth, wpEast);
    }
    x = (q15_t)((offsetNorth * 32767) / scale);
    y = (q15_t)((offsetEast * 32767) / scale);
    angleCdeg = navNormalizeCdeg(radToCdeg(radAtan2(y, x)));
    angleCdeg = navNormalizeCdeg(angleCdeg + (int32_t)direction * 4500);
    radSinCos(cdegToRad(angleCdeg), &sine, &cosine);
    targetNorth = wpNorth + (int32_t)(((int64_t)radiusCm * cosine) / 32768);
    targetEast = wpEast + (int32_t)(((int64_t)radiusCm * sine) / 32768);
    return navBearingToLocalCmCdeg(pos, targetNorth, targetEast);
}

static int32_t navLoiterTargetBearingLocal(const position_t *pos,
                                           int32_t centerNorthCm,
                                           int32_t centerEastCm,
                                           bool forceCircular)
{
    return navLoiterTargetBearingLocalDir(pos, centerNorthCm, centerEastCm,
                                          forceCircular,
                                          fwPositionLoiterDirection());
}

static int32_t navLoiterTargetBearing(const position_t *pos,
                                      const waypoint_t *center,
                                      bool forceCircular)
{
    int32_t centerNorth;
    int32_t centerEast;

    if (center == NULL ||
        !positionProjectE7(center->lat, center->lon, &centerNorth,
                           &centerEast)) {
        return waypointBearingCdeg(pos, center);
    }
    return navLoiterTargetBearingLocal(pos, centerNorth, centerEast,
                                       forceCircular);
}

static int32_t navLoiterHeading(const position_t *pos)
{
    return navLoiterTargetBearing(pos, &s_loiterCenter, true);
}

/*
 * iNav navigation.c:2898-2960 updateDesiredRTHAltitude().  Home altitude is
 * zero in the local frame because N3 subtracts the origin altitude.
 */
static void navRthInitialize(const position_t *pos, const gnssFix_t *fix)
{
    const int32_t homeAltCm = 0;
    int32_t currentAltCm = pos->altMm / 10;
    int32_t rthAltCm = s_navCfg.rthAltitudeCm;
    int32_t mode = s_navCfg.rthAltMode;
    int32_t climbFirst = s_navCfg.rthClimbFirst;
    int32_t stageMode = s_navCfg.rthClimbFirstStageMode;
    int32_t stageAltCm = s_navCfg.rthClimbFirstStageAltitudeCm;
    int32_t homeAltitudeCm = s_navCfg.rthHomeAltitudeCm;
    int32_t startDistanceM = s_navCfg.rthLinearDescentStartDistance;
    bool useLinear = s_navCfg.rthUseLinearDescent != 0;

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
    int32_t radiusCm;

    if (!s_rthLinearDescent) {
        return navRthSafeAltitudeTarget(s_rthFinalAltCm);
    }

    distanceCm = waypointDistanceCm(pos, &s_home);
    /*
     * navigation.c:1700-1712 rthGetHomeTargetPosition(): the proportional
     * profile is measured over the initial distance minus the loiter radius,
     * so the descent reaches the final altitude at the loiter circle.
     */
    radiusCm = s_navCfg.fwLoiterRadiusCm;
    spanCm = s_rthInitialDistanceCm - radiusCm;
    if (spanCm < 100) {
        return navRthSafeAltitudeTarget(s_rthFinalAltCm);
    }
    if (distanceCm < 0) {
        distanceCm = 0;
    } else if (distanceCm > spanCm) {
        distanceCm = spanCm;
    }
    target = (int64_t)s_rthFinalAltCm +
             ((int64_t)(s_rthInitialAltCm - s_rthFinalAltCm) * distanceCm) /
                 spanCm;
    return navRthSafeAltitudeTarget((int32_t)target);
}

/* iNav navigation.c:4925-4940 navigationRTHAllowsLanding(). */
static bool navRthLandingAllowed(void)
{
    int32_t allow = s_navCfg.rthAllowLanding;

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

/*
 * navigation.c:1826-1857: a fixed wing enters FW autoland from RTH_LANDING
 * when the safehome selected by findNearestSafeHome() has an approach
 * configuration.  The landing position is safehomeState.nearestSafeHome
 * (navigation.c:1849), whose altitude is the relative zero of
 * findNearestSafeHome() (navigation.c:3304-3311).
 */
static bool navStartRthAutoland(void)
{
    const safehomeState_t *state = safehomeStateGet();
    const navFwAutolandApproach_t *approach;
    int32_t homeAltCm = 0;
    int32_t originAltMm;
    int32_t landAltAgl;
    int32_t approachAltAgl;

    if (state == NULL || state->index < 0) {
        return false;
    }
    approach = fwAutolandApproach((uint8_t)state->index);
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
    fwAutolandStart(state->northCm, state->eastCm, 0,
                    (uint8_t)state->index, landAltAgl, approachAltAgl,
                    platformMillis());
    s_autolandIdleLatched = false;
    s_autolandLanded = false;
    s_autolandActive = true;
    return true;
}

static void navRthLand(const position_t *pos)
{
    (void)pos;
    s_rthPhase = NAV_RTH_PHASE_LANDING;
    s_landingHeadingCdeg = s_homeHeadingCdeg;
    s_autolandLanded = false;
    s_autolandIdleLatched = false;
    if (!s_rthAutolandAborted && navStartRthAutoland()) {
        return;
    }
    /*
     * navigation.c:1860-1880 descends with the land profile when no FW
     * approach is configured.  navRthLandingStep() stores the ramp and
     * navGetLandingDescentRateCmS() hands it to navSlot(); the altitude
     * target remains the RTH_HOME_FINAL_LAND elevation.
     */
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

    if (s_navCfg.rthAltControlOverride == 0 ||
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

static void navRunAutoland(const position_t *pos, uint32_t nowMs,
                           bool missionApproach);

/* navigation.c:1756-1767 navOnEnteringState_NAV_STATE_RTH_LOITER_PRIOR_TO_LANDING
 * and navigation.c:1793-1801 NAV_STATE_RTH_LOITER_ABOVE_HOME. */
static void navRthLoiterStep(const position_t *pos, uint32_t nowMs)
{
    if (!navRthSanityValidate(pos, nowMs)) {
        navEmergencyLandingRequest(NAV_EMERG_CAUSE_RTH);
        return;
    }
    navEnterLoiter(&s_home);
}

/* navigation.c:1803-1880 navOnEnteringState_NAV_STATE_RTH_LANDING. */
static void navRthLandingStep(const position_t *pos, uint32_t nowMs)
{
    if (!s_autolandActive) {
        s_rthLandingDescentCms = navRthLandingDescentRateCmS(
            pos != NULL ? pos->altMm / 10 : 0);
    }
    if (s_autolandActive) {
        /* The FSM left RTH_LANDING for FW_LANDING (navigation.c:1856), so the
         * RTH sanity check no longer applies to this phase. */
        navRunAutoland(pos, nowMs, false);
        if (!s_autolandActive) {
            /* navigation.c:2557-2564 FW_LANDING_ABORT returns to RTH. */
            s_rthAutolandAborted = true;
            s_rthSanityInitialized = false;
            s_rthPhase = NAV_RTH_PHASE_INITIALIZE;
        } else if (s_autolandLanded) {
            s_rthPhase = NAV_RTH_PHASE_FINISHED;
        }
        return;
    }
    if (!navRthSanityValidate(pos, nowMs)) {
        navEmergencyLandingRequest(NAV_EMERG_CAUSE_RTH);
        return;
    }
    /* navigation.c:1812-1813 SUCCESS -> RTH_FINISHING -> RTH_FINISHED. */
    if ((rcOutputIsArmed != NULL && !rcOutputIsArmed()) ||
        STATE(LANDING_DETECTED)) {
        s_rthPhase = NAV_RTH_PHASE_FINISHED;
        s_autolandIdleLatched = true;
        s_autolandLanded = true;
    }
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
    if (s_rthPhase == NAV_RTH_PHASE_FINISHED) {
        return;
    }
    if (s_rthPhase == NAV_RTH_PHASE_LOITER && s_mode == NAV_RTH) {
        navRthLoiterStep(pos, nowMs);
        return;
    }
    if (s_rthPhase == NAV_RTH_PHASE_LANDING) {
        navRthLandingStep(pos, nowMs);
        return;
    }
    if (s_rthPhase == NAV_RTH_PHASE_INITIALIZE) {
        navRthInitialize(pos, fix);
    }
    if (s_rthPhase == NAV_RTH_PHASE_CLIMB && navRthClimbComplete(pos)) {
        s_rthPhase = NAV_RTH_PHASE_HEAD_HOME;
    }
    if (s_rthPhase == NAV_RTH_PHASE_HEAD_HOME && !s_rthSanityInitialized) {
        /* navigation.c:1597-1600: the sanity checker starts after climb-out. */
        navRthSanityInit(pos);
        s_rthSanityInitialized = true;
    }
    if (s_rthPhase == NAV_RTH_PHASE_HEAD_HOME &&
        !navRthSanityValidate(pos, nowMs)) {
        navEmergencyLandingRequest(NAV_EMERG_CAUSE_RTH);
        return;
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

static int32_t navTargetHeading(const position_t *pos, int32_t cogCdeg,
                                uint32_t nowMs)
{
    if (s_mode == NAV_WP) {
        const waypoint_t *active = waypointActive();

        if (active == NULL) {
            return 0;
        }
        return navWaypointHeading(pos, active, cogCdeg, nowMs);
    }

    if (s_mode == NAV_RTH) {
        if (s_rthPhase == NAV_RTH_PHASE_CLIMB) {
            int32_t climbFirst = s_navCfg.rthClimbFirst;

            if (climbFirst == NAV_RTH_CLIMB_ON_FW_SPIRAL &&
                s_rthClimbCenterSet) {
                return navLoiterTargetBearing(pos, &s_rthClimbCenter, true);
            }
            /* navigation.c:1626-1631: the climb stage sets only the Z
             * target, so the desired heading remains the actual course. */
            return cogCdeg;
        }
        if (s_rthPhase == NAV_RTH_PHASE_LANDING) {
            /* navigation.c:1722: on arrival the desired heading stays
             * homePosition.heading; the landing state only updates Z. */
            return s_landingHeadingCdeg;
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
    if (!navWpArrived(pos, active)) {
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
    s_autolandLanded = false;
    s_autolandActive = true;
    return true;
}

/* navigation_fixedwing.c:2351-2355: a roll/pitch stick beyond
 * nav_fw_launch_land_abort_deadband aborts the landing approach. */
static bool navLandAbortStick(void)
{
    const rcChannels_t *rc = rxGetChannels != NULL ? rxGetChannels() : NULL;
    const fwLaunchConfig_t *launchCfg =
        fwLaunchConfig != NULL ? fwLaunchConfig() : NULL;
    int32_t deadband = launchCfg != NULL
                           ? (int32_t)launchCfg->launch_land_abort_deadband
                           : NAV_LAUNCH_LAND_ABORT_DEADBAND_DEFAULT;
    int32_t roll;
    int32_t pitch;

    if (rc == NULL || rc->count < 2U) {
        return false;
    }
    roll = (int32_t)rc->channel[0].data - 1500;
    pitch = (int32_t)rc->channel[1].data - 1500;
    if (roll < 0) roll = -roll;
    if (pitch < 0) pitch = -pitch;
    return roll > deadband || pitch > deadband;
}

static void navRunAutoland(const position_t *pos, uint32_t nowMs,
                           bool missionApproach)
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
    if (!s_autolandLanded &&
        (stage == FW_AUTOLAND_STAGE_CLIMB_TO_LOITER ||
         stage == FW_AUTOLAND_STAGE_LOITER ||
         stage == FW_AUTOLAND_STAGE_APPROACH ||
         stage == FW_AUTOLAND_STAGE_GLIDE) &&
        navLandAbortStick()) {
        fwAutolandAbort();
        stage = FW_AUTOLAND_STAGE_ABORT;
    }
    if (stage == FW_AUTOLAND_STAGE_ABORT) {
        /*
         * navigation.c:2557-2564 FW_LANDING_ABORT: a mission approach
         * returns to the waypoint mission (landWp); the RTH caller restarts
         * RTH_INITIALIZE instead (navigation.c:1189).
         */
        s_autolandActive = false;
        s_autolandIdleLatched = false;
        s_autolandLanded = false;
        fwAutolandReset();
        /* navigation.c:1843/2560 fwLandState.landAborted: latch the abort so
         * the same approach is not started again on the next tick. */
        s_rthAutolandAborted = true;
        if (missionApproach) {
            (void)navSetMode(NAV_WP);
        }
    } else if (stage == FW_AUTOLAND_STAGE_FINISHED) {
        /*
         * navigation.c:1164-1174 (state table) and :2548-2554 (onEntry)
         * FW_LANDING_FINISHED: stay landed.  The previous code switched to
         * LOITER and resumed cruise throttle.
         */
        s_autolandIdleLatched = true;
        s_autolandLanded = true;
    } else if (stage == FW_AUTOLAND_STAGE_NONE) {
        s_autolandIdleLatched = false;
        s_autolandLanded = false;
        s_autolandActive = false;
        fwAutolandReset();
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
        int32_t rollDdeg = s_navCfg.failsafeFwRollAngle;
        int32_t yawDps = s_navCfg.failsafeFwYawRate;

        rollDeg = (q16_t)((int64_t)rollDdeg * Q16_ONE / 10);
        yawRateDps = (q16_t)((int64_t)yawDps * Q16_ONE);
    }

    out->rollDeg = rollDeg;
    out->pitchDeg = 0;
    if (pos != NULL && pos->valid && altBaroClimbValid()) {
        int32_t descentCms = (int32_t)fwAltitudeEmergencyLandingSpeedCms();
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
        int32_t pitchDdeg = s_navCfg.failsafeFwPitchAngle;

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

static uint32_t s_lastNavUs;

/* navigation_fixedwing.c:505-530 uses the real position-update interval,
 * clamped to MAX_POSITION_UPDATE_INTERVAL_US (navigation_private.h:48). */
static uint32_t navPositionDeltaUs(void)
{
    uint32_t nowUs = platformMicros();
    uint32_t deltaUs = s_lastNavUs == 0U ? 100000U : nowUs - s_lastNavUs;

    s_lastNavUs = nowUs;
    if (deltaUs == 0U || deltaUs > 200000U) {
        return 100000U;
    }
    return deltaUs;
}

static void navBuildHeadingOutput(int32_t targetHeading, const gnssFix_t *fix,
                                  const attitudeSnapshot_t *att,
                                  controlSetpoint_t *out)
{
    int32_t currentHeading = navCurrentHeading(fix, att);
    q16_t rollDeg;
    q16_t yawRateDps;

    fwPositionUpdate(navPositionDeltaUs(), targetHeading, currentHeading,
                     &rollDeg, &yawRateDps);

    out->rollDeg = rollDeg;
    out->pitchDeg = 0;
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

static void navBuildOutput(const position_t *pos, const gnssFix_t *fix,
                           const attitudeSnapshot_t *att,
                           controlSetpoint_t *out)
{
    int32_t currentHeading = navCurrentHeading(fix, att);
    int32_t targetHeading;

    if (s_autolandLanded) {
        /* FW_LANDING_FINISHED keeps the motor idle and commands no attitude. */
        navClearOutput(out);
        out->valid = true;
        out->axesValid = false;
        out->axis[3] = 0;
        return;
    }
    if (s_autolandActive &&
        s_autolandOutput.stage == FW_AUTOLAND_STAGE_LOITER) {
        int32_t landNorth;
        int32_t landEast;
        int32_t landAlt;

        /* navigation.c:2459-2462: LOITER holds the land point with
         * NAV_CTL_POS, so the fixed-wing controller flies the 45-degree
         * circular target instead of straight at the centre. */
        if (fwAutolandWaypointPosition(FW_AUTOLAND_WP_LAND, &landNorth,
                                       &landEast, &landAlt) &&
            pos != NULL) {
            targetHeading = navLoiterTargetBearingLocal(pos, landNorth,
                                                        landEast, true);
        } else {
            targetHeading = s_autolandOutput.targetHeadingCdeg;
        }
    } else {
        targetHeading = (s_autolandActive && s_autolandOutput.active)
                            ? s_autolandOutput.targetHeadingCdeg
                            : navTargetHeading(pos, currentHeading,
                                               platformMillis());
    }
    navBuildHeadingOutput(targetHeading, fix, att, out);
    if (s_autolandActive && s_autolandOutput.havePitchOverride) {
        /*
         * iNav navigation_fixedwing.c:669-675 negates the positive-nose-up
         * glide/flare pitch into the nose-down-positive rcCommand frame.
         */
        out->pitchDeg = (q16_t)(-(int32_t)s_autolandOutput.pitchOverrideDdeg *
                                Q16_ONE / 10);
    }
}

/*
 * iNav SEND_TO / POSHOLD_3D output: NAV_CTL_POS|NAV_CTL_ALT with
 * setDesiredPosition(..., NAV_POS_UPDATE_BEARING), i.e. the heading points at
 * the target (send-to) or flies the hold circle (forced pos-hold).
 */
static void navBuildFenceOutput(const position_t *pos, const gnssFix_t *fix,
                                const attitudeSnapshot_t *att,
                                controlSetpoint_t *out)
{
    int32_t targetHeading;

    if (s_forcedPosHoldActive) {
        targetHeading = s_posHoldCenterValid
                            ? navLoiterTargetBearing(pos, &s_posHoldCenter,
                                                     true)
                            : (s_haveHeading ? s_lastHeadingCdeg : 0);
    } else {
        targetHeading = navBearingToLocalCmCdeg(pos, s_sendToTarget.northCm,
                                               s_sendToTarget.eastCm);
    }
    navBuildHeadingOutput(targetHeading, fix, att, out);
}

bool navInit(void)
{
    navBindParams();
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
    s_rthLandingDescentCms = 0;
    s_wpInitialAltCm = 0;
    s_wpInitialDistanceCm = 0;
    s_wpDesiredAltCm = 0;
    s_wpSegmentIndex = 0U;
    s_wpSegmentValid = false;
    s_wpAltValid = false;
    s_wpAltHold = false;
    s_wpInitialBearingCdeg = 0;
    s_wpInitialBearingValid = false;
    s_wpNextTurnAngleCdeg = -1;
    s_wpNextTurnAngleValid = false;
    s_wpTurnSmoothingActive = false;
    navResetWpActions();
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
    s_homeHeadingValid = false;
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
    s_rthAutolandAborted = false;
    s_rthSanityInitialized = false;
    s_rthSanityOk = true;
    s_rthSanityLastCheckMs = 0U;
    s_rthSanityMinDistanceCm = 0;
    s_autolandLanded = false;
    memset(&s_rthClimbCenter, 0, sizeof(s_rthClimbCenter));
    memset(&s_sendToTarget, 0, sizeof(s_sendToTarget));
    s_sendToActive = false;
    s_sendToPhase = SEND_TO_IDLE;
    s_sendToStartMs = 0U;
    s_forcedPosHoldActive = false;
    memset(&s_posHoldCenter, 0, sizeof(s_posHoldCenter));
    s_posHoldCenterValid = false;
    s_posHoldAltCm = 0;
    s_posHoldAltValid = false;
    fwAltitudeSetEmergencyActive(false);
    fwPositionReset();
    navCrossTrackReset();
    fwAutolandReset();
    altEstimatorReset();
    s_initialized = true;
    waypointInit();
    s_wpMissionGeneration = waypointMissionGeneration();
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
static bool navBoxActive(void)
{
    if (IS_RC_MODE_ACTIVE == NULL) {
        return false;
    }
    return IS_RC_MODE_ACTIVE(BOXNAVRTH) || IS_RC_MODE_ACTIVE(BOXNAVWP) ||
           IS_RC_MODE_ACTIVE(BOXNAVPOSHOLD) || IS_RC_MODE_ACTIVE(BOXNAVALTHOLD);
}

static bool navYawHigh(void)
{
    return rxGetChannelValue != NULL && rxGetChannelValue(RC_CHANNEL_YAW) > NAV_YAW_HIGH_US;
}

static bool navFirstWaypointTooFar(void)
{
    const position_t *pos;
    waypoint_t first;
    int32_t safeDistanceM = s_navCfg.wpMaxSafeDistance;

    if (safeDistanceM <= 0 || waypointCount() == 0U) {
        return false;
    }
    pos = positionGet();
    if (pos == NULL || !pos->valid || !waypointGet(1U, &first)) {
        return false;
    }
    return waypointDistanceCm(pos, &first) > safeDistanceM * 100;
}

uint32_t navArmingBlockerMask(void)
{
    if (!navUsesNavigationModes() && !navFailsafeMayRequireNavigationMode()) {
        return 0u;
    }
    if (!navigationPositionEstimateIsHealthy()) {
        if (navYawHigh()) {
            return 0u;
        }
        return NAV_ARMING_BLOCKER_MISSING_GPS_FIX;
    }
    /* navigation.c:4708-4711: nav boxes must be deselected before arming. */
    if ((rcOutputIsArmed == NULL || !rcOutputIsArmed()) && navBoxActive()) {
        return NAV_ARMING_BLOCKER_NAV_IS_ALREADY_ACTIVE;
    }
    /*
     * navigation.c:4715-4721: refuse arming when the first mission waypoint
     * is farther than nav_wp_max_safe_distance, unless the yaw stick bypasses.
     */
    if (navFirstWaypointTooFar() && !navYawHigh()) {
        return NAV_ARMING_BLOCKER_FIRST_WAYPOINT_TOO_FAR;
    }
    return 0u;
}

static bool navMaxAltitudeExempt(void)
{
    return s_rthActive ||
           (s_mode == NAV_WP && s_navCfg.wpEnforceAltitudeCm > 0);
}

int32_t navLimitClimbRateCms(int32_t climbCms, int32_t currentAltCm)
{
    int32_t maxAltCm;

    maxAltCm = s_navCfg.maxAltitudeCm;

    if (maxAltCm <= 0 || navMaxAltitudeExempt()) {
        return climbCms;
    }
    if (climbCms > 0 && currentAltCm >= maxAltCm) {
        return 0;
    }
    return climbCms;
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
        navResetWpActions();
        navCrossTrackReset();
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
            s_wpInitialBearingValid = false;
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
            const position_t *pos = positionGet();
            int32_t minDistCm = (int32_t)safehomeMinRthDistanceCm();
            bool tooClose = pos != NULL && pos->valid && minDistCm > 0 &&
                            waypointDistanceCm(pos, &s_home) < minDistCm;

            navRthReset();
            /*
             * navigation.c:1491-1531: the minimum-distance test runs in
             * navOnEnteringState_NAV_STATE_RTH_INITIALIZE, once per entry.  A
             * pilot RTH inside the radius is refused (navigation.c:1508-1513);
             * a forced one re-anchors home and goes straight to landing
             * (navigation.c:1526-1531).  Testing it on every tick would cancel
             * a pilot RTH as soon as the aircraft reaches home (nav_wp_radius
             * is smaller than nav_min_rth_distance by default).
             */
            if (tooClose) {
                if (!s_forcedRth) {
                    s_mode = NAV_MANUAL;
                    s_rthActive = false;
                    s_rthPhase = NAV_RTH_PHASE_IDLE;
                    return false;
                }
                {
                    gnssFix_t fix;

                    if (gnssGetFix(&fix) && fix.valid) {
                        s_home.lat = fix.latE7;
                        s_home.lon = fix.lonE7;
                        s_home.alt = 0;
                        s_home.action = NAV_WP_ACTION_WAYPOINT;
                        s_home.flag = NAV_WP_FLAG_HOME;
                        waypointSetHome(&s_home);
                        /* setHomePosition(..., posControl.actualState.yaw, ...). */
                        s_homeHeadingCdeg = s_lastAttYawCdeg;
                        s_homeHeadingValid = true;
                        s_loiterCenter = s_home;
                    }
                    navRthLand(pos);
                }
            }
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
        /* navigation.c:80,1629: aim 100 cm above the target so the climb
         * finishes with a positive vertical speed. */
        value = s_rthInitialAltCm + 100;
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
    case NAV_RTH_PHASE_FINISHED:
        if (s_autolandActive && s_autolandOutput.haveAltitudeTarget) {
            value = s_autolandOutput.targetAltCm;
            break;
        }
        /* RTH_HOME_FINAL_LAND elevation, home z = 0 (navigation.c:2747-2758). */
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

bool navGetLandingDescentRateCmS(int32_t *descentCms)
{
    if (!s_rthActive || s_rthPhase != NAV_RTH_PHASE_LANDING ||
        s_autolandActive) {
        return false;
    }
    if (descentCms != NULL) {
        *descentCms = s_rthLandingDescentCms;
    }
    return true;
}

/*
 * iNav's fixed-wing altitude controller consumes posControl.desiredState.pos.z.
 * RTH owns that Z through navRthGetPhase(); WP uses the waypoint leg profile;
 * LOITER holds the altitude captured when the mode was entered (iNav
 * ALTHOLD/POSHOLD setDesiredPosition(..., NAV_POS_UPDATE_Z)).
 */
static int32_t navLimitTargetAltitude(int32_t targetAltCm)
{
    int32_t maxAltCm = s_navCfg.maxAltitudeCm;

    if (maxAltCm <= 0 || navMaxAltitudeExempt() || targetAltCm <= maxAltCm) {
        return targetAltCm;
    }
    return maxAltCm;
}

bool navGetAltitudeTargetCm(int32_t *targetAltCm)
{
    if (targetAltCm == NULL) {
        return false;
    }
    if (s_sendToActive) {
        *targetAltCm = navLimitTargetAltitude(s_sendToTarget.altCm);
        return true;
    }
    if (s_forcedPosHoldActive) {
        if (!s_posHoldAltValid) {
            return false;
        }
        *targetAltCm = navLimitTargetAltitude(s_posHoldAltCm);
        return true;
    }
    if (s_rthActive) {
        return navRthGetAltitudeTarget(targetAltCm);
    }
    if (s_mode == NAV_WP && s_wpAltValid) {
        *targetAltCm = navLimitTargetAltitude(s_wpDesiredAltCm);
        return true;
    }
    if (s_mode == NAV_LOITER && s_loiterAltValid) {
        *targetAltCm = navLimitTargetAltitude(s_loiterAltCm);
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
    int32_t seconds = s_navCfg.positionTimeout;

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

static void navAdvanceWpIndex(const waypoint_t *reached)
{
    const waypoint_t *center;
    int32_t altCm;

    if (reached != NULL) {
        s_prevWp = *reached;
    }
    /* A new waypoint is a new approach; navigation.c:1929-1931 clears
     * landAborted when the landing state is entered normally. */
    s_rthAutolandAborted = false;
    (void)waypointAdvanceNext();
    navInvalidateWpSegment();
    if (!waypointHolding()) {
        return;
    }
    center = waypointActive();
    altCm = reached != NULL ? reached->alt : (center != NULL ? center->alt : 0);
    navEnterLoiterAt(center, altCm, true);
}

static void navStartWpHold(const waypoint_t *wp, uint32_t nowMs)
{
    s_wpHoldActive = true;
    s_wpHoldIndex = waypointActiveIndex();
    s_wpHoldStartMs = nowMs;
    s_wpDesiredAltCm = wp->alt;
    s_wpAltValid = true;
}

static void navHoldTimeArrival(const waypoint_t *wp, uint32_t nowMs)
{
    if (wp->p1 <= 0) {
        navAdvanceWpIndex(wp);
        return;
    }
    navStartWpHold(wp, nowMs);
}

static bool navWpHoldActiveFor(const waypoint_t *active)
{
    return s_wpHoldActive && active != NULL &&
           active->action == NAV_WP_ACTION_HOLD_TIME &&
           s_wpHoldIndex == waypointActiveIndex();
}

static bool navWpHoldStillWaiting(const waypoint_t *active, uint32_t nowMs)
{
    const int32_t seconds = active->p1;

    s_wpDesiredAltCm = active->alt;
    s_wpAltValid = true;
    if (seconds <= 0 ||
        (uint32_t)(nowMs - s_wpHoldStartMs) >=
            (uint32_t)seconds * 1000U) {
        s_wpHoldActive = false;
        navAdvanceWpIndex(active);
        return false;
    }
    return true;
}

static void navUpdateWpTarget(const position_t *pos, const waypoint_t *active,
                              uint32_t nowMs)
{
    waypoint_t previous;

    if (!s_wpSegmentValid || s_wpSegmentIndex != waypointActiveIndex()) {
        navCaptureWpSegment(pos);
    }
    if (!s_autolandActive) {
        navWpTurnSmoothingStep(pos);
    }
    if (!s_autolandActive && !s_rthAutolandAborted &&
        !navTryStartAutoland(pos, active, nowMs)) {
        previous = *active;
        navUpdateWpAltitude(pos);
        if (s_wpAltHold) {
            if (navWpAltitudeReached(pos, active)) {
                s_wpAltHold = false;
                if (active->action == NAV_WP_ACTION_HOLD_TIME) {
                    navHoldTimeArrival(active, nowMs);
                } else {
                    navAdvanceWpIndex(&previous);
                }
            }
        } else if (navWpArrived(pos, active)) {
            if (s_navCfg.wpEnforceAltitudeCm > 0 &&
                !navWpAltitudeReached(pos, active)) {
                s_wpAltHold = true;
                s_wpDesiredAltCm = active->alt;
                s_wpAltValid = true;
            } else if (active->action == NAV_WP_ACTION_HOLD_TIME) {
                navHoldTimeArrival(active, nowMs);
            } else {
                navAdvanceWpIndex(&previous);
            }
        }
    }
    if (s_autolandActive) {
        navRunAutoland(pos, nowMs, true);
    }
}

/*
 * iNav navigation.c:1870-1883 NAV_WP_ACTION_JUMP.  p1 is the 0-based target
 * mission index (iNav adds startWpIndex, which is 0 here), p2 is the repeat
 * count (-1 infinite, 0 none), and p3 is not touched because this project
 * uses p3 for the user flags.  iNav has no self/invalid-target guard; this
 * reduced FSM skips such a jump instead of looping or reading out of range
 * (PROJECT_INTEGRATION).
 */
static void navExecuteJump(const waypoint_t *wp, uint16_t activeNumber)
{
    const int32_t count = (int32_t)waypointCount();
    int32_t target;

    if (!s_wpJumpValid || s_wpJumpIndex != activeNumber) {
        s_wpJumpIndex = activeNumber;
        s_wpJumpRemaining = wp->p2;
        s_wpJumpValid = true;
    }
    if (s_wpJumpRemaining == 0) {
        s_wpJumpValid = false;
        navAdvanceWpIndex(NULL);
        return;
    }

    target = wp->p1;
    if (target < 0 || target >= count ||
        target == (int32_t)(activeNumber - 1U)) {
        s_wpJumpValid = false;
        navAdvanceWpIndex(NULL);
        return;
    }
    if (s_wpJumpRemaining > 0) {
        s_wpJumpRemaining--;
    }
    if (!waypointActivate((uint16_t)(target + 1))) {
        s_wpJumpValid = false;
        navAdvanceWpIndex(NULL);
        return;
    }
    navInvalidateWpSegment();
}

FC_HOT_CODE void navUpdate(const gnssFix_t *fix, const attitudeSnapshot_t *att,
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
    if (att != NULL) {
        s_lastAttYawCdeg = att->yawCentideg;
    }
    positionSetValidTimeoutMs(navPositionTimeoutMs());

    if (waypointMissionGeneration() != s_wpMissionGeneration) {
        s_wpMissionGeneration = waypointMissionGeneration();
        navResetWpActions();
        navInvalidateWpSegment();
    }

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
    /*
     * An internal fence action owns the output independently of the pilot's
     * selected mode (iNav SEND_TO / POSHOLD_3D outrank the box input).  The
     * public navState_t is deliberately not touched.
     */
    if (s_sendToActive) {
        navSendToStep(pos, nowMs);
    }
    if (s_sendToActive || s_forcedPosHoldActive) {
        navBuildFenceOutput(pos, fix, att, out);
        return;
    }
    if (s_mode == NAV_MANUAL) {
        return;
    }

    if (s_mode == NAV_WP) {
        uint16_t guard;

        /*
         * iNav WAYPOINT_PRE_ACTION reprocesses the FSM after a JUMP or a
         * non-geographic skip (navigation.c:1844-1910).  The bound is a
         * project guard against a malformed jump cycle.
         */
        for (guard = 0; guard < (uint16_t)(NAV_MAX_WAYPOINTS * 4U); guard++) {
            const waypoint_t *active = waypointActive();

            if (active == NULL) {
                s_mode = NAV_MANUAL;
                s_autolandActive = false;
                fwAutolandReset();
                navResetWpActions();
                return;
            }
            if (navWpHoldActiveFor(active)) {
                if (navWpHoldStillWaiting(active, nowMs)) {
                    break;
                }
                if (s_mode != NAV_WP) {
                    break;
                }
                continue;
            }

            switch (active->action) {
            case NAV_WP_ACTION_JUMP:
                navExecuteJump(active, waypointActiveIndex());
                if (s_mode != NAV_WP) {
                    return;
                }
                continue;

            case NAV_WP_ACTION_RTH:
                (void)navSetMode(NAV_RTH);
                break;

            case NAV_WP_ACTION_SET_HEAD:
            case NAV_WP_ACTION_SET_POI:
                /*
                 * iNav sets heading/POI only in MULTIROTOR state and then
                 * runs nextForNonGeoStates() (navigation.c:1885-1904,
                 * 1844-1854).  STATE(MULTIROTOR) is never set in this
                 * fixed-wing target, so no heading/POI is applied and the
                 * waypoint is skipped.
                 */
                navAdvanceWpIndex(NULL);
                if (s_mode != NAV_WP) {
                    break;
                }
                continue;

            case NAV_WP_ACTION_WAYPOINT:
            case NAV_WP_ACTION_HOLD_TIME:
            case NAV_WP_ACTION_LAND:
                navUpdateWpTarget(pos, active, nowMs);
                break;

            default:
                /*
                 * iNav's switch is exhaustive (UNREACHABLE otherwise).  An
                 * unknown action must never be flown as a geographic target,
                 * so the project skips it (PROJECT_INTEGRATION).
                 */
                navAdvanceWpIndex(NULL);
                if (s_mode != NAV_WP) {
                    break;
                }
                continue;
            }
            break;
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
    s_wpInitialBearingValid = false;
    navInvalidateWpSegment();
    navResetWpActions();
    s_wpMissionGeneration = waypointMissionGeneration();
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
    /* navigation.c:708: NAV_STATE_RTH_LANDING carries NAV_CTL_LAND, which
     * clamps the pitch -> throttle correction to non-positive
     * (navigation_fixedwing.c:1003-1015). */
    if (s_rthActive && s_rthPhase == NAV_RTH_PHASE_LANDING &&
        !s_autolandActive) {
        return true;
    }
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
    navAbortFenceActions();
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
    navAbortFenceActions();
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
