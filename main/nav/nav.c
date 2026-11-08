/*
 * N5 - navigation state machine.
 *
 * Contract: docs/fc/components/n5-nav-fsm.md sections 3, 4 and 5.
 * All arithmetic is integer; headings wrap in 0..35999 centidegrees.
 */

#include "nav/nav.h"

#include "config/param.h"
#include "fc/rc_modes.h"
#include "nav/alt_hold.h"
#include "nav/fw_altitude.h"
#include "nav/fw_position.h"
#include "nav/wind_estimator.h"
#include "rc/failsafe.h"

#include <stddef.h>
#include <string.h>

#include "fixed.h"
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
extern failsafeConfig_t s_failsafeConfig __attribute__((weak));
extern modeActivationCondition_t
    modeActivationConditions[MAX_MODE_ACTIVATION_CONDITION_COUNT]
        __attribute__((weak));
extern uint16_t rxGetChannelValue(uint8_t channel) __attribute__((weak));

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

static navState_t s_mode;
static bool s_initialized;
static bool s_lossActive;
static uint32_t s_lossStartMs;
static waypoint_t s_home;
static waypoint_t s_prevWp;
static waypoint_t s_loiterCenter;
static int32_t s_lastHeadingCdeg;
static bool s_haveHeading;
static bool s_autolandActive;
static fwAutolandOutput_t s_autolandOutput;
static bool s_autolandIdleLatched;

static bool s_emergencyActive;
static navEmergencyLandingState_t s_emergencyState;
static bool s_landingDetected;
static waypoint_t s_emergencyHold;
static bool s_emergencyHoldSet;

static int32_t navParamOr(const char *name, int32_t fallback)
{
    int32_t value;

    if (paramGet(name, &value)) {
        return value;
    }
    return fallback;
}

static int32_t navNormalizeCdeg(int32_t cdeg)
{
    cdeg %= NAV_CDEG_PER_REV;
    if (cdeg < 0) {
        cdeg += NAV_CDEG_PER_REV;
    }
    return cdeg;
}

static int32_t navWrapSignedCdeg(int32_t cdeg)
{
    cdeg %= NAV_CDEG_PER_REV;
    if (cdeg > NAV_CDEG_HALF_REV) {
        cdeg -= NAV_CDEG_PER_REV;
    } else if (cdeg <= -NAV_CDEG_HALF_REV) {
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

static void navEnterLoiter(const waypoint_t *center)
{
    s_mode = NAV_LOITER;
    if (center != NULL) {
        s_loiterCenter = *center;
    }
    s_loiterCenter.alt = 0;
}

static void navEnterRth(void)
{
    s_mode = NAV_RTH;
}

static void navHandleLoss(uint32_t nowMs)
{
    if (s_autolandActive) {
        s_autolandActive = false;
        fwAutolandReset();
    }
    if (!s_lossActive) {
        s_lossActive = true;
        s_lossStartMs = nowMs;
        fwPositionReset();
    }

    if (s_mode == NAV_WP) {
        navEnterRth();
    }

    if (s_mode == NAV_RTH &&
        (uint32_t)(nowMs - s_lossStartMs) >= NAV_LOITER_TIMEOUT_MS) {
        navEnterLoiter(&s_home);
    }
}

static int32_t navLoiterHeading(const position_t *pos)
{
    int32_t distanceCm = waypointDistanceCm(pos, &s_loiterCenter);
    int32_t bearing = waypointBearingCdeg(pos, &s_loiterCenter);
    int32_t radiusCm = (int32_t)NAV_LOITER_RADIUS_M * 100L;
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
    if (!waypointReached(pos, active, NAV_WAYPOINT_RADIUS_M)) {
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
                             nowMs, s_landingDetected, NAV_WAYPOINT_RADIUS_M,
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
        if (s_landingDetected) {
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
    int32_t throttleUs = navParamOr("failsafe_throttle", 1000);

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
        out->pitchDeg = (q16_t)((int64_t)pitchDdeg * Q16_ONE / 10);
    } else {
        /*
         * settings.yaml:1046-1050: failsafe_fw_pitch_angle is positive-dive
         * ("Negative values = climb"); pitchDeg is positive-up.
         */
        int32_t pitchDdeg = -navParamOr("failsafe_fw_pitch_angle", 100);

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
        out->pitchDeg = (q16_t)((int32_t)s_autolandOutput.pitchOverrideDdeg *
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
    s_lossStartMs = 0U;
    s_lastHeadingCdeg = 0;
    s_haveHeading = false;
    s_autolandActive = false;
    memset(&s_autolandOutput, 0, sizeof(s_autolandOutput));
    s_autolandIdleLatched = false;
    s_emergencyActive = false;
    s_emergencyState = NAV_STATE_EMERGENCY_LANDING_INITIALIZE;
    s_landingDetected = false;
    s_emergencyHoldSet = false;
    memset(&s_emergencyHold, 0, sizeof(s_emergencyHold));
    fwAltitudeSetEmergencyActive(false);
    fwPositionReset();
    fwAutolandReset();
    s_initialized = true;
    waypointInit();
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
    if (&s_failsafeConfig == NULL) {
        return false;
    }
    return s_failsafeConfig.failsafe_procedure == FAILSAFE_PROCEDURE_RTH ||
           s_failsafeConfig.failsafe_min_distance_procedure ==
               FAILSAFE_PROCEDURE_RTH;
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
bool navigationIsBlockingArming(void)
{
    if (!navUsesNavigationModes() && !navFailsafeMayRequireNavigationMode()) {
        return false;
    }
    if (navigationPositionEstimateIsHealthy()) {
        return false;
    }
    if (rxGetChannelValue != NULL &&
        rxGetChannelValue(3) > NAV_YAW_HIGH_US) {
        return false;
    }
    return true;
}

bool navSetMode(navState_t mode)
{
    navState_t previousMode = s_mode;
    uint16_t activeIndex;

    if (mode != NAV_MANUAL && mode != NAV_WP && mode != NAV_RTH &&
        mode != NAV_LOITER) {
        return false;
    }
    navSyncHome();
    if (mode == NAV_WP && waypointCount() == 0U) {
        s_mode = NAV_MANUAL;
        s_autolandActive = false;
        fwAutolandReset();
        return false;
    }

    s_mode = mode;
    if (mode != previousMode) {
        s_autolandActive = false;
        s_autolandIdleLatched = false;
        fwAutolandReset();
    }
    s_lossActive = false;
    s_lossStartMs = 0U;

    if (mode == NAV_WP) {
        activeIndex = waypointActiveIndex();
        if (activeIndex > 0U) {
            (void)waypointGet((uint16_t)(activeIndex - 1U), &s_prevWp);
        } else {
            s_prevWp = s_home;
        }
    } else if (mode == NAV_LOITER) {
        if (waypointActive() != NULL) {
            navEnterLoiter(waypointActive());
        } else {
            navEnterLoiter(&s_home);
        }
    } else if (mode == NAV_RTH) {
        s_loiterCenter = s_home;
    }

    return true;
}

navState_t navGetMode(void)
{
    return s_mode;
}

void navUpdate(const gnssFix_t *fix, const attitudeSnapshot_t *att,
               const baroSample_t *baro, controlSetpoint_t *out)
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

    (void)baro;

    nowMs = platformMillis();

    /*
     * iNav's applyFixedWingEmergencyLandingController() still produces the
     * failsafe attitude when the position/altitude estimate is unusable
     * (navigation_fixedwing.c:783-811).  Keep that output on GNSS loss
     * instead of returning before the emergency state is evaluated.
     */
    if (s_emergencyActive && att != NULL && att->valid) {
        if (fix != NULL) {
            positionUpdate(fix);
            if (!fix->valid &&
                (uint32_t)(nowMs - fix->timestampMs) > NAV_GNSS_LOSS_MS) {
                navHandleLoss(nowMs);
            }
        } else {
            positionUpdate(NULL);
        }
        pos = positionGet();
        navEmergencyStep(pos, fix);
        navBuildEmergencyOutput(pos, fix, att, out);
        return;
    }

    if (fix == NULL) {
        positionUpdate(NULL);
        return;
    }

    ageMs = (uint32_t)(nowMs - fix->timestampMs);

    if (!fix->valid) {
        positionUpdate(fix);
        if (ageMs > NAV_GNSS_LOSS_MS) {
            navHandleLoss(nowMs);
        }
        return;
    }

    if (ageMs > NAV_GNSS_LOSS_MS) {
        navHandleLoss(nowMs);
        return;
    }

    s_lossActive = false;
    positionUpdate(fix);
    navSyncHome();
    pos = positionGet();
    if (pos == NULL || !pos->valid) {
        return;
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
            if (waypointAdvance(pos, NAV_WAYPOINT_RADIUS_M)) {
                s_prevWp = previous;
                if (waypointHolding()) {
                    navEnterLoiter(waypointActive());
                }
            }
        }
        if (s_autolandActive) {
            navRunAutoland(pos, nowMs);
        }
    } else if (s_mode == NAV_RTH) {
        if (waypointReached(pos, &s_home, NAV_WAYPOINT_RADIUS_M)) {
            navEnterLoiter(&s_home);
        }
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
    s_lossStartMs = 0U;
    s_autolandActive = false;
    s_autolandIdleLatched = false;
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

void navEmergencyLandingRequest(void)
{
    if (s_emergencyActive) {
        return;
    }
    s_emergencyActive = true;
    s_emergencyState = NAV_STATE_EMERGENCY_LANDING_INITIALIZE;
    s_landingDetected = false;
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
    s_landingDetected = false;
    s_emergencyHoldSet = false;
    fwAltitudeSetEmergencyActive(false);
    fwAltitudeReset();
    fwPositionReset();
}

bool navEmergencyLandingActive(void)
{
    return s_emergencyActive;
}

navEmergencyLandingState_t navEmergencyLandingGetState(void)
{
    return s_emergencyState;
}

void navEmergencyLandingSetLandingDetected(bool detected)
{
    s_landingDetected = detected;
}
