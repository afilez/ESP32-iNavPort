/*
 * O4 - failsafe service.
 *
 * Contract: docs/fc/components/o4-failsafe.md sections 3, 4 and 5.
 * Configuration layout follows iNav 6.0 src/main/flight/failsafe.h:32-46;
 * delays are consumed as tenths of a second like iNav
 * flight/failsafe.c:153-154.
 */
#include "failsafe.h"

#include <stddef.h>

/* Reduced host targets link this module without the C1 parameter store. */
extern bool paramGet(const char *name, int32_t *out) __attribute__((weak));

/*
 * Built-in boot values. They mirror the defaults registered in
 * main/config/param_defaults.c and are the fallback when paramGet is absent
 * (or the store has not been initialised).
 */
#define FAILSAFE_DEFAULT_THROTTLE_LOW_DELAY 0u
#define FAILSAFE_DEFAULT_DELAY              1u
#define FAILSAFE_DEFAULT_RECOVERY_DELAY     1u
#define FAILSAFE_DEFAULT_OFF_DELAY          200u
#define FAILSAFE_DEFAULT_PROCEDURE          0u
#define FAILSAFE_DEFAULT_FW_ROLL_ANGLE      (-200)
#define FAILSAFE_DEFAULT_FW_PITCH_ANGLE     100
#define FAILSAFE_DEFAULT_FW_YAW_RATE        (-45)
#define FAILSAFE_DEFAULT_STICK_THRESHOLD    50u
#define FAILSAFE_DEFAULT_MIN_DISTANCE       0u
#define FAILSAFE_DEFAULT_MIN_DISTANCE_PROC  1u
#define FAILSAFE_DEFAULT_MISSION_DELAY      0

failsafeConfig_t s_failsafeConfig;

static failsafeState_t s_state;
static uint32_t s_stateSinceMs;
static bool s_configLoaded;
static failsafeProcedure_e s_activeProcedure;
static bool s_activeProcedureLatched;
static failsafeGpsContext_t s_gpsContext;

static bool configGet(const char *name, int32_t *out)
{
    if (paramGet == NULL) {
        return false;
    }
    return paramGet(name, out);
}

static void configLoadU8(const char *name, uint8_t *dst)
{
    int32_t value;

    if (configGet(name, &value)) {
        *dst = (uint8_t)value;
    }
}

static void configLoadU16(const char *name, uint16_t *dst)
{
    int32_t value;

    if (configGet(name, &value)) {
        *dst = (uint16_t)value;
    }
}

static void configLoadI16(const char *name, int16_t *dst)
{
    int32_t value;

    if (configGet(name, &value)) {
        *dst = (int16_t)value;
    }
}

static void failsafeConfigDefaults(void)
{
    s_failsafeConfig.failsafe_throttle_low_delay =
        FAILSAFE_DEFAULT_THROTTLE_LOW_DELAY;
    s_failsafeConfig.failsafe_delay = FAILSAFE_DEFAULT_DELAY;
    s_failsafeConfig.failsafe_recovery_delay =
        FAILSAFE_DEFAULT_RECOVERY_DELAY;
    s_failsafeConfig.failsafe_off_delay = FAILSAFE_DEFAULT_OFF_DELAY;
    s_failsafeConfig.failsafe_procedure = FAILSAFE_DEFAULT_PROCEDURE;
    s_failsafeConfig.failsafe_fw_roll_angle = FAILSAFE_DEFAULT_FW_ROLL_ANGLE;
    s_failsafeConfig.failsafe_fw_pitch_angle =
        FAILSAFE_DEFAULT_FW_PITCH_ANGLE;
    s_failsafeConfig.failsafe_fw_yaw_rate = FAILSAFE_DEFAULT_FW_YAW_RATE;
    s_failsafeConfig.failsafe_stick_motion_threshold =
        FAILSAFE_DEFAULT_STICK_THRESHOLD;
    s_failsafeConfig.failsafe_min_distance = FAILSAFE_DEFAULT_MIN_DISTANCE;
    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_DEFAULT_MIN_DISTANCE_PROC;
    s_failsafeConfig.failsafe_mission_delay = FAILSAFE_DEFAULT_MISSION_DELAY;
}

static void failsafeConfigLoad(void)
{
    failsafeConfigDefaults();

    configLoadU16("failsafe_throttle_low_delay",
                  &s_failsafeConfig.failsafe_throttle_low_delay);
    configLoadU8("failsafe_delay", &s_failsafeConfig.failsafe_delay);
    configLoadU8("failsafe_recovery_delay",
                 &s_failsafeConfig.failsafe_recovery_delay);
    configLoadU8("failsafe_off_delay", &s_failsafeConfig.failsafe_off_delay);
    configLoadU8("failsafe_procedure", &s_failsafeConfig.failsafe_procedure);
    configLoadI16("failsafe_fw_roll_angle",
                  &s_failsafeConfig.failsafe_fw_roll_angle);
    configLoadI16("failsafe_fw_pitch_angle",
                  &s_failsafeConfig.failsafe_fw_pitch_angle);
    configLoadI16("failsafe_fw_yaw_rate",
                  &s_failsafeConfig.failsafe_fw_yaw_rate);
    configLoadU16("failsafe_stick_threshold",
                  &s_failsafeConfig.failsafe_stick_motion_threshold);
    configLoadU16("failsafe_min_distance",
                  &s_failsafeConfig.failsafe_min_distance);
    configLoadU8("failsafe_min_distance_procedure",
                 &s_failsafeConfig.failsafe_min_distance_procedure);
    configLoadI16("failsafe_mission_delay",
                  &s_failsafeConfig.failsafe_mission_delay);

    s_configLoaded = true;
}

static void failsafeConfigEnsureLoaded(void)
{
    if (!s_configLoaded) {
        failsafeConfigLoad();
    }
}

static uint32_t failsafeDelayMs(void)
{
    return (uint32_t)s_failsafeConfig.failsafe_delay *
           FAILSAFE_MS_PER_DECISECOND;
}

static uint32_t failsafeRecoveryMs(void)
{
    return (uint32_t)s_failsafeConfig.failsafe_recovery_delay *
           FAILSAFE_MS_PER_DECISECOND;
}

/*
 * Wrap-safe age in ms. A zero, backwards or non-monotonic timestamp yields 0
 * so that a bad clock can never trip failsafe on its own.
 */
static uint32_t elapsedMs(uint32_t nowMs, uint32_t thenMs)
{
    int32_t delta = (int32_t)(nowMs - thenMs);

    if (delta <= 0) {
        return 0u;
    }
    return (uint32_t)delta;
}

failsafeRequest_t failsafeEvaluate(const rcChannels_t *rc,
                                   uint32_t nowMs,
                                   bool imuValid,
                                   uint32_t imuTimestampMs)
{
    failsafeRequest_t request = { false, false, false };

    failsafeConfigEnsureLoaded();

    if (rc == NULL || !rc->valid || rc->count < 4U) {
        request.rcLost = true;
    } else if (elapsedMs(nowMs, rc->lastUpdateMs) > failsafeDelayMs()) {
        request.rcLost = true;
    }

    /* Advisory only: a missing or stale IMU must never disarm MANUAL. */
    if (!imuValid) {
        request.imuUnhealthy = true;
    } else if (elapsedMs(nowMs, imuTimestampMs) > FAILSAFE_IMU_TIMEOUT_MS) {
        request.imuUnhealthy = true;
    }

    return request;
}

bool failsafeRequestActive(const failsafeRequest_t *request)
{
    if (request == NULL) {
        return true;
    }
    /* IMU health is advisory: O5 uses it for the STAB/NAV fallback. Only a
     * lost RC link or a navigation fault may request failsafe. */
    return request->rcLost || request->navFault;
}

void failsafeInit(void)
{
    failsafeConfigLoad();
    s_state = FAILSAFE_STATE_OK;
    s_stateSinceMs = 0u;
    s_activeProcedure = (failsafeProcedure_e)s_failsafeConfig.failsafe_procedure;
    s_activeProcedureLatched = false;
    s_gpsContext.gpsFix = false;
    s_gpsContext.homeSet = false;
    s_gpsContext.distanceToHomeCm = 0u;
}

void failsafeSetGpsContext(const failsafeGpsContext_t *ctx)
{
    if (ctx == NULL) {
        s_gpsContext.gpsFix = false;
        s_gpsContext.homeSet = false;
        s_gpsContext.distanceToHomeCm = 0u;
        return;
    }
    s_gpsContext = *ctx;
}

/* iNav flight/failsafe.c:363-367.  The alternate procedure needs a working
 * GPS, home and a distance strictly below the configured minimum. */
static failsafeProcedure_e failsafeSelectProcedure(void)
{
    if (s_failsafeConfig.failsafe_min_distance > 0u &&
        s_gpsContext.gpsFix &&
        s_gpsContext.homeSet &&
        s_gpsContext.distanceToHomeCm <
            s_failsafeConfig.failsafe_min_distance) {
        return (failsafeProcedure_e)
            s_failsafeConfig.failsafe_min_distance_procedure;
    }
    return (failsafeProcedure_e)s_failsafeConfig.failsafe_procedure;
}

static bool frameIsFresh(const rcChannels_t *rc, uint32_t nowMs)
{
    if (rc == NULL || !rc->valid) {
        return false;
    }
    return elapsedMs(nowMs, rc->lastUpdateMs) <= failsafeDelayMs();
}

failsafeState_t failsafeGetState(void)
{
    return s_state;
}

failsafeProcedure_e failsafeGetActiveProcedure(void)
{
    failsafeConfigEnsureLoaded();

    if (!s_activeProcedureLatched) {
        return (failsafeProcedure_e)s_failsafeConfig.failsafe_procedure;
    }
    return s_activeProcedure;
}

bool failsafeProcedureActive(failsafeProcedure_e procedure)
{
    /*
     * The confirmation window matters: LINK_LOST still holds the safe output
     * and must not let any procedure take over early.  iNav only activates the
     * chosen procedure on FAILSAFE_RX_LOSS_DETECTED (flight/failsafe.c:460-495).
     */
    if (s_state != FAILSAFE_STATE_FAILSAFE) {
        return false;
    }
    return failsafeGetActiveProcedure() == procedure;
}

bool failsafeNavigationActive(void)
{
    return failsafeProcedureActive(FAILSAFE_PROCEDURE_RTH);
}

failsafeNavOwner_t failsafeResolveNavOwner(bool rcModeRthActive)
{
    failsafeConfigEnsureLoaded();

    if (s_state == FAILSAFE_STATE_FAILSAFE) {
        switch (failsafeGetActiveProcedure()) {
        case FAILSAFE_PROCEDURE_RTH:
        case FAILSAFE_PROCEDURE_AUTO_LANDING:
            return FAILSAFE_NAV_OWNER_FAILSAFE;
        case FAILSAFE_PROCEDURE_DROP_IT:
            return FAILSAFE_NAV_OWNER_NONE;
        case FAILSAFE_PROCEDURE_NONE:
        default:
            break;
        }
    }
    return rcModeRthActive ? FAILSAFE_NAV_OWNER_RC_MODE
                           : FAILSAFE_NAV_OWNER_NONE;
}

static int32_t absDiff(uint16_t a, uint16_t b)
{
    return (int32_t)a >= (int32_t)b ? (int32_t)a - (int32_t)b
                                    : (int32_t)b - (int32_t)a;
}

bool failsafeSticksMoving(const rcChannels_t *rc)
{
    uint32_t totalRcDelta = 0;
    uint16_t threshold;

    failsafeConfigEnsureLoaded();
    threshold = s_failsafeConfig.failsafe_stick_motion_threshold;
    if (threshold == 0U) {
        return true;
    }
    if (rc == NULL || rc->count < 4U) {
        return false;
    }
    totalRcDelta += (uint32_t)absDiff(rc->us[0], RC_CHANNEL_CENTER_US);
    totalRcDelta += (uint32_t)absDiff(rc->us[1], RC_CHANNEL_CENTER_US);
    totalRcDelta += (uint32_t)absDiff(rc->us[3], RC_CHANNEL_CENTER_US);
    return totalRcDelta >= threshold;
}

failsafeVerdict_t failsafeUpdate(const rcChannels_t *rc,
                                 uint32_t nowMs,
                                 bool imuValid,
                                 uint32_t imuTimestampMs,
                                 bool navFault)
{
    failsafeRequest_t request = failsafeEvaluate(rc, nowMs, imuValid,
                                                 imuTimestampMs);
    failsafeVerdict_t verdict;

    request.navFault = navFault;

    if (failsafeRequestActive(&request)) {
        switch (s_state) {
        case FAILSAFE_STATE_OK:
            s_state = FAILSAFE_STATE_LINK_LOST;
            s_stateSinceMs = nowMs;
            break;
        case FAILSAFE_STATE_RECOVERING:
            s_state = FAILSAFE_STATE_LINK_LOST;
            s_stateSinceMs = nowMs;
            break;
        case FAILSAFE_STATE_LINK_LOST:
            if (elapsedMs(nowMs, s_stateSinceMs) > failsafeDelayMs()) {
                s_state = FAILSAFE_STATE_FAILSAFE;
                s_activeProcedure = failsafeSelectProcedure();
                s_activeProcedureLatched = true;
            }
            break;
        case FAILSAFE_STATE_FAILSAFE:
        default:
            break;
        }
    } else {
        switch (s_state) {
        case FAILSAFE_STATE_LINK_LOST:
        case FAILSAFE_STATE_FAILSAFE:
            /* Recovery needs one fresh valid frame, not just a cleared flag. */
            if (frameIsFresh(rc, nowMs)) {
                s_state = FAILSAFE_STATE_RECOVERING;
                s_stateSinceMs = nowMs;
                s_activeProcedureLatched = false;
            }
            break;
        case FAILSAFE_STATE_RECOVERING:
            if (!frameIsFresh(rc, nowMs)) {
                s_state = FAILSAFE_STATE_LINK_LOST;
                s_stateSinceMs = nowMs;
            } else if (elapsedMs(nowMs, s_stateSinceMs) >
                       failsafeRecoveryMs()) {
                s_state = FAILSAFE_STATE_OK;
                s_activeProcedureLatched = false;
            }
            break;
        case FAILSAFE_STATE_OK:
        default:
            break;
        }
    }

    /* Hold safe output for as long as the output layer is not yet OK. */
    if (s_state != FAILSAFE_STATE_OK && !failsafeRequestActive(&request)) {
        request.rcLost = true;
    }

    verdict.request = request;
    verdict.state = s_state;
    return verdict;
}
