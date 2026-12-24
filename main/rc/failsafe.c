/*
 * iNav 8.0 failsafe service.
 *
 * Behaviour is ported line for line from src/main/flight/failsafe.c
 * (iNav 8.0.0).  Project bindings only replace iNav globals with the existing
 * modules: platformMillis(), rcOutputIsArmed(), rcOutputForceDisarm(),
 * IS_RC_MODE_ACTIVE(), rxGetChannelValue(), rcModesThrottleStickIsLow(),
 * navGetMode() and the forced-navigation entry points.
 */
#include "failsafe.h"

#include <stddef.h>
#include <string.h>

#include "config/feature_map.h"
#include "config/param.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "nav/nav.h"
#include "platform.h"
#include "rx/rx.h"

extern bool rcOutputIsArmed(void);
extern void rcOutputForceDisarm(void);
extern uint16_t rcOutputThrottleIdleUs(void);
extern bool feature(uint32_t mask);

/*
 * Reduced host targets link this service without the parameter store, the
 * RC-mode table, the output layer or navigation.  Every dependency is weak so
 * the firmware always resolves the strong symbol and a narrow test can
 * provide its own double.
 */
#pragma weak paramGet
#pragma weak paramChangeCount
#pragma weak IS_RC_MODE_ACTIVE
#pragma weak rcModesThrottleStickIsLow
#pragma weak rxGetChannelValue
#pragma weak rcOutputIsArmed
#pragma weak rcOutputForceDisarm
#pragma weak rcOutputThrottleIdleUs
#pragma weak feature
#pragma weak navGetMode
#pragma weak navGetDistanceToHomeSq
#pragma weak navManualEmergLandingActive
#pragma weak navMotorStopOrIdleRequested
#pragma weak navActivateForcedRth
#pragma weak navGetForcedRthState
#pragma weak navActivateForcedEmergLanding
#pragma weak navAbortForcedEmergLanding
#pragma weak navGetForcedEmergLandingState
#pragma weak navAbortForcedRth

#define FAILSAFE_DEFAULT_THROTTLE_LOW_DELAY 0u
#define FAILSAFE_DEFAULT_DELAY              5u
#define FAILSAFE_DEFAULT_RECOVERY_DELAY     5u
#define FAILSAFE_DEFAULT_OFF_DELAY          200u
#define FAILSAFE_DEFAULT_PROCEDURE          0u
#define FAILSAFE_DEFAULT_FW_ROLL_ANGLE      (-200)
#define FAILSAFE_DEFAULT_FW_PITCH_ANGLE     100
#define FAILSAFE_DEFAULT_FW_YAW_RATE        (-45)
#define FAILSAFE_DEFAULT_STICK_THRESHOLD    50u
#define FAILSAFE_DEFAULT_MIN_DISTANCE       0u
#define FAILSAFE_DEFAULT_MIN_DISTANCE_PROC  1u
#define FAILSAFE_DEFAULT_MISSION_DELAY      0
#define FAILSAFE_DEFAULT_GPS_EST_DELAY      7

/* iNav flight/failsafe.c:92-101. */
typedef enum {
    FAILSAFE_CHANNEL_HOLD,
    FAILSAFE_CHANNEL_NEUTRAL,
} failsafeChannelBehavior_e;

typedef struct {
    bool bypassNavigation;
    bool forceAngleMode;
    failsafeChannelBehavior_e channelBehavior[4];
} failsafeProcedureLogic_t;

/* iNav flight/failsafe.c:103-146, exact table. */
static const failsafeProcedureLogic_t s_procedureLogic[] = {
    [FAILSAFE_PROCEDURE_AUTO_LANDING] = {
        .forceAngleMode = true,
        .bypassNavigation = false,
        .channelBehavior = {
            FAILSAFE_CHANNEL_NEUTRAL,
            FAILSAFE_CHANNEL_NEUTRAL,
            FAILSAFE_CHANNEL_NEUTRAL,
            FAILSAFE_CHANNEL_HOLD,
        },
    },
    [FAILSAFE_PROCEDURE_DROP_IT] = {
        .bypassNavigation = true,
        .forceAngleMode = true,
        .channelBehavior = {
            FAILSAFE_CHANNEL_NEUTRAL,
            FAILSAFE_CHANNEL_NEUTRAL,
            FAILSAFE_CHANNEL_NEUTRAL,
            FAILSAFE_CHANNEL_NEUTRAL,
        },
    },
    [FAILSAFE_PROCEDURE_RTH] = {
        .bypassNavigation = false,
        .forceAngleMode = true,
        .channelBehavior = {
            FAILSAFE_CHANNEL_NEUTRAL,
            FAILSAFE_CHANNEL_NEUTRAL,
            FAILSAFE_CHANNEL_NEUTRAL,
            FAILSAFE_CHANNEL_HOLD,
        },
    },
    [FAILSAFE_PROCEDURE_NONE] = {
        .bypassNavigation = false,
        .forceAngleMode = false,
        .channelBehavior = {
            FAILSAFE_CHANNEL_HOLD,
            FAILSAFE_CHANNEL_HOLD,
            FAILSAFE_CHANNEL_HOLD,
            FAILSAFE_CHANNEL_HOLD,
        },
    },
};

failsafeConfig_t s_failsafeConfig;

static failsafeState_t s_state;
static bool s_armingDisabledBySystem;
static uint32_t s_paramChangeCount;

/* iNav fc/failsafe.c operates on millis(); this tree uses platformMillis(). */
static uint32_t failsafeNow(void)
{
    return platformMillis();
}

/*
 * Wrap-safe elapsed time.  A zero or backwards delta is reported as 0 so a
 * bad clock can never trip a timeout or satisfy a deadline by itself.
 */
static uint32_t elapsedMs(uint32_t nowMs, uint32_t thenMs)
{
    int32_t delta = (int32_t)(nowMs - thenMs);

    return delta > 0 ? (uint32_t)delta : 0u;
}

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
#ifdef USE_GPS_FIX_ESTIMATION
    s_failsafeConfig.failsafe_gps_fix_estimation_delay =
        FAILSAFE_DEFAULT_GPS_EST_DELAY;
#endif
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
#ifdef USE_GPS_FIX_ESTIMATION
    configLoadI16("failsafe_gps_fix_estimation_delay",
                  &s_failsafeConfig.failsafe_gps_fix_estimation_delay);
#endif
}

void failsafeInit(void)
{
    /* iNav flight/failsafe.c:177-181. */
    s_state.events = 0;
    s_state.monitoring = false;
    s_state.suspended = false;
}

/*
 * iNav flight/failsafe.c:152-175.  The live parameter view is loaded here;
 * there is no one-shot snapshot flag.
 */
void failsafeReset(void)
{
    if (s_state.active) {
        return;
    }

    failsafeConfigLoad();

    s_state.rxDataFailurePeriod =
        (uint32_t)PERIOD_RXDATA_FAILURE +
        (uint32_t)s_failsafeConfig.failsafe_delay * MILLIS_PER_TENTH_SECOND;
    s_state.rxDataRecoveryPeriod =
        (uint32_t)PERIOD_RXDATA_RECOVERY +
        (uint32_t)s_failsafeConfig.failsafe_recovery_delay *
            MILLIS_PER_TENTH_SECOND;
    s_state.validRxDataReceivedAt = 0;
    s_state.validRxDataFailedAt = 0;
    s_state.throttleLowPeriod = 0;
    s_state.landingShouldBeFinishedAt = 0;
    s_state.receivingRxDataPeriod = 0;
    s_state.receivingRxDataPeriodPreset = 0;
    s_state.wpModeDelayedFailsafeStart = 0;
#ifdef USE_GPS_FIX_ESTIMATION
    s_state.wpModeGPSFixEstimationDelayedFailsafeStart = 0;
#endif
    s_state.phase = FAILSAFE_IDLE;
    s_state.rxLinkState = FAILSAFE_RXLINK_DOWN;
    s_state.activeProcedure =
        (failsafeProcedure_e)s_failsafeConfig.failsafe_procedure;
    s_state.active = false;
    s_state.controlling = false;

    s_state.lastGoodRcCommand[0] = 0;
    s_state.lastGoodRcCommand[1] = 0;
    s_state.lastGoodRcCommand[2] = 0;
    s_state.lastGoodRcCommand[3] = 1000;

    s_paramChangeCount = paramChangeCount != NULL ? paramChangeCount() : 0u;
}

bool failsafeBypassNavigation(void)
{
    return s_state.active && s_state.controlling &&
           s_procedureLogic[s_state.activeProcedure].bypassNavigation;
}

bool failsafeMayRequireNavigationMode(void)
{
    return s_failsafeConfig.failsafe_procedure == FAILSAFE_PROCEDURE_RTH ||
           s_failsafeConfig.failsafe_min_distance_procedure ==
               FAILSAFE_PROCEDURE_RTH;
}

failsafePhase_e failsafePhase(void)
{
    return s_state.phase;
}

bool failsafeIsMonitoring(void)
{
    return s_state.monitoring;
}

bool failsafeIsActive(void)
{
    return s_state.active;
}

bool failsafeShouldApplyControlInput(void)
{
    return s_state.controlling;
}

bool failsafeRequiresAngleMode(void)
{
    return s_state.active && s_state.controlling &&
           s_procedureLogic[s_state.activeProcedure].forceAngleMode;
}

bool failsafeArmingDisabledBySystem(void)
{
    return s_armingDisabledBySystem;
}

bool failsafeArmingDisabledByRxLink(void)
{
    return !failsafeIsReceivingRxData();
}

void failsafeStartMonitoring(void)
{
    s_state.monitoring = true;
}

static bool failsafeShouldHaveCausedLandingByNow(void)
{
    return s_failsafeConfig.failsafe_off_delay != 0u &&
           elapsedMs(failsafeNow(), s_state.landingShouldBeFinishedAt) > 0u;
}

static void failsafeSetActiveProcedure(failsafeProcedure_e procedure)
{
    s_state.activeProcedure = procedure;
}

static void failsafeActivate(failsafePhase_e newPhase)
{
    s_state.active = true;
    s_state.controlling = true;
    s_state.phase = newPhase;
    ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
    s_state.landingShouldBeFinishedAt =
        failsafeNow() +
        (uint32_t)s_failsafeConfig.failsafe_off_delay *
            MILLIS_PER_TENTH_SECOND;
    s_state.events++;
}

void failsafeUpdateRcCommandValues(const failsafeRcCommand_t *cmd)
{
    if (cmd == NULL || s_state.active) {
        return;
    }
    s_state.lastGoodRcCommand[0] = cmd->roll;
    s_state.lastGoodRcCommand[1] = cmd->pitch;
    s_state.lastGoodRcCommand[2] = cmd->yaw;
    s_state.lastGoodRcCommand[3] = (int16_t)cmd->throttleUs;
}

static uint16_t failsafeNeutralThrottleUs(void)
{
    /* iNav flight/failsafe.c:281: 3D failsafe commands neutral 1500 us;
     * otherwise getThrottleIdleValue(), with 1000 as the stop fallback. */
    if (feature != NULL && feature(FEATURE_REVERSIBLE_MOTORS)) {
        return (uint16_t)RC_CHANNEL_CENTER_US;
    }
    if (rcOutputThrottleIdleUs != NULL) {
        return rcOutputThrottleIdleUs();
    }
    return 1000u;
}

void failsafeApplyControlInput(failsafeRcCommand_t *out)
{
    int idx;

    if (out == NULL) {
        return;
    }
    for (idx = 0; idx < 4; idx++) {
        switch (s_procedureLogic[s_state.activeProcedure]
                    .channelBehavior[idx]) {
        case FAILSAFE_CHANNEL_HOLD:
            switch (idx) {
            case 0:
                out->roll = s_state.lastGoodRcCommand[0];
                break;
            case 1:
                out->pitch = s_state.lastGoodRcCommand[1];
                break;
            case 2:
                out->yaw = s_state.lastGoodRcCommand[2];
                break;
            default:
                out->throttleUs = (uint16_t)s_state.lastGoodRcCommand[3];
                break;
            }
            break;

        case FAILSAFE_CHANNEL_NEUTRAL:
            switch (idx) {
            case 0:
                out->roll = 0;
                break;
            case 1:
                out->pitch = 0;
                break;
            case 2:
                out->yaw = 0;
                break;
            default:
                out->throttleUs = failsafeNeutralThrottleUs();
                break;
            }
            break;
        }
    }
}

bool failsafeIsReceivingRxData(void)
{
    return s_state.rxLinkState == FAILSAFE_RXLINK_UP;
}

void failsafeOnRxSuspend(void)
{
    s_state.suspended = true;
}

void failsafeOnRxResume(void)
{
    s_state.suspended = false;
    s_state.validRxDataReceivedAt = failsafeNow();
    s_state.rxLinkState = FAILSAFE_RXLINK_UP;
}

void failsafeOnValidDataReceived(void)
{
    uint32_t now = failsafeNow();

    s_state.validRxDataReceivedAt = now;
    if (elapsedMs(now, s_state.validRxDataFailedAt) >
        s_state.rxDataRecoveryPeriod) {
        s_state.rxLinkState = FAILSAFE_RXLINK_UP;
    }
}

void failsafeOnValidDataFailed(void)
{
    uint32_t now = failsafeNow();

    s_state.validRxDataFailedAt = now;
    if ((int32_t)(now - s_state.validRxDataReceivedAt) < 0) {
        return;
    }
    if (elapsedMs(now, s_state.validRxDataReceivedAt) >
        s_state.rxDataFailurePeriod) {
        s_state.rxLinkState = FAILSAFE_RXLINK_DOWN;
    }
}

static bool failsafeCheckStickMotion(void)
{
    uint32_t totalRcDelta = 0;
    int32_t roll;
    int32_t pitch;
    int32_t yaw;

    if (s_failsafeConfig.failsafe_stick_motion_threshold == 0u) {
        return true;
    }
    if (rxGetChannelValue == NULL) {
        return false;
    }

    roll = (int32_t)rxGetChannelValue(0) - RC_CHANNEL_CENTER_US;
    pitch = (int32_t)rxGetChannelValue(1) - RC_CHANNEL_CENTER_US;
    yaw = (int32_t)rxGetChannelValue(RC_CHANNEL_YAW) - RC_CHANNEL_CENTER_US;
    totalRcDelta = (uint32_t)(roll < 0 ? -roll : roll);
    totalRcDelta += (uint32_t)(pitch < 0 ? -pitch : pitch);
    totalRcDelta += (uint32_t)(yaw < 0 ? -yaw : yaw);
    return totalRcDelta >= s_failsafeConfig.failsafe_stick_motion_threshold;
}

static bool failsafeInWaypointMission(void)
{
    return navGetMode != NULL && navGetMode() == NAV_WP;
}

static bool failsafeHasFixOrEstimate(void)
{
    return STATE(GPS_FIX) || STATE(GPS_ESTIMATED_FIX);
}

static failsafeProcedure_e failsafeChooseFailsafeProcedure(void)
{
    uint32_t now = failsafeNow();

    /* iNav flight/failsafe.c:343-363. */
    if (failsafeInWaypointMission() &&
        s_failsafeConfig.failsafe_mission_delay != 0) {
        if (s_state.wpModeDelayedFailsafeStart == 0u) {
            s_state.wpModeDelayedFailsafeStart = now;
            return FAILSAFE_PROCEDURE_NONE;
        }
        if (elapsedMs(now, s_state.wpModeDelayedFailsafeStart) <
                (uint32_t)MILLIS_PER_SECOND *
                    (uint16_t)s_failsafeConfig.failsafe_mission_delay ||
            s_failsafeConfig.failsafe_mission_delay == -1) {
            return FAILSAFE_PROCEDURE_NONE;
        }
    }

    /* iNav flight/failsafe.c:365-368. */
    if ((navManualEmergLandingActive != NULL &&
         navManualEmergLandingActive()) ||
        STATE(LANDING_DETECTED)) {
        return FAILSAFE_PROCEDURE_NONE;
    }

    /* iNav flight/failsafe.c:370-380. */
    if (s_failsafeConfig.failsafe_min_distance > 0u &&
        failsafeHasFixOrEstimate() && STATE(GPS_FIX_HOME) &&
        navGetDistanceToHomeSq != NULL) {
        uint32_t distanceSq;

        if (navGetDistanceToHomeSq(&distanceSq)) {
            uint32_t minimum = s_failsafeConfig.failsafe_min_distance;
            uint32_t minimumSq;

            if (minimum > 0xFFFFu / minimum) {
                minimumSq = UINT32_MAX;
            } else {
                minimumSq = minimum * minimum;
            }
            if (distanceSq < minimumSq) {
                return (failsafeProcedure_e)
                    s_failsafeConfig.failsafe_min_distance_procedure;
            }
        }
    }

    return (failsafeProcedure_e)s_failsafeConfig.failsafe_procedure;
}

#ifdef USE_GPS_FIX_ESTIMATION
bool checkGPSFixFailsafe(void)
{
    uint32_t now = failsafeNow();

    if (STATE(GPS_ESTIMATED_FIX) && failsafeInWaypointMission() &&
        s_failsafeConfig.failsafe_gps_fix_estimation_delay >= 0) {
        if (s_state.wpModeGPSFixEstimationDelayedFailsafeStart == 0u) {
            s_state.wpModeGPSFixEstimationDelayedFailsafeStart = now;
        } else {
            int32_t delay = s_failsafeConfig.failsafe_gps_fix_estimation_delay;
            uint32_t minimum = (uint32_t)MILLIS_PER_SECOND *
                               (uint32_t)(delay < 7 ? 7 : delay);

            if (elapsedMs(now,
                          s_state.wpModeGPSFixEstimationDelayedFailsafeStart) >
                minimum) {
                bool forcedRthActive =
                    navGetForcedRthState != NULL &&
                    navGetForcedRthState() != RTH_IDLE;

                if (!forcedRthActive) {
                    failsafeSetActiveProcedure(FAILSAFE_PROCEDURE_RTH);
                    failsafeActivate(FAILSAFE_RETURN_TO_HOME);
                    if (navActivateForcedRth != NULL) {
                        navActivateForcedRth();
                    }
                    return true;
                }
            }
        }
    } else {
        s_state.wpModeGPSFixEstimationDelayedFailsafeStart = 0;
    }
    return false;
}
#endif

static void failsafeRefreshConfigIfChanged(void)
{
    uint32_t change = paramChangeCount != NULL ? paramChangeCount() : 0u;

    if (change != s_paramChangeCount) {
        failsafeReset();
    }
}

void failsafeUpdateState(void)
{
    bool receivingRxDataAndNotFailsafeMode;
    bool armed;
    bool sticksAreMoving;
    bool reprocessState;

    failsafeRefreshConfigIfChanged();

    if (!failsafeIsMonitoring() || s_state.suspended) {
        return;
    }

    receivingRxDataAndNotFailsafeMode =
        failsafeIsReceivingRxData() &&
        !(IS_RC_MODE_ACTIVE != NULL &&
          IS_RC_MODE_ACTIVE(BOXFAILSAFE));
    armed = rcOutputIsArmed != NULL && rcOutputIsArmed();
    sticksAreMoving = failsafeCheckStickMotion();

    do {
        reprocessState = false;

        switch (s_state.phase) {
        case FAILSAFE_IDLE:
            if (armed) {
                if (!(rcModesThrottleStickIsLow != NULL &&
                      rcModesThrottleStickIsLow())) {
                    s_state.throttleLowPeriod =
                        failsafeNow() +
                        (uint32_t)s_failsafeConfig
                            .failsafe_throttle_low_delay *
                            MILLIS_PER_TENTH_SECOND;
                }

#ifdef USE_GPS_FIX_ESTIMATION
                if (checkGPSFixFailsafe()) {
                    reprocessState = true;
                } else
#endif
                if (!receivingRxDataAndNotFailsafeMode) {
                    bool motorStopOrIdle =
                        navMotorStopOrIdleRequested != NULL &&
                        navMotorStopOrIdleRequested();

                    if ((s_failsafeConfig.failsafe_throttle_low_delay != 0u &&
                         elapsedMs(failsafeNow(),
                                   s_state.throttleLowPeriod) > 0u) ||
                        motorStopOrIdle) {
                        failsafeSetActiveProcedure(
                            FAILSAFE_PROCEDURE_DROP_IT);
                        failsafeActivate(FAILSAFE_LANDED);
                        s_state.receivingRxDataPeriodPreset =
                            PERIOD_OF_3_SECONDS;
                    } else {
                        s_state.phase = FAILSAFE_RX_LOSS_DETECTED;
                        s_state.wpModeDelayedFailsafeStart = 0;
                    }
                    reprocessState = true;
                }
            } else {
                if (!receivingRxDataAndNotFailsafeMode) {
                    ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
                } else {
                    DISABLE_FLIGHT_MODE(FAILSAFE_MODE);
                }
                s_state.throttleLowPeriod = 0;
            }
            break;

        case FAILSAFE_RX_LOSS_DETECTED:
            if (receivingRxDataAndNotFailsafeMode) {
                s_state.phase = FAILSAFE_RX_LOSS_RECOVERED;
            } else {
                failsafeSetActiveProcedure(
                    failsafeChooseFailsafeProcedure());

                switch (s_state.activeProcedure) {
                case FAILSAFE_PROCEDURE_AUTO_LANDING:
                    failsafeActivate(FAILSAFE_LANDING);
                    if (navActivateForcedEmergLanding != NULL) {
                        navActivateForcedEmergLanding();
                    }
                    break;

                case FAILSAFE_PROCEDURE_DROP_IT:
                    failsafeActivate(FAILSAFE_LANDED);
                    s_state.receivingRxDataPeriodPreset =
                        PERIOD_OF_3_SECONDS;
                    break;

                case FAILSAFE_PROCEDURE_RTH:
                    failsafeActivate(FAILSAFE_RETURN_TO_HOME);
                    if (navActivateForcedRth != NULL) {
                        navActivateForcedRth();
                    }
                    break;

                case FAILSAFE_PROCEDURE_NONE:
                default:
                    failsafeActivate(FAILSAFE_RX_LOSS_IDLE);
                    break;
                }
            }
            reprocessState = true;
            break;

        case FAILSAFE_RX_LOSS_IDLE:
            if (receivingRxDataAndNotFailsafeMode && sticksAreMoving) {
                s_state.phase = FAILSAFE_RX_LOSS_RECOVERED;
                reprocessState = true;
            } else if (failsafeChooseFailsafeProcedure() !=
                       FAILSAFE_PROCEDURE_NONE) {
                s_state.phase = FAILSAFE_RX_LOSS_DETECTED;
                reprocessState = true;
            }
#ifdef USE_GPS_FIX_ESTIMATION
            else if (checkGPSFixFailsafe()) {
                reprocessState = true;
            }
#endif
            break;

        case FAILSAFE_RETURN_TO_HOME:
            if (receivingRxDataAndNotFailsafeMode && sticksAreMoving) {
                if (navAbortForcedRth != NULL) {
                    navAbortForcedRth();
                }
                s_state.phase = FAILSAFE_RX_LOSS_RECOVERED;
                reprocessState = true;
            } else {
                bool rthLanded = false;

                switch (navGetForcedRthState != NULL
                            ? navGetForcedRthState()
                            : RTH_IDLE) {
                case RTH_IN_PROGRESS:
                    break;

                case RTH_HAS_LANDED:
                    rthLanded = true;
                    break;

                case RTH_IDLE:
                default:
                    if (navAbortForcedRth != NULL) {
                        navAbortForcedRth();
                    }
                    failsafeSetActiveProcedure(
                        FAILSAFE_PROCEDURE_AUTO_LANDING);
                    failsafeActivate(FAILSAFE_LANDING);
                    /* failsafe.c:534-536: start the emergency landing so the
                     * LANDING phase sees EMERG_LAND_IN_PROGRESS instead of
                     * falling through to DROP_IT. */
                    if (navActivateForcedEmergLanding != NULL) {
                        navActivateForcedEmergLanding();
                    }
                    reprocessState = true;
                    break;
                }
                if (rthLanded || !armed) {
                    s_state.receivingRxDataPeriodPreset =
                        PERIOD_OF_30_SECONDS;
                    s_state.phase = FAILSAFE_LANDED;
                    reprocessState = true;
                }
            }
            break;

        case FAILSAFE_LANDING:
            if (receivingRxDataAndNotFailsafeMode && sticksAreMoving) {
                if (navAbortForcedEmergLanding != NULL) {
                    navAbortForcedEmergLanding();
                }
                s_state.phase = FAILSAFE_RX_LOSS_RECOVERED;
                reprocessState = true;
            } else {
                bool emergLanded = false;

                switch (navGetForcedEmergLandingState != NULL
                            ? navGetForcedEmergLandingState()
                            : EMERG_LAND_IDLE) {
                case EMERG_LAND_IN_PROGRESS:
                    break;

                case EMERG_LAND_HAS_LANDED:
                    emergLanded = true;
                    break;

                case EMERG_LAND_IDLE:
                default:
                    if (navAbortForcedEmergLanding != NULL) {
                        navAbortForcedEmergLanding();
                    }
                    failsafeSetActiveProcedure(FAILSAFE_PROCEDURE_DROP_IT);
                    failsafeActivate(FAILSAFE_LANDED);
                    reprocessState = true;
                    break;
                }
                if (emergLanded || failsafeShouldHaveCausedLandingByNow() ||
                    !armed) {
                    s_state.receivingRxDataPeriodPreset =
                        PERIOD_OF_30_SECONDS;
                    s_state.phase = FAILSAFE_LANDED;
                    reprocessState = true;
                }
            }
            break;

        case FAILSAFE_LANDED:
            s_armingDisabledBySystem = true;
            if (rcOutputForceDisarm != NULL) {
                rcOutputForceDisarm();
            }
            s_state.receivingRxDataPeriod =
                failsafeNow() + s_state.receivingRxDataPeriodPreset;
            s_state.phase = FAILSAFE_RX_LOSS_MONITORING;
            s_state.controlling = false;
            reprocessState = true;
            break;

        case FAILSAFE_RX_LOSS_MONITORING:
            if (receivingRxDataAndNotFailsafeMode) {
                if (elapsedMs(failsafeNow(),
                              s_state.receivingRxDataPeriod) > 0u) {
                    if (!(IS_RC_MODE_ACTIVE != NULL &&
                          IS_RC_MODE_ACTIVE(BOXARM))) {
                        s_armingDisabledBySystem = false;
                        s_state.phase = FAILSAFE_RX_LOSS_RECOVERED;
                        reprocessState = true;
                    }
                }
            } else {
                s_state.receivingRxDataPeriod =
                    failsafeNow() + s_state.receivingRxDataPeriodPreset;
            }
            break;

        case FAILSAFE_RX_LOSS_RECOVERED:
            s_state.throttleLowPeriod =
                failsafeNow() +
                (uint32_t)s_failsafeConfig.failsafe_throttle_low_delay *
                    MILLIS_PER_TENTH_SECOND;
            s_state.phase = FAILSAFE_IDLE;
            s_state.active = false;
            s_state.controlling = false;
            DISABLE_FLIGHT_MODE(FAILSAFE_MODE);
            reprocessState = true;
            break;

        default:
            break;
        }
    } while (reprocessState);
}
