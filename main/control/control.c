/*
 * O5 - control service.
 *
 * Mode dispatch:
 *   MANUAL  rcOutputProcess(rc, NULL, MANUAL); O3 builds the RC axes.
 *   STAB    stick -> desired angle -> outer loop -> rate setpoint -> rate PID
 *           -> controlSetpoint_t -> rcOutputProcess(STAB).
 *   NAV     N5 setpoint -> desired angle/rate -> the same outer loop and rate
 *           PID path as STAB -> rcOutputProcess(NAV). A stale or invalid
 *           N5 setpoint falls back to MANUAL.
 *
 * The outer loop has one implementation per controller type.  The fixed-wing
 * PIFF path ports iNav pidLevel() (P/6.56, the fw_i_level PT1, the HORIZON
 * blend, the fw_level_pitch_trim target); the legacy PID path keeps the
 * project's angle_kp error-to-rate gain unchanged.
 *
 * The rate PID is fed the Q15 gyro rates from the latest S4 IMU sample,
 * converted to deg/s with the MPU6050 full scale. The outer angle loop still
 * uses the M4 Euler snapshot. A sample older than 20 ms invalidates the loop.
 * The PID output is the documented degree/degree-per-second command consumed
 * by the mixer. Each PID instance carries the same per-axis authority the
 * mixer applies (roll 45, pitch 45, yaw 100), so conditional integration stops
 * at that clamp instead of the module-wide 100.
 *
 * Contract: docs/fc/components/o5-control-service.md sections 3, 4 and 5.
 */
#include "control.h"

#include <stddef.h>
#include <string.h>

#include "config/param.h"
#include "config/pg.h"
#include "control/level_trim.h"
#include "control/pid_autotune.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "fc/runtime_config.h"
#include "fc/rc_modes.h"
#include "math/fixed.h"
#include "math/rc_curves.h"
#include "mixer.h"
#include "pid.h"
#include "platform.h"
#include "rc/rc_output.h"
#include "sensors/sensor_bus.h"

#define CONTROL_IMU_STALE_MS           20U
/*
 * HIL frames arrive every 10..25 ms; 50 ms tolerates one dropped frame while
 * still stopping the loop on a paused simulator.  The hardware gate stays 20.
 */
#define CONTROL_HIL_IMU_STALE_MS       50U

/* HIL is linked in the firmware but not in every narrow host test binary. */
extern bool hilIsActive(void) __attribute__((weak));

/* iNav flight/pid.c:977 cos(80 deg) threshold and :993/:996 turn limits. */
#define CONTROL_TURN_MIN_COS_TILT_Q16  ((q16_t)11380)
#define CONTROL_TURN_MAX_BANK_Q16      ((q16_t)(60L << 16))
#define CONTROL_TURN_MIN_AIRSPEED_CMSS 300
#define CONTROL_TURN_MAX_AIRSPEED_CMSS 6000

static pidTerms_t s_rollTerms;
static pidTerms_t s_pitchTerms;
static pidTerms_t s_yawTerms;

static pidState_t s_rollState;
static pidState_t s_pitchState;
static pidState_t s_yawState;

static controlPidDebug_t s_pidDebug;

static q16_t s_angleKp;
static q16_t s_rollLimit;
static q16_t s_pitchLimit;
static q16_t s_yawRateLimit;
static q16_t s_rollRateLimit;
static q16_t s_pitchRateLimit;

/* fw_p_level / fw_i_level / fw_d_level, cached.  fw_level_pitch_trim is the
 * live AUTO LEVEL TRIM value owned by control/level_trim.c. */
static uint8_t s_fwPLevel;
static uint8_t s_fwILevel;
static uint8_t s_fwDLevel;

static pidLevelFilter_t s_rollLevelFilter;
static pidLevelFilter_t s_pitchLevelFilter;

static uint32_t s_paramChangeCount;

static uint8_t controlActivePidProfileIndex(void);

static outputMode_t s_mode;
static bool s_initialized;
static bool s_armedSeen;

static controlSetpoint_t s_navSetpoint;
static bool s_navSetpointValid;
static uint32_t s_navSetpointAgeUs;

static q16_t controlLoadQ16(const char *name, q16_t fallback)
{
    int32_t value;

    if (paramGet(name, &value)) {
        return (q16_t)value;
    }
    return fallback;
}

static q16_t controlLoadPositiveQ16(const char *name, q16_t fallback)
{
    q16_t value = controlLoadQ16(name, fallback);

    return value > 0 ? value : fallback;
}

static uint16_t controlLoadU16(const char *name, int32_t fallback,
                               int32_t minimum, int32_t maximum)
{
    int32_t value;

    if (!paramGet(name, &value)) {
        value = fallback;
    }
    if (value < minimum) {
        value = minimum;
    } else if (value > maximum) {
        value = maximum;
    }
    return (uint16_t)value;
}

/*
 * fw_p_level/fw_i_level/fw_d_level are bank_fw.pid[PID_LEVEL] (iNav
 * PG_PID_PROFILE); the C1 parameters are its projection, so the bank is read
 * here after pidProfilesSyncGainsFromParams() has applied a CLI/MSP write.
 * The pitch trim is the live AUTO LEVEL TRIM value (control/level_trim.c),
 * which starts at the fw_level_pitch_trim parameter.
 */
static void controlLoadLevelConfig(void)
{
    const pidBank_t *bank =
        &pidProfiles[controlActivePidProfileIndex()].bank_fw;

    s_fwPLevel = pidGainToWire(bank->pid[PID_LEVEL].P);
    s_fwILevel = pidGainToWire(bank->pid[PID_LEVEL].I);
    s_fwDLevel = pidGainToWire(bank->pid[PID_LEVEL].D);
}

static uint16_t controlThrottleUs(const rcChannels_t *rc)
{
    uint16_t value;

    if (rc == NULL || rc->count <= 2U) {
        return (uint16_t)RC_CHANNEL_CENTER_US;
    }
    value = rc->us[2];
    if (value < RC_CHANNEL_MIN_US) {
        value = RC_CHANNEL_MIN_US;
    } else if (value > RC_CHANNEL_MAX_US) {
        value = RC_CHANNEL_MAX_US;
    }
    return value;
}

static void controlLoadFwRateConfig(pidFixedWingRateConfig_t *config)
{
    config->itermLockTimeMaxMs =
        controlLoadU16("fw_iterm_lock_time_max_ms", 500, 100, 1000);
    config->itermLockRateLimit =
        (uint8_t)controlLoadU16("fw_iterm_lock_rate_threshold", 40, 10, 100);
    config->itermLockEngageThreshold =
        (uint8_t)controlLoadU16("fw_iterm_lock_engage_threshold", 10, 5, 25);
    config->itermLimitPercent =
        controlLoadU16("pid_iterm_limit_percent", 33, 0, 200);
}

static void controlConfigurePid(pidState_t *state, pidTerms_t *terms,
                                q16_t p, q16_t i, q16_t d, q16_t ff)
{
    terms->P = p;
    terms->I = i;
    terms->D = d;
    terms->FF = ff;
    pidStateReset(state);
}

static bool controlTermsEqual(const pidTerms_t *a, const pidTerms_t *b)
{
    return a->P == b->P && a->I == b->I && a->D == b->D && a->FF == b->FF;
}

static void controlApplyPidTerms(pidState_t *state, pidTerms_t *terms,
                                 const pidTerms_t *requested)
{
    if (controlTermsEqual(terms, requested)) {
        return;
    }
    controlConfigurePid(state, terms, requested->P, requested->I,
                        requested->D, requested->FF);
}

static void controlResetState(void)
{
    pidStateReset(&s_rollState);
    pidStateReset(&s_pitchState);
    pidStateReset(&s_yawState);
    pidLevelFilterReset(&s_rollLevelFilter);
    pidLevelFilterReset(&s_pitchLevelFilter);
    s_pidDebug.valid = false;
}

static void controlRefreshLimits(void);

/*
 * Limits and the fw_* level settings live in the parameter table, so a CLI or
 * MSP write must reach a running loop without a reboot or a profile switch.
 * paramChangeCount() is the documented cache-invalidation signal.
 */
static void controlRefreshCachedConfig(void)
{
    uint32_t change = paramChangeCount();

    if (change == s_paramChangeCount) {
        return;
    }
    s_paramChangeCount = change;
    controlRefreshLimits();
}

static q16_t controlCdegToQ16(int32_t cdeg)
{
    return (q16_t)(((int64_t)cdeg * Q16_ONE) / 100);
}

static q16_t controlGyroToQ16(int16_t raw)
{
    return (q16_t)(((int64_t)raw * GYRO_FS_DPS * Q16_ONE) / Q15_ONE);
}

static bool controlImuFresh(const imuSample_t *imu, uint32_t nowMs)
{
    uint32_t maxAgeMs = (hilIsActive != NULL && hilIsActive())
                            ? CONTROL_HIL_IMU_STALE_MS
                            : CONTROL_IMU_STALE_MS;

    return (uint32_t)(nowMs - imu->timestampMs) <= maxAgeMs;
}

/* Q16.16 degrees -> decidegrees, the unit pidRcCommandToAngle() consumes. */
static int16_t controlQ16DegToDecideg(q16_t degrees)
{
    return (int16_t)(((int64_t)degrees * 10) / Q16_ONE);
}

static uint8_t controlActivePidProfileIndex(void)
{
    uint8_t index = systemConfig.current_profile_index;

    return index < MAX_PID_PROFILE_COUNT ? index : 0;
}

pidControllerType_e controlPidControllerType(void)
{
    const pidProfile_t *profile = &pidProfiles[controlActivePidProfileIndex()];
    uint8_t mixerIndex = systemConfig.current_mixer_profile_index;

    if (mixerIndex >= MAX_MIXER_PROFILE_COUNT) {
        mixerIndex = 0;
    }
    return pidControllerTypeSelect(
        (pidControllerType_e)profile->pidControllerType,
        (flyingPlatformType_e)mixerProfiles[mixerIndex].mixer_config.platformType);
}

/*
 * The inclination parameters are authoritative and the active profile's
 * max_angle_inclination[] is their projection (pidProfilesSyncLimitsFromParams
 * / pidProfilesLimitsStoreToParam).  A CLI or MSP write therefore takes effect
 * on the next call; the profile field is the fallback for callers that build
 * control without a parameter table.
 */
static int32_t controlInclination(uint8_t axis)
{
    static const char *const names[2] = {
        "max_angle_inclination_rll", "max_angle_inclination_pit"
    };
    const pidProfile_t *profile = &pidProfiles[controlActivePidProfileIndex()];
    int32_t value;

    if (paramGet(names[axis], &value)) {
        return value;
    }
    return profile->max_angle_inclination[axis];
}

void controlGetLimits(q16_t *rollDeg, q16_t *pitchDeg, q16_t *yawRateDps)
{
    /*
     * max_angle_inclination is decidegrees; stabilized.rates[FD_YAW] (index 2)
     * is 10 dps per unit, matching iNav pidRcCommandToRate().
     */
    if (rollDeg != NULL) {
        *rollDeg = (q16_t)(controlInclination(0) * Q16_ONE / 10);
    }
    if (pitchDeg != NULL) {
        *pitchDeg = (q16_t)(controlInclination(1) * Q16_ONE / 10);
    }
    if (yawRateDps != NULL) {
        *yawRateDps = (q16_t)((int32_t)controlRateProfileActive()
                                  ->stabilized.rates[2] *
                              10 * Q16_ONE);
    }
}

bool controlInit(void)
{
    q16_t angleKp;

    s_rollRateLimit = controlLoadPositiveQ16("rate_limit_roll",
                                             CONTROL_DEFAULT_RATE_LIMIT_Q16);
    s_pitchRateLimit = controlLoadPositiveQ16("rate_limit_pitch",
                                              CONTROL_DEFAULT_RATE_LIMIT_Q16);

    angleKp = controlLoadQ16("angle_kp", CONTROL_DEFAULT_ANGLE_KP_Q16);
    s_angleKp = angleKp > 0 ? angleKp : CONTROL_DEFAULT_ANGLE_KP_Q16;

    s_mode = OUTPUT_MODE_MANUAL;
    s_initialized = true;
    s_armedSeen = rcOutputIsArmed();
    s_navSetpointValid = false;
    s_navSetpointAgeUs = 0U;
    s_paramChangeCount = paramChangeCount();
    levelTrimInit();
    controlResetState();

    /*
     * The boot path reuses the runtime switch so the gain cache and the
     * authority limits come from the active copies exactly like a profile
     * change, keeping controlLoadPidProfile() at its three call sites.
     */
    setConfigProfile(controlActivePidProfileIndex());
    return true;
}

void controlSetNavSetpoint(const controlSetpoint_t *setpoint)
{
    if (setpoint == NULL) {
        s_navSetpointValid = false;
    } else {
        s_navSetpoint = *setpoint;
        s_navSetpointValid = setpoint->valid;
    }
    s_navSetpointAgeUs = 0U;
}

static uint32_t controlNavAgeAdd(uint32_t dtUs)
{
    if (UINT32_MAX - s_navSetpointAgeUs < dtUs) {
        return UINT32_MAX;
    }
    return s_navSetpointAgeUs + dtUs;
}

static bool controlNavSetpointFresh(void)
{
    return s_navSetpointValid &&
           s_navSetpointAgeUs <= (CONTROL_NAV_TIMEOUT_MS * 1000U);
}

void controlSetMode(outputMode_t mode)
{
    if (mode != OUTPUT_MODE_MANUAL && mode != OUTPUT_MODE_STAB &&
        mode != OUTPUT_MODE_NAV) {
        mode = OUTPUT_MODE_MANUAL;
    }
    if (s_mode != mode) {
        s_mode = mode;
        controlResetState();
    }
}

outputMode_t controlGetMode(void)
{
    return s_mode;
}

void controlResetPidAccumulators(void)
{
    pidStateReset(&s_rollState);
    pidStateReset(&s_pitchState);
    pidStateReset(&s_yawState);
}

void controlSetItermLimitActive(bool active)
{
    pidStateSetItermLimitActive(&s_rollState, active);
    pidStateSetItermLimitActive(&s_pitchState, active);
    pidStateSetItermLimitActive(&s_yawState, active);
}

bool controlGetPidDebug(controlPidDebug_t *out)
{
    if (out == NULL || !s_initialized) {
        return false;
    }
    *out = s_pidDebug;
    return s_pidDebug.valid;
}

bool controlGetAutotrimState(controlAutotrimState_t *out)
{
    if (out == NULL || !s_initialized) {
        return false;
    }
    out->rateSp[PID_ROLL] = s_pidDebug.roll.rateSp;
    out->rateSp[PID_PITCH] = s_pidDebug.pitch.rateSp;
    out->rateSp[PID_YAW] = s_pidDebug.yaw.rateSp;
    out->iterm[PID_ROLL] = s_rollState.integ;
    out->iterm[PID_PITCH] = s_pitchState.integ;
    out->iterm[PID_YAW] = s_yawState.integ;
    out->limit[PID_ROLL] = s_rollState.limit;
    out->limit[PID_PITCH] = s_pitchState.limit;
    out->limit[PID_YAW] = s_yawState.limit;
    out->valid = s_pidDebug.valid;
    return out->valid;
}

void controlReducePidAccumulator(pidIndex_e axis, int16_t deltaMixerUnits)
{
    switch (axis) {
    case PID_ROLL:
        pidReduceErrorAccumulator(&s_rollState, deltaMixerUnits);
        break;
    case PID_PITCH:
        pidReduceErrorAccumulator(&s_pitchState, deltaMixerUnits);
        break;
    case PID_YAW:
        pidReduceErrorAccumulator(&s_yawState, deltaMixerUnits);
        break;
    default:
        break;
    }
}

static void controlClearSetpoint(controlSetpoint_t *ctl)
{
    ctl->axis[0] = 0;
    ctl->axis[1] = 0;
    ctl->axis[2] = 0;
    ctl->axis[3] = 0;
    ctl->rollDeg = 0;
    ctl->pitchDeg = 0;
    ctl->yawRateDps = 0;
    ctl->axesValid = false;
    ctl->valid = false;
}

static q15_t controlClampThrottle(q15_t axis)
{
    if (axis < 0) {
        return 0;
    }
    return axis;
}

/*
 * ANGLE/HORIZON inputs of the STAB path.  desiredRoll/desiredPitch are the
 * angle targets in degrees Q16.16, rawRoll/rawPitchRateDps the rate-mode stick
 * targets of iNav's step 2 (pidRcCommandToRate) and horizonMagnitude the
 * calcHorizonRateMagnitude() blend, 0 outside HORIZON.  The NAV path has no
 * sticks, so it passes a zero blend.
 */
typedef struct {
    q16_t desiredRoll;
    q16_t desiredPitch;
    q16_t desiredYawRate;
    q16_t rawRollRateDps;
    q16_t rawPitchRateDps;
    q16_t horizonMagnitude;
} controlAngleCommand_t;

static void controlRunAttitudeLoop(const attitudeSnapshot_t *attitude,
                                   uint32_t dtUs,
                                   uint16_t throttleUs,
                                   const controlAngleCommand_t *command,
                                   controlSetpoint_t *ctl)
{
    imuSample_t imu;
    const controlRateConfig_t *rateProfile = controlRateProfileActive();
    pidControllerType_e controllerType = controlPidControllerType();
    pidFixedWingTpaConfig_t tpaConfig;
    pidFixedWingGains_t rollGains;
    pidFixedWingGains_t pitchGains;
    pidFixedWingGains_t yawGains;
    pidFixedWingRateConfig_t baseConfig;
    pidFixedWingRateConfig_t rollConfig;
    pidFixedWingRateConfig_t pitchConfig;
    pidFixedWingRateConfig_t yawConfig;
    q16_t tpaFactor = Q16_ONE;
    uint32_t nowMs;
    q16_t measuredRoll;
    q16_t measuredPitch;
    q16_t rollRate;
    q16_t pitchRate;
    q16_t yawRate;
    q16_t rollRateSp;
    q16_t pitchRateSp;
    q16_t rollMaxRate;
    q16_t pitchMaxRate;
    q16_t rollOut;
    q16_t pitchOut;
    q16_t yawOut;
    q16_t rollPff = 0;
    q16_t pitchPff = 0;
    q16_t yawPff = 0;
    bool piff = controllerType == PID_TYPE_PIFF;

    nowMs = platformMillis();
    if (!attitudeGetPreparedImu(&imu) || !controlImuFresh(&imu, nowMs)) {
        controlResetState();
        return;
    }

    /*
     * iNav flight/pid.c:1189-1192 copies gyro.gyroADCf straight into
     * pidState[axis].gyroRate.  gyro.gyroADCf is the body vector after
     * applySensorAlignment()/applyBoardAlignment() (sensors/gyro.c:476-483);
     * the prepared sample carries those same calibrated, board-rotated axes,
     * so every rate keeps its sign.  In this right-handed X-forward/Y-left/
     * Z-up frame a positive gyro is right roll, nose-down pitch and
     * clockwise-decreasing heading, exactly iNav's convention.
     */
    rollRate = controlGyroToQ16(imu.gx);
    pitchRate = controlGyroToQ16(imu.gy);
    yawRate = controlGyroToQ16(imu.gz);
    measuredRoll = controlCdegToQ16(attitude->rollCentideg);
    measuredPitch = controlCdegToQ16(attitude->pitchCentideg);

    /*
     * iNav clamps the level rate target to the rate profile's per-axis
     * authority (stabilized.rates[axis] * 10 deg/s).  The legacy PID path
     * keeps the project's angle_kp gain and rate_limit clamp.
     */
    rollMaxRate =
        (q16_t)((int32_t)rateProfile->stabilized.rates[0] * 10 * Q16_ONE);
    pitchMaxRate =
        (q16_t)((int32_t)rateProfile->stabilized.rates[1] * 10 * Q16_ONE);

    if (piff) {
        rollRateSp = pidLevelRateTarget(&s_rollLevelFilter,
                                        command->desiredRoll - measuredRoll,
                                        s_fwPLevel, s_fwILevel, rollMaxRate,
                                        dtUs);
        pitchRateSp = pidLevelRateTarget(&s_pitchLevelFilter,
                                         command->desiredPitch - measuredPitch,
                                         s_fwPLevel, s_fwILevel, pitchMaxRate,
                                         dtUs);
        if (command->horizonMagnitude > 0) {
            rollRateSp = pidLevelHorizonBlend(rollRateSp,
                                              command->rawRollRateDps,
                                              command->horizonMagnitude);
            pitchRateSp = pidLevelHorizonBlend(pitchRateSp,
                                               command->rawPitchRateDps,
                                               command->horizonMagnitude);
        }
    } else {
        rollRateSp = q16Clamp(
            q16Mul(s_angleKp, command->desiredRoll - measuredRoll),
            -s_rollRateLimit, s_rollRateLimit);
        pitchRateSp = q16Clamp(
            q16Mul(s_angleKp, command->desiredPitch - measuredPitch),
            -s_pitchRateLimit, s_pitchRateLimit);
    }

    if (piff) {
        tpaConfig.tpaRate = rateProfile->throttle.dynPID;
        tpaConfig.tpaBreakpoint = rateProfile->throttle.pa_breakpoint;
        tpaConfig.throttleIdle = getThrottleIdleValue();
        tpaConfig.armed = rcOutputIsArmed();
        tpaConfig.autoTune = IS_RC_MODE_ACTIVE(BOXAUTOTUNE);
        tpaFactor = pidFixedWingTPAFactor(&tpaConfig, throttleUs);

        pidFixedWingGainsUpdate(&rollGains, &s_rollTerms, s_rollLimit,
                                tpaFactor);
        pidFixedWingGainsUpdate(&pitchGains, &s_pitchTerms, s_pitchLimit,
                                tpaFactor);
        pidFixedWingGainsUpdate(&yawGains, &s_yawTerms, s_yawRateLimit,
                                tpaFactor);

        controlLoadFwRateConfig(&baseConfig);
        rollConfig = baseConfig;
        pitchConfig = baseConfig;
        yawConfig = baseConfig;
        rollConfig.maxRate =
            (q16_t)((int32_t)rateProfile->stabilized.rates[0] * 10 * Q16_ONE);
        pitchConfig.maxRate =
            (q16_t)((int32_t)rateProfile->stabilized.rates[1] * 10 * Q16_ONE);
        yawConfig.maxRate =
            (q16_t)((int32_t)rateProfile->stabilized.rates[2] * 10 * Q16_ONE);

        rollOut = pidApplyFixedWingRateControllerEx(
            &s_rollState, &rollGains, rollRateSp, rollRate, dtUs, nowMs,
            &rollConfig, &rollPff);
        pitchOut = pidApplyFixedWingRateControllerEx(
            &s_pitchState, &pitchGains, pitchRateSp, pitchRate, dtUs, nowMs,
            &pitchConfig, &pitchPff);
        yawOut = pidApplyFixedWingRateControllerEx(
            &s_yawState, &yawGains, command->desiredYawRate, yawRate, dtUs, nowMs,
            &yawConfig, &yawPff);
#ifdef USE_AUTOTUNE_FIXED_WING
        /*
         * iNav pid.c:828-829 samples only while AUTO_TUNE is engaged and the
         * flight mode is not MANUAL_MODE.  The state itself still latches in
         * MANUAL (pid_autotune.c:171-185); only the per-axis sample is skipped.
         */
        if (FLIGHT_MODE(AUTO_TUNE) && controlGetMode() != OUTPUT_MODE_MANUAL) {
            autotuneFixedWingUpdate(
                PID_ROLL, rollRateSp, rollRate,
                pidItermToMixerUnits(rollPff, s_rollState.limit));
            autotuneFixedWingUpdate(
                PID_PITCH, pitchRateSp, pitchRate,
                pidItermToMixerUnits(pitchPff, s_pitchState.limit));
            autotuneFixedWingUpdate(
                PID_YAW, command->desiredYawRate, yawRate,
                pidItermToMixerUnits(yawPff, s_yawState.limit));
        }
#endif
    } else {
        rollOut = pidUpdate(&s_rollState, &s_rollTerms, rollRateSp - rollRate,
                            rollRate, dtUs);
        pitchOut = pidUpdate(&s_pitchState, &s_pitchTerms,
                             pitchRateSp - pitchRate, pitchRate, dtUs);
        yawOut = pidUpdate(&s_yawState, &s_yawTerms, command->desiredYawRate - yawRate,
                           yawRate, dtUs);
    }

    s_pidDebug.roll.rateSp = rollRateSp;
    s_pidDebug.roll.rateMeasured = rollRate;
    s_pidDebug.roll.output = rollOut;
    s_pidDebug.roll.integ = s_rollState.integ;
    s_pidDebug.pitch.rateSp = pitchRateSp;
    s_pidDebug.pitch.rateMeasured = pitchRate;
    s_pidDebug.pitch.output = pitchOut;
    s_pidDebug.pitch.integ = s_pitchState.integ;
    s_pidDebug.yaw.rateSp = command->desiredYawRate;
    s_pidDebug.yaw.rateMeasured = yawRate;
    s_pidDebug.yaw.output = yawOut;
    s_pidDebug.yaw.integ = s_yawState.integ;
    s_pidDebug.valid = true;

    ctl->rollDeg = q16Clamp(rollOut, -s_rollLimit, s_rollLimit);
    ctl->pitchDeg = q16Clamp(pitchOut, -s_pitchLimit, s_pitchLimit);
    ctl->yawRateDps = q16Clamp(yawOut, -s_yawRateLimit, s_yawRateLimit);
    ctl->valid = true;
}

/*
 * iNav pidTurnAssistant() (flight/pid.c:971-1010) reduced to the fixed-wing
 * yaw term.  iNav additionally gates on the TURN_ASSISTANT box; this firmware
 * has no such box, so STAB plus an airplane platform is the whole trigger.
 *
 * The tilt gate uses the measured attitude snapshot (calculateCosTiltAngle),
 * while the pitch factor uses the desired pitch (pid.c:997 cos_approx of
 * pitchAngleTarget).  They must not share a source.
 */
static void controlApplyCoordinatedTurn(const attitudeSnapshot_t *attitude,
                                        q16_t desiredRoll,
                                        q16_t desiredPitch,
                                        q16_t *desiredYawRate)
{
    uint8_t mixerIndex = systemConfig.current_mixer_profile_index;
    const pidProfile_t *profile;
    q15_t sr;
    q15_t cr;
    q15_t sp;
    q15_t cp;
    q15_t sBank;
    q15_t cBank;
    q15_t sPitch;
    q15_t cPitch;
    q16_t cosTilt;
    q16_t maxBank;
    q16_t bank;
    q16_t tanBank;
    q16_t turnRad;
    q16_t cosPitch;
    int32_t airspeed;

    if (mixerIndex >= MAX_MIXER_PROFILE_COUNT) {
        mixerIndex = 0;
    }
    if (mixerProfiles[mixerIndex].mixer_config.platformType !=
        PLATFORM_AIRPLANE) {
        return;
    }

    radSinCos(cdegToRad(attitude->rollCentideg), &sr, &cr);
    radSinCos(cdegToRad(attitude->pitchCentideg), &sp, &cp);
    (void)sr;
    (void)sp;
    cosTilt = q16Mul((q16_t)cr << 1, (q16_t)cp << 1);
    if (cosTilt < CONTROL_TURN_MIN_COS_TILT_Q16) {
        return;
    }

    profile = &pidProfiles[controlActivePidProfileIndex()];
    airspeed = profile->fixedWingReferenceAirspeed;
    if (airspeed < CONTROL_TURN_MIN_AIRSPEED_CMSS) {
        airspeed = CONTROL_TURN_MIN_AIRSPEED_CMSS;
    } else if (airspeed > CONTROL_TURN_MAX_AIRSPEED_CMSS) {
        airspeed = CONTROL_TURN_MAX_AIRSPEED_CMSS;
    }

    maxBank = (q16_t)(controlInclination(0) * Q16_ONE / 10);
    if (maxBank > CONTROL_TURN_MAX_BANK_Q16) {
        maxBank = CONTROL_TURN_MAX_BANK_Q16;
    }
    bank = q16Clamp(desiredRoll, -maxBank, maxBank);
    radSinCos(q16Mul(bank, DEG_TO_RAD_Q16), &sBank, &cBank);
    tanBank = q16Div((q16_t)sBank << 1, (q16_t)cBank << 1);
    turnRad = q16Mul(GRAVITY_CMSS_Q16, tanBank) / airspeed;

    radSinCos(q16Mul(desiredPitch, DEG_TO_RAD_Q16), &sPitch, &cPitch);
    (void)sPitch;
    cosPitch = (q16_t)cPitch << 1;

    *desiredYawRate +=
        q16Mul(-q16Mul(turnRad, RAD_TO_DEG_Q16), cosPitch);
}

static void controlBuildStabSetpoint(const rcChannels_t *rc,
                                     const attitudeSnapshot_t *attitude,
                                     uint32_t dtUs,
                                     controlSetpoint_t *ctl)
{
    controlSetpoint_t manual;
    const controlRateConfig_t *rateProfile = controlRateProfileActive();
    controlAngleCommand_t command;
    int16_t cmd;
    int16_t rollCmd;
    int16_t pitchCmd;
    int32_t trim;

    controlClearSetpoint(ctl);

    rcOutputBuildManualSetpoint(rc, &manual);
    ctl->axis[3] = manual.axis[3];

    if (attitude == NULL || !attitude->valid) {
        controlResetState();
        return;
    }

    /*
     * A frame shorter than four channels cannot carry AETR sticks; the
     * setpoint stays invalid and the output layer falls back to the manual
     * path instead of reading rc->us[] out of range.
     */
    if (rc == NULL || rc->count < 4U) {
        return;
    }

    /*
     * iNav fc_core.c:393-395 with the AETR wire order of this tree
     * (us[0] roll, us[1] pitch, us[3] yaw).  Deadband is fixed at 0 this round:
     * this tree has no rcControlsConfig, so no parameter is added.  Yaw keeps
     * iNav's negative sign.
     */
    rollCmd = getAxisRcCommand((int16_t)rc->us[0],
                               rateProfile->stabilized.rcExpo8, 0);
    pitchCmd = getAxisRcCommand((int16_t)rc->us[1],
                                rateProfile->stabilized.rcExpo8, 0);

    command.desiredRoll =
        (q16_t)pidLevelComputeTarget(rollCmd,
                                     controlQ16DegToDecideg(s_rollLimit),
                                     false, 0) *
        Q16_ONE / 10;
    command.desiredPitch =
        (q16_t)pidLevelComputeTarget(pitchCmd,
                                     controlQ16DegToDecideg(s_pitchLimit),
                                     false, 0) *
        Q16_ONE / 10;

    cmd = -getAxisRcCommand((int16_t)rc->us[3],
                            rateProfile->stabilized.rcYawExpo8, 0);
    command.desiredYawRate =
        (q16_t)pidRcCommandToAngle(cmd, (int16_t)(s_yawRateLimit / Q16_ONE)) *
        Q16_ONE;

    if (s_mode == OUTPUT_MODE_STAB) {
        controlApplyCoordinatedTurn(attitude, command.desiredRoll,
                                    command.desiredPitch,
                                    &command.desiredYawRate);
    }

    /*
     * iNav pid.c:619-635 applies fixedWingLevelTrim after the coordinated turn
     * has consumed the untrimmed target.  The target is iNav positive
     * nose-down, so a positive (nose-up) trim is subtracted there.
     */
    trim = levelTrimGetDecidegrees();
    command.desiredPitch =
        (q16_t)pidLevelComputeTarget(pitchCmd,
                                     controlQ16DegToDecideg(s_pitchLimit),
                                     true, trim) *
        Q16_ONE / 10;

    /*
     * iNav step 2 (pid.c:1152-1210) keeps the rate-mode stick target per axis;
     * HORIZON blends it with the level target.  The rate axis uses
     * pidRcCommandToRate(), not the angle map: the stored rate is tens of
     * deg/s and the result is deg/s.
     */
    command.rawRollRateDps =
        pidRcCommandToRate(rollCmd, rateProfile->stabilized.rates[0]);
    command.rawPitchRateDps =
        pidRcCommandToRate(pitchCmd, rateProfile->stabilized.rates[1]);
    command.horizonMagnitude =
        IS_RC_MODE_ACTIVE(BOXHORIZON)
            ? pidHorizonRateMagnitude(rollCmd, pitchCmd, s_fwDLevel)
            : 0;

    controlRunAttitudeLoop(attitude, dtUs, controlThrottleUs(rc), &command,
                           ctl);
}

static void controlBuildNavSetpoint(const rcChannels_t *rc,
                                    const attitudeSnapshot_t *attitude,
                                    uint32_t dtUs,
                                    controlSetpoint_t *ctl)
{
    controlAngleCommand_t command;

    controlClearSetpoint(ctl);

    if (attitude == NULL || !attitude->valid) {
        controlResetState();
        return;
    }

    ctl->axis[3] = controlClampThrottle(s_navSetpoint.axis[3]);
    command.desiredRoll =
        q16Clamp(s_navSetpoint.rollDeg, -s_rollLimit, s_rollLimit);
    command.desiredPitch =
        q16Clamp(s_navSetpoint.pitchDeg, -s_pitchLimit, s_pitchLimit);
    command.desiredYawRate = q16Clamp(s_navSetpoint.yawRateDps, -s_yawRateLimit,
                                     s_yawRateLimit);
    command.rawRollRateDps = 0;
    command.rawPitchRateDps = 0;
    command.horizonMagnitude = 0;

    controlRunAttitudeLoop(attitude, dtUs, controlThrottleUs(rc), &command,
                           ctl);
}

void controlProcess(const rcChannels_t *rc,
                    const attitudeSnapshot_t *attitude,
                    const failsafeVerdict_t *failsafe,
                    uint32_t dtUs)
{
    controlSetpoint_t ctl;
    bool armedBefore;
    bool failsafeActive;
    bool navFresh;

    if (!s_initialized) {
        return;
    }

    controlRefreshCachedConfig();
    levelTrimUpdate(dtUs);

    s_navSetpointAgeUs = controlNavAgeAdd(dtUs);
    navFresh = controlNavSetpointFresh();

    if (failsafe != NULL) {
        rcOutputSetFailsafeRequest(&failsafe->request);
    } else {
        rcOutputSetFailsafeRequest(NULL);
    }
    failsafeActive = failsafe != NULL &&
                     failsafeRequestActive(&failsafe->request);

    armedBefore = rcOutputIsArmed();
    if (armedBefore != s_armedSeen) {
        controlResetState();
        s_armedSeen = armedBefore;
    }
    if (s_mode != OUTPUT_MODE_STAB && s_mode != OUTPUT_MODE_NAV) {
        controlResetState();
    }

    if (failsafeActive && failsafeProcedureActive(FAILSAFE_PROCEDURE_NONE)) {
        /*
         * iNav NONE is a do-nothing procedure (flight/failsafe.c:487-490):
         * do not reset the loop and do not turn it into safe pulses/RTH.
         * rcOutputProcess() holds the last written outputs for this case.
         */
        rcOutputProcess(rc, NULL, s_mode, dtUs);
    } else if (failsafeActive &&
               (failsafeProcedureActive(FAILSAFE_PROCEDURE_RTH) ||
                failsafeProcedureActive(FAILSAFE_PROCEDURE_AUTO_LANDING)) &&
               s_mode == OUTPUT_MODE_NAV && navFresh) {
        /*
         * iNav keeps navigation in charge of a confirmed RTH failsafe
         * (flight/failsafe.c:460-495, navigation.c:4217-4280) and of the
         * AUTO_LANDING forced emergency landing (:471-473).  The loop is not
         * reset here: the request stays rcLost, but the NAV setpoint is fresh
         * and owns the aircraft.
         */
        controlBuildNavSetpoint(rc, attitude, dtUs, &ctl);
        rcOutputProcess(rc, &ctl, OUTPUT_MODE_NAV, dtUs);
    } else if (failsafeActive) {
        controlResetState();
        rcOutputProcess(rc, NULL, s_mode, dtUs);
    } else if (s_mode == OUTPUT_MODE_MANUAL) {
        rcOutputProcess(rc, NULL, OUTPUT_MODE_MANUAL, dtUs);
    } else if (s_mode == OUTPUT_MODE_STAB) {
        controlBuildStabSetpoint(rc, attitude, dtUs, &ctl);
        rcOutputProcess(rc, &ctl, OUTPUT_MODE_STAB, dtUs);
    } else if (s_mode == OUTPUT_MODE_NAV) {
        if (!navFresh) {
            s_mode = OUTPUT_MODE_MANUAL;
            controlResetState();
            rcOutputProcess(rc, NULL, OUTPUT_MODE_MANUAL, dtUs);
        } else {
            controlBuildNavSetpoint(rc, attitude, dtUs, &ctl);
            rcOutputProcess(rc, &ctl, OUTPUT_MODE_NAV, dtUs);
        }
    } else {
        s_mode = OUTPUT_MODE_MANUAL;
        controlResetState();
        rcOutputProcess(rc, NULL, OUTPUT_MODE_MANUAL, dtUs);
    }

    {
        bool armedAfter = rcOutputIsArmed();

        if (armedAfter != armedBefore) {
            controlResetState();
        }
        s_armedSeen = armedAfter;
    }
}

bool controlGetPidBank(pidBank_t *out)
{
    if (out == NULL || !s_initialized) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->pid[PID_ROLL] = s_rollTerms;
    out->pid[PID_PITCH] = s_pitchTerms;
    out->pid[PID_YAW] = s_yawTerms;
    return true;
}

bool controlSetPidBank(const pidBank_t *bank)
{
    if (bank == NULL || !s_initialized) {
        return false;
    }
    controlApplyPidTerms(&s_rollState, &s_rollTerms, &bank->pid[PID_ROLL]);
    controlApplyPidTerms(&s_pitchState, &s_pitchTerms, &bank->pid[PID_PITCH]);
    controlApplyPidTerms(&s_yawState, &s_yawTerms, &bank->pid[PID_YAW]);
    return true;
}

static void controlRefreshLimits(void)
{
    q16_t rollLimit;
    q16_t pitchLimit;
    q16_t yawRateLimit;

    controlGetLimits(&rollLimit, &pitchLimit, &yawRateLimit);
    s_rollLimit = rollLimit > 0 ? rollLimit : CONTROL_DEFAULT_ROLL_LIMIT_Q16;
    s_pitchLimit = pitchLimit > 0 ? pitchLimit : CONTROL_DEFAULT_PITCH_LIMIT_Q16;
    s_yawRateLimit =
        yawRateLimit > 0 ? yawRateLimit : CONTROL_DEFAULT_YAW_LIMIT_Q16;

    controlLoadLevelConfig();

    pidStateSetLimit(&s_rollState, s_rollLimit);
    pidStateSetLimit(&s_pitchState, s_pitchLimit);
    pidStateSetLimit(&s_yawState, s_yawRateLimit);
}

bool controlSnapshotPidProfile(pidBank_t *out)
{
    const pidProfile_t *profile = &pidProfiles[controlActivePidProfileIndex()];

    if (out == NULL) {
        return false;
    }
    *out = *pidProfileBank(profile, controlPidControllerType());
    return true;
}

bool controlStorePidProfile(const pidBank_t *bank)
{
    pidProfile_t *profile;

    if (bank == NULL) {
        return false;
    }
    profile = &pidProfiles[controlActivePidProfileIndex()];
    *pidProfileBankMutable(profile, controlPidControllerType()) = *bank;
    pidProfilesGainsStoreToParam();
    return true;
}

void controlResetPidProfile(void)
{
    pidProfileResetActive(controlActivePidProfileIndex());
    controlLoadPidProfile();
}

void controlLoadPidProfile(void)
{
    pidBank_t bank;

    (void)controlSnapshotPidProfile(&bank);
    (void)controlSetPidBank(&bank);
    /* TODO 9: processRcAdjustments() must call this after writing gains. */
}

/*
 * Auto Tune rewrites FF and the rate profile every 500 ms.  iNav's
 * schedulePidGainsUpdate() only recomputes the coefficients; it does not clear
 * the integrator or the previous measurement.  Mirror that path so the tune
 * sees the same aircraft response instead of a reset transient every update.
 */
void controlReloadPidGains(void)
{
    pidBank_t bank;

    if (!controlSnapshotPidProfile(&bank)) {
        return;
    }
    s_rollTerms = bank.pid[PID_ROLL];
    s_pitchTerms = bank.pid[PID_PITCH];
    s_yawTerms = bank.pid[PID_YAW];
}

void setConfigProfile(uint8_t index)
{
    if (index >= MAX_PROFILE_COUNT) {
        return;
    }
    pgActivateProfile(index);
    /*
     * iNav takes the rate profile from batteryProfile_t.controlRateProfile, but
     * nothing in this tree writes that field (all copies stay 0), so it cannot
     * follow the PID profile yet.  Fall back to the config profile index, which
     * is what the battery-profile default (0) would select anyway at boot.
     */
    setControlRateProfile(index);
    controlLoadPidProfile();
    controlRefreshLimits();
}
