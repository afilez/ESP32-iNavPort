/*
 * O5 - control service.
 *
 * Mode dispatch:
 *   MANUAL  rcOutputProcess(rc, NULL, MANUAL); O3 builds the RC axes.
 *   STAB    stick -> desired angle -> angle P -> rate setpoint -> rate PID
 *           -> controlSetpoint_t -> rcOutputProcess(STAB).
 *   NAV     N5 setpoint -> desired angle/rate -> the same angle P and rate
 *           PID path as STAB -> rcOutputProcess(NAV). A stale or invalid
 *           N5 setpoint falls back to MANUAL.
 *
 * The rate PID is fed the Q15 gyro rates from the latest S4 IMU sample,
 * converted to deg/s with the MPU6050 full scale. The outer angle loop still
 * uses the M4 Euler snapshot. A sample older than 20 ms invalidates the loop.
 * The PID output is the documented degree/degree-per-second command consumed
 * by the mixer. Each PID instance carries the same per-axis authority the
 * mixer applies (roll 45, pitch 30, yaw 100), so conditional integration stops
 * at that clamp instead of the module-wide 100.
 *
 * Contract: docs/fc/components/o5-control-service.md sections 3, 4 and 5.
 */
#include "control.h"

#include <stddef.h>
#include <string.h>

#include "config/param.h"
#include "config/pg.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "fc/rc_modes.h"
#include "math/fixed.h"
#include "math/rc_curves.h"
#include "mixer.h"
#include "pid.h"
#include "platform.h"
#include "rc/rc_output.h"
#include "sensors/sensor_bus.h"

#define CONTROL_IMU_STALE_MS           20U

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
    s_pidDebug.valid = false;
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
    return (uint32_t)(nowMs - imu->timestampMs) <= CONTROL_IMU_STALE_MS;
}

static bool controlRcUsable(const rcChannels_t *rc)
{
    return rc != NULL && rc->valid && rc->count >= 4U;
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

void controlGetLimits(q16_t *rollDeg, q16_t *pitchDeg, q16_t *yawRateDps)
{
    /*
     * The active copies are the only source.  max_angle_inclination is
     * decidegrees; stabilized.rates[FD_YAW] (index 2) is 10 dps per unit,
     * matching iNav pidRcCommandToRate().
     */
    const pidProfile_t *profile = &pidProfiles[controlActivePidProfileIndex()];

    if (rollDeg != NULL) {
        *rollDeg = (q16_t)((int32_t)profile->max_angle_inclination[0] *
                           Q16_ONE / 10);
    }
    if (pitchDeg != NULL) {
        *pitchDeg = (q16_t)((int32_t)profile->max_angle_inclination[1] *
                            Q16_ONE / 10);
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

static void controlRunAttitudeLoop(const attitudeSnapshot_t *attitude,
                                   uint32_t dtUs,
                                   uint16_t throttleUs,
                                   q16_t desiredRoll,
                                   q16_t desiredPitch,
                                   q16_t desiredYawRate,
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
    q16_t rollRate;
    q16_t pitchRate;
    q16_t yawRate;
    q16_t rollRateSp;
    q16_t pitchRateSp;
    q16_t rollOut;
    q16_t pitchOut;
    q16_t yawOut;
    bool piff = controllerType == PID_TYPE_PIFF;

    nowMs = platformMillis();
    if (!sensorBusGetImu(&imu) || !controlImuFresh(&imu, nowMs)) {
        controlResetState();
        return;
    }

    rollRate = controlGyroToQ16(imu.gx);
    pitchRate = controlGyroToQ16(imu.gy);
    yawRate = controlGyroToQ16(imu.gz);

    rollRateSp = q16Clamp(
        q16Mul(s_angleKp, desiredRoll - controlCdegToQ16(attitude->rollCentideg)),
        -s_rollRateLimit, s_rollRateLimit);
    pitchRateSp = q16Clamp(
        q16Mul(s_angleKp, desiredPitch - controlCdegToQ16(attitude->pitchCentideg)),
        -s_pitchRateLimit, s_pitchRateLimit);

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

        rollOut = pidApplyFixedWingRateController(
            &s_rollState, &rollGains, rollRateSp, rollRate, dtUs, nowMs,
            &rollConfig);
        pitchOut = pidApplyFixedWingRateController(
            &s_pitchState, &pitchGains, pitchRateSp, pitchRate, dtUs, nowMs,
            &pitchConfig);
        yawOut = pidApplyFixedWingRateController(
            &s_yawState, &yawGains, desiredYawRate, yawRate, dtUs, nowMs,
            &yawConfig);
    } else {
        rollOut = pidUpdate(&s_rollState, &s_rollTerms, rollRateSp - rollRate,
                            rollRate, dtUs);
        pitchOut = pidUpdate(&s_pitchState, &s_pitchTerms,
                             pitchRateSp - pitchRate, pitchRate, dtUs);
        yawOut = pidUpdate(&s_yawState, &s_yawTerms, desiredYawRate - yawRate,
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
    s_pidDebug.yaw.rateSp = desiredYawRate;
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

    maxBank = (q16_t)((int32_t)profile->max_angle_inclination[0] * Q16_ONE / 10);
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
    int16_t cmd;
    int16_t angleDecideg;
    q16_t desiredRoll;
    q16_t desiredPitch;
    q16_t desiredYawRate;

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
    cmd = getAxisRcCommand((int16_t)rc->us[0],
                           rateProfile->stabilized.rcExpo8, 0);
    angleDecideg = pidRcCommandToAngle(cmd,
                                       controlQ16DegToDecideg(s_rollLimit));
    desiredRoll = (q16_t)angleDecideg * Q16_ONE / 10;

    cmd = getAxisRcCommand((int16_t)rc->us[1],
                           rateProfile->stabilized.rcExpo8, 0);
    angleDecideg = pidRcCommandToAngle(cmd,
                                       controlQ16DegToDecideg(s_pitchLimit));
    desiredPitch = (q16_t)angleDecideg * Q16_ONE / 10;

    cmd = -getAxisRcCommand((int16_t)rc->us[3],
                            rateProfile->stabilized.rcYawExpo8, 0);
    desiredYawRate =
        (q16_t)pidRcCommandToAngle(cmd, (int16_t)(s_yawRateLimit / Q16_ONE)) *
        Q16_ONE;

    if (s_mode == OUTPUT_MODE_STAB) {
        controlApplyCoordinatedTurn(attitude, desiredRoll, desiredPitch,
                                    &desiredYawRate);
    }

    controlRunAttitudeLoop(attitude, dtUs, controlThrottleUs(rc), desiredRoll,
                           desiredPitch, desiredYawRate, ctl);
}

static void controlBuildNavSetpoint(const rcChannels_t *rc,
                                    const attitudeSnapshot_t *attitude,
                                    uint32_t dtUs,
                                    controlSetpoint_t *ctl)
{
    q16_t desiredRoll;
    q16_t desiredPitch;
    q16_t desiredYawRate;

    controlClearSetpoint(ctl);

    if (attitude == NULL || !attitude->valid) {
        controlResetState();
        return;
    }

    ctl->axis[3] = controlClampThrottle(s_navSetpoint.axis[3]);
    desiredRoll = q16Clamp(s_navSetpoint.rollDeg, -s_rollLimit, s_rollLimit);
    desiredPitch = q16Clamp(s_navSetpoint.pitchDeg, -s_pitchLimit, s_pitchLimit);
    desiredYawRate = q16Clamp(s_navSetpoint.yawRateDps, -s_yawRateLimit,
                              s_yawRateLimit);

    controlRunAttitudeLoop(attitude, dtUs, controlThrottleUs(rc), desiredRoll,
                           desiredPitch, desiredYawRate, ctl);
}

void controlProcess(const rcChannels_t *rc,
                    const attitudeSnapshot_t *attitude,
                    const failsafeVerdict_t *failsafe,
                    uint32_t dtUs)
{
    controlSetpoint_t ctl;
    bool armedBefore;
    bool failsafeActive;
    bool rcUsable;
    bool navFresh;

    if (!s_initialized) {
        return;
    }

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

    rcUsable = controlRcUsable(rc);

    if (failsafeActive) {
        controlResetState();
        rcOutputProcess(rc, NULL, s_mode, dtUs);
    } else if (s_mode == OUTPUT_MODE_MANUAL) {
        rcOutputProcess(rc, NULL, OUTPUT_MODE_MANUAL, dtUs);
    } else if (!rcUsable) {
        failsafeRequest_t request = { true, false, false };

        s_mode = OUTPUT_MODE_MANUAL;
        controlResetState();
        rcOutputSetFailsafeRequest(&request);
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
    memset(out, 0, sizeof(*out));
    out->pid[PID_ROLL] = (pidTerms_t){
        profile->pid[PID_ROLL][0], profile->pid[PID_ROLL][1],
        profile->pid[PID_ROLL][2], profile->pid[PID_ROLL][3]
    };
    out->pid[PID_PITCH] = (pidTerms_t){
        profile->pid[PID_PITCH][0], profile->pid[PID_PITCH][1],
        profile->pid[PID_PITCH][2], profile->pid[PID_PITCH][3]
    };
    out->pid[PID_YAW] = (pidTerms_t){
        profile->pid[PID_YAW][0], profile->pid[PID_YAW][1],
        profile->pid[PID_YAW][2], profile->pid[PID_YAW][3]
    };
    return true;
}

bool controlStorePidProfile(const pidBank_t *bank)
{
    pidProfile_t *profile;

    if (bank == NULL) {
        return false;
    }
    profile = &pidProfiles[controlActivePidProfileIndex()];
    for (uint8_t axis = 0; axis < 3U; axis++) {
        profile->pid[axis][0] = bank->pid[axis].P;
        profile->pid[axis][1] = bank->pid[axis].I;
        profile->pid[axis][2] = bank->pid[axis].D;
        profile->pid[axis][3] = bank->pid[axis].FF;
    }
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
