/*
 * O5 - control service.
 *
 * Mode dispatch:
 *   MANUAL  controlComputeRcCommand() -> rcOutputBuildManualSetpointFromCommand()
 *           -> rcOutputProcess(rc, ctl, MANUAL).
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
extern uint16_t fwThrottleCruiseThrUs(void) __attribute__((weak));

/*
 * Rate dynamics (control P4).  test/CMakeLists.txt lists sources explicitly and
 * owns its own writer (task B1), so the narrow host binaries that link control.c
 * without control/rate_dynamics.c see a NULL reference and skip the curve;
 * the firmware and test_rate_dynamics resolve the real port.  Same pattern as
 * hilIsActive above.
 */
extern q16_t rateDynamicsApply(int32_t rcCommand, uint8_t axis, uint32_t dtUs)
    __attribute__((weak));

/*
 * TURN ASSIST (iNav 8.0 flight/pid.c:1011-1066 pidTurnAssistant).  The tilt
 * gate, the airspeed clamp and the +-60 deg bank clamp are the official limits
 * (pid.c:1019-1030); the rate-target clamp is stabilized.rates[axis] * 10
 * (pid.c:1055-1065).
 */
#define CONTROL_TURN_MIN_COS_TILT_Q30  ((int32_t)186453120) /* cos(80 deg) */
#define CONTROL_TURN_MAX_BANK_RAD      ((rad_t)(60L * DEG_TO_RAD_Q16))
#define CONTROL_TURN_MIN_AIRSPEED_CMSS 300
#define CONTROL_TURN_MAX_AIRSPEED_CMSS 6000
/*
 * iNav's GRAVITY_CMSS is 980.665f, kept here in milli-cm/s^2.  units.h's
 * GRAVITY_CMSS_Q16 rounds it to 981 cm/s^2, a 0.03 % error that is 1300 LSB of
 * the 45 deg turn rate and cannot meet the golden-vector acceptance.
 */
#define CONTROL_TURN_GRAVITY_MILLI     980665L
/* 2^-16 rad (one Q16.16 LSB) in Q1.30: sin of the odd last half-angle bit. */
#define CONTROL_TURN_SIN_LSB_Q30       ((int64_t)16384)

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

/* fw_turn_assist_pitch_gain / fw_turn_assist_yaw_gain, cached like the level
 * gains so the 100 Hz loop does not hit the parameter table every tick. */
static q16_t s_turnPitchGain = Q16_ONE;
static q16_t s_turnYawGain = Q16_ONE;

/* fw_yaw_iterm_freeze_bank_angle, degrees; 0 disables the freeze. */
static uint16_t s_fwYawItermFreezeBankAngle;

/* iNav navConfig()->fw.minThrottleDownPitchAngle (decidegrees) and
 * currentBatteryProfile->nav.fw.cruise_throttle (us), cached for the
 * automatic pitch-down stage of flight/pid.c:604-612. */
static uint16_t s_fwMinThrottleDownPitch;
static uint16_t s_navFwCruiseThr = 1400;

static uint32_t s_paramChangeCount;
static bool s_cachedConfigValid;

/* max_angle_inclination_{rll,pit} are read by the 100 Hz attitude loop; cache
 * them so controlInclination() never scans the parameter table. */
static uint16_t s_maxAngleInclination[2];
static bool s_inclinationBound;
static pidFixedWingRateConfig_t s_fwRateConfig = {
    .itermLockTimeMaxMs = 500,
    .itermLockRateLimit = 40,
    .itermLockEngageThreshold = 10,
    .itermLimitPercent = 33,
};

static uint8_t controlActivePidProfileIndex(void);

static void controlApplyTurnAssist(const attitudeSnapshot_t *attitude,
                                   int16_t rollCommand,
                                   int16_t pitchCommand,
                                   q16_t *rollRateTarget,
                                   q16_t *pitchRateTarget,
                                   q16_t *yawRateTarget);

static outputMode_t s_mode;
static bool s_initialized;
static bool s_armedSeen;
static uint16_t s_throttleUs = RC_CHANNEL_MIN_US;

static controlSetpoint_t s_navSetpoint;
static bool s_navSetpointValid;
static uint32_t s_navSetpointAgeUs;

/* Tick interval of the current controlProcess() step; controlComputeRcCommand()
 * has no dtUs argument (its other caller, rc_output.c, is MANUAL-only). */
static uint32_t s_commandDtUs;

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

/* iNav 8.0 keeps the published channel at 1500 (throttle rx_min_usec) until a
 * frame commits a value; a zero slot means "no history", not a stick input. */
static uint16_t controlChannelDefaultUs(uint8_t channel)
{
    return channel == RC_CHANNEL_THROTTLE ? (uint16_t)RC_CHANNEL_MIN_US
                                          : (uint16_t)RC_CHANNEL_CENTER_US;
}

static uint16_t controlThrottleUs(const rcChannels_t *rc)
{
    uint16_t value;

    if (rc == NULL || rc->count <= RC_CHANNEL_THROTTLE) {
        return (uint16_t)RC_CHANNEL_MIN_US;
    }
    value = rc->channel[RC_CHANNEL_THROTTLE].data;
    if (value == 0u) {
        return (uint16_t)RC_CHANNEL_MIN_US;
    }
    if (value < RC_CHANNEL_MIN_US) {
        value = RC_CHANNEL_MIN_US;
    } else if (value > RC_CHANNEL_MAX_US) {
        value = RC_CHANNEL_MAX_US;
    }
    return value;
}

static uint16_t controlChannelUs(const rcChannels_t *rc, uint8_t index)
{
    if (rc == NULL || index >= rc->count) {
        return (uint16_t)RC_CHANNEL_CENTER_US;
    }
    return rc->channel[index].data != 0u ? rc->channel[index].data
                               : controlChannelDefaultUs(index);
}

static int16_t controlRateDynamicsCommand(int16_t rcCommand, uint8_t axis)
{
    q16_t value;

    if (rateDynamicsApply == NULL) {
        return rcCommand;
    }
    value = rateDynamicsApply(rcCommand, axis, s_commandDtUs);
    return (int16_t)(value / Q16_ONE);
}

/*
 * The single sticks-to-axis conversion (control P2): channel microseconds ->
 * iNav rcCommand, RPY in the signed -500..+500 domain with the yaw negation
 * (fc_core.c:392) applied exactly once, throttle kept in microseconds until
 * controlCommandThrottleQ15() / rcOutputBuildManualSetpointFromCommand() turn
 * it into axis[3].  No other module may re-derive or rescale axis[0..2].
 */
void controlComputeRcCommand(const rcChannels_t *rc, outputMode_t mode,
                             failsafeRcCommand_t *out)
{
    const controlRateConfig_t *rateProfile = controlRateProfileActive();
    int16_t roll;
    int16_t pitch;
    int16_t yaw;

    if (out == NULL) {
        return;
    }

    if (mode == OUTPUT_MODE_MANUAL) {
        roll = getAxisRcCommand((int16_t)controlChannelUs(rc, 0),
                                rateProfile->manual.rcExpo8, 0);
        pitch = getAxisRcCommand((int16_t)controlChannelUs(rc, 1),
                                 rateProfile->manual.rcExpo8, 0);
        yaw = -getAxisRcCommand((int16_t)controlChannelUs(rc, RC_CHANNEL_YAW),
                                rateProfile->manual.rcYawExpo8, 0);
        roll = (int16_t)(((int32_t)roll *
                          (int32_t)rateProfile->manual.rates[0]) / 100);
        pitch = (int16_t)(((int32_t)pitch *
                           (int32_t)rateProfile->manual.rates[1]) / 100);
        yaw = (int16_t)(((int32_t)yaw *
                         (int32_t)rateProfile->manual.rates[2]) / 100);
    } else {
        roll = getAxisRcCommand((int16_t)controlChannelUs(rc, 0),
                                rateProfile->stabilized.rcExpo8, 0);
        pitch = getAxisRcCommand((int16_t)controlChannelUs(rc, 1),
                                 rateProfile->stabilized.rcExpo8, 0);
        yaw = -getAxisRcCommand((int16_t)controlChannelUs(rc, RC_CHANNEL_YAW),
                                rateProfile->stabilized.rcYawExpo8, 0);

        /* iNav fc_core.c:401-419: rate dynamics run on ROLL/PITCH/YAW in the
         * non-MANUAL branch only, before the command feeds angle/rate targets. */
        roll = controlRateDynamicsCommand(roll, 0);
        pitch = controlRateDynamicsCommand(pitch, 1);
        yaw = controlRateDynamicsCommand(yaw, 2);
    }

    out->roll = roll;
    out->pitch = pitch;
    out->yaw = yaw;
    out->throttleUs = controlThrottleUs(rc);
}

static q15_t controlCommandThrottleQ15(uint16_t throttleUs)
{
    int32_t value = (int32_t)throttleUs - 1000;

    if (value <= 0) {
        return 0;
    }
    if (value >= 1000) {
        return (q15_t)(Q15_ONE - 1);
    }
    return (q15_t)(value * Q15_ONE / 1000);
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

static void controlBindInclination(void)
{
    const pidProfile_t *profile =
        &pidProfiles[controlActivePidProfileIndex()];

    if (!paramBind("max_angle_inclination_rll", &s_maxAngleInclination[0])) {
        s_maxAngleInclination[0] = (uint16_t)profile->max_angle_inclination[0];
    }
    if (!paramBind("max_angle_inclination_pit", &s_maxAngleInclination[1])) {
        s_maxAngleInclination[1] = (uint16_t)profile->max_angle_inclination[1];
    }
    s_inclinationBound = true;
}

static void controlBindMiscParams(void)
{
    (void)paramBind("fw_turn_assist_pitch_gain", &s_turnPitchGain);
    (void)paramBind("fw_turn_assist_yaw_gain", &s_turnYawGain);
    (void)paramBind("fw_yaw_iterm_freeze_bank_angle",
                    &s_fwYawItermFreezeBankAngle);
    (void)paramBind("fw_min_throttle_down_pitch", &s_fwMinThrottleDownPitch);
    if (fwThrottleCruiseThrUs != NULL) {
        s_navFwCruiseThr = fwThrottleCruiseThrUs();
    } else {
        (void)paramBind("nav_fw_cruise_thr", &s_navFwCruiseThr);
    }
}

static void controlBindFwRateConfig(void)
{
    (void)paramBind("fw_iterm_lock_time_max_ms",
                    &s_fwRateConfig.itermLockTimeMaxMs);
    (void)paramBind("fw_iterm_lock_rate_threshold",
                    &s_fwRateConfig.itermLockRateLimit);
    (void)paramBind("fw_iterm_lock_engage_threshold",
                    &s_fwRateConfig.itermLockEngageThreshold);
    (void)paramBind("pid_iterm_limit_percent",
                    &s_fwRateConfig.itermLimitPercent);
}

/*
 * Limits and the fw_* level settings live in the parameter table, so a CLI or
 * MSP write must reach a running loop without a reboot or a profile switch.
 * paramChangeCount() is the documented cache-invalidation signal.
 */
static void controlRefreshCachedConfig(void)
{
    uint32_t change = paramChangeCount();

    if (s_cachedConfigValid && change == s_paramChangeCount) {
        return;
    }
    s_paramChangeCount = change;
    s_cachedConfigValid = true;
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
    if (!s_inclinationBound) {
        controlBindInclination();
    }
    return s_maxAngleInclination[axis];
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
    s_throttleUs = RC_CHANNEL_MIN_US;
    s_navSetpointValid = false;
    s_navSetpointAgeUs = 0U;
    controlBindInclination();
    controlBindFwRateConfig();
    controlBindMiscParams();
    controlRefreshCachedConfig();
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

uint16_t controlGetThrottleUs(void)
{
    return s_throttleUs;
}

int16_t controlGetFixedWingReferenceAirspeed(void)
{
    return pidProfiles[controlActivePidProfileIndex()]
        .fixedWingReferenceAirspeed;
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

/* Q16.16 PID output -> signed +-500 mixer units, truncated toward zero. */
static q15_t controlMixerUnitsFromQ16(q16_t value)
{
    if (value > PID_MIXER_FULL_AUTHORITY_Q16) {
        value = PID_MIXER_FULL_AUTHORITY_Q16;
    } else if (value < -PID_MIXER_FULL_AUTHORITY_Q16) {
        value = -PID_MIXER_FULL_AUTHORITY_Q16;
    }
    return (q15_t)(value / Q16_ONE);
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
    int16_t rollCommand;
    int16_t pitchCommand;
} controlAngleCommand_t;

static FC_HOT_CODE void controlRunAttitudeLoop(const attitudeSnapshot_t *attitude,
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
    q16_t yawRateSp = command->desiredYawRate;
    q16_t rollMaxRate;
    q16_t pitchMaxRate;
    q16_t rollOut;
    q16_t pitchOut;
    q16_t yawOut;
    q16_t rollPff = 0;
    q16_t pitchPff = 0;
    q16_t yawPff = 0;
    bool piff = controllerType == PID_TYPE_PIFF;
    bool yawItermFreeze;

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

    /*
     * iNav flight/pid.c:1250: FLIGHT_MODE(TURN_ASSISTANT) && (ANGLE_MODE ||
     * HORIZON_MODE).  Applied between pidLevel() and the rate controller,
     * exactly where the official pidController() does it.
     */
    if (IS_RC_MODE_ACTIVE(BOXTURNASSIST) &&
        (IS_RC_MODE_ACTIVE(BOXANGLE) || IS_RC_MODE_ACTIVE(BOXHORIZON))) {
        controlApplyTurnAssist(attitude, command->rollCommand,
                               command->pitchCommand, &rollRateSp,
                               &pitchRateSp, &yawRateSp);
    }

    if (piff) {
        tpaConfig.tpaRate = rateProfile->throttle.dynPID;
        tpaConfig.tpaBreakpoint = rateProfile->throttle.pa_breakpoint;
        tpaConfig.throttleIdle = getThrottleIdleValue();
        tpaConfig.armed = rcOutputIsArmed();
        tpaConfig.autoTune = IS_RC_MODE_ACTIVE(BOXAUTOTUNE);
        tpaFactor = pidFixedWingTPAFactor(&tpaConfig, throttleUs);

        pidFixedWingGainsUpdate(&rollGains, &s_rollTerms,
                                PID_MIXER_FULL_AUTHORITY_Q16, tpaFactor);
        pidFixedWingGainsUpdate(&pitchGains, &s_pitchTerms,
                                PID_MIXER_FULL_AUTHORITY_Q16, tpaFactor);
        pidFixedWingGainsUpdate(&yawGains, &s_yawTerms,
                                PID_MIXER_FULL_AUTHORITY_Q16, tpaFactor);

        baseConfig = s_fwRateConfig;
        rollConfig = baseConfig;
        pitchConfig = baseConfig;
        yawConfig = baseConfig;
        rollConfig.maxRate =
            (q16_t)((int32_t)rateProfile->stabilized.rates[0] * 10 * Q16_ONE);
        pitchConfig.maxRate =
            (q16_t)((int32_t)rateProfile->stabilized.rates[1] * 10 * Q16_ONE);
        yawConfig.maxRate =
            (q16_t)((int32_t)rateProfile->stabilized.rates[2] * 10 * Q16_ONE);

        /*
         * iNav flight/pid.c:1098-1112 checkItermFreezingActive(): on PIFF the
         * yaw I-term stops accumulating while |bank| exceeds
         * fw_yaw_iterm_freeze_bank_angle, with AUTO TUNE and TURN ASSISTANT
         * keeping it live.  iNav evaluates it before the rate controller
         * (pid.c:1270-1272).
         */
        yawItermFreeze =
            s_fwYawItermFreezeBankAngle != 0 &&
            (measuredRoll < 0 ? -measuredRoll : measuredRoll) >
                (q16_t)((int64_t)s_fwYawItermFreezeBankAngle * Q16_ONE) &&
            !IS_RC_MODE_ACTIVE(BOXAUTOTUNE) &&
            !IS_RC_MODE_ACTIVE(BOXTURNASSIST);
        pidStateSetItermFreezeActive(&s_yawState, yawItermFreeze);

        rollOut = pidApplyFixedWingRateControllerEx(
            &s_rollState, &rollGains, rollRateSp, rollRate, dtUs, nowMs,
            &rollConfig, &rollPff);
        pitchOut = pidApplyFixedWingRateControllerEx(
            &s_pitchState, &pitchGains, pitchRateSp, pitchRate, dtUs, nowMs,
            &pitchConfig, &pitchPff);
        yawOut = pidApplyFixedWingRateControllerEx(
            &s_yawState, &yawGains, yawRateSp, yawRate, dtUs, nowMs,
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
                PID_YAW, yawRateSp, yawRate,
                pidItermToMixerUnits(yawPff, s_yawState.limit));
        }
#endif
    } else {
        rollOut = pidUpdate(&s_rollState, &s_rollTerms, rollRateSp - rollRate,
                            rollRate, dtUs);
        pitchOut = pidUpdate(&s_pitchState, &s_pitchTerms,
                             pitchRateSp - pitchRate, pitchRate, dtUs);
        yawOut = pidUpdate(&s_yawState, &s_yawTerms, yawRateSp - yawRate,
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
    s_pidDebug.yaw.rateSp = yawRateSp;
    s_pidDebug.yaw.rateMeasured = yawRate;
    s_pidDebug.yaw.output = yawOut;
    s_pidDebug.yaw.integ = s_yawState.integ;
    s_pidDebug.valid = true;

    ctl->axis[0] = controlMixerUnitsFromQ16(rollOut);
    ctl->axis[1] = controlMixerUnitsFromQ16(pitchOut);
    ctl->axis[2] = controlMixerUnitsFromQ16(yawOut);
    ctl->rollDeg = command->desiredRoll;
    ctl->pitchDeg = command->desiredPitch;
    ctl->yawRateDps = yawRateSp;
    ctl->axesValid = true;
    ctl->valid = true;
}

/*
 * iNav ratDivide(): a Q30 numerator over a plain integer denominator with the
 * same half-away-from-zero rounding F1's q16Div/q30Div use.
 */
static int64_t controlDivideRound(int64_t numerator, int64_t denominator)
{
    int64_t q;
    int64_t r;

    if (denominator == 0) {
        return 0;
    }
    if (numerator >= 0) {
        q = numerator / denominator;
        r = numerator % denominator;
        return (r * 2 >= denominator) ? q + 1 : q;
    }
    q = numerator / denominator;
    r = -numerator % denominator;
    return (r * 2 >= denominator) ? q - 1 : q;
}

/*
 * sin/cos of a Q16.16 radian angle in Q1.30 for the turn assistant.
 *
 * radSinCosQ30() folds angles above pi/4 by an integer RAD_PI/2, which costs
 * up to one Q16.16 LSB of the argument; the tangent built from that pair is
 * ~1.5e-5 relative off (84 LSB of dps at a 45 deg bank).  Evaluating the same
 * F1 primitive at the half angle and applying sin(2h) = 2 sin h cos h,
 * cos(2h) = cos^2 h - sin^2 h keeps the F1 call inside [0, pi/4] for every
 * angle this loop sees (|roll| <= 80 deg inside the tilt gate, |pitch| <= 90,
 * |bank| <= 60).  The odd Q16.16 last bit is folded back with
 * sin(a+r) = sin a + r cos a, cos(a+r) = cos a - r sin a, r = 2^-16 rad.
 */
static void controlTurnSinCos(rad_t angle, int32_t *sinQ30, int32_t *cosQ30)
{
    int32_t half = angle / 2;
    int32_t remainder = angle - 2 * half;
    int32_t sinHalf;
    int32_t cosHalf;
    int64_t s;
    int64_t c;

    radSinCosQ30(half, &sinHalf, &cosHalf);
    s = ((int64_t)sinHalf * cosHalf * 2 + (Q30_ONE / 2)) >> 30;
    c = ((int64_t)cosHalf * cosHalf - (int64_t)sinHalf * sinHalf +
         (Q30_ONE / 2)) >> 30;

    if (remainder != 0) {
        int64_t dSin =
            ((int64_t)c * CONTROL_TURN_SIN_LSB_Q30 + (Q30_ONE / 2)) >> 30;
        int64_t dCos =
            ((int64_t)s * CONTROL_TURN_SIN_LSB_Q30 + (Q30_ONE / 2)) >> 30;

        if (remainder > 0) {
            s += dSin;
            c -= dCos;
        } else {
            s -= dSin;
            c += dCos;
        }
    }
    *sinQ30 = (int32_t)s;
    *cosQ30 = (int32_t)c;
}

static q16_t controlClampTurnRate(q16_t target, uint8_t axis)
{
    q16_t limit = (q16_t)((int32_t)controlRateProfileActive()
                              ->stabilized.rates[axis] *
                          10 * Q16_ONE);

    if (target > limit) {
        return limit;
    }
    if (target < -limit) {
        return -limit;
    }
    return target;
}

/*
 * iNav pidTurnAssistant() (flight/pid.c:1011-1066), airplane branch, in the
 * fixed +-500 mixer domain.  targetRates starts as the earth-frame z rate
 * (the only component the coordinated-turn equation produces), is rotated
 * earth->body with imuTransformVectorEarthToBody()'s quaternion, and adds the
 * roll offset plus the pitch/yaw offsets scaled by the two turn-assist gains.
 *
 * Only the measured-earth-vector z component exists, so the quaternion
 * transform R(q)^T (0,0,rz) reduces to the third row of the body->earth
 * matrix: (-sin pitch, sin roll cos pitch, cos roll cos pitch).  The roll and
 * pitch Euler angles of the same snapshot reproduce iNav's orientation
 * quaternion exactly (flight/imu.c:244-251), and the y-negation in
 * imuTransformVectorEarthToBody() is a no-op on a z-only vector.
 */
static void controlApplyTurnAssist(const attitudeSnapshot_t *attitude,
                                   int16_t rollCommand,
                                   int16_t pitchCommand,
                                   q16_t *rollRateTarget,
                                   q16_t *pitchRateTarget,
                                   q16_t *yawRateTarget)
{
    const pidProfile_t *profile =
        &pidProfiles[controlActivePidProfileIndex()];
    rad_t rollRad = cdegToRad(attitude->rollCentideg);
    rad_t pitchRad = cdegToRad(attitude->pitchCentideg);
    rad_t bankRad;
    rad_t pitchTargetRad;
    int32_t sinRoll;
    int32_t cosRoll;
    int32_t sinPitch;
    int32_t cosPitch;
    int32_t sinBank;
    int32_t cosBank;
    int32_t sinPitchTarget;
    int32_t cosPitchTarget;
    int32_t cosTilt;
    int32_t airspeed;
    int64_t tanQ30;
    int64_t rateQ30;
    int64_t rollOffset;
    int64_t pitchOffset;
    int64_t yawOffset;

    if (!STATE(AIRPLANE)) {
        return;
    }

    controlTurnSinCos(rollRad, &sinRoll, &cosRoll);
    controlTurnSinCos(pitchRad, &sinPitch, &cosPitch);
    /* calculateCosTiltAngle(): 1 - 2 q1^2 - 2 q2^2 = cos(roll) cos(pitch). */
    cosTilt = (int32_t)(((int64_t)cosRoll * cosPitch + (Q30_ONE / 2)) >> 30);
    if (cosTilt < CONTROL_TURN_MIN_COS_TILT_Q30) {
        return;
    }

    airspeed = profile->fixedWingReferenceAirspeed;
    if (airspeed < CONTROL_TURN_MIN_AIRSPEED_CMSS) {
        airspeed = CONTROL_TURN_MIN_AIRSPEED_CMSS;
    } else if (airspeed > CONTROL_TURN_MAX_AIRSPEED_CMSS) {
        airspeed = CONTROL_TURN_MAX_AIRSPEED_CMSS;
    }

    bankRad = cdegToRad(pidRcCommandToAngle(rollCommand,
                                            controlInclination(0)) * 10);
    if (bankRad > CONTROL_TURN_MAX_BANK_RAD) {
        bankRad = CONTROL_TURN_MAX_BANK_RAD;
    } else if (bankRad < -CONTROL_TURN_MAX_BANK_RAD) {
        bankRad = -CONTROL_TURN_MAX_BANK_RAD;
    }
    controlTurnSinCos(bankRad, &sinBank, &cosBank);
    tanQ30 = controlDivideRound(-(int64_t)sinBank << 30, cosBank);

    /*
     * coordinatedTurnRateEarthFrame =
     *     GRAVITY_CMSS * tan(-bankAngleTarget) / airspeed
     *     * cos(|pitchAngleTarget|)
     */
    rateQ30 = controlDivideRound(CONTROL_TURN_GRAVITY_MILLI * tanQ30,
                                 (int64_t)1000 * airspeed);
    pitchTargetRad = cdegToRad(pidRcCommandToAngle(pitchCommand,
                                                   controlInclination(1)) * 10);
    controlTurnSinCos(pitchTargetRad, &sinPitchTarget, &cosPitchTarget);
    (void)sinPitchTarget;
    rateQ30 = controlDivideRound(rateQ30 * cosPitchTarget, Q30_ONE);

    rollOffset = controlDivideRound(-(int64_t)sinPitch * rateQ30, Q30_ONE);
    pitchOffset = controlDivideRound(
        (int64_t)(((int64_t)sinRoll * cosPitch + (Q30_ONE / 2)) >> 30) *
            rateQ30,
        Q30_ONE);
    yawOffset = controlDivideRound(
        (int64_t)(((int64_t)cosRoll * cosPitch + (Q30_ONE / 2)) >> 30) *
            rateQ30,
        Q30_ONE);

    rollOffset = controlDivideRound(rollOffset * RAD_TO_DEG_Q16, Q30_ONE);
    pitchOffset = controlDivideRound(pitchOffset * RAD_TO_DEG_Q16, Q30_ONE);
    yawOffset = controlDivideRound(yawOffset * RAD_TO_DEG_Q16, Q30_ONE);

    *rollRateTarget = controlClampTurnRate(
        (q16_t)((int64_t)*rollRateTarget + rollOffset), 0);
    *pitchRateTarget = controlClampTurnRate(
        (q16_t)((int64_t)*pitchRateTarget +
                q16Mul((q16_t)pitchOffset, s_turnPitchGain)),
        1);
    *yawRateTarget = controlClampTurnRate(
        (q16_t)((int64_t)*yawRateTarget +
                q16Mul((q16_t)yawOffset, s_turnYawGain)),
        2);
}

static void controlBuildStabSetpoint(const failsafeRcCommand_t *cmd,
                                     const attitudeSnapshot_t *attitude,
                                     uint32_t dtUs,
                                     controlSetpoint_t *ctl)
{
    const controlRateConfig_t *rateProfile = controlRateProfileActive();
    controlAngleCommand_t command;
    int16_t rollCmd;
    int16_t pitchCmd;
    int16_t yawCmd;
    int32_t trim;

    controlClearSetpoint(ctl);

    if (cmd == NULL) {
        return;
    }
    ctl->axis[3] = controlCommandThrottleQ15(cmd->throttleUs);

    if (attitude == NULL || !attitude->valid) {
        controlResetState();
        return;
    }

    rollCmd = cmd->roll;
    pitchCmd = cmd->pitch;
    yawCmd = cmd->yaw;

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

    command.desiredYawRate =
        (q16_t)pidRcCommandToAngle(yawCmd,
                                   (int16_t)(s_yawRateLimit / Q16_ONE)) *
        Q16_ONE;

    trim = levelTrimGetDecidegrees();
    command.desiredPitch =
        (q16_t)pidLevelComputeTarget(pitchCmd,
                                     controlQ16DegToDecideg(s_pitchLimit),
                                     true, trim) *
        Q16_ONE / 10;

    /*
     * iNav flight/pid.c:604-612: automatic pitch down while the pilot holds
     * throttle below cruise.  The iNav gate is (axis == FD_PITCH) &&
     * STATE(AIRPLANE) && FLIGHT_MODE(ANGLE_MODE) &&
     * !navigationIsControllingThrottle().  OUTPUT_MODE_STAB is this tree's
     * manual-throttle stabilized path, so navigation never owns the throttle
     * here; HORIZON-only is excluded because iNav tests FLIGHT_MODE(ANGLE_MODE)
     * alone.  The addition is nose-down positive, exactly like iNav's
     * angleTarget (setpoint.h: pitchDeg is iNav nose-down +).
     */
    if (STATE(AIRPLANE) && IS_RC_MODE_ACTIVE(BOXANGLE)) {
        int16_t cruiseThr = fwThrottleCruiseThrUs != NULL
                                ? (int16_t)fwThrottleCruiseThrUs()
                                : (int16_t)s_navFwCruiseThr;
        int16_t pitchDown = pidLevelThrottlePitchDown(
            (int16_t)cmd->throttleUs, cruiseThr,
            (int16_t)s_fwMinThrottleDownPitch);

        command.desiredPitch = (q16_t)(
            (int64_t)command.desiredPitch + (int64_t)pitchDown * Q16_ONE / 10);
    }

    command.rawRollRateDps =
        pidRcCommandToRate(rollCmd, rateProfile->stabilized.rates[0]);
    command.rawPitchRateDps =
        pidRcCommandToRate(pitchCmd, rateProfile->stabilized.rates[1]);
    command.horizonMagnitude =
        IS_RC_MODE_ACTIVE(BOXHORIZON)
            ? pidHorizonRateMagnitude(rollCmd, pitchCmd, s_fwDLevel)
            : 0;
    command.rollCommand = rollCmd;
    command.pitchCommand = pitchCmd;

    controlRunAttitudeLoop(attitude, dtUs, cmd->throttleUs, &command, ctl);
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
    command.rollCommand = 0;
    command.pitchCommand = 0;

    controlRunAttitudeLoop(attitude, dtUs, controlThrottleUs(rc), &command,
                           ctl);
}

static void controlRunMode(const rcChannels_t *rc,
                           const attitudeSnapshot_t *attitude,
                           uint32_t dtUs,
                           const failsafeRcCommand_t *cmd,
                           bool navFresh)
{
    controlSetpoint_t ctl;

    if (s_mode == OUTPUT_MODE_MANUAL) {
        rcOutputBuildManualSetpointFromCommand(cmd, &ctl);
        rcOutputProcess(rc, &ctl, OUTPUT_MODE_MANUAL, dtUs);
    } else if (s_mode == OUTPUT_MODE_STAB) {
        controlBuildStabSetpoint(cmd, attitude, dtUs, &ctl);
        if (!ctl.valid) {
            controlClearSetpoint(&ctl);
            rcOutputBuildManualSetpointFromCommand(cmd, &ctl);
            rcOutputProcess(rc, &ctl, OUTPUT_MODE_MANUAL, dtUs);
        } else {
            rcOutputProcess(rc, &ctl, OUTPUT_MODE_STAB, dtUs);
        }
    } else if (s_mode == OUTPUT_MODE_NAV) {
        if (!navFresh) {
            s_mode = OUTPUT_MODE_MANUAL;
            controlResetState();
            rcOutputBuildManualSetpointFromCommand(cmd, &ctl);
            rcOutputProcess(rc, &ctl, OUTPUT_MODE_MANUAL, dtUs);
        } else {
            controlBuildNavSetpoint(rc, attitude, dtUs, &ctl);
            rcOutputProcess(rc, &ctl, OUTPUT_MODE_NAV, dtUs);
        }
    } else {
        s_mode = OUTPUT_MODE_MANUAL;
        controlResetState();
        rcOutputBuildManualSetpointFromCommand(cmd, &ctl);
        rcOutputProcess(rc, &ctl, OUTPUT_MODE_MANUAL, dtUs);
    }
}

FC_HOT_CODE void controlProcess(const rcChannels_t *rc,
                    const attitudeSnapshot_t *attitude,
                    uint32_t dtUs)
{
    failsafeRcCommand_t cmd;
    bool armedBefore;
    bool navFresh;

    if (!s_initialized) {
        return;
    }

    controlRefreshCachedConfig();
    levelTrimUpdate(dtUs);

    s_navSetpointAgeUs = controlNavAgeAdd(dtUs);
    navFresh = controlNavSetpointFresh();

    s_commandDtUs = dtUs;
    controlComputeRcCommand(rc, s_mode, &cmd);
    if (failsafeShouldApplyControlInput()) {
        failsafeApplyControlInput(&cmd);
    } else {
        failsafeUpdateRcCommandValues(&cmd);
    }
    s_throttleUs = cmd.throttleUs;

    armedBefore = rcOutputIsArmed();
    if (armedBefore != s_armedSeen) {
        controlResetState();
        s_armedSeen = armedBefore;
    }
    if (s_mode != OUTPUT_MODE_STAB && s_mode != OUTPUT_MODE_NAV) {
        controlResetState();
    }

    if (failsafeShouldApplyControlInput()) {
        controlSetpoint_t ctl;

        if (failsafeBypassNavigation()) {
            controlResetState();
            rcOutputBuildManualSetpointFromCommand(&cmd, &ctl);
            rcOutputProcess(rc, &ctl, OUTPUT_MODE_MANUAL, dtUs);
        } else if (failsafeRequiresAngleMode()) {
            if (s_mode == OUTPUT_MODE_NAV && navFresh) {
                controlBuildNavSetpoint(rc, attitude, dtUs, &ctl);
                rcOutputProcess(rc, &ctl, OUTPUT_MODE_NAV, dtUs);
            } else {
                controlBuildStabSetpoint(&cmd, attitude, dtUs, &ctl);
                if (!ctl.valid) {
                    rcOutputBuildManualSetpointFromCommand(&cmd, &ctl);
                }
                rcOutputProcess(rc, &ctl, OUTPUT_MODE_STAB, dtUs);
            }
        } else {
            rcOutputBuildManualSetpointFromCommand(&cmd, &ctl);
            rcOutputProcess(rc, &ctl, OUTPUT_MODE_MANUAL, dtUs);
        }
    } else {
        controlRunMode(rc, attitude, dtUs, &cmd, navFresh);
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

    /* The five fields below are parameter-bound in controlInit(). */
    /*
     * C3: the rate PID runs in iNav's +-500 mixer domain on every axis, so the
     * angle/rate limits above stay only as the angle and rate targets; they no
     * longer bound the PID state.
     */
    pidStateSetLimit(&s_rollState, PID_MIXER_FULL_AUTHORITY_Q16);
    pidStateSetLimit(&s_pitchState, PID_MIXER_FULL_AUTHORITY_Q16);
    pidStateSetLimit(&s_yawState, PID_MIXER_FULL_AUTHORITY_Q16);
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
    /* pgActivateProfile() rewrites the limit parameters, so the inclination
     * cache is stale even though this is a profile change, not a CLI write. */
    controlRefreshCachedConfig();
}
