/*
 * O3 - output layer.
 *
 * Sanitise the RC frame, run the single ARM/rearm state machine, then either
 * pass the mapped channels through (bridge targets) or build a manual
 * setpoint and mix it (FC target). Failsafe replaces every output with the
 * configured centre pulse and forces the throttle channel to its zero pulse.
 *
 * This is the only module that writes PWM.
 *
 * Contract: docs/fc/components/o3-output-layer.md sections 3, 4 and 5.
 */
#include "rc_output.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "attitude/attitude.h"
#include "config/feature_map.h"
#include "config/param.h"
#include "config/pin_plan.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "control/servo_filter.h"
#include "fc/input_table.h"
#include "fc/legacy_config.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "hal_pwm.h"
#include "protocol/sbus/sbus_output.h"
#include "pwm/output_slot.h"
#include "pwm/pwm_output.h"
#include "sensors/sensor_bus.h"
#include "target_config.h"

/* Host fixtures without the SBUS output module keep the PWM-only behaviour. */
extern void sbusOutputSetChannel(uint8_t channel, uint16_t pulseUs)
    __attribute__((weak));
extern void sbusOutputSetFailsafe(bool failsafe) __attribute__((weak));

/* N5 links its arming-health gate only in builds that include navigation. */
extern bool navigationIsBlockingArming(void) __attribute__((weak));

extern bool attitudeGetSnapshot(attitudeSnapshot_t *out)
    __attribute__((weak));
extern bool calibIsAnyCalibrating(void) __attribute__((weak));
extern bool calibGyroCalibrationComplete(void) __attribute__((weak));
extern bool calibAccelCalibrationComplete(void) __attribute__((weak));
extern bool calibMagCalibrationComplete(void) __attribute__((weak));
extern bool baroIsCalibrationComplete(void) __attribute__((weak));
extern bool sensorBusBaroDetected(void) __attribute__((weak));
extern bool mspSensorIsCalibrated(void) __attribute__((weak));
extern uint32_t mspSensorGetFrameCount(void) __attribute__((weak));
extern uint32_t schedulerGetSystemLoadPercent(void) __attribute__((weak));
extern int consoleMode(void) __attribute__((weak));
extern const sensorHealth_t *sensorBusHealth(void) __attribute__((weak));
extern bool sensorBusHardwareHealthy(void) __attribute__((weak));

#define RC_OUTPUT_MIN_VALID_US  800u
#define RC_OUTPUT_MAX_VALID_US  2200u
#define RC_OUTPUT_STICK_HALF_US 500u

/*
 * Host link-guard targets (test_logic_conditions, link_guard_probe) compile
 * this file without control.c.  Declaring the conversion weak keeps those
 * binaries linkable; the firmware and every behaviour test resolve the real
 * controlComputeRcCommand(), which owns the sticks-to-command conversion.
 */
extern void controlComputeRcCommand(const rcChannels_t *rc,
                                   outputMode_t mode,
                                   failsafeRcCommand_t *out)
    __attribute__((weak));

static int16_t rcOutputStickToCommand(const rcChannels_t *rc, uint8_t index)
{
    int32_t delta;

    if (rc == NULL || index >= rc->count) {
        return 0;
    }

    delta = (int32_t)rc->channel[index].data - (int32_t)RC_CHANNEL_CENTER_US;
    if (delta < -(int32_t)RC_OUTPUT_STICK_HALF_US) {
        delta = -(int32_t)RC_OUTPUT_STICK_HALF_US;
    } else if (delta > (int32_t)RC_OUTPUT_STICK_HALF_US) {
        delta = (int32_t)RC_OUTPUT_STICK_HALF_US;
    }
    return (int16_t)delta;
}

/*
 * Weak-seam fallback, reachable only when control.c is not linked.  It builds
 * the same iNav rcCommand (linear expo/rates, single yaw negation) so the one
 * public builder below stays the only place that fills a manual setpoint.
 */
static void rcOutputBuildManualCommandFallback(const rcChannels_t *rc,
                                               failsafeRcCommand_t *cmd)
{
    uint16_t throttleUs = RC_CHANNEL_CENTER_US;

    cmd->roll = rcOutputStickToCommand(rc, RC_CHANNEL_ROLL);
    cmd->pitch = rcOutputStickToCommand(rc, RC_CHANNEL_PITCH);
    cmd->yaw = (int16_t)-rcOutputStickToCommand(rc, RC_CHANNEL_YAW);
    if (rc != NULL && rc->count > RC_CHANNEL_THROTTLE) {
        throttleUs = rc->channel[RC_CHANNEL_THROTTLE].data;
        if (throttleUs < RC_CHANNEL_MIN_US) {
            throttleUs = RC_CHANNEL_MIN_US;
        } else if (throttleUs > RC_CHANNEL_MAX_US) {
            throttleUs = RC_CHANNEL_MAX_US;
        }
    }
    cmd->throttleUs = throttleUs;
}

void rcOutputBuildManualSetpointFromCommand(const failsafeRcCommand_t *cmd,
                                            controlSetpoint_t *out)
{
    int32_t throttle;

    if (out == NULL) {
        return;
    }

    out->axis[0] = 0;
    out->axis[1] = 0;
    out->axis[2] = 0;
    out->axis[3] = 0;
    out->rollDeg = 0;
    out->pitchDeg = 0;
    out->yawRateDps = 0;
    out->axesValid = false;
    out->valid = false;

    if (cmd == NULL) {
        return;
    }

    /* axis[0..2] are the command domain unchanged; controlComputeRcCommand()
     * already applied iNav's yaw negation (fc_core.c:392). */
    out->axis[0] = cmd->roll;
    out->axis[1] = cmd->pitch;
    out->axis[2] = cmd->yaw;
    throttle = (int32_t)cmd->throttleUs - 1000;
    if (throttle < 0) {
        throttle = 0;
    } else if (throttle > 1000) {
        throttle = 1000;
    }
    out->axis[3] = (q15_t)((throttle * 32767) / 1000);
    out->axesValid = true;
    out->valid = true;
}

uint16_t rcOutputThrottleIdleUs(void)
{
    return getThrottleIdleValue();
}

#if defined(TARGET_PWM_CHANNELS)

#include "platform.h"

#if defined(TARGET_MANUAL_MIXER) && TARGET_MANUAL_MIXER
#define RC_OUTPUT_MIXER 1
#else
#define RC_OUTPUT_MIXER 0
#endif

#define RC_OUTPUT_AXIS_CHANNELS 4
#define RC_OUTPUT_LARGER(a, b) ((a) > (b) ? (a) : (b))
#define RC_OUTPUT_MAX_OUTPUTS                                                 \
    RC_OUTPUT_LARGER(RC_OUTPUT_LARGER(TARGET_PWM_CHANNELS,                    \
                                      HAL_PWM_MAX_CHANNELS),                  \
                     MAX_SUPPORTED_SERVOS)

#define RC_OUTPUT_DYNAMIC_POOL 0

_Static_assert(PIN_RESOURCE_MAX_OUTPUTS == HAL_PWM_MAX_CHANNELS,
               "pin-resource capacity must match the PWM HAL");
_Static_assert(TARGET_PWM_CHANNEL_MAP_COUNT <= RC_OUTPUT_MAX_OUTPUTS,
               "channel map exceeds the output array");

/* Host fixtures that link rc_output without config/port_config.c still get the
 * build-time pin list instead of a link failure. */
extern void pinResourceCaptureUsage(pinResourceUsage_t *usage)
    __attribute__((weak));
extern uint8_t pinResourcePwmPins(const pinResourceUsage_t *usage,
                                  int8_t *pins, uint8_t maxPins)
    __attribute__((weak));
extern int8_t pinPlanPwmSlotPin(uint8_t slot) __attribute__((weak));
extern const pinPlan_t *pinPlanGet(void) __attribute__((weak));
extern void mixerSetUsableOutputs(uint8_t channels) __attribute__((weak));
extern uint8_t mixerGetRequiredServoOutputs(void) __attribute__((weak));

static uint8_t rcOutputBuildPins(int8_t *pins, uint8_t maxPins)
{
    uint8_t count = outputSlotCount();

    if (count > maxPins) {
        count = maxPins;
    }
    for (uint8_t i = 0; i < count; i++) {
        pins[i] = outputSlotPin(i);
    }
    return count;
}

#if !RC_OUTPUT_MIXER
/*
 * Output slot -> app-visible channel.  The receiver input map and rxrange are
 * already applied once when rx.c publishes the channels, so this table must
 * stay the TARGET's positional map; applying rxInputConfig.channelMap here
 * again would remap twice and defeat the "skip the ARM channel" layout.
 */
static const uint8_t s_outputSlots[RC_OUTPUT_MAX_OUTPUTS] =
    TARGET_PWM_CHANNEL_MAP;
#endif

static uint8_t s_outputCount;
/* Physical slots that carry servo pulses, in slot order.  A TARGET may put a
 * motor slot before, between or after the servo slots, so the mixer output k
 * belongs to s_servoSlots[k], not to slot k. */
static uint8_t s_servoSlots[RC_OUTPUT_MAX_OUTPUTS];
static uint8_t s_servoSlotCount;
static bool s_poolOwned;

/* iNav filterServos(): one shared biquad coefficient set, per-servo state. */
static servoFilterCoeffs_t s_servoFilterCoeffs;
static servoFilterState_t s_servoFilterState[RC_OUTPUT_MAX_OUTPUTS];
static bool s_servoFilterConfigured;
static uint16_t s_servoFilterCutoff;

static bool s_initialized;
static bool s_armed;
static uint32_t s_armSwitchMs;
static bool s_armPrevious;
static bool s_wasEverArmed;
static uint32_t s_armingDisableFlags;
static bool s_prearmWasReset;
static uint32_t s_prearmActivationMs;
static uint32_t s_emergencyArmingTimeoutMs;
static int8_t s_emergencyArmingCounter;
static bool s_emergencyArmingToggle;

static uint16_t rcOutputClampUs(uint16_t pulseUs)
{
    uint16_t minUs;
    uint16_t maxUs;

    pwmOutputGetRange(&minUs, &maxUs);
    if (pulseUs < minUs) {
        return minUs;
    }
    if (pulseUs > maxUs) {
        return maxUs;
    }
    return pulseUs;
}

static bool rcOutputMatchesBuildPool(const int8_t *pins, uint8_t count)
{
    int8_t buildPins[HAL_PWM_MAX_CHANNELS];
    uint8_t buildCount = rcOutputBuildPins(buildPins, HAL_PWM_MAX_CHANNELS);

    if (count != buildCount) {
        return false;
    }
    return memcmp(pins, buildPins, count) == 0;
}

static bool rcOutputPlanActive(const pinPlan_t **planOut)
{
    const pinPlan_t *plan = NULL;

    if (pinPlanGet != NULL) {
        plan = pinPlanGet();
    }
    if (plan == NULL || !plan->valid || pinPlanPwmSlotPin == NULL) {
        return false;
    }
    if (planOut != NULL) {
        *planOut = plan;
    }
    return true;
}

static bool rcOutputPlanSlotUsable(uint8_t slot)
{
    const pinPlan_t *plan;

    if (rcOutputPlanActive(&plan)) {
        return pinPlanPwmSlotPin(slot) >= 0;
    }
    return true;
}

static uint8_t rcOutputPlanSlotCount(void)
{
    uint8_t count = outputSlotCount();

    if (count > HAL_PWM_MAX_CHANNELS) {
        count = HAL_PWM_MAX_CHANNELS;
    }
    if (count > RC_OUTPUT_MAX_OUTPUTS) {
        count = RC_OUTPUT_MAX_OUTPUTS;
    }
#if !RC_OUTPUT_MIXER
    if (count > TARGET_PWM_CHANNEL_MAP_COUNT) {
        count = TARGET_PWM_CHANNEL_MAP_COUNT;
    }
#endif
    return count;
}

static void rcOutputBuildServoMap(void)
{
    uint8_t count = 0;

    for (uint8_t slot = 0;
         slot < s_outputCount && count < RC_OUTPUT_MAX_OUTPUTS; ++slot) {
        if (outputSlotDomain(slot) != OUTPUT_DOMAIN_MOTOR &&
            rcOutputPlanSlotUsable(slot)) {
            s_servoSlots[count++] = slot;
        }
    }
    s_servoSlotCount = count;
}

static bool rcOutputApplyPool(void)
{
    pinResourceUsage_t usage;
    int8_t pins[HAL_PWM_MAX_CHANNELS];
    uint8_t count = 0;

    if (rcOutputPlanActive(NULL)) {
        count = rcOutputPlanSlotCount();
        if (count == 0) {
            return false;
        }
        if (!pwmOutputInit()) {
            return false;
        }
        s_outputCount = count;
        s_poolOwned = false;
        rcOutputBuildServoMap();
        return true;
    }

    if (pinResourceCaptureUsage == NULL || pinResourcePwmPins == NULL) {
        count = rcOutputBuildPins(pins, HAL_PWM_MAX_CHANNELS);
    } else {
        pinResourceCaptureUsage(&usage);
        count = pinResourcePwmPins(&usage, pins, HAL_PWM_MAX_CHANNELS);
    }
    if (count == 0 || count > TARGET_PWM_CHANNEL_MAP_COUNT ||
        count > HAL_PWM_MAX_CHANNELS) {
        return false;
    }

    if (rcOutputMatchesBuildPool(pins, count)) {
        if (s_poolOwned) {
            pwmOutputDeinit();
            if (!pwmOutputInit()) {
                return false;
            }
        }
    }
#if RC_OUTPUT_DYNAMIC_POOL
    else {
        uint16_t minUs = 0;
        uint16_t maxUs = 0;
        hal_pwm_output_t outputs[HAL_PWM_MAX_CHANNELS];
        hal_pwm_config_t config;

        for (uint8_t i = 0; i < count; i++) {
            outputs[i].pin = pins[i];
            outputs[i].frequencyHz = pwmOutputResolveFrequency(i);
        }

        pwmOutputGetRange(&minUs, &maxUs);
        config.channels = count;
        config.minPulseUs = minUs;
        config.maxPulseUs = maxUs;
        config.outputs = outputs;
        if (!halPwmInit(&config)) {
            return false;
        }
    }
#else
    else {
        /* A build without reclaimable pins can only use its declared list. */
        return false;
    }
#endif

    s_outputCount = count;
    s_poolOwned = !rcOutputMatchesBuildPool(pins, count);
    rcOutputBuildServoMap();
    return true;
}

static void rcOutputWriteChannel(uint8_t channel, uint16_t pulseUs)
{
    if (channel >= s_outputCount) {
        return;
    }
    if (channel < TARGET_PWM_CHANNELS) {
        pwmOutputSetChannelUs(channel, pulseUs);
    }
#if RC_OUTPUT_DYNAMIC_POOL
    else {
        halPwmSetPulseUs(channel, pulseUs);
    }
#endif
}

static void rcOutputSbusSetChannel(uint8_t channel, uint16_t pulseUs)
{
    if (sbusOutputSetChannel != NULL) {
        sbusOutputSetChannel(channel, pulseUs);
    }
}

static void rcOutputSbusSetFailsafe(bool failsafe)
{
    if (sbusOutputSetFailsafe != NULL) {
        sbusOutputSetFailsafe(failsafe);
    }
}

#if !RC_OUTPUT_MIXER
static int rcOutputIndexForChannel(uint8_t channel)
{
    for (uint8_t i = 0; i < s_outputCount; i++) {
        if (s_outputSlots[i] == channel) {
            return (int)i;
        }
    }
    return -1;
}
#endif

static int rcOutputThrottleSlot(void)
{
#if RC_OUTPUT_MIXER
    return rcOutputThrottleIndex();
#else
    return rcOutputIndexForChannel(TARGET_THROTTLE_CHANNEL);
#endif
}

/*
 * Index of the throttle servo in pulses[] (the mixer's logical servo list), or
 * -1.  Under the mixer build rcOutputThrottleSlot() already is that logical
 * index; the positional (bridge) build returns a physical output slot, which is
 * matched back to its servo-list position through s_servoSlots[].
 */
static int rcOutputThrottleServoIndex(void)
{
    int slot = rcOutputThrottleSlot();

    if (slot < 0) {
        return -1;
    }
#if RC_OUTPUT_MIXER
    if (slot >= (int)s_servoSlotCount) {
        return -1;
    }
    return slot;
#else
    for (uint8_t k = 0; k < s_servoSlotCount; k++) {
        if (s_servoSlots[k] == (uint8_t)slot) {
            return (int)k;
        }
    }
    return -1;
#endif
}

static int32_t rcOutputParamOr(const char *name, int32_t fallback)
{
    int32_t value;

    if (!paramGet(name, &value)) {
        return fallback;
    }
    return value;
}

/*
 * iNav reads the PG structs directly in the control path; this tree's params
 * are string-keyed, and findIndex() is a linear scan (config/param.c:706-714).
 * Cache the hot values and refresh only when the parameter store changes, the
 * same gate controlRefreshCachedConfig() uses (control/control.c:357-366).
 */
static uint32_t s_cfgChangeCount;
static int32_t s_cfgServoLpfHz;
static int32_t s_cfgMinCommand;
static int32_t s_cfgFixedWingAutoArm;
static int32_t s_cfgDisarmAlways;
static int32_t s_cfgSwitchDisarmDelayMs;

static void rcOutputRefreshConfig(void)
{
    uint32_t change = paramChangeCount();

    if (change == s_cfgChangeCount) {
        return;
    }
    s_cfgChangeCount = change;
    s_cfgServoLpfHz = rcOutputParamOr("servo_lpf_hz", 0);
    s_cfgMinCommand = rcOutputParamOr("min_command", 0);
    s_cfgFixedWingAutoArm = rcOutputParamOr("fixed_wing_auto_arm", 0);
    s_cfgDisarmAlways = rcOutputParamOr("disarm_always", 1);
    s_cfgSwitchDisarmDelayMs = rcOutputParamOr("switch_disarm_delay", 250);
}

static void rcOutputUpdateServoFilter(uint32_t dtUs)
{
    int32_t cutoff = 0;
    uint16_t cutoffHz;

    /* iNav flight/servos.c:122,229-234 initialises the servo low-pass filter
     * once with the nominal looptime; it is not rebuilt when the tick jitters. */
    cutoff = s_cfgServoLpfHz;
    if (cutoff < 0) {
        cutoff = 0;
    } else if (cutoff > 400) {
        cutoff = 400;
    }
    cutoffHz = (uint16_t)cutoff;

    if (!s_servoFilterConfigured ||
        s_servoFilterCoeffs.cutoffHz != cutoffHz ||
        s_servoFilterCoeffs.dtUs != dtUs) {
        servoFilterCoeffsInit(&s_servoFilterCoeffs, cutoffHz, dtUs);
        if (!s_servoFilterConfigured || s_servoFilterCutoff != cutoffHz) {
            for (uint8_t k = 0; k < RC_OUTPUT_MAX_OUTPUTS; k++) {
                s_servoFilterState[k].initialized = false;
            }
            s_servoFilterCutoff = cutoffHz;
        }
        s_servoFilterConfigured = true;
    }
}

static uint16_t rcOutputMotorZeroUs(void)
{
    return (uint16_t)s_cfgMinCommand;
}

static void rcOutputWriteDisarmedOutputs(void)
{
    for (uint8_t i = 0; i < s_outputCount; i++) {
        if (outputSlotDomain(i) == OUTPUT_DOMAIN_MOTOR) {
            rcOutputWriteChannel(i, rcOutputMotorZeroUs());
        } else {
            rcOutputWriteChannel(i, rcOutputClampUs(TARGET_PWM_SAFE_US));
        }
    }

    for (uint8_t k = 0; k < s_servoSlotCount; ++k) {
        uint16_t safeUs = rcOutputClampUs(TARGET_PWM_SAFE_US);

        rcOutputSbusSetChannel(k, safeUs);
    }
    rcOutputSbusSetFailsafe(true);

    s_armed = false;
    s_armPrevious = false;
}

bool rcOutputInit(void)
{
    s_initialized = false;
    s_armed = false;
    s_wasEverArmed = false;
    s_prearmWasReset = false;
    s_prearmActivationMs = 0U;
    s_emergencyArmingTimeoutMs = 0U;
    s_emergencyArmingCounter = 0;
    s_emergencyArmingToggle = false;
    /* A switch already high at boot is not an arming edge. */
    s_armPrevious = true;
    s_outputCount = 0;
    s_poolOwned = false;
    s_servoFilterConfigured = false;
    s_servoFilterCutoff = 0;
    for (uint8_t k = 0; k < RC_OUTPUT_MAX_OUTPUTS; k++) {
        s_servoFilterState[k].initialized = false;
    }

    if (!pwmOutputInit()) {
        return false;
    }
    if (!rcOutputApplyPool()) {
        pwmOutputDeinit();
        return false;
    }

    if (mixerSetUsableOutputs != NULL) {
        mixerSetUsableOutputs(s_servoSlotCount);
    }
#if RC_OUTPUT_MIXER
    loadCustomServoMixer();
    mixerResetDisarmedMotors();
#endif

    s_initialized = true;
    rcOutputRefreshConfig();
    rcOutputWriteDisarmedOutputs();
    s_armPrevious = true;
    return true;
}

uint8_t rcOutputCount(void)
{
#if RC_OUTPUT_MIXER
    uint8_t servoWanted = mixerGetRequiredServoOutputs != NULL
                              ? mixerGetRequiredServoOutputs()
                              : mixerLoadTable();
    uint8_t wanted = motorMixerRuleCount() + servoWanted;

    /* The slot pool is the capacity (target pins); the number of driven
     * outputs is whatever the mixer profile defines, which may be fewer. */
    return wanted < s_outputCount ? wanted : s_outputCount;
#else
    return s_outputCount;
#endif
}

bool rcOutputReconfigurePwm(void)
{
    if (!s_initialized || s_armed) {
        return false;
    }
    rcOutputRefreshConfig();
    if (!rcOutputApplyPool()) {
        return false;
    }
    if (mixerSetUsableOutputs != NULL) {
        mixerSetUsableOutputs(s_servoSlotCount);
    }
    s_servoFilterConfigured = false;
    s_servoFilterCutoff = 0;
    for (uint8_t k = 0; k < RC_OUTPUT_MAX_OUTPUTS; k++) {
        s_servoFilterState[k].initialized = false;
    }
    for (uint8_t i = 0; i < s_outputCount; i++) {
        if (outputSlotDomain(i) == OUTPUT_DOMAIN_MOTOR) {
            rcOutputWriteChannel(i, rcOutputMotorZeroUs());
        } else {
            rcOutputWriteChannel(i, rcOutputClampUs(TARGET_PWM_SAFE_US));
        }
    }
    return true;
}

/*
 * iNav fc/fc_core.c:208-300 updateArmingStatus(): the ARM decision and the
 * reported reason are the same flag word, so the mask is the single owner.
 * The checks below are the subset this firmware can produce; their order in
 * the word follows iNav runtime_config.h:21-40.
 */
static int rcOutputSmallAngleState(void)
{
    attitudeSnapshot_t attitude;
    int32_t angleDeg = 25;
    int64_t cosQ30;
    int64_t cosLimit;

    if (attitudeGetSnapshot == NULL || !attitudeGetSnapshot(&attitude)) {
        return -1;
    }
    if (!attitude.valid) {
        DISABLE_STATE(SMALL_ANGLE);
        return 0;
    }

    (void)paramGet("small_angle", &angleDeg);
    cosQ30 = (1LL << 30)
             - 2 * ((((int64_t)attitude.q.x * attitude.q.x) >> 30))
             - 2 * ((((int64_t)attitude.q.y * attitude.q.y) >> 30));
    cosLimit = (int64_t)(cosf((float)angleDeg * 0.017453292519943295f) *
                         65536.0f);
    if (cosQ30 >= cosLimit) {
        ENABLE_STATE(SMALL_ANGLE);
        return 1;
    }
    DISABLE_STATE(SMALL_ANGLE);
    return 0;
}

static bool rcOutputPrearmBlocks(void)
{
    int32_t timeoutMs = 10000;
    uint32_t nowMs;

    if (!rcModesIsConditionPresent(BOXPREARM)) {
        return false;
    }

    (void)paramGet("prearm_timeout", &timeoutMs);
    nowMs = platformMillis();
    if (IS_RC_MODE_ACTIVE(BOXPREARM)) {
        if (s_prearmWasReset &&
            (timeoutMs == 0 ||
             (uint32_t)(nowMs - s_prearmActivationMs) < (uint32_t)timeoutMs)) {
            return false;
        }
        return true;
    }

    s_prearmWasReset = true;
    s_prearmActivationMs = nowMs;
    return true;
}

static bool rcOutputEmergencyArmingUpdate(bool armingSwitchIsOn)
{
    uint32_t nowMs = platformMillis();

    if (s_emergencyArmingTimeoutMs != 0U &&
        nowMs > s_emergencyArmingTimeoutMs) {
        s_emergencyArmingTimeoutMs += 1000U;
        if (s_emergencyArmingCounter > 0) {
            --s_emergencyArmingCounter;
        }
        if (s_emergencyArmingCounter == 0) {
            s_emergencyArmingTimeoutMs = 0U;
        }
    }

    if (armingSwitchIsOn) {
        if (s_emergencyArmingTimeoutMs == 0U && s_emergencyArmingToggle) {
            s_emergencyArmingTimeoutMs = nowMs + 10000U;
        }
        if (s_emergencyArmingToggle) {
            ++s_emergencyArmingCounter;
        }
        s_emergencyArmingToggle = false;
    } else {
        s_emergencyArmingToggle = true;
    }

    return s_emergencyArmingCounter >= 10;
}

static bool rcOutputEmergencyArmingCanOverride(void)
{
    return (s_armingDisableFlags & ARMING_DISABLED_ALL_FLAGS &
            ~(uint32_t)ARMING_DISABLED_EMERGENCY_OVERRIDE) == 0U;
}

static bool rcOutputPwmOutputsAvailable(void)
{
    uint8_t motorNeed;
    uint8_t servoNeed;
    uint8_t motorHave = 0;
    uint8_t servoHave = 0;

    if (pinPlanPwmSlotPin == NULL) {
        return true;
    }
    motorNeed = motorMixerRuleCount();
    servoNeed = mixerGetRequiredServoOutputs != NULL
                    ? mixerGetRequiredServoOutputs()
                    : mixerLoadTable();
    for (uint8_t slot = 0; slot < s_outputCount; ++slot) {
        if (pinPlanPwmSlotPin(slot) < 0) {
            continue;
        }
        if (outputSlotDomain(slot) == OUTPUT_DOMAIN_MOTOR) {
            ++motorHave;
        } else {
            ++servoHave;
        }
    }
    return motorHave >= motorNeed && servoHave >= servoNeed;
}

static uint32_t rcOutputComputeArmingDisableFlags(const rcChannels_t *rc,
                                                  bool throttleLow,
                                                  bool armActive)
{
    uint32_t flags = 0;
    const sensorHealth_t *health =
        sensorBusHealth != NULL ? sensorBusHealth() : NULL;

    if (IS_RC_MODE_ACTIVE(BOXFAILSAFE)) {
        flags |= ARMING_DISABLED_BOXFAILSAFE;
    }
    if (failsafeArmingDisabledBySystem()) {
        flags |= ARMING_DISABLED_FAILSAFE_SYSTEM;
    }
    if (failsafeArmingDisabledByRxLink()) {
        flags |= ARMING_DISABLED_RC_LINK;
    }
    if (s_cfgFixedWingAutoArm == 0 && !throttleLow) {
        flags |= ARMING_DISABLED_THROTTLE;
    }

    if (health != NULL && calibGyroCalibrationComplete != NULL &&
        !calibGyroCalibrationComplete()) {
        flags |= ARMING_DISABLED_SENSORS_CALIBRATING;
    }
    if (health != NULL && calibIsAnyCalibrating != NULL &&
        calibIsAnyCalibrating()) {
        flags |= ARMING_DISABLED_SENSORS_CALIBRATING;
    }
    if (baroIsCalibrationComplete != NULL &&
        (sensorBusBaroDetected == NULL || sensorBusBaroDetected()) &&
        !baroIsCalibrationComplete()) {
        flags |= ARMING_DISABLED_SENSORS_CALIBRATING;
    }
    if (mspSensorGetFrameCount != NULL &&
        mspSensorGetFrameCount() != 0U &&
        mspSensorIsCalibrated != NULL && !mspSensorIsCalibrated()) {
        flags |= ARMING_DISABLED_SENSORS_CALIBRATING;
    }
    if (health != NULL && health->imuPresent &&
        calibAccelCalibrationComplete != NULL &&
        !calibAccelCalibrationComplete()) {
        flags |= ARMING_DISABLED_ACCELEROMETER_NOT_CALIBRATED;
    }
    if (health != NULL && health->magPresent &&
        calibMagCalibrationComplete != NULL &&
        !calibMagCalibrationComplete()) {
        flags |= ARMING_DISABLED_COMPASS_NOT_CALIBRATED;
    }

    if (rcOutputSmallAngleState() == 0) {
        flags |= ARMING_DISABLED_NOT_LEVEL;
    }

    if (schedulerGetSystemLoadPercent != NULL &&
        schedulerGetSystemLoadPercent() >= 100U) {
        flags |= ARMING_DISABLED_SYSTEM_OVERLOADED;
    }
    if (health != NULL && sensorBusHardwareHealthy != NULL &&
        !sensorBusHardwareHealthy()) {
        flags |= ARMING_DISABLED_HARDWARE_FAILURE;
    }
    if (consoleMode != NULL && consoleMode() == 2) {
        flags |= ARMING_DISABLED_CLI;
    }
    if (IS_RC_MODE_ACTIVE(BOXSERVOAUTOTRIM)) {
        flags |= ARMING_DISABLED_SERVO_AUTOTRIM;
    }

    if (isNavLaunchEnabled() && rc != NULL) {
        int32_t roll = (int32_t)rc->channel[0].data - RC_CHANNEL_CENTER_US;
        int32_t pitch = (int32_t)rc->channel[1].data - RC_CHANNEL_CENTER_US;

        if (controlComputeRcCommand != NULL) {
            failsafeRcCommand_t command;

            controlComputeRcCommand(rc, OUTPUT_MODE_MANUAL, &command);
            roll = command.roll;
            pitch = command.pitch;
        }
        if (roll > 10 || roll < -10 || pitch > 10 || pitch < -10) {
            flags |= ARMING_DISABLED_ROLLPITCH_NOT_CENTERED;
        }
    }

    if (navigationIsBlockingArming != NULL && navigationIsBlockingArming()) {
        flags |= ARMING_DISABLED_NAVIGATION_UNSAFE;
    }
    if (!rcOutputPwmOutputsAvailable()) {
        flags |= ARMING_DISABLED_PWM_OUTPUT_ERROR;
    }
    if (rcOutputPrearmBlocks()) {
        flags |= ARMING_DISABLED_NO_PREARM;
    }
    if (STATE(LANDING_DETECTED) && armActive) {
        flags |= ARMING_DISABLED_LANDING_DETECTED;
    }
    if (flags != 0U && armActive) {
        flags |= ARMING_DISABLED_ARM_SWITCH;
    }
    return flags;
}

uint32_t rcOutputArmingDisableFlags(void)
{
    return s_armingDisableFlags;
}

void rcOutputProcess(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                     outputMode_t mode, uint32_t dtUs)
{
    uint16_t pulses[RC_OUTPUT_MAX_OUTPUTS];
    bool setpointValid;
    bool armActive;
    bool blocked;
    bool throttleLow;

    if (!s_initialized) {
        return;
    }
    rcOutputRefreshConfig();

    if (mode != OUTPUT_MODE_MANUAL && (ctl == NULL || !ctl->valid)) {
        mode = OUTPUT_MODE_MANUAL;
        ctl = NULL;
    }

    if (mode == OUTPUT_MODE_MANUAL) {
        setpointValid = ctl == NULL ? rc != NULL : ctl->valid;
    } else {
        setpointValid = ctl != NULL && ctl->valid;
    }

    /*
     * iNav fc/fc_core.c:200-204: updateArmingStatus() returns immediately
     * once ARMING_FLAG(ARMED) is set, so the disable checks only run while
     * disarmed.  While armed the reported mask stays empty; the throttle
     * stick is still sampled below because the disarm rule (fc_core.c:361-364,
     * rc_controls.c:213-240) needs throttleLow.
     */
    if (rc != NULL) {
        rcModesUpdateActivated(rc);
    }
    throttleLow = rcModesThrottleStickIsLow();
    armActive = IS_RC_MODE_ACTIVE(BOXARM);
    s_armingDisableFlags =
        s_armed ? 0u
                : rcOutputComputeArmingDisableFlags(rc, throttleLow, armActive);

    /*
     * No link-age gate and no safe-pulse policy: the RX core publishes the
     * retained last-good frame and the failsafe service supplies the held or
     * neutral command when it is controlling.  An absent frame here means
     * there is nothing to mix; keep the last outputs (iNav's disarmed/boot
     * output has already been written).
     */
    if (rc == NULL || !setpointValid) {
        return;
    }

    rcOutputSbusSetFailsafe(false);

    blocked = s_armingDisableFlags != 0u;

    /*
     * fc/fc_core.c:361-364 and rc_controls.c:213-240: the ARM box is
     * evaluated every loop (tryArm), the throttle must be low unless
     * fixed_wing_auto_arm is set, and the switch may only disarm after
     * switch_disarm_delay with a trusted receiver and no active failsafe.
     */
    {
        uint32_t nowMs = platformMillis();
        bool disarmAlways = s_cfgDisarmAlways != 0;
        int32_t disarmDelayMs = s_cfgSwitchDisarmDelayMs;
        bool emergency = false;

        if (!s_armed) {
            emergency = rcOutputEmergencyArmingUpdate(armActive) &&
                        rcOutputEmergencyArmingCanOverride();
        }

        if (armActive) {
            s_armSwitchMs = nowMs;
            if ((!blocked || emergency) && !s_armed) {
                s_armed = true;
                s_wasEverArmed = true;
            }
        } else if (!s_armed) {
            s_armSwitchMs = nowMs;
        } else if (!IS_RC_MODE_ACTIVE(BOXFAILSAFE) &&
                   failsafeIsReceivingRxData() && !failsafeIsActive()) {
            if ((uint32_t)(nowMs - s_armSwitchMs) >
                    (uint32_t)(disarmDelayMs < 0 ? 0 : disarmDelayMs) &&
                (disarmAlways || throttleLow)) {
                s_armed = false;
                s_prearmWasReset = false;
            }
        } else {
            s_armSwitchMs = nowMs;
        }
    }
    s_armPrevious = armActive;

#if RC_OUTPUT_MIXER
    {
        controlSetpoint_t manual;
        controlSetpoint_t gated;
        const controlSetpoint_t *mixCtl = ctl;

        if (mode == OUTPUT_MODE_MANUAL && mixCtl == NULL) {
            failsafeRcCommand_t cmd;

            if (controlComputeRcCommand != NULL) {
                controlComputeRcCommand(rc, OUTPUT_MODE_MANUAL, &cmd);
            } else {
                rcOutputBuildManualCommandFallback(rc, &cmd);
            }
            rcOutputBuildManualSetpointFromCommand(&cmd, &manual);
            /* rcChannels_t.valid is RX bookkeeping; the retained channels are
             * what the output layer mixes. */
            manual.valid = true;
            mixCtl = &manual;
        }

        if (s_armed) {
            mixerApply(rc, mixCtl, pulses, s_outputCount, dtUs);
        } else {
            const disarmedOutputPolicy_t *servoPolicy =
                disarmedOutputPolicy(DISARMED_OUTPUT_SERVO_SLOT);

            gated = *mixCtl;
            if (servoPolicy != NULL &&
                servoPolicy->action ==
                    DISARMED_OUTPUT_MIXER_THROTTLE_AXIS_ZERO) {
                gated.axis[3] = 0;
            }
            mixerApply(rc, &gated, pulses, s_outputCount, dtUs);
        }
    }
#else
    for (uint8_t i = 0; i < s_outputCount; i++) {
        pulses[i] = rc->channel[s_outputSlots[i] - 1].data;
    }
#endif

    if (!s_armed) {
        const disarmedOutputPolicy_t *throttlePolicy =
            disarmedOutputPolicy(DISARMED_OUTPUT_THROTTLE_MIXED_SERVO);
        int throttleIndex = rcOutputThrottleServoIndex();

        if (throttleIndex >= 0 && throttlePolicy != NULL &&
            throttlePolicy->action == DISARMED_OUTPUT_MIN_COMMAND) {
            pulses[throttleIndex] = mixerMinCommandUs();
        }
    }

    rcOutputUpdateServoFilter(dtUs);
    {
        uint16_t minUs;
        uint16_t maxUs;

        pwmOutputGetRange(&minUs, &maxUs);
        for (uint8_t k = 0; k < s_servoSlotCount; k++) {
            int32_t filteredUs =
                servoFilterApply(&s_servoFilterCoeffs, &s_servoFilterState[k],
                                 (int32_t)pulses[k], minUs, maxUs);
            uint16_t pulseUs = rcOutputClampUs((uint16_t)filteredUs);

            rcOutputWriteChannel(s_servoSlots[k], pulseUs);
            rcOutputSbusSetChannel(k, pulseUs);
        }
    }
}

bool rcOutputIsArmed(void)
{
    return s_armed;
}

bool rcOutputWasEverArmed(void)
{
    return s_wasEverArmed;
}

void rcOutputForceDisarm(void)
{
    s_armed = false;
    s_prearmWasReset = false;
    /* Keep a held ARM switch from re-arming on the next tick; a low->high
     * edge is still required. */
    s_armPrevious = true;
}

void rcOutputHilSetActive(bool active)
{
    (void)active;
    if (!s_initialized) {
        return;
    }
    /* A HIL session must never arm or leave an armed state behind, and a
     * resumed session needs a fresh low-to-high ARM edge. */
    s_armed = false;
    s_armPrevious = true;
}

#else

bool rcOutputInit(void) { return true; }
void rcOutputProcess(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                     outputMode_t mode, uint32_t dtUs)
{
    (void)rc;
    (void)ctl;
    (void)mode;
    (void)dtUs;
}
bool rcOutputIsArmed(void) { return false; }
bool rcOutputWasEverArmed(void) { return false; }
uint32_t rcOutputArmingDisableFlags(void) { return 0u; }
void rcOutputForceDisarm(void) {}
void rcOutputHilSetActive(bool active) { (void)active; }
uint8_t rcOutputCount(void) { return 0; }
bool rcOutputReconfigurePwm(void) { return false; }
#endif
