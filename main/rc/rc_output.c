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
#include "math/fixed.h"
#include "math/units.h"
#include "hal_pwm.h"
#include "protocol/sbus/sbus_output.h"
#include "pwm/output_model.h"
#include "pwm/output_slot.h"
#include "pwm/pwm_output.h"
#include "pwm/servo_protocol.h"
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
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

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
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
#define RC_OUTPUT_PWM_CHANNELS OUTPUT_CANDIDATE_MAX_ACTIVE
#else
#define RC_OUTPUT_PWM_CHANNELS TARGET_PWM_CHANNELS
#endif
#define RC_OUTPUT_MAX_OUTPUTS                                                 \
    RC_OUTPUT_LARGER(RC_OUTPUT_LARGER(RC_OUTPUT_PWM_CHANNELS,                 \
                                      HAL_PWM_MAX_CHANNELS),                  \
                     MAX_SUPPORTED_SERVOS)

#define RC_OUTPUT_DYNAMIC_POOL 0

_Static_assert(PIN_RESOURCE_MAX_OUTPUTS == HAL_PWM_MAX_CHANNELS,
               "pin-resource capacity must match the PWM HAL");
#if !TARGET_OUTPUT_MODEL_CANDIDATE_S
_Static_assert(TARGET_PWM_CHANNEL_MAP_COUNT <= RC_OUTPUT_MAX_OUTPUTS,
               "channel map exceeds the output array");
#endif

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

#if !TARGET_OUTPUT_MODEL_CANDIDATE_S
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
#endif

#if !RC_OUTPUT_MIXER && !TARGET_OUTPUT_MODEL_CANDIDATE_S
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
#if !TARGET_OUTPUT_MODEL_CANDIDATE_S
static uint8_t s_servoSlots[RC_OUTPUT_MAX_OUTPUTS];
#endif
static uint8_t s_servoSlotCount;
static bool s_poolOwned;

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
static uint8_t s_candidateServoHardware[OUTPUT_CANDIDATE_MAX_SERVO_TARGETS];
static uint8_t s_candidateMotorHardware[MAX_SUPPORTED_MOTORS];
static uint8_t s_candidateMotorCount;
static uint8_t s_candidateActiveCount;
#endif

/* iNav filterServos(): one shared biquad coefficient set, per-servo state. */
static servoFilterCoeffs_t s_servoFilterCoeffs;
static servoFilterState_t s_servoFilterState[RC_OUTPUT_MAX_OUTPUTS];
static bool s_servoFilterConfigured;
static uint16_t s_servoFilterCutoff;

static bool s_initialized;
static bool s_outputReady;
static bool s_armed;
static uint32_t s_armSwitchMs;
static bool s_armPrevious;
static bool s_wasEverArmed;
static uint32_t s_armingDisableFlags;
static bool s_prearmWasReset;
static uint32_t s_prearmActivationMs;
static uint32_t s_emergencyArmingTimeoutMs;
static uint8_t s_cfgServoProtocol = (uint8_t)SERVO_PROTOCOL_PWM;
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

#if !TARGET_OUTPUT_MODEL_CANDIDATE_S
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
#endif

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
static void rcOutputBuildCandidateMap(void)
{
    const outputCandidatePlan_t *plan = outputModelPlan();
    uint8_t motors = 0;
    uint8_t servos = 0;

    memset(s_candidateServoHardware, 0xFF, sizeof(s_candidateServoHardware));
    memset(s_candidateMotorHardware, 0xFF, sizeof(s_candidateMotorHardware));
    s_candidateActiveCount = 0;
    if (plan != NULL) {
        for (uint8_t i = 0; i < plan->activeCount; ++i) {
            const outputCandidateOutput_t *output = &plan->outputs[i];

            if (output->domain == OUTPUT_CANDIDATE_DOMAIN_MOTOR) {
                if (motors < MAX_SUPPORTED_MOTORS) {
                    s_candidateMotorHardware[motors] = output->hardwareChannel;
                }
                if (motors < UINT8_MAX) {
                    ++motors;
                }
            } else if (output->targetChannel <
                       OUTPUT_CANDIDATE_MAX_SERVO_TARGETS) {
                s_candidateServoHardware[output->targetChannel] =
                    output->hardwareChannel;
                if (servos < UINT8_MAX) {
                    ++servos;
                }
            }
        }
        s_candidateActiveCount = plan->activeCount;
    }
    s_candidateMotorCount =
        motors > MAX_SUPPORTED_MOTORS ? MAX_SUPPORTED_MOTORS : motors;
    s_servoSlotCount = servos;
    if (plan != NULL &&
        plan->servoProtocol == (uint8_t)SERVO_PROTOCOL_SBUS) {
        s_servoSlotCount = plan->servoRequested;
    }
}

static void rcOutputResetCandidateMap(void)
{
    memset(s_candidateServoHardware, 0xFF, sizeof(s_candidateServoHardware));
    memset(s_candidateMotorHardware, 0xFF, sizeof(s_candidateMotorHardware));
    s_candidateMotorCount = 0;
    s_candidateActiveCount = 0;
    s_servoSlotCount = 0;
}
#endif

static bool rcOutputApplyPool(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    const outputCandidatePlan_t *plan = outputModelPlan();

    if (plan == NULL || !plan->frequencyValid) {
        return false;
    }
    if (plan->error[0] != '\0' && fcLogPrintf != NULL) {
        fcLogPrintf("rc_output: candidate output model: %s\n",
                    outputModelLastError());
    }
    rcOutputBuildCandidateMap();
    s_outputCount = s_candidateActiveCount;
    s_poolOwned = false;
    return true;
#else
    pinResourceUsage_t usage;
    int8_t pins[HAL_PWM_MAX_CHANNELS];
    uint8_t count = 0;

    if (rcOutputPlanActive(NULL)) {
        count = rcOutputPlanSlotCount();
        if (count == 0) {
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
        /* Boot-time single HAL init happens in rcOutputInit(). */
    }
    else {
        /* A build without reclaimable pins can only use its declared list. */
        return false;
    }

    s_outputCount = count;
    s_poolOwned = !rcOutputMatchesBuildPool(pins, count);
    rcOutputBuildServoMap();
    return true;
#endif
}

static void rcOutputWriteChannel(uint8_t channel, uint16_t pulseUs)
{
    if (!s_outputReady || channel >= s_outputCount) {
        return;
    }
    if (channel < RC_OUTPUT_PWM_CHANNELS) {
        pwmOutputSetChannelUs(channel, pulseUs);
    }
#if RC_OUTPUT_DYNAMIC_POOL
    else {
        halPwmSetPulseUs(channel, pulseUs);
    }
#endif
}

static uint8_t rcOutputServoProtocol(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    const outputCandidatePlan_t *plan = outputModelPlan();

    if (plan != NULL) {
        return plan->servoProtocol;
    }
#endif
    return servoProtocolFromValue((int32_t)s_cfgServoProtocol);
}

bool rcOutputUsesSbus(void)
{
    return servoProtocolUsesSbus(rcOutputServoProtocol());
}

static void rcOutputSbusSetChannel(uint8_t channel, uint16_t pulseUs)
{
    if (!s_outputReady || !rcOutputUsesSbus()) {
        return;
    }
    if (sbusOutputSetChannel != NULL) {
        sbusOutputSetChannel(channel, pulseUs);
    }
}

static void rcOutputSbusSetFailsafe(bool failsafe)
{
    if (!s_outputReady || !rcOutputUsesSbus()) {
        return;
    }
    if (sbusOutputSetFailsafe != NULL) {
        sbusOutputSetFailsafe(failsafe);
    }
}

/*
 * iNav reads the PG structs directly in the control path; this tree's params
 * are string-keyed, and findIndex() is a linear scan (config/param.c:706-714).
 * Cache the hot values and refresh only when the parameter store changes, the
 * same gate controlRefreshCachedConfig() uses (control/control.c:357-366).
 */
static uint16_t s_cfgServoLpfHz = 0;
static uint8_t s_cfgFixedWingAutoArm = 0;
static uint8_t s_cfgDisarmAlways = 1;
static uint16_t s_cfgSwitchDisarmDelayMs = 250;
#if TARGET_SENSOR_SUPPORT
static uint8_t s_cfgSmallAngleDeg = 25;
#endif
static uint16_t s_cfgPrearmTimeoutMs = 10000;
#if TARGET_SENSOR_SUPPORT
static int64_t s_cfgSmallAngleCosLimitQ16;
static uint8_t s_cosLimitAngleDeg;
static bool s_cosLimitValid;
#endif

void rcOutputBindServoProtocol(void)
{
    (void)paramBind("servo_protocol", &s_cfgServoProtocol);
}

static void rcOutputBindConfig(void)
{
    (void)paramBind("servo_lpf_hz", &s_cfgServoLpfHz);
    (void)paramBind("fixed_wing_auto_arm", &s_cfgFixedWingAutoArm);
    (void)paramBind("disarm_always", &s_cfgDisarmAlways);
    (void)paramBind("switch_disarm_delay", &s_cfgSwitchDisarmDelayMs);
    rcOutputBindServoProtocol();
#if TARGET_SENSOR_SUPPORT
    (void)paramBind("small_angle", &s_cfgSmallAngleDeg);
#endif
    (void)paramBind("prearm_timeout", &s_cfgPrearmTimeoutMs);
}

/* Derived from the bound angle; not a parameter copy.  Recomputes only when
 * small_angle changes, keeping cosf out of the 100 Hz state check. */
#if TARGET_SENSOR_SUPPORT
static void rcOutputUpdateSmallAngleLimit(void)
{
    int32_t sinQ30;
    int32_t cosQ30;

    if (s_cosLimitValid && s_cosLimitAngleDeg == s_cfgSmallAngleDeg) {
        return;
    }
    radSinCosQ30(cdegToRad((int32_t)s_cfgSmallAngleDeg * 100), &sinQ30,
                 &cosQ30);
    s_cfgSmallAngleCosLimitQ16 = ((int64_t)cosQ30 * 65536) >> 30;
    s_cosLimitAngleDeg = s_cfgSmallAngleDeg;
    s_cosLimitValid = true;
}
#endif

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
    return mixerMotorZeroUs();
}

/*
 * Real disarmed pulses, matching iNav servos.c:440-475 with the project's
 * mixer deviation: the motor gets motorConfig()->mincommand while every servo
 * is a neutral mixerApply() pass (servoParams[].middle; stabilized-throttle
 * targets become mincommand on every TARGET, RC throttle keeps its value).
 */
static void rcOutputWriteDisarmedPulses(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    const outputCandidatePlan_t *plan = outputModelPlan();
#if RC_OUTPUT_MIXER
    uint16_t servoUs[MAX_SUPPORTED_SERVOS];

    for (uint8_t i = 0; i < s_candidateMotorCount; ++i) {
        rcOutputWriteChannel(s_candidateMotorHardware[i],
                             rcOutputMotorZeroUs());
    }
    mixerApply(NULL, NULL, servoUs, MAX_SUPPORTED_SERVOS, 0, false);
    if (plan != NULL) {
        if (plan->servoProtocol == (uint8_t)SERVO_PROTOCOL_SBUS) {
            for (uint8_t k = 0; k < plan->servoRequested; ++k) {
                uint8_t target = (uint8_t)(plan->servoMinTarget + k);

                if (target >= MAX_SUPPORTED_SERVOS) {
                    break;
                }
                rcOutputSbusSetChannel(k, rcOutputClampUs(servoUs[target]));
            }
        } else {
            for (uint8_t i = 0; i < plan->activeCount; ++i) {
                const outputCandidateOutput_t *output = &plan->outputs[i];
                uint8_t target = output->targetChannel;

                if (output->domain != OUTPUT_CANDIDATE_DOMAIN_SERVO ||
                    target >= OUTPUT_CANDIDATE_MAX_SERVO_TARGETS ||
                    s_candidateServoHardware[target] == 0xFFu) {
                    continue;
                }
                uint16_t pulseUs = rcOutputClampUs(servoUs[target]);

                rcOutputWriteChannel(s_candidateServoHardware[target],
                                     pulseUs);
                if (plan->servoProtocol ==
                    (uint8_t)SERVO_PROTOCOL_SBUS_PWM) {
                    rcOutputSbusSetChannel(
                        (uint8_t)(target - plan->servoMinTarget), pulseUs);
                }
            }
        }
    }
#else
    for (uint8_t i = 0; i < s_candidateMotorCount; ++i) {
        rcOutputWriteChannel(s_candidateMotorHardware[i],
                             rcOutputMotorZeroUs());
    }
    if (plan != NULL) {
        if (plan->servoProtocol == (uint8_t)SERVO_PROTOCOL_SBUS) {
            for (uint8_t k = 0; k < plan->servoRequested; ++k) {
                rcOutputSbusSetChannel(
                    k, rcOutputClampUs(RC_CHANNEL_CENTER_US));
            }
        } else {
            for (uint8_t target = 0;
                 target < OUTPUT_CANDIDATE_MAX_SERVO_TARGETS; ++target) {
                uint16_t pulseUs = rcOutputClampUs(RC_CHANNEL_CENTER_US);

                if (s_candidateServoHardware[target] == 0xFFu) {
                    continue;
                }
                rcOutputWriteChannel(s_candidateServoHardware[target],
                                     pulseUs);
                if (plan->servoProtocol ==
                    (uint8_t)SERVO_PROTOCOL_SBUS_PWM) {
                    rcOutputSbusSetChannel(
                        (uint8_t)(target - plan->servoMinTarget), pulseUs);
                }
            }
        }
    }
#endif
#else
#if RC_OUTPUT_MIXER
    uint16_t servoUs[MAX_SUPPORTED_SERVOS];
    uint8_t servoCount = s_servoSlotCount > MAX_SUPPORTED_SERVOS
                             ? MAX_SUPPORTED_SERVOS
                             : s_servoSlotCount;

    for (uint8_t i = 0; i < s_outputCount; i++) {
        if (outputSlotDomain(i) == OUTPUT_DOMAIN_MOTOR) {
            rcOutputWriteChannel(i, rcOutputMotorZeroUs());
        }
    }
    mixerApply(NULL, NULL, servoUs, servoCount, 0, false);
    for (uint8_t k = 0; k < servoCount; ++k) {
        uint16_t pulseUs = rcOutputClampUs(servoUs[k]);

        rcOutputWriteChannel(s_servoSlots[k], pulseUs);
        rcOutputSbusSetChannel(k, pulseUs);
    }
#else
    /* Without the mixer the servo fallback is the neutral centre pulse. */
    for (uint8_t i = 0; i < s_outputCount; i++) {
        if (outputSlotDomain(i) == OUTPUT_DOMAIN_MOTOR) {
            rcOutputWriteChannel(i, rcOutputMotorZeroUs());
        } else {
            rcOutputWriteChannel(i, rcOutputClampUs(RC_CHANNEL_CENTER_US));
        }
    }
    for (uint8_t k = 0; k < s_servoSlotCount; ++k) {
        rcOutputSbusSetChannel(k, rcOutputClampUs(RC_CHANNEL_CENTER_US));
    }
#endif
#endif
}

static void rcOutputWriteDisarmedOutputs(void)
{
    rcOutputWriteDisarmedPulses();
    rcOutputSbusSetFailsafe(true);

    s_armed = false;
    s_armPrevious = false;
}

bool rcOutputInit(void)
{
    s_initialized = false;
    s_outputReady = false;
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

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    {
        const outputCandidatePlan_t *plan = outputModelPlan();
        const char *reason = NULL;

        if (plan == NULL || !outputModelBootResolvedOk() ||
            !plan->frequencyValid || plan->motorMissing ||
            plan->unassignedServoCount > 0u ||
            plan->activeCount > OUTPUT_CANDIDATE_MAX_ACTIVE) {
            if (plan != NULL && plan->error[0] != '\0') {
                reason = plan->error;
            } else {
                reason = outputModelLastError();
            }
            if (reason == NULL || reason[0] == '\0') {
                reason = "invalid boot output plan";
            }
            if (fcLogPrintf != NULL) {
                fcLogPrintf("rc_output: output init failed: %s\n", reason);
            }
            rcOutputResetCandidateMap();
            s_outputCount = 0u;
            s_initialized = true;
            s_outputReady = false;
            return false;
        }
    }
#endif

    if (!pwmOutputInit()) {
        pwmOutputDeinit();
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
        rcOutputResetCandidateMap();
#endif
        s_outputCount = 0u;
        s_initialized = true;
        s_outputReady = false;
        return false;
    }
    if (!rcOutputApplyPool()) {
        pwmOutputDeinit();
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
        rcOutputResetCandidateMap();
#endif
        s_outputCount = 0u;
        s_initialized = true;
        s_outputReady = false;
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
    s_outputReady = true;
    rcOutputBindConfig();
    rcOutputWriteDisarmedOutputs();
    s_armPrevious = true;
    return true;
}

bool rcOutputStart(void)
{
    if (!s_initialized || !s_outputReady) {
        return false;
    }
    if (!pwmOutputStart()) {
        pwmOutputDeinit();
        s_outputReady = false;
        return false;
    }
    return true;
}

void rcOutputStop(void)
{
    pwmOutputDeinit();
    s_initialized = false;
    s_outputReady = false;
    s_armed = false;
}

uint8_t rcOutputCount(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    return s_outputCount;
#elif RC_OUTPUT_MIXER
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

bool rcOutputOutputsReady(void)
{
    return s_outputReady;
}

bool rcOutputReconfigurePwm(void)
{
    /* Runtime remapping/reinitialisation was removed: the boot plan is frozen
     * and mapping changes take effect only after a reboot. */
    return false;
}

/*
 * iNav fc/fc_core.c:208-300 updateArmingStatus(): the ARM decision and the
 * reported reason are the same flag word, so the mask is the single owner.
 * The checks below are the subset this firmware can produce; their order in
 * the word follows iNav runtime_config.h:21-40.
 */
#if TARGET_SENSOR_SUPPORT
static FC_HOT_CODE int rcOutputSmallAngleState(void)
{
    attitudeSnapshot_t attitude;
    int64_t cosQ30;

    if (attitudeGetSnapshot == NULL || !attitudeGetSnapshot(&attitude)) {
        return -1;
    }
    if (!attitude.valid) {
        DISABLE_STATE(SMALL_ANGLE);
        return 0;
    }

    cosQ30 = (1LL << 30)
             - 2 * ((((int64_t)attitude.q.x * attitude.q.x) >> 30))
             - 2 * ((((int64_t)attitude.q.y * attitude.q.y) >> 30));
    if (cosQ30 >= s_cfgSmallAngleCosLimitQ16) {
        ENABLE_STATE(SMALL_ANGLE);
        return 1;
    }
    DISABLE_STATE(SMALL_ANGLE);
    return 0;
}
#endif

static bool rcOutputPrearmBlocks(void)
{
    int32_t timeoutMs;
    uint32_t nowMs;

    if (!rcModesIsConditionPresent(BOXPREARM)) {
        return false;
    }

    timeoutMs = s_cfgPrearmTimeoutMs;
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
    if (!s_outputReady) {
        return false;
    }
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    {
        const outputCandidatePlan_t *plan = outputModelPlan();

        if (plan == NULL || !outputModelBootResolvedOk()) {
            return false;
        }
        return plan->frequencyValid && !plan->motorMissing &&
               plan->unassignedServoCount == 0u &&
               plan->activeCount <= OUTPUT_CANDIDATE_MAX_ACTIVE;
    }
#else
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
#endif
}

static uint32_t rcOutputComputeArmingDisableFlags(const rcChannels_t *rc,
                                                  bool throttleLow,
                                                  bool armActive)
{
    uint32_t flags = 0;
#if TARGET_SENSOR_SUPPORT
    const sensorHealth_t *health =
        sensorBusHealth != NULL ? sensorBusHealth() : NULL;
#endif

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

#if TARGET_SENSOR_SUPPORT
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
#endif

    if (schedulerGetSystemLoadPercent != NULL &&
        schedulerGetSystemLoadPercent() >= 100U) {
        flags |= ARMING_DISABLED_SYSTEM_OVERLOADED;
    }
#if TARGET_SENSOR_SUPPORT
    if (health != NULL && sensorBusHardwareHealthy != NULL &&
        !sensorBusHardwareHealthy()) {
        flags |= ARMING_DISABLED_HARDWARE_FAILURE;
    }
#endif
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

FC_HOT_CODE void rcOutputProcess(const rcChannels_t *rc, const controlSetpoint_t *ctl,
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
#if TARGET_SENSOR_SUPPORT
    rcOutputUpdateSmallAngleLimit();
#endif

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
        (s_armed && s_outputReady)
            ? 0u
            : rcOutputComputeArmingDisableFlags(rc, throttleLow, armActive);

    if (!s_outputReady) {
        /* Failed boot output init is non-fatal, but the output layer can
         * never arm or write pulses while it is not ready. */
        s_armed = false;
        s_armPrevious = armActive;
        DISABLE_STATE(SET_REVERSIBLE_MOTORS_FORWARD);
        return;
    }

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
                /* iNav fc/fc_core.c:573: the first mixer pass after arming
                 * starts forward even if the throttle is in the deadband. */
                ENABLE_STATE(SET_REVERSIBLE_MOTORS_FORWARD);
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
                DISABLE_STATE(SET_REVERSIBLE_MOTORS_FORWARD);
            }
        } else {
            s_armSwitchMs = nowMs;
        }
    }
    s_armPrevious = armActive;

#if RC_OUTPUT_MIXER
    {
        controlSetpoint_t manual;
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

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
        mixerApply(rc, mixCtl, pulses, MAX_SUPPORTED_SERVOS, dtUs, s_armed);
#else
        mixerApply(rc, mixCtl, pulses, s_outputCount, dtUs, s_armed);
#endif
    }
#else
    for (uint8_t i = 0; i < s_outputCount; i++) {
        pulses[i] = rc->channel[s_outputSlots[i] - 1].data;
    }
#endif

    rcOutputUpdateServoFilter(dtUs);
    {
        uint16_t minUs;
        uint16_t maxUs;

        pwmOutputGetRange(&minUs, &maxUs);
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
        const outputCandidatePlan_t *plan = outputModelPlan();
        uint8_t filterIndex = 0;

        if (plan != NULL) {
            if (plan->servoProtocol == (uint8_t)SERVO_PROTOCOL_SBUS) {
                for (uint8_t k = 0; k < plan->servoRequested; ++k) {
                    uint8_t target = (uint8_t)(plan->servoMinTarget + k);
                    int32_t filteredUs;

                    if (target >= MAX_SUPPORTED_SERVOS ||
                        k >= RC_OUTPUT_MAX_OUTPUTS) {
                        break;
                    }
                    filteredUs = servoFilterApply(
                        &s_servoFilterCoeffs, &s_servoFilterState[k],
                        (int32_t)pulses[target], minUs, maxUs);
                    rcOutputSbusSetChannel(
                        k, rcOutputClampUs((uint16_t)filteredUs));
                }
            } else {
                for (uint8_t i = 0; i < plan->activeCount; ++i) {
                    const outputCandidateOutput_t *output = &plan->outputs[i];
                    uint8_t target = output->targetChannel;
                    uint8_t hardwareChannel;
                    int32_t filteredUs;
                    uint16_t pulseUs;

                    if (output->domain != OUTPUT_CANDIDATE_DOMAIN_SERVO ||
                        target >= OUTPUT_CANDIDATE_MAX_SERVO_TARGETS ||
                        target >= MAX_SUPPORTED_SERVOS ||
                        filterIndex >= RC_OUTPUT_MAX_OUTPUTS) {
                        continue;
                    }
                    hardwareChannel = s_candidateServoHardware[target];
                    if (hardwareChannel == 0xFFu) {
                        continue;
                    }
                    filteredUs = servoFilterApply(
                        &s_servoFilterCoeffs, &s_servoFilterState[filterIndex],
                        (int32_t)pulses[target], minUs, maxUs);
                    pulseUs = rcOutputClampUs((uint16_t)filteredUs);

                    rcOutputWriteChannel(hardwareChannel, pulseUs);
                    if (plan->servoProtocol ==
                        (uint8_t)SERVO_PROTOCOL_SBUS_PWM) {
                        rcOutputSbusSetChannel(filterIndex, pulseUs);
                    }
                    ++filterIndex;
                }
            }
        }
#else
        for (uint8_t k = 0; k < s_servoSlotCount; k++) {
            int32_t filteredUs =
                servoFilterApply(&s_servoFilterCoeffs, &s_servoFilterState[k],
                                 (int32_t)pulses[k], minUs, maxUs);
            uint16_t pulseUs = rcOutputClampUs((uint16_t)filteredUs);

            rcOutputWriteChannel(s_servoSlots[k], pulseUs);
            rcOutputSbusSetChannel(k, pulseUs);
        }
#endif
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
    DISABLE_STATE(SET_REVERSIBLE_MOTORS_FORWARD);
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
    DISABLE_STATE(SET_REVERSIBLE_MOTORS_FORWARD);
}

#else

bool rcOutputInit(void) { return true; }
bool rcOutputStart(void) { return false; }
void rcOutputStop(void) {}
FC_HOT_CODE void rcOutputProcess(const rcChannels_t *rc, const controlSetpoint_t *ctl,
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
bool rcOutputOutputsReady(void) { return false; }
bool rcOutputReconfigurePwm(void) { return false; }
#endif
