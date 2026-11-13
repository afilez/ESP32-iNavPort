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

#include "config/param.h"
#include "config/pin_plan.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "fc/input_table.h"
#include "fc/rc_modes.h"
#include "hal_pwm.h"
#include "protocol/sbus/sbus_output.h"
#include "pwm/output_slot.h"
#include "pwm/pwm_output.h"
#include "target_config.h"

/* Host fixtures without the SBUS output module keep the PWM-only behaviour. */
extern void sbusOutputSetChannel(uint8_t channel, uint16_t pulseUs)
    __attribute__((weak));
extern void sbusOutputSetFailsafe(bool failsafe) __attribute__((weak));

/* N5 links its arming-health gate only in builds that include navigation. */
extern bool navigationIsBlockingArming(void) __attribute__((weak));

#define RC_OUTPUT_MIN_VALID_US  800u
#define RC_OUTPUT_MAX_VALID_US  2200u
#define RC_OUTPUT_STICK_HALF_US 500u

static q15_t rcOutputStickToQ15(uint16_t us, uint16_t centre, uint16_t halfRange)
{
    int32_t delta = (int32_t)us - (int32_t)centre;
    int32_t value;

    if (delta < -(int32_t)halfRange) {
        delta = -(int32_t)halfRange;
    } else if (delta > (int32_t)halfRange) {
        delta = (int32_t)halfRange;
    }
    value = (delta * 32767) / (int32_t)halfRange;
    if (value < -32768) {
        value = -32768;
    } else if (value > 32767) {
        value = 32767;
    }
    return (q15_t)value;
}

void rcOutputBuildManualSetpoint(const rcChannels_t *rc, controlSetpoint_t *out)
{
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

    if (rc == NULL) {
        return;
    }

    if (rc->count >= 1) {
        out->axis[0] = rcOutputStickToQ15(rc->us[0], RC_CHANNEL_CENTER_US,
                                          RC_OUTPUT_STICK_HALF_US);
    }
    if (rc->count >= 2) {
        out->axis[1] = rcOutputStickToQ15(rc->us[1], RC_CHANNEL_CENTER_US,
                                          RC_OUTPUT_STICK_HALF_US);
    }
    if (rc->count >= 4) {
        out->axis[2] = rcOutputStickToQ15(rc->us[3], RC_CHANNEL_CENTER_US,
                                          RC_OUTPUT_STICK_HALF_US);
    }
    if (rc->count >= 3) {
        out->axis[3] = rcOutputStickToQ15(rc->us[2], RC_CHANNEL_MIN_US,
                                          (uint16_t)(RC_CHANNEL_MAX_US -
                                                     RC_CHANNEL_MIN_US));
    }

    out->axesValid = true;
    out->valid = rc->valid;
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

static bool s_initialized;
static bool s_armed;
static bool s_armPrevious;
static bool s_rearmRequired;
static bool s_failsafe;
static bool s_requestLatched;
static failsafeRequest_t s_request;

void rcOutputSetFailsafeRequest(const failsafeRequest_t *request)
{
    if (request == NULL) {
        s_requestLatched = false;
        return;
    }
    s_request = *request;
    s_requestLatched = true;
}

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

static bool rcOutputChannelValid(const rcChannels_t *rc, uint8_t channel)
{
    uint16_t us;

    if (channel < 1 || channel > rc->count) {
        return false;
    }
    us = rc->us[channel - 1];
    return us >= RC_OUTPUT_MIN_VALID_US && us <= RC_OUTPUT_MAX_VALID_US;
}

static bool rcOutputLinkValid(const rcChannels_t *rc)
{
    if (rc == NULL || !rc->valid) {
        return false;
    }

    if (s_requestLatched &&
        (s_request.rcLost || s_request.navFault)) {
        return false;
    }
    if (!rcOutputChannelValid(rc, TARGET_THROTTLE_CHANNEL)) {
        return false;
    }
#if RC_OUTPUT_MIXER
    for (uint8_t channel = 1; channel <= RC_OUTPUT_AXIS_CHANNELS; channel++) {
        if (!rcOutputChannelValid(rc, channel)) {
            return false;
        }
    }
#else
    for (uint8_t i = 0; i < s_outputCount; i++) {
        if (s_outputSlots[i] == 0 ||
            !rcOutputChannelValid(rc, s_outputSlots[i])) {
            return false;
        }
    }
#endif
    return true;
}

/*
 * A confirmed RTH or AUTO_LANDING failsafe replaces the RC link with
 * navigation.  The request stays rcLost, so the normal link gate would reject
 * the frame and write the failsafe pulses; iNav instead lets the navigation
 * FSM own the aircraft (flight/failsafe.c:460-495).  AUTO_LANDING activates
 * forced emergency landing (:471-473) and RTH activates forced RTH (:481-483),
 * so both own NAV.  Only a valid NAV setpoint unlocks this path.
 */
static bool rcOutputFailsafeNavigation(outputMode_t mode, bool setpointValid)
{
    return mode == OUTPUT_MODE_NAV && setpointValid && s_requestLatched &&
           s_request.rcLost &&
           (failsafeProcedureActive(FAILSAFE_PROCEDURE_RTH) ||
            failsafeProcedureActive(FAILSAFE_PROCEDURE_AUTO_LANDING));
}

static uint16_t rcOutputMotorZeroUs(void)
{
    int32_t value = 0;

    (void)paramGet("min_command", &value);
    return (uint16_t)value;
}

static void rcOutputWriteFailsafe(void)
{
    int throttleIndex;

    for (uint8_t i = 0; i < s_outputCount; i++) {
        if (outputSlotDomain(i) == OUTPUT_DOMAIN_MOTOR) {
            /* A motor slot never sees the servo failsafe centre pulse. */
            rcOutputWriteChannel(i, rcOutputMotorZeroUs());
        } else {
            rcOutputWriteChannel(i, rcOutputClampUs(TARGET_PWM_FAILSAFE_US));
        }
    }

    throttleIndex = rcOutputThrottleServoIndex();
    if (throttleIndex >= 0) {
        rcOutputWriteChannel(s_servoSlots[throttleIndex],
                             rcOutputClampUs(TARGET_THROTTLE_ZERO_US));
    }

    for (uint8_t k = 0; k < s_servoSlotCount; ++k) {
        uint16_t safeUs =
            throttleIndex >= 0 && k == (uint8_t)throttleIndex
                ? TARGET_THROTTLE_ZERO_US
                : TARGET_PWM_FAILSAFE_US;

        rcOutputSbusSetChannel(k, rcOutputClampUs(safeUs));
    }
    rcOutputSbusSetFailsafe(true);

    s_armed = false;
    s_armPrevious = false;
    s_failsafe = true;
    s_rearmRequired = true;
}

bool rcOutputInit(void)
{
    s_initialized = false;
    s_armed = false;
    s_failsafe = false;
    s_rearmRequired = false;
    s_requestLatched = false;
    s_armPrevious = false;
    s_outputCount = 0;
    s_poolOwned = false;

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
    rcOutputWriteFailsafe();
    return true;
}

uint8_t rcOutputCount(void)
{
#if RC_OUTPUT_MIXER
    uint8_t wanted = motorMixerRuleCount() + mixerLoadTable();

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
    if (!rcOutputApplyPool()) {
        return false;
    }
    if (mixerSetUsableOutputs != NULL) {
        mixerSetUsableOutputs(s_servoSlotCount);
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

void rcOutputProcess(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                     outputMode_t mode, uint32_t dtUs)
{
    uint16_t pulses[RC_OUTPUT_MAX_OUTPUTS];
    bool setpointValid;
    bool navFailsafe;
    bool armActive;

    if (!s_initialized) {
        return;
    }

    /*
     * iNav NONE is a do-nothing procedure (flight/failsafe.c:487-490).  This
     * output model has no held-RC replay path, so hold the last written pulses
     * and arm state instead of turning NONE into failsafe pulses or RTH.  The
     * unavoidable limit is documented in docs/fc/fix-list.md OPEN-034.
     */
    if (failsafeProcedureActive(FAILSAFE_PROCEDURE_NONE)) {
        return;
    }

    if (mode != OUTPUT_MODE_MANUAL && (ctl == NULL || !ctl->valid)) {
        mode = OUTPUT_MODE_MANUAL;
        ctl = NULL;
    }

    if (mode == OUTPUT_MODE_MANUAL) {
        setpointValid = ctl == NULL || ctl->valid;
    } else {
        setpointValid = ctl != NULL && ctl->valid;
    }

    navFailsafe = rcOutputFailsafeNavigation(mode, setpointValid);

    if ((!rcOutputLinkValid(rc) && !navFailsafe) || !setpointValid) {
        if (!s_failsafe) {
            rcOutputWriteFailsafe();
        }
        return;
    }

#if !RC_OUTPUT_MIXER
    if (!navFailsafe && (mode != OUTPUT_MODE_MANUAL || ctl != NULL)) {
        if (!s_failsafe) {
            rcOutputWriteFailsafe();
        }
        return;
    }
#endif

    if (s_failsafe) {
        if (!navFailsafe) {
            s_failsafe = false;
            s_armed = false;
            s_armPrevious = false;
            s_rearmRequired = true;
        } else {
            /*
             * RTH owns navigation: leave the arm state and the mixer outputs
             * alone instead of replaying the failsafe pulse state.
             */
            s_failsafe = false;
        }
    }
    rcOutputSbusSetFailsafe(false);

    rcModesUpdateActivated(rc);
    armActive = IS_RC_MODE_ACTIVE(BOXARM);
    if (s_rearmRequired) {
        if (!armActive) {
            s_rearmRequired = false;
        }
        s_armed = false;
    } else if (armActive && !s_armPrevious) {
        bool blocked = IS_RC_MODE_ACTIVE(BOXFAILSAFE) ||
                       (navigationIsBlockingArming != NULL &&
                        navigationIsBlockingArming());

        if (blocked) {
            s_rearmRequired = true;
            s_armed = false;
        } else {
            s_armed = true;
        }
    } else if (!armActive && s_armPrevious) {
        s_armed = false;
        s_rearmRequired = false;
    }
    s_armPrevious = armActive;

#if RC_OUTPUT_MIXER
    {
        controlSetpoint_t manual;
        controlSetpoint_t gated;
        const controlSetpoint_t *mixCtl = ctl;

        if (mode == OUTPUT_MODE_MANUAL && mixCtl == NULL) {
            rcOutputBuildManualSetpoint(rc, &manual);
            mixCtl = &manual;
        }

        if (s_armed) {
            mixerApply(rc, mixCtl, pulses, s_outputCount, dtUs);
        } else {
            gated = *mixCtl;
            gated.axis[3] = 0;
            mixerApply(rc, &gated, pulses, s_outputCount, dtUs);
        }
    }
#else
    for (uint8_t i = 0; i < s_outputCount; i++) {
        pulses[i] = rc->us[s_outputSlots[i] - 1];
    }
#endif

    if (!s_armed) {
        int throttleIndex = rcOutputThrottleServoIndex();

        if (throttleIndex >= 0) {
            pulses[throttleIndex] = TARGET_THROTTLE_ZERO_US;
        }
    }

    for (uint8_t k = 0; k < s_servoSlotCount; k++) {
        uint16_t pulseUs = rcOutputClampUs(pulses[k]);

        rcOutputWriteChannel(s_servoSlots[k], pulseUs);
        rcOutputSbusSetChannel(k, pulseUs);
    }
}

bool rcOutputIsArmed(void)
{
    return s_armed;
}

bool rcOutputRearmRequired(void)
{
    return s_rearmRequired;
}

void rcOutputForceDisarm(void)
{
    s_armed = false;
    s_armPrevious = false;
    s_rearmRequired = true;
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
    s_armPrevious = false;
    s_rearmRequired = true;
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
bool rcOutputRearmRequired(void) { return false; }
void rcOutputForceDisarm(void) {}
void rcOutputHilSetActive(bool active) { (void)active; }
uint8_t rcOutputCount(void) { return 0; }
bool rcOutputReconfigurePwm(void) { return false; }
void rcOutputSetFailsafeRequest(const failsafeRequest_t *request)
{
    (void)request;
}

#endif
