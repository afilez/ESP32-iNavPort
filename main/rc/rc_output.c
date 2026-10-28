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

#include "config/port_config.h"
#include "control/mixer.h"
#include "fc/input_table.h"
#include "fc/rc_modes.h"
#include "hal_pwm.h"
#include "pwm/pwm_output.h"
#include "target_config.h"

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
#define RC_OUTPUT_MAX_OUTPUTS                                                 \
    ((TARGET_PWM_CHANNELS) > (HAL_PWM_MAX_CHANNELS)                           \
         ? (TARGET_PWM_CHANNELS)                                              \
         : (HAL_PWM_MAX_CHANNELS))

#if defined(CONFIG_TARGET_ESP32C6_4UART) && CONFIG_TARGET_ESP32C6_4UART
#define RC_OUTPUT_DYNAMIC_POOL 1
#else
#define RC_OUTPUT_DYNAMIC_POOL 0
#endif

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
extern void mixerSetUsableOutputs(uint8_t channels) __attribute__((weak));

static const int8_t s_buildPins[TARGET_PWM_CHANNELS] = TARGET_PWM_PINS;
#if !RC_OUTPUT_MIXER
static const uint8_t s_channelMap[RC_OUTPUT_MAX_OUTPUTS] =
    TARGET_PWM_CHANNEL_MAP;
#endif

static uint8_t s_outputCount;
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
    if (count != TARGET_PWM_CHANNELS) {
        return false;
    }
    return memcmp(pins, s_buildPins, TARGET_PWM_CHANNELS) == 0;
}

static bool rcOutputApplyPool(void)
{
    pinResourceUsage_t usage;
    int8_t pins[HAL_PWM_MAX_CHANNELS];
    uint8_t count;

    if (pinResourceCaptureUsage == NULL || pinResourcePwmPins == NULL) {
        count = TARGET_PWM_CHANNELS;
        memcpy(pins, s_buildPins, count);
    } else {
        pinResourceCaptureUsage(&usage);
        count = pinResourcePwmPins(&usage, pins, HAL_PWM_MAX_CHANNELS);
    }
    if (count == 0 || count > TARGET_PWM_CHANNEL_MAP_COUNT) {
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
        hal_pwm_config_t config;

        pwmOutputGetRange(&minUs, &maxUs);
        config.channels = count;
        config.frequencyHz = TARGET_PWM_FREQ_HZ;
        config.minPulseUs = minUs;
        config.maxPulseUs = maxUs;
        config.pins = pins;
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

#if !RC_OUTPUT_MIXER
static int rcOutputIndexForChannel(uint8_t channel)
{
    for (uint8_t i = 0; i < s_outputCount; i++) {
        if (s_channelMap[i] == channel) {
            return (int)i;
        }
    }
    return -1;
}
#endif

static int rcOutputThrottleIndex(void)
{
#if RC_OUTPUT_MIXER
    for (uint8_t i = 0; i < s_outputCount; i++) {
        if (mixerGetSource(i) == MIXER_SRC_THROTTLE) {
            return (int)i;
        }
    }
    return -1;
#else
    return rcOutputIndexForChannel(TARGET_THROTTLE_CHANNEL);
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
    failsafeRequest_t local;

    if (rc == NULL || !rc->valid) {
        return false;
    }

    local = failsafeEvaluate(rc, platformMillis(), true, 0u);
    if (local.rcLost) {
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
        if (s_channelMap[i] == 0 ||
            !rcOutputChannelValid(rc, s_channelMap[i])) {
            return false;
        }
    }
#endif
    return true;
}

static void rcOutputWriteFailsafe(void)
{
    int throttleIndex;

    for (uint8_t i = 0; i < s_outputCount; i++) {
        rcOutputWriteChannel(i, rcOutputClampUs(TARGET_PWM_FAILSAFE_US));
    }

    throttleIndex = rcOutputThrottleIndex();
    if (throttleIndex >= 0) {
        rcOutputWriteChannel((uint8_t)throttleIndex,
                             rcOutputClampUs(TARGET_THROTTLE_ZERO_US));
    }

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
    (void)rcModesInit();

    if (!pwmOutputInit()) {
        return false;
    }
    if (!rcOutputApplyPool()) {
        pwmOutputDeinit();
        return false;
    }

    if (mixerSetUsableOutputs != NULL) {
        mixerSetUsableOutputs(s_outputCount);
    }
#if RC_OUTPUT_MIXER
    mixerInit(NULL, s_outputCount);
#endif

    s_initialized = true;
    rcOutputWriteFailsafe();
    return true;
}

uint8_t rcOutputCount(void)
{
    return s_outputCount;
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
        mixerSetUsableOutputs(s_outputCount);
    }
    for (uint8_t i = 0; i < s_outputCount; i++) {
        rcOutputWriteChannel(i, rcOutputClampUs(TARGET_PWM_SAFE_US));
    }
    return true;
}

void rcOutputProcess(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                     outputMode_t mode)
{
    uint16_t pulses[RC_OUTPUT_MAX_OUTPUTS];
    bool setpointValid;

    if (!s_initialized) {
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

    if (!rcOutputLinkValid(rc) || !setpointValid) {
        if (!s_failsafe) {
            rcOutputWriteFailsafe();
        }
        return;
    }

#if !RC_OUTPUT_MIXER
    if (mode != OUTPUT_MODE_MANUAL || ctl != NULL) {
        if (!s_failsafe) {
            rcOutputWriteFailsafe();
        }
        return;
    }
#endif

    if (s_failsafe) {
        s_failsafe = false;
        s_armed = false;
        s_armPrevious = false;
        s_rearmRequired = true;
    }

    rcModesUpdateActivated(rc);
    if (IS_RC_MODE_ACTIVE(BOXKILLSWITCH)) {
        s_armed = false;
        s_rearmRequired = true;
        s_armPrevious = false;
    } else {
        bool armActive = IS_RC_MODE_ACTIVE(BOXARM);

        if (s_rearmRequired) {
            if (!armActive) {
                s_rearmRequired = false;
            }
            s_armed = false;
        } else if (armActive && !s_armPrevious) {
            s_armed = true;
        } else if (!armActive && s_armPrevious) {
            s_armed = false;
            s_rearmRequired = false;
        }
        s_armPrevious = armActive;
    }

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
            inputTableBuild(rc, mixCtl);
            mixerApply(mixCtl, pulses, s_outputCount);
        } else {
            gated = *mixCtl;
            gated.axis[3] = 0;
            inputTableBuild(rc, mixCtl);
            mixerApply(&gated, pulses, s_outputCount);
        }
    }
#else
    for (uint8_t i = 0; i < s_outputCount; i++) {
        pulses[i] = rc->us[s_channelMap[i] - 1];
    }
#endif

    if (!s_armed) {
        int throttleIndex = rcOutputThrottleIndex();
        if (throttleIndex >= 0) {
            pulses[throttleIndex] = TARGET_THROTTLE_ZERO_US;
        }
    }

    for (uint8_t i = 0; i < s_outputCount; i++) {
        rcOutputWriteChannel(i, rcOutputClampUs(pulses[i]));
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

#else

bool rcOutputInit(void) { return true; }
void rcOutputProcess(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                     outputMode_t mode)
{
    (void)rc;
    (void)ctl;
    (void)mode;
}
bool rcOutputIsArmed(void) { return false; }
bool rcOutputRearmRequired(void) { return false; }
uint8_t rcOutputCount(void) { return 0; }
bool rcOutputReconfigurePwm(void) { return false; }
void rcOutputSetFailsafeRequest(const failsafeRequest_t *request)
{
    (void)request;
}

#endif
