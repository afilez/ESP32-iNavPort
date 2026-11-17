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

#include "config/feature_map.h"
#include "config/param.h"
#include "config/pin_plan.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "control/servo_filter.h"
#include "fc/input_table.h"
#include "fc/legacy_config.h"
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

/*
 * Geozone lives in nav/geozone.c, which the link-guard targets do not build;
 * the runtime feature gate keeps the feature-off build from consulting it.
 */
extern bool geozoneIsBlockingArming(void) __attribute__((weak));
extern bool feature(uint32_t mask) __attribute__((weak));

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

    delta = (int32_t)rc->us[index] - (int32_t)RC_CHANNEL_CENTER_US;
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

    cmd->roll = rcOutputStickToCommand(rc, 0);
    cmd->pitch = rcOutputStickToCommand(rc, 1);
    cmd->yaw = (int16_t)-rcOutputStickToCommand(rc, 3);
    if (rc != NULL && rc->count >= 3) {
        throttleUs = rc->us[2];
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
static bool s_armPrevious;
static bool s_wasEverArmed;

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

static void rcOutputUpdateServoFilter(uint32_t dtUs)
{
    int32_t cutoff = 0;
    uint16_t cutoffHz;

    if (!paramGet("servo_lpf_hz", &cutoff)) {
        cutoff = 0;
    }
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
    int32_t value = 0;

    (void)paramGet("min_command", &value);
    return (uint16_t)value;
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
    rcOutputWriteDisarmedOutputs();
    s_armPrevious = true;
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

void rcOutputProcess(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                     outputMode_t mode, uint32_t dtUs)
{
    uint16_t pulses[RC_OUTPUT_MAX_OUTPUTS];
    bool setpointValid;
    bool armActive;
    bool blocked;

    if (!s_initialized) {
        return;
    }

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

    rcModesUpdateActivated(rc);
    armActive = IS_RC_MODE_ACTIVE(BOXARM);
    blocked = IS_RC_MODE_ACTIVE(BOXFAILSAFE) ||
              failsafeArmingDisabledBySystem() ||
              failsafeArmingDisabledByRxLink() ||
              (navigationIsBlockingArming != NULL &&
               navigationIsBlockingArming()) ||
              (feature != NULL && feature(FEATURE_GEOZONE) &&
               geozoneIsBlockingArming != NULL &&
               geozoneIsBlockingArming());

    if (armActive && !s_armPrevious) {
        s_armed = !blocked;
        if (s_armed) {
            s_wasEverArmed = true;
        }
    } else if (!armActive) {
        s_armed = false;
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
        pulses[i] = rc->us[s_outputSlots[i] - 1];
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
void rcOutputForceDisarm(void) {}
void rcOutputHilSetActive(bool active) { (void)active; }
uint8_t rcOutputCount(void) { return 0; }
bool rcOutputReconfigurePwm(void) { return false; }
#endif
