/*
 * O2 - iNav servo mixer.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/flight/servos.c:385-410, 206-220, 142-143 and
 * src/main/common/filter.c:183-194.
 *
 * Per frame:
 *   1. inputTableBuild(rc, ctl) rebuilds the shared input table.
 *   2. Every effective rule (up to the first rate == 0) adds
 *      inputLimited * rate / 100 into servo[targetChannel], where inputLimited
 *      is the rule's own speed-limited input.
 *   3. Each of the 16 slots is scaled once:
 *        v      = servo[i] * servoParams[i].rate / 100
 *        scaled = v * (max - middle) / 500    when v > 0
 *        scaled = v * (middle - min) / 500    when v <= 0
 *        out    = constrain(middle + scaled, min, max)
 *      The two divisors 500 are iNav's scaleMax/scaleMin denominators
 *      (servos.c:142-143); keeping the travel in the numerator reproduces the
 *      float form exactly in integer arithmetic, without the 1/100 truncation
 *      that a pre-divided scale factor would add.
 *
 * Contract: docs/fc/components/o2-mixer.md sections 3, 4 and 5.
 */
#include "control/mixer.h"

#include "platform.h"

#include <stddef.h>
#include <string.h>

#include "config/feature_map.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/param_defaults.h"
#include "config/pg.h"
#include "fc/input_table.h"
#include "fc/legacy_config.h"
#include "fc/logic_conditions.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "math/div64.h"
#include "pwm/output_slot.h"
#include "sensors/battery.h"

/* The logger is optional in the reduced host targets; keep the link valid. */
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));
/* Reduced host targets that do not link feature_map.c keep the feature off. */
extern bool feature(uint32_t mask) __attribute__((weak));
/* Reduced host targets that do not link control.c behave as non-NAV. */
extern outputMode_t controlGetMode(void) __attribute__((weak));

#define MMIX_Q16_ONE     Q16_ONE
#define MMIX_DIRECTION_FORWARD  0u
#define MMIX_DIRECTION_BACKWARD 1u
#define MMIX_THROTTLE_CENTER_US 1500

static uint8_t s_usableOutputs;

/* One Q16-free microsecond state per rule index (iNav servoSpeedLimitFilter). */
static int32_t s_rateLimit[MAX_SERVO_RULES];

void mixerSetUsableOutputs(uint8_t channels)
{
    s_usableOutputs = channels;
}

uint8_t mixerUsableOutputs(uint8_t declaredChannels)
{
    uint8_t channels = s_usableOutputs != 0 ? s_usableOutputs
                                            : declaredChannels;

    if (channels == 0) {
        return 0;
    }
    return channels > MAX_SUPPORTED_SERVOS ? MAX_SUPPORTED_SERVOS : channels;
}

typedef struct {
    uint8_t profileIndex;
    mixerConfig_t mixerConfig;
    servoMixer_t servoRules[MAX_SERVO_RULES];
    motorMixer_t motorRules[MAX_SUPPORTED_MOTORS];
} mixerBootSnapshot_t;

static mixerBootSnapshot_t s_bootMixer;
static bool s_bootMixerCaptured;

static uint8_t mixerConfigProfileIndex(void)
{
    uint8_t profile = systemConfig.current_mixer_profile_index;

    if (profile >= MAX_MIXER_PROFILE_COUNT) {
        profile = 0;
    }
    return profile;
}

static const servoMixer_t *mixerConfigRules(void)
{
    return mixerProfiles[mixerConfigProfileIndex()].ServoMixers;
}

static const servoMixer_t *mixerActiveRules(void)
{
    return s_bootMixerCaptured ? s_bootMixer.servoRules : mixerConfigRules();
}

static const motorMixer_t *motorConfigRules(void)
{
    return motorProfile.mixer;
}

static const motorMixer_t *motorActiveRules(void)
{
    return s_bootMixerCaptured ? s_bootMixer.motorRules : motorConfigRules();
}

static const mixerConfig_t *mixerConfigActive(void)
{
    return s_bootMixerCaptured
               ? &s_bootMixer.mixerConfig
               : &mixerProfiles[mixerConfigProfileIndex()].mixer_config;
}

void mixerBootSnapshotCapture(void)
{
    uint8_t profile = mixerConfigProfileIndex();

    s_bootMixer.profileIndex = profile;
    s_bootMixer.mixerConfig = mixerProfiles[profile].mixer_config;
    memcpy(s_bootMixer.servoRules, mixerProfiles[profile].ServoMixers,
           sizeof(s_bootMixer.servoRules));
    memcpy(s_bootMixer.motorRules, motorProfile.mixer,
           sizeof(s_bootMixer.motorRules));
    s_bootMixerCaptured = true;
}

bool mixerActiveMotorDirectionInverted(void)
{
    return mixerConfigActive()->motorDirectionInverted != 0;
}

uint8_t mixerActivePlatformType(void)
{
    return mixerConfigActive()->platformType;
}

void mixerUpdateStateFlags(void)
{
    const mixerConfig_t *config = mixerConfigActive();

    DISABLE_STATE(FIXED_WING_LEGACY);
    DISABLE_STATE(AIRPLANE);
    DISABLE_STATE(MULTIROTOR);

    if (config->platformType == PLATFORM_AIRPLANE) {
        ENABLE_STATE(FIXED_WING_LEGACY);
        ENABLE_STATE(AIRPLANE);
    } else if (config->platformType == PLATFORM_MULTIROTOR) {
        ENABLE_STATE(MULTIROTOR);
    }
}

uint8_t mixerLoadTable(void)
{
    const servoMixer_t *rules = mixerActiveRules();
    uint8_t count = 0;

    while (count < MAX_SERVO_RULES && rules[count].rate != 0) {
        ++count;
    }
    return count;
}

uint8_t motorMixerRuleCount(void)
{
    const motorMixer_t *rules = motorActiveRules();
    uint8_t count = 0;

    while (count < MAX_SUPPORTED_MOTORS && rules[count].throttle != 0) {
        ++count;
    }
    return count;
}

uint8_t servoMixerConfigRuleCount(void)
{
    const servoMixer_t *rules = mixerConfigRules();
    uint8_t count = 0;

    while (count < MAX_SERVO_RULES && rules[count].rate != 0) {
        ++count;
    }
    return count;
}

uint8_t motorMixerConfigRuleCount(void)
{
    const motorMixer_t *rules = motorConfigRules();
    uint8_t count = 0;

    while (count < MAX_SUPPORTED_MOTORS && rules[count].throttle != 0) {
        ++count;
    }
    return count;
}

uint8_t mixerGetRequiredMotorOutputs(void)
{
    return motorMixerRuleCount();
}

uint8_t mixerGetRequiredServoOutputs(void)
{
    const servoMixer_t *rules = mixerActiveRules();
    uint8_t count = mixerLoadTable();
    uint8_t required = 0;

    for (uint8_t i = 0; i < count; ++i) {
        uint8_t target = (uint8_t)(rules[i].targetChannel + 1u);

        if (target > required) {
            required = target;
        }
    }
    return required;
}

void loadCustomServoMixer(void)
{
    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        s_rateLimit[i] = 0;
    }
}

bool servoMixerGet(uint8_t ruleIndex, servoMixer_t *out)
{
    if (ruleIndex >= MAX_SERVO_RULES || out == NULL) {
        return false;
    }
    *out = mixerConfigRules()[ruleIndex];
    return true;
}

bool mixerActiveServoRuleGet(uint8_t ruleIndex, servoMixer_t *out)
{
    if (ruleIndex >= MAX_SERVO_RULES || out == NULL) {
        return false;
    }
    *out = mixerActiveRules()[ruleIndex];
    return true;
}

bool servoMixerSet(uint8_t ruleIndex, const servoMixer_t *in)
{
    const char *reason = NULL;

    if (ruleIndex >= MAX_SERVO_RULES || in == NULL) {
        return false;
    }
    if (in->targetChannel >= MAX_SUPPORTED_SERVOS) {
        return false;
    }
    if (!outputConfigRuntimeAllowed(true, outputConfigIsArmed(), &reason)) {
        return false;
    }
    /*
     * targetChannel is a logical servo index, not a physical slot: servo k is
     * driven on the k-th SERVO slot (rc_output.c builds that map), so it must
     * not be validated against the slot table's domain.
     */

    mixerProfiles[mixerConfigProfileIndex()].ServoMixers[ruleIndex] = *in;
    return true;
}

bool motorMixerGet(uint8_t index, motorMixer_t *out)
{
    if (index >= MAX_SUPPORTED_MOTORS || out == NULL) {
        return false;
    }
    *out = motorProfile.mixer[index];
    return true;
}

bool motorMixerSet(uint8_t index, const motorMixer_t *in)
{
    const char *reason = NULL;

    if (index >= MAX_SUPPORTED_MOTORS || in == NULL) {
        return false;
    }
    if (!outputConfigRuntimeAllowed(true, outputConfigIsArmed(), &reason)) {
        return false;
    }
    motorProfile.mixer[index] = *in;
    return true;
}

bool servoMixerTargetHasInput(uint8_t target, uint8_t inputSource)
{
    const servoMixer_t *rules = mixerActiveRules();
    uint8_t count = mixerLoadTable();

    for (uint8_t i = 0; i < count; ++i) {
        if (rules[i].targetChannel == target &&
            rules[i].inputSource == inputSource) {
            return true;
        }
    }
    return false;
}

bool servoConditionAllows(int8_t conditionId)
{
    if (conditionId < 0) {
        return true;
    }
    return logicConditionGetValue((uint8_t)conditionId) != 0;
}

static int32_t mixerConstrain(int32_t value, int32_t low, int32_t high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

/*
 * iNav rateLimitFilterApply4 (common/filter.c:183-194): a symmetric slope limit
 * of speed * 10 us/s, applied to the raw input of one rule.  speed == 0 is the
 * pass-through branch; dtUs == 0 keeps the previous state.
 */
static int32_t mixerLimitRate(uint8_t ruleIndex, int32_t target, uint8_t speed,
                              uint32_t dtUs)
{
    int32_t previous = s_rateLimit[ruleIndex];
    int32_t out;

    if (speed == 0) {
        out = target;
    } else if (dtUs == 0) {
        out = previous;
    } else {
        /* speed*10*dtUs/1e6 == speed*dtUs/100000; the bounded product
         * (255*200000) stays in int32 (audit section 3.3). */
        int32_t maxDeltaUs =
            ((int32_t)speed * (int32_t)dtUs) / 100000;

        out = mixerConstrain(target, previous - maxDeltaUs,
                             previous + maxDeltaUs);
    }

    s_rateLimit[ruleIndex] = out;
    return out;
}

static uint16_t s_servoOutputs[MAX_SUPPORTED_SERVOS];
static uint8_t s_servoOutputCount;

uint8_t mixerGetServoOutputs(uint16_t *out, uint8_t maxSlots)
{
    uint8_t count;

    if (out == NULL) {
        return 0;
    }
    count = s_servoOutputCount > maxSlots ? maxSlots : s_servoOutputCount;
    for (uint8_t i = 0; i < count; ++i) {
        out[i] = s_servoOutputs[i];
    }
    return count;
}

FC_HOT_CODE void mixerApply(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                uint16_t outUs[], uint8_t count, uint32_t dtUs, bool armed)
{
    int32_t servo[MAX_SUPPORTED_SERVOS] = { 0 };
    const servoMixer_t *rules;
    uint8_t ruleCount;
    uint8_t outputs;

    if (outUs == NULL) {
        return;
    }

    inputTableBuild(rc, ctl);
    rules = mixerActiveRules();
    ruleCount = mixerLoadTable();

    for (uint8_t i = 0; i < ruleCount; ++i) {
        const servoMixer_t *rule = &rules[i];
        int16_t value = 0;
        int32_t limited;

        if (rule->targetChannel >= MAX_SUPPORTED_SERVOS) {
            continue;
        }
        if (servoConditionAllows(rule->conditionId) &&
            !inputTableGet(rule->inputSource, &value)) {
            value = 0;
        }
        limited = mixerLimitRate(i, value, rule->speed, dtUs);
        servo[rule->targetChannel] += limited * rule->rate / 100;
    }

    outputs = count > MAX_SUPPORTED_SERVOS ? MAX_SUPPORTED_SERVOS : count;
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; ++i) {
        const servoParam_t *param = &servoParams[i];
        int64_t value = fcDivS64U32((int64_t)servo[i] * param->rate, 100);
        int64_t scaled;
        int32_t pulse;

        if (value > 0) {
            scaled = fcDivS64U32(
                value * (param->max - param->middle),
                MIXER_FULL_DEFLECTION_US);
        } else {
            scaled = fcDivS64U32(
                value * (param->middle - param->min),
                MIXER_FULL_DEFLECTION_US);
        }
        pulse = mixerConstrain((int32_t)(param->middle + scaled), param->min,
                               param->max);
        s_servoOutputs[i] = (uint16_t)pulse;
        if (i < outputs) {
            outUs[i] = (uint16_t)pulse;
        }
    }

    /*
     * iNav 8.0 flight/servos.c:462-475 applies the low throttle position inside
     * servoMixer(): while disarmed, every output fed by INPUT_RC_THROTTLE or
     * INPUT_STABILIZED_THROTTLE becomes motorConfig()->mincommand.  This runs
     * after the normal scaling so it also lands in the cache read by
     * mixerGetServoOutputs(), and the neutral pass mixerApply(NULL, NULL, ...)
     * still yields servoParams[].middle for every ordinary servo.
     */
    if (!armed) {
        uint16_t minCommand = mixerMinCommandUs();

        for (uint8_t i = 0; i < ruleCount; ++i) {
            uint8_t target = rules[i].targetChannel;

            if (target >= MAX_SUPPORTED_SERVOS) {
                continue;
            }
            if (rules[i].inputSource != INPUT_RC_THROTTLE &&
                rules[i].inputSource != INPUT_STABILIZED_THROTTLE) {
                continue;
            }
            s_servoOutputs[target] = minCommand;
            if (target < outputs) {
                outUs[target] = minCommand;
            }
        }
    }
    s_servoOutputCount = MAX_SUPPORTED_SERVOS;
}

/* Cached like rc_output.c: iNav reads the PG struct, not a string-keyed
 * linear scan, on every mixer pass.  The key includes the active battery and
 * mixer profile indexes and the raw throttleIdle/throttleScale bit patterns,
 * because MSP/CLI profile writes do not bump paramChangeCount(). */
static uint32_t s_mixCfgChange;
static uint32_t s_mixCfgGeneration;
static bool s_mixCfgValid;
static int32_t s_mixMinCommand;
static int32_t s_mixMaxThrottle;
static bool s_mixReversible;
static uint8_t s_mixCfgBatteryProfile;
static uint8_t s_mixCfgMixerProfile;
static uint32_t s_mixCfgThrottleIdleBits;
static uint32_t s_mixCfgThrottleScaleBits;
static int32_t s_mixThrottleScaleQ16;
static uint8_t s_reversibleDirection = MMIX_DIRECTION_FORWARD;

static void mixerRefreshConfig(void)
{
    uint32_t change = paramChangeCount();
    uint32_t generation = paramTableGeneration();
    uint8_t batteryProfile = systemConfig.current_battery_profile_index;
    uint8_t mixerProfile = s_bootMixerCaptured
                               ? s_bootMixer.profileIndex
                               : systemConfig.current_mixer_profile_index;
    uint32_t idleBits;
    uint32_t scaleBits;
    int32_t minCommand;
    int32_t maxThrottle;
    int32_t scaleQ16;

    if (batteryProfile >= MAX_BATTERY_PROFILE_COUNT) {
        batteryProfile = 0;
    }
    if (mixerProfile >= MAX_MIXER_PROFILE_COUNT) {
        mixerProfile = 0;
    }
    memcpy(&idleBits, &batteryProfiles[batteryProfile].motor.throttleIdle,
           sizeof(idleBits));
    memcpy(&scaleBits, &batteryProfiles[batteryProfile].motor.throttleScale,
           sizeof(scaleBits));
    minCommand = (int32_t)legacyMinCommandUs();
    maxThrottle = (int32_t)legacyMaxThrottleUs();
    if (s_mixCfgValid && change == s_mixCfgChange &&
        generation == s_mixCfgGeneration &&
        minCommand == s_mixMinCommand && maxThrottle == s_mixMaxThrottle &&
        batteryProfile == s_mixCfgBatteryProfile &&
        mixerProfile == s_mixCfgMixerProfile &&
        idleBits == s_mixCfgThrottleIdleBits &&
        scaleBits == s_mixCfgThrottleScaleBits) {
        return;
    }
    s_mixCfgChange = change;
    s_mixCfgGeneration = generation;
    s_mixCfgBatteryProfile = batteryProfile;
    s_mixCfgMixerProfile = mixerProfile;
    s_mixCfgThrottleIdleBits = idleBits;
    s_mixCfgThrottleScaleBits = scaleBits;
    s_mixMinCommand = minCommand;
    s_mixMaxThrottle = maxThrottle;
    s_mixReversible = feature != NULL && feature(FEATURE_REVERSIBLE_MOTORS);
    scaleQ16 = floatBitsToQ16(scaleBits);
    if (scaleQ16 < 0) {
        scaleQ16 = 0;
    } else if (scaleQ16 > 65536) {
        scaleQ16 = 65536;
    }
    s_mixThrottleScaleQ16 = scaleQ16;
    s_mixCfgValid = true;
}

static uint16_t mmixMotorZeroUs(void)
{
    mixerRefreshConfig();
    return s_mixReversible ? reversibleMotorsConfig.neutral
                           : (uint16_t)s_mixMinCommand;
}

uint16_t mixerMotorZeroUs(void)
{
    return mmixMotorZeroUs();
}

uint16_t mixerMinCommandUs(void)
{
    mixerRefreshConfig();
    return (uint16_t)s_mixMinCommand;
}

static bool mmixReadRange(int32_t *minUs, int32_t *maxUs)
{
    mixerRefreshConfig();
    if (s_mixMaxThrottle <= s_mixMinCommand) {
        return false;
    }
    *minUs = s_mixMinCommand;
    *maxUs = s_mixMaxThrottle;
    return true;
}

static int32_t motorYawMultiplier(void)
{
    return mixerConfigActive()->motorDirectionInverted ? -1 : 1;
}

void mixerConfigParamsStore(void)
{
    uint8_t profile = mixerConfigProfileIndex();
    int32_t value = 0;
    const char *reason = NULL;

    if (!outputConfigRuntimeAllowed(true, outputConfigIsArmed(), &reason)) {
        return;
    }
    if (paramGet("motor_direction_inverted", &value)) {
        mixerProfiles[profile].mixer_config.motorDirectionInverted =
            (int8_t)(value != 0 ? 1 : 0);
    }
}

static int32_t mmixScaleRange(int32_t value, int32_t srcMin, int32_t srcMax,
                              int32_t dstMin, int32_t dstMax)
{
    int64_t numerator;
    int64_t denominator;
    int32_t scaled;

    if (srcMax == srcMin) {
        return dstMin;
    }
    numerator = ((int64_t)dstMax - (int64_t)dstMin) *
                ((int64_t)value - (int64_t)srcMin);
    denominator = (int64_t)srcMax - (int64_t)srcMin;
    scaled = (int32_t)(numerator / denominator);
    return scaled + dstMin;
}

/* iNav flight/mixer.c:270-297 handleOutputScaling(), integer microseconds. */
static int32_t mmixOutputScaling(int32_t input, int32_t stopThreshold,
                                 int32_t onStopValue, int32_t inputScaleMin,
                                 int32_t inputScaleMax, int32_t outputScaleMin,
                                 int32_t outputScaleMax, bool moveForward)
{
    int32_t value;

    if (moveForward && input < stopThreshold) {
        return onStopValue;
    }
    if (!moveForward && input > stopThreshold) {
        return onStopValue;
    }
    value = mmixScaleRange(input, inputScaleMin, inputScaleMax,
                           outputScaleMin, outputScaleMax);
    return mixerConstrain(value, outputScaleMin, outputScaleMax);
}

FC_HOT_CODE void mmixApply(bool failsafeActive, uint16_t *motorUs, uint8_t maxMotors)
{
    static bool s_corruptRangeLogged;
    int32_t throttleMinX;
    int32_t throttleMaxX;
    int32_t throttleRange;
    int32_t throttleCommand;
    int32_t rpyMix[MAX_SUPPORTED_MOTORS];
    int32_t rpyMixMax = 0;
    int32_t rpyMixMin = 0;
    int32_t rpyMixRange;
    int32_t mixRangeQ16;
    int32_t halfRange;
    int32_t halfClip;
    int32_t throttleMin;
    int32_t throttleMax;
    int32_t t;
    int32_t roll;
    int32_t pitch;
    int32_t yaw;
    uint8_t count;
    const int32_t yawMultiplier = motorYawMultiplier();
    bool reversible;
    int32_t minCommand;
    int32_t maxThrottle = 0;

    if (motorUs == NULL) {
        return;
    }

    mixerRefreshConfig();
    reversible = s_mixReversible;
    minCommand = s_mixMinCommand;
    if (minCommand < 0) {
        minCommand = 0;
    }
    if (minCommand >= (int32_t)MIXER_MAX_US) {
        minCommand = 1000;
    }
    count = maxMotors > MAX_SUPPORTED_MOTORS ? MAX_SUPPORTED_MOTORS
                                             : maxMotors;

    if (!reversible) {
        if (!mmixReadRange(&minCommand, &maxThrottle)) {
            if (!s_corruptRangeLogged && fcLogPrintf != NULL) {
                s_corruptRangeLogged = true;
                fcLogPrintf("mixer: invalid min_command/max_throttle, "
                            "using 1000..1850 us\n");
            }
            minCommand = (int32_t)LEGACY_MIN_COMMAND_FALLBACK_US;
            maxThrottle = (int32_t)LEGACY_MAX_THROTTLE_FALLBACK_US;
        }
        /*
         * iNav flight/mixer.c:511-518: while armed with the throttle stick
         * low, a fixed-wing or non-AIRMODE pilot gets motorValueWhenStopped:
         * mincommand when motorstop_on_low is on, throttle idle otherwise.
         * NAV owns its explicit throttle command, so skip the gate there.
         */
        if (!failsafeActive &&
            (controlGetMode == NULL || controlGetMode() != OUTPUT_MODE_NAV) &&
            rcModesThrottleStickIsLow() &&
            (STATE(FIXED_WING_LEGACY) || !STATE(AIRMODE_ACTIVE))) {
            uint16_t stopUs =
                mixerConfigActive()->motorstopOnLow != 0
                    ? (uint16_t)minCommand
                    : getThrottleIdleValue();

            for (uint8_t i = 0; i < count; ++i) {
                motorUs[i] = stopUs;
            }
            return;
        }
    }

    if (reversible) {
        int32_t deadband = (int32_t)rcControlsConfig.mid_throttle_deadband;
        int32_t dirLow;
        int32_t dirHigh;
        int32_t rcThrottle;
        int32_t maxOut = (int32_t)MIXER_MAX_US;

        if (deadband < 0) {
            deadband = 0;
        } else if (deadband > 200) {
            deadband = 200;
        }
        dirLow = MMIX_THROTTLE_CENTER_US - deadband;
        dirHigh = MMIX_THROTTLE_CENTER_US + deadband;
        rcThrottle = MMIX_THROTTLE_CENTER_US + (int32_t)input[INPUT_STABILIZED_THROTTLE];

        if (rcThrottle >= dirHigh || STATE(SET_REVERSIBLE_MOTORS_FORWARD)) {
            s_reversibleDirection = MMIX_DIRECTION_FORWARD;
            throttleMinX = dirHigh;
            throttleMaxX = maxOut;
            DISABLE_STATE(SET_REVERSIBLE_MOTORS_FORWARD);
        } else if (rcThrottle <= dirLow) {
            s_reversibleDirection = MMIX_DIRECTION_BACKWARD;
            throttleMinX = minCommand;
            throttleMaxX = dirLow;
        } else if (s_reversibleDirection == MMIX_DIRECTION_FORWARD) {
            throttleMinX = dirHigh;
            throttleMaxX = maxOut;
        } else {
            throttleMinX = minCommand;
            throttleMaxX = dirLow;
        }
        if (throttleMaxX <= throttleMinX) {
            throttleMaxX = throttleMinX + 1;
        }
        throttleCommand = mixerConstrain(rcThrottle, throttleMinX, throttleMaxX);
    } else {
        int32_t idleValue = (int32_t)getThrottleIdleValue();
        int32_t base;
        int64_t scaledDelta;

        /*
         * iNav rc_curves.c:39-53 default linear throttle curve: idle .. max.
         * The stick is -500..+500 in INPUT_STABILIZED_THROTTLE; integer
         * division truncates toward zero, matching the float cast.
         */
        throttleMinX = idleValue;
        throttleMaxX = maxThrottle;
        throttleRange = throttleMaxX - throttleMinX;
        t = input[INPUT_STABILIZED_THROTTLE];
        if (t < -500) {
            t = -500;
        } else if (t > 500) {
            t = 500;
        }
        base = idleValue +
               (int32_t)(((int64_t)(t + 500) *
                          (int64_t)(maxThrottle - idleValue)) / 1000LL);
        scaledDelta = ((int64_t)(base - idleValue) *
                       (int64_t)s_mixThrottleScaleQ16) / 65536LL;
        throttleCommand = idleValue + (int32_t)scaledDelta;
    }
    throttleRange = throttleMaxX - throttleMinX;

    roll = input[INPUT_STABILIZED_ROLL];
    pitch = input[INPUT_STABILIZED_PITCH];
    yaw = input[INPUT_STABILIZED_YAW];

    for (uint8_t i = 0; i < count; ++i) {
        const motorMixer_t *m = &motorActiveRules()[i];
        int64_t value = ((int64_t)pitch * m->pitch +
                         (int64_t)roll * m->roll -
                         (int64_t)yaw * m->yaw * yawMultiplier) /
                        MMIX_Q16_ONE;

        if (reversible) {
            /* iNav mixerScale = 0.5 in 3D mode (mixer.c:225-228). */
            value /= 2;
        }
        rpyMix[i] = (int32_t)value;
        if (rpyMix[i] > rpyMixMax) {
            rpyMixMax = rpyMix[i];
        }
        if (rpyMix[i] < rpyMixMin) {
            rpyMixMin = rpyMix[i];
        }
    }

    /* iNav mixer.c:548: max - min, never max(|rpyMix[i]|). */
    rpyMixRange = rpyMixMax - rpyMixMin;

    /*
     * Q16.16 ratio: 65536 == 1.0.  A 100-based integer percentage would
     * truncate 1.009 to 1.00 and skip normalisation (iNav compares floats).
     */
    mixRangeQ16 = throttleRange > 0
                      ? (int32_t)(((int64_t)rpyMixRange * MMIX_Q16_ONE) /
                                  throttleRange)
                      : 0;
    halfRange = throttleRange / 2;
    halfClip = ((throttleRange * 33) / 100) / 2;

    if (mixRangeQ16 > MMIX_Q16_ONE) {
        for (uint8_t i = 0; i < count; ++i) {
            rpyMix[i] = (int32_t)(((int64_t)rpyMix[i] * MMIX_Q16_ONE) /
                                  mixRangeQ16);
        }
        /* iNav reassigns throttleMin first, then derives throttleMax. */
        throttleMin = throttleMinX + halfRange - halfClip;
        throttleMax = throttleMin + halfRange + halfClip;
    } else {
        /* Same ordering: the MAX(...) second term uses the NEW throttleMin. */
        int32_t narrowed = throttleMinX + rpyMixRange / 2;
        int32_t clipped = throttleMinX + halfRange - halfClip;
        int32_t fromMax = throttleMaxX - rpyMixRange / 2;
        int32_t fromMin;

        throttleMin = narrowed < clipped ? narrowed : clipped;
        fromMin = throttleMin + halfRange + halfClip;
        throttleMax = fromMax > fromMin ? fromMax : fromMin;
    }

    for (uint8_t i = 0; i < count; ++i) {
        int32_t throttleScaled =
            (int32_t)(((int64_t)throttleCommand *
                       motorActiveRules()[i].throttle) /
                      MMIX_Q16_ONE);
        int32_t motor = rpyMix[i] +
                        mixerConstrain(throttleScaled, throttleMin,
                                       throttleMax);

        if (reversible) {
            if (failsafeActive) {
                motor = mixerConstrain(motor, minCommand,
                                       (int32_t)MIXER_MAX_US);
            } else {
                motor = mixerConstrain(motor, throttleMinX, throttleMaxX);
            }
        } else {
            if (failsafeActive) {
                motor = mixerConstrain(motor, minCommand, maxThrottle);
            } else {
                motor = mixerConstrain(motor, throttleMinX, throttleMaxX);
            }
        }
        if (motorActiveRules()[i].throttle <= 0) {
            motor = reversible ? (int32_t)reversibleMotorsConfig.neutral
                               : minCommand;
        }
        if (reversible) {
            int32_t output;

            if (s_reversibleDirection == MMIX_DIRECTION_FORWARD) {
                output = mmixOutputScaling(
                    motor, throttleMinX, motor, throttleMinX, throttleMaxX,
                    (int32_t)reversibleMotorsConfig.deadband_high,
                    (int32_t)MIXER_MAX_US, true);
            } else {
                output = mmixOutputScaling(
                    motor, throttleMaxX, motor, throttleMinX, throttleMaxX,
                    minCommand,
                    (int32_t)reversibleMotorsConfig.deadband_low, false);
            }
            motorUs[i] = (uint16_t)mixerConstrain(output, 0, 65535);
        } else {
            motorUs[i] = (uint16_t)mixerConstrain(motor, 0, 65535);
        }
    }
}

static bool s_motorDisarmedReady;
static int32_t s_motorDisarmed[MAX_SUPPORTED_MOTORS];
static uint16_t s_motorOutputs[MAX_SUPPORTED_MOTORS];
static uint8_t s_motorOutputCount;

static void motorDisarmedEnsure(void)
{
    if (s_motorDisarmedReady) {
        return;
    }
    mixerResetDisarmedMotors();
}

int32_t *motorDisarmedMutable(uint8_t index)
{
    if (index >= MAX_SUPPORTED_MOTORS) {
        return NULL;
    }
    motorDisarmedEnsure();
    return &s_motorDisarmed[index];
}

static void mixerResetDisarmedValues(void)
{
    int32_t zero = (int32_t)mmixMotorZeroUs();

    for (uint8_t i = 0; i < MAX_SUPPORTED_MOTORS; ++i) {
        s_motorDisarmed[i] = zero;
    }
    s_motorDisarmedReady = true;
}

void mixerResetDisarmedMotors(void)
{
    mixerResetDisarmedValues();
    s_reversibleDirection = MMIX_DIRECTION_FORWARD;
}

void mixerApplyDisarmedOverride(bool armed, uint16_t *motorUs,
                                uint8_t maxMotors)
{
    uint8_t count;

    motorDisarmedEnsure();
    if (armed) {
        /* Arming refreshes the disarmed table but keeps the 3D direction
         * state; SET_REVERSIBLE_MOTORS_FORWARD selects forward once. */
        mixerResetDisarmedValues();
        return;
    }
    s_reversibleDirection = MMIX_DIRECTION_FORWARD;
    if (motorUs == NULL) {
        return;
    }
    count = maxMotors > MAX_SUPPORTED_MOTORS ? MAX_SUPPORTED_MOTORS
                                             : maxMotors;
    for (uint8_t i = 0; i < count; ++i) {
        motorUs[i] = (uint16_t)mixerConstrain(s_motorDisarmed[i], 0, 65535);
    }
}

uint8_t mixerGetMotorOutputs(uint16_t *out, uint8_t maxSlots)
{
    uint8_t count;

    if (out == NULL) {
        return 0;
    }
    count = s_motorOutputCount > maxSlots ? maxSlots : s_motorOutputCount;
    for (uint8_t i = 0; i < count; ++i) {
        out[i] = s_motorOutputs[i];
    }
    return count;
}

void mixerSetMotorOutputs(const uint16_t *motorUs, uint8_t count)
{
    if (motorUs == NULL || count == 0) {
        s_motorOutputCount = 0;
        return;
    }
    if (count > MAX_SUPPORTED_MOTORS) {
        count = MAX_SUPPORTED_MOTORS;
    }
    for (uint8_t i = 0; i < count; ++i) {
        s_motorOutputs[i] = motorUs[i];
    }
    s_motorOutputCount = count;
}

int8_t rcOutputThrottleIndex(void)
{
    const servoMixer_t *rules = mixerActiveRules();
    uint8_t count = mixerLoadTable();

    for (uint8_t i = 0; i < count; ++i) {
        if (rules[i].inputSource == INPUT_RC_THROTTLE ||
            rules[i].inputSource == INPUT_STABILIZED_THROTTLE) {
            return (int8_t)rules[i].targetChannel;
        }
    }
    return -1;
}

const char *inputSourceName(uint8_t inputSource)
{
    switch (inputSource) {
    case INPUT_STABILIZED_ROLL:
        return "ROLL";
    case INPUT_STABILIZED_PITCH:
        return "PITCH";
    case INPUT_STABILIZED_YAW:
        return "YAW";
    case INPUT_STABILIZED_THROTTLE:
        return "THROTTLE";
    case INPUT_RC_ROLL:
        return "RC_ROLL";
    case INPUT_RC_PITCH:
        return "RC_PITCH";
    case INPUT_RC_YAW:
        return "RC_YAW";
    case INPUT_RC_THROTTLE:
        return "RC_THROTTLE";
    case INPUT_RC_CH5:
        return "RC_CH5";
    case INPUT_RC_CH6:
        return "RC_CH6";
    case INPUT_RC_CH7:
        return "RC_CH7";
    case INPUT_RC_CH8:
        return "RC_CH8";
    case INPUT_GIMBAL_PITCH:
        return "GIMBAL_PITCH";
    case INPUT_GIMBAL_ROLL:
        return "GIMBAL_ROLL";
    case INPUT_FEATURE_FLAPS:
        return "FLAPS";
    case INPUT_RC_CH9:
        return "RC_CH9";
    case INPUT_RC_CH10:
        return "RC_CH10";
    case INPUT_RC_CH11:
        return "RC_CH11";
    case INPUT_RC_CH12:
        return "RC_CH12";
    case INPUT_RC_CH13:
        return "RC_CH13";
    case INPUT_RC_CH14:
        return "RC_CH14";
    case INPUT_RC_CH15:
        return "RC_CH15";
    case INPUT_RC_CH16:
        return "RC_CH16";
    case INPUT_STABILIZED_ROLL_PLUS:
        return "ROLL+";
    case INPUT_STABILIZED_ROLL_MINUS:
        return "ROLL-";
    case INPUT_STABILIZED_PITCH_PLUS:
        return "PITCH+";
    case INPUT_STABILIZED_PITCH_MINUS:
        return "PITCH-";
    case INPUT_STABILIZED_YAW_PLUS:
        return "YAW+";
    case INPUT_STABILIZED_YAW_MINUS:
        return "YAW-";
    case INPUT_MAX:
        return "MAX";
    case INPUT_GVAR_0:
        return "GVAR0";
    case INPUT_GVAR_1:
        return "GVAR1";
    case INPUT_GVAR_2:
        return "GVAR2";
    case INPUT_GVAR_3:
        return "GVAR3";
    case INPUT_GVAR_4:
        return "GVAR4";
    case INPUT_GVAR_5:
        return "GVAR5";
    case INPUT_GVAR_6:
        return "GVAR6";
    case INPUT_GVAR_7:
        return "GVAR7";
    case INPUT_MIXER_TRANSITION:
        return "MIXER_TRANSITION";
    default:
        return "NONE";
    }
}

int16_t mixerRateToWire(q16_t rate)
{
    int64_t scaled;
    int64_t denominator = (int64_t)MIXER_FULL_DEFLECTION_US * Q16_ONE;
    int64_t wire;

    scaled = (int64_t)rate * MIXER_WIRE_RATE_FULL;
    if (scaled < 0) {
        scaled = -scaled;
    }
    wire = (scaled + denominator / 2) / denominator;
    if (wire > MIXER_WIRE_RATE_MAX) {
        wire = MIXER_WIRE_RATE_MAX;
    }
    return (int16_t)wire;
}

bool mixerRateFromWire(int16_t wire, q16_t *rate)
{
    int64_t scaled;

    if (rate == NULL || wire < 0 || wire > MIXER_WIRE_RATE_MAX) {
        return false;
    }
    scaled = (int64_t)wire * MIXER_FULL_DEFLECTION_US * Q16_ONE /
             MIXER_WIRE_RATE_FULL;
    *rate = (q16_t)scaled;
    return true;
}
