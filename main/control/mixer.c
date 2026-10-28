/*
 * O2 - iNav servo mixer.
 *
 * Provenance: iNav 6.0 src/main/flight/servos.c:385-410, 206-220, 142-143 and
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

#include <stddef.h>

#include "config/pg.h"
#include "fc/input_table.h"
#include "fc/logic_conditions.h"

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

static const servoMixer_t *mixerActiveRules(void)
{
    uint8_t profile = systemConfig.current_mixer_profile_index;

    if (profile >= MAX_MIXER_PROFILE_COUNT) {
        profile = 0;
    }
    return mixerProfiles[profile].ServoMixers;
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
    *out = mixerActiveRules()[ruleIndex];
    return true;
}

bool servoMixerSet(uint8_t ruleIndex, const servoMixer_t *in)
{
    if (ruleIndex >= MAX_SERVO_RULES || in == NULL) {
        return false;
    }
    if (in->targetChannel >= MAX_SUPPORTED_SERVOS) {
        return false;
    }

    uint8_t profile = systemConfig.current_mixer_profile_index;

    if (profile >= MAX_MIXER_PROFILE_COUNT) {
        profile = 0;
    }
    mixerProfiles[profile].ServoMixers[ruleIndex] = *in;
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
        int64_t maxDeltaUs =
            (int64_t)speed * 10 * (int64_t)dtUs / 1000000;

        out = mixerConstrain(target, previous - (int32_t)maxDeltaUs,
                             previous + (int32_t)maxDeltaUs);
    }

    s_rateLimit[ruleIndex] = out;
    return out;
}

void mixerApply(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                uint16_t outUs[], uint8_t count, uint32_t dtUs)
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
        int64_t value = (int64_t)servo[i] * param->rate / 100;
        int64_t scaled;
        int32_t pulse;

        if (value > 0) {
            scaled = value * (param->max - param->middle) /
                     MIXER_FULL_DEFLECTION_US;
        } else {
            scaled = value * (param->middle - param->min) /
                     MIXER_FULL_DEFLECTION_US;
        }
        pulse = mixerConstrain((int32_t)(param->middle + scaled), param->min,
                               param->max);
        if (i < outputs) {
            outUs[i] = (uint16_t)pulse;
        }
    }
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
