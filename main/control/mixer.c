/*
 * O2 - per-channel free mixer.
 *
 * Formula per channel:
 *   effectiveRate = reverse ? -rate : rate
 *   outUs = clamp(neutral + effectiveRate * axis + offset, 1000, 2000)
 *
 * All Q16.16 products and the normalization divides go through F1. Offset is
 * added in Q16.16, then the pulse is rounded once to whole microseconds before
 * the clamp. MIXER_SRC_NONE ignores rate and offset and outputs neutral.
 *
 * The rules are copied from C1 once, by mixerInit() or mixerReload(); the
 * per-frame mixerApply() path only reads the runtime table, matching iNav 6.0
 * src/main/flight/servos.c, where loadCustomServoMixer() fills currentServoMixer
 * and the 100 Hz loop reads only that array.
 *
 * Contract: docs/fc/components/o2-mixer.md sections 3, 4 and 5.
 */
#include "mixer.h"

#include <stddef.h>

#include "config/param.h"

static const char *const s_srcNames[MIXER_MAX_CHANNELS] = {
    "mix_0_src", "mix_1_src", "mix_2_src",
    "mix_3_src", "mix_4_src", "mix_5_src",
    "mix_6_src", "mix_7_src", "mix_8_src"
};

static const char *const s_rateNames[MIXER_MAX_CHANNELS] = {
    "mix_0_rate", "mix_1_rate", "mix_2_rate",
    "mix_3_rate", "mix_4_rate", "mix_5_rate",
    "mix_6_rate", "mix_7_rate", "mix_8_rate"
};

static const char *const s_offsetNames[MIXER_MAX_CHANNELS] = {
    "mix_0_offset", "mix_1_offset", "mix_2_offset",
    "mix_3_offset", "mix_4_offset", "mix_5_offset",
    "mix_6_offset", "mix_7_offset", "mix_8_offset"
};

static const char *const s_reverseNames[MIXER_MAX_CHANNELS] = {
    "mix_0_reverse", "mix_1_reverse", "mix_2_reverse",
    "mix_3_reverse", "mix_4_reverse", "mix_5_reverse",
    "mix_6_reverse", "mix_7_reverse", "mix_8_reverse"
};

static const char *const s_neutralNames[MIXER_MAX_CHANNELS] = {
    "mix_0_neutral", "mix_1_neutral", "mix_2_neutral",
    "mix_3_neutral", "mix_4_neutral", "mix_5_neutral",
    "mix_6_neutral", "mix_7_neutral", "mix_8_neutral"
};

static mixerTable_t s_mixer;

static q16_t s_angleLimitQ16 = MIXER_ANGLE_LIMIT_DEG * Q16_ONE;
static q16_t s_yawLimitQ16 = MIXER_YAW_RATE_LIMIT_DPS * Q16_ONE;

static uint16_t mixerClampNeutral(uint16_t neutral)
{
    if (neutral < MIXER_MIN_US) {
        return MIXER_MIN_US;
    }
    if (neutral > MIXER_MAX_US) {
        return MIXER_MAX_US;
    }
    return neutral;
}

static uint16_t mixerClampPulse(int64_t us)
{
    if (us < (int64_t)MIXER_MIN_US) {
        return MIXER_MIN_US;
    }
    if (us > (int64_t)MIXER_MAX_US) {
        return MIXER_MAX_US;
    }
    return (uint16_t)us;
}

static q16_t mixerAxisFromQ15(q15_t axis)
{
    return q16MulQ15(Q16_ONE, axis);
}

static q16_t mixerThrottleAxis(q15_t axis)
{
    q16_t value = mixerAxisFromQ15(axis);

    if (value < 0) {
        return 0;
    }
    if (value > Q16_ONE) {
        return Q16_ONE;
    }
    return value;
}

static uint16_t mixerNeutralPulse(const mixerRule_t *rule)
{
    return mixerClampNeutral(rule->neutral);
}

static uint16_t mixerPulse(const mixerRule_t *rule, q16_t axis)
{
    uint16_t neutral;
    int64_t delta;
    int64_t totalQ16;
    int64_t magnitude;
    int64_t us;

    if (rule->src == MIXER_SRC_NONE || rule->src > MIXER_SRC_THROTTLE) {
        return mixerNeutralPulse(rule);
    }

    neutral = mixerNeutralPulse(rule);
    delta = q16Mul(rule->rate, axis);
    if (rule->reverse) {
        delta = -delta;
    }

    totalQ16 = ((int64_t)neutral << 16) + delta + rule->offset;
    if (totalQ16 >= 0) {
        us = (totalQ16 + 0x8000) >> 16;
    } else {
        magnitude = -totalQ16;
        us = -((magnitude + 0x8000) >> 16);
    }

    return mixerClampPulse(us);
}

static void mixerResetRule(mixerRule_t *rule)
{
    rule->src = MIXER_SRC_NONE;
    rule->rate = 0;
    rule->offset = 0;
    rule->reverse = false;
    rule->neutral = MIXER_DEFAULT_NEUTRAL_US;
}

static void mixerLoadRule(uint8_t index, mixerRule_t *rule)
{
    int32_t value;

    mixerResetRule(rule);

    if (paramGet(s_srcNames[index], &value) &&
        value >= (int32_t)MIXER_SRC_NONE &&
        value <= (int32_t)MIXER_SRC_THROTTLE) {
        rule->src = (mixerSource_t)value;
    }
    if (paramGet(s_rateNames[index], &value)) {
        rule->rate = value;
    }
    if (paramGet(s_offsetNames[index], &value)) {
        rule->offset = value;
    }
    if (paramGet(s_reverseNames[index], &value)) {
        rule->reverse = (value != 0);
    }
    if (paramGet(s_neutralNames[index], &value)) {
        rule->neutral = (uint16_t)value;
    }
}

static void mixerStoreRule(uint8_t index, const mixerRule_t *rule)
{
    (void)paramSet(s_srcNames[index], (int32_t)rule->src, NULL);
    (void)paramSet(s_rateNames[index], (int32_t)rule->rate, NULL);
    (void)paramSet(s_offsetNames[index], (int32_t)rule->offset, NULL);
    (void)paramSet(s_reverseNames[index], rule->reverse ? 1 : 0, NULL);
    (void)paramSet(s_neutralNames[index], (int32_t)rule->neutral, NULL);
}

uint8_t mixerLoadTable(mixerTable_t *out)
{
    uint8_t i;

    if (out == NULL) {
        return 0;
    }

    for (i = 0; i < MIXER_MAX_CHANNELS; ++i) {
        mixerLoadRule(i, &out->rules[i]);
    }
    out->count = MIXER_MAX_CHANNELS;
    return out->count;
}

void mixerInit(mixerRule_t *table, uint8_t count)
{
    uint8_t i;

    if (count > MIXER_MAX_CHANNELS) {
        count = MIXER_MAX_CHANNELS;
    }

    for (i = 0; i < count; ++i) {
        if (table != NULL) {
            s_mixer.rules[i] = table[i];
        } else {
            mixerLoadRule(i, &s_mixer.rules[i]);
        }
    }

    for (i = count; i < MIXER_MAX_CHANNELS; ++i) {
        mixerResetRule(&s_mixer.rules[i]);
    }

    s_mixer.count = count;
}

void mixerReload(void)
{
    uint8_t count = s_mixer.count;

    mixerInit(NULL, count != 0u ? count : MIXER_MAX_CHANNELS);
}

void mixerApply(const controlSetpoint_t *ctl, uint16_t outUs[],
                uint8_t channelCount)
{
    q16_t axes[4] = {0, 0, 0, 0};
    uint8_t i;

    if (outUs == NULL) {
        return;
    }

    if (ctl != NULL) {
        if (ctl->axesValid) {
            axes[0] = mixerAxisFromQ15(ctl->axis[0]);
            axes[1] = mixerAxisFromQ15(ctl->axis[1]);
            axes[2] = mixerAxisFromQ15(ctl->axis[2]);
        } else {
            axes[0] = q16Div(ctl->rollDeg, s_angleLimitQ16);
            axes[1] = q16Div(ctl->pitchDeg, s_angleLimitQ16);
            axes[2] = q16Div(ctl->yawRateDps, s_yawLimitQ16);
        }
        axes[3] = mixerThrottleAxis(ctl->axis[3]);
    }

    for (i = 0; i < channelCount; ++i) {
        q16_t axis = 0;

        if (i >= s_mixer.count) {
            outUs[i] = MIXER_DEFAULT_NEUTRAL_US;
            continue;
        }

        switch (s_mixer.rules[i].src) {
        case MIXER_SRC_ROLL:
            axis = axes[0];
            break;
        case MIXER_SRC_PITCH:
            axis = axes[1];
            break;
        case MIXER_SRC_YAW:
            axis = axes[2];
            break;
        case MIXER_SRC_THROTTLE:
            axis = axes[3];
            break;
        case MIXER_SRC_NONE:
        default:
            break;
        }

        outUs[i] = mixerPulse(&s_mixer.rules[i], axis);
    }
}

mixerSource_t mixerGetSource(uint8_t index)
{
    if (index >= s_mixer.count) {
        return MIXER_SRC_NONE;
    }
    return s_mixer.rules[index].src;
}

uint8_t mixerGetChannelCount(void)
{
    return s_mixer.count;
}

bool mixerRuleGet(uint8_t index, mixerRule_t *out)
{
    if (index >= s_mixer.count || out == NULL) {
        return false;
    }
    *out = s_mixer.rules[index];
    return true;
}

bool mixerRuleSet(uint8_t index, const mixerRule_t *rule)
{
    if (index >= s_mixer.count || rule == NULL) {
        return false;
    }

    s_mixer.rules[index] = *rule;
    mixerStoreRule(index, rule);
    return true;
}

const char *mixerSourceName(mixerSource_t src)
{
    switch (src) {
    case MIXER_SRC_ROLL:
        return "ROLL";
    case MIXER_SRC_PITCH:
        return "PITCH";
    case MIXER_SRC_YAW:
        return "YAW";
    case MIXER_SRC_THROTTLE:
        return "THROTTLE";
    case MIXER_SRC_NONE:
    default:
        return "NONE";
    }
}
