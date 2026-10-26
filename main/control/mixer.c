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

static mixerChannel_t s_table[MIXER_MAX_CHANNELS];
static uint8_t s_count;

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

static uint16_t mixerNeutralPulse(const mixerChannel_t *ch)
{
    return mixerClampNeutral(ch->neutral);
}

static uint16_t mixerPulse(const mixerChannel_t *ch, q16_t axis)
{
    uint16_t neutral;
    int64_t delta;
    int64_t totalQ16;
    int64_t magnitude;
    int64_t us;

    if (ch->src == MIXER_SRC_NONE || ch->src > MIXER_SRC_THROTTLE) {
        return mixerNeutralPulse(ch);
    }

    neutral = mixerNeutralPulse(ch);
    delta = q16Mul(ch->rate, axis);
    if (ch->reverse) {
        delta = -delta;
    }

    totalQ16 = ((int64_t)neutral << 16) + delta + ch->offset;
    if (totalQ16 >= 0) {
        us = (totalQ16 + 0x8000) >> 16;
    } else {
        magnitude = -totalQ16;
        us = -((magnitude + 0x8000) >> 16);
    }

    return mixerClampPulse(us);
}

static void mixerLoadChannel(uint8_t index, mixerChannel_t *ch)
{
    int32_t value;

    ch->src = MIXER_SRC_NONE;
    ch->rate = 0;
    ch->offset = 0;
    ch->reverse = false;
    ch->neutral = MIXER_DEFAULT_NEUTRAL_US;

    if (paramGet(s_srcNames[index], &value) &&
        value >= (int32_t)MIXER_SRC_NONE &&
        value <= (int32_t)MIXER_SRC_THROTTLE) {
        ch->src = (mixerSource_t)value;
    }
    if (paramGet(s_rateNames[index], &value)) {
        ch->rate = value;
    }
    if (paramGet(s_offsetNames[index], &value)) {
        ch->offset = value;
    }
    if (paramGet(s_reverseNames[index], &value)) {
        ch->reverse = (value != 0);
    }
    if (paramGet(s_neutralNames[index], &value)) {
        ch->neutral = (uint16_t)value;
    }
}

void mixerInit(mixerChannel_t *table, uint8_t count)
{
    uint8_t i;

    if (count > MIXER_MAX_CHANNELS) {
        count = MIXER_MAX_CHANNELS;
    }

    for (i = 0; i < count; ++i) {
        if (table != NULL) {
            s_table[i] = table[i];
        } else {
            mixerLoadChannel(i, &s_table[i]);
        }
    }

    for (i = count; i < MIXER_MAX_CHANNELS; ++i) {
        s_table[i].src = MIXER_SRC_NONE;
        s_table[i].rate = 0;
        s_table[i].offset = 0;
        s_table[i].reverse = false;
        s_table[i].neutral = MIXER_DEFAULT_NEUTRAL_US;
    }

    s_count = count;
}

void mixerApply(const controlSetpoint_t *ctl, uint16_t outUs[],
                uint8_t channelCount){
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

        if (i >= s_count) {
            outUs[i] = MIXER_DEFAULT_NEUTRAL_US;
            continue;
        }

        switch (s_table[i].src) {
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

        outUs[i] = mixerPulse(&s_table[i], axis);
    }
}

mixerSource_t mixerGetSource(uint8_t index)
{
    if (index >= s_count) {
        return MIXER_SRC_NONE;
    }
    return s_table[index].src;
}
