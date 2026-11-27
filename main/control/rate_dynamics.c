/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Rate dynamics, integer port of iNav 8.0.0 flight/rate_dynamics.c
 * (calculateK 29-47, applyRateDynamics 49-84; see rate_dynamics.h).
 *
 * All accumulation and coefficients are Q32.32 (2^-32 command units); the
 * public value is Q16.16.  The K(c, dtUs) coefficient is the exact rational
 * 2000000*c / (125*dtUs*(100-c) + 2000000*c), which is calculateK(c/100,
 * dtUs/1e6) multiplied top and bottom by 2 so every term is an integer.
 */
#include "control/rate_dynamics.h"

#include "platform.h"

#include "fc/controlrate_profile.h"
#include "math/div64.h"

#define RATE_DYNAMICS_Q32_ONE ((int64_t)1 << 32)
#define RATE_DYNAMICS_PERCENT_SCALE 500

static int64_t s_iterm[RATE_DYNAMICS_AXIS_COUNT];
static int64_t s_lastRcCommandData[RATE_DYNAMICS_AXIS_COUNT];

static int64_t rateDynamicsRatioQ32(int64_t numerator, int64_t denominator)
{
    int64_t scaled;

    if (denominator <= 0) {
        return 0;
    }
    /* K's denominator peaks at 125*100000*100 + 2e8 < 2^32. */
    scaled = numerator * RATE_DYNAMICS_Q32_ONE;
    return fcDivRoundS64U32(scaled, (uint32_t)denominator);
}

/* calculateK(percent/100, dtUs/1e6) as Q32.32. */
static int64_t rateDynamicsKQ32(uint32_t percent, uint32_t dtUs)
{
    int64_t numerator;
    int64_t denominator;

    if (percent == 0U) {
        return 0;
    }
    numerator = (int64_t)2000000 * (int64_t)percent;
    denominator = (int64_t)125 * (int64_t)dtUs *
                      (int64_t)(100U - percent) +
                  numerator;
    return rateDynamicsRatioQ32(numerator, denominator);
}

/* The four K coefficients are constant for a profile/dt pair, so keep them
 * across ticks (audit section 3.4). */
typedef struct {
    uint32_t dtUs;
    uint32_t percent;
    int64_t kQ32;
    bool valid;
} rateDynamicsKCache_t;

static rateDynamicsKCache_t s_kCache[4];

static int64_t rateDynamicsKCached(uint8_t slot, uint32_t percent,
                                   uint32_t dtUs)
{
    rateDynamicsKCache_t *entry = &s_kCache[slot];

    if (!entry->valid || entry->dtUs != dtUs ||
        entry->percent != percent) {
        entry->dtUs = dtUs;
        entry->percent = percent;
        entry->kQ32 = rateDynamicsKQ32(percent, dtUs);
        entry->valid = true;
    }
    return entry->kQ32;
}

/*
 * (coef/500) * value * k, the official "inverse*...*calculateK()" /
 * "percent*...*calculateK()" product: the stick weight is the exact fraction
 * coef/500, so only one division is needed before k is applied.
 */
static int64_t rateDynamicsWeightedQ32(int64_t valueQ32, int32_t coef,
                                       int64_t kQ32)
{
    int64_t scaled =
        fcDivS64U32(valueQ32 * (int64_t)coef, RATE_DYNAMICS_PERCENT_SCALE);
    int64_t hi = kQ32 >> 16;
    int64_t lo = kQ32 & 0xFFFF;

    return (scaled * hi) / 65536 + (scaled * lo) / RATE_DYNAMICS_Q32_ONE;
}

static q16_t rateDynamicsQ32ToQ16(int64_t valueQ32)
{
    if (valueQ32 >= 0) {
        return (q16_t)((valueQ32 + Q16_ONE / 2) / Q16_ONE);
    }
    return (q16_t)((valueQ32 - Q16_ONE / 2) / Q16_ONE);
}

void rateDynamicsReset(void)
{
    for (uint8_t axis = 0; axis < RATE_DYNAMICS_AXIS_COUNT; ++axis) {
        s_iterm[axis] = 0;
        s_lastRcCommandData[axis] = 0;
    }
}

q16_t rateDynamicsGetIterm(uint8_t axis)
{
    if (axis >= RATE_DYNAMICS_AXIS_COUNT) {
        return 0;
    }
    return rateDynamicsQ32ToQ16(s_iterm[axis]);
}

q16_t rateDynamicsGetLastCommand(uint8_t axis)
{
    if (axis >= RATE_DYNAMICS_AXIS_COUNT) {
        return 0;
    }
    return rateDynamicsQ32ToQ16(s_lastRcCommandData[axis]);
}

FC_HOT_CODE q16_t rateDynamicsApply(int32_t rcCommand, uint8_t axis, uint32_t dtUs)
{
    const controlRateConfig_t *profile = controlRateProfileActive();
    int64_t rcQ32;
    int32_t absRc;
    int64_t ptermQ32;
    int64_t errorQ32;
    int64_t rcOutQ32;
    int64_t deltaQ32;

    if (axis >= RATE_DYNAMICS_AXIS_COUNT) {
        return (q16_t)(rcCommand * Q16_ONE);
    }
    if (profile->rateDynamics.sensitivityCenter == 100U &&
        profile->rateDynamics.sensitivityEnd == 100U &&
        profile->rateDynamics.weightCenter == 0U &&
        profile->rateDynamics.weightEnd == 0U) {
        return (q16_t)(rcCommand * Q16_ONE);
    }

    absRc = rcCommand < 0 ? -rcCommand : rcCommand;
    rcQ32 = (int64_t)rcCommand * RATE_DYNAMICS_Q32_ONE;

    ptermQ32 = rateDynamicsRatioQ32(
        (int64_t)rcCommand *
            ((int64_t)(RATE_DYNAMICS_PERCENT_SCALE - absRc) *
                 profile->rateDynamics.sensitivityCenter +
             (int64_t)absRc * profile->rateDynamics.sensitivityEnd),
        (int64_t)RATE_DYNAMICS_PERCENT_SCALE * 100);

    errorQ32 = rcQ32 - ptermQ32 - s_iterm[axis];

    deltaQ32 =
        rateDynamicsWeightedQ32(
            errorQ32, RATE_DYNAMICS_PERCENT_SCALE - absRc,
            rateDynamicsKCached(0, profile->rateDynamics.correctionCenter, dtUs)) +
        rateDynamicsWeightedQ32(
            errorQ32, absRc,
            rateDynamicsKCached(1, profile->rateDynamics.correctionEnd, dtUs));
    s_iterm[axis] += deltaQ32;

    rcOutQ32 = ptermQ32 + s_iterm[axis];

    deltaQ32 =
        rateDynamicsWeightedQ32(
            s_lastRcCommandData[axis] - rcOutQ32,
            RATE_DYNAMICS_PERCENT_SCALE - absRc,
            rateDynamicsKCached(2, profile->rateDynamics.weightCenter, dtUs)) +
        rateDynamicsWeightedQ32(
            s_lastRcCommandData[axis] - rcOutQ32, absRc,
            rateDynamicsKCached(3, profile->rateDynamics.weightEnd, dtUs));
    rcOutQ32 += deltaQ32;
    s_lastRcCommandData[axis] = rcOutQ32;

    return rateDynamicsQ32ToQ16(rcOutQ32);
}
