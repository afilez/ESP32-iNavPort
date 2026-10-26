/*
 * M1 - attitude math helpers implemented with F1 primitives only.
 */
#include "attitude_math.h"

#include <limits.h>

#define CDEG_FULL_TURN 36000L
#define CDEG_HALF_TURN 18000L

static int32_t wrapModFullTurn(int32_t cdeg)
{
    int32_t r = (int32_t)((int64_t)cdeg % CDEG_FULL_TURN);

    if (r < 0) {
        r += CDEG_FULL_TURN;
    }
    return r;
}

static q15_t satQ15(int32_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)v;
}

int32_t cdegWrap180(int32_t cdeg)
{
    int32_t r = wrapModFullTurn(cdeg);

    return (r >= CDEG_HALF_TURN) ? r - CDEG_FULL_TURN : r;
}

int32_t cdegWrap360(int32_t cdeg)
{
    return wrapModFullTurn(cdeg);
}

q15_t q15Lpf(q15_t state, q15_t input, q15_t alpha)
{
    q15_t a = q15Clamp(alpha, 0, INT16_MAX);
    int32_t diff;

    if (a == INT16_MAX) {
        return input;
    }
    diff = (int32_t)input - (int32_t)state;
    return satQ15((int32_t)state + q15Mul(a, satQ15(diff)));
}

q15_t q15RateLimit(q15_t prev, q15_t target, q15_t maxDelta)
{
    int32_t limit = (maxDelta < 0) ? 0 : (int32_t)maxDelta;
    int32_t delta = (int32_t)target - (int32_t)prev;

    if (delta > limit) {
        delta = limit;
    } else if (delta < -limit) {
        delta = -limit;
    }
    return satQ15((int32_t)prev + delta);
}
