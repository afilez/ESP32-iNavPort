/*
 * RC stick curves, ported from iNav 7.1.0-RC1 (see rc_curves.h for provenance).
 *
 * rcLookup keeps iNav's arithmetic exact: the float form is
 *
 *   lrintf((2500 + expo * (x^2/10000 - 25)) * (x/100) / 25)
 *
 * which reduces to the integer quotient below over a denominator of 25000000.
 * lrintf rounds ties to even, so the integer division does the same; a plain
 * +/-0.5 round would answer 63 for rcLookup(250, 100) where iNav answers 62.
 * The whole +-500 x expo 0..100 domain was compared against a host build of
 * iNav's own rc_curves.c with zero mismatches.
 */
#include "rc_curves.h"

#include <stdbool.h>

#define RC_STICK_RANGE      500
#define RC_STICK_CENTRE_US  1500
#define RC_LOOKUP_DENOM     25000000LL

static int64_t rcDivideHalfEven(int64_t numerator, int64_t denominator)
{
    bool negative = numerator < 0;
    int64_t magnitude = negative ? -numerator : numerator;
    int64_t quotient = magnitude / denominator;
    int64_t remainder = magnitude % denominator;

    if (remainder * 2 > denominator ||
        (remainder * 2 == denominator && (quotient & 1) != 0)) {
        quotient++;
    }
    return negative ? -quotient : quotient;
}

int16_t rcLookup(int32_t x, uint8_t expo8)
{
    int64_t numerator = (RC_LOOKUP_DENOM +
                         (int64_t)expo8 * ((int64_t)x * x -
                                            (int64_t)RC_STICK_RANGE *
                                                RC_STICK_RANGE)) * x;

    return (int16_t)rcDivideHalfEven(numerator, RC_LOOKUP_DENOM);
}

int32_t scaleRange(int32_t x, int32_t srcMin, int32_t srcMax, int32_t dstMin,
                   int32_t dstMax)
{
    int64_t a = ((int64_t)dstMax - dstMin) * ((int64_t)x - srcMin);
    int64_t b = (int64_t)srcMax - srcMin;

    return (int32_t)(a / b + dstMin);
}

q16_t scaleRangef(q16_t x, q16_t srcMin, q16_t srcMax, q16_t dstMin,
                  q16_t dstMax)
{
    int64_t a = ((int64_t)dstMax - dstMin) * ((int64_t)x - srcMin);
    int64_t b = (int64_t)srcMax - srcMin;

    return (q16_t)(a / b + dstMin);
}

int32_t applyDeadbandRescaled(int32_t value, int32_t deadband, int32_t min,
                              int32_t max)
{
    int32_t magnitude = value < 0 ? -value : value;

    if (magnitude < deadband) {
        return 0;
    }
    if (value > 0) {
        return scaleRange(value - deadband, 0, max - deadband, 0, max);
    }
    if (value < 0) {
        return scaleRange(value + deadband, min + deadband, 0, min, 0);
    }
    return value;
}

int16_t getAxisRcCommand(int16_t raw, int16_t expo8, int16_t deadband)
{
    int32_t stick = (int32_t)raw - RC_STICK_CENTRE_US;

    if (stick < -RC_STICK_RANGE) {
        stick = -RC_STICK_RANGE;
    } else if (stick > RC_STICK_RANGE) {
        stick = RC_STICK_RANGE;
    }
    stick = applyDeadbandRescaled(stick, deadband, -RC_STICK_RANGE,
                                  RC_STICK_RANGE);
    return rcLookup(stick, (uint8_t)expo8);
}
