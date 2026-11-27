/*
 * 64/32 division without __divdi3 / __udivdi3.
 *
 * The RISC-V -O2 build does not expand int64_t / constant or int64_t /
 * int32_t into magic multiplies; every such expression calls the libgcc
 * 64-bit divide. The 100/250 Hz paths therefore use these bounded helpers
 * (docs/fc/performance-audit.md section 3.3).
 *
 * The divisor must fit uint32_t. A divisor <= 0x10000 uses four 16-bit limbs
 * (four 32-bit hardware divides); larger divisors fall back to a bitwise long
 * division that never calls the library. Callers only pass bounded
 * denominators, so the quotient always fits int64_t.
 */
#pragma once

#include <stdint.h>

static inline uint64_t fcDivU64U32(uint64_t numerator, uint32_t denominator)
{
    uint64_t quotient = 0;
    uint32_t remainder = 0;

    if (denominator == 0U) {
        return 0;
    }

    if (denominator <= 0x10000U) {
        for (int shift = 48; shift >= 0; shift -= 16) {
            uint32_t chunk =
                (remainder << 16) | (uint32_t)((numerator >> shift) & 0xFFFFU);

            quotient = (quotient << 16) | (chunk / denominator);
            remainder = chunk % denominator;
        }
        return quotient;
    }

    {
        uint64_t wideRemainder = 0;

        for (int bit = 63; bit >= 0; bit--) {
            wideRemainder = (wideRemainder << 1) |
                            ((numerator >> bit) & 1U);
            if (wideRemainder >= denominator) {
                wideRemainder -= denominator;
                quotient |= (uint64_t)1 << bit;
            }
        }
    }
    return quotient;
}

/* Truncating signed division, matching C's `/` on non-negative and negative
 * operands. */
static inline int64_t fcDivS64U32(int64_t numerator, uint32_t denominator)
{
    uint64_t magnitude;

    if (denominator == 0U) {
        return 0;
    }
    if (numerator >= 0) {
        return (int64_t)fcDivU64U32((uint64_t)numerator, denominator);
    }
    magnitude = (uint64_t)(-(numerator + 1)) + 1U;
    return -(int64_t)fcDivU64U32(magnitude, denominator);
}

/* round-half-away-from-zero, matching altDivRoundS64()'s original form. */
static inline int64_t fcDivRoundS64U32(int64_t numerator, uint32_t denominator)
{
    uint64_t magnitude;
    uint64_t quotient;

    if (denominator == 0U) {
        return 0;
    }
    if (numerator >= 0) {
        magnitude = (uint64_t)numerator;
    } else {
        magnitude = (uint64_t)(-(numerator + 1)) + 1U;
    }
    quotient = fcDivU64U32(magnitude + denominator / 2U, denominator);
    return numerator >= 0 ? (int64_t)quotient : -(int64_t)quotient;
}

/* Q16.16 -> integer with C truncation, without a 64-bit divide. */
static inline int32_t fcQ16ToInt(int32_t value)
{
    if (value >= 0) {
        return value >> 16;
    }
    return -(int32_t)((uint32_t)(-(int64_t)value) >> 16);
}
