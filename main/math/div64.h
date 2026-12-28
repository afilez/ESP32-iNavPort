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

/*
 * Exact signed 32-bit division by a compile-time constant:
 *   quotient = (magic * |value|) >> shift
 * with the sign restored afterwards so truncation matches C `/`.
 * Each magic/shift pair below is exact for every |value| <= 2^31:
 * magic = ceil(2^shift / divisor) and the accumulated error is below
 * 2^shift across the full 32-bit magnitude range.
 */
static inline int32_t fcDivS32Const(int32_t value, uint32_t magic, uint8_t shift)
{
    uint32_t magnitude = value < 0
                             ? (uint32_t)(-(int64_t)value)
                             : (uint32_t)value;
    uint32_t quotient =
        (uint32_t)(((uint64_t)magnitude * (uint64_t)magic) >> shift);

    if (value < 0) {
        return (int32_t)(0u - quotient);
    }
    return (int32_t)quotient;
}

/* Signed round-half-away-from-zero division by 2^shift (shift >= 1). */
static inline int32_t fcDivRoundS32Pow2(int32_t value, uint8_t shift)
{
    uint32_t magnitude = value < 0
                             ? (uint32_t)(-(int64_t)value)
                             : (uint32_t)value;
    uint32_t quotient =
        (magnitude + ((uint32_t)1u << (shift - 1u))) >> shift;

    if (value < 0) {
        return (int32_t)(0u - quotient);
    }
    return (int32_t)quotient;
}

/* Constant-division wrappers for the hot-path divisors in the validated
 * table above.  Callers use these instead of repeating magic numbers. */
static inline int32_t fcDivS32By10(int32_t value)
{
    return fcDivS32Const(value, 0x66666667u, 34u);
}

static inline int32_t fcDivS32By50(int32_t value)
{
    return fcDivS32Const(value, 0x51eb851fu, 36u);
}

static inline int32_t fcDivS32By100(int32_t value)
{
    return fcDivS32Const(value, 0x51eb851fu, 37u);
}

static inline int32_t fcDivS32By250(int32_t value)
{
    return fcDivS32Const(value, 0x10624dd3u, 36u);
}

static inline int32_t fcDivS32By800(int32_t value)
{
    return fcDivS32Const(value, 0x51eb851fu, 40u);
}

static inline int32_t fcDivS32By1000(int32_t value)
{
    return fcDivS32Const(value, 0x10624dd3u, 38u);
}

static inline int32_t fcDivS32By10000(int32_t value)
{
    return fcDivS32Const(value, 0x68db8badu, 44u);
}

static inline int32_t fcDivS32By10000000(int32_t value)
{
    return fcDivS32Const(value, 0x6b5fca6bu, 54u);
}

static inline int32_t fcDivS32By49(int32_t value)
{
    return fcDivS32Const(value, 0x5397829du, 36u);
}

static inline int32_t fcDivS32By15625(int32_t value)
{
    return fcDivS32Const(value, 0x431bde83u, 44u);
}

static inline int32_t fcDivS32By2048(int32_t value)
{
    return fcDivS32Const(value, 1u, 11u);
}

static inline int32_t fcDivS32By32768(int32_t value)
{
    return fcDivS32Const(value, 1u, 15u);
}

static inline int32_t fcDivS32By20(int32_t value)
{
    return fcDivS32Const(value, 0x66666667u, 35u);
}

static inline int32_t fcDivS32By36000(int32_t value)
{
    return fcDivS32Const(value, 0x7482296bu, 46u);
}

static inline int32_t fcDivS32By16000(int32_t value)
{
    return fcDivS32Const(value, 0x10624dd3u, 42u);
}

static inline int32_t fcDivS32By32000(int32_t value)
{
    return fcDivS32Const(value, 0x10624dd3u, 43u);
}

static inline int32_t fcDivS32By32767(int32_t value)
{
    return fcDivS32Const(value, 0x80010003u, 46u);
}
