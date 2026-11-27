/*
 * Fixed-point core implementation.
 *
 * Transcendental functions that libfixmath cannot evaluate to the accuracy
 * required by the F1 gate are implemented here with integer arithmetic:
 * sin/cos use a degree-8 polynomial after octant reduction, atan2 uses
 * CORDIC. Roots use an exact bit-by-bit integer square root.
 */
#include "fixed.h"

#include "platform.h"

#include <limits.h>

#include "fix16.h"
#include "div64.h"

static q15_t satQ15(int64_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)v;
}

static int32_t satI32(int64_t v)
{
    if (v > INT32_MAX) {
        return INT32_MAX;
    }
    if (v < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)v;
}

static uint64_t isqrt64(uint64_t x)
{
    uint64_t res = 0;
    uint64_t bit = (uint64_t)1 << 62;

    while (bit > x) {
        bit >>= 2;
    }
    while (bit != 0) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

q15_t q15Mul(q15_t a, q15_t b)
{
    return satQ15(((int32_t)a * (int32_t)b + 0x4000) >> 15);
}

q15_t q15Mac(q15_t acc, q15_t a, q15_t b)
{
    return satQ15((int32_t)acc + (int32_t)q15Mul(a, b));
}

q15_t q15Div(q15_t a, q15_t b)
{
    if (b == 0) {
        return 0;
    }
    int negative = ((a < 0) != (b < 0));
    uint64_t ua = (a < 0) ? (uint64_t)(-(int64_t)a) : (uint64_t)a;
    uint64_t ub = (b < 0) ? (uint64_t)(-(int64_t)b) : (uint64_t)b;
    uint64_t q = ((ua << 15) + (ub >> 1)) / ub;
    int64_t r = negative ? -(int64_t)q : (int64_t)q;
    return satQ15(r);
}

q16_t q16Mul(q16_t a, q16_t b)
{
    return satI32(((int64_t)a * b + 0x8000) >> 16);
}

q16_t q16Div(q16_t a, q16_t b)
{
    if (b == 0) {
        return 0;
    }
    int negative = ((a < 0) != (b < 0));
    uint64_t ua = (a < 0) ? (uint64_t)(-(int64_t)a) : (uint64_t)a;
    uint64_t ub = (b < 0) ? (uint64_t)(-(int64_t)b) : (uint64_t)b;
    uint64_t q = ((ua << 16) + (ub >> 1)) / ub;
    int64_t r = negative ? -(int64_t)q : (int64_t)q;
    return satI32(r);
}

q30_t q30Mul(q30_t a, q30_t b)
{
    return satI32(((int64_t)a * b + (1 << 29)) >> 30);
}

q30_t q30Div(q30_t a, q30_t b)
{
    if (b == 0) {
        return 0;
    }
    int negative = ((a < 0) != (b < 0));
    uint64_t ua = (a < 0) ? (uint64_t)(-(int64_t)a) : (uint64_t)a;
    uint64_t ub = (b < 0) ? (uint64_t)(-(int64_t)b) : (uint64_t)b;
    uint64_t q = ((ua << 30) + (ub >> 1)) / ub;
    int64_t r = negative ? -(int64_t)q : (int64_t)q;
    return satI32(r);
}

q30_t q30MulQ16(q30_t a, q16_t b)
{
    return satI32(((int64_t)a * b + 0x8000) >> 16);
}

q30_t q30MulQ15(q30_t a, q15_t b)
{
    return satI32(((int64_t)a * b + 0x4000) >> 15);
}

q16_t q16MulQ15(q16_t a, q15_t b)
{
    return satI32(((int64_t)a * b + 0x4000) >> 15);
}

FC_HOT_CODE q15_t q15FromRat(int32_t num, int32_t den)
{
    if (den == 0) {
        return 0;
    }
    int negative = ((num < 0) != (den < 0));
    uint64_t un = (num < 0) ? (uint64_t)(-(int64_t)num) : (uint64_t)num;
    uint64_t ud = (den < 0) ? (uint64_t)(-(int64_t)den) : (uint64_t)den;
    uint64_t q;

    /* Mahony and the magnetometer drivers pass Q15 magnitudes, so the
     * denominator is <= 0x10000; fcDivU64U32 then uses four 32-bit divides
     * instead of __udivdi3.  A larger denominator is not on the 250 Hz path. */
    if (ud <= 0x10000U) {
        q = fcDivU64U32((un << 15) + (ud >> 1), (uint32_t)ud);
    } else {
        q = ((un << 15) + (ud >> 1)) / ud;
    }
    int64_t r = negative ? -(int64_t)q : (int64_t)q;
    return satQ15(r);
}

q15_t q15Clamp(q15_t v, q15_t lo, q15_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

q16_t q16Clamp(q16_t v, q16_t lo, q16_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

q30_t q30Clamp(q30_t v, q30_t lo, q30_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

q15_t q15Abs(q15_t v)
{
    return (v == INT16_MIN) ? INT16_MAX : (q15_t)((v < 0) ? -v : v);
}

q30_t q30Abs(q30_t v)
{
    return (v == INT32_MIN) ? INT32_MAX : ((v < 0) ? -v : v);
}

q15_t q15Sqrt(q15_t x)
{
    if (x <= 0) {
        return 0;
    }
    int32_t r = fix16_sqrt((int32_t)x << 1);
    return satQ15(((int64_t)r + 1) >> 1);
}

q16_t q16Sqrt(q16_t x)
{
    if (x <= 0) {
        return 0;
    }
    return fix16_sqrt(x);
}

q30_t q30SqrtFromSq(uint64_t sq)
{
    if (sq == 0) {
        return 0;
    }
    uint64_t limit = (uint64_t)1 << 62;
    if (sq >= limit) {
        return INT32_MAX;
    }
    return (q30_t)isqrt64(sq);
}

int32_t sqrtI64(int64_t x)
{
    if (x <= 0) {
        return 0;
    }
    uint64_t r = isqrt64((uint64_t)x);
    return (r > (uint64_t)INT32_MAX) ? INT32_MAX : (int32_t)r;
}

rad_t radWrapPi(rad_t angle)
{
    int32_t r = angle % RAD_2PI;
    if (r >= RAD_PI) {
        r -= RAD_2PI;
    }
    if (r < -RAD_PI) {
        r += RAD_2PI;
    }
    if (r >= RAD_PI) {
        r = -RAD_PI;
    }
    return r;
}

/* Q30 reciprocals of the polynomial denominators: 2^30/6, /120, /5040,
 * /362880, /2, /24, /720, /40320. Each replaces an int64 divide that called
 * __divdi3 (performance-audit section 3.3); the terms are non-negative, so
 * the shift truncates like the original division. */
#define RAD_SIN_X2_DIV_6_Q30      178956971LL
#define RAD_SIN_X4_DIV_120_Q30     8947849LL
#define RAD_SIN_X6_DIV_5040_Q30     213044LL
#define RAD_SIN_X8_DIV_362880_Q30     2959LL
#define RAD_COS_X2_DIV_2_Q30     536870912LL
#define RAD_COS_X4_DIV_24_Q30     44739243LL
#define RAD_COS_X6_DIV_720_Q30     1491308LL
#define RAD_COS_X8_DIV_40320_Q30     26631LL

FC_HOT_CODE void radSinCosQ30(rad_t angle, int32_t *s, int32_t *c)
{
    int32_t a = radWrapPi(angle);
    int negateSin = 0;
    int negateCos = 0;
    int swap = 0;

    if (a < 0) {
        a = -a;
        negateSin = 1;
    }
    if (a > RAD_PI / 2) {
        a = RAD_PI - a;
        negateCos = 1;
    }
    if (a > RAD_PI / 4) {
        a = RAD_PI / 2 - a;
        swap = 1;
    }

    int64_t x = (int64_t)a << 14;
    int64_t x2 = (x * x) >> 30;
    int64_t x4 = (x2 * x2) >> 30;
    int64_t x6 = (x4 * x2) >> 30;
    int64_t x8 = (x6 * x2) >> 30;
    int64_t sinPoly = (int64_t)Q30_ONE -
                      (x2 * RAD_SIN_X2_DIV_6_Q30 >> 30) +
                      (x4 * RAD_SIN_X4_DIV_120_Q30 >> 30) -
                      (x6 * RAD_SIN_X6_DIV_5040_Q30 >> 30) +
                      (x8 * RAD_SIN_X8_DIV_362880_Q30 >> 30);
    int64_t cosPoly = (int64_t)Q30_ONE -
                      (x2 * RAD_COS_X2_DIV_2_Q30 >> 30) +
                      (x4 * RAD_COS_X4_DIV_24_Q30 >> 30) -
                      (x6 * RAD_COS_X6_DIV_720_Q30 >> 30) +
                      (x8 * RAD_COS_X8_DIV_40320_Q30 >> 30);
    int64_t sinX = (x * sinPoly + (1 << 29)) >> 30;
    int64_t cosX = cosPoly;

    int64_t sv = swap ? cosX : sinX;
    int64_t cv = swap ? sinX : cosX;
    if (negateSin) {
        sv = -sv;
    }
    if (negateCos) {
        cv = -cv;
    }

    *s = (int32_t)sv;
    *c = (int32_t)cv;
}

void radSinCos(rad_t angle, q15_t *s, q15_t *c)
{
    int32_t sv;
    int32_t cv;

    radSinCosQ30(angle, &sv, &cv);
    *s = satQ15(((int64_t)sv + (1 << 14)) >> 15);
    *c = satQ15(((int64_t)cv + (1 << 14)) >> 15);
}

static const int32_t ATAN_Q30[20] FC_HOT_RODATA = {
    843314857, 497837829, 263043837, 133525159, 67021687,
    33543516, 16775851, 8388437, 4194283, 2097149,
    1048576, 524288, 262144, 131072, 65536,
    32768, 16384, 8192, 4096, 2048,
};

FC_HOT_CODE rad_t radAtan2(q15_t y, q15_t x)
{
    if (x == 0 && y == 0) {
        return 0;
    }
    if (y == 0) {
        return (x > 0) ? 0 : RAD_PI;
    }

    int64_t xr = (int64_t)x << 15;
    int64_t yr = (int64_t)y << 15;
    int64_t z = 0;

    if (xr < 0) {
        xr = -xr;
        yr = -yr;
        z = (y >= 0) ? RAD_PI_Q30 : -RAD_PI_Q30;
    }

    for (int i = 0; i < 20; i++) {
        int64_t xd = xr >> i;
        int64_t yd = yr >> i;
        if (yr > 0) {
            xr += yd;
            yr -= xd;
            z += ATAN_Q30[i];
        } else {
            xr -= yd;
            yr += xd;
            z -= ATAN_Q30[i];
        }
    }

    return satI32((z + (1 << 13)) >> 14);
}

rad_t cdegToRad(int32_t cdeg)
{
    int64_t num = (int64_t)cdeg * DEG_TO_RAD_Q16;
    int64_t r = (num >= 0) ? ((num + 50) / 100) : ((num - 50) / 100);
    if (r > RAD_PI) {
        r = RAD_PI;
    } else if (r < -RAD_PI) {
        r = -RAD_PI;
    }
    return (rad_t)r;
}

int32_t radToCdeg(rad_t angle)
{
    int64_t num = (int64_t)angle * (int64_t)RAD_TO_DEG_Q16 * 100;
    int64_t r = (num >= 0) ? ((num + 2147483648LL) / 4294967296LL)
                           : ((num - 2147483648LL) / 4294967296LL);
    if (r > 3276800) {
        r = 3276800;
    } else if (r < -3276800) {
        r = -3276800;
    }
    return (int32_t)r;
}

static q15_t q60ToQ15(int64_t v)
{
    return satQ15((v + ((int64_t)1 << 44)) >> 45);
}

FC_HOT_CODE void q30Normalize(q30_t *w, q30_t *x, q30_t *y, q30_t *z)
{
    uint64_t sq = 0;
    uint64_t terms[4];
    int32_t values[4] = { *w, *x, *y, *z };

    for (int i = 0; i < 4; i++) {
        terms[i] = (uint64_t)((int64_t)values[i] * values[i]);
        sq = (sq > ~(uint64_t)0 - terms[i]) ? ~(uint64_t)0 : sq + terms[i];
    }

    if (sq == 0) {
        *w = Q30_ONE;
        *x = 0;
        *y = 0;
        *z = 0;
        return;
    }

    uint64_t n = isqrt64(sq);
    if (n == 0) {
        *w = Q30_ONE;
        *x = 0;
        *y = 0;
        *z = 0;
        return;
    }

    {
        /* One hoisted reciprocal instead of four 64-bit divisions.  For a
         * component |v| <= n, v * inv <= n * (2^62/n) = 2^62, so the 64-bit
         * product cannot overflow; the Q32 shift keeps sub-LSB accuracy. */
        uint64_t inv = (((uint64_t)1 << 62) + (n >> 1)) / n;

        for (int i = 0; i < 4; i++) {
            uint64_t mag = values[i] < 0
                               ? (uint64_t)(-(int64_t)values[i])
                               : (uint64_t)values[i];
            uint64_t q = (mag * inv + ((uint64_t)1 << 31)) >> 32;

            values[i] = satI32(values[i] < 0 ? -(int64_t)q : (int64_t)q);
        }
    }

    *w = values[0];
    *x = values[1];
    *y = values[2];
    *z = values[3];
}

int32_t q30ToRollCdeg(q30_t w, q30_t x, q30_t y, q30_t z)
{
    int64_t num = (int64_t)w * x + (int64_t)y * z;
    int64_t den = (int64_t)w * w - (int64_t)x * x - (int64_t)y * y + (int64_t)z * z;
    q15_t ny = q60ToQ15(num << 1);
    q15_t nx = q60ToQ15(den);
    return radToCdeg(radAtan2(ny, nx));
}

int32_t q30ToPitchCdeg(q30_t w, q30_t x, q30_t y, q30_t z)
{
    int64_t sinPitch = (int64_t)w * y - (int64_t)z * x;
    int64_t sinQ30 = sinPitch >> 29;
    if (sinQ30 > Q30_ONE) {
        sinQ30 = Q30_ONE;
    } else if (sinQ30 < -Q30_ONE) {
        sinQ30 = -Q30_ONE;
    }
    int64_t cosSq = (int64_t)Q30_ONE * Q30_ONE - sinQ30 * sinQ30;
    q30_t cosQ30 = q30SqrtFromSq((uint64_t)cosSq);
    q15_t sinQ15 = (q15_t)((sinQ30 >= Q30_ONE) ? 32767 : (sinQ30 >> 15));
    q15_t cosQ15 = (q15_t)((cosQ30 >= Q30_ONE) ? 32767 : (cosQ30 >> 15));
    int32_t cdeg = radToCdeg(radAtan2(sinQ15, cosQ15));
    if (cdeg > 8999) {
        cdeg = 8999;
    } else if (cdeg < -8999) {
        cdeg = -8999;
    }
    return cdeg;
}

int32_t q30ToYawCdeg(q30_t w, q30_t x, q30_t y, q30_t z)
{
    int64_t num = (int64_t)w * z + (int64_t)x * y;
    int64_t den = (int64_t)w * w + (int64_t)x * x - (int64_t)y * y - (int64_t)z * z;
    q15_t ny = q60ToQ15(num << 1);
    q15_t nx = q60ToQ15(den);
    /*
     * iNav flight/imu.c:568 computes yaw = -atan2(rMat[1][0], rMat[0][0])
     * (compass heading, clockwise positive).  The atan2 term above is
     * +atan2(rMat[1][0], rMat[0][0]), so negate it to match iNav.
     */
    return -radToCdeg(radAtan2(ny, nx));
}
