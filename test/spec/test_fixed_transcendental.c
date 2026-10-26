#include "unity.h"
#include "fixed.h"
#include "fixed_ref.h"

#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

static uint32_t s_rng = 0x9E3779B9u;

static uint32_t rnd(void)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return s_rng;
}

static uint64_t rnd64(void)
{
    return ((uint64_t)rnd() << 32) | rnd();
}

static void assertNear(double got, double want, double tol, const char *what)
{
    char msg[160];
    if (floatRefDiff(got, want) > tol) {
        snprintf(msg, sizeof(msg), "%s got %.6f want %.6f", what, got, want);
        TEST_FAIL_MESSAGE(msg);
    }
}

static double wrapDiff(double got, double want)
{
    return floatRefWrapDiffRad(got / 65536.0, want / 65536.0) * 65536.0;
}

static void test_q15_sqrt_exhaustive(void)
{
    for (int x = 0; x < 32768; x++) {
        double want = floor(sqrt((double)x * 32768.0));
        assertNear((double)q15Sqrt((q15_t)x), want, 1.0, "q15Sqrt");
    }
    TEST_ASSERT_EQUAL_INT16(0, q15Sqrt(-1));
    TEST_ASSERT_EQUAL_INT16(0, q15Sqrt(INT16_MIN));
}

static void test_q16_sqrt_exhaustive(void)
{
    for (int x = 0; x < 32768; x++) {
        double want = floor(sqrt((double)x * 65536.0));
        assertNear((double)q16Sqrt((q16_t)x), want, 1.0, "q16Sqrt");
    }
    TEST_ASSERT_EQUAL_INT32(0, q16Sqrt(-1));
    assertNear((double)q16Sqrt(65536), 65536.0, 1.0, "q16Sqrt one");
}

static void test_q30_sqrt_random(void)
{
    const uint64_t mask = ((uint64_t)1 << 62) - 1u;

    TEST_ASSERT_EQUAL_INT32(0, q30SqrtFromSq(0));
    assertNear((double)q30SqrtFromSq((uint64_t)1 << 60), 1073741824.0, 1.0, "q30Sqrt one");

    for (int i = 0; i < 1000000; i++) {
        uint64_t sq = rnd64() & mask;
        double want = floor(sqrt((double)sq));
        assertNear((double)q30SqrtFromSq(sq), want, 1.0, "q30SqrtFromSq");
    }
}

static void test_sqrt_i64_random(void)
{
    const uint64_t mask = ((uint64_t)1 << 62) - 1u;

    TEST_ASSERT_EQUAL_INT32(0, sqrtI64(-1));
    for (int i = 0; i < 1000000; i++) {
        int64_t x = (int64_t)(rnd64() & mask);
        int64_t r = sqrtI64(x);
        TEST_ASSERT_TRUE(r >= 0);
        TEST_ASSERT_TRUE((uint64_t)r * (uint64_t)r <= (uint64_t)x);
        TEST_ASSERT_TRUE(((uint64_t)r + 1u) * ((uint64_t)r + 1u) > (uint64_t)x);
    }
}

static void test_trig_identity(void)
{
    for (int i = 0; i < 4096; i++) {
        rad_t angle = (rad_t)(-RAD_PI + (int32_t)((int64_t)i * 2 * RAD_PI / 4096));
        double rad = fixedRefQ16(angle);
        q15_t s;
        q15_t c;
        radSinCos(angle, &s, &c);
        assertNear((double)s, fixedRefRound(sin(rad) * 32768.0), 2.0, "sin");
        assertNear((double)c, fixedRefRound(cos(rad) * 32768.0), 2.0, "cos");
        double identity = (double)s * s + (double)c * c;
        assertNear(identity, 1073741824.0, 131072.0, "sin2+cos2");
    }
}

static void test_atan2_axes_and_quadrants(void)
{
    assertNear((double)radAtan2(0, 0), 0.0, 1.0, "atan2 origin");
    assertNear((double)radAtan2(32767, 0), 102943.0, 1.0, "atan2 +y");
    assertNear((double)radAtan2(-32767, 0), -102943.0, 1.0, "atan2 -y");
    assertNear((double)radAtan2(0, 32767), 0.0, 1.0, "atan2 +x");
    assertNear((double)radAtan2(0, -32767), 205887.0, 1.0, "atan2 -x");
    assertNear((double)radAtan2(32767, 32767), 51472.0, 1.0, "atan2 q1");
    assertNear((double)radAtan2(32767, -32767), 154415.0, 1.0, "atan2 q2");
    assertNear((double)radAtan2(-32767, -32767), -154415.0, 1.0, "atan2 q3");
    assertNear((double)radAtan2(-32767, 32767), -51472.0, 1.0, "atan2 q4");
}

static void test_atan2_random(void)
{
    for (int i = 0; i < 1000000; i++) {
        q15_t y = (q15_t)(rnd() & 0xFFFFu);
        q15_t x = (q15_t)(rnd() & 0xFFFFu);
        if (x == 0 && y == 0) {
            continue;
        }
        double want = atan2(fixedRefQ15(y), fixedRefQ15(x)) * 65536.0;
        double got = (double)radAtan2(y, x);
        assertNear(wrapDiff(got, want), 0.0, 1.0, "atan2 random");
    }
}

static void test_rad_wrap(void)
{
    static const rad_t cases[] = {
        0, RAD_PI, -RAD_PI, RAD_PI - 1, -RAD_PI + 1,
        RAD_2PI, -RAD_2PI, INT32_MAX, INT32_MIN, 12345678, -12345678,
    };

    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        rad_t r = radWrapPi(cases[i]);
        TEST_ASSERT_TRUE(r >= -RAD_PI);
        TEST_ASSERT_TRUE(r < RAD_PI);
        double w = fmod((double)cases[i], 411775.0);
        if (w >= 205887.0) {
            w -= 411775.0;
        }
        if (w < -205887.0) {
            w += 411775.0;
        }
        if (w >= 205887.0) {
            w = -205887.0;
        }
        assertNear((double)r, w, 0.0, "radWrapPi");
    }
    TEST_ASSERT_EQUAL_INT32(-RAD_PI, radWrapPi(RAD_PI));

    for (int i = 0; i < 1000000; i++) {
        rad_t a = (rad_t)rnd();
        rad_t r = radWrapPi(a);
        TEST_ASSERT_TRUE(r >= -RAD_PI);
        TEST_ASSERT_TRUE(r < RAD_PI);
    }
}

static void test_cdeg_conversion(void)
{
    for (int cdeg = -18000; cdeg <= 18000; cdeg += 7) {
        double want = (double)cdeg / 100.0 * M_PI / 180.0 * 65536.0;
        assertNear((double)cdegToRad(cdeg), want, 40.0, "cdegToRad");
    }
    for (int rad = -RAD_PI; rad <= RAD_PI; rad += 137) {
        double want = fixedRefQ16(rad) * 180.0 / M_PI * 100.0;
        assertNear((double)radToCdeg(rad), want, 2.0, "radToCdeg");
    }
    for (int cdeg = -18000; cdeg <= 18000; cdeg += 31) {
        assertNear((double)radToCdeg(cdegToRad(cdeg)), (double)cdeg, 4.0, "cdeg roundtrip");
    }
    TEST_ASSERT_EQUAL_INT32(205887, cdegToRad(18000));
    TEST_ASSERT_EQUAL_INT32(18000, radToCdeg(RAD_PI));
}

void setUp(void)
{
}

void tearDown(void)
{
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_q15_sqrt_exhaustive);
    RUN_TEST(test_q16_sqrt_exhaustive);
    RUN_TEST(test_q30_sqrt_random);
    RUN_TEST(test_sqrt_i64_random);
    RUN_TEST(test_trig_identity);
    RUN_TEST(test_atan2_axes_and_quadrants);
    RUN_TEST(test_atan2_random);
    RUN_TEST(test_rad_wrap);
    RUN_TEST(test_cdeg_conversion);
    return UNITY_END();
}
