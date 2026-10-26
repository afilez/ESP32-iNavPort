#include "unity.h"
#include "fixed.h"
#include "fixed_ref.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>

static uint32_t s_rng = 0x12345678u;

static uint32_t rnd(void)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return s_rng;
}

static int16_t rndQ15(void)
{
    return (int16_t)(rnd() & 0xFFFFu);
}

static int32_t rndI32(void)
{
    return (int32_t)rnd();
}

static void assertNear(double got, double want, double tol, const char *what)
{
    char msg[160];
    if (floatRefDiff(got, want) > tol) {
        snprintf(msg, sizeof(msg), "%s got %.6f want %.6f", what, got, want);
        TEST_FAIL_MESSAGE(msg);
    }
}

static void test_q15_mul_boundaries(void)
{
    static const int16_t edge[] = { INT16_MIN, -16384, -1, 0, 1, 16384, INT16_MAX };
    const int n = (int)(sizeof(edge) / sizeof(edge[0]));

    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            double want = fixedRefClamp(fixedRefRound((double)edge[i] * edge[j] / 32768.0),
                                        -32768.0, 32767.0);
            assertNear((double)q15Mul(edge[i], edge[j]), want, 1.0, "q15Mul edge");
        }
    }
}

static void test_q15_mul_random(void)
{
    for (int i = 0; i < 10000000; i++) {
        int16_t a = rndQ15();
        int16_t b = rndQ15();
        double want = fixedRefClamp(fixedRefRound((double)a * b / 32768.0), -32768.0, 32767.0);
        assertNear((double)q15Mul(a, b), want, 1.0, "q15Mul random");
    }
}

static void test_q15_mac(void)
{
    for (int i = 0; i < 1000000; i++) {
        int16_t acc = rndQ15();
        int16_t a = rndQ15();
        int16_t b = rndQ15();
        double want = fixedRefClamp(fixedRefRound((double)acc + (double)q15Mul(a, b)),
                                    -32768.0, 32767.0);
        assertNear((double)q15Mac(acc, a, b), want, 1.0, "q15Mac");
    }
}

static void test_q16_mul(void)
{
    static const int32_t edge[] = { INT32_MIN, -1, 0, 1, INT32_MAX };
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 5; j++) {
            double want = fixedRefClamp(fixedRefRound((double)edge[i] * edge[j] / 65536.0),
                                        (double)INT32_MIN, (double)INT32_MAX);
            assertNear((double)q16Mul(edge[i], edge[j]), want, 1.0, "q16Mul edge");
        }
    }
    for (int i = 0; i < 2000000; i++) {
        int32_t a = rndI32();
        int32_t b = rndI32();
        double want = fixedRefClamp(fixedRefRound((double)a * b / 65536.0),
                                    (double)INT32_MIN, (double)INT32_MAX);
        assertNear((double)q16Mul(a, b), want, 1.0, "q16Mul random");
    }
}

static void test_q30_mul(void)
{
    static const int32_t edge[] = { INT32_MIN, -1, 0, 1, INT32_MAX };
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 5; j++) {
            double want = fixedRefClamp(fixedRefRound((double)edge[i] * edge[j] / 1073741824.0),
                                        (double)INT32_MIN, (double)INT32_MAX);
            assertNear((double)q30Mul(edge[i], edge[j]), want, 1.0, "q30Mul edge");
        }
    }
    for (int i = 0; i < 2000000; i++) {
        int32_t a = rndI32();
        int32_t b = rndI32();
        double want = fixedRefClamp(fixedRefRound((double)a * b / 1073741824.0),
                                    (double)INT32_MIN, (double)INT32_MAX);
        assertNear((double)q30Mul(a, b), want, 1.0, "q30Mul random");
    }
}

static void test_division(void)
{
    TEST_ASSERT_EQUAL_INT16(0, q15Div(1234, 0));
    TEST_ASSERT_EQUAL_INT32(0, q16Div(123456, 0));
    TEST_ASSERT_EQUAL_INT32(0, q30Div(123456789, 0));

    for (int i = 0; i < 1000000; i++) {
        int16_t a = rndQ15();
        int16_t b = rndQ15();
        if (b == 0) {
            continue;
        }
        double want = fixedRefClamp(fixedRefRound((double)a * 32768.0 / b), -32768.0, 32767.0);
        assertNear((double)q15Div(a, b), want, 1.0, "q15Div");
    }
    for (int i = 0; i < 500000; i++) {
        int32_t a = rndI32();
        int32_t b = rndI32();
        if (b == 0) {
            continue;
        }
        double want = fixedRefClamp(fixedRefRound((double)a * 65536.0 / b),
                                    (double)INT32_MIN, (double)INT32_MAX);
        assertNear((double)q16Div(a, b), want, 1.0, "q16Div");
    }
    for (int i = 0; i < 500000; i++) {
        int32_t a = rndI32();
        int32_t b = rndI32();
        if (b == 0) {
            continue;
        }
        double want = fixedRefClamp(fixedRefRound((double)a * 1073741824.0 / b),
                                    (double)INT32_MIN, (double)INT32_MAX);
        assertNear((double)q30Div(a, b), want, 1.0, "q30Div");
    }
}

static void test_mixed_format(void)
{
    for (int i = 0; i < 1000000; i++) {
        int32_t a = rndI32();
        int32_t b = rndI32();
        double want = fixedRefClamp(fixedRefRound((double)a * b / 65536.0),
                                    (double)INT32_MIN, (double)INT32_MAX);
        assertNear((double)q30MulQ16(a, b), want, 1.0, "q30MulQ16");
    }
    for (int i = 0; i < 1000000; i++) {
        int32_t a = rndI32();
        int16_t b = rndQ15();
        double want = fixedRefClamp(fixedRefRound((double)a * b / 32768.0),
                                    (double)INT32_MIN, (double)INT32_MAX);
        assertNear((double)q30MulQ15(a, b), want, 1.0, "q30MulQ15");
    }
    for (int i = 0; i < 1000000; i++) {
        int32_t a = rndI32();
        int16_t b = rndQ15();
        double want = fixedRefClamp(fixedRefRound((double)a * b / 32768.0),
                                    (double)INT32_MIN, (double)INT32_MAX);
        assertNear((double)q16MulQ15(a, b), want, 1.0, "q16MulQ15");
    }
}

static void test_q15_from_rat(void)
{
    TEST_ASSERT_EQUAL_INT16(0, q15FromRat(1, 0));
    assertNear((double)q15FromRat(1, 2), 16384.0, 1.0, "q15FromRat half");
    assertNear((double)q15FromRat(-1, 2), -16384.0, 1.0, "q15FromRat minus half");
    assertNear((double)q15FromRat(1, 1), 32767.0, 1.0, "q15FromRat one");

    for (int i = 0; i < 1000000; i++) {
        int32_t num = rndI32();
        int32_t den = rndI32();
        if (den == 0) {
            continue;
        }
        double want = fixedRefClamp(fixedRefRound((double)num * 32768.0 / den), -32768.0, 32767.0);
        assertNear((double)q15FromRat(num, den), want, 1.0, "q15FromRat");
    }
}

static void test_clamp_and_abs(void)
{
    TEST_ASSERT_EQUAL_INT16(-5, q15Clamp(-10, -5, 5));
    TEST_ASSERT_EQUAL_INT16(5, q15Clamp(10, -5, 5));
    TEST_ASSERT_EQUAL_INT16(3, q15Clamp(3, -5, 5));
    TEST_ASSERT_EQUAL_INT32(-5, q16Clamp(-10, -5, 5));
    TEST_ASSERT_EQUAL_INT32(5, q30Clamp(10, -5, 5));
    TEST_ASSERT_EQUAL_INT16(32767, q15Abs(INT16_MIN));
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, q30Abs(INT32_MIN));
    TEST_ASSERT_EQUAL_INT16(7, q15Abs(-7));
    TEST_ASSERT_EQUAL_INT32(7, q30Abs(-7));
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
    RUN_TEST(test_q15_mul_boundaries);
    RUN_TEST(test_q15_mul_random);
    RUN_TEST(test_q15_mac);
    RUN_TEST(test_q16_mul);
    RUN_TEST(test_q30_mul);
    RUN_TEST(test_division);
    RUN_TEST(test_mixed_format);
    RUN_TEST(test_q15_from_rat);
    RUN_TEST(test_clamp_and_abs);
    return UNITY_END();
}
