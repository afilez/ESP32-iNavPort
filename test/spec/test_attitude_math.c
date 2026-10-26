/*
 * M1 - attitude math helpers.
 *
 * Covers the M1 section 7 list: centidegree wrapping at +-18000/+-36000/
 * +-54000 and the int32 limits, the one-pole low pass step response against a
 * double reference, its alpha edge cases, saturation, and the slew-rate
 * limiter slopes and bounds.
 */
#include "unity.h"

#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "attitude_math.h"

#define Q15_SCALE 32768.0

void setUp(void)
{
}

void tearDown(void)
{
}

static void assertQ15Near(double got, double want, double tol, const char *what)
{
    char msg[160];

    if (fabs(got - want) > tol) {
        snprintf(msg, sizeof(msg), "%s got %.3f want %.3f", what, got, want);
        TEST_FAIL_MESSAGE(msg);
    }
}

static void test_wrap180_values(void)
{
    TEST_ASSERT_EQUAL_INT32(-18000, cdegWrap180(18000));
    TEST_ASSERT_EQUAL_INT32(-18000, cdegWrap180(-18000));
    TEST_ASSERT_EQUAL_INT32(0, cdegWrap180(0));
    TEST_ASSERT_EQUAL_INT32(0, cdegWrap180(36000));
    TEST_ASSERT_EQUAL_INT32(0, cdegWrap180(-36000));
    TEST_ASSERT_EQUAL_INT32(-18000, cdegWrap180(54000));
    TEST_ASSERT_EQUAL_INT32(-18000, cdegWrap180(-54000));
    TEST_ASSERT_EQUAL_INT32(17999, cdegWrap180(17999));
    TEST_ASSERT_EQUAL_INT32(-17999, cdegWrap180(-17999));
    TEST_ASSERT_EQUAL_INT32(-1, cdegWrap180(35999));
    TEST_ASSERT_EQUAL_INT32(1, cdegWrap180(36001));
    TEST_ASSERT_EQUAL_INT32(-1, cdegWrap180(-1));
}

static void test_wrap180_int32_limits(void)
{
    TEST_ASSERT_EQUAL_INT32(11647, cdegWrap180(INT32_MAX));
    TEST_ASSERT_EQUAL_INT32(-11648, cdegWrap180(INT32_MIN));
    TEST_ASSERT_EQUAL_INT32(11647, cdegWrap180(INT32_MAX - 36000));
    TEST_ASSERT_EQUAL_INT32(-11648, cdegWrap180(INT32_MIN + 36000));
}

static void test_wrap360_values(void)
{
    TEST_ASSERT_EQUAL_INT32(0, cdegWrap360(0));
    TEST_ASSERT_EQUAL_INT32(17999, cdegWrap360(17999));
    TEST_ASSERT_EQUAL_INT32(35999, cdegWrap360(35999));
    TEST_ASSERT_EQUAL_INT32(0, cdegWrap360(36000));
    TEST_ASSERT_EQUAL_INT32(0, cdegWrap360(-36000));
    TEST_ASSERT_EQUAL_INT32(18000, cdegWrap360(54000));
    TEST_ASSERT_EQUAL_INT32(18000, cdegWrap360(-54000));
    TEST_ASSERT_EQUAL_INT32(35999, cdegWrap360(-1));
    TEST_ASSERT_EQUAL_INT32(1, cdegWrap360(36001));
}

static void test_wrap360_int32_limits(void)
{
    TEST_ASSERT_EQUAL_INT32(11647, cdegWrap360(INT32_MAX));
    TEST_ASSERT_EQUAL_INT32(24352, cdegWrap360(INT32_MIN));
    TEST_ASSERT_EQUAL_INT32(11647, cdegWrap360(INT32_MAX - 36000));
    TEST_ASSERT_EQUAL_INT32(24352, cdegWrap360(INT32_MIN + 36000));
}

static void test_lpf_step_matches_first_order_reference(void)
{
    const q15_t alpha = 16384;
    const q15_t input = 16384;
    double ref = 0.0;
    q15_t state = 0;
    int n;

    for (n = 0; n < 120; n++) {
        state = q15Lpf(state, input, alpha);
        ref += ((double)alpha / Q15_SCALE) * ((double)input - ref);
        assertQ15Near((double)state, ref, 1.0, "lpf step");
    }
    TEST_ASSERT_EQUAL_INT16(input, state);
}

static void test_lpf_alpha_zero_holds_state(void)
{
    TEST_ASSERT_EQUAL_INT16(1234, q15Lpf(1234, -5000, 0));
    TEST_ASSERT_EQUAL_INT16(-20000, q15Lpf(-20000, 20000, 0));
}

static void test_lpf_alpha_full_passes_input(void)
{
    TEST_ASSERT_EQUAL_INT16(32767, q15Lpf(0, 32767, 32767));
    TEST_ASSERT_EQUAL_INT16(-32768, q15Lpf(0, -32768, 32767));
    TEST_ASSERT_EQUAL_INT16(12345, q15Lpf(-12345, 12345, 32767));
    TEST_ASSERT_EQUAL_INT16(0, q15Lpf(777, 0, 32767));
}

static void test_lpf_alpha_out_of_range_clamped(void)
{
    TEST_ASSERT_EQUAL_INT16(1000, q15Lpf(1000, -9000, -1));
    TEST_ASSERT_EQUAL_INT16(1000, q15Lpf(1000, -9000, INT16_MIN));
}

static void test_lpf_full_scale_step_stays_in_range(void)
{
    q15_t low = q15Lpf(-32768, 32767, 16384);
    q15_t high = q15Lpf(32767, -32768, 16384);

    TEST_ASSERT_TRUE(low > -32768);
    TEST_ASSERT_TRUE(low < 32767);
    TEST_ASSERT_TRUE(high > -32768);
    TEST_ASSERT_TRUE(high < 32767);
    TEST_ASSERT_EQUAL_INT16(-16384, low);
    TEST_ASSERT_EQUAL_INT16(16383, high);
}

static void test_rate_limit_positive_step(void)
{
    TEST_ASSERT_EQUAL_INT16(1500, q15RateLimit(1000, 5000, 500));
    TEST_ASSERT_EQUAL_INT16(1200, q15RateLimit(1000, 1200, 500));
    TEST_ASSERT_EQUAL_INT16(5000, q15RateLimit(4999, 5000, 500));
}

static void test_rate_limit_negative_step(void)
{
    TEST_ASSERT_EQUAL_INT16(500, q15RateLimit(1000, -5000, 500));
    TEST_ASSERT_EQUAL_INT16(800, q15RateLimit(1000, 800, 500));
    TEST_ASSERT_EQUAL_INT16(-5000, q15RateLimit(-4999, -5000, 500));
}

static void test_rate_limit_zero_delta_and_zero_max(void)
{
    TEST_ASSERT_EQUAL_INT16(1234, q15RateLimit(1234, 1234, 500));
    TEST_ASSERT_EQUAL_INT16(1234, q15RateLimit(1234, 9000, 0));
    TEST_ASSERT_EQUAL_INT16(1234, q15RateLimit(1234, -9000, 0));
}

static void test_rate_limit_negative_max_treated_as_zero(void)
{
    TEST_ASSERT_EQUAL_INT16(1234, q15RateLimit(1234, 9000, -5));
}

static void test_rate_limit_saturates_at_bounds(void)
{
    TEST_ASSERT_EQUAL_INT16(32767, q15RateLimit(32700, 32767, 32767));
    TEST_ASSERT_EQUAL_INT16(-32768, q15RateLimit(-32700, -32768, 32767));
    TEST_ASSERT_EQUAL_INT16(32767, q15RateLimit(32767, 32767, 1));
    TEST_ASSERT_EQUAL_INT16(-32768, q15RateLimit(-32768, -32768, 1));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_wrap180_values);
    RUN_TEST(test_wrap180_int32_limits);
    RUN_TEST(test_wrap360_values);
    RUN_TEST(test_wrap360_int32_limits);
    RUN_TEST(test_lpf_step_matches_first_order_reference);
    RUN_TEST(test_lpf_alpha_zero_holds_state);
    RUN_TEST(test_lpf_alpha_full_passes_input);
    RUN_TEST(test_lpf_alpha_out_of_range_clamped);
    RUN_TEST(test_lpf_full_scale_step_stays_in_range);
    RUN_TEST(test_rate_limit_positive_step);
    RUN_TEST(test_rate_limit_negative_step);
    RUN_TEST(test_rate_limit_zero_delta_and_zero_max);
    RUN_TEST(test_rate_limit_negative_max_treated_as_zero);
    RUN_TEST(test_rate_limit_saturates_at_bounds);
    return UNITY_END();
}
