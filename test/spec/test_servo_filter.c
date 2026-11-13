/*
 * O3 servo output low-pass filter host test.
 *
 * Exercises the integer difference equation directly against iNav 8.0
 * flight/servos.c:230-247 and common/filter.c:208-283.
 */
#include "unity.h"

#include "control/servo_filter.h"
#include "math/units.h"

#include <limits.h>
#include <string.h>

static servoFilterCoeffs_t s_coeffs;
static servoFilterState_t s_state;

void setUp(void)
{
    memset(&s_coeffs, 0, sizeof(s_coeffs));
    memset(&s_state, 0, sizeof(s_state));
}

void tearDown(void)
{
}

static int32_t apply(int32_t inputUs)
{
    return servoFilterApply(&s_coeffs, &s_state, inputUs, 1000, 2000);
}

static void test_zero_cutoff_is_passthrough(void)
{
    servoFilterCoeffsInit(&s_coeffs, 0, 10000);

    TEST_ASSERT_TRUE(s_coeffs.passthrough);
    servoFilterStateReset(&s_state, 1500);
    TEST_ASSERT_EQUAL_INT32(1234, apply(1234));
    TEST_ASSERT_EQUAL_INT32(1800, apply(1800));
    TEST_ASSERT_EQUAL_INT32(1000, apply(1000));
}

static void test_first_sample_initializes_state(void)
{
    servoFilterCoeffsInit(&s_coeffs, 20, 10000);

    /* No reset: the first sample seeds the history and passes through. */
    TEST_ASSERT_EQUAL_INT32(1750, apply(1750));
    TEST_ASSERT_EQUAL_INT32(1750, apply(1750));
}

static void test_step_converges_at_20hz(void)
{
    servoFilterCoeffsInit(&s_coeffs, 20, 10000);
    servoFilterStateReset(&s_state, 1000);

    TEST_ASSERT_LESS_THAN_INT32(2000, apply(2000));
    for (int i = 0; i < 20; i++) {
        (void)apply(2000);
    }
    TEST_ASSERT_EQUAL_INT32(2000, apply(2000));
}

static void test_fast_square_wave_is_attenuated(void)
{
    int32_t minimum = INT32_MAX;
    int32_t maximum = INT32_MIN;

    servoFilterCoeffsInit(&s_coeffs, 20, 10000);
    servoFilterStateReset(&s_state, 1500);

    /* 25 Hz square at a 100 Hz sample rate; the 20 Hz cutoff must reject it. */
    for (int i = 0; i < 400; i++) {
        int32_t inputUs = ((i / 2) & 1) ? 2000 : 1000;
        int32_t outputUs = apply(inputUs);

        if (i >= 200) {
            if (outputUs < minimum) {
                minimum = outputUs;
            }
            if (outputUs > maximum) {
                maximum = outputUs;
            }
        }
    }

    TEST_ASSERT_LESS_THAN_INT32(700, maximum - minimum);
}

static void test_cutoff_at_nyquist_is_passthrough(void)
{
    servoFilterCoeffsInit(&s_coeffs, 500, 1000);

    TEST_ASSERT_TRUE(s_coeffs.passthrough);
    servoFilterStateReset(&s_state, 1200);
    TEST_ASSERT_EQUAL_INT32(1800, apply(1800));
}

static void test_cutoff_above_nyquist_is_passthrough(void)
{
    servoFilterCoeffsInit(&s_coeffs, 600, 10000);

    TEST_ASSERT_TRUE(s_coeffs.passthrough);
    servoFilterStateReset(&s_state, 1200);
    TEST_ASSERT_EQUAL_INT32(1200, apply(1200));
}

static void test_coefficients_are_butterworth_lpf(void)
{
    int64_t dcGain;

    servoFilterCoeffsInit(&s_coeffs, 20, 10000);

    TEST_ASSERT_FALSE(s_coeffs.passthrough);
    TEST_ASSERT_INT32_WITHIN(2, s_coeffs.b0 * 2, s_coeffs.b1);
    TEST_ASSERT_EQUAL_INT32(s_coeffs.b0, s_coeffs.b2);
    TEST_ASSERT_LESS_THAN_INT32(0, s_coeffs.a1);
    TEST_ASSERT_GREATER_THAN_INT32(0, s_coeffs.a2);

    dcGain = (int64_t)s_coeffs.b0 + s_coeffs.b1 + s_coeffs.b2 -
             s_coeffs.a1 - s_coeffs.a2;
    TEST_ASSERT_INT64_WITHIN(4, Q30_ONE, dcGain);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_zero_cutoff_is_passthrough);
    RUN_TEST(test_first_sample_initializes_state);
    RUN_TEST(test_step_converges_at_20hz);
    RUN_TEST(test_fast_square_wave_is_attenuated);
    RUN_TEST(test_cutoff_at_nyquist_is_passthrough);
    RUN_TEST(test_cutoff_above_nyquist_is_passthrough);
    RUN_TEST(test_coefficients_are_butterworth_lpf);
    return UNITY_END();
}
