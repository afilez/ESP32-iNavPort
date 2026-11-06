/*
 * P10 fixed-wing emergency landing detector tests.
 *
 * Provenance: iNav 8.0 navigation/navigation_fixedwing.c:720-775.  Each case
 * pins one integer boundary of the iNav thresholds at a known sensitivity.
 */

#include "unity.h"

#include "nav/fw_emergency.h"

#include <string.h>

static fwLandingDetectorInput_t makeInput(void)
{
    fwLandingDetectorInput_t in;

    memset(&in, 0, sizeof(in));
    in.controlEmerg = true;
    in.altVelInvalid = false;
    in.detectSensitivity = 5;
    in.autoDisarmDelayMs = 1000;
    return in;
}

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_start_condition_and_reset_clear_the_detector(void)
{
    fwLandingDetector_t det;
    fwLandingDetectorInput_t in = makeInput();

    fwLandingDetectorReset(&det);
    in.controlEmerg = false;
    in.controlLand = false;
    in.failsafeMode = false;
    in.navFwAutoland = false;
    in.navigationControllingThrottle = true;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_FALSE(det.fixAxisCheck);

    in.controlEmerg = true;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_TRUE(det.fixAxisCheck);

    in.reset = true;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_FALSE(det.fixAxisCheck);
}

static void test_velocity_and_gyro_thresholds_at_sensitivity_five(void)
{
    fwLandingDetector_t det;
    fwLandingDetectorInput_t in = makeInput();

    fwLandingDetectorReset(&det);

    in.velXyCms = 100;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_FALSE(det.fixAxisCheck);

    in.velXyCms = 99;
    in.velDownCms = 50;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_FALSE(det.fixAxisCheck);

    in.velDownCms = 49;
    in.gyroRateDps = 2;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_FALSE(det.fixAxisCheck);

    in.gyroRateDps = 1;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_TRUE(det.fixAxisCheck);

    in.nowMs = 2001U;
    TEST_ASSERT_TRUE(fwLandingDetectorUpdate(&det, &in));
}

static void test_safety_time_is_strictly_greater_than_the_threshold(void)
{
    fwLandingDetector_t det;
    fwLandingDetectorInput_t in = makeInput();

    fwLandingDetectorReset(&det);
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));

    in.nowMs = 2000U;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    in.nowMs = 2001U;
    TEST_ASSERT_TRUE(fwLandingDetectorUpdate(&det, &in));

    fwLandingDetectorReset(&det);
    in.nowMs = 0U;
    in.altVelInvalid = true;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    in.nowMs = 6000U;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    in.nowMs = 6001U;
    TEST_ASSERT_TRUE(fwLandingDetectorUpdate(&det, &in));
}

static void test_static_axis_limit_matches_sensitivity(void)
{
    fwLandingDetector_t det;
    fwLandingDetectorInput_t in = makeInput();

    fwLandingDetectorReset(&det);
    in.rollDdeg = 0;
    in.pitchDdeg = 0;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_TRUE(det.fixAxisCheck);

    in.rollDdeg = 4;
    in.pitchDdeg = 4;
    in.nowMs = 2001U;
    TEST_ASSERT_TRUE(fwLandingDetectorUpdate(&det, &in));

    fwLandingDetectorReset(&det);
    in.nowMs = 0U;
    in.rollDdeg = 0;
    in.pitchDdeg = 0;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    in.rollDdeg = 5;
    in.nowMs = 2001U;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_FALSE(det.fixAxisCheck);
}

static void test_thresholds_scale_with_detect_sensitivity(void)
{
    fwLandingDetector_t det;
    fwLandingDetectorInput_t in = makeInput();

    in.detectSensitivity = 10;
    fwLandingDetectorReset(&det);

    in.velDownCms = 100;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_FALSE(det.fixAxisCheck);

    in.velDownCms = 99;
    in.velXyCms = 200;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_FALSE(det.fixAxisCheck);

    in.velXyCms = 199;
    in.gyroRateDps = 4;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_FALSE(det.fixAxisCheck);

    in.gyroRateDps = 3;
    TEST_ASSERT_FALSE(fwLandingDetectorUpdate(&det, &in));
    TEST_ASSERT_TRUE(det.fixAxisCheck);

    in.rollDdeg = 9;
    in.nowMs = 2001U;
    TEST_ASSERT_TRUE(fwLandingDetectorUpdate(&det, &in));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_start_condition_and_reset_clear_the_detector);
    RUN_TEST(test_velocity_and_gyro_thresholds_at_sensitivity_five);
    RUN_TEST(test_safety_time_is_strictly_greater_than_the_threshold);
    RUN_TEST(test_static_axis_limit_matches_sensitivity);
    RUN_TEST(test_thresholds_scale_with_detect_sensitivity);
    return UNITY_END();
}
