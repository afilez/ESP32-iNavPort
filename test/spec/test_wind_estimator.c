/*
 * P11 - wind estimator input mapping tests.
 *
 * The horizontal projection must match N3's speed/course math in cm/s; the
 * vertical component must stay invalid when the fix has no validVelD.
 */
#include "unity.h"

#include "math/fixed.h"
#include "nav/wind_estimator.h"

#include <string.h>

static gnssFix_t s_fix;
static attitudeSnapshot_t s_att;

void setUp(void)
{
    memset(&s_fix, 0, sizeof(s_fix));
    memset(&s_att, 0, sizeof(s_att));
    s_fix.valid = true;
    s_fix.speedCms = 1000;
    s_fix.courseCdeg = 0;
    s_att.valid = true;
    s_att.yawCentideg = 0;
}

void tearDown(void)
{
}

static void test_projects_speed_course_into_north_east(void)
{
    windEstimatorInputs_t in;

    windEstimatorInputsFromFix(&s_fix, &s_att, &in);
    TEST_ASSERT_TRUE(in.validVelNE);
    TEST_ASSERT_INT_WITHIN(4000, 1000 * Q16_ONE, in.velNE[0]);
    TEST_ASSERT_INT_WITHIN(20000, 0, in.velNE[1]);

    s_fix.courseCdeg = 9000;
    windEstimatorInputsFromFix(&s_fix, &s_att, &in);
    TEST_ASSERT_INT_WITHIN(20000, 0, in.velNE[0]);
    TEST_ASSERT_INT_WITHIN(4000, 1000 * Q16_ONE, in.velNE[1]);

    s_fix.courseCdeg = 18000;
    windEstimatorInputsFromFix(&s_fix, &s_att, &in);
    TEST_ASSERT_INT_WITHIN(4000, -1000 * Q16_ONE, in.velNE[0]);
}

static void test_uses_the_supplied_ne_velocity_when_valid(void)
{
    windEstimatorInputs_t in;

    s_fix.validVelNE = true;
    s_fix.velNE_cms[0] = 123;
    s_fix.velNE_cms[1] = -456;

    windEstimatorInputsFromFix(&s_fix, &s_att, &in);

    TEST_ASSERT_TRUE(in.validVelNE);
    TEST_ASSERT_EQUAL_INT32(123 * Q16_ONE, in.velNE[0]);
    TEST_ASSERT_EQUAL_INT32(-456 * Q16_ONE, in.velNE[1]);
}

static void test_missing_vertical_validity_stays_invalid(void)
{
    windEstimatorInputs_t in;

    s_fix.velD_cms = -200;
    s_fix.validVelD = false;

    windEstimatorInputsFromFix(&s_fix, &s_att, &in);

    TEST_ASSERT_FALSE(in.validVelD);
    TEST_ASSERT_EQUAL_INT32(0, in.velD);
}

static void test_supplied_vertical_velocity_passes_through(void)
{
    windEstimatorInputs_t in;

    s_fix.velD_cms = -200;
    s_fix.validVelD = true;

    windEstimatorInputsFromFix(&s_fix, &s_att, &in);

    TEST_ASSERT_TRUE(in.validVelD);
    TEST_ASSERT_EQUAL_INT32(-200 * Q16_ONE, in.velD);
}

static void test_fuselage_direction_comes_from_yaw(void)
{
    windEstimatorInputs_t in;

    s_att.yawCentideg = 9000;
    windEstimatorInputsFromFix(&s_fix, &s_att, &in);
    TEST_ASSERT_INT_WITHIN(1000, 0, in.fuselage[0]);
    TEST_ASSERT_INT_WITHIN(1000, Q16_ONE, in.fuselage[1]);
    TEST_ASSERT_EQUAL_INT32(0, in.fuselage[2]);

    s_att.yawCentideg = 0;
    windEstimatorInputsFromFix(&s_fix, &s_att, &in);
    TEST_ASSERT_INT_WITHIN(1000, Q16_ONE, in.fuselage[0]);
    TEST_ASSERT_INT_WITHIN(1000, 0, in.fuselage[1]);
}

static void test_null_fix_is_all_invalid(void)
{
    windEstimatorInputs_t in;

    windEstimatorInputsFromFix(NULL, &s_att, &in);

    TEST_ASSERT_FALSE(in.validVelNE);
    TEST_ASSERT_FALSE(in.validVelD);
    TEST_ASSERT_EQUAL_INT32(0, in.velNE[0]);
    TEST_ASSERT_EQUAL_INT32(0, in.velNE[1]);
    TEST_ASSERT_EQUAL_INT32(0, in.velD);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_projects_speed_course_into_north_east);
    RUN_TEST(test_uses_the_supplied_ne_velocity_when_valid);
    RUN_TEST(test_missing_vertical_validity_stays_invalid);
    RUN_TEST(test_supplied_vertical_velocity_passes_through);
    RUN_TEST(test_fuselage_direction_comes_from_yaw);
    RUN_TEST(test_null_fix_is_all_invalid);
    return UNITY_END();
}
