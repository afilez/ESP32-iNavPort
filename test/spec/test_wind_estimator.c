/*
 * P11 - wind estimator input mapping tests.
 *
 * The horizontal projection must match N3's speed/course math in cm/s; the
 * vertical component must stay invalid when the fix has no validVelD.
 */
#include "unity.h"

#include "fc/runtime_config.h"
#include "math/fixed.h"
#include "nav/wind_estimator.h"

#include <string.h>

uint32_t stateFlags;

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
    stateFlags = FIXED_WING_LEGACY;
    windEstimatorReset();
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

static void makeEstimatorFix(gnssFix_t *fix, uint32_t timestampMs,
                            int32_t north, int32_t east, bool validD)
{
    memset(fix, 0, sizeof(*fix));
    fix->valid = true;
    fix->fixType = 3;
    fix->satellites = 10;
    fix->speedCms = 1000;
    fix->altMm = 100000;
    fix->timestampMs = timestampMs;
    fix->validVelNE = true;
    fix->velNE_cms[0] = north;
    fix->velNE_cms[1] = east;
    fix->velD_cms = 0;
    fix->validVelD = validD;
}

static void makeEstimatorAttitude(attitudeSnapshot_t *att, int32_t yawCdeg)
{
    memset(att, 0, sizeof(*att));
    att->valid = true;
    att->yawCentideg = yawCdeg;
}

static void test_estimator_converges_to_the_analytic_wind(void)
{
    int32_t course = 0;
    unsigned int i;

    for (i = 0U; i < 400U; i++) {
        uint32_t nowMs = 1000U + i * 100U;

        if ((i & 1U) == 0U) {
            makeEstimatorAttitude(&s_att, 0);
            makeEstimatorFix(&s_fix, nowMs, 1200, -100, true);
        } else {
            makeEstimatorAttitude(&s_att, 9000);
            makeEstimatorFix(&s_fix, nowMs, 200, 900, true);
        }
        windEstimatorUpdate(nowMs, &s_fix, &s_att);
    }

    TEST_ASSERT_TRUE(windEstimatorValid());
    TEST_ASSERT_INT_WITHIN(10 * Q16_ONE, 200 * Q16_ONE, windEstimatorSpeed(0));
    TEST_ASSERT_INT_WITHIN(10 * Q16_ONE, -100 * Q16_ONE,
                           windEstimatorSpeed(1));
    TEST_ASSERT_EQUAL_INT32(0, windEstimatorSpeed(2));
    TEST_ASSERT_INT_WITHIN(10 * Q16_ONE, 224 * Q16_ONE,
                           windEstimatorHorizontalSpeed(&course));
    TEST_ASSERT_INT_WITHIN(200, 33343, course);
}

static void test_estimator_drops_validity_after_the_timeout(void)
{
    int32_t course = 0;
    unsigned int i;
    uint32_t lastMs = 0;

    for (i = 0U; i < 400U; i++) {
        lastMs = 1000U + i * 100U;
        if ((i & 1U) == 0U) {
            makeEstimatorAttitude(&s_att, 0);
            makeEstimatorFix(&s_fix, lastMs, 1200, -100, true);
        } else {
            makeEstimatorAttitude(&s_att, 9000);
            makeEstimatorFix(&s_fix, lastMs, 200, 900, true);
        }
        windEstimatorUpdate(lastMs, &s_fix, &s_att);
    }
    TEST_ASSERT_TRUE(windEstimatorValid());

    makeEstimatorFix(&s_fix, lastMs + 1U, 200, 900, true);
    s_fix.satellites = 0;
    windEstimatorUpdate(lastMs + 900001U, &s_fix, &s_att);

    TEST_ASSERT_FALSE(windEstimatorValid());
    TEST_ASSERT_INT_WITHIN(100, 0, windEstimatorHorizontalSpeed(&course));
}

static void test_estimator_ignores_missing_fix(void)
{
    windEstimatorUpdate(1000U, NULL, &s_att);

    TEST_ASSERT_FALSE(windEstimatorValid());
    TEST_ASSERT_EQUAL_INT32(0, windEstimatorSpeed(0));
    TEST_ASSERT_EQUAL_INT32(0, windEstimatorSpeed(1));
    TEST_ASSERT_EQUAL_INT32(0, windEstimatorSpeed(2));
}

/*
 * iNav gps.c freezes the solution after the protocol timeout: gnssGetFix()
 * still returns true, but fix.valid is false.  The estimator must not consume
 * that sample and may resume once a valid fix returns.
 */
static void test_estimator_rejects_timeout_fix_and_recovers(void)
{
    unsigned int i;
    uint32_t lastMs = 0;

    for (i = 0U; i < 400U; i++) {
        lastMs = 1000U + i * 100U;
        if ((i & 1U) == 0U) {
            makeEstimatorAttitude(&s_att, 0);
            makeEstimatorFix(&s_fix, lastMs, 1200, -100, true);
        } else {
            makeEstimatorAttitude(&s_att, 9000);
            makeEstimatorFix(&s_fix, lastMs, 200, 900, true);
        }
        windEstimatorUpdate(lastMs, &s_fix, &s_att);
    }
    TEST_ASSERT_TRUE(windEstimatorValid());

    makeEstimatorFix(&s_fix, lastMs + 1U, 1200, -100, true);
    s_fix.valid = false;
    windEstimatorUpdate(lastMs + 900001U, &s_fix, &s_att);

    TEST_ASSERT_FALSE(windEstimatorValid());
    TEST_ASSERT_EQUAL_INT32(0, windEstimatorSpeed(0));
    TEST_ASSERT_EQUAL_INT32(0, windEstimatorSpeed(1));

    for (i = 0U; i < 400U; i++) {
        uint32_t nowMs = lastMs + 900002U + i * 100U;

        if ((i & 1U) == 0U) {
            makeEstimatorAttitude(&s_att, 0);
            makeEstimatorFix(&s_fix, nowMs, 1200, -100, true);
        } else {
            makeEstimatorAttitude(&s_att, 9000);
            makeEstimatorFix(&s_fix, nowMs, 200, 900, true);
        }
        windEstimatorUpdate(nowMs, &s_fix, &s_att);
    }
    TEST_ASSERT_TRUE(windEstimatorValid());
    TEST_ASSERT_INT_WITHIN(10 * Q16_ONE, 200 * Q16_ONE, windEstimatorSpeed(0));
    TEST_ASSERT_INT_WITHIN(10 * Q16_ONE, -100 * Q16_ONE,
                           windEstimatorSpeed(1));
}

static void test_estimator_requires_valid_vertical_velocity(void)
{
    unsigned int i;

    for (i = 0U; i < 400U; i++) {
        uint32_t nowMs = 1000U + i * 100U;

        if ((i & 1U) == 0U) {
            makeEstimatorAttitude(&s_att, 0);
            makeEstimatorFix(&s_fix, nowMs, 1200, -100, false);
        } else {
            makeEstimatorAttitude(&s_att, 9000);
            makeEstimatorFix(&s_fix, nowMs, 200, 900, false);
        }
        windEstimatorUpdate(nowMs, &s_fix, &s_att);
    }

    TEST_ASSERT_FALSE(windEstimatorValid());
    TEST_ASSERT_EQUAL_INT32(0, windEstimatorSpeed(0));
    TEST_ASSERT_EQUAL_INT32(0, windEstimatorSpeed(1));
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
    RUN_TEST(test_estimator_converges_to_the_analytic_wind);
    RUN_TEST(test_estimator_drops_validity_after_the_timeout);
    RUN_TEST(test_estimator_requires_valid_vertical_velocity);
    RUN_TEST(test_estimator_ignores_missing_fix);
    RUN_TEST(test_estimator_rejects_timeout_fix_and_recovers);
    return UNITY_END();
}
