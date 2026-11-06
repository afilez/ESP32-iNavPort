/*
 * Host tests for the SIL fixed-wing plant.
 *
 * The plant is test-only code; these cases verify it independently of any
 * flight controller so a SIL failure can be attributed to the controller.
 */

#include "unity.h"

#include "sil_plant.h"

#define STEP_DT_MS 20U

static void runSteps(silPlantState_t *plant, int16_t rollCdeg,
                     int16_t pitchCdeg, int16_t throttlePermille,
                     uint32_t durationMs)
{
    for (uint32_t elapsed = 0U; elapsed < durationMs;
         elapsed += STEP_DT_MS) {
        silPlantStep(plant, rollCdeg, pitchCdeg, throttlePermille,
                     STEP_DT_MS);
    }
}

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_roll_step_follows_setpoint_monotonically(void)
{
    silPlantState_t plant;
    int32_t previous = -100000;
    bool monotonic = true;

    silPlantInit(&plant, 0, 0, 0);
    for (uint32_t elapsed = 0U; elapsed < 2000U; elapsed += STEP_DT_MS) {
        silPlantStep(&plant, 2000, 0, 500, STEP_DT_MS);
        if (plant.rollCdeg < previous) {
            monotonic = false;
        }
        previous = plant.rollCdeg;
    }

    TEST_ASSERT_TRUE(monotonic);
    TEST_ASSERT_INT32_WITHIN(50, 2000, plant.rollCdeg);
}

static void test_level_cruise_is_steady(void)
{
    silPlantState_t plant;
    int32_t altAt3s;
    int32_t speedTarget =
        SIL_PLANT_SPEED_MIN_CMS +
        (500 * (SIL_PLANT_SPEED_MAX_CMS - SIL_PLANT_SPEED_MIN_CMS)) / 1000;

    silPlantInit(&plant, 0, 0, 0);
    runSteps(&plant, 0, 0, 500, 3000U);
    altAt3s = plant.altCm;
    runSteps(&plant, 0, 0, 500, 3000U);

    TEST_ASSERT_EQUAL_INT32(altAt3s, plant.altCm);
    TEST_ASSERT_EQUAL_INT32(0, plant.climbCms);
    TEST_ASSERT_INT32_WITHIN(5, speedTarget, plant.speedCms);
}

static void test_positive_pitch_climbs(void)
{
    silPlantState_t plant;
    int32_t altBefore;

    silPlantInit(&plant, 0, 0, 0);
    runSteps(&plant, 0, 0, 500, 2000U);
    altBefore = plant.altCm;
    runSteps(&plant, 0, 500, 500, 4000U);

    TEST_ASSERT_TRUE(plant.climbCms > 100);
    TEST_ASSERT_TRUE(plant.altCm > altBefore + 100);
}

static void test_idle_throttle_sinks_at_level_pitch(void)
{
    silPlantState_t plant;
    int32_t altBefore;

    silPlantInit(&plant, 0, 0, 50000);
    runSteps(&plant, 0, 0, 500, 2000U);
    altBefore = plant.altCm;
    runSteps(&plant, 0, 0, 0, 3000U);

    TEST_ASSERT_TRUE(plant.climbCms < 0);
    TEST_ASSERT_TRUE(plant.altCm < altBefore);
}

static void test_positive_roll_turns_clockwise(void)
{
    silPlantState_t plant;

    silPlantInit(&plant, 0, 0, 0);
    runSteps(&plant, 2000, 0, 500, 3000U);

    TEST_ASSERT_TRUE(plant.yawCdeg > 1000);
}

static void test_level_rest_imu_is_one_g(void)
{
    silPlantState_t plant;
    silImuRow_t row;

    silPlantInit(&plant, 0, 0, 0);
    silPlantStep(&plant, 0, 0, 0, 2U);
    silPlantFillImu(&plant, 10U, &row);

    TEST_ASSERT_EQUAL_INT16(SIL_PLANT_ACCEL_COUNTS_PER_G, row.az);
    TEST_ASSERT_EQUAL_INT16(0, row.ax);
    TEST_ASSERT_EQUAL_INT16(0, row.ay);
    TEST_ASSERT_EQUAL_INT16(0, row.gx);
    TEST_ASSERT_EQUAL_INT16(0, row.gy);
    TEST_ASSERT_EQUAL_INT16(0, row.gz);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_roll_step_follows_setpoint_monotonically);
    RUN_TEST(test_level_cruise_is_steady);
    RUN_TEST(test_positive_pitch_climbs);
    RUN_TEST(test_idle_throttle_sinks_at_level_pitch);
    RUN_TEST(test_positive_roll_turns_clockwise);
    RUN_TEST(test_level_rest_imu_is_one_g);
    return UNITY_END();
}
