/*
 * T3 - failing-input contract tests (section 7).
 *
 * Every case is rejected before fcMain() runs, so several cases can share one
 * process without touching production static state.
 */
#include "unity.h"

#include <string.h>

#include "sil.h"

#ifndef SIL_SCENARIO_DIR
#define SIL_SCENARIO_DIR "test/sil/scenarios"
#endif

#define SIL_PATH(name, kind) SIL_SCENARIO_DIR "/" name "." kind ".csv"

static silScenario_t makeScenario(void)
{
    silScenario_t scenario;

    memset(&scenario, 0, sizeof(scenario));
    scenario.name = "invalid";
    scenario.durationMs = 100U;
    scenario.imuFile = SIL_PATH("level_hover", "imu");
    scenario.gnssFile = SIL_PATH("level_hover", "gnss");
    scenario.rcFile = SIL_PATH("level_hover", "rc");
    return scenario;
}

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_missing_imu_file_is_rejected_before_stepping(void)
{
    silScenario_t scenario = makeScenario();
    silResult_t result;

    scenario.imuFile = SIL_SCENARIO_DIR "/does_not_exist.imu.csv";
    TEST_ASSERT_FALSE(silRun(&scenario, &result));
    TEST_ASSERT_EQUAL_INT(SIL_FAIL_MISSING_FILE, result.failure);
    TEST_ASSERT_NOT_NULL(result.failureFile);
    TEST_ASSERT_EQUAL_STRING(scenario.imuFile, result.failureFile);
    TEST_ASSERT_EQUAL_UINT32(0U, result.samples);
    TEST_ASSERT_EQUAL_UINT32(0U, result.steps);
}

static void test_zero_duration_is_rejected(void)
{
    silScenario_t scenario = makeScenario();
    silResult_t result;

    scenario.durationMs = 0U;
    TEST_ASSERT_FALSE(silRun(&scenario, &result));
    TEST_ASSERT_EQUAL_INT(SIL_FAIL_INVALID_SCENARIO, result.failure);
    TEST_ASSERT_EQUAL_UINT32(0U, result.samples);
}

static void test_odd_duration_is_rejected(void)
{
    silScenario_t scenario = makeScenario();
    silResult_t result;

    scenario.durationMs = 101U;
    TEST_ASSERT_FALSE(silRun(&scenario, &result));
    TEST_ASSERT_EQUAL_INT(SIL_FAIL_INVALID_SCENARIO, result.failure);
}

static void test_waypoint_overflow_is_rejected(void)
{
    silScenario_t scenario = makeScenario();
    silResult_t result;
    waypoint_t points[NAV_MAX_WAYPOINTS + 1U];

    memset(points, 0, sizeof(points));
    scenario.waypointCount = (uint8_t)(NAV_MAX_WAYPOINTS + 1U);
    scenario.waypoints = points;
    TEST_ASSERT_FALSE(silRun(&scenario, &result));
    TEST_ASSERT_EQUAL_INT(SIL_FAIL_INVALID_SCENARIO, result.failure);
}

static void test_null_waypoints_with_count_is_rejected(void)
{
    silScenario_t scenario = makeScenario();
    silResult_t result;

    scenario.waypointCount = 1U;
    scenario.waypoints = NULL;
    TEST_ASSERT_FALSE(silRun(&scenario, &result));
    TEST_ASSERT_EQUAL_INT(SIL_FAIL_INVALID_SCENARIO, result.failure);
}

static void test_waypoint_latitude_out_of_range_is_rejected(void)
{
    silScenario_t scenario = makeScenario();
    silResult_t result;
    waypoint_t point = { 900000001, 0, 0 };

    scenario.waypointCount = 1U;
    scenario.waypoints = &point;
    TEST_ASSERT_FALSE(silRun(&scenario, &result));
    TEST_ASSERT_EQUAL_INT(SIL_FAIL_INVALID_SCENARIO, result.failure);
}

static void test_waypoint_longitude_out_of_range_is_rejected(void)
{
    silScenario_t scenario = makeScenario();
    silResult_t result;
    waypoint_t point = { 0, 1800000001, 0 };

    scenario.waypointCount = 1U;
    scenario.waypoints = &point;
    TEST_ASSERT_FALSE(silRun(&scenario, &result));
    TEST_ASSERT_EQUAL_INT(SIL_FAIL_INVALID_SCENARIO, result.failure);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_missing_imu_file_is_rejected_before_stepping);
    RUN_TEST(test_zero_duration_is_rejected);
    RUN_TEST(test_odd_duration_is_rejected);
    RUN_TEST(test_waypoint_overflow_is_rejected);
    RUN_TEST(test_null_waypoints_with_count_is_rejected);
    RUN_TEST(test_waypoint_latitude_out_of_range_is_rejected);
    RUN_TEST(test_waypoint_longitude_out_of_range_is_rejected);
    return UNITY_END();
}
