/*
 * T3 - failing-input contract tests (section 7).
 *
 * Every case is rejected before fcMain() runs, so several cases can share one
 * process without touching production static state.
 */
#include "unity.h"

#include <string.h>

#include "sil.h"

#include "attitude/attitude.h"
#include "nav/nav.h"
#include "nav/position.h"
#include "sil_internal.h"

/* Declared rather than included through platform.h: this test binary is not
 * built with the target selector macros platform_def.h requires. */
uint32_t platformMillis(void);
void platformDelayMs(uint32_t ms);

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

static void navSelfTestRun(int32_t northCm, int32_t eastCm,
                           controlSetpoint_t *out)
{
    gnssFix_t fix;
    attitudeSnapshot_t att;

    memset(&fix, 0, sizeof(fix));
    fix.fixType = 3U;
    fix.satellites = 10U;
    fix.valid = true;
    fix.timestampMs = platformMillis();
    TEST_ASSERT_TRUE(positionUnprojectCm(northCm, eastCm, &fix.latE7,
                                        &fix.lonE7));
    memset(&att, 0, sizeof(att));
    att.valid = true;
    navUpdate(&fix, &att, out);
}

static void navSelfTestStart(void)
{
    gnssFix_t home;
    controlSetpoint_t out;

    silPlatformPrime();
    memset(&home, 0, sizeof(home));
    home.fixType = 3U;
    home.satellites = 10U;
    home.valid = true;
    home.latE7 = 480000000;
    home.lonE7 = 110000000;
    positionInit(&home);
    TEST_ASSERT_TRUE(navInit());
    navSelfTestRun(0, 0, &out);
}

static void test_internal_send_to_phase_completes_without_a_public_mode(void)
{
    controlSetpoint_t out;
    navSendToState_t *target;

    navSelfTestStart();
    target = navSendToTarget();
    memset(target, 0, sizeof(*target));
    target->northCm = 5000;
    target->eastCm = 0;
    target->altCm = 0;
    target->targetRangeCm = 500;
    /* This process has no RC replay row, so every channel reads 0 us and
     * iNav's stick abort would fire immediately; the lock keeps the phase
     * alive exactly as it does for a pilot who was already on the sticks. */
    target->lockSticks = true;
    target->lockStickTimeMs = 100000U;
    navSendToActivate();
    TEST_ASSERT_EQUAL_INT(SEND_TO_INITIALIZE, navSendToGetPhase());
    TEST_ASSERT_EQUAL_INT(NAV_MANUAL, navGetMode());

    navSelfTestRun(0, 0, &out);
    TEST_ASSERT_EQUAL_INT(SEND_TO_IN_PROGRESS, navSendToGetPhase());
    TEST_ASSERT_TRUE(navSendToIsActive());
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_INT(NAV_MANUAL, navGetMode());
    {
        int32_t targetAltCm = -1;

        TEST_ASSERT_TRUE(navGetAltitudeTargetCm(&targetAltCm));
        TEST_ASSERT_EQUAL_INT32(0, targetAltCm);
    }

    navSelfTestRun(5000, 0, &out);
    TEST_ASSERT_EQUAL_INT(SEND_TO_FINISHED, navSendToGetPhase());
    TEST_ASSERT_FALSE(navSendToIsActive());
    TEST_ASSERT_EQUAL_INT(NAV_MANUAL, navGetMode());
}

static void test_internal_send_to_stick_lock_expires_then_aborts(void)
{
    controlSetpoint_t out;
    navSendToState_t *target;

    navSelfTestStart();
    target = navSendToTarget();
    memset(target, 0, sizeof(*target));
    target->northCm = 100000;
    target->eastCm = 0;
    target->altCm = 0;
    target->targetRangeCm = 500;
    target->lockSticks = true;
    target->lockStickTimeMs = 2500U;
    navSendToActivate();

    navSelfTestRun(0, 0, &out);
    navSelfTestRun(0, 0, &out);
    TEST_ASSERT_EQUAL_INT(SEND_TO_IN_PROGRESS, navSendToGetPhase());
    TEST_ASSERT_TRUE(navSendToIsActive());

    platformDelayMs(2600U);
    navSelfTestRun(0, 0, &out);
    TEST_ASSERT_FALSE(navSendToIsActive());
    TEST_ASSERT_EQUAL_INT(SEND_TO_IDLE, navSendToGetPhase());
}

static void test_forced_pos_hold_captures_altitude_target(void)
{
    controlSetpoint_t out;
    int32_t targetAltCm = -1;

    navSelfTestStart();
    TEST_ASSERT_FALSE(navGetAltitudeTargetCm(&targetAltCm));

    navForcedPosHoldActivate();
    TEST_ASSERT_TRUE(navForcedPosHoldActive());
    TEST_ASSERT_EQUAL_INT(NAV_MANUAL, navGetMode());
    navSelfTestRun(0, 0, &out);
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_TRUE(navGetAltitudeTargetCm(&targetAltCm));
    TEST_ASSERT_EQUAL_INT32(0, targetAltCm);

    navForcedPosHoldAbort();
    TEST_ASSERT_FALSE(navForcedPosHoldActive());
    TEST_ASSERT_FALSE(navGetAltitudeTargetCm(&targetAltCm));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_internal_send_to_phase_completes_without_a_public_mode);
    RUN_TEST(test_internal_send_to_stick_lock_expires_then_aborts);
    RUN_TEST(test_forced_pos_hold_captures_altitude_target);
    RUN_TEST(test_missing_imu_file_is_rejected_before_stepping);
    RUN_TEST(test_zero_duration_is_rejected);
    RUN_TEST(test_odd_duration_is_rejected);
    RUN_TEST(test_waypoint_overflow_is_rejected);
    RUN_TEST(test_null_waypoints_with_count_is_rejected);
    RUN_TEST(test_waypoint_latitude_out_of_range_is_rejected);
    RUN_TEST(test_waypoint_longitude_out_of_range_is_rejected);
    return UNITY_END();
}
