/*
 * O4 failsafe service host test.
 *
 * Contract: docs/fc/components/o4-failsafe.md section 7.
 */
#include "unity.h"

#include "failsafe.h"
#include "rc_channels.h"

#include <string.h>

#define T0 1000u

static rcChannels_t s_rc;
static bool s_fakeParamActive;
static int32_t s_fakeDelayDs;
static int32_t s_fakeRecoveryDs;
static bool s_fakeStickActive;
static int32_t s_fakeStickThreshold;

/*
 * Stand-in for the C1 store: the reduced failsafe target does not link
 * param.c, so this strong definition replaces the weak lookup in failsafe.c.
 */
bool paramGet(const char *name, int32_t *out)
{
    if (!s_fakeParamActive) {
        return false;
    }
    if (strcmp(name, "failsafe_delay") == 0) {
        *out = s_fakeDelayDs;
        return true;
    }
    if (strcmp(name, "failsafe_recovery_delay") == 0) {
        *out = s_fakeRecoveryDs;
        return true;
    }
    if (s_fakeStickActive && strcmp(name, "failsafe_stick_threshold") == 0) {
        *out = s_fakeStickThreshold;
        return true;
    }
    return false;
}

static void makeValidFrame(uint32_t nowMs)
{
    memset(&s_rc, 0, sizeof(s_rc));
    s_rc.count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        s_rc.us[i] = RC_CHANNEL_CENTER_US;
    }
    s_rc.valid = true;
    s_rc.lastUpdateMs = nowMs;
}

void setUp(void)
{
    makeValidFrame(T0);
    failsafeInit();
}

void tearDown(void)
{
}

void test_healthy_link_is_ok(void)
{
    failsafeRequest_t request = failsafeEvaluate(&s_rc, T0, true, T0);
    failsafeVerdict_t verdict = failsafeUpdate(&s_rc, T0, true, T0, false);

    TEST_ASSERT_FALSE(request.rcLost);
    TEST_ASSERT_FALSE(request.imuUnhealthy);
    TEST_ASSERT_FALSE(request.navFault);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_OK, verdict.state);
    TEST_ASSERT_FALSE(failsafeRequestActive(&verdict.request));
}

void test_timeout_boundary_is_strictly_greater(void)
{
    failsafeRequest_t request;

    request = failsafeEvaluate(&s_rc, T0 + TARGET_RC_FAILSAFE_MS, true, T0);
    TEST_ASSERT_FALSE(request.rcLost);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_OK,
                          failsafeUpdate(&s_rc, T0 + TARGET_RC_FAILSAFE_MS,
                                         true, T0, false).state);

    request = failsafeEvaluate(&s_rc, T0 + TARGET_RC_FAILSAFE_MS + 1u,
                               true, T0);
    TEST_ASSERT_TRUE(request.rcLost);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST,
                          failsafeUpdate(&s_rc,
                                         T0 + TARGET_RC_FAILSAFE_MS + 1u,
                                         true, T0, false).state);
}

void test_link_lost_confirms_to_failsafe_at_second_threshold(void)
{
    uint32_t lostAt = T0 + TARGET_RC_FAILSAFE_MS + 1u;

    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST,
                          failsafeUpdate(&s_rc, lostAt, true, T0, false).state);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST,
                          failsafeUpdate(&s_rc, lostAt + FAILSAFE_CONFIRM_MS,
                                         true, T0, false).state);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_FAILSAFE,
                          failsafeUpdate(&s_rc,
                                         lostAt + FAILSAFE_CONFIRM_MS + 1u,
                                         true, T0, false).state);
}

void test_invalid_frame_with_fresh_timestamp_is_lost(void)
{
    failsafeRequest_t request;

    s_rc.valid = false;
    request = failsafeEvaluate(&s_rc, T0, true, T0);
    TEST_ASSERT_TRUE(request.rcLost);
}

void test_short_frame_is_lost(void)
{
    failsafeRequest_t request;

    s_rc.count = 3;
    request = failsafeEvaluate(&s_rc, T0, true, T0);
    TEST_ASSERT_TRUE(request.rcLost);
}

void test_imu_validity_and_age(void)
{
    failsafeRequest_t request;

    request = failsafeEvaluate(&s_rc, T0, false, T0);
    TEST_ASSERT_TRUE(request.imuUnhealthy);

    request = failsafeEvaluate(&s_rc, T0, true, T0);
    TEST_ASSERT_FALSE(request.imuUnhealthy);

    request = failsafeEvaluate(&s_rc, T0 + FAILSAFE_IMU_TIMEOUT_MS, true, T0);
    TEST_ASSERT_FALSE(request.imuUnhealthy);

    request = failsafeEvaluate(&s_rc, T0 + FAILSAFE_IMU_TIMEOUT_MS + 1u,
                               true, T0);
    TEST_ASSERT_TRUE(request.imuUnhealthy);
}

void test_nav_fault_is_forwarded(void)
{
    failsafeVerdict_t verdict = failsafeUpdate(&s_rc, T0, true, T0, true);

    TEST_ASSERT_TRUE(verdict.request.navFault);
    TEST_ASSERT_TRUE(failsafeRequestActive(&verdict.request));
    TEST_ASSERT_NOT_EQUAL(FAILSAFE_STATE_OK, verdict.state);
}

void test_null_inputs_are_unhealthy(void)
{
    failsafeRequest_t request = failsafeEvaluate(NULL, T0, true, T0);

    TEST_ASSERT_TRUE(request.rcLost);
    TEST_ASSERT_TRUE(failsafeRequestActive(NULL));
}

void test_zero_and_backwards_time_do_not_trigger(void)
{
    failsafeRequest_t request;
    failsafeVerdict_t verdict;

    makeValidFrame(0u);
    request = failsafeEvaluate(&s_rc, 0u, true, 0u);
    TEST_ASSERT_FALSE(failsafeRequestActive(&request));
    failsafeInit();
    verdict = failsafeUpdate(&s_rc, 0u, true, 0u, false);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_OK, verdict.state);

    makeValidFrame(5000u);
    request = failsafeEvaluate(&s_rc, 1000u, true, 5000u);
    TEST_ASSERT_FALSE(failsafeRequestActive(&request));
    failsafeInit();
    verdict = failsafeUpdate(&s_rc, 1000u, true, 5000u, false);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_OK, verdict.state);
}

void test_wrap_safe_timeout(void)
{
    failsafeRequest_t request;

    makeValidFrame(0xFFFFFFF0u);
    request = failsafeEvaluate(&s_rc, 0x00000010u, true, 0xFFFFFFF0u);
    TEST_ASSERT_FALSE(request.rcLost);
    TEST_ASSERT_FALSE(request.imuUnhealthy);

    request = failsafeEvaluate(&s_rc, 0x00000080u, true, 0xFFFFFFF0u);
    TEST_ASSERT_TRUE(request.rcLost);
}

void test_recovery_requires_fresh_frame_and_holds_safe_output(void)
{
    failsafeVerdict_t verdict;
    uint32_t lostAt = T0 + TARGET_RC_FAILSAFE_MS + 1u;
    uint32_t freshAt = lostAt + 50u;

    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST,
                          failsafeUpdate(&s_rc, lostAt, true, T0, false).state);

    /* A fresh valid frame starts recovery, but safe output is held. */
    s_rc.lastUpdateMs = freshAt;
    verdict = failsafeUpdate(&s_rc, freshAt, true, freshAt, false);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_RECOVERING, verdict.state);
    TEST_ASSERT_TRUE(failsafeRequestActive(&verdict.request));

    verdict = failsafeUpdate(&s_rc, freshAt + FAILSAFE_RECOVERY_MS,
                             true, freshAt + FAILSAFE_RECOVERY_MS, false);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_RECOVERING, verdict.state);
    TEST_ASSERT_TRUE(failsafeRequestActive(&verdict.request));

    s_rc.lastUpdateMs = freshAt + FAILSAFE_RECOVERY_MS + 1u;
    verdict = failsafeUpdate(&s_rc, freshAt + FAILSAFE_RECOVERY_MS + 1u,
                             true, freshAt + FAILSAFE_RECOVERY_MS + 1u, false);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_OK, verdict.state);
    TEST_ASSERT_FALSE(failsafeRequestActive(&verdict.request));
}

void test_recovery_does_not_complete_without_fresh_frame(void)
{
    failsafeVerdict_t verdict;
    uint32_t lostAt = T0 + TARGET_RC_FAILSAFE_MS + 1u;

    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST,
                          failsafeUpdate(&s_rc, lostAt, true, T0, false).state);
    s_rc.valid = false;
    verdict = failsafeUpdate(&s_rc, lostAt + FAILSAFE_RECOVERY_MS + 1u,
                             true, T0, false);
    TEST_ASSERT_NOT_EQUAL(FAILSAFE_STATE_OK, verdict.state);
    TEST_ASSERT_TRUE(failsafeRequestActive(&verdict.request));
}

void test_no_flapping_at_the_recovery_boundary(void)
{
    failsafeVerdict_t verdict;
    uint32_t lostAt = T0 + TARGET_RC_FAILSAFE_MS + 1u;
    uint32_t freshAt = lostAt + 10u;

    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST,
                          failsafeUpdate(&s_rc, lostAt, true, T0, false).state);

    s_rc.lastUpdateMs = freshAt;
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_RECOVERING,
                          failsafeUpdate(&s_rc, freshAt, true, freshAt,
                                         false).state);

    /* The frame goes stale again inside the recovery window: back to lost. */
    verdict = failsafeUpdate(&s_rc, freshAt + TARGET_RC_FAILSAFE_MS + 1u,
                             true, freshAt, false);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST, verdict.state);

    s_rc.lastUpdateMs = freshAt + TARGET_RC_FAILSAFE_MS + 2u;
    verdict = failsafeUpdate(&s_rc, freshAt + TARGET_RC_FAILSAFE_MS + 2u,
                             true, freshAt, false);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_RECOVERING, verdict.state);
    TEST_ASSERT_TRUE(failsafeRequestActive(&verdict.request));
}

void test_disarmed_frame_stays_ok_and_still_failsafes(void)
{
    failsafeVerdict_t verdict;

    s_rc.us[4] = 1000u;
    verdict = failsafeUpdate(&s_rc, T0, true, T0, false);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_OK, verdict.state);
    TEST_ASSERT_FALSE(failsafeRequestActive(&verdict.request));

    verdict = failsafeUpdate(&s_rc, T0 + TARGET_RC_FAILSAFE_MS + 1u,
                             true, T0, false);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST, verdict.state);
    TEST_ASSERT_TRUE(failsafeRequestActive(&verdict.request));
}

void test_injection_matrix(void)
{
    for (uint8_t mask = 0; mask < 8u; mask++) {
        bool rcLost = (mask & 0x01u) != 0u;
        bool imuBad = (mask & 0x02u) != 0u;
        bool navBad = (mask & 0x04u) != 0u;
        failsafeVerdict_t verdict;

        makeValidFrame(T0);
        failsafeInit();
        s_rc.valid = !rcLost;
        verdict = failsafeUpdate(&s_rc, T0, !imuBad, T0, navBad);

        TEST_ASSERT_EQUAL_INT(rcLost, verdict.request.rcLost);
        TEST_ASSERT_EQUAL_INT(imuBad, verdict.request.imuUnhealthy);
        TEST_ASSERT_EQUAL_INT(navBad, verdict.request.navFault);
        TEST_ASSERT_EQUAL_INT(!(rcLost || navBad),
                              verdict.state == FAILSAFE_STATE_OK);
        TEST_ASSERT_EQUAL_INT(rcLost || navBad,
                              failsafeRequestActive(&verdict.request));
    }
}

void test_imu_fault_alone_is_advisory(void)
{
    failsafeVerdict_t verdict = failsafeUpdate(&s_rc, T0, false, T0, false);

    TEST_ASSERT_TRUE(verdict.request.imuUnhealthy);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_OK, verdict.state);
    TEST_ASSERT_FALSE(failsafeRequestActive(&verdict.request));
}

void test_rc_loss_triggers_with_healthy_or_missing_imu(void)
{
    failsafeVerdict_t healthy = failsafeUpdate(
        &s_rc, T0 + TARGET_RC_FAILSAFE_MS + 1u, true, T0, false);
    failsafeVerdict_t noImu;

    TEST_ASSERT_TRUE(healthy.request.rcLost);
    TEST_ASSERT_FALSE(healthy.request.imuUnhealthy);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST, healthy.state);
    TEST_ASSERT_TRUE(failsafeRequestActive(&healthy.request));

    failsafeInit();
    noImu = failsafeUpdate(&s_rc, T0 + TARGET_RC_FAILSAFE_MS + 1u,
                           false, T0, false);
    TEST_ASSERT_TRUE(noImu.request.rcLost);
    TEST_ASSERT_TRUE(noImu.request.imuUnhealthy);
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST, noImu.state);
    TEST_ASSERT_TRUE(failsafeRequestActive(&noImu.request));
}

void test_stale_rc_and_stale_imu_together(void)
{
    failsafeRequest_t request = failsafeEvaluate(
        &s_rc, T0 + FAILSAFE_IMU_TIMEOUT_MS + 1u, true,
        T0);

    TEST_ASSERT_TRUE(request.rcLost);
    TEST_ASSERT_TRUE(request.imuUnhealthy);
}

void test_stick_motion_uses_the_roll_pitch_yaw_sum(void)
{
    TEST_ASSERT_FALSE(failsafeSticksMoving(&s_rc));
    TEST_ASSERT_FALSE(failsafeSticksMoving(NULL));

    s_rc.us[0] = RC_CHANNEL_CENTER_US + 49;
    TEST_ASSERT_FALSE(failsafeSticksMoving(&s_rc));

    s_rc.us[0] = RC_CHANNEL_CENTER_US + 50;
    TEST_ASSERT_TRUE(failsafeSticksMoving(&s_rc));

    s_rc.us[0] = RC_CHANNEL_CENTER_US;
    s_rc.us[1] = RC_CHANNEL_CENTER_US - 25;
    s_rc.us[3] = RC_CHANNEL_CENTER_US + 25;
    TEST_ASSERT_TRUE(failsafeSticksMoving(&s_rc));

    s_fakeStickThreshold = 0;
    s_fakeStickActive = true;
    failsafeInit();
    TEST_ASSERT_TRUE(failsafeSticksMoving(&s_rc));
    s_fakeStickActive = false;
    failsafeInit();
}

void test_configured_delay_is_loaded(void)
{
    s_fakeDelayDs = 5;
    s_fakeRecoveryDs = 5;
    s_fakeParamActive = true;
    failsafeInit();
    makeValidFrame(T0);

    TEST_ASSERT_FALSE(failsafeEvaluate(&s_rc, T0 + 400u, true, T0).rcLost);
    TEST_ASSERT_TRUE(failsafeEvaluate(&s_rc, T0 + 501u, true, T0).rcLost);

    s_fakeParamActive = false;
}

static void driveToConfirmedFailsafe(void)
{
    uint32_t lostAt = T0 + TARGET_RC_FAILSAFE_MS + 1u;

    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST,
                          failsafeUpdate(&s_rc, lostAt, true, T0, false).state);
    TEST_ASSERT_EQUAL_INT(
        FAILSAFE_STATE_FAILSAFE,
        failsafeUpdate(&s_rc, lostAt + FAILSAFE_CONFIRM_MS + 1u, true, T0,
                       false).state);
}

void test_navigation_requires_confirmed_rth(void)
{
    failsafeInit();
    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_DROP_IT;

    TEST_ASSERT_FALSE(failsafeNavigationActive());
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_OK,
                          failsafeUpdate(&s_rc, T0, true, T0, false).state);
    TEST_ASSERT_FALSE(failsafeNavigationActive());

    uint32_t lostAt = T0 + TARGET_RC_FAILSAFE_MS + 1u;

    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_LINK_LOST,
                          failsafeUpdate(&s_rc, lostAt, true, T0, false).state);
    TEST_ASSERT_FALSE(failsafeNavigationActive());

    TEST_ASSERT_EQUAL_INT(
        FAILSAFE_STATE_FAILSAFE,
        failsafeUpdate(&s_rc, lostAt + FAILSAFE_CONFIRM_MS + 1u, true, T0,
                       false).state);
    TEST_ASSERT_TRUE(failsafeNavigationActive());

    uint32_t freshAt = lostAt + FAILSAFE_CONFIRM_MS + 2u;

    s_rc.lastUpdateMs = freshAt;
    TEST_ASSERT_EQUAL_INT(FAILSAFE_STATE_RECOVERING,
                          failsafeUpdate(&s_rc, freshAt, true, freshAt,
                                         false).state);
    TEST_ASSERT_FALSE(failsafeNavigationActive());
}

void test_navigation_inactive_for_non_rth_procedures(void)
{
    static const uint8_t procedures[] = {
        FAILSAFE_PROCEDURE_AUTO_LANDING,
        FAILSAFE_PROCEDURE_DROP_IT,
        FAILSAFE_PROCEDURE_NONE,
    };

    for (uint8_t i = 0; i < sizeof(procedures) / sizeof(procedures[0]); i++) {
        failsafeInit();
        s_failsafeConfig.failsafe_procedure = procedures[i];
        s_failsafeConfig.failsafe_min_distance_procedure =
            FAILSAFE_PROCEDURE_DROP_IT;
        driveToConfirmedFailsafe();
        TEST_ASSERT_FALSE(failsafeNavigationActive());
    }
}

/*
 * The getter reports the configured procedure until the confirmation window
 * latches one.  iNav failsafeSetActiveProcedure() (flight/failsafe.c:234-236)
 * makes that latch independent of later configuration writes.
 */
void test_active_procedure_tracks_config_then_latches(void)
{
    failsafeInit();
    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_DROP_IT;
    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_DROP_IT;

    TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_DROP_IT,
                          failsafeGetActiveProcedure());

    driveToConfirmedFailsafe();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_DROP_IT,
                          failsafeGetActiveProcedure());

    /* A later configuration write cannot rewrite the active procedure. */
    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_DROP_IT,
                          failsafeGetActiveProcedure());
    TEST_ASSERT_FALSE(failsafeNavigationActive());
}

void test_procedure_active_helpers_match_four_values(void)
{
    static const uint8_t procedures[] = {
        FAILSAFE_PROCEDURE_AUTO_LANDING,
        FAILSAFE_PROCEDURE_DROP_IT,
        FAILSAFE_PROCEDURE_RTH,
        FAILSAFE_PROCEDURE_NONE,
    };

    for (uint8_t i = 0; i < sizeof(procedures) / sizeof(procedures[0]); i++) {
        failsafeInit();
        s_failsafeConfig.failsafe_procedure = procedures[i];
        s_failsafeConfig.failsafe_min_distance_procedure =
            FAILSAFE_PROCEDURE_DROP_IT;
        driveToConfirmedFailsafe();

        TEST_ASSERT_EQUAL_INT(procedures[i],
                              failsafeGetActiveProcedure());
        for (uint8_t p = 0; p < 4u; p++) {
            TEST_ASSERT_EQUAL_INT(p == procedures[i],
                                  failsafeProcedureActive(
                                      (failsafeProcedure_e)p));
        }
        TEST_ASSERT_EQUAL_INT(procedures[i] == FAILSAFE_PROCEDURE_RTH,
                              failsafeNavigationActive());
    }
}

void test_navigation_ignores_unselected_min_distance_procedure(void)
{
    failsafeInit();
    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_DROP_IT;
    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_RTH;
    driveToConfirmedFailsafe();

    TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_DROP_IT,
                          failsafeGetActiveProcedure());
    TEST_ASSERT_FALSE(failsafeNavigationActive());
}

static void setGpsContext(bool gpsFix, bool homeSet, uint32_t distanceCm)
{
    failsafeGpsContext_t context = { gpsFix, homeSet, distanceCm };

    failsafeSetGpsContext(&context);
}

static void configureMinDistance(uint16_t minDistanceCm)
{
    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_DROP_IT;
    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_RTH;
    s_failsafeConfig.failsafe_min_distance = minDistanceCm;
}

void test_gps_context_is_cleared_by_init(void)
{
    failsafeInit();
    setGpsContext(true, true, 1u);
    failsafeInit();
    configureMinDistance(1000u);

    driveToConfirmedFailsafe();

    TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_DROP_IT,
                          failsafeGetActiveProcedure());
    TEST_ASSERT_FALSE(failsafeNavigationActive());
}

void test_min_distance_requires_gps_fix_and_home(void)
{
    static const bool pairs[][2] = {
        { false, false },
        { false, true },
        { true, false },
    };

    for (uint8_t i = 0; i < sizeof(pairs) / sizeof(pairs[0]); i++) {
        failsafeInit();
        configureMinDistance(1000u);
        setGpsContext(pairs[i][0], pairs[i][1], 1u);

        driveToConfirmedFailsafe();

        TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_DROP_IT,
                              failsafeGetActiveProcedure());
        TEST_ASSERT_FALSE(failsafeNavigationActive());
    }
}

void test_min_distance_below_threshold_selects_alternate(void)
{
    failsafeInit();
    configureMinDistance(1000u);
    setGpsContext(true, true, 999u);

    driveToConfirmedFailsafe();

    TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_RTH,
                          failsafeGetActiveProcedure());
    TEST_ASSERT_TRUE(failsafeNavigationActive());
}

void test_min_distance_boundary_equal_keeps_default(void)
{
    failsafeInit();
    configureMinDistance(1000u);
    setGpsContext(true, true, 1000u);

    driveToConfirmedFailsafe();

    TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_DROP_IT,
                          failsafeGetActiveProcedure());
    TEST_ASSERT_FALSE(failsafeNavigationActive());
}

void test_zero_min_distance_disables_alternate(void)
{
    failsafeInit();
    configureMinDistance(0u);
    setGpsContext(true, true, 0u);

    driveToConfirmedFailsafe();

    TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_DROP_IT,
                          failsafeGetActiveProcedure());
    TEST_ASSERT_FALSE(failsafeNavigationActive());
}

void test_rth_owner_prefers_confirmed_failsafe(void)
{
    failsafeInit();
    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_DROP_IT;

    TEST_ASSERT_EQUAL_INT(FAILSAFE_NAV_OWNER_NONE,
                          failsafeResolveNavOwner(false));
    TEST_ASSERT_EQUAL_INT(FAILSAFE_NAV_OWNER_RC_MODE,
                          failsafeResolveNavOwner(true));

    driveToConfirmedFailsafe();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_NAV_OWNER_FAILSAFE,
                          failsafeResolveNavOwner(false));
    TEST_ASSERT_EQUAL_INT(FAILSAFE_NAV_OWNER_FAILSAFE,
                          failsafeResolveNavOwner(true));
}

void test_rth_owner_not_rewritten_by_non_rth_procedures(void)
{
    failsafeInit();
    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_DROP_IT;
    driveToConfirmedFailsafe();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_NAV_OWNER_FAILSAFE,
                          failsafeResolveNavOwner(true));

    failsafeInit();
    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_DROP_IT;
    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_DROP_IT;
    driveToConfirmedFailsafe();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_NAV_OWNER_NONE,
                          failsafeResolveNavOwner(true));
    TEST_ASSERT_FALSE(failsafeNavigationActive());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_healthy_link_is_ok);
    RUN_TEST(test_timeout_boundary_is_strictly_greater);
    RUN_TEST(test_link_lost_confirms_to_failsafe_at_second_threshold);
    RUN_TEST(test_invalid_frame_with_fresh_timestamp_is_lost);
    RUN_TEST(test_short_frame_is_lost);
    RUN_TEST(test_imu_validity_and_age);
    RUN_TEST(test_nav_fault_is_forwarded);
    RUN_TEST(test_null_inputs_are_unhealthy);
    RUN_TEST(test_zero_and_backwards_time_do_not_trigger);
    RUN_TEST(test_wrap_safe_timeout);
    RUN_TEST(test_recovery_requires_fresh_frame_and_holds_safe_output);
    RUN_TEST(test_recovery_does_not_complete_without_fresh_frame);
    RUN_TEST(test_no_flapping_at_the_recovery_boundary);
    RUN_TEST(test_disarmed_frame_stays_ok_and_still_failsafes);
    RUN_TEST(test_injection_matrix);
    RUN_TEST(test_imu_fault_alone_is_advisory);
    RUN_TEST(test_rc_loss_triggers_with_healthy_or_missing_imu);
    RUN_TEST(test_stale_rc_and_stale_imu_together);
    RUN_TEST(test_stick_motion_uses_the_roll_pitch_yaw_sum);
    RUN_TEST(test_configured_delay_is_loaded);
    RUN_TEST(test_navigation_requires_confirmed_rth);
    RUN_TEST(test_navigation_inactive_for_non_rth_procedures);
    RUN_TEST(test_active_procedure_tracks_config_then_latches);
    RUN_TEST(test_procedure_active_helpers_match_four_values);
    RUN_TEST(test_navigation_ignores_unselected_min_distance_procedure);
    RUN_TEST(test_gps_context_is_cleared_by_init);
    RUN_TEST(test_min_distance_requires_gps_fix_and_home);
    RUN_TEST(test_min_distance_below_threshold_selects_alternate);
    RUN_TEST(test_min_distance_boundary_equal_keeps_default);
    RUN_TEST(test_zero_min_distance_disables_alternate);
    RUN_TEST(test_rth_owner_prefers_confirmed_failsafe);
    RUN_TEST(test_rth_owner_not_rewritten_by_non_rth_procedures);
    return UNITY_END();
}
