/*
 * T1 GNSS solution pipeline host tests.
 *
 * Covers the frozen data model, validity rule, protocol timeout timestamps and
 * the RUNNING/LOST/INITIALIZING state machine from iNav gps.c:555-610.
 */

#include "unity.h"

#include <string.h>

#include "config/feature_map.h"
#include "config/param.h"
#include "fake_clock.h"
#include "fc/runtime_config.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"

static int s_restartCount;
static bool s_featureGps;

bool feature(uint32_t mask)
{
    return (mask & FEATURE_GPS) != 0U && s_featureGps;
}

static void restartCallback(void)
{
    s_restartCount++;
}

static gnssFix_t seedFix(uint8_t satellites)
{
    gnssFix_t fix = {0};

    fix.latE7 = 481173000;
    fix.lonE7 = 115166667;
    fix.altMm = 545400;
    fix.speedCms = 250;
    fix.courseCdeg = 9000;
    fix.fixType = 2U;
    fix.satellites = satellites;
    fix.hdop = 90U;
    fix.ephCm = 120U;
    fix.epvCm = 200U;
    fix.valid = true;
    fix.validVelNE = true;
    fix.validVelD = true;
    fix.validEPE = true;
    return fix;
}

static void publishFix(const gnssFix_t *fix)
{
    gnssSolutionWriteDriver(fix);
    gnssSolutionPublish(false);
}

static void publishHilFix(const gnssFix_t *fix)
{
    gnssSolutionWriteHil(fix);
    gnssSolutionPublishHil(false);
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    fakeClockReset(3000U);
    s_restartCount = 0;
    s_featureGps = true;
    gnssSolutionSetRestart(restartCallback);
    gnssSolutionHilReset();
    gnssSolutionReset();
}

void tearDown(void)
{
}

static void test_reset_keeps_position_and_velocity_values(void)
{
    gnssFix_t fix = seedFix(8U);
    gnssFix_t out;

    publishFix(&fix);
    gnssSolutionReset();

    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_EQUAL_UINT16(9999U, out.hdop);
    TEST_ASSERT_EQUAL_UINT16(9999U, out.ephCm);
    TEST_ASSERT_EQUAL_UINT16(9999U, out.epvCm);
    TEST_ASSERT_EQUAL_UINT8(0U, out.fixType);
    TEST_ASSERT_EQUAL_UINT8(0U, out.satellites);
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_FALSE(out.validVelNE);
    TEST_ASSERT_FALSE(out.validVelD);
    TEST_ASSERT_FALSE(out.validEPE);
    TEST_ASSERT_FALSE(out.validTime);
    TEST_ASSERT_EQUAL_INT32(fix.latE7, out.latE7);
    TEST_ASSERT_EQUAL_INT32(fix.lonE7, out.lonE7);
    TEST_ASSERT_EQUAL_INT32(fix.altMm, out.altMm);
    TEST_ASSERT_EQUAL_INT32(fix.speedCms, out.speedCms);
    TEST_ASSERT_EQUAL_INT32(fix.courseCdeg, out.courseCdeg);
}

static void test_validity_requires_3d_fix_and_min_sats(void)
{
    gnssFix_t fix = seedFix(6U);
    gnssFix_t out;

    publishFix(&fix);
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_TRUE(out.validVelNE);
    TEST_ASSERT_TRUE(out.validVelD);
    TEST_ASSERT_TRUE(out.validEPE);

    fix.satellites = 5U;
    publishFix(&fix);
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_FALSE(out.validVelNE);
    TEST_ASSERT_FALSE(out.validVelD);
    TEST_ASSERT_FALSE(out.validEPE);
}

static void test_live_min_sats_setting_applies_without_param_lookup(void)
{
    gnssFix_t fix = seedFix(7U);
    gnssFix_t out;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("gps_min_sats", 8, &applied));
    TEST_ASSERT_EQUAL_INT32(8, applied);
    paramFindIndexReset();
    publishFix(&fix);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_FALSE(out.valid);

    TEST_ASSERT_TRUE(paramSet("gps_min_sats", 7, &applied));
    TEST_ASSERT_EQUAL_INT32(7, applied);
    paramFindIndexReset();
    publishFix(&fix);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_TRUE(out.valid);

    fakeClockReset(3000U);
    paramFindIndexReset();
    gnssSolutionTick();
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    TEST_ASSERT_TRUE(paramGet("gps_min_sats", &applied));
    TEST_ASSERT_EQUAL_INT32(7, applied);
}

/* Acceptance: iNav gps.c:528-536 clears SENSOR_GPS until GPS_BOOT_DELAY
 * (3000 ms).  The solution must not report communication before then, and the
 * boot baseline stays the fixed platformMillis() epoch, not reset time. */
static void test_acceptance_boot_delay_hides_communication(void)
{
    gnssFix_t fix = seedFix(2U);
    gnssFix_t out;
    gnssStats_t stats;

    fakeClockReset(0U);
    gnssSolutionReset();
    s_restartCount = 0;

    gnssSolutionTick();
    publishFix(&fix);
    TEST_ASSERT_FALSE(gnssSolutionHasCommunication());

    fakeClockReset(1000U);
    gnssSolutionTick();
    publishFix(&fix);
    TEST_ASSERT_FALSE(gnssSolutionHasCommunication());

    fakeClockReset(2999U);
    gnssSolutionTick();
    publishFix(&fix);
    TEST_ASSERT_FALSE(gnssSolutionHasCommunication());
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_EQUAL_UINT8(0U, out.fixType);
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_EQUAL_UINT16(9999U, out.hdop);
    TEST_ASSERT_EQUAL_UINT16(9999U, out.ephCm);
    TEST_ASSERT_EQUAL_UINT16(9999U, out.epvCm);
    stats = gnssStatsSnapshot();
    TEST_ASSERT_EQUAL_UINT32(0U, stats.timeouts);
    TEST_ASSERT_EQUAL_INT(0, s_restartCount);

    fakeClockReset(3000U);
    gnssSolutionTick();
    TEST_ASSERT_EQUAL_INT(1, s_restartCount);
    stats = gnssStatsSnapshot();
    TEST_ASSERT_EQUAL_UINT32(0U, stats.timeouts);

    publishFix(&fix);
    TEST_ASSERT_TRUE(gnssSolutionHasCommunication());

    fakeClockReset(4001U);
    gnssSolutionTick();
    TEST_ASSERT_FALSE(gnssSolutionHasCommunication());
}

static void test_timeout_state_machine(void)
{
    gnssFix_t fix = seedFix(8U);
    gnssFix_t out;
    gnssStats_t stats;

    fakeClockReset(3000U);
    gnssSolutionTick();
    TEST_ASSERT_EQUAL_INT(1, s_restartCount);
    stats = gnssStatsSnapshot();
    TEST_ASSERT_EQUAL_UINT32(0U, stats.timeouts);

    publishFix(&fix);
    fakeClockReset(4001U);
    gnssSolutionTick();
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_EQUAL_UINT8(0U, out.fixType);
    TEST_ASSERT_FALSE(out.valid);
    stats = gnssStatsSnapshot();
    TEST_ASSERT_EQUAL_UINT32(0U, stats.timeouts);

    gnssSolutionTick();
    stats = gnssStatsSnapshot();
    TEST_ASSERT_EQUAL_UINT32(1U, stats.timeouts);

    fakeClockAdvanceMs(500U);
    gnssSolutionTick();
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_EQUAL_UINT16(9999U, out.hdop);
    TEST_ASSERT_EQUAL_UINT16(9999U, out.ephCm);
    TEST_ASSERT_EQUAL_UINT16(9999U, out.epvCm);
    TEST_ASSERT_EQUAL_INT32(fix.latE7, out.latE7);
    TEST_ASSERT_EQUAL_INT(2, s_restartCount);
}

static void test_communication_is_independent_of_fix(void)
{
    gnssFix_t fix = seedFix(0);

    TEST_ASSERT_FALSE(gnssSolutionHasCommunication());
    publishFix(&fix);
    TEST_ASSERT_TRUE(gnssSolutionHasCommunication());
    fakeClockAdvanceMs(1000U);
    TEST_ASSERT_TRUE(gnssSolutionHasCommunication());
    fakeClockAdvanceMs(1U);
    gnssSolutionReset();
    TEST_ASSERT_FALSE(gnssSolutionHasCommunication());
}

static void test_publish_records_message_delta_and_timestamp(void)
{
    const uint32_t t0 = 5000U;
    gnssFix_t fix = seedFix(8U);
    gnssFix_t out;
    gnssStats_t stats;

    fakeClockReset(t0);
    publishFix(&fix);

    fakeClockReset(t0 + 100U);
    publishFix(&fix);

    stats = gnssStatsSnapshot();
    TEST_ASSERT_EQUAL_UINT16(100U, stats.lastMessageDt);
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_EQUAL_UINT32(t0 + 100U, out.timestampMs);
}

static void test_hw_status_feature_communication_and_timeouts(void)
{
    gnssFix_t fix = seedFix(8U);

    gnssSolutionReset();
    TEST_ASSERT_EQUAL_UINT8(0U, gnssSolutionHwStatus());

    publishFix(&fix);
    TEST_ASSERT_EQUAL_UINT8(1U, gnssSolutionHwStatus());
    s_featureGps = false;
    TEST_ASSERT_EQUAL_UINT8(0U, gnssSolutionHwStatus());
    s_featureGps = true;

    gnssSolutionReset();
    while (gnssStatsSnapshot().timeouts <= 4U) {
        gnssStatsTimeout();
    }
    TEST_ASSERT_EQUAL_UINT8(2U, gnssSolutionHwStatus());
    TEST_ASSERT_TRUE(gnssSolutionHwStatus() <= 2U);

    s_featureGps = false;
    TEST_ASSERT_EQUAL_UINT8(0U, gnssSolutionHwStatus());
    s_featureGps = true;
}

static void test_hil_fix_publishes_and_wins_over_real(void)
{
    gnssFix_t real = seedFix(8U);
    gnssFix_t hil = seedFix(10U);
    gnssFix_t out;

    hil.latE7 = 123456789;
    hil.lonE7 = 987654321;

    publishFix(&real);
    publishHilFix(&hil);

    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_INT32(hil.latE7, out.latE7);
    TEST_ASSERT_EQUAL_INT32(hil.lonE7, out.lonE7);
    TEST_ASSERT_EQUAL_UINT8(10U, out.satellites);
}

static void test_real_fix_is_ignored_while_hil_owns(void)
{
    gnssFix_t real = seedFix(8U);
    gnssFix_t hil = seedFix(10U);
    gnssFix_t later = seedFix(8U);
    gnssFix_t out;
    gnssStats_t stats;

    hil.latE7 = 123456789;
    later.latE7 = 111;
    later.lonE7 = 222;

    publishFix(&real);
    publishHilFix(&hil);
    stats = gnssStatsSnapshot();

    fakeClockAdvanceMs(50U);
    publishFix(&later);

    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_EQUAL_INT32(hil.latE7, out.latE7);
    TEST_ASSERT_EQUAL_UINT32(3000U, out.timestampMs);
    TEST_ASSERT_EQUAL_UINT16(stats.lastMessageDt, gnssStatsSnapshot().lastMessageDt);
}

static void test_hil_entry_without_sample_preserves_real(void)
{
    gnssFix_t real = seedFix(8U);
    gnssFix_t out;

    publishFix(&real);
    gnssSolutionHilReset();

    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_INT32(real.latE7, out.latE7);
    TEST_ASSERT_TRUE(gnssSolutionHasCommunication());
}

static void test_hil_no_fix_does_not_expose_real_position(void)
{
    gnssFix_t real = seedFix(8U);
    gnssFix_t noFix;
    gnssFix_t out;

    memset(&noFix, 0, sizeof(noFix));

    publishFix(&real);
    publishHilFix(&noFix);

    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_EQUAL_UINT8(0U, out.fixType);
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_FALSE(out.validVelNE);
    TEST_ASSERT_FALSE(out.validVelD);
    TEST_ASSERT_FALSE(out.validEPE);
    TEST_ASSERT_EQUAL_INT32(0, out.latE7);
    TEST_ASSERT_EQUAL_INT32(0, out.lonE7);
    TEST_ASSERT_EQUAL_INT32(0, out.altMm);
    TEST_ASSERT_EQUAL_INT32(0, out.speedCms);
}

static void test_hil_reset_invalidates_and_real_source_resumes(void)
{
    gnssFix_t real = seedFix(8U);
    gnssFix_t hil = seedFix(10U);
    gnssFix_t resumed = seedFix(7U);
    gnssFix_t out;

    hil.latE7 = 123456789;
    resumed.latE7 = 456789012;

    publishFix(&real);
    publishHilFix(&hil);
    TEST_ASSERT_TRUE(STATE(GPS_FIX) != 0U);

    gnssSolutionHilReset();

    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_EQUAL_UINT8(0U, out.fixType);
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_EQUAL_INT32(0, out.latE7);
    TEST_ASSERT_EQUAL_INT32(0, out.lonE7);
    TEST_ASSERT_EQUAL_UINT16(9999U, out.hdop);
    TEST_ASSERT_EQUAL_UINT32(0U, STATE(GPS_FIX));
    TEST_ASSERT_EQUAL_UINT32(0U, STATE(GPS_ESTIMATED_FIX));
    TEST_ASSERT_FALSE(gnssSolutionHasCommunication());

    publishFix(&resumed);
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_INT32(resumed.latE7, out.latE7);
    TEST_ASSERT_TRUE(gnssSolutionHasCommunication());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_reset_keeps_position_and_velocity_values);
    RUN_TEST(test_validity_requires_3d_fix_and_min_sats);
    RUN_TEST(test_communication_is_independent_of_fix);
    RUN_TEST(test_acceptance_boot_delay_hides_communication);
    RUN_TEST(test_timeout_state_machine);
    RUN_TEST(test_publish_records_message_delta_and_timestamp);
    RUN_TEST(test_hw_status_feature_communication_and_timeouts);
    RUN_TEST(test_hil_fix_publishes_and_wins_over_real);
    RUN_TEST(test_real_fix_is_ignored_while_hil_owns);
    RUN_TEST(test_hil_entry_without_sample_preserves_real);
    RUN_TEST(test_hil_no_fix_does_not_expose_real_position);
    RUN_TEST(test_hil_reset_invalidates_and_real_source_resumes);
    RUN_TEST(test_live_min_sats_setting_applies_without_param_lookup);
    return UNITY_END();
}
