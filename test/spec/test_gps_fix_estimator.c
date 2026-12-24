/*
 * N3 GPS fix estimator producer host tests.
 *
 * Contract: docs/fc/components/n3-position.md section 2.1 and section 7.
 * References: iNav 8.0 io/gps.c:226-349 (estimator) and :368-444
 * (GPS_FIX/GPS_ESTIMATED_FIX, timeout path).
 */

#include "unity.h"

#include "attitude/quat.h"
#include "config/feature_map.h"
#include "config/param.h"
#include "fake_clock.h"
#include "fc/runtime_config.h"
#include "math/fixed.h"
#include "nav/gnss_solution.h"
#include "nav/gps_fix_estimator.h"
#include "nav/nmea.h"
#include "nav/nav.h"
#include "nav/position.h"
#include "sensors/barometer.h"
#include "sensors/sensor_bus.h"

#include <string.h>

#define T0 3000U

static bool s_featureGps;
static bool s_baroDetected;
static bool s_baroHealthy;
static bool s_everArmed;
static bool s_airValid;
static bool s_windValid;
static bool s_attValid;
static int32_t s_baroAltCm;
static int32_t s_airCms;
static int32_t s_refAirspeed;
static uint16_t s_throttleUs;
static q16_t s_wind[3];
static attitudeSnapshot_t s_att;
static navRthPhase_t s_rthPhase;

bool feature(uint32_t mask)
{
    return (mask & FEATURE_GPS) != 0U && s_featureGps;
}

bool sensorBusBaroDetected(void)
{
    return s_baroDetected;
}

bool baroIsHealthy(void)
{
    return s_baroHealthy;
}

int32_t baroGetLatestAltitude(void)
{
    return s_baroAltCm;
}

bool attitudeGetSnapshot(attitudeSnapshot_t *out)
{
    if (out == NULL || !s_attValid) {
        return false;
    }
    *out = s_att;
    return true;
}

bool bridgeHasValidReading(void)
{
    return s_airValid;
}

float bridgeGetAirspeedCms(void)
{
    return (float)s_airCms;
}

bool windEstimatorValid(void)
{
    return s_windValid;
}

q16_t windEstimatorSpeed(int axis)
{
    if (axis < 0 || axis > 2) {
        return 0;
    }
    return s_wind[axis];
}

bool rcOutputWasEverArmed(void)
{
    return s_everArmed;
}

uint16_t controlGetThrottleUs(void)
{
    return s_throttleUs;
}

int16_t controlGetFixedWingReferenceAirspeed(void)
{
    return (int16_t)s_refAirspeed;
}

navRthPhase_t navRthGetPhase(void)
{
    return s_rthPhase;
}

static gnssFix_t makeFix(int32_t latE7, int32_t lonE7, int32_t altMm,
                         uint32_t timestampMs, uint8_t satellites)
{
    gnssFix_t fix;

    memset(&fix, 0, sizeof(fix));
    fix.latE7 = latE7;
    fix.lonE7 = lonE7;
    fix.altMm = altMm;
    fix.timestampMs = timestampMs;
    fix.fixType = 2U;
    fix.satellites = satellites;
    fix.hdop = 90U;
    fix.ephCm = 120U;
    fix.epvCm = 200U;
    fix.valid = true;
    fix.speedCms = 1500;
    fix.courseCdeg = 0;
    return fix;
}

static void resetFlags(void)
{
    stateFlags = 0;
    flightModeFlags = 0;
}

static void enableAllPrerequisites(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("inav_allow_gps_fix_estimation", 1, &applied));
    stateFlags = AIRPLANE | GPS_FIX_HOME;
    s_baroDetected = true;
    s_baroHealthy = true;
    s_everArmed = true;
}

/* Measured pass-through seeds the estimator baseline at the last fix. */
static gnssFix_t primeEstimator(int32_t latE7, int32_t lonE7)
{
    gnssFix_t origin = makeFix(480000000, 110000000, 500000, T0, 8U);
    gnssFix_t measured = makeFix(latE7, lonE7, 500000, T0, 8U);

    positionSetOrigin(&origin);
    gpsFixEstimatorReset();
    TEST_ASSERT_FALSE(updateEstimatedGPSFix(&measured, T0));
    return measured;
}

static gnssFix_t noFixFrom(const gnssFix_t *measured)
{
    gnssFix_t fix = *measured;

    fix.fixType = 0U;
    fix.satellites = 0U;
    fix.valid = false;
    return fix;
}

void setUp(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramInit());
    resetFlags();
    fakeClockReset(T0);
    positionInit(NULL);
    gpsFixEstimatorReset();

    s_featureGps = true;
    s_baroDetected = false;
    s_baroHealthy = false;
    s_everArmed = false;
    s_airValid = false;
    s_windValid = false;
    s_attValid = true;
    s_baroAltCm = 1000;
    s_airCms = 0;
    s_refAirspeed = 1500;
    s_throttleUs = 1500U;
    s_wind[0] = 0;
    s_wind[1] = 0;
    s_wind[2] = 0;
    s_rthPhase = NAV_RTH_PHASE_IDLE;

    memset(&s_att, 0, sizeof(s_att));
    quatIdentity(&s_att.q);
    s_att.valid = true;

    /* Keep the allow flag at its default OFF until a test enables it. */
    TEST_ASSERT_TRUE(paramGet("inav_allow_gps_fix_estimation", &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
}

void tearDown(void)
{
}

static void test_prerequisite_gates(void)
{
    enableAllPrerequisites();
    TEST_ASSERT_TRUE(canEstimateGPSFix());

    TEST_ASSERT_TRUE(paramSet("inav_allow_gps_fix_estimation", 0, NULL));
    TEST_ASSERT_FALSE(canEstimateGPSFix());
    enableAllPrerequisites();

    stateFlags &= ~AIRPLANE;
    TEST_ASSERT_FALSE(canEstimateGPSFix());
    stateFlags |= AIRPLANE;

    s_baroDetected = false;
    TEST_ASSERT_FALSE(canEstimateGPSFix());
    s_baroDetected = true;

    s_baroHealthy = false;
    TEST_ASSERT_FALSE(canEstimateGPSFix());
    s_baroHealthy = true;

    s_everArmed = false;
    TEST_ASSERT_FALSE(canEstimateGPSFix());
    s_everArmed = true;

    stateFlags &= ~GPS_FIX_HOME;
    TEST_ASSERT_FALSE(canEstimateGPSFix());
    stateFlags |= GPS_FIX_HOME;
    TEST_ASSERT_TRUE(canEstimateGPSFix());
}

static void test_live_settings_apply_without_param_lookup(void)
{
    gnssFix_t measured;
    gnssFix_t estimate;
    int32_t applied = 0;

    enableAllPrerequisites();
    measured = primeEstimator(480001000, 110000000);
    TEST_ASSERT_TRUE(paramSet("gps_min_sats", 9, &applied));
    TEST_ASSERT_EQUAL_INT32(9, applied);
    fakeClockAdvanceMs(1000U);
    estimate = noFixFrom(&measured);

    paramFindIndexReset();
    TEST_ASSERT_TRUE(canEstimateGPSFix());
    TEST_ASSERT_TRUE(updateEstimatedGPSFix(&estimate, fakeClockNowMs()));
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    TEST_ASSERT_EQUAL_UINT8(99U, estimate.satellites);

    TEST_ASSERT_TRUE(paramSet("inav_allow_gps_fix_estimation", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    paramFindIndexReset();
    TEST_ASSERT_FALSE(canEstimateGPSFix());
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
}

static void test_measured_fix_passes_through(void)
{
    gnssFix_t measured;
    gnssFix_t pass;
    gnssFix_t estimate;
    int32_t applied;

    enableAllPrerequisites();
    TEST_ASSERT_TRUE(paramSet("inav_allow_gps_fix_estimation", 1, &applied));
    measured = primeEstimator(480001000, 110000000);
    pass = measured;

    TEST_ASSERT_FALSE(updateEstimatedGPSFix(&pass, T0));
    TEST_ASSERT_EQUAL_INT32(measured.latE7, pass.latE7);
    TEST_ASSERT_EQUAL_INT32(measured.lonE7, pass.lonE7);
    TEST_ASSERT_EQUAL_INT32(measured.altMm, pass.altMm);
    TEST_ASSERT_EQUAL_UINT8(measured.fixType, pass.fixType);
    TEST_ASSERT_EQUAL_UINT8(measured.satellites, pass.satellites);

    fakeClockAdvanceMs(1000U);
    estimate = noFixFrom(&measured);
    TEST_ASSERT_TRUE(updateEstimatedGPSFix(&estimate, fakeClockNowMs()));
    TEST_ASSERT_INT_WITHIN(30, measured.latE7 + 1349, estimate.latE7);
    TEST_ASSERT_INT_WITHIN(2, measured.lonE7, estimate.lonE7);
}

static void test_timeout_estimate_sentinel_fields(void)
{
    gnssFix_t measured;
    gnssFix_t estimate;

    enableAllPrerequisites();
    measured = primeEstimator(480001000, 110000000);
    fakeClockAdvanceMs(1000U);
    estimate = noFixFrom(&measured);

    TEST_ASSERT_TRUE(updateEstimatedGPSFix(&estimate, fakeClockNowMs()));
    TEST_ASSERT_EQUAL_UINT8(2U, estimate.fixType);
    TEST_ASSERT_EQUAL_UINT16(99U, estimate.hdop);
    TEST_ASSERT_EQUAL_UINT8(99U, estimate.satellites);
    TEST_ASSERT_EQUAL_UINT16(100U, estimate.ephCm);
    TEST_ASSERT_EQUAL_UINT16(100U, estimate.epvCm);
    TEST_ASSERT_TRUE(estimate.valid);
    TEST_ASSERT_TRUE(estimate.validVelNE);
    TEST_ASSERT_FALSE(estimate.validVelD);
    TEST_ASSERT_TRUE(estimate.validEPE);
    TEST_ASSERT_FALSE(estimate.validTime);
    TEST_ASSERT_EQUAL_INT32(500000 + 1000 * 10, estimate.altMm);
    TEST_ASSERT_INT_WITHIN(5, 1500, estimate.speedCms);
    TEST_ASSERT_INT_WITHIN(50, 0, estimate.courseCdeg);
    TEST_ASSERT_INT_WITHIN(5, 1500, estimate.velNE_cms[0]);
    TEST_ASSERT_INT_WITHIN(5, 0, estimate.velNE_cms[1]);
    TEST_ASSERT_EQUAL_INT32(0, estimate.velD_cms);
}

static void test_airspeed_uses_reference_when_bridge_is_invalid(void)
{
    gnssFix_t measured;
    gnssFix_t estimate;

    enableAllPrerequisites();
    s_refAirspeed = 1200;
    measured = primeEstimator(480001000, 110000000);
    fakeClockAdvanceMs(1000U);
    estimate = noFixFrom(&measured);

    TEST_ASSERT_TRUE(updateEstimatedGPSFix(&estimate, fakeClockNowMs()));
    TEST_ASSERT_INT_WITHIN(5, 1200, estimate.speedCms);
}

static void test_airspeed_uses_bridge_when_valid(void)
{
    gnssFix_t measured;
    gnssFix_t estimate;

    enableAllPrerequisites();
    s_airValid = true;
    s_airCms = 2000;
    measured = primeEstimator(480001000, 110000000);
    fakeClockAdvanceMs(1000U);
    estimate = noFixFrom(&measured);

    TEST_ASSERT_TRUE(updateEstimatedGPSFix(&estimate, fakeClockNowMs()));
    TEST_ASSERT_INT_WITHIN(5, 2000, estimate.speedCms);
}

static void test_wind_is_added_to_the_air_vector(void)
{
    gnssFix_t measured;
    gnssFix_t estimate;

    enableAllPrerequisites();
    s_windValid = true;
    s_wind[0] = (q16_t)(100L * Q16_ONE);
    s_wind[1] = 0;
    measured = primeEstimator(480001000, 110000000);
    fakeClockAdvanceMs(1000U);
    estimate = noFixFrom(&measured);

    TEST_ASSERT_TRUE(updateEstimatedGPSFix(&estimate, fakeClockNowMs()));
    TEST_ASSERT_INT_WITHIN(5, 1600, estimate.speedCms);
    TEST_ASSERT_INT_WITHIN(5, 1600, estimate.velNE_cms[0]);
}

static void test_landing_detected_forces_zero_horizontal_velocity(void)
{
    gnssFix_t measured;
    gnssFix_t estimate;

    enableAllPrerequisites();
    measured = primeEstimator(480001000, 110000000);
    stateFlags |= LANDING_DETECTED;
    fakeClockAdvanceMs(1000U);
    estimate = noFixFrom(&measured);

    TEST_ASSERT_TRUE(updateEstimatedGPSFix(&estimate, fakeClockNowMs()));
    TEST_ASSERT_EQUAL_INT32(0, estimate.speedCms);
    TEST_ASSERT_EQUAL_INT32(0, estimate.velNE_cms[0]);
    TEST_ASSERT_EQUAL_INT32(0, estimate.velNE_cms[1]);
    TEST_ASSERT_EQUAL_INT32(measured.latE7, estimate.latE7);
    TEST_ASSERT_EQUAL_INT32(measured.lonE7, estimate.lonE7);
}

static void test_rth_landing_with_zero_throttle_forces_zero_velocity(void)
{
    gnssFix_t measured;
    gnssFix_t estimate;

    enableAllPrerequisites();
    measured = primeEstimator(480001000, 110000000);
    s_rthPhase = NAV_RTH_PHASE_LANDING;
    s_throttleUs = 1000U;
    fakeClockAdvanceMs(1000U);
    estimate = noFixFrom(&measured);

    TEST_ASSERT_TRUE(updateEstimatedGPSFix(&estimate, fakeClockNowMs()));
    TEST_ASSERT_EQUAL_INT32(0, estimate.speedCms);
    TEST_ASSERT_EQUAL_INT32(0, estimate.velNE_cms[0]);

    s_throttleUs = 1500U;
    estimate = noFixFrom(&measured);
    fakeClockAdvanceMs(1000U);
    TEST_ASSERT_TRUE(updateEstimatedGPSFix(&estimate, fakeClockNowMs()));
    TEST_ASSERT_TRUE(estimate.speedCms > 0);
}

static void test_gnss_solution_flags_and_timeout_timestamp(void)
{
    gnssFix_t measured;
    gnssFix_t out;

    enableAllPrerequisites();
    primeEstimator(480001000, 110000000);

    gnssSolutionReset();
    gnssSolutionTick();
    measured = makeFix(480000100, 110000000, 500000, T0, 8U);
    gnssSolutionWriteDriver(&measured);
    gnssSolutionPublish(false);
    TEST_ASSERT_TRUE(STATE(GPS_FIX));
    TEST_ASSERT_FALSE(STATE(GPS_ESTIMATED_FIX));
    TEST_ASSERT_TRUE(gnssSolutionHasCommunication());

    fakeClockAdvanceMs(GPS_TIMEOUT_MS + 1U);
    gnssSolutionTick();

    TEST_ASSERT_FALSE(gnssSolutionHasCommunication());
    TEST_ASSERT_TRUE(STATE(GPS_ESTIMATED_FIX));
    TEST_ASSERT_FALSE(STATE(GPS_FIX));
    TEST_ASSERT_TRUE(gnssGetFix(&out));
    TEST_ASSERT_EQUAL_UINT8(2U, out.fixType);
    TEST_ASSERT_EQUAL_UINT8(99U, out.satellites);
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_UINT32(fakeClockNowMs(), out.timestampMs);

    measured = makeFix(480000200, 110000000, 500000, fakeClockNowMs(), 8U);
    gnssSolutionWriteDriver(&measured);
    gnssSolutionPublish(false);
    TEST_ASSERT_TRUE(STATE(GPS_FIX));
    TEST_ASSERT_FALSE(STATE(GPS_ESTIMATED_FIX));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_prerequisite_gates);
    RUN_TEST(test_live_settings_apply_without_param_lookup);
    RUN_TEST(test_measured_fix_passes_through);
    RUN_TEST(test_timeout_estimate_sentinel_fields);
    RUN_TEST(test_airspeed_uses_reference_when_bridge_is_invalid);
    RUN_TEST(test_airspeed_uses_bridge_when_valid);
    RUN_TEST(test_wind_is_added_to_the_air_vector);
    RUN_TEST(test_landing_detected_forces_zero_horizontal_velocity);
    RUN_TEST(test_rth_landing_with_zero_throttle_forces_zero_velocity);
    RUN_TEST(test_gnss_solution_flags_and_timeout_timestamp);
    return UNITY_END();
}
