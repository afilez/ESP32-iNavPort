/*
 * Z-axis altitude estimator host tests.
 *
 * Covers the acceptance cases in docs/fc/altitude-z-estimator-gap.md:
 * barometer service ground calibration, sign of a pressure decrease, the
 * estimator consuming baroGetLatestAltitude(), baro/GPS agreement and
 * divergence weighting, stale baro, no-GNSS fallback and the fully invalid
 * state.
 */
#include "unity.h"

#include "nav/alt_estimator.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "sensors/barometer.h"

#include <math.h>
#include <string.h>

#define TEST_STEP_MS   100U
#define TEST_MAX_STEPS 400
#define TEST_T0        10000U

static uint32_t s_nowMs;
static bool s_armed;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

bool rcOutputIsArmed(void)
{
    return s_armed;
}

static int32_t altToPressurePa(int32_t altCm)
{
    float ratio = 1.0f - ((float)altCm / BARO_ALTITUDE_SCALE_CM);

    if (ratio < 0.01f) {
        ratio = 0.01f;
    }
    return (int32_t)lrintf(powf(ratio, 5.254999f) *
                           BARO_STANDARD_PRESSURE_PA);
}

static void makeBaro(baroSample_t *baro, int32_t altCm, uint32_t timestampMs)
{
    memset(baro, 0, sizeof(*baro));
    baro->pressurePa = altToPressurePa(altCm);
    baro->temperatureCentiC = 2000;
    baro->timestampMs = timestampMs;
}

static void makeFix(gnssFix_t *fix, int32_t altCm, uint32_t timestampMs,
                    bool valid)
{
    memset(fix, 0, sizeof(*fix));
    fix->latE7 = 0;
    fix->lonE7 = 0;
    fix->altMm = altCm * 10;
    fix->fixType = valid ? 3U : 0U;
    fix->timestampMs = timestampMs;
    fix->valid = valid;
}

static void feedBaro(int32_t altCm, uint32_t timestampMs)
{
    baroSample_t baro;

    makeBaro(&baro, altCm, timestampMs);
    s_nowMs = timestampMs;
    baroUpdate(&baro);
    (void)baroCalculateAltitude();
}

static void startOrigin(void)
{
    gnssFix_t origin;
    baroSample_t ground;

    makeFix(&origin, 0, 0U, true);

    s_nowMs = 0U;
    s_armed = false;
    baroStartCalibration();
    makeBaro(&ground, 0, 0U);
    baroUpdate(&ground);
    (void)baroCalculateAltitude();

    s_nowMs = BARO_CALIBRATION_WINDOW_MS + 1U;
    makeBaro(&ground, 0, s_nowMs);
    baroUpdate(&ground);
    (void)baroCalculateAltitude();

    s_nowMs = TEST_T0;
    altEstimatorReset();
    positionInit(&origin);
}

static void gpsFix(int32_t altCm, uint32_t timestampMs)
{
    gnssFix_t fix;

    makeFix(&fix, altCm, timestampMs, true);
    s_nowMs = timestampMs;
    positionUpdate(&fix);
}

static void gpsDrop(uint32_t timestampMs)
{
    gnssFix_t fix;

    makeFix(&fix, 0, timestampMs, false);
    s_nowMs = timestampMs;
    positionUpdate(&fix);
}

static void step(int32_t baroAltCm, int32_t gpsAltCm, uint32_t timestampMs,
                 bool haveBaro, bool haveGps)
{
    if (haveGps) {
        gpsFix(gpsAltCm, timestampMs);
    } else {
        gpsDrop(timestampMs);
    }

    if (haveBaro) {
        feedBaro(baroAltCm, timestampMs);
    } else {
        s_nowMs = timestampMs;
    }
    altEstimatorUpdate(timestampMs);
}

static void runSteps(int32_t baroAltCm, int32_t gpsAltCm, int count,
                     bool haveBaro, bool haveGps, uint32_t startMs)
{
    uint32_t timestampMs = startMs;
    int i;

    for (i = 0; i < count; i++) {
        step(baroAltCm, gpsAltCm, timestampMs, haveBaro, haveGps);
        timestampMs += TEST_STEP_MS;
    }
}

void setUp(void)
{
    startOrigin();
}

void tearDown(void)
{
}

static void test_sensor_baro_tracks_pressure_but_fused_stays_ground_zero(void)
{
    runSteps(0, 0, 10, true, true, TEST_T0);

    TEST_ASSERT_INT_WITHIN(2, 0, baroGetLatestAltitude());
    TEST_ASSERT_INT_WITHIN(5, 0, altEstimatorGet()->altitudeCm);

    /*
     * Disarmed pressure change: the service altitude follows pressure, while
     * the FIRST_ARM estimator reference keeps the fused Z at ground zero.
     */
    runSteps(800, 0, 20, true, true, TEST_T0 + 1000U);
    TEST_ASSERT_INT_WITHIN(5, 800, baroGetLatestAltitude());
    TEST_ASSERT_INT_WITHIN(5, 0, altEstimatorGet()->altitudeCm);

    runSteps(0, 0, 5, true, true, TEST_T0 + 3000U);
    s_armed = true;
    runSteps(800, 800, 250, true, true, TEST_T0 + 4000U);

    TEST_ASSERT_INT_WITHIN(30, 800, baroGetLatestAltitude());
    TEST_ASSERT_INT_WITHIN(80, 800, altEstimatorGet()->altitudeCm);
}

static void test_pressure_decrease_raises_altitude(void)
{
    runSteps(0, 0, 10, true, true, TEST_T0);
    s_armed = true;

    runSteps(500, 500, 250, true, true, TEST_T0 + 1000U);

    TEST_ASSERT_TRUE(altEstimatorGet()->valid);
    TEST_ASSERT_TRUE(baroGetLatestAltitude() > 300);
    TEST_ASSERT_TRUE(altEstimatorGet()->altitudeCm > 300);
    TEST_ASSERT_TRUE(altEstimatorGet()->climbCms >= 0);
    TEST_ASSERT_INT_WITHIN(5, altEstimatorGet()->altitudeCm * 10,
                           positionGet()->altMm);
}

static void test_estimator_consumes_baro_service_altitude(void)
{
    int i;

    runSteps(0, 0, 10, true, true, TEST_T0);
    s_armed = true;
    runSteps(0, 0, 5, true, true, TEST_T0 + 1000U);

    /* Only the barometer service value changes; altEstimatorUpdate() takes no
     * raw sample. */
    for (i = 0; i < 10; i++) {
        uint32_t timestampMs = TEST_T0 + 1500U + (uint32_t)i * TEST_STEP_MS;

        gpsDrop(timestampMs);
        feedBaro(400, timestampMs);
        altEstimatorUpdate(timestampMs);
    }

    TEST_ASSERT_INT_WITHIN(5, 400, baroGetLatestAltitude());
    TEST_ASSERT_TRUE(altEstimatorBaroValid());
    TEST_ASSERT_TRUE(altEstimatorGet()->altitudeCm > 100);
}

static void test_baro_and_gps_agreement(void)
{
    runSteps(0, 0, 10, true, true, TEST_T0);
    s_armed = true;

    runSteps(500, 500, 250, true, true, TEST_T0 + 1000U);

    TEST_ASSERT_TRUE(altEstimatorGet()->valid);
    TEST_ASSERT_INT_WITHIN(60, 500, altEstimatorGet()->altitudeCm);
}

static void test_gps_wins_when_baro_diverges(void)
{
    runSteps(0, 0, 10, true, true, TEST_T0);
    s_armed = true;

    /* 25 m disagreement: beyond 2 * max_eph_epv, the baro weight fades to 0. */
    runSteps(3000, 500, 300, true, true, TEST_T0 + 1000U);

    TEST_ASSERT_TRUE(altEstimatorGet()->valid);
    TEST_ASSERT_INT_WITHIN(150, 500, altEstimatorGet()->altitudeCm);
    TEST_ASSERT_TRUE(altEstimatorGet()->altitudeCm < 1500);
}

static void test_stale_baro_is_not_valid(void)
{
    runSteps(0, 0, 10, true, true, TEST_T0);
    s_armed = true;

    feedBaro(800, TEST_T0 + 1000U);
    s_nowMs = TEST_T0 + 1000U;
    altEstimatorUpdate(TEST_T0 + 1000U);
    TEST_ASSERT_TRUE(altEstimatorBaroValid());

    /*
     * No new baro sample: the freshness gate goes false, but
     * baroGetLatestAltitude() keeps the last service value.
     */
    gpsFix(800, TEST_T0 + 1300U);
    altEstimatorUpdate(TEST_T0 + 1300U);
    TEST_ASSERT_FALSE(altEstimatorBaroValid());
    TEST_ASSERT_INT_WITHIN(5, 800, baroGetLatestAltitude());

    altEstimatorReset();
    TEST_ASSERT_FALSE(altEstimatorBaroValid());
    TEST_ASSERT_INT_WITHIN(5, 800, baroGetLatestAltitude());
}

static void test_baro_only_fallback_without_gnss(void)
{
    runSteps(0, 0, 10, true, true, TEST_T0);
    s_armed = true;

    runSteps(1000, 0, 300, true, false, TEST_T0 + 1000U);

    TEST_ASSERT_TRUE(altEstimatorGet()->valid);
    TEST_ASSERT_INT_WITHIN(150, 1000, altEstimatorGet()->altitudeCm);
    TEST_ASSERT_TRUE(baroGetLatestAltitude() > 800);
}

static void test_no_sources_is_explicitly_invalid(void)
{
    runSteps(0, 0, 5, true, true, TEST_T0);
    s_armed = true;
    altEstimatorReset();

    runSteps(0, 0, 40, false, false, TEST_T0 + 1000U);

    TEST_ASSERT_FALSE(altEstimatorGet()->valid);
    TEST_ASSERT_FALSE(altEstimatorBaroValid());
    TEST_ASSERT_EQUAL_INT32(0, altEstimatorGet()->climbCms);
}

static void test_velocity_prediction_moves_position(void)
{
    int32_t before;
    int32_t expected;
    int32_t gpsAlt = 0;
    q16_t climb;
    uint32_t timestampMs = TEST_T0 + 1000U;
    int i;

    runSteps(0, 0, 10, true, true, TEST_T0);
    s_armed = true;

    for (i = 0; i < 80; i++) {
        step(gpsAlt, gpsAlt, timestampMs, true, true);
        gpsAlt += 20;
        timestampMs += TEST_STEP_MS;
    }

    climb = altEstimatorGet()->climbCms;
    TEST_ASSERT_TRUE(climb > 50 * Q16_ONE);
    before = altEstimatorGet()->altitudeCm;

    /* No measurement for this step: only the velocity prediction can move Z. */
    step(0, 0, timestampMs, false, false);

    expected = before +
               (int32_t)(((int64_t)climb * TEST_STEP_MS) /
                         ((int64_t)Q16_ONE * 1000));
    TEST_ASSERT_INT_WITHIN(3, expected, altEstimatorGet()->altitudeCm);
}

static void test_fused_altitude_is_published_to_position(void)
{
    runSteps(0, 0, 10, true, true, TEST_T0);
    s_armed = true;

    runSteps(400, 400, 250, true, true, TEST_T0 + 1000U);

    TEST_ASSERT_TRUE(altEstimatorGet()->valid);
    TEST_ASSERT_INT_WITHIN(100, altEstimatorGet()->altitudeCm * 10,
                           positionGet()->altMm);
    TEST_ASSERT_EQUAL_INT32(-(int32_t)altEstimatorGet()->climbCms,
                            positionGet()->vDown);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_sensor_baro_tracks_pressure_but_fused_stays_ground_zero);
    RUN_TEST(test_pressure_decrease_raises_altitude);
    RUN_TEST(test_estimator_consumes_baro_service_altitude);
    RUN_TEST(test_baro_and_gps_agreement);
    RUN_TEST(test_gps_wins_when_baro_diverges);
    RUN_TEST(test_stale_baro_is_not_valid);
    RUN_TEST(test_baro_only_fallback_without_gnss);
    RUN_TEST(test_no_sources_is_explicitly_invalid);
    RUN_TEST(test_velocity_prediction_moves_position);
    RUN_TEST(test_fused_altitude_is_published_to_position);
    return UNITY_END();
}
