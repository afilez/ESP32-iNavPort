/*
 * N3 position estimator host tests.
 *
 * Contract: docs/fc/components/n3-position.md section 7.
 * The double reference is test-only; production code is integer-only.
 */

#include "unity.h"

#include "attitude/attitude.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "float_ref.h"

#include <math.h>
#include <string.h>

static uint32_t s_nowMs;

static bool s_headingValid;
static bool s_attitudeValid;
static bool s_preparedValid;
static attitudeSnapshot_t s_attitude;
static imuSample_t s_prepared;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

bool attitudeGetSnapshot(attitudeSnapshot_t *out)
{
    if (out == NULL || !s_attitudeValid) {
        return false;
    }
    *out = s_attitude;
    return true;
}

bool attitudeGetPreparedImu(imuSample_t *out)
{
    if (out == NULL || !s_preparedValid) {
        return false;
    }
    *out = s_prepared;
    return true;
}

bool attitudeHeadingValid(void)
{
    return s_headingValid;
}

static void makeFix(gnssFix_t *fix, int32_t latE7, int32_t lonE7,
                    int32_t altMm, uint32_t timestampMs, bool valid)
{
    memset(fix, 0, sizeof(*fix));
    fix->latE7 = latE7;
    fix->lonE7 = lonE7;
    fix->altMm = altMm;
    fix->fixType = valid ? 3U : 0U;
    fix->timestampMs = timestampMs;
    fix->valid = valid;
}

static void setNedVelocity(gnssFix_t *fix, int32_t northCms, int32_t eastCms)
{
    fix->velNE_cms[0] = northCms;
    fix->velNE_cms[1] = eastCms;
    fix->validVelNE = true;
}

static double referenceNorthCm(int32_t latE7, int32_t originLatE7)
{
    return floatRefNorthM((double)latE7, (double)originLatE7) * 100.0;
}

static double referenceEastCm(int32_t lonE7, int32_t originLonE7,
                              int32_t originLatE7)
{
    return floatRefEastM((double)lonE7, (double)originLonE7,
                         (double)originLatE7) * 100.0;
}

void setUp(void)
{
    s_nowMs = 0U;
    s_headingValid = false;
    s_attitudeValid = false;
    s_preparedValid = false;
    memset(&s_attitude, 0, sizeof(s_attitude));
    memset(&s_prepared, 0, sizeof(s_prepared));
    positionInit(NULL);
}

void tearDown(void)
{
}

static void test_known_coordinates_centimetres(void)
{
    const int32_t originLat = 480000000;
    const int32_t originLon = 110000000;
    gnssFix_t origin;
    gnssFix_t fix;
    const position_t *pos;

    makeFix(&origin, originLat, originLon, 500000, 1000U, true);
    makeFix(&fix, originLat + 100000, originLon + 100000, 500000, 1000U,
            true);
    s_nowMs = 1000U;
    positionInit(&origin);
    positionUpdate(&fix);

    pos = positionGet();
    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_TRUE(pos->originSet);
    TEST_ASSERT_INT_WITHIN(
        100, (int)lround(referenceNorthCm(fix.latE7, originLat)),
        pos->northCm);
    TEST_ASSERT_INT_WITHIN(
        100, (int)lround(referenceEastCm(fix.lonE7, originLon, originLat)),
        pos->eastCm);
}

static void test_home_captured_once_and_origin_stays(void)
{
    gnssFix_t first;
    gnssFix_t second;
    gnssFix_t third;
    const position_t *pos;
    int32_t firstNorth;

    makeFix(&first, 100000000, 200000000, 0, 1000U, true);
    makeFix(&second, 100001000, 200001000, 0, 1100U, true);
    makeFix(&third, 100002000, 200002000, 0, 1200U, true);

    s_nowMs = 1000U;
    positionUpdate(&first);
    pos = positionGet();
    TEST_ASSERT_TRUE(pos->originSet);
    TEST_ASSERT_EQUAL_INT32(0, pos->northCm);
    TEST_ASSERT_EQUAL_INT32(0, pos->eastCm);

    s_nowMs = 1100U;
    positionUpdate(&second);
    firstNorth = pos->northCm;
    TEST_ASSERT_TRUE(firstNorth > 0);
    TEST_ASSERT_TRUE(pos->eastCm > 0);

    s_nowMs = 1200U;
    positionUpdate(&third);
    TEST_ASSERT_TRUE(pos->northCm > firstNorth);
    TEST_ASSERT_INT_WITHIN(
        100, (int)lround(referenceNorthCm(third.latE7, first.latE7)),
        pos->northCm);
}

static void test_distance_quadrants_and_signs(void)
{
    const int32_t signs[4][2] = {
        {1, 1},
        {1, -1},
        {-1, 1},
        {-1, -1},
    };
    unsigned int i;

    for (i = 0; i < 4U; i++) {
        gnssFix_t origin;
        gnssFix_t fix;
        const position_t *pos;

        positionInit(NULL);
        makeFix(&origin, 0, 0, 0, 1000U, true);
        makeFix(&fix, signs[i][0] * 500, signs[i][1] * 500, 0, 1100U, true);
        s_nowMs = 1100U;
        positionUpdate(&origin);
        positionUpdate(&fix);

        pos = positionGet();
        TEST_ASSERT_TRUE(pos->northCm > 0 ? signs[i][0] > 0
                                          : signs[i][0] < 0);
        TEST_ASSERT_TRUE(pos->eastCm > 0 ? signs[i][1] > 0
                                         : signs[i][1] < 0);
    }
}

static void test_one_km_track_reconstruction(void)
{
    gnssFix_t fix;
    const position_t *pos;
    int32_t stepE7 = 3200;
    int32_t finalLatE7 = 0;
    int32_t finalLonE7 = 0;
    int i;

    makeFix(&fix, 0, 0, 0, 1000U, true);
    s_nowMs = 1000U;
    positionUpdate(&fix);

    for (i = 1; i <= 20; i++) {
        finalLatE7 = stepE7 * i;
        finalLonE7 = stepE7 * i;
        makeFix(&fix, finalLatE7, finalLonE7, 0, 1000U + (uint32_t)i * 1000U,
                true);
        s_nowMs = fix.timestampMs;
        positionUpdate(&fix);
    }

    pos = positionGet();
    TEST_ASSERT_INT_WITHIN(
        200, (int)lround(referenceNorthCm(finalLatE7, 0)), pos->northCm);
    TEST_ASSERT_INT_WITHIN(
        200, (int)lround(referenceEastCm(finalLonE7, 0, 0)), pos->eastCm);
}

static void test_distance_squared_reference(void)
{
    position_t a = {0};
    position_t b = {0};

    b.northCm = 100;
    TEST_ASSERT_EQUAL_INT64(10000LL, positionDistanceSqCm(&a, &b));

    b.northCm = 100000;
    TEST_ASSERT_EQUAL_INT64(10000000000LL, positionDistanceSqCm(&a, &b));

    b.northCm = 10000000;
    TEST_ASSERT_EQUAL_INT64(100000000000000LL, positionDistanceSqCm(&a, &b));

    a.northCm = 300;
    a.eastCm = 400;
    b.northCm = 0;
    b.eastCm = 0;
    TEST_ASSERT_EQUAL_INT64(250000LL, positionDistanceSqCm(&a, &b));
}

static void test_altitude_delta_and_vertical_speed(void)
{
    gnssFix_t origin;
    gnssFix_t climb;
    const position_t *pos;

    makeFix(&origin, 0, 0, 100000, 1000U, true);
    makeFix(&climb, 0, 0, 110000, 2000U, true);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 2000U;
    positionUpdate(&climb);

    pos = positionGet();
    TEST_ASSERT_EQUAL_INT32(10000, pos->altMm);
    TEST_ASSERT_EQUAL_INT32(-10 * 65536, pos->vDown);
}

/*
 * navUpdate() runs at 100 Hz while GNSS delivers fixes at 10 Hz, so the same
 * fix reaches positionUpdate() again between GNSS updates.  Reprocessing it
 * would derive dtMs == 0 and zero the vertical estimate; the last valid fix
 * state must survive until a new timestamp arrives.
 */
static void test_duplicate_fix_preserves_velocity(void)
{
    gnssFix_t origin;
    gnssFix_t climb;
    const position_t *pos;
    int32_t vDown;
    int32_t vNorth;
    int32_t vEast;
    int32_t altMm;
    int32_t northCm;
    int32_t eastCm;
    uint32_t timestampMs;

    makeFix(&origin, 0, 0, 100000, 1000U, true);
    makeFix(&climb, 0, 0, 110000, 2000U, true);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 2000U;
    positionUpdate(&climb);

    pos = positionGet();
    TEST_ASSERT_EQUAL_INT32(-10 * 65536, pos->vDown);

    vDown = pos->vDown;
    vNorth = pos->vNorth;
    vEast = pos->vEast;
    altMm = pos->altMm;
    northCm = pos->northCm;
    eastCm = pos->eastCm;
    timestampMs = pos->timestampMs;

    /* Same fix timestamp arrives again on the next 100 Hz nav tick. */
    s_nowMs = 2010U;
    positionUpdate(&climb);

    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_EQUAL_INT32(vDown, pos->vDown);
    TEST_ASSERT_EQUAL_INT32(vNorth, pos->vNorth);
    TEST_ASSERT_EQUAL_INT32(vEast, pos->vEast);
    TEST_ASSERT_EQUAL_INT32(altMm, pos->altMm);
    TEST_ASSERT_EQUAL_INT32(northCm, pos->northCm);
    TEST_ASSERT_EQUAL_INT32(eastCm, pos->eastCm);
    TEST_ASSERT_EQUAL_UINT32(timestampMs, pos->timestampMs);
    TEST_ASSERT_EQUAL_UINT32(10U, pos->fixAgeMs);
}

static void test_raw_altitude_delta_survives_fused_publish(void)
{
    gnssFix_t origin;
    gnssFix_t first;
    gnssFix_t second;
    const position_t *pos;

    makeFix(&origin, 0, 0, 100000, 1000U, true);
    makeFix(&first, 0, 0, 110000, 2000U, true);
    makeFix(&second, 0, 0, 115000, 3000U, true);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 2000U;
    positionUpdate(&first);

    /* The Z estimator overwrites the published values between GNSS fixes. */
    positionSetAltitude(500000, 12345);

    s_nowMs = 3000U;
    positionUpdate(&second);

    pos = positionGet();
    TEST_ASSERT_EQUAL_INT32(15000, pos->gpsAltMm);
    TEST_ASSERT_EQUAL_INT32(-5 * 65536, pos->gpsVDown);
}

static void test_velocity_from_position_delta(void)
{
    gnssFix_t origin;
    gnssFix_t move;
    const position_t *pos;
    int fullDelta;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&move, 4500, 0, 0, 2000U, true);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 2000U;
    positionUpdate(&move);

    pos = positionGet();
    fullDelta = (int)lround((double)pos->northCm * 65536.0 / 100.0);
    /* iNav 8.0 navigation_pos_estimator.c:238-239 averages the new
       coordinate-derived velocity with the previous estimate, which starts at
       zero. */
    TEST_ASSERT_INT_WITHIN(100, fullDelta / 2, pos->vNorth);
    TEST_ASSERT_INT_WITHIN(10, 0, pos->vEast);
}

static void test_gnss_fallback_velocity_and_heading(void)
{
    gnssFix_t origin;
    gnssFix_t move;
    const position_t *pos;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    /* A duplicate timestamp is now ignored, so force dtValid to fail with a
       timestamp gap beyond GPS_TIMEOUT_MS while the fix itself is fresh. */
    makeFix(&move, 100, 0, 0, 1000U + GPS_TIMEOUT_MS + 1U, true);
    move.speedCms = 1000;
    move.courseCdeg = 9000;

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = move.timestampMs;
    positionUpdate(&move);

    pos = positionGet();
    TEST_ASSERT_INT_WITHIN(1000, 0, pos->vNorth);
    TEST_ASSERT_INT_WITHIN(1000, 655360, pos->vEast);
    TEST_ASSERT_EQUAL_INT32(1000, pos->groundSpeedCms);
    TEST_ASSERT_EQUAL_INT32(9000, pos->headingCdeg);
}

static void test_stale_fix_keeps_position(void)
{
    gnssFix_t origin;
    gnssFix_t stale;
    const position_t *pos;
    int32_t north;
    int32_t east;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&stale, 1000, 1000, 0, 1000U, true);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    pos = positionGet();
    north = pos->northCm;
    east = pos->eastCm;

    s_nowMs = 3001U;
    positionUpdate(&stale);
    TEST_ASSERT_FALSE(pos->valid);
    TEST_ASSERT_EQUAL_INT32(north, pos->northCm);
    TEST_ASSERT_EQUAL_INT32(east, pos->eastCm);
    TEST_ASSERT_EQUAL_UINT32(2001U, pos->fixAgeMs);
}

static void test_no_fix_keeps_position(void)
{
    gnssFix_t origin;
    gnssFix_t invalid;
    const position_t *pos;
    int32_t north;
    int32_t east;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&invalid, 500, 500, 0, 1100U, false);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    pos = positionGet();
    north = pos->northCm;
    east = pos->eastCm;

    s_nowMs = 1100U;
    positionUpdate(&invalid);
    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_EQUAL_INT32(north, pos->northCm);
    TEST_ASSERT_EQUAL_INT32(east, pos->eastCm);

    s_nowMs = 2000U;
    positionUpdate(NULL);
    TEST_ASSERT_TRUE(pos->valid);
    s_nowMs = 2001U;
    positionUpdate(NULL);
    TEST_ASSERT_FALSE(pos->valid);
}

/* iNav 8.0 navigation_pos_estimator.c:232-237 selects the receiver NED
   velocity and :536-538 integrates the position from it at every update. */
static void test_prediction_integrates_gps_ned_velocity(void)
{
    gnssFix_t origin;
    gnssFix_t move;
    gnssFix_t invalid;
    const position_t *pos;
    uint32_t now;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&move, 0, 0, 0, 1100U, true);
    setNedVelocity(&move, 1000, -500);
    makeFix(&invalid, 0, 0, 0, 1000U, false);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 1100U;
    positionUpdate(&move);

    pos = positionGet();
    TEST_ASSERT_EQUAL_INT32(10 * 65536, pos->vNorth);
    TEST_ASSERT_EQUAL_INT32(-5 * 65536, pos->vEast);

    for (now = 1200U; now <= 1500U; now += 100U) {
        s_nowMs = now;
        positionUpdate(NULL);
    }

    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_INT_WITHIN(1, 400, pos->northCm);
    TEST_ASSERT_INT_WITHIN(1, -200, pos->eastCm);

    s_nowMs = 1600U;
    positionUpdate(&invalid);
    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_INT_WITHIN(1, 500, pos->northCm);
    TEST_ASSERT_INT_WITHIN(1, -250, pos->eastCm);
}

/* iNav 8.0 navigation_pos_estimator.c:238-239 derives the velocity from the
   coordinate delta when the receiver reports no NED velocity; :536-538 then
   integrates the estimate from it. */
static void test_prediction_falls_back_to_coordinate_velocity(void)
{
    gnssFix_t origin;
    gnssFix_t move;
    const position_t *pos;
    int32_t northAtFix;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&move, 900, 0, 0, 2000U, true);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 2000U;
    positionUpdate(&move);
    pos = positionGet();
    northAtFix = pos->northCm;
    TEST_ASSERT_TRUE(northAtFix > 900);
    TEST_ASSERT_TRUE(pos->vNorth > 320000 && pos->vNorth < 336000);

    s_nowMs = 2200U;
    positionUpdate(NULL);

    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_INT_WITHIN(2, northAtFix + northAtFix / 10, pos->northCm);
}

/*
 * iNav 8.0 navigation_pos_estimator.c:762-766 decays the estimated velocity
 * with inav_w_xy_res_v once no XY correction is available, i.e. after
 * INAV_GPS_TIMEOUT_MS (navigation_pos_estimator_private.h:43).  The project
 * valid window stays the nav_position_timeout contract.
 */
static void test_prediction_decays_velocity_after_gps_timeout(void)
{
    gnssFix_t origin;
    gnssFix_t move;
    const position_t *pos;
    int32_t northAtTimeout;
    int32_t northAfterOne;
    int32_t northAfterTwo;
    int32_t northAtExpiry;
    uint32_t now;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&move, 0, 0, 0, 1100U, true);
    setNedVelocity(&move, 1000, 0);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 1100U;
    positionUpdate(&move);

    positionSetValidTimeoutMs(5000U);
    pos = positionGet();

    for (now = 1200U; now <= 2600U; now += 100U) {
        s_nowMs = now;
        positionUpdate(NULL);
    }
    northAtTimeout = pos->northCm;
    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_INT_WITHIN(2, 1500, northAtTimeout);

    s_nowMs = 2700U;
    positionUpdate(NULL);
    northAfterOne = pos->northCm;
    TEST_ASSERT_INT_WITHIN(1, 100, northAfterOne - northAtTimeout);

    s_nowMs = 2800U;
    positionUpdate(NULL);
    northAfterTwo = pos->northCm;
    TEST_ASSERT_INT_WITHIN(1, 95, northAfterTwo - northAfterOne);

    for (now = 2900U; now <= 6100U; now += 100U) {
        s_nowMs = now;
        positionUpdate(NULL);
    }
    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_TRUE(pos->northCm > 1500);
    TEST_ASSERT_TRUE(pos->northCm < 3500);

    northAtExpiry = pos->northCm;
    s_nowMs = 6200U;
    positionUpdate(NULL);
    TEST_ASSERT_FALSE(pos->valid);
    TEST_ASSERT_EQUAL_INT32(northAtExpiry, pos->northCm);
}

static void test_prediction_expires_at_valid_timeout(void)
{
    gnssFix_t origin;
    gnssFix_t move;
    const position_t *pos;
    int32_t northAtTimeout;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&move, 0, 0, 0, 1100U, true);
    setNedVelocity(&move, 1000, 0);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 1100U;
    positionUpdate(&move);

    pos = positionGet();
    s_nowMs = 2100U;
    positionUpdate(NULL);
    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_INT_WITHIN(1, 1000, pos->northCm);

    northAtTimeout = pos->northCm;
    s_nowMs = 2201U;
    positionUpdate(NULL);
    TEST_ASSERT_FALSE(pos->valid);
    TEST_ASSERT_EQUAL_INT32(northAtTimeout, pos->northCm);
}

static void test_prediction_reanchors_on_new_fix(void)
{
    gnssFix_t origin;
    gnssFix_t move;
    gnssFix_t next;
    const position_t *pos;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&move, 0, 0, 0, 1100U, true);
    setNedVelocity(&move, 1000, 0);
    makeFix(&next, 450, 0, 0, 1700U, true);
    setNedVelocity(&next, 1000, 0);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 1100U;
    positionUpdate(&move);
    s_nowMs = 1600U;
    positionUpdate(NULL);

    pos = positionGet();
    TEST_ASSERT_INT_WITHIN(1, 500, pos->northCm);

    s_nowMs = 1700U;
    positionUpdate(&next);
    TEST_ASSERT_INT_WITHIN(100, 500, pos->northCm);

    s_nowMs = 1800U;
    positionUpdate(NULL);
    TEST_ASSERT_INT_WITHIN(2, 600, pos->northCm);
}

/*
 * iNav 8.0 navigation_pos_estimator.c:541-545: a valid heading enables the
 * horizontal acceleration term.  Body +X at iNav yaw 90 (nose east) rotates
 * through imuTransformVectorBodyToEarth() (flight/imu.c:215-222) to +east.
 */
static void test_acceleration_applies_with_valid_heading(void)
{
    gnssFix_t origin;
    gnssFix_t move;
    const position_t *pos;
    int32_t northAtFix;
    int32_t eastAtFix;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&move, 0, 0, 0, 1100U, true);
    setNedVelocity(&move, 0, 0);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 1100U;
    positionUpdate(&move);

    pos = positionGet();
    northAtFix = pos->northCm;
    eastAtFix = pos->eastCm;
    TEST_ASSERT_EQUAL_INT32(0, pos->vNorth);
    TEST_ASSERT_EQUAL_INT32(0, pos->vEast);

    quatFromEuler(0, 0, 9000, &s_attitude.q);
    s_attitude.valid = true;
    s_attitude.timestampMs = 1100U;
    s_prepared.ax = 2048;
    s_prepared.ay = 0;
    s_prepared.az = 0;
    s_attitudeValid = true;
    s_preparedValid = true;
    s_headingValid = true;

    s_nowMs = 1600U;
    positionUpdate(NULL);

    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_INT_WITHIN(1, northAtFix, pos->northCm);
    TEST_ASSERT_INT_WITHIN(1, eastAtFix + 123, pos->eastCm);
    TEST_ASSERT_INT_WITHIN(2, 0, pos->vNorth);
    TEST_ASSERT_INT_WITHIN(2, 321454, pos->vEast);
}

/* Without a valid heading the acceleration inputs are ignored, exactly like
 * iNav's navIsHeadingUsable() gate; the velocity-only branch remains. */
static void test_acceleration_skipped_without_valid_heading(void)
{
    gnssFix_t origin;
    gnssFix_t move;
    const position_t *pos;
    int32_t northAtFix;
    int32_t eastAtFix;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&move, 0, 0, 0, 1100U, true);
    setNedVelocity(&move, 0, 0);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 1100U;
    positionUpdate(&move);

    pos = positionGet();
    northAtFix = pos->northCm;
    eastAtFix = pos->eastCm;

    quatFromEuler(0, 0, 9000, &s_attitude.q);
    s_attitude.valid = true;
    s_attitude.timestampMs = 1100U;
    s_prepared.ax = 2048;
    s_prepared.ay = 0;
    s_prepared.az = 0;
    s_attitudeValid = true;
    s_preparedValid = true;
    s_headingValid = false;

    s_nowMs = 1600U;
    positionUpdate(NULL);

    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_EQUAL_INT32(northAtFix, pos->northCm);
    TEST_ASSERT_EQUAL_INT32(eastAtFix, pos->eastCm);
    TEST_ASSERT_EQUAL_INT32(0, pos->vNorth);
    TEST_ASSERT_EQUAL_INT32(0, pos->vEast);
}

static void test_dead_reckoning_requires_prior_valid_sample(void)
{
    gnssFix_t invalid;
    const position_t *pos;

    makeFix(&invalid, 500, 500, 0, 1000U, false);
    s_nowMs = 1000U;
    positionSetValidTimeoutMs(5000U);
    positionUpdate(&invalid);

    pos = positionGet();
    TEST_ASSERT_FALSE(pos->valid);
}

static void test_zero_timeout_invalidates_immediately(void)
{
    gnssFix_t origin;
    const position_t *pos;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    s_nowMs = 1000U;
    positionUpdate(&origin);

    positionSetValidTimeoutMs(0U);
    positionUpdate(NULL);

    pos = positionGet();
    TEST_ASSERT_FALSE(pos->valid);
}

static void test_glitch_rejected(void)
{
    gnssFix_t origin;
    gnssFix_t jump;
    const position_t *pos;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&jump, 9000, 0, 0, 1100U, true);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 1100U;
    positionUpdate(&jump);

    pos = positionGet();
    TEST_ASSERT_EQUAL_UINT32(1U, pos->glitchCount);
    TEST_ASSERT_EQUAL_INT32(0, pos->northCm);
    TEST_ASSERT_EQUAL_INT32(0, pos->eastCm);
}

static void test_out_of_range_fix_rejected(void)
{
    gnssFix_t origin;
    gnssFix_t bad;
    const position_t *pos;

    makeFix(&origin, 0, 0, 0, 1000U, true);
    makeFix(&bad, 900000001, 0, 0, 1100U, true);

    s_nowMs = 1000U;
    positionUpdate(&origin);
    s_nowMs = 1100U;
    positionUpdate(&bad);
    pos = positionGet();
    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_EQUAL_INT32(0, pos->northCm);
    TEST_ASSERT_EQUAL_INT32(0, pos->eastCm);

    s_nowMs = 2001U;
    positionUpdate(&bad);
    TEST_ASSERT_FALSE(pos->valid);
}

static void test_extreme_coordinates_no_overflow(void)
{
    gnssFix_t origin;
    gnssFix_t opposite;
    const position_t *pos;
    position_t a = {0};
    position_t b = {0};

    makeFix(&origin, 0, -1800000000, 0, 1000U, true);
    makeFix(&opposite, 0, 1800000000, 0, 1000U, true);

    s_nowMs = 1000U;
    positionInit(&origin);
    positionUpdate(&opposite);

    pos = positionGet();
    TEST_ASSERT_TRUE(pos->valid);
    TEST_ASSERT_EQUAL_INT32(0, pos->northCm);
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, pos->eastCm);
    TEST_ASSERT_EQUAL_UINT32(0U, pos->glitchCount);

    a.northCm = INT32_MAX;
    a.eastCm = INT32_MAX;
    b.northCm = INT32_MIN;
    b.eastCm = INT32_MIN;
    TEST_ASSERT_EQUAL_INT64(INT64_MAX, positionDistanceSqCm(&a, &b));
}

static void test_origin_accessor_and_e7_projection(void)
{
    gnssFix_t origin;
    int32_t lat;
    int32_t lon;
    int32_t altMm;
    int32_t north;
    int32_t east;

    makeFix(&origin, 480000000, 110000000, 500000, 1000U, true);
    s_nowMs = 1000U;
    positionInit(&origin);

    TEST_ASSERT_TRUE(positionGetOrigin(&lat, &lon));
    TEST_ASSERT_EQUAL_INT32(480000000, lat);
    TEST_ASSERT_EQUAL_INT32(110000000, lon);
    TEST_ASSERT_TRUE(positionGetOriginAlt(&altMm));
    TEST_ASSERT_EQUAL_INT32(500000, altMm);
    TEST_ASSERT_TRUE(positionProjectE7(480000899, 110000000, &north, &east));
    TEST_ASSERT_EQUAL_INT32(1000, north);
    TEST_ASSERT_EQUAL_INT32(0, east);
    TEST_ASSERT_FALSE(positionProjectE7(900000001, 0, &north, &east));

    positionInit(NULL);
    TEST_ASSERT_FALSE(positionGetOrigin(&lat, &lon));
    TEST_ASSERT_FALSE(positionGetOriginAlt(&altMm));
    TEST_ASSERT_FALSE(positionProjectE7(0, 0, &north, &east));
}

static void test_unproject_round_trip(void)
{
    gnssFix_t origin;
    int32_t lat;
    int32_t lon;
    int32_t north;
    int32_t east;

    makeFix(&origin, 480000000, 110000000, 500000, 1000U, true);
    s_nowMs = 1000U;
    positionInit(&origin);

    TEST_ASSERT_TRUE(positionUnprojectCm(1000, -500, &lat, &lon));
    TEST_ASSERT_TRUE(positionProjectE7(lat, lon, &north, &east));
    TEST_ASSERT_INT_WITHIN(2, 1000, north);
    TEST_ASSERT_INT_WITHIN(2, -500, east);

    positionInit(NULL);
    TEST_ASSERT_FALSE(positionUnprojectCm(0, 0, &lat, &lon));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_known_coordinates_centimetres);
    RUN_TEST(test_home_captured_once_and_origin_stays);
    RUN_TEST(test_distance_quadrants_and_signs);
    RUN_TEST(test_one_km_track_reconstruction);
    RUN_TEST(test_distance_squared_reference);
    RUN_TEST(test_altitude_delta_and_vertical_speed);
    RUN_TEST(test_duplicate_fix_preserves_velocity);
    RUN_TEST(test_raw_altitude_delta_survives_fused_publish);
    RUN_TEST(test_velocity_from_position_delta);
    RUN_TEST(test_gnss_fallback_velocity_and_heading);
    RUN_TEST(test_stale_fix_keeps_position);
    RUN_TEST(test_no_fix_keeps_position);
    RUN_TEST(test_prediction_integrates_gps_ned_velocity);
    RUN_TEST(test_prediction_falls_back_to_coordinate_velocity);
    RUN_TEST(test_prediction_decays_velocity_after_gps_timeout);
    RUN_TEST(test_prediction_expires_at_valid_timeout);
    RUN_TEST(test_prediction_reanchors_on_new_fix);
    RUN_TEST(test_acceleration_applies_with_valid_heading);
    RUN_TEST(test_acceleration_skipped_without_valid_heading);
    RUN_TEST(test_dead_reckoning_requires_prior_valid_sample);
    RUN_TEST(test_zero_timeout_invalidates_immediately);
    RUN_TEST(test_glitch_rejected);
    RUN_TEST(test_out_of_range_fix_rejected);
    RUN_TEST(test_extreme_coordinates_no_overflow);
    RUN_TEST(test_origin_accessor_and_e7_projection);
    RUN_TEST(test_unproject_round_trip);
    return UNITY_END();
}
