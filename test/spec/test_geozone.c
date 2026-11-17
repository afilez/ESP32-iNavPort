/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone zone-set and detection tests.
 *
 * The host target links geozone.c and geozone_math.c but not position.c or
 * nav.c, so this file provides the small position interface the runtime reads.
 * The projection is a deterministic 1 E7 unit = 1 cm fixture around a fixed
 * origin: the runtime tests exercise the zone algorithm, not the geodesy
 * (positionProjectE7() has its own tests).
 */
#include "unity.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "fc/rc_modes.h"
#include "nav/geozone.h"
#include "nav/geozone_math.h"
#include "nav/position.h"
#include "rc/rc_channels.h"

#include <string.h>

static position_t s_position;
static rcChannels_t s_rc;
static const int32_t s_originLat = 480000000;
static const int32_t s_originLon = 110000000;

const position_t *positionGet(void)
{
    return &s_position;
}

bool positionGetOrigin(int32_t *latE7, int32_t *lonE7)
{
    *latE7 = s_originLat;
    *lonE7 = s_originLon;
    return true;
}

bool positionGetOriginAlt(int32_t *altMm)
{
    *altMm = 0;
    return true;
}

bool positionProjectE7(int32_t latE7, int32_t lonE7, int32_t *northCm,
                       int32_t *eastCm)
{
    *northCm = latE7 - s_originLat;
    *eastCm = lonE7 - s_originLon;
    return true;
}

static void resetStore(void)
{
    geoZonesConfigReset();
    geoZoneVerticesReset();
    geozoneRuntimeReset();
}

static void setPosition(int32_t northCm, int32_t eastCm, int32_t altMm,
                        int32_t headingCdeg, int32_t groundSpeedCms)
{
    memset(&s_position, 0, sizeof(s_position));
    s_position.northCm = northCm;
    s_position.eastCm = eastCm;
    s_position.altMm = altMm;
    s_position.headingCdeg = headingCdeg;
    s_position.groundSpeedCms = groundSpeedCms;
    s_position.valid = true;
    s_position.originSet = true;
}

static void setBoxes(bool horizon)
{
    memset(modeActivationConditions, 0,
           sizeof(modeActivationConditions));
    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        modeActivationConditions[i].modeId = BOXID_NONE;
    }
    modeActivationConditions[0].modeId = BOXHORIZON;
    modeActivationConditions[0].auxChannelIndex = 0;
    modeActivationConditions[0].range.startStep = 10;
    modeActivationConditions[0].range.endStep = 20;

    memset(&s_rc, 0, sizeof(s_rc));
    s_rc.count = 5;
    s_rc.us[4] = horizon ? 1300 : 1000;
    s_rc.valid = true;
    rcModesUpdateActivated(&s_rc);
}

static void setPolygon(uint8_t zoneId, uint8_t type, int32_t minAltitude,
                       int32_t maxAltitude, uint8_t fenceAction,
                       const geoPoint2_t *vertices, uint8_t vertexCount)
{
    geoZoneConfig_t *zone = geoZonesConfigMutable(zoneId);

    zone->shape = GEOZONE_SHAPE_POLYGON;
    zone->type = type;
    zone->minAltitude = minAltitude;
    zone->maxAltitude = maxAltitude;
    zone->isSealevelRef = false;
    zone->fenceAction = fenceAction;
    zone->vertexCount = vertexCount;
    for (uint8_t i = 0; i < vertexCount; i++) {
        TEST_ASSERT_TRUE(geozoneSetVertex(zoneId, i,
                                          s_originLat + vertices[i].y,
                                          s_originLon + vertices[i].x));
    }
}

static void setCircle(uint8_t zoneId, uint8_t type, int32_t minAltitude,
                      int32_t maxAltitude, uint8_t fenceAction,
                      int32_t northCm, int32_t eastCm, int32_t radiusCm)
{
    geoZoneConfig_t *zone = geoZonesConfigMutable(zoneId);

    zone->shape = GEOZONE_SHAPE_CIRCULAR;
    zone->type = type;
    zone->minAltitude = minAltitude;
    zone->maxAltitude = maxAltitude;
    zone->isSealevelRef = false;
    zone->fenceAction = fenceAction;
    zone->vertexCount = 2;
    TEST_ASSERT_TRUE(geozoneSetVertex(zoneId, 0, s_originLat + northCm,
                                      s_originLon + eastCm));
    TEST_ASSERT_TRUE(geozoneSetVertex(zoneId, 1, radiusCm, 0));
}

static const geoPoint2_t s_square[4] = {
    {.x = -5000, .y = -5000},
    {.x = 5000, .y = -5000},
    {.x = 5000, .y = 5000},
    {.x = -5000, .y = 5000},
};

static void setSquare(uint8_t zoneId, uint8_t type, int32_t minAltitude,
                      int32_t maxAltitude, uint8_t fenceAction)
{
    setPolygon(zoneId, type, minAltitude, maxAltitude, fenceAction, s_square,
               4);
}

static void updateDetection(void)
{
    const geozoneRuntimeFlags_t flags = {
        .armed = true,
        .positionHealthy = true,
        .launchActive = false,
        .rthActive = false,
    };

    geozoneSetRuntimeFlags(&flags);
    geozoneUpdate(0);
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(featureInit());
    rcModesResetConditions();
    geoZoneConfigReset();
    geoZonesConfigReset();
    geoZoneVerticesReset();
    geozoneRuntimeReset();
    featureSet(FEATURE_GEOZONE);
    setPosition(0, 0, 0, 0, 0);
    setBoxes(true);
}

void tearDown(void)
{
}

static void test_init_requires_feature_and_origin(void)
{
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);

    featureClear(FEATURE_GEOZONE);
    TEST_ASSERT_FALSE(geozoneInit());
    TEST_ASSERT_FALSE(geozoneIsEnabled());
    TEST_ASSERT_FALSE(geozoneIsActive());

    featureSet(FEATURE_GEOZONE);
    TEST_ASSERT_TRUE(geozoneInit());
    TEST_ASSERT_TRUE(geozoneIsEnabled());
    TEST_ASSERT_TRUE(geozoneIsActive());
}

static void test_inclusive_zone_altitude_uses_cm_from_mm(void)
{
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 1000, 2000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(0, 0, 100000, 0, 0);
    updateDetection();
    TEST_ASSERT_TRUE(geozone.insideFz);

    setPosition(0, 0, 99900, 0, 0);
    updateDetection();
    TEST_ASSERT_FALSE(geozone.insideFz);

    setPosition(0, 0, 200000, 0, 0);
    updateDetection();
    TEST_ASSERT_TRUE(geozone.insideFz);

    setPosition(0, 0, 200100, 0, 0);
    updateDetection();
    TEST_ASSERT_FALSE(geozone.insideFz);
}

static void test_exclusive_zone_inside_and_outside(void)
{
    setSquare(0, GEOZONE_TYPE_EXCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(0, 0, 150000, 0, 0);
    updateDetection();
    TEST_ASSERT_TRUE(geozone.insideNfz);
    TEST_ASSERT_FALSE(geozone.insideFz);

    setPosition(30000, 0, 150000, 0, 0);
    updateDetection();
    TEST_ASSERT_FALSE(geozone.insideNfz);
}

static void test_nearest_zone_direction_and_distance(void)
{
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(-4000, 0, 100000, 0, 0);
    updateDetection();

    TEST_ASSERT_TRUE(geozone.insideFz);
    TEST_ASSERT_EQUAL_INT32(18000, geozone.directionToNearestZone);
    TEST_ASSERT_EQUAL_INT32(1000, geozone.distanceHorToNearestZone);
}

static void test_message_state_manual_mode_is_none(void)
{
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());
    setBoxes(false);

    setPosition(30000, 0, 100000, 0, 0);
    updateDetection();
    TEST_ASSERT_EQUAL_INT(GEOZONE_MESSAGE_STATE_NONE,
                          geozone.messageState);
}

static void test_message_state_outside_inclusive_zone(void)
{
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(30000, 0, 100000, 0, 0);
    updateDetection();
    TEST_ASSERT_EQUAL_INT(GEOZONE_MESSAGE_STATE_OUTSIDE_FZ,
                          geozone.messageState);
}

static void test_message_state_inside_exclusive_zone(void)
{
    setSquare(0, GEOZONE_TYPE_EXCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(0, 0, 100000, 0, 0);
    updateDetection();
    TEST_ASSERT_EQUAL_INT(GEOZONE_MESSAGE_STATE_NFZ, geozone.messageState);
}

static void test_message_state_leaving_inclusive_zone(void)
{
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(4000, 0, 100000, 0, 0);
    updateDetection();
    TEST_ASSERT_EQUAL_INT(GEOZONE_MESSAGE_STATE_LEAVING_FZ,
                          geozone.messageState);
    TEST_ASSERT_EQUAL_UINT32(1000, geozone.distanceToZoneBorder3d);
}

static void test_message_state_entering_exclusive_zone(void)
{
    setPolygon(0, GEOZONE_TYPE_EXCLUSIVE, 1000, 5000, GEOFENCE_ACTION_NONE,
               (const geoPoint2_t[]){
                   {.x = -5000, .y = 8000},
                   {.x = 5000, .y = 8000},
                   {.x = 5000, .y = 18000},
                   {.x = -5000, .y = 18000},
               },
               4);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(0, 0, 200000, 0, 0);
    updateDetection();
    TEST_ASSERT_EQUAL_INT(GEOZONE_MESSAGE_STATE_ENTERING_NFZ,
                          geozone.messageState);
    TEST_ASSERT_EQUAL_INT32(-1000, geozone.zoneInfo);
    TEST_ASSERT_EQUAL_UINT32(8000, geozone.distanceToZoneBorder3d);
}

static void test_blocking_arming_four_cases(void)
{
    setSquare(0, GEOZONE_TYPE_EXCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(0, 0, 100000, 0, 0);
    TEST_ASSERT_TRUE(geozoneIsBlockingArming());

    resetStore();
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(0, 0, 100000, 0, 0);
    TEST_ASSERT_FALSE(geozoneIsBlockingArming());

    setPosition(30000, 0, 100000, 0, 0);
    TEST_ASSERT_TRUE(geozoneIsBlockingArming());

    resetStore();
    setSquare(0, GEOZONE_TYPE_EXCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(30000, 0, 100000, 0, 0);
    TEST_ASSERT_FALSE(geozoneIsBlockingArming());
}

static void test_blocking_arming_feature_off_and_uninitialised(void)
{
    setSquare(0, GEOZONE_TYPE_EXCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE);
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(0, 0, 100000, 0, 0);
    TEST_ASSERT_TRUE(geozoneIsBlockingArming());

    featureClear(FEATURE_GEOZONE);
    TEST_ASSERT_FALSE(geozoneIsBlockingArming());

    featureSet(FEATURE_GEOZONE);
    geozoneRuntimeReset();
    TEST_ASSERT_FALSE(geozoneIsBlockingArming());
}

static void test_max_home_altitude_sets_fields(void)
{
    setCircle(0, GEOZONE_TYPE_INCLUSIVE, 0, 12000, GEOFENCE_ACTION_NONE, 0, 0,
              5000);
    TEST_ASSERT_TRUE(geozoneInit());

    geozone.maxHomeAltitude = 0;
    geozoneUpdateMaxHomeAltitude();
    TEST_ASSERT_TRUE(geozone.homeHasMaxAltitue);
    TEST_ASSERT_EQUAL_INT32(11000, geozone.maxHomeAltitude);
}

static void test_max_home_altitude_absent_outside_zone(void)
{
    setCircle(0, GEOZONE_TYPE_INCLUSIVE, 0, 12000, GEOFENCE_ACTION_NONE,
              30000, 0, 5000);
    TEST_ASSERT_TRUE(geozoneInit());

    geozone.homeHasMaxAltitue = true;
    geozoneUpdateMaxHomeAltitude();
    TEST_ASSERT_FALSE(geozone.homeHasMaxAltitue);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_requires_feature_and_origin);
    RUN_TEST(test_inclusive_zone_altitude_uses_cm_from_mm);
    RUN_TEST(test_exclusive_zone_inside_and_outside);
    RUN_TEST(test_nearest_zone_direction_and_distance);
    RUN_TEST(test_message_state_manual_mode_is_none);
    RUN_TEST(test_message_state_outside_inclusive_zone);
    RUN_TEST(test_message_state_inside_exclusive_zone);
    RUN_TEST(test_message_state_leaving_inclusive_zone);
    RUN_TEST(test_message_state_entering_exclusive_zone);
    RUN_TEST(test_blocking_arming_four_cases);
    RUN_TEST(test_blocking_arming_feature_off_and_uninitialised);
    RUN_TEST(test_max_home_altitude_sets_fields);
    RUN_TEST(test_max_home_altitude_absent_outside_zone);
    return UNITY_END();
}
