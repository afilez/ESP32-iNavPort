/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone data model tests: block dimensions, the seven-parameter projection,
 * the official uint16 clamp, store CRUD and the feature bit.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "nav/geozone.h"

#include <stdint.h>
#include <string.h>

_Static_assert(GEOZONE_CONFIG_BLOB_SIZE == sizeof(geozone_config_t),
               "geozone_config_t width");
_Static_assert(GEOZONES_BLOB_SIZE ==
                   MAX_GEOZONES_IN_CONFIG * sizeof(geoZoneConfig_t),
               "geoZoneConfig_t array width");
_Static_assert(GEOZONE_VERTICES_BLOB_SIZE ==
                   MAX_VERTICES_IN_CONFIG * sizeof(vertexConfig_t),
               "vertexConfig_t array width");

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(featureInit());
    geoZoneConfigReset();
    geoZonesConfigReset();
    geoZoneVerticesReset();
}

void tearDown(void)
{
}

static int32_t paramValue(const char *name)
{
    int32_t value = -1;

    TEST_ASSERT_TRUE(paramGet(name, &value));
    return value;
}

static void setParam(const char *name, int32_t value)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet(name, value, &applied));
    TEST_ASSERT_EQUAL_INT32(value, applied);
}

static void test_block_sizes(void)
{
    TEST_ASSERT_EQUAL_INT(20, (int)sizeof(geozone_config_t));
    TEST_ASSERT_EQUAL_INT(16, (int)sizeof(geoZoneConfig_t));
    TEST_ASSERT_EQUAL_INT(12, (int)sizeof(vertexConfig_t));
    TEST_ASSERT_EQUAL_INT(20, (int)GEOZONE_CONFIG_BLOB_SIZE);
    TEST_ASSERT_EQUAL_INT(63 * 16, (int)GEOZONES_BLOB_SIZE);
    TEST_ASSERT_EQUAL_INT(126 * 12, (int)GEOZONE_VERTICES_BLOB_SIZE);
    TEST_ASSERT_EQUAL_INT(63, MAX_GEOZONES_IN_CONFIG);
    TEST_ASSERT_EQUAL_INT(126, MAX_VERTICES_IN_CONFIG);
}

static void test_feature_defaults_off_and_toggles(void)
{
    TEST_ASSERT_FALSE(feature(FEATURE_GEOZONE));
    featureSet(FEATURE_GEOZONE);
    TEST_ASSERT_TRUE(feature(FEATURE_GEOZONE));
    featureClear(FEATURE_GEOZONE);
    TEST_ASSERT_FALSE(feature(FEATURE_GEOZONE));
}

static void test_config_blob_projects_parameters(void)
{
    uint8_t blob[GEOZONE_CONFIG_BLOB_SIZE];

    setParam("geozone_detection_distance", 123456);
    setParam("geozone_avoid_altitude_range", 6000);
    setParam("geozone_safe_altitude_distance", 2500);
    setParam("geozone_safehome_as_inclusive", 1);
    setParam("geozone_safehome_zone_action", 3);
    setParam("geozone_mr_stop_distance", 9000);
    setParam("geozone_no_way_home_action", 1);

    TEST_ASSERT_EQUAL_UINT32(GEOZONE_CONFIG_BLOB_SIZE,
                             geoZoneConfigStorageBlob(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_UINT32(123456, geoZoneConfig.fenceDetectionDistance);
    TEST_ASSERT_EQUAL_UINT16(6000, geoZoneConfig.avoidAltitudeRange);
    TEST_ASSERT_EQUAL_UINT16(2500, geoZoneConfig.safeAltitudeDistance);
    TEST_ASSERT_TRUE(geoZoneConfig.nearestSafeHomeAsInclusivZone);
    TEST_ASSERT_EQUAL_UINT8(3, geoZoneConfig.safeHomeFenceAction);
    TEST_ASSERT_EQUAL_UINT32(9000, geoZoneConfig.copterFenceStopDistance);
    TEST_ASSERT_EQUAL_UINT8(1, geoZoneConfig.noWayHomeAction);
}

static void test_config_blob_rejects_short_buffer(void)
{
    uint8_t blob[GEOZONE_CONFIG_BLOB_SIZE];

    TEST_ASSERT_EQUAL_UINT32(0, geoZoneConfigStorageBlob(NULL, sizeof(blob)));
    TEST_ASSERT_EQUAL_UINT32(0,
                             geoZoneConfigStorageBlob(blob, sizeof(blob) - 1));
}

static void test_config_blob_load_restores_parameters(void)
{
    uint8_t blob[GEOZONE_CONFIG_BLOB_SIZE];

    setParam("geozone_detection_distance", 123456);
    setParam("geozone_avoid_altitude_range", 6000);
    setParam("geozone_safe_altitude_distance", 2500);
    setParam("geozone_safehome_as_inclusive", 1);
    setParam("geozone_safehome_zone_action", 2);
    setParam("geozone_mr_stop_distance", 9000);
    setParam("geozone_no_way_home_action", 1);
    TEST_ASSERT_EQUAL_UINT32(GEOZONE_CONFIG_BLOB_SIZE,
                             geoZoneConfigStorageBlob(blob, sizeof(blob)));

    setParam("geozone_detection_distance", 1);
    setParam("geozone_avoid_altitude_range", 2);
    setParam("geozone_safe_altitude_distance", 3);
    setParam("geozone_safehome_as_inclusive", 0);
    setParam("geozone_safehome_zone_action", 0);
    setParam("geozone_mr_stop_distance", 4);
    setParam("geozone_no_way_home_action", 0);

    TEST_ASSERT_TRUE(geoZoneConfigStorageLoad(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_INT32(123456, paramValue("geozone_detection_distance"));
    TEST_ASSERT_EQUAL_INT32(6000, paramValue("geozone_avoid_altitude_range"));
    TEST_ASSERT_EQUAL_INT32(2500, paramValue("geozone_safe_altitude_distance"));
    TEST_ASSERT_EQUAL_INT32(1, paramValue("geozone_safehome_as_inclusive"));
    TEST_ASSERT_EQUAL_INT32(2, paramValue("geozone_safehome_zone_action"));
    TEST_ASSERT_EQUAL_INT32(9000, paramValue("geozone_mr_stop_distance"));
    TEST_ASSERT_EQUAL_INT32(1, paramValue("geozone_no_way_home_action"));
}

static void test_config_blob_load_rejects_wrong_length(void)
{
    uint8_t blob[GEOZONE_CONFIG_BLOB_SIZE];

    memset(blob, 0, sizeof(blob));
    TEST_ASSERT_FALSE(geoZoneConfigStorageLoad(NULL, sizeof(blob)));
    TEST_ASSERT_FALSE(
        geoZoneConfigStorageLoad(blob, sizeof(blob) - 1));
    TEST_ASSERT_EQUAL_UINT32(50000, geoZoneConfig.fenceDetectionDistance);
    TEST_ASSERT_EQUAL_UINT16(5000, geoZoneConfig.avoidAltitudeRange);
    TEST_ASSERT_EQUAL_UINT16(1000, geoZoneConfig.safeAltitudeDistance);
}

static void test_avoid_altitude_range_clamps_to_uint16(void)
{
    uint8_t blob[GEOZONE_CONFIG_BLOB_SIZE];

    setParam("geozone_avoid_altitude_range", 1000000);
    TEST_ASSERT_EQUAL_UINT32(GEOZONE_CONFIG_BLOB_SIZE,
                             geoZoneConfigStorageBlob(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_UINT16(65535, geoZoneConfig.avoidAltitudeRange);

    setParam("geozone_avoid_altitude_range", 65535);
    TEST_ASSERT_EQUAL_UINT32(GEOZONE_CONFIG_BLOB_SIZE,
                             geoZoneConfigStorageBlob(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_UINT16(65535, geoZoneConfig.avoidAltitudeRange);
}

static void test_zone_reset(void)
{
    geoZonesConfig[5].shape = GEOZONE_SHAPE_POLYGON;
    geoZonesConfig[5].type = GEOZONE_TYPE_INCLUSIVE;
    geoZonesConfig[5].minAltitude = 100;
    geoZonesConfig[5].maxAltitude = 200;
    geoZonesConfig[5].isSealevelRef = true;
    geoZonesConfig[5].fenceAction = GEOFENCE_ACTION_RTH;
    geoZonesConfig[5].vertexCount = 3;
    geoZonesConfig[6].vertexCount = 4;

    geozoneReset(5);
    TEST_ASSERT_EQUAL_UINT8(GEOZONE_SHAPE_CIRCULAR, geoZonesConfig[5].shape);
    TEST_ASSERT_EQUAL_UINT8(GEOZONE_TYPE_EXCLUSIVE, geoZonesConfig[5].type);
    TEST_ASSERT_EQUAL_INT32(0, geoZonesConfig[5].minAltitude);
    TEST_ASSERT_EQUAL_INT32(0, geoZonesConfig[5].maxAltitude);
    TEST_ASSERT_FALSE(geoZonesConfig[5].isSealevelRef);
    TEST_ASSERT_EQUAL_UINT8(GEOFENCE_ACTION_NONE, geoZonesConfig[5].fenceAction);
    TEST_ASSERT_EQUAL_UINT8(0, geoZonesConfig[5].vertexCount);
    TEST_ASSERT_EQUAL_UINT8(4, geoZonesConfig[6].vertexCount);

    geozoneReset(-1);
    TEST_ASSERT_EQUAL_UINT8(0, geoZonesConfig[6].vertexCount);
}

static void test_vertex_set_and_lookup(void)
{
    TEST_ASSERT_EQUAL_INT8(-1, geoZoneVertices[0].zoneId);
    TEST_ASSERT_TRUE(geozoneSetVertex(2, 4, 100, 200));
    TEST_ASSERT_EQUAL_INT8(2, geoZoneVertices[0].zoneId);
    TEST_ASSERT_EQUAL_UINT8(4, geoZoneVertices[0].idx);
    TEST_ASSERT_EQUAL_INT32(100, geoZoneVertices[0].lat);
    TEST_ASSERT_EQUAL_INT32(200, geoZoneVertices[0].lon);

    TEST_ASSERT_EQUAL_INT8(0, geozoneGetVertexIdx(2, 4));
    TEST_ASSERT_EQUAL_INT8(-1, geozoneGetVertexIdx(2, 5));

    TEST_ASSERT_TRUE(geozoneSetVertex(2, 5, 300, 400));
    TEST_ASSERT_EQUAL_INT8(2, geoZoneVertices[1].zoneId);
    TEST_ASSERT_EQUAL_INT8(1, geozoneGetVertexIdx(2, 5));
}

static void test_vertex_store_full(void)
{
    for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
        TEST_ASSERT_TRUE(geozoneSetVertex(1, i, i, i));
    }
    TEST_ASSERT_FALSE(geozoneSetVertex(1, 0, 1, 2));
    TEST_ASSERT_FALSE(geozoneSetVertex(7, 125, 1, 2));
}

static void test_vertex_reset(void)
{
    TEST_ASSERT_TRUE(geozoneSetVertex(2, 4, 100, 200));
    TEST_ASSERT_TRUE(geozoneSetVertex(2, 5, 300, 400));
    geoZonesConfig[2].vertexCount = 2;

    geozoneResetVertices(2, 4);
    TEST_ASSERT_EQUAL_INT8(-1, geoZoneVertices[0].zoneId);
    TEST_ASSERT_EQUAL_INT8(2, geoZoneVertices[1].zoneId);
    TEST_ASSERT_EQUAL_UINT8(1, geoZonesConfig[2].vertexCount);

    geozoneResetVertices(2, -1);
    TEST_ASSERT_EQUAL_INT8(-1, geoZoneVertices[1].zoneId);
    TEST_ASSERT_EQUAL_UINT8(0, geoZonesConfig[2].vertexCount);

    TEST_ASSERT_TRUE(geozoneSetVertex(3, 0, 1, 2));
    geozoneResetVertices(-1, -1);
    for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
        TEST_ASSERT_EQUAL_INT8(-1, geoZoneVertices[i].zoneId);
        TEST_ASSERT_EQUAL_INT32(0, geoZoneVertices[i].lat);
        TEST_ASSERT_EQUAL_INT32(0, geoZoneVertices[i].lon);
    }
    TEST_ASSERT_EQUAL_UINT8(0, geozoneGetUsedVerticesCount());
}

static void test_used_vertices_count_sums_zone_counts(void)
{
    geoZonesConfig[3].vertexCount = 2;
    geoZonesConfig[5].vertexCount = 1;
    TEST_ASSERT_EQUAL_UINT8(3, geozoneGetUsedVerticesCount());

    TEST_ASSERT_TRUE(geozoneSetVertex(3, 0, 1, 2));
    TEST_ASSERT_EQUAL_UINT8(3, geozoneGetUsedVerticesCount());

    geoZonesConfigReset();
    TEST_ASSERT_EQUAL_UINT8(0, geozoneGetUsedVerticesCount());
}

static void test_zone_and_vertex_blob_round_trip(void)
{
    uint8_t zoneBlob[GEOZONES_BLOB_SIZE];
    uint8_t vertexBlob[GEOZONE_VERTICES_BLOB_SIZE];

    geozoneReset(-1);
    geoZonesConfig[9].shape = GEOZONE_SHAPE_POLYGON;
    geoZonesConfig[9].type = GEOZONE_TYPE_INCLUSIVE;
    geoZonesConfig[9].minAltitude = -50;
    geoZonesConfig[9].maxAltitude = 500;
    geoZonesConfig[9].isSealevelRef = true;
    geoZonesConfig[9].fenceAction = GEOFENCE_ACTION_POS_HOLD;
    geoZonesConfig[9].vertexCount = 2;
    TEST_ASSERT_TRUE(geozoneSetVertex(9, 0, 111, 222));
    TEST_ASSERT_TRUE(geozoneSetVertex(9, 1, 333, 444));

    TEST_ASSERT_EQUAL_UINT32(GEOZONES_BLOB_SIZE,
                             geoZonesStorageBlob(zoneBlob, sizeof(zoneBlob)));
    TEST_ASSERT_EQUAL_UINT32(GEOZONE_VERTICES_BLOB_SIZE,
                             geoZoneVerticesStorageBlob(
                                 vertexBlob, sizeof(vertexBlob)));

    geoZonesConfigReset();
    geoZoneVerticesReset();
    TEST_ASSERT_EQUAL_UINT8(0, geoZonesConfig[9].vertexCount);
    TEST_ASSERT_TRUE(geoZonesStorageLoad(zoneBlob, sizeof(zoneBlob)));
    TEST_ASSERT_TRUE(geoZoneVerticesStorageLoad(vertexBlob, sizeof(vertexBlob)));
    TEST_ASSERT_EQUAL_UINT8(GEOZONE_SHAPE_POLYGON, geoZonesConfig[9].shape);
    TEST_ASSERT_EQUAL_UINT8(GEOZONE_TYPE_INCLUSIVE, geoZonesConfig[9].type);
    TEST_ASSERT_EQUAL_INT32(-50, geoZonesConfig[9].minAltitude);
    TEST_ASSERT_EQUAL_INT32(500, geoZonesConfig[9].maxAltitude);
    TEST_ASSERT_TRUE(geoZonesConfig[9].isSealevelRef);
    TEST_ASSERT_EQUAL_UINT8(GEOFENCE_ACTION_POS_HOLD,
                            geoZonesConfig[9].fenceAction);
    TEST_ASSERT_EQUAL_UINT8(2, geoZonesConfig[9].vertexCount);
    TEST_ASSERT_EQUAL_INT8(0, geozoneGetVertexIdx(9, 0));
    TEST_ASSERT_EQUAL_INT8(1, geozoneGetVertexIdx(9, 1));

    TEST_ASSERT_FALSE(geoZonesStorageLoad(zoneBlob, sizeof(zoneBlob) - 1));
    TEST_ASSERT_EQUAL_UINT8(0, geoZonesConfig[9].vertexCount);
    TEST_ASSERT_FALSE(
        geoZoneVerticesStorageLoad(vertexBlob, sizeof(vertexBlob) - 1));
    TEST_ASSERT_EQUAL_INT8(-1, geozoneGetVertexIdx(9, 0));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_block_sizes);
    RUN_TEST(test_feature_defaults_off_and_toggles);
    RUN_TEST(test_config_blob_projects_parameters);
    RUN_TEST(test_config_blob_rejects_short_buffer);
    RUN_TEST(test_config_blob_load_restores_parameters);
    RUN_TEST(test_config_blob_load_rejects_wrong_length);
    RUN_TEST(test_avoid_altitude_range_clamps_to_uint16);
    RUN_TEST(test_zone_reset);
    RUN_TEST(test_vertex_set_and_lookup);
    RUN_TEST(test_vertex_store_full);
    RUN_TEST(test_vertex_reset);
    RUN_TEST(test_used_vertices_count_sums_zone_counts);
    RUN_TEST(test_zone_and_vertex_blob_round_trip);
    return UNITY_END();
}
