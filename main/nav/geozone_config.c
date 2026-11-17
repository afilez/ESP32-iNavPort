/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone zone/vertex store and parameter projection.
 *
 * CRUD is ported from iNav 8.0.0 navigation/navigation_geozone.c:169-277
 * (official tag reference third_party/inav-8.0.0); the block instances and
 * factory resets live in config/pg.c.  G2 (CLI/MSP) and G4 (runtime) call
 * these functions; this file is the single writer of the store.
 */
#include "nav/geozone.h"

#include <string.h>

#include "config/param.h"
#include "fc_log.h"

/* The official uint16_t fields are narrower than the U32 parameters. */
static bool s_avoidAltitudeClampLogged;
static bool s_safeAltitudeClampLogged;

static int32_t paramOrDefault(const char *name, int32_t fallback)
{
    int32_t value = fallback;

    (void)paramGet(name, &value);
    return value;
}

static uint16_t projectU16(const char *name, int32_t fallback, bool *logged)
{
    int32_t value = paramOrDefault(name, fallback);

    if (value > (int32_t)UINT16_MAX) {
        if (!*logged) {
            FC_LOG_INFO("geozone: %s clamped to the official uint16 field\n",
                        name);
            *logged = true;
        }
        return UINT16_MAX;
    }
    return (uint16_t)value;
}

uint8_t geozoneGetUsedVerticesCount(void)
{
    uint8_t count = 0;

    for (uint8_t i = 0; i < MAX_GEOZONES_IN_CONFIG; i++) {
        count += geoZonesConfigAt(i)->vertexCount;
    }
    return count;
}

void geozoneReset(int8_t idx)
{
    if (idx < 0) {
        for (uint8_t i = 0; i < MAX_GEOZONES_IN_CONFIG; i++) {
            geoZonesConfigMutable(i)->shape = GEOZONE_SHAPE_CIRCULAR;
            geoZonesConfigMutable(i)->type = GEOZONE_TYPE_EXCLUSIVE;
            geoZonesConfigMutable(i)->maxAltitude = 0;
            geoZonesConfigMutable(i)->minAltitude = 0;
            geoZonesConfigMutable(i)->isSealevelRef = false;
            geoZonesConfigMutable(i)->fenceAction = GEOFENCE_ACTION_NONE;
            geoZonesConfigMutable(i)->vertexCount = 0;
        }
    } else if (idx < MAX_GEOZONES_IN_CONFIG) {
        geoZonesConfigMutable(idx)->shape = GEOZONE_SHAPE_CIRCULAR;
        geoZonesConfigMutable(idx)->type = GEOZONE_TYPE_EXCLUSIVE;
        geoZonesConfigMutable(idx)->maxAltitude = 0;
        geoZonesConfigMutable(idx)->minAltitude = 0;
        geoZonesConfigMutable(idx)->isSealevelRef = false;
        geoZonesConfigMutable(idx)->fenceAction = GEOFENCE_ACTION_NONE;
        geoZonesConfigMutable(idx)->vertexCount = 0;
    }
}

void geozoneResetVertices(int8_t zoneId, int16_t idx)
{
    if (zoneId < 0 && idx < 0) {
        for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
            geoZoneVerticesMutable(i)->lat = 0;
            geoZoneVerticesMutable(i)->lon = 0;
            geoZoneVerticesMutable(i)->idx = 0;
            geoZoneVerticesMutable(i)->zoneId = -1;
        }
        for (uint8_t i = 0; i < MAX_GEOZONES_IN_CONFIG; i++) {
            geoZonesConfigMutable(i)->vertexCount = 0;
        }
    } else if (zoneId >= 0 && zoneId < MAX_GEOZONES_IN_CONFIG && idx < 0) {
        bool found = false;

        for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
            if (geoZoneVerticesAt(i)->zoneId == zoneId) {
                geoZoneVerticesMutable(i)->lat = 0;
                geoZoneVerticesMutable(i)->lon = 0;
                geoZoneVerticesMutable(i)->idx = 0;
                geoZoneVerticesMutable(i)->zoneId = -1;
                found = true;
            }
        }
        if (found) {
            geoZonesConfigMutable(zoneId)->vertexCount = 0;
        }
    } else if (zoneId >= 0 && zoneId < MAX_GEOZONES_IN_CONFIG && idx >= 0 &&
               idx < MAX_VERTICES_IN_CONFIG) {
        bool found = false;

        for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
            if (geoZoneVerticesAt(i)->zoneId == zoneId &&
                geoZoneVerticesAt(i)->idx == idx) {
                geoZoneVerticesMutable(i)->lat = 0;
                geoZoneVerticesMutable(i)->lon = 0;
                geoZoneVerticesMutable(i)->idx = 0;
                geoZoneVerticesMutable(i)->zoneId = -1;
                found = true;
                break;
            }
        }
        if (found) {
            geoZonesConfigMutable(zoneId)->vertexCount--;
        }
    }
}

bool geozoneSetVertex(uint8_t zoneId, uint8_t vertexId, int32_t lat,
                      int32_t lon)
{
    if (vertexId < MAX_VERTICES_IN_CONFIG) {
        int16_t vertexConfigIdx = -1;

        for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
            if (geoZoneVerticesAt(i)->zoneId == -1) {
                vertexConfigIdx = i;
                break;
            }
        }
        if (vertexConfigIdx >= 0) {
            geoZoneVerticesMutable(vertexConfigIdx)->zoneId = zoneId;
            geoZoneVerticesMutable(vertexConfigIdx)->idx = vertexId;
            geoZoneVerticesMutable(vertexConfigIdx)->lat = lat;
            geoZoneVerticesMutable(vertexConfigIdx)->lon = lon;
            return true;
        }
    }
    return false;
}

int8_t geozoneGetVertexIdx(uint8_t zoneId, uint8_t vertexId)
{
    for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
        if (geoZoneVerticesAt(i)->zoneId == zoneId &&
            geoZoneVerticesAt(i)->idx == vertexId) {
            return i;
        }
    }
    return -1;
}

size_t geoZoneConfigStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < GEOZONE_CONFIG_BLOB_SIZE) {
        return 0;
    }
    memset(&geoZoneConfig, 0, sizeof(geoZoneConfig));
    geoZoneConfig.fenceDetectionDistance =
        (uint32_t)paramOrDefault("geozone_detection_distance", 50000);
    geoZoneConfig.avoidAltitudeRange = projectU16(
        "geozone_avoid_altitude_range", 5000, &s_avoidAltitudeClampLogged);
    geoZoneConfig.safeAltitudeDistance = projectU16(
        "geozone_safe_altitude_distance", 1000, &s_safeAltitudeClampLogged);
    geoZoneConfig.nearestSafeHomeAsInclusivZone =
        paramOrDefault("geozone_safehome_as_inclusive", 0) != 0;
    geoZoneConfig.safeHomeFenceAction =
        (uint8_t)paramOrDefault("geozone_safehome_zone_action", 0);
    geoZoneConfig.copterFenceStopDistance =
        (uint32_t)paramOrDefault("geozone_mr_stop_distance", 15000);
    geoZoneConfig.noWayHomeAction =
        (uint8_t)paramOrDefault("geozone_no_way_home_action", 0);
    memcpy(out, &geoZoneConfig, GEOZONE_CONFIG_BLOB_SIZE);
    return GEOZONE_CONFIG_BLOB_SIZE;
}

bool geoZoneConfigStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != GEOZONE_CONFIG_BLOB_SIZE) {
        geoZoneConfigReset();
        return false;
    }
    memcpy(&geoZoneConfig, in, GEOZONE_CONFIG_BLOB_SIZE);
    (void)paramSet("geozone_detection_distance",
                   (int32_t)geoZoneConfig.fenceDetectionDistance, NULL);
    (void)paramSet("geozone_avoid_altitude_range",
                   (int32_t)geoZoneConfig.avoidAltitudeRange, NULL);
    (void)paramSet("geozone_safe_altitude_distance",
                   (int32_t)geoZoneConfig.safeAltitudeDistance, NULL);
    (void)paramSet("geozone_safehome_as_inclusive",
                   geoZoneConfig.nearestSafeHomeAsInclusivZone ? 1 : 0, NULL);
    (void)paramSet("geozone_safehome_zone_action",
                   (int32_t)geoZoneConfig.safeHomeFenceAction, NULL);
    (void)paramSet("geozone_mr_stop_distance",
                   (int32_t)geoZoneConfig.copterFenceStopDistance, NULL);
    (void)paramSet("geozone_no_way_home_action",
                   (int32_t)geoZoneConfig.noWayHomeAction, NULL);
    return true;
}

size_t geoZonesStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < GEOZONES_BLOB_SIZE) {
        return 0;
    }
    memcpy(out, geoZonesConfig, GEOZONES_BLOB_SIZE);
    return GEOZONES_BLOB_SIZE;
}

bool geoZonesStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != GEOZONES_BLOB_SIZE) {
        geoZonesConfigReset();
        return false;
    }
    memcpy(geoZonesConfig, in, GEOZONES_BLOB_SIZE);
    return true;
}

size_t geoZoneVerticesStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < GEOZONE_VERTICES_BLOB_SIZE) {
        return 0;
    }
    memcpy(out, geoZoneVertices, GEOZONE_VERTICES_BLOB_SIZE);
    return GEOZONE_VERTICES_BLOB_SIZE;
}

bool geoZoneVerticesStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != GEOZONE_VERTICES_BLOB_SIZE) {
        geoZoneVerticesReset();
        return false;
    }
    memcpy(geoZoneVertices, in, GEOZONE_VERTICES_BLOB_SIZE);
    return true;
}
