/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone PG blocks and reset templates for test_msp_fc.
 *
 * test_msp_fc links nav/geozone_config.c but not config/pg.c, because it
 * doubles the PG blocks that mspFc writes (config/pg.c would define the same
 * symbols).  geozone_config.c needs the three block instances and their reset
 * templates, so they are mirrored here from config/pg.c (official
 * navigation_geozone.c:122-167).  Keep in sync with config/pg.c.
 */
#include "nav/geozone.h"

#include <string.h>

geozone_config_t geoZoneConfig;
geoZoneConfig_t geoZonesConfig[MAX_GEOZONES_IN_CONFIG];
vertexConfig_t geoZoneVertices[MAX_VERTICES_IN_CONFIG];

void geoZoneConfigReset(void)
{
    memset(&geoZoneConfig, 0, sizeof(geoZoneConfig));
    geoZoneConfig.fenceDetectionDistance = 50000;
    geoZoneConfig.avoidAltitudeRange = 5000;
    geoZoneConfig.safeAltitudeDistance = 1000;
    geoZoneConfig.nearestSafeHomeAsInclusivZone = false;
    geoZoneConfig.copterFenceStopDistance = 15000;
    geoZoneConfig.noWayHomeAction = NO_WAY_HOME_ACTION_RTH;
}

void geoZonesConfigReset(void)
{
    for (uint8_t i = 0; i < MAX_GEOZONES_IN_CONFIG; i++) {
        memset(&geoZonesConfig[i], 0, sizeof(geoZonesConfig[i]));
        geoZonesConfig[i].shape = GEOZONE_TYPE_EXCLUSIVE;
        geoZonesConfig[i].type = GEOZONE_SHAPE_CIRCULAR;
        geoZonesConfig[i].minAltitude = 0;
        geoZonesConfig[i].maxAltitude = 0;
        geoZonesConfig[i].isSealevelRef = false;
        geoZonesConfig[i].fenceAction = GEOFENCE_ACTION_NONE;
        geoZonesConfig[i].vertexCount = 0;
    }
}

void geoZoneVerticesReset(void)
{
    for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
        memset(&geoZoneVertices[i], 0, sizeof(geoZoneVertices[i]));
        geoZoneVertices[i].zoneId = -1;
        geoZoneVertices[i].idx = 0;
        geoZoneVertices[i].lat = 0;
        geoZoneVertices[i].lon = 0;
    }
}
