/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone runtime: zone set, current zones, zone info, detection and messages.
 *
 * Ported from iNav 8.0.0 (official tag reference third_party/inav-8.0.0)
 * src/main/navigation/navigation_geozone.c:
 *
 *   730-828   isNonGeozoneModeFromBoxInput .. geoZoneRTComp
 *   836-1002  calcPreviewPoint, calcIntersectionForZone,
 *             findNearestIntersectionZone (the bounce-course helpers live in
 *             nav/geozone_math.c)
 *   1278-1457 updateCurrentZones, updateZoneInfos
 *   1606-1738 geoZoneInit
 *   1739-1989 geozoneUpdate detection half
 *   2051-2101 isGeozoneActive, geozoneUpdateMaxHomeAltitude,
 *             geozoneIsBlockingArming
 *
 * Coordinate and sign contract (project position_t, docs/fc/02-*.md):
 *   local x = position_t.eastCm
 *   local y = position_t.northCm
 *   local z = position_t.altMm / 100   (cm, positive up)
 * position_t.vDown is NED (positive down) and is never an altitude; the one
 * vertical-velocity use negates it and converts Q16 m/s to up cm/s for the
 * predicted point.  Every vertex lat/lon (E7) is projected once through
 * positionProjectE7() in geozoneInit(); all geometry below is local cm.
 *
 * Deliberate project mappings:
 *   - isNonGeozoneModeFromBoxInput(): the project has no NAVCRUISE and no
 *     NAVCOURSEHOLD box, so it returns
 *     !(IS_RC_MODE_ACTIVE(BOXHORIZON) || IS_RC_MODE_ACTIVE(BOXANGLE)).
 *   - geozoneGetDetectionDistance(): nav_fw_loiter_radius * 3 / 2 on the
 *     airplane platform, else geozone_mr_stop_distance.
 *   - activeGeoZones keeps s_configToRuntime[] and per-zone vertex bases.  The
 *     official file indexes activeGeoZones[] by the config index, which reads
 *     past activeGeoZonesCount for a sparse store; dense stores (the official
 *     assumption) behave identically here.
 *
 * G4/G5 split: G4 owns the zone set, current zones, zone info and the
 * detection messages (NONE, LEAVING_FZ, ENTERING_NFZ, OUTSIDE_FZ, NFZ).
 * G5 owns the fence action state machine (AVOID, POS_HOLD, RTH), the
 * return-to-zone / fly-out actions, the action messages (AVOIDING_FB,
 * RETURN_TO_ZONE, FLYOUT_NFZ, AVOIDING_ALTITUDE_BREACH, POS_HOLD) and the RTH
 * NFZ avoidance path.  See the G5 block below for the nav.c seam.
 */
#include "nav/geozone.h"

#include <stddef.h>
#include <string.h>

#include "config/feature_map.h"
#include "config/param.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "math/fixed.h"
#include "nav/geozone_math.h"
#include "nav/nav.h"
#include "nav/position.h"
#include "nav/safehome.h"

#define GEOZONE_MAX_VERTICES (MAX_VERTICES_IN_CONFIG + 1)
#define GEOZONE_MAX_ZONES    (MAX_GEOZONES_IN_CONFIG + 1)

#define GEOZONE_INCLUSE_IGNORE_DISTANCE (2000 * 100)
#define GEOZONE_POS_DETECTION_DISTANCE  7500

/* navigation_geozone.c:91-115, runtime-only layout in local centimetres. */
typedef struct geoZoneRuntimeConfig_s {
    geoZoneConfig_t config;
    bool enable;
    bool isInfZone;
    uint32_t radius;
    geoPoint2_t *verticesLocal;
} geoZoneRuntimeConfig_t;

static bool s_initialised;
static geoZoneRuntimeConfig_t s_activeGeoZones[GEOZONE_MAX_ZONES];
static uint8_t s_activeGeoZonesCount;
static geoZoneRuntimeConfig_t *s_currentZones[GEOZONE_MAX_ZONES];
static uint8_t s_currentZoneCount;
static geoPoint2_t s_verticesLocal[GEOZONE_MAX_VERTICES];
static int8_t s_configToRuntime[MAX_GEOZONES_IN_CONFIG];
static geoZoneRuntimeConfig_t *s_nearestHorZone;
static geoZoneRuntimeConfig_t *s_nearestInclusiveZone;
static bool s_aboveOrUnderZone;
static bool s_isAtLeastOneInclusiveZoneActive;
static bool s_geozoneIsEnabled;
static bool s_lockRTZ;
static geoPoint2_t s_safeHomeVertex;
static geozoneRuntimeFlags_t s_flags;

/* Reduced host targets link geozone without the safehome module. */
extern const safehomeState_t *safehomeStateGet(void) __attribute__((weak));
extern bool safehomeAppliedHomeE7(int32_t *latE7, int32_t *lonE7)
    __attribute__((weak));

/*
 * Several narrow host targets (console, MSP, nav, UBX) compile this file
 * without nav/geozone_math.c.  The references stay weak so those targets link;
 * test_geozone and the firmware resolve the strong definitions.
 */
#pragma weak geoDist2
#pragma weak geoWrapCdeg
#pragma weak geoIsInAltitudeRange
#pragma weak geoIsInZone
#pragma weak geoIsPointOnLine3
#pragma weak geoIsPointInCircle
#pragma weak geoCalcNearestPointOnLine
#pragma weak geoCalcTime
#pragma weak geoCalcLine3dPolygonIntersection
#pragma weak geoCalcLineCylinderIntersection
#pragma weak geoCalcLineLineIntersection
#pragma weak geoCalcPointOnLine
#pragma weak geoCalcBounceCoursePolygon
#pragma weak geoCalcBounceCourseCircle
#pragma weak geoGeneratePolygonFromCircle
#pragma weak geoGenerateOffsetPolygon
#pragma weak geoIsPointRightFromLine
#pragma weak geoZoneConfig
#pragma weak geoZonesConfig
#pragma weak geoZoneVertices
#pragma weak feature
#pragma weak paramGet
#pragma weak positionGet
#pragma weak positionGetOrigin
#pragma weak positionGetOriginAlt
#pragma weak positionProjectE7
#pragma weak IS_RC_MODE_ACTIVE

geozone_t geozone;

static int32_t satFromI64(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static int32_t satSub32(int32_t a, int32_t b)
{
    return satFromI64((int64_t)a - b);
}

static int32_t satAdd32(int32_t a, int32_t b)
{
    return satFromI64((int64_t)a + b);
}

static bool currentPosition(geoPoint3_t *out)
{
    const position_t *pos = positionGet();

    if (pos == NULL || !pos->originSet) {
        return false;
    }
    out->x = pos->eastCm;
    out->y = pos->northCm;
    out->z = pos->altMm / 100;
    return true;
}

static int32_t currentVerticalSpeedUpCms(void)
{
    const position_t *pos = positionGet();
    int64_t numerator;
    int64_t divisor = 65536;
    int64_t up;

    if (pos == NULL) {
        return 0;
    }
    numerator = -(int64_t)pos->vDown * 100;
    if (numerator >= 0) {
        up = (numerator + divisor / 2) / divisor;
    } else {
        up = (numerator - divisor / 2) / divisor;
    }
    if (up > INT32_MAX) {
        return INT32_MAX;
    }
    if (up < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)up;
}

static int32_t currentGroundCourseCdeg(void)
{
    const position_t *pos = positionGet();

    return pos != NULL ? pos->headingCdeg : 0;
}

static int32_t currentGroundSpeedCms(void)
{
    const position_t *pos = positionGet();

    return pos != NULL ? pos->groundSpeedCms : 0;
}

/* calculateFarAwayTarget(): cm along a centidegree course. */
static void farAwayTarget(geoPoint3_t *target, int32_t courseCdeg,
                          int32_t distance)
{
    geoPoint3_t pos;
    int32_t sinQ30;
    int32_t cosQ30;

    if (!currentPosition(&pos)) {
        memset(target, 0, sizeof(*target));
        return;
    }
    radSinCosQ30(cdegToRad(courseCdeg), &sinQ30, &cosQ30);
    target->x = satAdd32(pos.x,
                         (int32_t)(((int64_t)distance * sinQ30) >> 30));
    target->y = satAdd32(pos.y,
                         (int32_t)(((int64_t)distance * cosQ30) >> 30));
    target->z = pos.z;
}

/* calculateBearingToDestination() for local cm: 0 = north, clockwise. */
static int32_t bearingToCdeg(const geoPoint2_t *from, const geoPoint2_t *to)
{
    int32_t dx = to->x - from->x;
    int32_t dy = to->y - from->y;
    int32_t ax = dx < 0 ? -dx : dx;
    int32_t ay = dy < 0 ? -dy : dy;
    int32_t maxAxis = ax > ay ? ax : ay;
    q15_t y;
    q15_t x;

    if (maxAxis == 0) {
        return 0;
    }
    y = (q15_t)(((int64_t)dx * 32767) / maxAxis);
    x = (q15_t)(((int64_t)dy * 32767) / maxAxis);
    return geoWrapCdeg(radToCdeg(radAtan2(y, x)));
}

static bool isNonGeozoneModeFromBoxInput(void)
{
    return !(IS_RC_MODE_ACTIVE(BOXHORIZON) ||
             IS_RC_MODE_ACTIVE(BOXANGLE));
}

static bool isInZoneAltitudeRange(const geoZoneRuntimeConfig_t *zone,
                                  int32_t z)
{
    return geoIsInAltitudeRange(z, zone->config.minAltitude,
                                zone->config.maxAltitude);
}

static bool isInGeozone(const geoZoneRuntimeConfig_t *zone,
                        const geoPoint3_t *pos, bool ignoreAltitude)
{
    if (s_activeGeoZonesCount == 0) {
        return false;
    }
    return geoIsInZone(zone->config.shape, pos, zone->verticesLocal,
                       zone->config.vertexCount, (int32_t)zone->radius,
                       zone->config.minAltitude, zone->config.maxAltitude,
                       ignoreAltitude);
}

static bool isPointInAnyOtherZone(const geoZoneRuntimeConfig_t *zone,
                                  uint8_t type, const geoPoint3_t *pos)
{
    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        if (zone != &s_activeGeoZones[i] &&
            s_activeGeoZones[i].config.type == type &&
            isInGeozone(&s_activeGeoZones[i], pos, false)) {
            return true;
        }
    }
    return false;
}

static uint8_t getZonesForPos(geoZoneRuntimeConfig_t *zones[],
                              const geoPoint3_t *pos, bool ignoreAltitude)
{
    uint8_t count = 0;

    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        if (isInGeozone(&s_activeGeoZones[i], pos, ignoreAltitude)) {
            if (count < GEOZONE_MAX_ZONES) {
                zones[count++] = &s_activeGeoZones[i];
            }
        }
    }
    return count;
}

static uint8_t getCurrentZones(geoZoneRuntimeConfig_t *zones[],
                               bool ignoreAltitude)
{
    geoPoint3_t pos;

    if (!currentPosition(&pos)) {
        return 0;
    }
    return getZonesForPos(zones, &pos, ignoreAltitude);
}

static int geoZoneRTComp(const geoZoneRuntimeConfig_t *a,
                         const geoZoneRuntimeConfig_t *b)
{
    if (a->enable == b->enable) {
        return 0;
    }
    return a->enable ? -1 : 1;
}

/* qsort(activeGeoZones, MAX_GEOZONES, geoZoneRTComp) without libc qsort. */
static void sortZonesByEnable(uint8_t count)
{
    for (uint8_t i = 1; i < count; i++) {
        geoZoneRuntimeConfig_t key = s_activeGeoZones[i];
        uint8_t j = i;

        while (j > 0 &&
               geoZoneRTComp(&s_activeGeoZones[j - 1], &key) > 0) {
            s_activeGeoZones[j] = s_activeGeoZones[j - 1];
            j--;
        }
        s_activeGeoZones[j] = key;
    }
}

static void calcPreviewPoint(geoPoint3_t *target)
{
    geoPoint3_t pos;
    uint32_t timeS;

    if (!currentPosition(&pos)) {
        memset(target, 0, sizeof(*target));
        return;
    }
    farAwayTarget(target, currentGroundCourseCdeg(),
                  (int32_t)geoZoneConfig.fenceDetectionDistance);
    timeS = geoCalcTime((int32_t)geoZoneConfig.fenceDetectionDistance,
                        currentGroundSpeedCms());
    target->z = satAdd32(
        pos.z,
        satFromI64((int64_t)timeS * currentVerticalSpeedUpCms()));
}

/*
 * geoIsPointOnLine3() uses the exact a + b == c identity.  Independently
 * rounded centimetre roots can miss it by 1 cm (a 30 km segment: 17009 +
 * 13007 = 30016 vs 30017), which rejected every real circular-zone
 * intersection and left circular fence actions dead.  G3 documents a 1 cm
 * rounding allowance for these plain distances, so accept it here.
 */
static bool isPointOnSegment3(const geoPoint3_t *start, const geoPoint3_t *end,
                              const geoPoint3_t *point)
{
    int64_t a = geoDist3(point, start);
    int64_t b = geoDist3(point, end);
    int64_t c = geoDist3(start, end);

    return a + b <= c + 1;
}

static bool calcIntersectionForZone(geoPoint3_t *intersection,
                                    int32_t *distance,
                                    const geoZoneRuntimeConfig_t *zone,
                                    const geoPoint3_t *start,
                                    const geoPoint3_t *end)
{
    bool hasIntersection = false;

    *distance = -1;
    if (zone->config.shape == GEOZONE_SHAPE_POLYGON) {
        hasIntersection = geoCalcLine3dPolygonIntersection(
            intersection, distance, start, end, zone->verticesLocal,
            zone->config.vertexCount, zone->config.minAltitude,
            zone->config.maxAltitude,
            zone->config.type == GEOZONE_TYPE_INCLUSIVE);
    } else if (zone->config.shape == GEOZONE_SHAPE_CIRCULAR) {
        geoPoint3_t center;

        center.x = zone->verticesLocal[0].x;
        center.y = zone->verticesLocal[0].y;
        center.z = zone->config.minAltitude;
        hasIntersection = geoCalcLineCylinderIntersection(
            intersection, distance, start, end, &center, (int32_t)zone->radius,
            satSub32(zone->config.maxAltitude, zone->config.minAltitude),
            zone->config.type == GEOZONE_TYPE_INCLUSIVE);
    }

    if (hasIntersection && isPointOnSegment3(start, end, intersection)) {
        return true;
    }
    *distance = -1;
    return false;
}

static bool findNearestIntersectionZone(geoZoneRuntimeConfig_t **intersectZone,
                                        geoPoint3_t *intersection,
                                        int32_t *distance,
                                        int32_t detectionDistance,
                                        const geoPoint3_t *start,
                                        const geoPoint3_t *end)
{
    geoZoneRuntimeConfig_t *zone = NULL;
    geoPoint3_t nearest;
    int32_t distanceToZone = INT32_MAX;

    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        geoPoint3_t currentIntersect;
        int32_t currentDistance;

        if (!calcIntersectionForZone(&currentIntersect, &currentDistance,
                                     &s_activeGeoZones[i], start, end)) {
            continue;
        }
        if (currentDistance < distanceToZone) {
            distanceToZone = currentDistance;
            zone = &s_activeGeoZones[i];
            nearest = currentIntersect;
        }
    }

    if (zone != NULL && distanceToZone < detectionDistance) {
        *intersectZone = zone;
        *distance = distanceToZone;
        *intersection = nearest;
        return true;
    }
    return false;
}

static void updateCurrentZones(void)
{
    s_currentZoneCount = getCurrentZones(s_currentZones, false);
    geozone.insideNfz = false;
    geozone.insideFz = false;
    for (uint8_t i = 0; i < s_currentZoneCount; i++) {
        if (s_currentZones[i]->config.type == GEOZONE_TYPE_EXCLUSIVE) {
            geozone.insideNfz = true;
        }
        if (s_currentZones[i]->config.type == GEOZONE_TYPE_INCLUSIVE) {
            geozone.insideFz = true;
        }
    }
}

static void updateZoneInfos(void)
{
    int32_t nearestDistanceToBorder = INT32_MAX;
    geoPoint2_t nearestBorderPoint;
    geoPoint3_t pos;
    geoZoneRuntimeConfig_t *currentZones[GEOZONE_MAX_ZONES];
    uint8_t currentZoneCount;
    int32_t z;
    int32_t currentMaxAltitude = INT32_MIN;
    int32_t currentMinAltitude = INT32_MAX;
    int64_t vertDistance;

    if (!currentPosition(&pos)) {
        return;
    }
    z = pos.z;
    s_aboveOrUnderZone = false;
    s_nearestHorZone = NULL;
    s_nearestInclusiveZone = NULL;
    currentZoneCount = getZonesForPos(currentZones, &pos, true);

    if (currentZoneCount == 1) {
        currentMaxAltitude = currentZones[0]->config.maxAltitude;
        currentMinAltitude = currentZones[0]->config.minAltitude;
        s_nearestHorZone = currentZones[0];
    } else if (currentZoneCount >= 2) {
        geoZoneRuntimeConfig_t *aboveZone = NULL;
        geoZoneRuntimeConfig_t *belowZone = NULL;
        int64_t distAbove = INT64_MAX;
        int64_t distBelow = INT64_MAX;

        for (uint8_t i = 0; i < currentZoneCount; i++) {
            geoZoneRuntimeConfig_t *current = currentZones[i];

            if (isInZoneAltitudeRange(current, z)) {
                currentMaxAltitude =
                    current->config.maxAltitude > currentMaxAltitude
                        ? current->config.maxAltitude
                        : currentMaxAltitude;
                currentMinAltitude =
                    current->config.minAltitude < currentMinAltitude
                        ? current->config.minAltitude
                        : currentMinAltitude;
                s_nearestHorZone = current;
            }

            if (current->config.minAltitude > z) {
                int64_t dist =
                    (int64_t)current->config.maxAltitude - (int64_t)z;

                if (dist < distAbove) {
                    aboveZone = current;
                    distAbove = dist;
                }
            }

            if (current->config.maxAltitude < z) {
                int64_t dist =
                    (int64_t)z - (int64_t)current->config.maxAltitude;

                if (dist < distBelow) {
                    belowZone = current;
                    distBelow = dist;
                }
            }
        }

        if (aboveZone != NULL) {
            if (aboveZone->config.type == GEOZONE_TYPE_INCLUSIVE) {
                currentMaxAltitude =
                    aboveZone->config.maxAltitude > currentMaxAltitude
                        ? aboveZone->config.maxAltitude
                        : currentMaxAltitude;
                s_nearestHorZone = aboveZone;
            } else {
                currentMaxAltitude =
                    aboveZone->config.minAltitude < currentMaxAltitude
                        ? aboveZone->config.minAltitude
                        : currentMaxAltitude;
            }
        }

        if (belowZone != NULL) {
            if (belowZone->config.type == GEOZONE_TYPE_INCLUSIVE) {
                currentMinAltitude =
                    belowZone->config.minAltitude < currentMinAltitude
                        ? belowZone->config.minAltitude
                        : currentMinAltitude;
                s_nearestHorZone = belowZone;
            } else {
                currentMinAltitude =
                    belowZone->config.maxAltitude > currentMinAltitude
                        ? belowZone->config.maxAltitude
                        : currentMinAltitude;
            }
        }
    }

    if (currentMinAltitude == INT32_MAX) {
        currentMinAltitude = 0;
    }
    if (currentMaxAltitude == INT32_MIN) {
        currentMaxAltitude = 0;
    }

    if (currentMaxAltitude == INT32_MAX && currentMinAltitude != 0) {
        vertDistance = currentMinAltitude - (int64_t)z;
        if (vertDistance < 0) {
            vertDistance = -vertDistance;
        }
        geozone.distanceVertToNearestZone = (int32_t)vertDistance;
    } else if (currentMinAltitude == 0 && currentMaxAltitude != 0) {
        geozone.distanceVertToNearestZone =
            satSub32(currentMaxAltitude, z);
    } else if (currentMinAltitude != 0 && currentMaxAltitude > 0) {
        int64_t distToMin = (int64_t)currentMinAltitude - z;
        int64_t distToMax = (int64_t)currentMaxAltitude - z;

        if (z > currentMinAltitude && z < currentMaxAltitude) {
            int64_t half = ((int64_t)currentMaxAltitude -
                            currentMinAltitude) / 2;
            int64_t absMin = distToMin < 0 ? -distToMin : distToMin;

            geozone.distanceVertToNearestZone =
                absMin < half ? satSub32(currentMinAltitude, z)
                              : satSub32(currentMaxAltitude, z);
        } else {
            int64_t absMin = distToMin < 0 ? -distToMin : distToMin;

            geozone.distanceVertToNearestZone =
                (int32_t)(absMin < distToMax ? absMin : distToMax);
        }
    } else {
        geozone.distanceVertToNearestZone = 0;
    }

    if (currentZoneCount == 0) {
        geozone.currentzoneMaxAltitude = 0;
        geozone.currentzoneMinAltitude = 0;
    } else {
        if (z < currentMinAltitude || z > currentMaxAltitude) {
            s_aboveOrUnderZone = true;
        }

        if (currentMaxAltitude > 0) {
            geozone.currentzoneMaxAltitude =
                satSub32(currentMaxAltitude,
                         geoZoneConfig.safeAltitudeDistance);
        } else {
            geozone.currentzoneMaxAltitude = 0;
        }

        if (currentMinAltitude > 0) {
            geozone.currentzoneMinAltitude =
                satAdd32(currentMinAltitude,
                         geoZoneConfig.safeAltitudeDistance);
        } else {
            geozone.currentzoneMinAltitude = 0;
        }
    }

    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        geoZoneRuntimeConfig_t *zone = &s_activeGeoZones[i];

        if (currentZoneCount == 0 && s_isAtLeastOneInclusiveZoneActive &&
            zone->config.type == GEOZONE_TYPE_EXCLUSIVE) {
            continue;
        }

        if (zone->config.shape == GEOZONE_SHAPE_POLYGON) {
            geoPoint2_t flatPos = {.x = pos.x, .y = pos.y};
            geoPoint2_t *prev =
                &zone->verticesLocal[zone->config.vertexCount - 1];

            for (uint8_t j = 0; j < zone->config.vertexCount; j++) {
                geoPoint2_t *current = &zone->verticesLocal[j];
                geoPoint2_t nearest =
                    geoCalcNearestPointOnLine(prev, current, &flatPos);
                int64_t dist = geoDist2(&flatPos, &nearest);

                if (dist < nearestDistanceToBorder) {
                    nearestDistanceToBorder = (int32_t)dist;
                    nearestBorderPoint = nearest;
                    geozone.directionToNearestZone =
                        bearingToCdeg(&flatPos, &nearestBorderPoint);
                    geozone.distanceHorToNearestZone = (int32_t)dist;
                    s_nearestInclusiveZone = zone;
                }
                prev = current;
            }
        } else if (zone->config.shape == GEOZONE_SHAPE_CIRCULAR) {
            geoPoint2_t flatPos = {.x = pos.x, .y = pos.y};
            geoPoint2_t *center = &zone->verticesLocal[0];
            int64_t dist = geoDist2(&flatPos, center);
            int32_t directionToBorder;

            dist -= zone->radius;
            if (dist < 0) {
                dist = -dist;
            }
            if (dist < nearestDistanceToBorder) {
                nearestDistanceToBorder = (int32_t)dist;
                directionToBorder = bearingToCdeg(&flatPos, center);
                if (geoIsPointInCircle(&flatPos, center,
                                       (int32_t)zone->radius)) {
                    directionToBorder = geoWrapCdeg(directionToBorder + 18000);
                }
                geozone.directionToNearestZone = directionToBorder;
                geozone.distanceHorToNearestZone = (int32_t)dist;
                s_nearestInclusiveZone = zone;
            }
        }

        if (s_aboveOrUnderZone && s_nearestHorZone != NULL &&
            (uint32_t)(geozone.distanceVertToNearestZone < 0
                           ? -geozone.distanceVertToNearestZone
                           : geozone.distanceVertToNearestZone) <
                (uint32_t)geozone.distanceHorToNearestZone) {
            s_nearestInclusiveZone = s_nearestHorZone;
            geozone.distanceHorToNearestZone = 0;
        }
    }

    geozone.nearestHorZoneHasAction =
        s_nearestHorZone != NULL &&
        s_nearestHorZone->config.fenceAction != GEOFENCE_ACTION_NONE;
}

/*
 * Fence actions and RTH avoidance, G5.  Ported from navigation_geozone.c
 * 1018-1277 (bounce course, path points, isPosInGreenAlt, checkPathPointOrSetAlt,
 * calcRthCourse), 1458-1604 (performeFenceAction, endFenceAction) and
 * 1989-2049 (RTH avoidance waypoints).
 *
 * The actions talk to nav.c's internal FSM instead of posControl:
 *   posControl.sendTo.*            -> navSendToTarget()
 *   posControl.flags.sendToActive  -> navSendToIsActive()
 *   activateSendTo/abortSendTo     -> navSendToActivate/Abort()
 *   forcedPosholdActive            -> navForcedPosHoldActivate/Abort()
 *   forcedRTHActivated             -> navActivateForcedRth/navAbortForcedRth()
 * None of these change navState_t; SEND_TO stays internal to nav.c.
 *
 * pathPoint_t units (this port): point is local centimetres (x east, y north,
 * z up), distance is centimetres with the official weighting
 * horizontal + 2 * |dz|, prev is an array index (-1 = none).  iNav's float
 * FLT_MAX sentinel becomes INT64_MAX.
 */

#define GEOZONE_MAX_DISTANCE_FLY_OVER_POINTS 50000
#define GEOZONE_MAX_PATH_POINTS (2 + 2 * GEOZONE_MAX_VERTICES)
#define GEOZONE_CIRCLE_POLY_SIDES 6
#define GEOZONE_STICK_LOCK_MIN_TIME_MS 2500u
#define GEOZONE_AVOID_TIMEOUT_MS 30000u
#define GEOZONE_STICK_MOVE_THRESHOLD_US 40
#define GEOZONE_MAX_RTH_WAYPOINTS (GEOZONE_MAX_VERTICES / 2)
#define GEOZONE_RTH_OVERRIDE_TIMEOUT_MS 1000u

#define GEOZONE_IS_IN_TOLERANCE_RANGE(a, b, t) \
    (((a) > (b) - (t)) && ((a) < (b) + (t)))

typedef enum {
    GEOZONE_ACTION_STATE_NONE,
    GEOZONE_ACTION_STATE_AVOIDING,
    GEOZONE_ACTION_STATE_AVOIDING_UPWARD,
    GEOZONE_ACTION_STATE_AVOIDING_ALTITUDE,
    GEOZONE_ACTION_STATE_RETURN_TO_FZ,
    GEOZONE_ACTION_STATE_FLYOUT_NFZ,
    GEOZONE_ACTION_STATE_POSHOLD,
    GEOZONE_ACTION_STATE_RTH
} geozoneActionState_e;

typedef struct {
    geoPoint3_t point;
    int64_t distance;
    int16_t prev;
    bool visited;
} pathPoint_t;

static geozoneActionState_e s_actionState;
static uint32_t s_actionStartMs;
static int32_t s_avoidCourse;
static geoPoint3_t s_avoidingPoint;
static geoPoint3_t s_rthWaypoints[GEOZONE_MAX_RTH_WAYPOINTS];
static uint8_t s_rthWaypointIndex;
static int8_t s_rthWaypointCount;
static bool s_noZoneRTH;
static uint32_t s_rthOverrideStartMs;
static bool s_rthHomeSwitchLastState;
static pathPoint_t s_pathPoints[GEOZONE_MAX_PATH_POINTS];
static geoPoint2_t s_safeZone[GEOZONE_MAX_VERTICES];
static geoZoneRuntimeConfig_t *s_reachIntersectZones[GEOZONE_MAX_ZONES];
static geoZoneRuntimeConfig_t *s_reachStartZones[GEOZONE_MAX_ZONES];
static geoZoneRuntimeConfig_t *s_reachEndZones[GEOZONE_MAX_ZONES];

extern uint16_t rxGetChannelValue(uint8_t channel) __attribute__((weak));
extern void navSendToActivate(void) __attribute__((weak));
extern void navSendToAbort(void) __attribute__((weak));
extern bool navSendToIsActive(void) __attribute__((weak));
extern navSendToState_t *navSendToTarget(void) __attribute__((weak));
extern void navForcedPosHoldActivate(void) __attribute__((weak));
extern void navForcedPosHoldAbort(void) __attribute__((weak));
extern void navActivateForcedRth(void) __attribute__((weak));
extern void navAbortForcedRth(void) __attribute__((weak));
extern void navHoldCurrentAltitude(void) __attribute__((weak));
extern bool fcLaunchIsActive(void) __attribute__((weak));
extern fwAutolandStage_t navAutolandGetStage(void) __attribute__((weak));

static void homePosition(geoPoint3_t *home);

static int32_t localAbsI32(int32_t value)
{
    return value < 0 ? -value : value;
}

/* iNav areSticksDeflectdFromChannelValue() (navigation_geozone.c:730-733).
 * This tree is AETR: roll 0, pitch 1, yaw 3 (iNav's RPYT puts yaw at 2). */
static bool sticksDeflectedFromChannelValue(void)
{
    if (rxGetChannelValue == NULL) {
        return false;
    }
    return localAbsI32((int32_t)rxGetChannelValue(0) - 1500) +
               localAbsI32((int32_t)rxGetChannelValue(1) - 1500) +
               localAbsI32((int32_t)rxGetChannelValue(3) - 1500) >=
           GEOZONE_STICK_MOVE_THRESHOLD_US;
}

/* iNav calculateDistanceToDestination() (navigation.c:2964-2971), horizontal. */
static int32_t distanceToLocalPointCm(const geoPoint3_t *point)
{
    geoPoint3_t pos;
    int64_t north;
    int64_t east;

    if (!currentPosition(&pos)) {
        return INT32_MAX;
    }
    north = (int64_t)point->y - pos.y;
    east = (int64_t)point->x - pos.x;
    return sqrtI64(north * north + east * east);
}

static navSendToState_t *sendToTarget(void)
{
    return navSendToTarget != NULL ? navSendToTarget() : NULL;
}

static bool sendToIsActive(void)
{
    return navSendToIsActive != NULL && navSendToIsActive();
}

static void activateSendTo(void)
{
    if (!geozone.avoidInRTHInProgress && navSendToActivate != NULL) {
        navSendToActivate();
    }
}

static void abortSendTo(void)
{
    if (navSendToAbort != NULL) {
        navSendToAbort();
    }
}

static void activateForcedPosHold(void)
{
    if (!geozone.avoidInRTHInProgress && navForcedPosHoldActivate != NULL) {
        navForcedPosHoldActivate();
    }
}

static void abortForcedPosHold(void)
{
    if (navForcedPosHoldAbort != NULL) {
        navForcedPosHoldAbort();
    }
}

static void activateForcedRTH(void)
{
    if (navActivateForcedRth != NULL) {
        navActivateForcedRth();
    }
}

static void abortForcedRTH(void)
{
    if (navAbortForcedRth != NULL) {
        navAbortForcedRth();
    }
}

/* iNav calcBounceCourseForZone() (navigation_geozone.c:1033-1059). */
static int32_t calcBounceCourseForZone(const geoZoneRuntimeConfig_t *zone,
                                       const geoPoint3_t *prevPoint,
                                       const geoPoint3_t *intersection)
{
    int32_t course = 0;
    geoPoint3_t pos;
    geoPoint2_t flatPos;
    geoPoint2_t flatPrev;

    if (!currentPosition(&pos)) {
        return -1;
    }
    flatPos.x = pos.x;
    flatPos.y = pos.y;
    flatPrev.x = prevPoint->x;
    flatPrev.y = prevPoint->y;

    if (zone->config.shape == GEOZONE_SHAPE_POLYGON) {
        geoPoint2_t intersect;
        const geoPoint2_t *p1;
        const geoPoint2_t *p2 = NULL;
        bool found = false;

        if (zone->config.vertexCount == 0) {
            return -1;
        }
        p1 = &zone->verticesLocal[zone->config.vertexCount - 1];
        for (uint8_t i = 0; i < zone->config.vertexCount; i++) {
            p2 = &zone->verticesLocal[i];
            if (geoCalcLineLineIntersection(&intersect, p1, p2, &flatPos,
                                            &flatPrev, true)) {
                found = true;
                break;
            }
            p1 = p2;
        }
        if (!found || p2 == NULL) {
            return -1;
        }
        course = geoCalcBounceCoursePolygon(currentGroundCourseCdeg(),
                                            &flatPos, &intersect, p1, p2);
    } else if (zone->config.shape == GEOZONE_SHAPE_CIRCULAR) {
        geoPoint2_t flatIntersect = {.x = intersection->x,
                                     .y = intersection->y};

        course = geoCalcBounceCourseCircle(currentGroundCourseCdeg(), &flatPos,
                                           &flatIntersect,
                                           &zone->verticesLocal[0]);
    }
    return course;
}

/* iNav initPathPoint() (navigation_geozone.c:1061-1071). */
static bool initPathPoint(pathPoint_t *pathPoints, const geoPoint3_t *pos,
                          uint8_t *idx)
{
    if (*idx + 1 >= GEOZONE_MAX_PATH_POINTS) {
        return false;
    }
    pathPoints[*idx].distance = INT64_MAX;
    pathPoints[*idx].visited = false;
    pathPoints[*idx].prev = -1;
    pathPoints[*idx].point = *pos;
    (*idx)++;
    return true;
}

/* iNav isPosInGreenAlt() (navigation_geozone.c:1073-1084). */
static bool isPosInGreenAlt(geoZoneRuntimeConfig_t *zones[],
                            uint8_t zoneCount, int32_t alt)
{
    bool isInNfz = false;
    bool isInFz = false;

    for (uint8_t j = 0; j < zoneCount; j++) {
        if (isInZoneAltitudeRange(zones[j], alt)) {
            isInFz = zones[j]->config.type == GEOZONE_TYPE_INCLUSIVE;
            isInNfz = zones[j]->config.type == GEOZONE_TYPE_EXCLUSIVE;
        }
    }
    return !isInNfz && (!s_isAtLeastOneInclusiveZoneActive || isInFz);
}

/* iNav checkPathPointOrSetAlt() (navigation_geozone.c:1086-1121). */
static bool checkPathPointOrSetAlt(geoPoint3_t *pos)
{
    geoZoneRuntimeConfig_t *zones[GEOZONE_MAX_ZONES];
    uint8_t zoneCount = getZonesForPos(zones, pos, true);
    int32_t safeAlt = geoZoneConfig.safeAltitudeDistance;
    bool isInExclusive = false;

    if (zoneCount == 0) {
        return !s_isAtLeastOneInclusiveZoneActive;
    }
    if (zoneCount == 1 && zones[0]->config.type == GEOZONE_TYPE_INCLUSIVE) {
        return true;
    }
    for (uint8_t i = 0; i < zoneCount; i++) {
        if (zones[i]->config.type == GEOZONE_TYPE_EXCLUSIVE &&
            isInGeozone(zones[i], pos, false)) {
            isInExclusive = true;
            if (zones[i]->config.minAltitude != 0) {
                int32_t min = satSub32(zones[i]->config.minAltitude,
                                       satFromI64(2 * (int64_t)safeAlt));

                if (isPosInGreenAlt(zones, zoneCount, min)) {
                    pos->z = min;
                    return true;
                }
            }
            if (!zones[i]->isInfZone ||
                zones[i]->config.maxAltitude < INT32_MAX) {
                int32_t max = satAdd32(zones[i]->config.maxAltitude,
                                       satFromI64(2 * (int64_t)safeAlt));

                if (isPosInGreenAlt(zones, zoneCount, max)) {
                    pos->z = max;
                    return true;
                }
            }
        }
    }
    return !isInExclusive;
}

/* iNav isPointDirectReachable() (navigation_geozone.c:930-1016). */
static bool isPointDirectReachable(const geoPoint3_t *start,
                                   const geoPoint3_t *point)
{
    int32_t currentDistance = 0;
    bool pointIsInOverlappingZone = false;
    bool pointIsInExclusiveZone = false;
    bool hasIntersection = false;

    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        geoPoint3_t currentIntersect;
        uint8_t intersectZonesCount;
        uint8_t startZonesCount;
        uint8_t endZonesCount;

        if (!calcIntersectionForZone(&currentIntersect, &currentDistance,
                                     &s_activeGeoZones[i], start, point)) {
            continue;
        }
        hasIntersection = true;

        intersectZonesCount =
            getZonesForPos(s_reachIntersectZones, &currentIntersect, false);
        for (uint8_t j = 0; j < intersectZonesCount; j++) {
            if (s_reachIntersectZones[j]->config.type ==
                GEOZONE_TYPE_EXCLUSIVE) {
                pointIsInExclusiveZone = true;
                break;
            }
        }
        if (pointIsInExclusiveZone) {
            break;
        }
        if (intersectZonesCount < 2) {
            break;
        }

        startZonesCount = getZonesForPos(s_reachStartZones, start, false);
        endZonesCount = getZonesForPos(s_reachEndZones, point, false);
        for (uint8_t j = 0; j < intersectZonesCount; j++) {
            for (uint8_t k = 0; k < startZonesCount; k++) {
                for (uint8_t l = 0; l < endZonesCount; l++) {
                    if (s_reachIntersectZones[j] == s_reachStartZones[k] &&
                        s_reachIntersectZones[j] == s_reachEndZones[l]) {
                        pointIsInOverlappingZone = true;
                        break;
                    }
                }
                if (pointIsInOverlappingZone) {
                    break;
                }
            }
            if (pointIsInOverlappingZone) {
                break;
            }
        }
    }
    return !pointIsInExclusiveZone && (!hasIntersection || pointIsInOverlappingZone);
}

/*
 * iNav calcRthCourse() (navigation_geozone.c:1125-1276).  Return value:
 * 0 direct target reachable, -1 no way, >0 number of avoidance waypoints
 * written to `waypoints`.  This port bounds the output by
 * GEOZONE_MAX_RTH_WAYPOINTS and returns -1 instead of writing past it.
 */
static int8_t calcRthCourse(geoPoint3_t *waypoints, const geoPoint3_t *point,
                            const geoPoint3_t *target)
{
    uint8_t pathPointCount = 0;
    geoPoint3_t start = *point;
    int32_t offset;
    int16_t node;
    int32_t waypointCount;

    if (isPointDirectReachable(&start, target)) {
        return 0;
    }

    offset = (int32_t)geozoneGetDetectionDistance();
    if (geozone.distanceVertToNearestZone <= offset) {
        farAwayTarget(&start, geoWrapCdeg(geozone.directionToNearestZone + 18000),
                      offset);
    }

    s_pathPoints[pathPointCount].visited = true;
    s_pathPoints[pathPointCount].distance = 0;
    s_pathPoints[pathPointCount].prev = -1;
    s_pathPoints[pathPointCount].point = start;
    pathPointCount++;

    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        const geoPoint2_t *verticesZone;
        geoPoint2_t verticesCirclePoly[GEOZONE_CIRCLE_POLY_SIDES];
        uint8_t verticesZoneCount;
        int32_t zMin;
        int32_t zMax = 0;
        int32_t zoneOffset;

        if (s_activeGeoZones[i].config.shape == GEOZONE_SHAPE_POLYGON) {
            verticesZone = s_activeGeoZones[i].verticesLocal;
            verticesZoneCount = s_activeGeoZones[i].config.vertexCount;
        } else {
            geoGeneratePolygonFromCircle(
                verticesCirclePoly, &s_activeGeoZones[i].verticesLocal[0],
                (int32_t)s_activeGeoZones[i].radius,
                GEOZONE_CIRCLE_POLY_SIDES);
            verticesZone = verticesCirclePoly;
            verticesZoneCount = GEOZONE_CIRCLE_POLY_SIDES;
        }
        if (verticesZoneCount == 0) {
            continue;
        }

        zoneOffset = (int32_t)(((int64_t)geozoneGetDetectionDistance() * 2) / 3);
        if (s_activeGeoZones[i].config.type == GEOZONE_TYPE_INCLUSIVE) {
            zoneOffset = -zoneOffset;
        }

        zMin = start.z;
        if (!isInZoneAltitudeRange(&s_activeGeoZones[i], start.z) &&
            s_activeGeoZones[i].config.minAltitude > 0) {
            zMin = satAdd32(s_activeGeoZones[i].config.minAltitude,
                            satFromI64(2 * (int64_t)geoZoneConfig
                                               .safeAltitudeDistance));
        }
        if (s_activeGeoZones[i].config.type == GEOZONE_TYPE_INCLUSIVE &&
            (!s_activeGeoZones[i].isInfZone ||
             s_activeGeoZones[i].config.maxAltitude < INT32_MAX)) {
            zMax = satSub32(s_activeGeoZones[i].config.maxAltitude,
                            satFromI64(2 * (int64_t)geoZoneConfig
                                               .safeAltitudeDistance));
        } else if (s_activeGeoZones[i].config.type ==
                       GEOZONE_TYPE_EXCLUSIVE &&
                   (!s_activeGeoZones[i].isInfZone ||
                    s_activeGeoZones[i].config.maxAltitude < INT32_MAX)) {
            zMax = satAdd32(s_activeGeoZones[i].config.maxAltitude,
                            satFromI64(2 * (int64_t)geoZoneConfig
                                               .safeAltitudeDistance));
        }

        geoGenerateOffsetPolygon(s_safeZone, verticesZone, verticesZoneCount,
                                 zoneOffset);
        {
            const geoPoint2_t *prev = &s_safeZone[verticesZoneCount - 1];

            for (uint8_t j = 0; j < verticesZoneCount; j++) {
                const geoPoint2_t *current = &s_safeZone[j];

                if (zMax > 0) {
                    geoPoint3_t max = {.x = current->x,
                                       .y = current->y,
                                       .z = zMax};

                    if (checkPathPointOrSetAlt(&max)) {
                        if (!initPathPoint(s_pathPoints, &max,
                                           &pathPointCount)) {
                            return -1;
                        }
                    }
                    if (s_activeGeoZones[i].config.type ==
                        GEOZONE_TYPE_EXCLUSIVE) {
                        int32_t dist = geoDist2(prev, current);

                        if (dist > GEOZONE_MAX_DISTANCE_FLY_OVER_POINTS) {
                            uint8_t sectionCount = (uint8_t)(
                                dist / GEOZONE_MAX_DISTANCE_FLY_OVER_POINTS);
                            int32_t step =
                                GEOZONE_MAX_DISTANCE_FLY_OVER_POINTS;

                            for (uint8_t k = 0; k < sectionCount; k++) {
                                geoPoint2_t flyOver;
                                geoPoint3_t flyOverMax;

                                geoCalcPointOnLine(&flyOver, prev, current,
                                                   step);
                                flyOverMax.x = flyOver.x;
                                flyOverMax.y = flyOver.y;
                                flyOverMax.z = zMax;
                                if (checkPathPointOrSetAlt(&flyOverMax)) {
                                    if (!initPathPoint(s_pathPoints,
                                                       &flyOverMax,
                                                       &pathPointCount)) {
                                        return -1;
                                    }
                                }
                                step += GEOZONE_MAX_DISTANCE_FLY_OVER_POINTS;
                            }
                        }
                    }
                }
                if (zMin > 0) {
                    geoPoint3_t min = {.x = current->x,
                                       .y = current->y,
                                       .z = zMin};

                    if (checkPathPointOrSetAlt(&min)) {
                        if (!initPathPoint(s_pathPoints, &min,
                                           &pathPointCount)) {
                            return -1;
                        }
                    }
                }
                prev = current;
            }
        }
    }

    if (!initPathPoint(s_pathPoints, target, &pathPointCount)) {
        return -1;
    }

    node = 0;
    while (!s_pathPoints[pathPointCount - 1].visited) {
        int16_t nextNode = node;
        int64_t min = INT64_MAX;

        for (uint8_t i = 1; i < pathPointCount; i++) {
            int64_t currentDist = INT64_MAX;
            int64_t base = s_pathPoints[node].distance;

            if (base != INT64_MAX &&
                isPointDirectReachable(&s_pathPoints[node].point,
                                       &s_pathPoints[i].point)) {
                geoPoint2_t from = {.x = s_pathPoints[node].point.x,
                                    .y = s_pathPoints[node].point.y};
                geoPoint2_t to = {.x = s_pathPoints[i].point.x,
                                  .y = s_pathPoints[i].point.y};
                int32_t distAlt = localAbsI32(s_pathPoints[node].point.z -
                                              s_pathPoints[i].point.z);

                currentDist = base + geoDist2(&from, &to) + 2 * distAlt;
            }
            if (currentDist < s_pathPoints[i].distance &&
                !s_pathPoints[i].visited) {
                s_pathPoints[i].distance = currentDist;
                s_pathPoints[i].prev = node;
            }
            if (min > s_pathPoints[i].distance &&
                !s_pathPoints[i].visited) {
                min = s_pathPoints[i].distance;
                nextNode = (int16_t)i;
            }
        }
        if (min == INT64_MAX) {
            return -1;
        }
        node = nextNode;
        s_pathPoints[node].visited = true;
    }

    waypointCount = 0;
    node = (int16_t)(pathPointCount - 1);
    while (node != 0) {
        waypointCount++;
        node = s_pathPoints[node].prev;
        if (waypointCount > (int32_t)GEOZONE_MAX_RTH_WAYPOINTS + 1) {
            return -1;
        }
    }
    if (waypointCount < 1 ||
        waypointCount - 1 > (int32_t)GEOZONE_MAX_RTH_WAYPOINTS) {
        return -1;
    }

    node = s_pathPoints[pathPointCount - 1].prev;
    for (int32_t i = waypointCount - 2; i >= 0; i--) {
        if (node <= 0) {
            return -1;
        }
        waypoints[i] = s_pathPoints[node].point;
        node = s_pathPoints[node].prev;
    }
    return (int8_t)(waypointCount - 1);
}

/* iNav performeFenceAction() (navigation_geozone.c:1458-1572). */
static void performeFenceAction(geoZoneRuntimeConfig_t *zone,
                                geoPoint3_t *intersection, uint32_t nowMs)
{
    geoPoint3_t pos;
    geoPoint3_t prevPoint;
    int32_t alt;
    int32_t safeAlt = geoZoneConfig.safeAltitudeDistance;
    int32_t fenceDistance = (int32_t)geoZoneConfig.fenceDetectionDistance;
    navSendToState_t *target;

    if (isNonGeozoneModeFromBoxInput() || geozone.avoidInRTHInProgress ||
        distanceToLocalPointCm(intersection) >
            (int32_t)geozoneGetDetectionDistance()) {
        return;
    }
    alt = intersection->z;
    if (alt == zone->config.maxAltitude || alt == zone->config.minAltitude) {
        return;
    }
    if (!currentPosition(&pos)) {
        return;
    }
    calcPreviewPoint(&prevPoint);
    target = sendToTarget();

    if (zone->config.fenceAction == GEOFENCE_ACTION_AVOID) {
        bool avoidFzStep = false;
        int32_t fzStepAlt = 0;

        if (zone->config.type == GEOZONE_TYPE_INCLUSIVE) {
            geoZoneRuntimeConfig_t *zones[GEOZONE_MAX_ZONES];
            uint8_t zoneCount = getZonesForPos(zones, intersection, true);
            int32_t maxAlt = INT32_MAX;

            for (uint8_t i = 0; i < zoneCount; i++) {
                if (zones[i]->config.type == GEOZONE_TYPE_INCLUSIVE &&
                    zones[i]->config.minAltitude > intersection->z &&
                    zones[i]->config.minAltitude < maxAlt) {
                    maxAlt = zones[i]->config.minAltitude;
                }
            }
            if (maxAlt < INT32_MAX) {
                fzStepAlt = satAdd32(maxAlt, satFromI64(2 * (int64_t)safeAlt));
                avoidFzStep = true;
            }
        }

        if ((zone->config.type == GEOZONE_TYPE_EXCLUSIVE &&
             geozone.zoneInfo > 0 &&
             geozone.zoneInfo < (int32_t)geoZoneConfig.avoidAltitudeRange) ||
            avoidFzStep) {
            geoPoint3_t farTarget;

            if (target == NULL) {
                return;
            }
            farAwayTarget(&farTarget, currentGroundCourseCdeg(),
                          fenceDistance * 2);
            target->northCm = farTarget.y;
            target->eastCm = farTarget.x;
            target->altCm =
                avoidFzStep
                    ? fzStepAlt
                    : satAdd32(zone->config.maxAltitude,
                               satFromI64(2 * (int64_t)safeAlt));
            target->lockSticks = true;
            target->lockStickTimeMs = GEOZONE_STICK_LOCK_MIN_TIME_MS;
            target->targetRangeCm = GEOZONE_POS_DETECTION_DISTANCE;
            target->altitudeTargetRangeCm = safeAlt / 2;
            s_avoidingPoint = *intersection;
            s_actionState = GEOZONE_ACTION_STATE_AVOIDING_UPWARD;
            s_actionStartMs = nowMs;
            activateSendTo();
        } else {
            geoPoint3_t farTarget;

            s_avoidCourse =
                calcBounceCourseForZone(zone, &prevPoint, intersection);
            if (s_avoidCourse == -1 || target == NULL) {
                return;
            }
            farAwayTarget(&farTarget, s_avoidCourse, fenceDistance * 2);
            target->northCm = farTarget.y;
            target->eastCm = farTarget.x;
            target->altCm = farTarget.z;
            if (geozone.currentzoneMaxAltitude > 0 &&
                pos.z > geozone.currentzoneMaxAltitude) {
                target->altCm = satSub32(geozone.currentzoneMaxAltitude,
                                        safeAlt / 4);
            } else if (geozone.currentzoneMinAltitude != 0 &&
                       pos.z < geozone.currentzoneMinAltitude) {
                target->altCm = satAdd32(geozone.currentzoneMinAltitude,
                                        safeAlt / 4);
            }
            target->lockSticks = true;
            target->lockStickTimeMs = GEOZONE_AVOID_TIMEOUT_MS;
            target->targetRangeCm = GEOZONE_POS_DETECTION_DISTANCE;
            target->altitudeTargetRangeCm = safeAlt / 2;
            s_avoidingPoint = *intersection;
            s_actionState = GEOZONE_ACTION_STATE_AVOIDING;
            s_actionStartMs = nowMs;
            activateSendTo();
        }
    } else if (zone->config.fenceAction == GEOFENCE_ACTION_POS_HOLD) {
        s_actionState = GEOZONE_ACTION_STATE_POSHOLD;
        if (STATE(AIRPLANE)) {
            if (zone->config.shape == GEOZONE_SHAPE_POLYGON) {
                geoPoint3_t refPoint;
                int32_t course =
                    calcBounceCourseForZone(zone, &prevPoint, intersection);

                farAwayTarget(&refPoint, course, fenceDistance * 2);
                {
                    geoPoint2_t flatPos = {.x = pos.x, .y = pos.y};
                    geoPoint2_t flatPrev = {.x = prevPoint.x,
                                            .y = prevPoint.y};
                    geoPoint2_t flatRef = {.x = refPoint.x,
                                           .y = refPoint.y};

                    geozone.loiterDir =
                        geoIsPointRightFromLine(&flatPos, &flatPrev, &flatRef)
                            ? 1
                            : -1;
                }
            } else if (zone->config.shape == GEOZONE_SHAPE_CIRCULAR) {
                geoPoint2_t flatPos = {.x = pos.x, .y = pos.y};
                geoPoint2_t flatPrev = {.x = prevPoint.x,
                                        .y = prevPoint.y};

                geozone.loiterDir =
                    geoIsPointRightFromLine(&flatPos, &flatPrev,
                                            &zone->verticesLocal[0])
                        ? -1
                        : 1;
            }
        }
        geozone.sticksLocked = true;
        activateForcedPosHold();
        s_actionStartMs = nowMs;
    } else if (zone->config.fenceAction == GEOFENCE_ACTION_RTH) {
        s_actionState = GEOZONE_ACTION_STATE_RTH;
        geozone.sticksLocked = true;
        activateForcedRTH();
        s_actionStartMs = nowMs;
    }
}

/* iNav endFenceAction() (navigation_geozone.c:1574-1604). */
static void endFenceAction(void)
{
    navSendToState_t *target = sendToTarget();

    if (target != NULL) {
        target->lockSticks = false;
    }
    geozone.sticksLocked = false;

    switch (s_actionState) {
    case GEOZONE_ACTION_STATE_AVOIDING:
    case GEOZONE_ACTION_STATE_AVOIDING_UPWARD:
    case GEOZONE_ACTION_STATE_AVOIDING_ALTITUDE:
    case GEOZONE_ACTION_STATE_FLYOUT_NFZ:
    case GEOZONE_ACTION_STATE_RETURN_TO_FZ:
        abortSendTo();
        break;
    case GEOZONE_ACTION_STATE_POSHOLD:
        abortForcedPosHold();
        break;
    case GEOZONE_ACTION_STATE_RTH:
        abortForcedRTH();
        break;
    default:
        break;
    }

    s_actionState = GEOZONE_ACTION_STATE_NONE;

    if (IS_RC_MODE_ACTIVE(BOXNAVALTHOLD) && navHoldCurrentAltitude != NULL) {
        navHoldCurrentAltitude();
    }
    abortSendTo();
}

void geozoneResetRTH(void)
{
    geozone.avoidInRTHInProgress = false;
    s_rthWaypointIndex = 0;
    s_rthWaypointCount = 0;
}

void geozoneSetupRTH(void)
{
    s_noZoneRTH = !geozone.insideFz && s_isAtLeastOneInclusiveZoneActive;
}

bool geozoneRthAvoidInProgress(void)
{
    return geozone.avoidInRTHInProgress;
}

bool geozoneGetCurrentRthAvoidWaypoint(int32_t *northCm, int32_t *eastCm,
                                       int32_t *altCm)
{
    if (s_rthWaypointCount <= 0 ||
        s_rthWaypointIndex >= (uint8_t)s_rthWaypointCount) {
        return false;
    }
    if (northCm != NULL) {
        *northCm = s_rthWaypoints[s_rthWaypointIndex].y;
    }
    if (eastCm != NULL) {
        *eastCm = s_rthWaypoints[s_rthWaypointIndex].x;
    }
    if (altCm != NULL) {
        *altCm = s_rthWaypoints[s_rthWaypointIndex].z;
    }
    return true;
}

void geozoneAdvanceRthAvoidWaypoint(void)
{
    if (s_rthWaypointIndex < (uint8_t)s_rthWaypointCount) {
        s_rthWaypointIndex++;
    }
}

bool geoZoneIsLastRthWaypoint(void)
{
    return s_rthWaypointIndex == (uint8_t)(s_rthWaypointCount - 1);
}

int8_t geozoneCheckForNFZAtCourse(bool isRTH)
{
    geoPoint3_t pos;
    geoPoint3_t home;
    int8_t waypointCount;

    (void)isRTH;
    if (geozone.avoidInRTHInProgress || s_noZoneRTH || !s_geozoneIsEnabled ||
        !s_initialised) {
        return 0;
    }
    updateCurrentZones();
    if (geozone.insideNfz ||
        (s_isAtLeastOneInclusiveZoneActive && !geozone.insideFz)) {
        return 0;
    }
    if (!currentPosition(&pos)) {
        return 0;
    }
    homePosition(&home);
    waypointCount = calcRthCourse(s_rthWaypoints, &pos, &home);
    if (waypointCount > 0) {
        s_rthWaypointCount = waypointCount;
        s_rthWaypointIndex = 0;
        geozone.avoidInRTHInProgress = true;
        return 1;
    }
    return waypointCount;
}

static int32_t homeAltitudeCm(void)
{
    int32_t altMm;
    int32_t lat;
    int32_t lon;

    if (!positionGetOriginAlt(&altMm) || !positionGetOrigin(&lat, &lon)) {
        return 0;
    }
    return altMm / 100;
}

bool geozoneInit(void)
{
    uint16_t expectedVertices = 0;
    uint16_t configuredVertices = 0;
    uint16_t vertexBase[MAX_GEOZONES_IN_CONFIG];
    uint16_t nextVertex = 0;
    int32_t homeAltCm;
    int32_t originLat;
    int32_t originLon;
    uint8_t oldActiveCount;

    geozoneRuntimeReset();
    if (!feature(FEATURE_GEOZONE)) {
        s_initialised = true;
        return false;
    }
    if (!positionGetOrigin(&originLat, &originLon)) {
        s_initialised = true;
        return false;
    }
    homeAltCm = homeAltitudeCm();

    for (uint8_t i = 0; i < MAX_GEOZONES_IN_CONFIG; i++) {
        const geoZoneConfig_t *config = geoZonesConfigAt(i);

        vertexBase[i] = nextVertex;
        expectedVertices += config->vertexCount;
        nextVertex += config->vertexCount;
        if (config->vertexCount == 0) {
            continue;
        }
        if (nextVertex > GEOZONE_MAX_VERTICES) {
            s_initialised = true;
            return false;
        }

        geoZoneRuntimeConfig_t *runtime = &s_activeGeoZones[s_activeGeoZonesCount];
        runtime->config = *config;
        if (runtime->config.maxAltitude == 0) {
            runtime->config.maxAltitude = INT32_MAX;
        }
        if (runtime->config.isSealevelRef) {
            if (runtime->config.maxAltitude != 0) {
                runtime->config.maxAltitude = satSub32(
                    runtime->config.maxAltitude, homeAltCm);
            }
            if (runtime->config.minAltitude != 0) {
                runtime->config.minAltitude = satSub32(
                    runtime->config.minAltitude, homeAltCm);
            }
        }
        runtime->isInfZone =
            runtime->config.maxAltitude == INT32_MAX &&
            runtime->config.minAltitude == 0;
        if (!STATE(AIRPLANE) &&
            runtime->config.fenceAction == GEOFENCE_ACTION_AVOID) {
            runtime->config.fenceAction = GEOFENCE_ACTION_POS_HOLD;
        }
        runtime->enable = true;
        runtime->radius = 0;
        runtime->verticesLocal = &s_verticesLocal[vertexBase[i]];
        s_configToRuntime[i] = (int8_t)s_activeGeoZonesCount;
        s_activeGeoZonesCount++;
    }

    for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
        const vertexConfig_t *vertex = geoZoneVerticesAt(i);
        geoZoneRuntimeConfig_t *zone;
        int8_t runtimeIdx;
        int32_t northCm;
        int32_t eastCm;
        uint16_t target;

        if (vertex->zoneId < 0 ||
            vertex->zoneId >= MAX_GEOZONES_IN_CONFIG ||
            vertex->idx >= MAX_VERTICES_IN_CONFIG) {
            continue;
        }
        configuredVertices++;
        runtimeIdx = s_configToRuntime[vertex->zoneId];
        if (runtimeIdx < 0) {
            continue;
        }
        zone = &s_activeGeoZones[runtimeIdx];

        if (geoZonesConfigAt(vertex->zoneId)->shape ==
                GEOZONE_SHAPE_CIRCULAR &&
            vertex->idx == 1) {
            zone->radius = (uint32_t)vertex->lat;
            zone->config.vertexCount = 1;
            continue;
        }
        if (!positionProjectE7(vertex->lat, vertex->lon, &northCm, &eastCm)) {
            continue;
        }

        target = vertexBase[vertex->zoneId] + vertex->idx;
        if (target >= GEOZONE_MAX_VERTICES) {
            continue;
        }
        s_verticesLocal[target].x = eastCm;
        s_verticesLocal[target].y = northCm;
    }

    if (geoZoneConfig.nearestSafeHomeAsInclusivZone &&
        safehomeStateGet != NULL) {
        const safehomeState_t *safehome = safehomeStateGet();

        if (safehome != NULL && safehome->index >= 0) {
            geoZoneRuntimeConfig_t *runtime =
                &s_activeGeoZones[s_activeGeoZonesCount];
            int32_t maxDistance = 20000;

            (void)paramGet("safehome_max_distance", &maxDistance);
            runtime->config.shape = GEOZONE_SHAPE_CIRCULAR;
            runtime->config.type = GEOZONE_TYPE_INCLUSIVE;
            runtime->config.fenceAction = geoZoneConfig.safeHomeFenceAction;
            runtime->config.minAltitude = 0;
            runtime->config.maxAltitude = INT32_MAX;
            runtime->config.isSealevelRef = false;
            runtime->config.vertexCount = 1;
            runtime->isInfZone = true;
            runtime->enable = true;
            runtime->radius = (uint32_t)maxDistance;
            s_safeHomeVertex.x = safehome->eastCm;
            s_safeHomeVertex.y = safehome->northCm;
            runtime->verticesLocal = &s_safeHomeVertex;
            s_activeGeoZonesCount++;
            expectedVertices++;
            configuredVertices++;
        }
    }

    updateCurrentZones();
    oldActiveCount = s_activeGeoZonesCount;
    {
        uint8_t newActiveZoneCount = s_activeGeoZonesCount;
        geoPoint3_t pos;
        geoPoint2_t flatPos;
        bool havePos = currentPosition(&pos);

        if (havePos) {
            flatPos.x = pos.x;
            flatPos.y = pos.y;
        }

        for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
            geoZoneRuntimeConfig_t *zone = &s_activeGeoZones[i];

            if (!geozone.insideFz && havePos &&
                zone->config.type == GEOZONE_TYPE_INCLUSIVE &&
                !isInGeozone(zone, &pos, false)) {
                int64_t minDistance = INT32_MAX;

                for (uint8_t j = 0; j < zone->config.vertexCount; j++) {
                    int64_t dist =
                        geoDist2(&flatPos, &zone->verticesLocal[j]);

                    if (zone->config.shape == GEOZONE_SHAPE_CIRCULAR) {
                        minDistance = dist - (int64_t)zone->radius;
                        break;
                    }
                    if (dist < minDistance) {
                        minDistance = dist;
                    }
                }
                if (minDistance > GEOZONE_INCLUSE_IGNORE_DISTANCE) {
                    zone->enable = false;
                    newActiveZoneCount--;
                }
            }
        }

        sortZonesByEnable(oldActiveCount);
        s_activeGeoZonesCount = newActiveZoneCount;
    }

    if (s_activeGeoZonesCount == 0 ||
        expectedVertices != configuredVertices) {
        s_geozoneIsEnabled = false;
        s_initialised = true;
        return false;
    }
    s_geozoneIsEnabled = true;
    s_initialised = true;

    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        if (s_activeGeoZones[i].config.type == GEOZONE_TYPE_INCLUSIVE) {
            s_isAtLeastOneInclusiveZoneActive = true;
            break;
        }
    }
    return true;
}

void geozoneRuntimeReset(void)
{
    memset(&geozone, 0, sizeof(geozone));
    memset(s_activeGeoZones, 0, sizeof(s_activeGeoZones));
    memset(s_verticesLocal, 0, sizeof(s_verticesLocal));
    memset(s_configToRuntime, -1, sizeof(s_configToRuntime));
    s_activeGeoZonesCount = 0;
    s_currentZoneCount = 0;
    s_nearestHorZone = NULL;
    s_nearestInclusiveZone = NULL;
    s_aboveOrUnderZone = false;
    s_isAtLeastOneInclusiveZoneActive = false;
    s_geozoneIsEnabled = false;
    s_initialised = false;
    s_lockRTZ = false;
    s_actionState = GEOZONE_ACTION_STATE_NONE;
    s_actionStartMs = 0U;
    s_avoidCourse = 0;
    memset(&s_avoidingPoint, 0, sizeof(s_avoidingPoint));
    memset(s_rthWaypoints, 0, sizeof(s_rthWaypoints));
    s_rthWaypointIndex = 0U;
    s_rthWaypointCount = 0;
    s_noZoneRTH = false;
    s_rthOverrideStartMs = 0U;
    s_rthHomeSwitchLastState = false;
}

void geozoneSetRuntimeFlags(const geozoneRuntimeFlags_t *flags)
{
    if (flags == NULL) {
        memset(&s_flags, 0, sizeof(s_flags));
    } else {
        s_flags = *flags;
    }
}

uint32_t geozoneGetDetectionDistance(void)
{
    int32_t value = 15000;

    if (STATE(AIRPLANE)) {
        value = 7500;
        (void)paramGet("nav_fw_loiter_radius", &value);
        return (uint32_t)(((int64_t)value * 3) / 2);
    }
    (void)paramGet("geozone_mr_stop_distance", &value);
    return value > 0 ? (uint32_t)value : 0;
}

void geozoneUpdate(uint32_t nowMs)
{
    geoPoint3_t pos;
    geoZoneRuntimeConfig_t *intersectZone = NULL;
    geoPoint3_t intersection;
    geoPoint3_t prevPoint;
    int32_t distanceToZone = 0;
    uint32_t detectionDistance;
    int32_t safeAlt = geoZoneConfig.safeAltitudeDistance;
    int32_t fenceDistance = (int32_t)geoZoneConfig.fenceDetectionDistance;
    navSendToState_t *target = sendToTarget();
    bool rthActive;

    geozone.messageState = GEOZONE_MESSAGE_STATE_NONE;
    if (!s_initialised && s_flags.positionHealthy) {
        geozoneInit();
        s_initialised = true;
    }
    if (!s_flags.armed || !s_initialised || s_activeGeoZonesCount == 0) {
        s_noZoneRTH = false;
        return;
    }

    /* Zone RTH override: toggle the RTH switch briefly (navigation_geozone.c:1757-1770). */
    if (geozone.avoidInRTHInProgress) {
        bool rthSwitch = IS_RC_MODE_ACTIVE(BOXNAVRTH);

        if (s_rthHomeSwitchLastState != rthSwitch) {
            if ((uint32_t)(nowMs - s_rthOverrideStartMs) <
                GEOZONE_RTH_OVERRIDE_TIMEOUT_MS) {
                geozoneResetRTH();
                s_noZoneRTH = true;
            }
            s_rthOverrideStartMs = nowMs;
        }
        s_rthHomeSwitchLastState = rthSwitch;
    }

    updateCurrentZones();
    updateZoneInfos();

    if (STATE(AIRPLANE) && (s_flags.launchActive ||
                            (fcLaunchIsActive != NULL &&
                             fcLaunchIsActive()))) {
        return;
    }

    if (isNonGeozoneModeFromBoxInput()) {
        if (s_actionState != GEOZONE_ACTION_STATE_NONE) {
            endFenceAction();
        }
        s_lockRTZ = false;
        return;
    }

    switch (s_actionState) {
    case GEOZONE_ACTION_STATE_AVOIDING:
        if (distanceToLocalPointCm(&s_avoidingPoint) >
            (int32_t)geozoneGetDetectionDistance()) {
            if (target != NULL) {
                target->lockSticks = false;
            }
        }
        geozone.messageState = GEOZONE_MESSAGE_STATE_AVOIDING_FB;
        if (GEOZONE_IS_IN_TOLERANCE_RANGE(s_avoidCourse,
                                          currentGroundCourseCdeg(), 500) ||
            (uint32_t)(nowMs - s_actionStartMs) >
                GEOZONE_AVOID_TIMEOUT_MS ||
            !sendToIsActive()) {
            endFenceAction();
        }
        return;
    case GEOZONE_ACTION_STATE_AVOIDING_ALTITUDE:
        geozone.messageState =
            GEOZONE_MESSAGE_STATE_AVOIDING_ALTITUDE_BREACH;
        if (!currentPosition(&pos) || target == NULL ||
            GEOZONE_IS_IN_TOLERANCE_RANGE(pos.z, target->altCm,
                                          target->altitudeTargetRangeCm) ||
            !sendToIsActive() ||
            (uint32_t)(nowMs - s_actionStartMs) >
                GEOZONE_AVOID_TIMEOUT_MS) {
            endFenceAction();
        }
        return;
    case GEOZONE_ACTION_STATE_RETURN_TO_FZ:
        geozone.messageState = GEOZONE_MESSAGE_STATE_RETURN_TO_ZONE;
        if ((geozone.insideFz &&
             localAbsI32(geozone.distanceVertToNearestZone) > safeAlt) ||
            !sendToIsActive()) {
            s_lockRTZ = true;
            endFenceAction();
        }
        return;
    case GEOZONE_ACTION_STATE_FLYOUT_NFZ:
        geozone.messageState = GEOZONE_MESSAGE_STATE_FLYOUT_NFZ;
        if (!geozone.insideNfz || !sendToIsActive()) {
            endFenceAction();
        }
        return;
    case GEOZONE_ACTION_STATE_AVOIDING_UPWARD:
        geozone.messageState = GEOZONE_MESSAGE_STATE_AVOIDING_FB;
        if (!currentPosition(&pos) || target == NULL ||
            GEOZONE_IS_IN_TOLERANCE_RANGE(pos.z, target->altCm,
                                          target->altitudeTargetRangeCm) ||
            !sendToIsActive() ||
            (uint32_t)(nowMs - s_actionStartMs) >
                GEOZONE_AVOID_TIMEOUT_MS) {
            endFenceAction();
        }
        return;
    case GEOZONE_ACTION_STATE_RTH:
    case GEOZONE_ACTION_STATE_POSHOLD:
        geozone.messageState = GEOZONE_MESSAGE_STATE_POS_HOLD;
        if (geozone.sticksLocked &&
            (uint32_t)(nowMs - s_actionStartMs) >
                GEOZONE_STICK_LOCK_MIN_TIME_MS) {
            geozone.sticksLocked = false;
        }
        if (!geozone.sticksLocked && sticksDeflectedFromChannelValue()) {
            endFenceAction();
        }
        return;
    default:
        break;
    }

    rthActive = s_flags.rthActive ||
                (navAutolandGetStage != NULL &&
                 navAutolandGetStage() != FW_AUTOLAND_STAGE_NONE);

    if ((IS_RC_MODE_ACTIVE(BOXHORIZON) || IS_RC_MODE_ACTIVE(BOXANGLE)) &&
        s_actionState == GEOZONE_ACTION_STATE_NONE &&
        geozone.nearestHorZoneHasAction &&
        localAbsI32(geozone.distanceVertToNearestZone) > 0 &&
        localAbsI32(geozone.distanceVertToNearestZone) < safeAlt) {
        int32_t targetAltitude = 0;
        int32_t extraSafetyAlt = safeAlt / 4;
        geoPoint3_t farTarget;

        if (s_nearestHorZone->config.type == GEOZONE_TYPE_INCLUSIVE &&
            geozone.insideFz) {
            targetAltitude =
                geozone.distanceVertToNearestZone > 0
                    ? satSub32(geozone.currentzoneMaxAltitude,
                               extraSafetyAlt)
                    : satAdd32(geozone.currentzoneMinAltitude,
                               extraSafetyAlt);
        } else if (s_nearestHorZone->config.type ==
                       GEOZONE_TYPE_EXCLUSIVE &&
                   !geozone.insideNfz) {
            targetAltitude =
                geozone.distanceVertToNearestZone > 0
                    ? satSub32(geozone.currentzoneMinAltitude,
                               extraSafetyAlt)
                    : satAdd32(geozone.currentzoneMaxAltitude,
                               extraSafetyAlt);
        }
        if (target == NULL) {
            return;
        }
        farAwayTarget(&farTarget, currentGroundCourseCdeg(), 100000);
        target->northCm = farTarget.y;
        target->eastCm = farTarget.x;
        target->altCm = targetAltitude;
        target->altitudeTargetRangeCm = 200;
        target->targetRangeCm = GEOZONE_POS_DETECTION_DISTANCE;
        target->lockSticks = true;
        target->lockStickTimeMs = GEOZONE_STICK_LOCK_MIN_TIME_MS;
        s_actionState = GEOZONE_ACTION_STATE_AVOIDING_ALTITUDE;
        s_actionStartMs = nowMs;
        activateSendTo();
        return;
    }

    if (rthActive) {
        return;
    }
    if (geozone.avoidInRTHInProgress) {
        geozoneResetRTH();
    }

    if (s_lockRTZ && (geozone.insideFz || geozone.insideNfz)) {
        s_lockRTZ = false;
    }

    if (geozone.insideNfz ||
        (!geozone.insideFz && s_isAtLeastOneInclusiveZoneActive)) {
        if (s_isAtLeastOneInclusiveZoneActive && !geozone.insideFz) {
            geozone.messageState = GEOZONE_MESSAGE_STATE_OUTSIDE_FZ;
        }
        if (geozone.insideNfz) {
            geozone.messageState = GEOZONE_MESSAGE_STATE_NFZ;
        }

        if (!isNonGeozoneModeFromBoxInput() && target != NULL) {
            bool flyOutNfz = false;
            geoZoneRuntimeConfig_t *targetZone = s_nearestInclusiveZone;

            for (uint8_t i = 0; i < s_currentZoneCount; i++) {
                if (s_currentZones[i]->config.type ==
                        GEOZONE_TYPE_EXCLUSIVE &&
                    s_currentZones[i]->config.fenceAction !=
                        GEOFENCE_ACTION_NONE) {
                    flyOutNfz = true;
                    targetZone = s_currentZones[i];
                    break;
                }
            }

            if (targetZone != NULL && !s_lockRTZ &&
                (flyOutNfz ||
                 (!geozone.insideFz &&
                  targetZone->config.fenceAction != GEOFENCE_ACTION_NONE)) &&
                currentPosition(&pos)) {
                int32_t targetAltitude;
                geoPoint3_t targetPos;

                if (pos.z >=
                    satSub32(targetZone->config.maxAltitude, safeAlt)) {
                    targetAltitude = satSub32(
                        targetZone->config.maxAltitude,
                        satFromI64(((int64_t)safeAlt * 3) / 2));
                } else if (pos.z <=
                           satAdd32(targetZone->config.minAltitude,
                                    safeAlt)) {
                    targetAltitude = satAdd32(
                        targetZone->config.minAltitude,
                        satFromI64(((int64_t)safeAlt * 3) / 2));
                } else {
                    targetAltitude = pos.z;
                }

                if (s_aboveOrUnderZone) {
                    int32_t vertDistance =
                        localAbsI32(geozone.distanceVertToNearestZone);

                    if (vertDistance < 2000) {
                        int32_t extra =
                            satFromI64(((int64_t)safeAlt * 3) / 2);

                        farAwayTarget(&targetPos, currentGroundCourseCdeg(),
                                      100000);
                        targetAltitude =
                            geozone.distanceVertToNearestZone > 0
                                ? satAdd32(satAdd32(pos.z, vertDistance),
                                           extra)
                                : satSub32(satSub32(pos.z, vertDistance),
                                           extra);
                    } else {
                        targetPos = pos;
                    }
                } else {
                    farAwayTarget(&targetPos,
                                  geozone.directionToNearestZone,
                                  satAdd32(geozone.distanceHorToNearestZone,
                                           fenceDistance / 2));
                }

                target->northCm = targetPos.y;
                target->eastCm = targetPos.x;
                target->altCm = targetAltitude;
                target->altitudeTargetRangeCm = 200;
                target->targetRangeCm = GEOZONE_POS_DETECTION_DISTANCE;
                target->lockSticks = true;
                target->lockStickTimeMs = GEOZONE_STICK_LOCK_MIN_TIME_MS;
                s_actionState = flyOutNfz
                                    ? GEOZONE_ACTION_STATE_FLYOUT_NFZ
                                    : GEOZONE_ACTION_STATE_RETURN_TO_FZ;
                activateSendTo();
            }
        }
    }

    if (!currentPosition(&pos)) {
        return;
    }
    detectionDistance = geozoneGetDetectionDistance();
    calcPreviewPoint(&prevPoint);
    if (findNearestIntersectionZone(&intersectZone, &intersection,
                                    &distanceToZone,
                                    (int32_t)detectionDistance, &pos,
                                    &prevPoint)) {
        if (geozone.insideFz) {
            if (!isPointInAnyOtherZone(intersectZone,
                                       GEOZONE_TYPE_INCLUSIVE,
                                       &intersection)) {
                geozone.distanceToZoneBorder3d = (uint32_t)distanceToZone;
                geozone.messageState = GEOZONE_MESSAGE_STATE_LEAVING_FZ;
                performeFenceAction(intersectZone, &intersection, nowMs);
            }
        }

        if (!geozone.insideNfz &&
            intersectZone->config.type == GEOZONE_TYPE_EXCLUSIVE &&
            (intersectZone->config.minAltitude != 0 ||
             intersection.z > 0)) {
            int32_t minAltitude = intersectZone->config.minAltitude;
            int32_t maxAltitude = intersectZone->config.maxAltitude;

            geozone.distanceToZoneBorder3d = (uint32_t)distanceToZone;
            if (intersectZone->isInfZone ||
                (minAltitude == 0 && maxAltitude == INT32_MAX)) {
                geozone.zoneInfo = INT32_MAX;
            } else if (maxAltitude == INT32_MAX) {
                geozone.zoneInfo = satSub32(minAltitude, pos.z);
            } else if (minAltitude == 0) {
                geozone.zoneInfo = satSub32(maxAltitude, pos.z);
            } else {
                int32_t distToMax = satSub32(maxAltitude, pos.z);
                int32_t distToMin = satSub32(minAltitude, pos.z);
                int32_t absMin = localAbsI32(distToMin);
                int32_t absMax = localAbsI32(distToMax);

                geozone.zoneInfo =
                    absMin < absMax ? distToMin : distToMax;
            }
            geozone.messageState = GEOZONE_MESSAGE_STATE_ENTERING_NFZ;
            performeFenceAction(intersectZone, &intersection, nowMs);
        }
    }
}

bool geozoneIsActive(void)
{
    return s_activeGeoZonesCount > 0;
}

bool geozoneIsEnabled(void)
{
    return s_geozoneIsEnabled;
}

static void homePosition(geoPoint3_t *home)
{
    home->x = 0;
    home->y = 0;
    home->z = 0;
    if (safehomeAppliedHomeE7 != NULL) {
        int32_t latE7;
        int32_t lonE7;

        if (safehomeAppliedHomeE7(&latE7, &lonE7)) {
            int32_t northCm;
            int32_t eastCm;

            if (positionProjectE7(latE7, lonE7, &northCm, &eastCm)) {
                home->x = eastCm;
                home->y = northCm;
            }
        }
    }
}

void geozoneUpdateMaxHomeAltitude(void)
{
    int32_t altitude = INT32_MIN;
    geoZoneRuntimeConfig_t *zones[GEOZONE_MAX_ZONES];
    geoPoint3_t home;
    uint8_t zoneCount;

    homePosition(&home);
    zoneCount = getZonesForPos(zones, &home, false);
    for (uint8_t i = 0; i < zoneCount; i++) {
        if (zones[i]->config.type == GEOZONE_TYPE_INCLUSIVE) {
            altitude = zones[i]->config.maxAltitude > altitude
                           ? zones[i]->config.maxAltitude
                           : altitude;
        }
    }

    if (altitude > INT32_MIN) {
        geozone.maxHomeAltitude =
            satSub32(altitude, geoZoneConfig.safeAltitudeDistance);
        geozone.homeHasMaxAltitue = true;
    } else {
        geozone.homeHasMaxAltitue = false;
    }
}

bool geozoneIsBlockingArming(void)
{
    geoPoint3_t pos;

    if (!feature(FEATURE_GEOZONE) || !s_initialised || !s_geozoneIsEnabled ||
        s_activeGeoZonesCount == 0) {
        return false;
    }
    if (!currentPosition(&pos)) {
        return false;
    }

    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        if (s_activeGeoZones[i].config.type == GEOZONE_TYPE_EXCLUSIVE &&
            isInGeozone(&s_activeGeoZones[i], &pos, false)) {
            return true;
        }
    }
    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        if (s_activeGeoZones[i].config.type == GEOZONE_TYPE_INCLUSIVE &&
            isInGeozone(&s_activeGeoZones[i], &pos, false)) {
            return false;
        }
    }
    for (uint8_t i = 0; i < s_activeGeoZonesCount; i++) {
        if (s_activeGeoZones[i].config.type == GEOZONE_TYPE_INCLUSIVE) {
            return true;
        }
    }
    return false;
}
