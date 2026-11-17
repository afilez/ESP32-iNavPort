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
 * G4/G5 split: this translation unit performs no fence action.  The eight
 * action entry points are no-op stubs marked G5-owned; G5 replaces them and
 * adds NAV_STATE_SEND_TO, the action state machine, pos-hold and RTH
 * avoidance.  Consequently the action-state message transitions (AVOIDING_FB,
 * RETURN_TO_ZONE, FLYOUT_NFZ, AVOIDING_ALTITUDE_BREACH, POS_HOLD) are G5's;
 * G4 produces NONE, LEAVING_FZ, ENTERING_NFZ, OUTSIDE_FZ and NFZ.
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

    if (hasIntersection && geoIsPointOnLine3(start, end, intersection)) {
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
 * G5-owned fence actions.  G4 only needs the call sites to link; G5 replaces
 * these bodies with the NAV_STATE_SEND_TO / pos-hold / RTH implementations.
 */
__attribute__((unused)) static void performeFenceAction(
    geoZoneRuntimeConfig_t *zone, geoPoint3_t *intersection)
{
    (void)zone;
    (void)intersection;
}

__attribute__((unused)) static void endFenceAction(void)
{
}

__attribute__((unused)) static void activateSendTo(void)
{
}

__attribute__((unused)) static void abortSendTo(void)
{
}

__attribute__((unused)) static void activateForcedPosHold(void)
{
}

__attribute__((unused)) static void abortForcedPosHold(void)
{
}

__attribute__((unused)) static void activateForcedRTH(void)
{
}

__attribute__((unused)) static void abortForcedRTH(void)
{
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

    (void)nowMs;
    geozone.messageState = GEOZONE_MESSAGE_STATE_NONE;
    if (!s_initialised && s_flags.positionHealthy) {
        geozoneInit();
        s_initialised = true;
    }
    if (!s_flags.armed || !s_initialised || s_activeGeoZonesCount == 0) {
        return;
    }

    updateCurrentZones();
    updateZoneInfos();

    if (STATE(AIRPLANE) && s_flags.launchActive) {
        return;
    }

    if (isNonGeozoneModeFromBoxInput()) {
        s_lockRTZ = false;
        return;
    }

    if (s_flags.rthActive) {
        return;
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
                performeFenceAction(intersectZone, &intersection);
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
                int32_t absMin = distToMin < 0 ? -distToMin : distToMin;
                int32_t absMax = distToMax < 0 ? -distToMax : distToMax;

                geozone.zoneInfo =
                    absMin < absMax ? distToMin : distToMax;
            }
            geozone.messageState = GEOZONE_MESSAGE_STATE_ENTERING_NFZ;
            performeFenceAction(intersectZone, &intersection);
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
