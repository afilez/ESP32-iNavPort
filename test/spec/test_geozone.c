/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone zone-set, detection and fence-action tests.
 *
 * The host target links geozone.c and geozone_math.c but not position.c or
 * nav.c, so this file provides the small position interface the runtime reads
 * and doubles for the nav.c fence-action entry points the action state machine
 * calls.  The doubles record the calls and expose the send-to target so the
 * action half can be asserted without linking nav.c (the internal SEND_TO
 * phase itself is covered by the SIL geozone_send_to scenario).
 * The projection is a deterministic 1 E7 unit = 1 cm fixture around a fixed
 * origin: the runtime tests exercise the zone algorithm, not the geodesy
 * (positionProjectE7() has its own tests).
 */
#include "unity.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "nav/geozone.h"
#include "nav/geozone_math.h"
#include "nav/nav.h"
#include "nav/position.h"
#include "rc/rc_channels.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "mocks/geozone_float_ref.h"

static position_t s_position;
static rcChannels_t s_rc;
static const int32_t s_originLat = 480000000;
static const int32_t s_originLon = 110000000;

/* nav.c fence-action doubles. */
static navSendToState_t s_sendToTarget;
static bool s_sendToActive;
static bool s_posHoldActive;
static bool s_forcedRthActive;
static int s_sendToActivations;
static int s_sendToAborts;
static int s_posHoldActivations;
static int s_posHoldAborts;
static int s_forcedRthActivations;
static int s_forcedRthAborts;
static int s_holdAltitudeCalls;

navSendToState_t *navSendToTarget(void)
{
    return &s_sendToTarget;
}

void navSendToActivate(void)
{
    s_sendToActive = true;
    s_sendToActivations++;
}

void navSendToAbort(void)
{
    s_sendToActive = false;
    s_sendToAborts++;
}

bool navSendToIsActive(void)
{
    return s_sendToActive;
}

void navForcedPosHoldActivate(void)
{
    s_posHoldActive = true;
    s_posHoldActivations++;
}

void navForcedPosHoldAbort(void)
{
    s_posHoldActive = false;
    s_posHoldAborts++;
}

bool navForcedPosHoldActive(void)
{
    return s_posHoldActive;
}

void navActivateForcedRth(void)
{
    s_forcedRthActive = true;
    s_forcedRthActivations++;
}

void navAbortForcedRth(void)
{
    s_forcedRthActive = false;
    s_forcedRthAborts++;
}

void navHoldCurrentAltitude(void)
{
    s_holdAltitudeCalls++;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    return channel < RC_CHANNEL_COUNT ? s_rc.us[channel] : 1500U;
}

bool fcLaunchIsActive(void)
{
    return false;
}

fwAutolandStage_t navAutolandGetStage(void)
{
    return FW_AUTOLAND_STAGE_NONE;
}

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

static void setSticksNeutral(void)
{
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        s_rc.us[i] = 1500U;
    }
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
    s_rc.count = 8;
    setSticksNeutral();
    s_rc.us[4] = horizon ? 1300 : 1000;
    s_rc.valid = true;
    rcModesUpdateActivated(&s_rc);
}

static void setRthBox(bool active)
{
    modeActivationConditions[1].modeId = BOXNAVRTH;
    modeActivationConditions[1].auxChannelIndex = 1;
    modeActivationConditions[1].range.startStep = 32;
    modeActivationConditions[1].range.endStep = 48;
    s_rc.us[5] = active ? 2000U : 1000U;
    rcModesUpdateActivated(&s_rc);
}

/* The geozone reads the AIRPLANE state flag; mixer.c derives it from the
 * mixer profile in the firmware, so the host fixture sets it directly. */
static void setAirplanePlatform(void)
{
    ENABLE_STATE(AIRPLANE);
}

static void resetActionCounters(void)
{
    DISABLE_STATE(AIRPLANE);
    memset(&s_sendToTarget, 0, sizeof(s_sendToTarget));
    s_sendToActive = false;
    s_posHoldActive = false;
    s_forcedRthActive = false;
    s_sendToActivations = 0;
    s_sendToAborts = 0;
    s_posHoldActivations = 0;
    s_posHoldAborts = 0;
    s_forcedRthActivations = 0;
    s_forcedRthAborts = 0;
    s_holdAltitudeCalls = 0;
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

static void updateAt(uint32_t nowMs)
{
    const geozoneRuntimeFlags_t flags = {
        .armed = true,
        .positionHealthy = true,
        .launchActive = false,
        .rthActive = false,
    };

    geozoneSetRuntimeFlags(&flags);
    geozoneUpdate(nowMs);
}

static void updateDetection(void)
{
    updateAt(0U);
}

static void updateRthAt(uint32_t nowMs)
{
    const geozoneRuntimeFlags_t flags = {
        .armed = true,
        .positionHealthy = true,
        .launchActive = false,
        .rthActive = true,
    };

    geozoneSetRuntimeFlags(&flags);
    geozoneUpdate(nowMs);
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
    resetActionCounters();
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


static int32_t wrappedCdegDifference(int32_t a, int32_t b)
{
    int32_t difference = (a - b) % 36000;

    if (difference < -18000) {
        difference += 36000;
    } else if (difference > 18000) {
        difference -= 36000;
    }
    return difference < 0 ? -difference : difference;
}

/* Cents-degree bearing from a local point, double oracle only. */
static int32_t bearingCdegFrom(double north, double east, int32_t northCm,
                               int32_t eastCm)
{
    double deltaNorth = (double)northCm - north;
    double deltaEast = (double)eastCm - east;
    double angle = atan2(deltaEast, deltaNorth) * 180.0 / 3.141592653589793;

    if (angle < 0.0) {
        angle += 360.0;
    }
    return (int32_t)(angle * 100.0 + 0.5);
}

static void test_avoid_action_activates_send_to_and_times_out(void)
{
    setAirplanePlatform();
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_AVOID);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(4000, 0, 100000, 0, 0);
    updateDetection();

    TEST_ASSERT_EQUAL_INT(1, s_sendToActivations);
    TEST_ASSERT_TRUE(s_sendToActive);
    TEST_ASSERT_TRUE(s_sendToTarget.lockSticks);
    TEST_ASSERT_EQUAL_UINT32(30000U, s_sendToTarget.lockStickTimeMs);
    TEST_ASSERT_EQUAL_INT32(7500, s_sendToTarget.targetRangeCm);
    TEST_ASSERT_EQUAL_INT32(
        geoZoneConfig.safeAltitudeDistance / 2,
        s_sendToTarget.altitudeTargetRangeCm);
    TEST_ASSERT_EQUAL_INT(GEOZONE_MESSAGE_STATE_LEAVING_FZ,
                          geozone.messageState);

    updateAt(10U);
    TEST_ASSERT_EQUAL_INT(GEOZONE_MESSAGE_STATE_AVOIDING_FB,
                          geozone.messageState);
    TEST_ASSERT_EQUAL_INT(0, s_sendToAborts);

    updateAt(30001U);
    TEST_ASSERT_EQUAL_INT(GEOZONE_MESSAGE_STATE_AVOIDING_FB,
                          geozone.messageState);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(1, s_sendToAborts);
    TEST_ASSERT_FALSE(s_sendToTarget.lockSticks);
}

static void test_avoid_target_matches_oracle_polygon(void)
{
    geoPoint3_t pos = {.x = 0, .y = 4000, .z = 1000};
    geoPoint2_t pos2 = {.x = 0, .y = 4000};
    geoPoint2_t prev2;
    geoPoint2_t p1 = {.x = 5000, .y = 5000};
    geoPoint2_t p2 = {.x = -5000, .y = 5000};
    geozoneRefVec2_t intersection;
    geoPoint2_t oracleIntersection;
    double expectedCourse;
    double expectedDistance;
    int32_t distance;
    int32_t bearing;
    int32_t expectedBearing;

    setAirplanePlatform();
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_AVOID);
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(4000, 0, 100000, 0, 0);
    updateDetection();
    TEST_ASSERT_EQUAL_INT(1, s_sendToActivations);

    prev2.x = 0;
    prev2.y = 4000 + (int32_t)geoZoneConfig.fenceDetectionDistance;
    TEST_ASSERT_TRUE(geozoneRefLineLineIntersection(
        &intersection, &p1, &p2, &pos2, &prev2, true));
    TEST_ASSERT_DOUBLE_WITHIN(1.0, 0.0, intersection.x);
    TEST_ASSERT_DOUBLE_WITHIN(1.0, 5000.0, intersection.y);

    oracleIntersection.x = (int32_t)intersection.x;
    oracleIntersection.y = (int32_t)intersection.y;
    expectedCourse = geozoneRefBounceCoursePolygon(0, &pos2, &oracleIntersection,
                                                   &p1, &p2);
    expectedDistance = 2.0 * (double)geoZoneConfig.fenceDetectionDistance;
    distance = (int32_t)sqrt(((double)s_sendToTarget.eastCm *
                              (double)s_sendToTarget.eastCm) +
                             ((double)s_sendToTarget.northCm - 4000.0) *
                                 ((double)s_sendToTarget.northCm - 4000.0));
    bearing = bearingCdegFrom(4000.0, 0.0, s_sendToTarget.northCm,
                              s_sendToTarget.eastCm);
    expectedBearing = (int32_t)(expectedCourse + 0.5) % 36000;

    TEST_ASSERT_INT32_WITHIN(2, (int32_t)expectedDistance, distance);
    TEST_ASSERT_LESS_OR_EQUAL_INT32(10,
                                    wrappedCdegDifference(bearing,
                                                          expectedBearing));
}

static void test_avoid_target_matches_oracle_circle(void)
{
    geoPoint2_t pos2 = {.x = 0, .y = 4000};
    geoPoint2_t intersection = {.x = 0, .y = 5000};
    geoPoint2_t center = {.x = 0, .y = 0};
    double expectedCourse;
    int32_t distance;
    int32_t bearing;
    int32_t expectedBearing;

    setAirplanePlatform();
    setCircle(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_AVOID, 0, 0,
              5000);
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(4000, 0, 100000, 0, 0);
    updateDetection();
    TEST_ASSERT_EQUAL_INT(1, s_sendToActivations);

    expectedCourse =
        geozoneRefBounceCourseCircle(0, &pos2, &intersection, &center);
    distance = (int32_t)sqrt(((double)s_sendToTarget.eastCm *
                              (double)s_sendToTarget.eastCm) +
                             ((double)s_sendToTarget.northCm - 4000.0) *
                                 ((double)s_sendToTarget.northCm - 4000.0));
    bearing = bearingCdegFrom(4000.0, 0.0, s_sendToTarget.northCm,
                              s_sendToTarget.eastCm);
    expectedBearing = (int32_t)(expectedCourse + 0.5) % 36000;

    TEST_ASSERT_INT32_WITHIN(2,
                             2 * (int32_t)geoZoneConfig.fenceDetectionDistance,
                             distance);
    TEST_ASSERT_LESS_OR_EQUAL_INT32(10,
                                    wrappedCdegDifference(bearing,
                                                          expectedBearing));
}

static void test_pos_hold_locks_sticks_until_timeout_then_stick_abort(void)
{
    setAirplanePlatform();
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_POS_HOLD);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(4000, 0, 100000, 0, 0);
    updateDetection();

    TEST_ASSERT_EQUAL_INT(1, s_posHoldActivations);
    TEST_ASSERT_TRUE(s_posHoldActive);
    TEST_ASSERT_TRUE(geozone.sticksLocked);

    updateAt(1000U);
    TEST_ASSERT_TRUE(geozone.sticksLocked);
    TEST_ASSERT_EQUAL_INT(0, s_posHoldAborts);
    TEST_ASSERT_EQUAL_INT(0, s_holdAltitudeCalls);

    updateAt(2501U);
    TEST_ASSERT_FALSE(geozone.sticksLocked);
    TEST_ASSERT_EQUAL_INT(0, s_posHoldAborts);

    s_rc.us[0] = 1600U;
    rcModesUpdateActivated(&s_rc);
    updateAt(2510U);

    TEST_ASSERT_GREATER_OR_EQUAL_INT(1, s_posHoldAborts);
    TEST_ASSERT_FALSE(s_posHoldActive);
}

static void test_end_action_recaptures_altitude_in_althold(void)
{
    modeActivationConditions[2].modeId = BOXNAVALTHOLD;
    modeActivationConditions[2].auxChannelIndex = 2;
    modeActivationConditions[2].range.startStep = 32;
    modeActivationConditions[2].range.endStep = 48;
    s_rc.us[6] = 2000U;
    rcModesUpdateActivated(&s_rc);

    setAirplanePlatform();
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_POS_HOLD);
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(4000, 0, 100000, 0, 0);
    updateDetection();
    TEST_ASSERT_EQUAL_INT(1, s_posHoldActivations);

    updateAt(2600U);
    s_rc.us[0] = 1600U;
    rcModesUpdateActivated(&s_rc);
    updateAt(2610U);

    TEST_ASSERT_GREATER_OR_EQUAL_INT(1, s_posHoldAborts);
    TEST_ASSERT_EQUAL_INT(1, s_holdAltitudeCalls);
}

static void test_rth_action_activates_forced_rth(void)
{
    setSquare(0, GEOZONE_TYPE_INCLUSIVE, 0, 20000, GEOFENCE_ACTION_RTH);
    TEST_ASSERT_TRUE(geozoneInit());

    setPosition(4000, 0, 100000, 0, 0);
    updateDetection();

    TEST_ASSERT_EQUAL_INT(1, s_forcedRthActivations);
    TEST_ASSERT_TRUE(s_forcedRthActive);
    TEST_ASSERT_TRUE(geozone.sticksLocked);

    updateAt(10U);
    TEST_ASSERT_EQUAL_INT(GEOZONE_MESSAGE_STATE_POS_HOLD,
                          geozone.messageState);

    updateAt(2510U);
    TEST_ASSERT_FALSE(geozone.sticksLocked);
    TEST_ASSERT_EQUAL_INT(0, s_forcedRthAborts);

    s_rc.us[3] = 1400U;
    rcModesUpdateActivated(&s_rc);
    updateAt(2520U);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(1, s_forcedRthAborts);
}

/* Clockwise in the x-east / y-north frame: iNav's generateOffsetPolygon()
 * rotates the edge normal counter-clockwise, so a clockwise vertex order is
 * what makes the positive exclusive-zone offset enlarge the polygon. */
static const geoPoint2_t s_nfzVertices[4] = {
    {.x = -5000, .y = 5000},
    {.x = -5000, .y = 20000},
    {.x = 5000, .y = 20000},
    {.x = 5000, .y = 5000},
};

static void setNfzOnRthCourse(void)
{
    setPolygon(0, GEOZONE_TYPE_EXCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE,
               s_nfzVertices, 4);
}

static void test_rth_switch_short_press_cancels_avoidance_path(void)
{
    setNfzOnRthCourse();
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(30000, 0, 100000, 18000, 0);
    updateDetection();

    TEST_ASSERT_EQUAL_INT(1, geozoneCheckForNFZAtCourse(true));
    TEST_ASSERT_TRUE(geozoneRthAvoidInProgress());
    TEST_ASSERT_TRUE(geozoneGetCurrentRthAvoidWaypoint(NULL, NULL, NULL));

    setRthBox(true);
    updateRthAt(5000U);
    TEST_ASSERT_TRUE(geozoneRthAvoidInProgress());

    setRthBox(false);
    updateRthAt(5500U);
    TEST_ASSERT_FALSE(geozoneRthAvoidInProgress());
    TEST_ASSERT_EQUAL_INT(0, geozoneCheckForNFZAtCourse(true));
}

static void test_rth_avoid_path_polygon_order(void)
{
    geoPoint3_t waypoints[8];
    uint8_t count = 0;
    int32_t north;
    int32_t east;
    int32_t alt;

    setNfzOnRthCourse();
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(30000, 0, 100000, 18000, 0);
    updateDetection();
    TEST_ASSERT_EQUAL_INT(1, geozoneCheckForNFZAtCourse(true));

    while (count < 8U && geozoneGetCurrentRthAvoidWaypoint(&north, &east,
                                                           &alt)) {
        waypoints[count].y = north;
        waypoints[count].x = east;
        waypoints[count].z = alt;
        count++;
        if (geoZoneIsLastRthWaypoint()) {
            break;
        }
        geozoneAdvanceRthAvoidWaypoint();
    }

    TEST_ASSERT_EQUAL_UINT8(1U, count);
    TEST_ASSERT_INT32_WITHIN(2, -5000, waypoints[0].y);
    TEST_ASSERT_INT32_WITHIN(2, -15000, waypoints[0].x);
    TEST_ASSERT_EQUAL_INT32(1000, waypoints[0].z);
    for (uint8_t i = 0; i < count; i++) {
        waypoints[i].z = 1000;
        TEST_ASSERT_FALSE(geoIsInZone(GEOZONE_SHAPE_POLYGON,
                                      &waypoints[i], s_nfzVertices, 4, 0, 0,
                                      20000, false));
    }
    TEST_ASSERT_TRUE(geoZoneIsLastRthWaypoint());
    geozoneResetRTH();
    TEST_ASSERT_FALSE(geozoneRthAvoidInProgress());
}

static void test_rth_avoid_path_circle_returns_path(void)
{
    int32_t north;
    int32_t east;
    int32_t alt;
    uint8_t count = 0;

    setCircle(0, GEOZONE_TYPE_EXCLUSIVE, 0, 20000, GEOFENCE_ACTION_NONE, 15000,
              0, 8000);
    TEST_ASSERT_TRUE(geozoneInit());
    setPosition(30000, 0, 100000, 18000, 0);
    updateDetection();

    TEST_ASSERT_EQUAL_INT(1, geozoneCheckForNFZAtCourse(true));
    while (count < 16U && geozoneGetCurrentRthAvoidWaypoint(&north, &east,
                                                            &alt)) {
            count++;
        if (geoZoneIsLastRthWaypoint()) {
            break;
        }
        geozoneAdvanceRthAvoidWaypoint();
    }
    TEST_ASSERT_EQUAL_UINT8(2U, count);
    /* Both switch points are the east-side offset hexagon corners at the
     * start altitude: the path goes around the NFZ before homing. */
    TEST_ASSERT_TRUE(geoZoneIsLastRthWaypoint());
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
    RUN_TEST(test_avoid_action_activates_send_to_and_times_out);
    RUN_TEST(test_avoid_target_matches_oracle_polygon);
    RUN_TEST(test_avoid_target_matches_oracle_circle);
    RUN_TEST(test_pos_hold_locks_sticks_until_timeout_then_stick_abort);
    RUN_TEST(test_end_action_recaptures_altitude_in_althold);
    RUN_TEST(test_rth_action_activates_forced_rth);
    RUN_TEST(test_rth_switch_short_press_cancels_avoidance_path);
    RUN_TEST(test_rth_avoid_path_polygon_order);
    RUN_TEST(test_rth_avoid_path_circle_returns_path);
    return UNITY_END();
}
