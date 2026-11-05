/*
 * N4 - non-volatile waypoint mission.
 *
 * Ported from iNav 8.0 navigation/navigation.c:3854-3918 (load/save) and
 * navigation.c:120-121 (PG_WAYPOINT_MISSION_STORAGE record array).
 * The waypoint list itself lives in nav/waypoint.c; this module owns only the
 * persisted copy and the storage block, so binaries that carry storage but no
 * navigation service still link (the waypoint calls are weak).
 */

#include "nav/mission.h"

#include <string.h>

bool rcOutputIsArmed(void);
bool storageSaveForce(void);

#pragma weak waypointSet
#pragma weak waypointGet
#pragma weak waypointCount
#pragma weak waypointListValid
#pragma weak waypointClear
#pragma weak rcOutputIsArmed

_Static_assert(WAYPOINT_MISSION_RECORD_SIZE == 20u,
               "a stored waypoint record has no wp_no field");
_Static_assert(WAYPOINT_MISSION_BLOB_SIZE == 300u,
               "fifteen 20-byte records must fill the storage block");

static waypoint_t s_storedMission[NAV_MAX_WAYPOINTS];

static void encodeRecord(uint8_t *out, const waypoint_t *wp)
{
    memcpy(out + 0, &wp->lat, sizeof(wp->lat));
    memcpy(out + 4, &wp->lon, sizeof(wp->lon));
    memcpy(out + 8, &wp->alt, sizeof(wp->alt));
    memcpy(out + 12, &wp->p1, sizeof(wp->p1));
    memcpy(out + 14, &wp->p2, sizeof(wp->p2));
    memcpy(out + 16, &wp->p3, sizeof(wp->p3));
    out[18] = wp->action;
    out[19] = wp->flag;
}

static void decodeRecord(const uint8_t *in, waypoint_t *wp)
{
    memset(wp, 0, sizeof(*wp));
    memcpy(&wp->lat, in + 0, sizeof(wp->lat));
    memcpy(&wp->lon, in + 4, sizeof(wp->lon));
    memcpy(&wp->alt, in + 8, sizeof(wp->alt));
    memcpy(&wp->p1, in + 12, sizeof(wp->p1));
    memcpy(&wp->p2, in + 14, sizeof(wp->p2));
    memcpy(&wp->p3, in + 16, sizeof(wp->p3));
    wp->action = in[18];
    wp->flag = in[19];
}

static void defaultRecord(waypoint_t *wp)
{
    memset(wp, 0, sizeof(*wp));
    wp->action = NAV_WP_ACTION_RTH;
    wp->flag = NAV_WP_FLAG_LAST;
}

size_t waypointMissionStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < WAYPOINT_MISSION_BLOB_SIZE) {
        return 0;
    }
    for (uint8_t i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        encodeRecord(out + (size_t)i * WAYPOINT_MISSION_RECORD_SIZE,
                     &s_storedMission[i]);
    }
    return WAYPOINT_MISSION_BLOB_SIZE;
}

bool waypointMissionStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != WAYPOINT_MISSION_BLOB_SIZE) {
        waypointMissionReset();
        return false;
    }
    for (uint8_t i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        decodeRecord(in + (size_t)i * WAYPOINT_MISSION_RECORD_SIZE,
                     &s_storedMission[i]);
    }
    return true;
}

void waypointMissionReset(void)
{
    memset(s_storedMission, 0, sizeof(s_storedMission));
}

bool loadNonVolatileWaypointList(bool clearIfLoaded)
{
    bool sawLast = false;

    if (waypointSet == NULL || waypointGet == NULL ||
        waypointCount == NULL || waypointListValid == NULL ||
        waypointClear == NULL) {
        return false;
    }
    if (rcOutputIsArmed != NULL && rcOutputIsArmed()) {
        return false;
    }
    if (clearIfLoaded && waypointCount != NULL && waypointCount() > 0U) {
        waypointClear();
        return false;
    }

    /* iNav's setWaypoint(1, ...) resets the list before storing point 1. */
    waypointClear();
    for (uint8_t i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        waypointSet((uint8_t)(i + 1U), &s_storedMission[i]);
        if (s_storedMission[i].flag == NAV_WP_FLAG_LAST) {
            sawLast = true;
            break;
        }
    }

    if (!sawLast || waypointListValid == NULL || !waypointListValid()) {
        waypointClear();
        return false;
    }
    return true;
}

bool saveNonVolatileWaypointList(void)
{
    waypoint_t wp;

    if (waypointGet == NULL || waypointListValid == NULL) {
        return false;
    }
    if (rcOutputIsArmed != NULL && rcOutputIsArmed()) {
        return false;
    }
    if (!waypointListValid()) {
        return false;
    }

    for (uint8_t i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        if (waypointGet == NULL || !waypointGet((uint16_t)(i + 1U), &wp)) {
            defaultRecord(&wp);
        }
        s_storedMission[i] = wp;
    }

    (void)storageSaveForce();
    return true;
}
