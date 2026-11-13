/*
 * N4 - waypoint math and fixed-capacity waypoint list.
 *
 * Contract: docs/fc/components/n4-waypoint.md sections 3, 4 and 5.
 *
 * Waypoints use the iNav 8.0 model
 * (navigation/navigation.h:401-439): lat/lon are degrees x 1e7, alt is
 * centimetres, and action/flag carry the iNav enums.  The math projects a
 * waypoint onto the local tangent plane around the captured position origin
 * through nav/position.h; north/east are centimetres, bearings centidegrees
 * clockwise from north (0..35999) and distances centimetres.
 *
 * Waypoint numbering follows iNav (navigation/navigation.c:3614-3667):
 * waypoint 0 is home, mission waypoints are 1..NAV_MAX_WAYPOINTS.  The list
 * stores only the mission; waypointCount() excludes home and the active
 * index starts at 1.
 *
 * Numeric notes:
 *   - all arithmetic is integer; no float or double is used;
 *   - distances saturate at INT32_MAX centimetres;
 *   - bearing wraps into 0..35999 centidegrees;
 *   - the list has static storage and never allocates.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "nav/position.h"

/* navigation/navigation.h:119-120 */
#define NAV_MAX_WAYPOINTS 15

/* navigation/navigation.h:401-410 */
typedef enum {
    NAV_WP_ACTION_WAYPOINT  = 0x01,
    NAV_WP_ACTION_HOLD_TIME = 0x03,
    NAV_WP_ACTION_RTH       = 0x04,
    NAV_WP_ACTION_SET_POI   = 0x05,
    NAV_WP_ACTION_JUMP      = 0x06,
    NAV_WP_ACTION_SET_HEAD  = 0x07,
    NAV_WP_ACTION_LAND      = 0x08
} navWaypointActions_e;

/* navigation/navigation.h:418-421 */
typedef enum {
    NAV_WP_FLAG_HOME = 0x48,
    NAV_WP_FLAG_LAST = 0xA5
} navWaypointFlags_e;

/* navigation/navigation.h:424-430: p3 is a bitfield. */
typedef enum {
    NAV_WP_ALTMODE = (1 << 0),
    NAV_WP_USER1   = (1 << 1),
    NAV_WP_USER2   = (1 << 2),
    NAV_WP_USER3   = (1 << 3),
    NAV_WP_USER4   = (1 << 4)
} navWaypointP3Flags_e;

/* navigation/navigation.h:432-439 */
typedef struct {
    int32_t lat;   /* degrees x 1e7 */
    int32_t lon;   /* degrees x 1e7 */
    int32_t alt;   /* centimetres */
    int16_t p1, p2, p3;
    uint8_t action;
    uint8_t flag;
} waypoint_t;

/* Bearing from `from` to `to`, 0..35999 centidegrees. */
int32_t waypointBearingCdeg(const position_t *from, const waypoint_t *to);

/* Distance in centimetres, saturated at INT32_MAX. */
int32_t waypointDistanceCm(const position_t *from, const waypoint_t *to);

/*
 * Signed perpendicular distance in centimetres from the leg `from` -> `to`.
 * Right of the leg is positive.  A zero-length leg falls back to the
 * (positive) distance from `pos` to `from`.
 */
int32_t waypointCrossTrackCm(const position_t *pos, const waypoint_t *from,
                             const waypoint_t *to);

/* True when the distance to `wp` is at most `radiusM` metres. */
bool waypointReached(const position_t *pos, const waypoint_t *wp,
                     uint16_t radiusM);

/* iNav waypoint_radius is centimetres; navigation compares in cm. */
bool waypointReachedCm(const position_t *pos, const waypoint_t *wp,
                       int32_t radiusCm);

/*
 * iNav isWaypointReached() (navigation/navigation.c:2852-2875): the radius
 * test plus the passed-by test.  When `haveInitialBearing` is true and the
 * bearing to the waypoint differs from `initialBearingCdeg` by more than
 * 100 degrees, the waypoint counts as reached even outside the radius.
 * iNav's fixed-wing turn-smoothing 60-degree variant is not ported
 * (`nav_fw_wp_turn_smoothing` is absent).
 */
bool waypointReachedPassedBy(const position_t *pos, const waypoint_t *wp,
                             int32_t radiusCm, int32_t initialBearingCdeg,
                             bool haveInitialBearing);

/*
 * Waypoint altitude is iNav centimetres while position_t and the altitude
 * controller use millimetres.  This is the single conversion boundary.
 */
int32_t waypointAltitudeMm(const waypoint_t *wp);

/* Reset the list, home, the active index and the hold flag. */
void waypointInit(void);

/*
 * Replace the mission.  `count` is 0..NAV_MAX_WAYPOINTS.  A count above the
 * capacity, or a non-zero count with a NULL list, is rejected and leaves the
 * previous list untouched.  A successful load activates waypoint 1 and clears
 * the hold flag.  Loading zero waypoints is equivalent to waypointClear().
 * Home (waypoint 0) is not part of the mission and is left unchanged.
 */
bool waypointLoad(const waypoint_t *waypoints, uint16_t count);

/* Remove the mission and reset the active index and hold flag. */
void waypointClear(void);

/* Mission waypoint count, 0..NAV_MAX_WAYPOINTS; home is excluded. */
uint16_t waypointCount(void);

/* Active mission waypoint number, 1..count; 0 when the mission is empty. */
uint16_t waypointActiveIndex(void);

/* Select an existing mission waypoint by number (1..count). */
bool waypointActivate(uint16_t wpNumber);

/* Active mission waypoint, or NULL when the mission is empty. */
const waypoint_t *waypointActive(void);

/*
 * Copy waypoint `wpNumber`: 0 is home, 1..count are mission waypoints.
 * Returns false for a NULL output or an out-of-range number.
 */
bool waypointGet(uint16_t wpNumber, waypoint_t *out);

/*
 * Copy mission slot `slot`, the 0-based array index iNav prints in its
 * waypoint dump (fc/cli.c:1600-1630).  Slots past waypointCount() keep
 * whatever they hold, exactly like iNav's waypointList[].  Returns false for
 * a NULL output or slot >= NAV_MAX_WAYPOINTS.
 */
bool waypointSlotGet(uint8_t slot, waypoint_t *out);

/*
 * Store a single mission waypoint by number, mirroring iNav's MSP_SET_WP
 * upload path (navigation/navigation.c:3669-3734).  Numbers 1..NAV_MAX_WAYPOINTS
 * are stored and extend waypointCount() so that a write to index n makes the
 * count at least n.  Number 0 (home) and 255 (direct desired position) are
 * GCS-assisted-navigation special cases the reduced model cannot honour, so
 * they are rejected; every other number above the capacity is rejected too.
 * A NULL waypoint is rejected.  A rejected write leaves the list untouched.
 */
bool waypointSet(uint8_t number, const waypoint_t *wp);

/*
 * Mission completeness.  iNav latches its waypointListValid flag when the
 * uploaded record carries NAV_WP_FLAG_LAST (navigation/navigation.c:3726).
 * This project has no upload session, so the equivalent state is: the list is
 * non-empty and every stored point has in-range E7 coordinates.
 */
bool waypointListValid(void);

/* Home record (waypoint 0); identity position with the home flag by default. */
const waypoint_t *waypointHome(void);

/* Replace the home record; NULL is ignored. */
void waypointSetHome(const waypoint_t *home);

/*
 * Advance when the active waypoint is within `radiusM` metres.  Returns true
 * when arrival was detected.  Before the last waypoint the active index
 * increments; at the last waypoint the index stays there and the hold flag is
 * latched, so the caller can loiter.
 */
bool waypointAdvance(const position_t *pos, uint16_t radiusM);
bool waypointAdvanceCm(const position_t *pos, int32_t radiusCm);

/*
 * Move to the next mission waypoint without a reach test, as iNav's
 * NAV_STATE_WAYPOINT_NEXT and nextForNonGeoStates() do
 * (navigation/navigation.c:1844-1854, 2043-2058).  At the last waypoint the
 * index stays and the hold flag is latched.  Returns true when the index
 * advanced.
 */
bool waypointAdvanceNext(void);

/*
 * Monotonic token that changes whenever the live mission content is
 * replaced (init, load, clear, set).  Navigation uses it to drop jump/hold
 * state and the captured leg when the mission changes through a path other
 * than navLoadWaypoints(), e.g. the CLI/MSP loaders calling waypointSet().
 */
uint32_t waypointMissionGeneration(void);

/* True once the last waypoint has been reached. */
bool waypointHolding(void);

/* Bearing to the active waypoint; 0 when the list is empty. */
int32_t waypointActiveBearingCdeg(const position_t *pos);

/* Distance to the active waypoint; 0 when the list is empty. */
int32_t waypointActiveDistanceCm(const position_t *pos);
