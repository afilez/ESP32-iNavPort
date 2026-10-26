/*
 * N4 - waypoint math and fixed-capacity waypoint list.
 *
 * Contract: docs/fc/components/n4-waypoint.md sections 3, 4 and 5.
 *
 * The math operates on the local tangent plane described by
 * docs/fc/02-coordinate-and-units.md: north/east centimetres, bearing in
 * centidegrees clockwise from north (0..35999), distance in centimetres.
 *
 * Numeric notes:
 *   - all arithmetic is integer; no float or double is used;
 *   - distances saturate at INT32_MAX centimetres;
 *   - bearing wraps into 0..35999 centidegrees;
 *   - the list has static storage and never allocates.
 *
 * The waypoint structure keeps the contract field names.  N3 exposes no
 * geodetic-origin accessor, so the local-frame math consumes latE7 as local
 * north centimetres and lonE7 as local east centimetres.  A mission-upload
 * layer must perform the E7 conversion once before loading the list.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "nav/position.h"

#define NAV_MAX_WAYPOINTS 16

typedef struct {
    int32_t latE7;
    int32_t lonE7;
    int32_t altMm;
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

/* Reset the list, the active index and the hold flag. */
void waypointInit(void);

/*
 * Replace the list.  `count` is 0..NAV_MAX_WAYPOINTS.  A count above the
 * capacity, or a non-zero count with a NULL list, is rejected and leaves the
 * previous list untouched.  A successful load activates waypoint 0 and clears
 * the hold flag.  Loading zero waypoints is equivalent to waypointClear().
 */
bool waypointLoad(const waypoint_t *waypoints, uint16_t count);

/* Remove all waypoints and reset the active index and hold flag. */
void waypointClear(void);

uint16_t waypointCount(void);

/* Active index; 0 when the list is empty. */
uint16_t waypointActiveIndex(void);

/* Select an existing waypoint.  Out-of-range indices are rejected. */
bool waypointActivate(uint16_t index);

/* Active waypoint, or NULL when the list is empty. */
const waypoint_t *waypointActive(void);

/*
 * Advance when the active waypoint is within `radiusM` metres.  Returns true
 * when arrival was detected.  Before the last waypoint the active index
 * increments; at the last waypoint the index stays there and the hold flag is
 * latched, so the caller can loiter.
 */
bool waypointAdvance(const position_t *pos, uint16_t radiusM);

/* True once the last waypoint has been reached. */
bool waypointHolding(void);

/* Bearing to the active waypoint; 0 when the list is empty. */
int32_t waypointActiveBearingCdeg(const position_t *pos);

/* Distance to the active waypoint; 0 when the list is empty. */
int32_t waypointActiveDistanceCm(const position_t *pos);
