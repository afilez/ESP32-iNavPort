/*
 * N4 - non-volatile waypoint mission.
 *
 * Contract: docs/fc/components/n4-waypoint.md sections 3 and 4.
 *
 * Ports iNav 8.0's NAV_NON_VOLATILE_WAYPOINT_STORAGE surface:
 *   - navigation/navigation.c:3854-3918 owns load/save and the armed gate;
 *   - navigation/navigation.c:120-121 registers the stored record array as
 *     PG_WAYPOINT_MISSION_STORAGE (1007).  That id does not fit the project's
 *     1-byte block wire id, so storage.c registers the block under the
 *     unassigned id 58, like the OSD block uses 57 for PG 1025.
 *
 * The stored block is the mission only (no home and no waypoint number): 15
 * records in the MSP field order, each 20 bytes, so the block is 300 bytes.
 * Storage uses native-width memcpy like every other PG block; only the MSP
 * wire applies little-endian helpers.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nav/waypoint.h"

/* lat i32, lon i32, alt i32, p1 i16, p2 i16, p3 i16, action u8, flag u8. */
#define WAYPOINT_MISSION_RECORD_SIZE 20u
#define WAYPOINT_MISSION_BLOB_SIZE                                            \
    (NAV_MAX_WAYPOINTS * WAYPOINT_MISSION_RECORD_SIZE)

/* Serialise the stored records for the storage PG block.  Returns the block
 * size, or 0 when the buffer is too small. */
size_t waypointMissionStorageBlob(uint8_t *out, size_t capacity);

/* Restore the stored records from an exact-size block.  Any mismatch resets
 * the stored records and returns false. */
bool waypointMissionStorageLoad(const uint8_t *in, size_t length);

/* Reset the stored records to the empty mission (all zero bytes, so the
 * loader sees no NAV_WP_FLAG_LAST).  This is the storage block reset; it does
 * not touch the live mission list. */
void waypointMissionReset(void);

/*
 * Load the stored records into mission waypoints 1..15 and stop after the
 * record whose flag is NAV_WP_FLAG_LAST (navigation/navigation.c:3854-3901).
 * Refused while armed; `clearIfLoaded` unloads an already loaded list and
 * returns false.  The loaded list is cleared again when no LAST record was
 * stored or the list sanity check fails; the return value reports validity.
 */
bool loadNonVolatileWaypointList(bool clearIfLoaded);

/*
 * Copy mission waypoints 1..15 into the stored records (navigation.c:3903-
 * 3918).  A missing point keeps iNav's default record (action RTH, flag
 * LAST).  Refused while armed or when the live list is invalid; persists
 * through storageSaveForce() and returns true.
 */
bool saveNonVolatileWaypointList(void);
