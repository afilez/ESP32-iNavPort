/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Safehome store and nearest-home state.
 *
 * Provenance: iNav 8.0
 *   navigation/navigation.h:47-61 (MAX_SAFE_HOMES, navSafeHome_t,
 *   safehomeUsageMode_e, PG_DECLARE_ARRAY(navSafeHome_t, MAX_SAFE_HOMES,
 *   safeHomeConfig)),
 *   navigation_private.h:434-439 (safehomeState_t),
 *   navigation.c:3261-3291 (checkSafeHomeState, safehome_usage_mode),
 *   navigation.c:3294-3325 (findNearestSafeHome),
 *   navigation.c:1834-1851 (FW autoland approach slot = safehome index).
 *
 * Coordinates keep the project convention: lat/lon are 1e-7 degrees and the
 * runtime state is local centimetres around the captured origin.  There is no
 * floating point here.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* navigation/navigation.h:47 */
#define MAX_SAFE_HOMES 8

/* navigation/navigation.h:49-53 */
typedef struct {
    uint8_t enabled;
    int32_t lat;
    int32_t lon;
} navSafeHome_t;

_Static_assert(sizeof(navSafeHome_t) == 12,
               "navSafeHome_t must match the 12-byte safehome record");
_Static_assert(offsetof(navSafeHome_t, lat) == 4,
               "navSafeHome_t lat must follow the enabled byte and padding");
_Static_assert(offsetof(navSafeHome_t, lon) == 8,
               "navSafeHome_t lon must follow lat");

/*
 * Storage/wire record: eight 12-byte entries, i.e. the struct x MAX_SAFE_HOMES.
 * Task 4 registers the blob as wire id 63; this module only produces and
 * consumes the bytes.
 */
#define SAFEHOME_BLOB_SIZE (MAX_SAFE_HOMES * 12)
_Static_assert(SAFEHOME_BLOB_SIZE == 96,
               "SAFEHOME_BLOB_SIZE must be MAX_SAFE_HOMES * 12");

/* navigation/navigation.h:55-59 */
typedef enum {
    SAFEHOME_USAGE_OFF = 0,    /* Don't use safehomes */
    SAFEHOME_USAGE_RTH = 1,    /* Default - use safehome for RTH */
    SAFEHOME_USAGE_RTH_FS = 2, /* Use safehomes for RX failsafe only */
} safehomeUsageMode_e;

/* navigation_private.h:434-439 in project integer coordinates. */
typedef struct {
    int32_t northCm;  /* nearest safehome, local north */
    int32_t eastCm;   /* nearest safehome, local east */
    uint32_t distance;
    int8_t index;     /* -1 if no safehome, 0..MAX_SAFE_HOMES-1 otherwise */
    bool isApplied;
} safehomeState_t;

/* navigation/navigation.h:61 */
extern navSafeHome_t safeHomeConfig[MAX_SAFE_HOMES];

/* Official PG_DECLARE_ARRAY accessor spelling; NULL for an invalid index. */
const navSafeHome_t *safeHomeConfigAt(uint8_t index);
navSafeHome_t *safeHomeConfigMutable(uint8_t index);

/*
 * Factory reset (iNav resetSafeHomes()): every slot disabled at 0/0.  Also
 * clears the derived nearest-home state so a reset cannot leave a stale home
 * applied.
 */
void safehomeReset(void);

/* Bind the safehome parameters to their typed fields (called after paramInit). */
void safehomeBindParams(void);

uint16_t safehomeMinRthDistanceCm(void);

/*
 * Persist/restore the eight-entry store.  The blob is the 12-byte record x 8;
 * a wrong length resets the store and returns false.
 */
size_t safehomeStorageBlob(uint8_t *out, size_t capacity);
bool safehomeStorageLoad(const uint8_t *in, size_t length);

/*
 * findNearestSafeHome(): search every enabled slot from the current position,
 * bounded by `safehome_max_distance` (default 20000 cm).  Returns true when a
 * home was found; otherwise the state is index -1 and distance 0.
 */
bool safehomeFindNearest(void);

/*
 * checkSafeHomeState(): apply `safehome_usage_mode` exactly as iNav does.
 * `shouldBeEnabled` is "executing RTH or forced RTH" and `forcedRth` mirrors
 * posControl.flags.forcedRTHActivated; RTH_FS only applies under forced RTH.
 * OFF always disables, the nearest home only applies beyond
 * `nav_min_rth_distance`, and a missing nearest home (distance 0) is a no-op.
 */
void safehomeCheckState(bool shouldBeEnabled, bool forcedRth);

/* Static state; readers copy. */
const safehomeState_t *safehomeStateGet(void);

/*
 * Home coordinates of the applied safehome in E7.  Returns false when the
 * original arming point is the active home (state not applied, or no slot).
 */
bool safehomeAppliedHomeE7(int32_t *latE7, int32_t *lonE7);
