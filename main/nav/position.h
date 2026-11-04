/*
 * N3 - local position estimator.
 *
 * Contract: docs/fc/components/n3-position.md sections 3, 4 and 5.
 *
 * A GNSS fix is converted once per update into a local tangent-plane
 * position relative to the captured origin (home).  The frame follows
 * docs/fc/02-coordinate-and-units.md section 5:
 *
 *   north / east   int32 centimetres, positive north and east
 *   velocity       Q16.16 metres per second, NED (down positive for vDown)
 *   altitude       int32 millimetres, positive up, relative to the origin
 *   heading        int32 centidegrees clockwise from north
 *
 * The first six fields are the normative section 3 layout.  The fields
 * after `valid` are the state this component must maintain for the task:
 * altitude, vertical speed, GNSS ground speed/course, fix age, origin flag
 * and the glitch counter.  They are appended so the normative order is
 * unchanged.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"
#include "nav/nmea.h"

typedef struct {
    int32_t northCm;
    int32_t eastCm;
    q16_t vNorth;
    q16_t vEast;
    uint32_t timestampMs;
    bool valid;

    /* Extensions: appended after the normative section 3 fields. */
    int32_t altMm;          /* positive up, relative to the origin */
    q16_t vDown;            /* NED down, Q16.16 m/s */
    int32_t groundSpeedCms; /* GNSS ground speed, cm/s */
    int32_t headingCdeg;    /* GNSS course, 0..35999 */
    uint32_t fixAgeMs;      /* age of the last supplied fix */
    bool originSet;         /* origin (home) captured */
    uint32_t glitchCount;   /* fixes rejected as a > 100 m jump */
} position_t;

/*
 * Reset the estimator.  A non-NULL in-range origin is adopted immediately;
 * NULL (or an out-of-range origin) leaves the origin unset so that the first
 * valid fix becomes home.  Always resets the local state.
 */
void positionInit(const gnssFix_t *origin);

/*
 * Set the origin (home) explicitly.  A NULL or out-of-range origin is
 * ignored and the previous origin is kept.  The local position is reset to
 * the new origin.
 */
void positionSetOrigin(const gnssFix_t *origin);

/*
 * Feed the latest fix.  Invalid, stale, out-of-range or implausible (> 100 m
 * step) fixes leave the last position untouched.  Invalid/stale fixes set
 * `valid = false`; a glitch only increments the glitch counter.
 */
void positionUpdate(const gnssFix_t *fix);

/* Static state; readers copy. */
const position_t *positionGet(void);

/*
 * Copy the captured origin (home) in E7.  NULL outputs are ignored.  Returns
 * false while no origin has been captured.
 */
bool positionGetOrigin(int32_t *latE7, int32_t *lonE7);

/*
 * Copy the captured origin (home) altitude in millimetres.  NULL is ignored.
 * Returns false while no origin has been captured.
 */
bool positionGetOriginAlt(int32_t *altMm);

/*
 * Project an E7 coordinate onto the local tangent plane around the captured
 * origin.  Returns false when the origin is not set or the coordinate is out
 * of range.  This is the only E7-to-local conversion in the navigation code.
 */
bool positionProjectE7(int32_t latE7, int32_t lonE7, int32_t *northCm,
                       int32_t *eastCm);

/*
 * Squared distance in cm^2.  The result saturates at INT64_MAX for extreme
 * positions; below the 1000 km contract it never overflows.  NULL arguments
 * return 0.
 */
int64_t positionDistanceSqCm(const position_t *a, const position_t *b);
