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
 *
 * `altMm` / `vDown` are the published (fused) altitude and vertical speed.
 * The GNSS-only source is kept separately in `gpsAltMm` / `gpsVDown`; the Z
 * estimator (nav/alt_estimator.h) reads those raw fields and publishes the
 * fused value through positionSetAltitude().  With no estimator running
 * `altMm`/`vDown` mirror the GNSS value, so the N3 contract is unchanged.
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
    int32_t altMm;          /* published (fused) altitude, positive up */
    q16_t vDown;            /* published (fused) NED down, Q16.16 m/s */
    int32_t groundSpeedCms; /* GNSS ground speed, cm/s */
    int32_t headingCdeg;    /* GNSS course, 0..35999 */
    uint32_t fixAgeMs;      /* age of the last supplied fix */
    bool originSet;         /* origin (home) captured */
    uint32_t glitchCount;   /* fixes rejected as a > 100 m jump */

    /* Raw GNSS inputs to the Z estimator; never the published altitude. */
    int32_t gpsAltMm;       /* GNSS altitude, positive up, relative origin */
    q16_t gpsVDown;         /* GNSS NED vertical speed, Q16.16 m/s */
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
 * Feed the latest fix.  A valid, fresh fix updates the position and becomes
 * the dead-reckoning anchor.  Invalid or stale fixes keep `valid = true` while
 * the time since the anchor is within the valid timeout, predicting
 * north/east with the iNav 8.0 prediction step: the estimate is integrated
 * from the estimated horizontal velocity at every update
 * (navigation_pos_estimator.c:534-545), and when the attitude service reports
 * a valid compass heading (attitudeHeadingValid(), iNav flight/imu.c:881-884)
 * the earth-frame horizontal acceleration is integrated too
 * (navigation_pos_estimator.c:541-545), using the prepared IMU sample and the
 * attitude quaternion exactly as imuTransformVectorBodyToEarth()
 * (flight/imu.c:215-222).  Once the GPS topic is older than
 * INAV_GPS_TIMEOUT_MS that velocity is decayed with inav_w_xy_res_v
 * (navigation_pos_estimator.c:762-766).  The timeout is GPS_TIMEOUT_MS unless
 * positionSetValidTimeoutMs() overrides it.  Once the timeout expires (or
 * when no anchor exists) `valid = false`.  An implausible (> 100 m step) fix
 * only increments the glitch counter.  Altitude and vertical velocity are
 * never predicted.
 */
void positionUpdate(const gnssFix_t *fix);

/*
 * Set how long a dead-reckoned position stays valid after the last valid fix.
 * The default is GPS_TIMEOUT_MS.  Zero disables dead reckoning: a fix that is
 * not valid and fresh makes the position invalid immediately.
 */
void positionSetValidTimeoutMs(uint32_t timeoutMs);

/*
 * Publish the fused Z estimate.  Called by the Z estimator after it consumes
 * the raw `gpsAltMm` / `gpsVDown` inputs.  `altMm` is positive up in
 * millimetres and `vDown` is NED down in Q16.16 m/s, matching the fields the
 * telemetry and navigation code already read.
 */
void positionSetAltitude(int32_t altMm, q16_t vDown);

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
 * Inverse of positionProjectE7(): convert local centimetres around the
 * captured origin back to E7 coordinates with the same projection constants.
 * Returns false when the origin is not set or the result is out of range.
 * NULL outputs are ignored.
 */
bool positionUnprojectCm(int32_t northCm, int32_t eastCm, int32_t *latE7,
                         int32_t *lonE7);

/*
 * Squared distance in cm^2.  The result saturates at INT64_MAX for extreme
 * positions; below the 1000 km contract it never overflows.  NULL arguments
 * return 0.
 */
int64_t positionDistanceSqCm(const position_t *a, const position_t *b);
