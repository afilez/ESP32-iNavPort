/*
 * N5 - navigation state machine.
 *
 * Contract: docs/fc/components/n5-nav-fsm.md sections 3, 4 and 5.
 * All arithmetic is integer; headings wrap in 0..35999 centidegrees.
 */

#include "nav/nav.h"

#include <stddef.h>
#include <string.h>

#include "fixed.h"
#include "nav/position.h"
#include "platform.h"

#define NAV_CDEG_PER_REV      36000L
#define NAV_CDEG_HALF_REV     18000L
#define NAV_LOW_SPEED_CMS     300
#define NAV_MAX_BANK_DEG      30L
#define NAV_MAX_YAW_RATE_DPS  45L

#define NAV_ROLL_GAIN_Q16     ((q16_t)32768)  /* 0.5 deg per deg of error */
#define NAV_YAW_GAIN_DIV      200L            /* 0.5 dps per deg of error */
#define NAV_CROSS_TRACK_GAIN  2L              /* cdeg per cm of cross-track */
#define NAV_CROSS_TRACK_LIMIT 9000L
#define NAV_LOITER_GAIN       1L
#define NAV_LOITER_LIMIT      9000L
#define NAV_LOITER_INNER_CM   100L
#define NAV_LOITER_DIRECT_CM  2000L

#define NAV_CRUISE_THROTTLE_Q15 ((q15_t)16384)

static navState_t s_mode;
static bool s_initialized;
static bool s_lossActive;
static uint32_t s_lossStartMs;
static waypoint_t s_home;
static waypoint_t s_prevWp;
static waypoint_t s_loiterCenter;
static int32_t s_lastHeadingCdeg;
static bool s_haveHeading;

static int32_t navNormalizeCdeg(int32_t cdeg)
{
    cdeg %= NAV_CDEG_PER_REV;
    if (cdeg < 0) {
        cdeg += NAV_CDEG_PER_REV;
    }
    return cdeg;
}

static int32_t navWrapSignedCdeg(int32_t cdeg)
{
    cdeg %= NAV_CDEG_PER_REV;
    if (cdeg > NAV_CDEG_HALF_REV) {
        cdeg -= NAV_CDEG_PER_REV;
    } else if (cdeg <= -NAV_CDEG_HALF_REV) {
        cdeg += NAV_CDEG_PER_REV;
    }
    return cdeg;
}

static int32_t navClampI32(int32_t value, int32_t limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

static void navClearOutput(controlSetpoint_t *out)
{
    memset(out, 0, sizeof(*out));
}

static void navSyncHome(void)
{
    int32_t latE7;
    int32_t lonE7;

    if (!positionGetOrigin(&latE7, &lonE7)) {
        return;
    }
    s_home.lat = latE7;
    s_home.lon = lonE7;
    s_home.alt = 0;
    s_home.action = NAV_WP_ACTION_WAYPOINT;
    s_home.flag = NAV_WP_FLAG_HOME;
    waypointSetHome(&s_home);
}

static void navEnterLoiter(const waypoint_t *center)
{
    s_mode = NAV_LOITER;
    if (center != NULL) {
        s_loiterCenter = *center;
    }
    s_loiterCenter.alt = 0;
}

static void navEnterRth(void)
{
    s_mode = NAV_RTH;
}

static void navHandleLoss(uint32_t nowMs)
{
    if (!s_lossActive) {
        s_lossActive = true;
        s_lossStartMs = nowMs;
    }

    if (s_mode == NAV_WP) {
        navEnterRth();
    }

    if (s_mode == NAV_RTH &&
        (uint32_t)(nowMs - s_lossStartMs) >= NAV_LOITER_TIMEOUT_MS) {
        navEnterLoiter(&s_home);
    }
}

static int32_t navLoiterHeading(const position_t *pos)
{
    int32_t distanceCm = waypointDistanceCm(pos, &s_loiterCenter);
    int32_t bearing = waypointBearingCdeg(pos, &s_loiterCenter);
    int32_t radiusCm = (int32_t)NAV_LOITER_RADIUS_M * 100L;
    int32_t heading;
    int32_t radialCm;
    int32_t correction;

    if (distanceCm < NAV_LOITER_INNER_CM) {
        return s_haveHeading ? s_lastHeadingCdeg : 0;
    }
    if (distanceCm > radiusCm + NAV_LOITER_DIRECT_CM) {
        return bearing;
    }

    heading = navNormalizeCdeg(bearing + 9000L);
    radialCm = distanceCm - radiusCm;
    correction = navClampI32(radialCm * NAV_LOITER_GAIN, NAV_LOITER_LIMIT);
    return navNormalizeCdeg(heading - correction);
}

static int32_t navTargetHeading(const position_t *pos)
{
    if (s_mode == NAV_WP) {
        const waypoint_t *active = waypointActive();
        int32_t bearing;
        int32_t crossTrackCm;
        int32_t correction;

        if (active == NULL) {
            return 0;
        }
        bearing = waypointBearingCdeg(pos, active);
        crossTrackCm = waypointCrossTrackCm(pos, &s_prevWp, active);
        correction = navClampI32(crossTrackCm * NAV_CROSS_TRACK_GAIN,
                                 NAV_CROSS_TRACK_LIMIT);
        return navNormalizeCdeg(bearing - correction);
    }

    if (s_mode == NAV_RTH) {
        return waypointBearingCdeg(pos, &s_home);
    }

    return navLoiterHeading(pos);
}

static int32_t navCurrentHeading(const gnssFix_t *fix,
                                 const attitudeSnapshot_t *att)
{
    if (fix->speedCms >= NAV_LOW_SPEED_CMS) {
        return navNormalizeCdeg(fix->courseCdeg);
    }
    return navNormalizeCdeg(att->yawCentideg);
}

static q16_t navClampQ16(int64_t value, int32_t limitDeg)
{
    int64_t limit = (int64_t)limitDeg << 16;

    if (value > limit) {
        value = limit;
    } else if (value < -limit) {
        value = -limit;
    }
    return (q16_t)value;
}

static void navBuildOutput(const position_t *pos, const gnssFix_t *fix,
                           const attitudeSnapshot_t *att,
                           controlSetpoint_t *out)
{
    int32_t targetHeading;
    int32_t currentHeading;
    int32_t errorCdeg;
    int64_t rollQ16;
    int64_t yawQ16;

    targetHeading = navTargetHeading(pos);
    currentHeading = navCurrentHeading(fix, att);
    errorCdeg = navWrapSignedCdeg(targetHeading - currentHeading);

    rollQ16 = ((int64_t)errorCdeg * NAV_ROLL_GAIN_Q16) / 100L;
    yawQ16 = ((int64_t)errorCdeg * Q16_ONE) / NAV_YAW_GAIN_DIV;

    out->rollDeg = navClampQ16(rollQ16, NAV_MAX_BANK_DEG);
    out->pitchDeg = 0;
    out->yawRateDps = navClampQ16(yawQ16, NAV_MAX_YAW_RATE_DPS);
    out->axis[0] = 0;
    out->axis[1] = 0;
    out->axis[2] = 0;
    out->axis[3] = NAV_CRUISE_THROTTLE_Q15;
    out->axesValid = false;
    out->valid = true;

    s_lastHeadingCdeg = targetHeading;
    s_haveHeading = true;
}

bool navInit(void)
{
    memset(&s_home, 0, sizeof(s_home));
    s_home.action = NAV_WP_ACTION_WAYPOINT;
    s_home.flag = NAV_WP_FLAG_HOME;
    s_prevWp = s_home;
    s_loiterCenter = s_home;
    s_mode = NAV_MANUAL;
    s_lossActive = false;
    s_lossStartMs = 0U;
    s_lastHeadingCdeg = 0;
    s_haveHeading = false;
    s_initialized = true;
    waypointInit();
    return true;
}

bool navSetMode(navState_t mode)
{
    uint16_t activeIndex;

    if (mode != NAV_MANUAL && mode != NAV_WP && mode != NAV_RTH &&
        mode != NAV_LOITER) {
        return false;
    }
    navSyncHome();
    if (mode == NAV_WP && waypointCount() == 0U) {
        s_mode = NAV_MANUAL;
        return false;
    }

    s_mode = mode;
    s_lossActive = false;
    s_lossStartMs = 0U;

    if (mode == NAV_WP) {
        activeIndex = waypointActiveIndex();
        if (activeIndex > 0U) {
            (void)waypointGet((uint16_t)(activeIndex - 1U), &s_prevWp);
        } else {
            s_prevWp = s_home;
        }
    } else if (mode == NAV_LOITER) {
        if (waypointActive() != NULL) {
            navEnterLoiter(waypointActive());
        } else {
            navEnterLoiter(&s_home);
        }
    } else if (mode == NAV_RTH) {
        s_loiterCenter = s_home;
    }

    return true;
}

navState_t navGetMode(void)
{
    return s_mode;
}

void navUpdate(const gnssFix_t *fix, const attitudeSnapshot_t *att,
               const baroSample_t *baro, controlSetpoint_t *out)
{
    const position_t *pos;
    uint32_t nowMs;
    uint32_t ageMs;

    if (out == NULL) {
        return;
    }
    navClearOutput(out);

    if (!s_initialized) {
        return;
    }

    (void)baro;

    if (fix == NULL) {
        positionUpdate(NULL);
        return;
    }

    nowMs = platformMillis();
    ageMs = (uint32_t)(nowMs - fix->timestampMs);

    if (!fix->valid) {
        positionUpdate(fix);
        if (ageMs > NAV_GNSS_LOSS_MS) {
            navHandleLoss(nowMs);
        }
        return;
    }

    if (ageMs > NAV_GNSS_LOSS_MS) {
        navHandleLoss(nowMs);
        return;
    }

    s_lossActive = false;
    positionUpdate(fix);
    navSyncHome();
    pos = positionGet();
    if (pos == NULL || !pos->valid) {
        return;
    }
    if (att == NULL || !att->valid) {
        return;
    }
    if (s_mode == NAV_MANUAL) {
        return;
    }

    if (s_mode == NAV_WP) {
        const waypoint_t *active = waypointActive();
        waypoint_t previous;

        if (active == NULL) {
            s_mode = NAV_MANUAL;
            return;
        }
        previous = *active;
        if (waypointAdvance(pos, NAV_WAYPOINT_RADIUS_M)) {
            s_prevWp = previous;
            if (waypointHolding()) {
                navEnterLoiter(waypointActive());
            }
        }
    } else if (s_mode == NAV_RTH) {
        if (waypointReached(pos, &s_home, NAV_WAYPOINT_RADIUS_M)) {
            navEnterLoiter(&s_home);
        }
    }

    navBuildOutput(pos, fix, att, out);
}

bool navLoadWaypoints(const waypoint_t *list, uint8_t count)
{
    if (list == NULL) {
        return false;
    }
    if (count > NAV_MAX_WAYPOINTS) {
        return false;
    }
    if (!waypointLoad(list, (uint16_t)count)) {
        return false;
    }

    navSyncHome();
    s_prevWp = s_home;
    s_lossActive = false;
    s_lossStartMs = 0U;

    if (count == 0U && s_mode == NAV_WP) {
        s_mode = NAV_MANUAL;
    }
    return true;
}
