/*
 * N3 - local position estimator.
 *
 * Contract: docs/fc/components/n3-position.md sections 3, 4 and 5.
 * Uses an integer equirectangular projection around the captured origin.
 * Earth radius is the mean radius 6371000 m; all intermediates are int64.
 */

#include "nav/position.h"

#include "fc/runtime_config.h"
#include "nav/gnss_solution.h"
#include "platform.h"

#include <stddef.h>
#include <string.h>

#define E7_SCALE 10000000LL
#define LAT_E7_MIN (-900000000LL)
#define LAT_E7_MAX 900000000LL
#define LON_E7_MIN (-1800000000LL)
#define LON_E7_MAX 1800000000LL

/* (pi / 180) * 637100000 cm / 1e7, scaled by 1e9. */
#define CM_PER_E7_NUM 1111949266LL
#define CM_PER_E7_DEN 1000000000LL

/* Reject a step larger than 100 m; 100 m exactly is accepted. */
#define GLITCH_LIMIT_CM 10000LL

/* Q16.16 m/s per cm/ms: 1 cm/ms == 10 m/s. */
#define CMS_PER_MS_TO_Q16 655360LL

static position_t s_state;
static int32_t s_originLatE7;
static int32_t s_originLonE7;
static int32_t s_originAltMm;
static bool s_originSet;
static bool s_haveSample;
static bool s_haveVelocity;
static uint32_t s_lastTimestampMs;
static uint32_t s_validTimeoutMs = GPS_TIMEOUT_MS;
static int32_t s_anchorNorthCm;
static int32_t s_anchorEastCm;
static uint32_t s_anchorTimestampMs;
static bool s_anchorValid;

static int32_t saturateInt32(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static q16_t saturateQ16(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (q16_t)value;
}

static int64_t divRoundS64(int64_t num, int64_t den)
{
    if (den <= 0) {
        return 0;
    }
    if (num >= 0) {
        return (num + (den / 2)) / den;
    }
    return -((-num + (den / 2)) / den);
}

static bool latInRange(int32_t latE7)
{
    return (int64_t)latE7 >= LAT_E7_MIN && (int64_t)latE7 <= LAT_E7_MAX;
}

static bool lonInRange(int32_t lonE7)
{
    return (int64_t)lonE7 >= LON_E7_MIN && (int64_t)lonE7 <= LON_E7_MAX;
}

static bool coordsInRange(int32_t latE7, int32_t lonE7)
{
    return latInRange(latE7) && lonInRange(lonE7);
}

static int32_t normalizeHeading(int32_t cdeg)
{
    cdeg %= 36000;
    if (cdeg < 0) {
        cdeg += 36000;
    }
    return cdeg;
}

static void clearLocalState(void)
{
    memset(&s_state, 0, sizeof(s_state));
    s_haveSample = false;
    s_haveVelocity = false;
    s_lastTimestampMs = 0U;
    s_anchorNorthCm = 0;
    s_anchorEastCm = 0;
    s_anchorTimestampMs = 0U;
    s_anchorValid = false;
    s_state.originSet = s_originSet;
}

static void adoptOrigin(const gnssFix_t *origin)
{
    s_originLatE7 = origin->latE7;
    s_originLonE7 = origin->lonE7;
    s_originAltMm = origin->altMm;
    s_originSet = true;
    clearLocalState();
    /* iNav navigation.c:3050: the captured origin is the home fix. */
    ENABLE_STATE(GPS_FIX_HOME);
}

static int64_t projectNorthCm(int32_t latE7)
{
    int64_t deltaE7 = (int64_t)latE7 - (int64_t)s_originLatE7;

    return divRoundS64(deltaE7 * CM_PER_E7_NUM, CM_PER_E7_DEN);
}

static int64_t eastCmPerE7(void)
{
    int64_t radQ16 = divRoundS64((int64_t)s_originLatE7 * DEG_TO_RAD_Q16,
                                 E7_SCALE);
    q15_t sinLat;
    q15_t cosLat;

    radSinCos((rad_t)radQ16, &sinLat, &cosLat);
    (void)sinLat;
    if (cosLat < 0) {
        cosLat = 0;
    }
    return ((int64_t)CM_PER_E7_NUM * (int64_t)cosLat) / Q15_ONE;
}

static int64_t projectEastCm(int32_t lonE7)
{
    int64_t deltaE7 = (int64_t)lonE7 - (int64_t)s_originLonE7;

    return divRoundS64(deltaE7 * eastCmPerE7(), CM_PER_E7_DEN);
}

static bool stepIsGlitch(int64_t northCm, int64_t eastCm)
{
    int64_t deltaNorth = northCm - (int64_t)s_state.northCm;
    int64_t deltaEast = eastCm - (int64_t)s_state.eastCm;

    if (deltaNorth > GLITCH_LIMIT_CM || deltaNorth < -GLITCH_LIMIT_CM ||
        deltaEast > GLITCH_LIMIT_CM || deltaEast < -GLITCH_LIMIT_CM) {
        return true;
    }
    return (deltaNorth * deltaNorth + deltaEast * deltaEast) >
           (GLITCH_LIMIT_CM * GLITCH_LIMIT_CM);
}

static q16_t filterQuarter(q16_t previous, q16_t current)
{
    int64_t delta = divRoundS64((int64_t)current - (int64_t)previous, 4);

    return saturateQ16((int64_t)previous + delta);
}

static void velocityFromFix(const gnssFix_t *fix, q16_t *vNorth, q16_t *vEast)
{
    int64_t speedCms = fix->speedCms > 0 ? (int64_t)fix->speedCms : 0;
    int64_t speedQ16 = divRoundS64(speedCms * Q16_ONE, 100);
    q15_t sinCourse;
    q15_t cosCourse;

    radSinCos(cdegToRad(normalizeHeading(fix->courseCdeg)), &sinCourse,
              &cosCourse);
    *vNorth = q16MulQ15(saturateQ16(speedQ16), cosCourse);
    *vEast = q16MulQ15(saturateQ16(speedQ16), sinCourse);
}

void positionInit(const gnssFix_t *origin)
{
    s_validTimeoutMs = GPS_TIMEOUT_MS;
    s_originSet = false;
    s_originLatE7 = 0;
    s_originLonE7 = 0;
    s_originAltMm = 0;
    DISABLE_STATE(GPS_FIX_HOME);
    clearLocalState();

    if (origin != NULL && coordsInRange(origin->latE7, origin->lonE7)) {
        adoptOrigin(origin);
    }
}

void positionSetOrigin(const gnssFix_t *origin)
{
    if (origin == NULL || !coordsInRange(origin->latE7, origin->lonE7)) {
        return;
    }
    adoptOrigin(origin);
}

static void setAnchor(int32_t northCm, int32_t eastCm, uint32_t timestampMs)
{
    s_anchorNorthCm = northCm;
    s_anchorEastCm = eastCm;
    s_anchorTimestampMs = timestampMs;
    s_anchorValid = true;
}

/*
 * iNav 8.0 navigation.c:2601-2615 keeps lastValidPositionTimeMs and fails only
 * after 1000 * pos_failure_timeout.  This project keeps the horizontal
 * position usable for the same window by extrapolating the last velocity.
 * Altitude and vertical velocity stay at their last published values.
 */
static void deadReckonPosition(uint32_t nowMs)
{
    uint32_t elapsedMs;
    int64_t northCm;
    int64_t eastCm;

    if (!s_anchorValid) {
        s_state.valid = false;
        return;
    }

    elapsedMs = nowMs - s_anchorTimestampMs;
    if (s_validTimeoutMs == 0U || elapsedMs > s_validTimeoutMs) {
        s_state.valid = false;
        return;
    }

    northCm = (int64_t)s_anchorNorthCm +
              divRoundS64((int64_t)s_state.vNorth * (int64_t)elapsedMs,
                          CMS_PER_MS_TO_Q16);
    eastCm = (int64_t)s_anchorEastCm +
             divRoundS64((int64_t)s_state.vEast * (int64_t)elapsedMs,
                         CMS_PER_MS_TO_Q16);
    s_state.northCm = saturateInt32(northCm);
    s_state.eastCm = saturateInt32(eastCm);
    s_state.valid = true;
}

void positionSetValidTimeoutMs(uint32_t timeoutMs)
{
    s_validTimeoutMs = timeoutMs;
}

void positionUpdate(const gnssFix_t *fix)
{
    uint32_t nowMs;
    uint32_t ageMs;
    int32_t northCm;
    int32_t eastCm;
    int32_t altMm;
    uint32_t dtMs;
    bool dtValid;
    int32_t previousNorth;
    int32_t previousEast;
    int32_t previousAlt;

    if (fix == NULL) {
        deadReckonPosition(platformMillis());
        return;
    }

    nowMs = platformMillis();
    ageMs = nowMs - fix->timestampMs;
    s_state.fixAgeMs = ageMs;

    if (!fix->valid || fix->fixType < 2U ||
        !coordsInRange(fix->latE7, fix->lonE7) ||
        ageMs > GPS_TIMEOUT_MS) {
        deadReckonPosition(nowMs);
        return;
    }

    if (!s_originSet) {
        adoptOrigin(fix);
        s_state.timestampMs = fix->timestampMs;
        s_state.groundSpeedCms = fix->speedCms > 0 ? fix->speedCms : 0;
        s_state.headingCdeg = normalizeHeading(fix->courseCdeg);
        s_state.fixAgeMs = ageMs;
        s_state.valid = true;
        s_state.gpsAltMm = 0;
        s_state.gpsVDown = 0;
        s_haveSample = true;
        s_lastTimestampMs = fix->timestampMs;
        setAnchor(0, 0, fix->timestampMs);
        return;
    }

    northCm = saturateInt32(projectNorthCm(fix->latE7));
    eastCm = saturateInt32(projectEastCm(fix->lonE7));
    altMm = saturateInt32((int64_t)fix->altMm - (int64_t)s_originAltMm);

    if (s_haveSample && stepIsGlitch(northCm, eastCm)) {
        s_state.glitchCount++;
        return;
    }

    previousNorth = s_state.northCm;
    previousEast = s_state.eastCm;
    previousAlt = s_state.gpsAltMm;

    s_state.northCm = northCm;
    s_state.eastCm = eastCm;
    s_state.altMm = altMm;
    s_state.gpsAltMm = altMm;
    s_state.timestampMs = fix->timestampMs;
    s_state.groundSpeedCms = fix->speedCms > 0 ? fix->speedCms : 0;
    s_state.headingCdeg = normalizeHeading(fix->courseCdeg);
    s_state.valid = true;

    dtMs = fix->timestampMs - s_lastTimestampMs;
    dtValid = s_haveSample && dtMs > 0U && dtMs <= GPS_TIMEOUT_MS;

    if (dtValid) {
        q16_t newNorth = saturateQ16(divRoundS64(
            ((int64_t)northCm - previousNorth) * CMS_PER_MS_TO_Q16,
            (int64_t)dtMs));
        q16_t newEast = saturateQ16(divRoundS64(
            ((int64_t)eastCm - previousEast) * CMS_PER_MS_TO_Q16,
            (int64_t)dtMs));

        if (s_haveVelocity) {
            s_state.vNorth = filterQuarter(s_state.vNorth, newNorth);
            s_state.vEast = filterQuarter(s_state.vEast, newEast);
        } else {
            s_state.vNorth = newNorth;
            s_state.vEast = newEast;
            s_haveVelocity = true;
        }
        s_state.vDown = saturateQ16(divRoundS64(
            -((int64_t)altMm - previousAlt) * Q16_ONE, (int64_t)dtMs));
    } else {
        velocityFromFix(fix, &s_state.vNorth, &s_state.vEast);
        s_haveVelocity = true;
        s_state.vDown = 0;
    }
    s_state.gpsVDown = s_state.vDown;

    s_haveSample = true;
    s_lastTimestampMs = fix->timestampMs;
    setAnchor(northCm, eastCm, fix->timestampMs);
}

const position_t *positionGet(void)
{
    return &s_state;
}
void positionSetAltitude(int32_t altMm, q16_t vDown)
{
    s_state.altMm = altMm;
    s_state.vDown = vDown;
}

bool positionGetOrigin(int32_t *latE7, int32_t *lonE7)
{
    if (!s_originSet) {
        return false;
    }
    if (latE7 != NULL) {
        *latE7 = s_originLatE7;
    }
    if (lonE7 != NULL) {
        *lonE7 = s_originLonE7;
    }
    return true;
}

bool positionGetOriginAlt(int32_t *altMm)
{
    if (!s_originSet) {
        return false;
    }
    if (altMm != NULL) {
        *altMm = s_originAltMm;
    }
    return true;
}

bool positionProjectE7(int32_t latE7, int32_t lonE7, int32_t *northCm,
                       int32_t *eastCm)
{
    if (!s_originSet || !coordsInRange(latE7, lonE7)) {
        return false;
    }
    if (northCm != NULL) {
        *northCm = saturateInt32(projectNorthCm(latE7));
    }
    if (eastCm != NULL) {
        *eastCm = saturateInt32(projectEastCm(lonE7));
    }
    return true;
}

bool positionUnprojectCm(int32_t northCm, int32_t eastCm, int32_t *latE7,
                         int32_t *lonE7)
{
    int64_t deltaLatE7;
    int64_t deltaLonE7;
    int64_t cmPerE7;
    int64_t lat;
    int64_t lon;

    if (!s_originSet) {
        return false;
    }

    deltaLatE7 = divRoundS64((int64_t)northCm * CM_PER_E7_DEN,
                             CM_PER_E7_NUM);
    cmPerE7 = eastCmPerE7();
    if (cmPerE7 <= 0) {
        return false;
    }
    deltaLonE7 = divRoundS64((int64_t)eastCm * CM_PER_E7_DEN, cmPerE7);

    lat = (int64_t)s_originLatE7 + deltaLatE7;
    lon = (int64_t)s_originLonE7 + deltaLonE7;
    if (lat < LAT_E7_MIN || lat > LAT_E7_MAX || lon < LON_E7_MIN ||
        lon > LON_E7_MAX) {
        return false;
    }

    if (latE7 != NULL) {
        *latE7 = (int32_t)lat;
    }
    if (lonE7 != NULL) {
        *lonE7 = (int32_t)lon;
    }
    return true;
}

int64_t positionDistanceSqCm(const position_t *a, const position_t *b)
{
    int64_t deltaNorth;
    int64_t deltaEast;
    int64_t northSq;
    int64_t eastSq;

    if (a == NULL || b == NULL) {
        return 0;
    }

    deltaNorth = (int64_t)a->northCm - (int64_t)b->northCm;
    deltaEast = (int64_t)a->eastCm - (int64_t)b->eastCm;

    if (deltaNorth > 3037000499LL || deltaNorth < -3037000499LL ||
        deltaEast > 3037000499LL || deltaEast < -3037000499LL) {
        return INT64_MAX;
    }

    northSq = deltaNorth * deltaNorth;
    eastSq = deltaEast * deltaEast;
    if (northSq > INT64_MAX - eastSq) {
        return INT64_MAX;
    }
    return northSq + eastSq;
}
