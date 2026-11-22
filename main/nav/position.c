/*
 * N3 - local position estimator.
 *
 * Contract: docs/fc/components/n3-position.md sections 3, 4 and 5.
 * Uses an integer equirectangular projection around the captured origin.
 * Earth radius is the mean radius 6371000 m; all intermediates are int64.
 */

#include "nav/position.h"

#include "attitude/attitude.h"
#include "attitude/quat.h"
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

/*
 * iNav 8.0 navigation_pos_estimator_private.h:43.  The position estimate
 * keeps using the last GPS topic for this long after the last valid update;
 * afterwards no XY correction is available and the estimated velocity is
 * decayed (navigation_pos_estimator.c:762-766).
 */
#define INAV_GPS_TIMEOUT_MS 1500U

/*
 * iNav 8.0 settings.yaml:2463-2466, inav_w_xy_res_v default 0.5 (1/s).
 * Applied as vel += (0 - vel) * w * dt (navigation_pos_estimator.c:762-766).
 */
#define INAV_W_XY_RES_V_Q15 16384 /* 0.5 in Q15 */

/* Q16.16 centimetres at the int32 centimetre limit. */
#define POSITION_Q16_CM_MAX ((int64_t)INT32_MAX << 16)

/*
 * MPU-family accelerometer scale at the configured +-16 g full scale:
 * 2048 counts per g.  The same conversion is used at the launch input
 * boundary, main/fc_main.c:1117-1118 (* 981 / 2048), with iNav's
 * GRAVITY_CMSS (main/math/units.h:29-33).
 */
#define ACCEL_COUNTS_PER_G 2048
#define GRAVITY_CMSS (GRAVITY_CMSS_Q16 >> 16)

/* Reduced host targets link the position estimator without the attitude
 * service; the FC target links the real owners. */
extern bool attitudeGetSnapshot(attitudeSnapshot_t *out) __attribute__((weak));
extern bool attitudeGetPreparedImu(imuSample_t *out) __attribute__((weak));
extern bool attitudeHeadingValid(void) __attribute__((weak));
extern void quatRotateI32(const quat_t *q, const int32_t v[3],
                          int32_t out[3]) __attribute__((weak));

static position_t s_state;
static int32_t s_originLatE7;
static int32_t s_originLonE7;
static int32_t s_originAltMm;
static bool s_originSet;
static bool s_haveSample;
static uint32_t s_lastTimestampMs;
static uint32_t s_validTimeoutMs = GPS_TIMEOUT_MS;

/*
 * Prediction state of the iNav estimator: the horizontal estimate is
 * integrated in Q16.16 centimetres at every update (so sub-centimetre
 * velocity steps are preserved across many short ticks) and the timestamp of
 * the last prediction tick is the integration base.
 */
static int64_t s_predictNorthQ16Cm;
static int64_t s_predictEastQ16Cm;
static uint32_t s_predictTimestampMs;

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
    s_lastTimestampMs = 0U;
    s_predictNorthQ16Cm = 0;
    s_predictEastQ16Cm = 0;
    s_predictTimestampMs = 0U;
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

static q16_t cmPerSecToQ16(int32_t cms)
{
    return saturateQ16(divRoundS64((int64_t)cms * Q16_ONE, 100));
}

/* Q16.16 m/s * ms, keeping the int64 product in range. */
static int64_t velocityDistanceQ16(q16_t velocity, uint32_t dtMs)
{
    int64_t magnitude = (int64_t)velocity;

    if (magnitude == 0 || dtMs == 0U) {
        return 0;
    }
    if (magnitude < 0) {
        magnitude = -magnitude;
    }
    if ((int64_t)dtMs > INT64_MAX / magnitude) {
        return velocity > 0 ? INT64_MAX : -INT64_MAX;
    }
    return (int64_t)velocity * (int64_t)dtMs;
}

static int64_t addQ16CmSat(int64_t acc, int64_t delta)
{
    if (delta > 0 && acc > POSITION_Q16_CM_MAX - delta) {
        return POSITION_Q16_CM_MAX;
    }
    if (delta < 0 && delta < -POSITION_Q16_CM_MAX - acc) {
        return -POSITION_Q16_CM_MAX;
    }
    return acc + delta;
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

static void startPrediction(int32_t northCm, int32_t eastCm, uint32_t nowMs)
{
    s_predictNorthQ16Cm = (int64_t)northCm << 16;
    s_predictEastQ16Cm = (int64_t)eastCm << 16;
    s_predictTimestampMs = nowMs;
}

static int32_t accelCountsToCms(int32_t counts)
{
    return saturateInt32(divRoundS64((int64_t)counts * GRAVITY_CMSS,
                                     ACCEL_COUNTS_PER_G));
}

/*
 * Earth-frame horizontal acceleration for the iNav prediction branch.
 * attitudeGetPreparedImu() is the calibrated, board-aligned body vector
 * (attitude.h:69-72), the local analogue of acc.accADCf in
 * navigation_pos_estimator.c:398-406.  quatRotateI32() applies the attitude
 * orientation, then the -Y conversion matches
 * imuTransformVectorBodyToEarth() (flight/imu.c:215-222).
 */
static bool attitudeAccelHorizontalCms(int32_t *northCms2, int32_t *eastCms2)
{
    attitudeSnapshot_t snapshot;
    imuSample_t sample;
    int32_t body[3];
    int32_t earth[3];

    if (attitudeHeadingValid == NULL || !attitudeHeadingValid() ||
        attitudeGetSnapshot == NULL || !attitudeGetSnapshot(&snapshot) ||
        !snapshot.valid || attitudeGetPreparedImu == NULL ||
        !attitudeGetPreparedImu(&sample) || quatRotateI32 == NULL) {
        return false;
    }

    body[0] = sample.ax;
    body[1] = sample.ay;
    body[2] = sample.az;
    quatRotateI32(&snapshot.q, body, earth);
    *northCms2 = accelCountsToCms(earth[0]);
    *eastCms2 = accelCountsToCms(-earth[1]);
    return true;
}

/* accel * dt^2 / 2, in Q16.16 centimetres, saturated to the position range. */
static int64_t accelPositionDeltaQ16(int32_t accelCms2, uint32_t dtMs)
{
    int64_t dt = (int64_t)dtMs;
    int64_t magnitude;
    int64_t dtSq;
    int64_t product;

    if (accelCms2 == 0 || dt == 0) {
        return 0;
    }
    if (dt > 3037000499LL) {
        return accelCms2 > 0 ? POSITION_Q16_CM_MAX : -POSITION_Q16_CM_MAX;
    }
    dtSq = dt * dt;
    magnitude = accelCms2 > 0 ? accelCms2 : -(int64_t)accelCms2;
    if (dtSq > INT64_MAX / magnitude) {
        return accelCms2 > 0 ? POSITION_Q16_CM_MAX : -POSITION_Q16_CM_MAX;
    }
    product = (int64_t)accelCms2 * dtSq;
    if (product > INT64_MAX / Q16_ONE ||
        product < -(INT64_MAX / Q16_ONE)) {
        return product > 0 ? POSITION_Q16_CM_MAX : -POSITION_Q16_CM_MAX;
    }
    return divRoundS64(product * Q16_ONE, 2000000);
}

/* accel * dt, converted from cm/s to Q16.16 m/s. */
static q16_t accelVelocityDeltaQ16(int32_t accelCms2, uint32_t dtMs)
{
    int64_t product = (int64_t)accelCms2 * (int64_t)dtMs;

    return saturateQ16(divRoundS64(product * Q16_ONE, 100000));
}

static void predictionStep(uint32_t dtMs)
{
    int32_t accelNorthCms2;
    int32_t accelEastCms2;

    s_predictNorthQ16Cm = addQ16CmSat(
        s_predictNorthQ16Cm,
        divRoundS64(velocityDistanceQ16(s_state.vNorth, dtMs), 10));
    s_predictEastQ16Cm = addQ16CmSat(
        s_predictEastQ16Cm,
        divRoundS64(velocityDistanceQ16(s_state.vEast, dtMs), 10));

    /* iNav navigation_pos_estimator.c:541-545: with a usable heading the
     * horizontal acceleration predicts both position and velocity. */
    if (attitudeAccelHorizontalCms(&accelNorthCms2, &accelEastCms2)) {
        s_predictNorthQ16Cm = addQ16CmSat(
            s_predictNorthQ16Cm,
            accelPositionDeltaQ16(accelNorthCms2, dtMs));
        s_predictEastQ16Cm = addQ16CmSat(
            s_predictEastQ16Cm,
            accelPositionDeltaQ16(accelEastCms2, dtMs));
        s_state.vNorth = saturateQ16(
            (int64_t)s_state.vNorth +
            accelVelocityDeltaQ16(accelNorthCms2, dtMs));
        s_state.vEast = saturateQ16(
            (int64_t)s_state.vEast +
            accelVelocityDeltaQ16(accelEastCms2, dtMs));
    }

    s_state.northCm = saturateInt32(divRoundS64(s_predictNorthQ16Cm, Q16_ONE));
    s_state.eastCm = saturateInt32(divRoundS64(s_predictEastQ16Cm, Q16_ONE));
}

static void decayVelocity(uint32_t dtMs)
{
    q15_t factor;

    if (dtMs == 0U) {
        return;
    }
    if (dtMs >= 2000U) {
        s_state.vNorth = 0;
        s_state.vEast = 0;
        return;
    }
    factor = (q15_t)((int64_t)Q15_ONE -
                     divRoundS64((int64_t)INAV_W_XY_RES_V_Q15 * (int64_t)dtMs,
                                 1000));
    s_state.vNorth = q16MulQ15(s_state.vNorth, factor);
    s_state.vEast = q16MulQ15(s_state.vEast, factor);
}

/*
 * iNav 8.0 navigation_pos_estimator.c:534-545 (prediction) and
 * :762-766 (velocity decay when no XY correction is available).  The
 * acceleration branch at :541-545 is guarded by navIsHeadingUsable() &&
 * navIsAccelerationUsable(); navIsAccelerationUsable() is unconditionally
 * true (:456-459), and with a GPS fix navIsHeadingUsable() reduces to
 * isImuHeadingValid() (:461-477).  isImuHeadingValid() is
 * "(SENSOR_MAG && COMPASS_CALIBRATED) || gpsHeadingInitialized"
 * (flight/imu.c:881-884).
 *
 * Local inputs to that branch:
 *   - attitudeHeadingValid() supplies the compass term from the detected and
 *     stored-calibrated MAG (sensors/compass.c:369-381).  The tree has no
 *     GPS-COG yaw initialisation, so iNav's gpsHeadingInitialized term has no
 *     producer here;
 *   - attitudeGetPreparedImu() supplies the calibrated, board-aligned body
 *     acceleration, the analogue of acc.accADCf (:398-406);
 *   - attitudeGetSnapshot() supplies the orientation, and quatRotateI32()
 *     applies imuTransformVectorBodyToEarth() (flight/imu.c:215-222),
 *     including its -Y NED-to-NEU conversion.
 * When the heading is not valid the branch is skipped exactly as in iNav and
 * only pos += vel*dt (:536-538) remains.  The wider estimator gates on
 * isImuReady() (:730-735); the GNSS velocity/position path here does not, so
 * the acceleration term is additive: absent when its attitude inputs are
 * unavailable, present when they are.
 *
 * Horizontal validity keeps the project contract: the position stays usable
 * for positionSetValidTimeoutMs() after the last valid fix, the window the
 * navigation layer binds to nav_position_timeout (iNav navigation.c:2779-2790
 * pos_failure_timeout).  Altitude and vertical velocity are not predicted.
 */
static void deadReckonPosition(uint32_t nowMs)
{
    uint32_t elapsedMs;
    uint32_t dtMs;

    if (!s_haveSample) {
        s_state.valid = false;
        return;
    }

    elapsedMs = nowMs - s_lastTimestampMs;
    dtMs = nowMs - s_predictTimestampMs;
    s_predictTimestampMs = nowMs;

    if (s_validTimeoutMs == 0U || elapsedMs > s_validTimeoutMs) {
        s_state.valid = false;
        return;
    }

    if (dtMs != 0U) {
        predictionStep(dtMs);
        if (elapsedMs > INAV_GPS_TIMEOUT_MS) {
            decayVelocity(dtMs);
        }
    }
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

    /*
     * navUpdate() calls this at 100 Hz while GNSS delivers fixes at 10 Hz, so
     * the same fix arrives again between updates.  Reprocessing it would see
     * dtMs == 0 and zero the vertical estimate.  Keep the last fix state and
     * only refresh the age until a new timestamp arrives.  adoptOrigin() also
     * records its timestamp here, so a repeat of the first fix is ignored too.
     */
    if (s_haveSample && fix->timestampMs == s_lastTimestampMs) {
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
        startPrediction(0, 0, nowMs);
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
        s_state.vDown = saturateQ16(divRoundS64(
            -((int64_t)altMm - previousAlt) * Q16_ONE, (int64_t)dtMs));
    } else {
        s_state.vDown = 0;
    }

    if (fix->validVelNE) {
        /* iNav 8.0 navigation_pos_estimator.c:232-237: the receiver NED
           velocity is the primary GPS velocity source. */
        s_state.vNorth = cmPerSecToQ16(fix->velNE_cms[0]);
        s_state.vEast = cmPerSecToQ16(fix->velNE_cms[1]);
    } else if (dtValid) {
        /* iNav 8.0 navigation_pos_estimator.c:238-239: without a receiver
           velocity, average the coordinate-derived velocity with the
           previous estimate. */
        const q16_t newNorth = saturateQ16(divRoundS64(
            ((int64_t)northCm - previousNorth) * CMS_PER_MS_TO_Q16,
            (int64_t)dtMs));
        const q16_t newEast = saturateQ16(divRoundS64(
            ((int64_t)eastCm - previousEast) * CMS_PER_MS_TO_Q16,
            (int64_t)dtMs));

        s_state.vNorth = saturateQ16(divRoundS64(
            (int64_t)s_state.vNorth + (int64_t)newNorth, 2));
        s_state.vEast = saturateQ16(divRoundS64(
            (int64_t)s_state.vEast + (int64_t)newEast, 2));
    } else {
        /* iNav measures dT on message arrival (navigation_pos_estimator.c:231),
           so it never needs a zero-delta fallback; a fix timestamp delta can
           be zero here, and GNSS ground speed/course then supplies the
           velocity. */
        velocityFromFix(fix, &s_state.vNorth, &s_state.vEast);
    }
    s_state.gpsVDown = s_state.vDown;

    s_haveSample = true;
    s_lastTimestampMs = fix->timestampMs;
    startPrediction(northCm, eastCm, nowMs);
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
