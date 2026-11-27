#include "nav/wind_estimator.h"

#include "platform.h"

#include "fc/runtime_config.h"

#include <stddef.h>

static int32_t normalizeHeading(int32_t cdeg)
{
    cdeg %= 36000;
    if (cdeg < 0) {
        cdeg += 36000;
    }
    return cdeg;
}

void windEstimatorInputsFromFix(const gnssFix_t *fix,
                                const attitudeSnapshot_t *attitude,
                                windEstimatorInputs_t *out)
{
    if (out == NULL) {
        return;
    }

    out->velNE[0] = 0;
    out->velNE[1] = 0;
    out->velD = 0;
    out->validVelNE = false;
    out->validVelD = false;
    out->fuselage[0] = 0;
    out->fuselage[1] = 0;
    out->fuselage[2] = 0;

    if (fix != NULL) {
        if (fix->validVelNE) {
            out->velNE[0] = (q16_t)((int64_t)fix->velNE_cms[0] * Q16_ONE);
            out->velNE[1] = (q16_t)((int64_t)fix->velNE_cms[1] * Q16_ONE);
            out->validVelNE = true;
        } else if (fix->valid) {
            /*
             * Same projection as N3 velocityFromFix(), but in cm/s because
             * the estimator consumes gpsSol.velNED[] units.
             */
            int64_t speedCms = fix->speedCms > 0 ? (int64_t)fix->speedCms : 0;
            q15_t sinCourse;
            q15_t cosCourse;

            radSinCos(cdegToRad(normalizeHeading(fix->courseCdeg)),
                      &sinCourse, &cosCourse);
            out->velNE[0] =
                q16MulQ15((q16_t)(speedCms * Q16_ONE), cosCourse);
            out->velNE[1] =
                q16MulQ15((q16_t)(speedCms * Q16_ONE), sinCourse);
            out->validVelNE = true;
        }

        if (fix->validVelD) {
            out->velD = (q16_t)((int64_t)fix->velD_cms * Q16_ONE);
            out->validVelD = true;
        }
    }

    if (attitude != NULL && attitude->valid) {
        q15_t sinYaw;
        q15_t cosYaw;

        radSinCos(cdegToRad(normalizeHeading(attitude->yawCentideg)),
                  &sinYaw, &cosYaw);
        out->fuselage[0] = q16MulQ15(Q16_ONE, cosYaw);
        out->fuselage[1] = q16MulQ15(Q16_ONE, sinYaw);
        out->fuselage[2] = 0;
    }
}

#define WIND_TIMEOUT_S            900
#define WIND_ALTITUDE_SCALE_Q16   117965L /* 900 / 500 = 1.8, Q16.16 */
#define WIND_MIN_HEADING_SPEED_CMS 300
#define WIND_MIN_SATELLITES       6
#define WIND_DIFF_MIN_Q16         13107L /* 0.2 in Q16.16 */
#define WIND_FILTER_OLD_Q16       64225L /* 0.98 */
#define WIND_FILTER_NEW_Q16       1311L  /* 0.02 */

static bool s_hasValidEstimate;
static q16_t s_estimatedWind[3];
static q16_t s_lastGroundVelocity[3];
static q16_t s_lastFuselageDirection[3];
static uint32_t s_lastUpdateMs;
static bool s_haveUpdate;
static uint32_t s_lastValidMs;
static q16_t s_lastValidAltitudeQ16;
static uint32_t s_lastFixTimestampMs;
static bool s_haveFixTimestamp;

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

static q15_t ratioQ15(int64_t numerator, int64_t denominator)
{
    int64_t ratio;

    if (denominator == 0) {
        return 0;
    }
    ratio = (numerator << 15) / denominator;
    if (ratio > 32767) {
        return 32767;
    }
    if (ratio < -32768) {
        return -32768;
    }
    return (q15_t)ratio;
}

static q16_t vectorLength3(const q16_t v[3])
{
    int64_t sq = (int64_t)v[0] * v[0] + (int64_t)v[1] * v[1] +
                 (int64_t)v[2] * v[2];

    return (q16_t)sqrtI64(sq);
}

void windEstimatorReset(void)
{
    s_hasValidEstimate = false;
    s_estimatedWind[0] = 0;
    s_estimatedWind[1] = 0;
    s_estimatedWind[2] = 0;
    s_lastGroundVelocity[0] = 0;
    s_lastGroundVelocity[1] = 0;
    s_lastGroundVelocity[2] = 0;
    s_lastFuselageDirection[0] = 0;
    s_lastFuselageDirection[1] = 0;
    s_lastFuselageDirection[2] = 0;
    s_lastUpdateMs = 0;
    s_haveUpdate = false;
    s_lastValidMs = 0;
    s_lastValidAltitudeQ16 = 0;
    s_lastFixTimestampMs = 0;
    s_haveFixTimestamp = false;
}

FC_HOT_CODE void windEstimatorUpdate(uint32_t nowMs, const gnssFix_t *fix,
                         const attitudeSnapshot_t *attitude)
{
    windEstimatorInputs_t in;
    q16_t altitudeQ16;
    int64_t timeoutQ16;
    uint32_t elapsedMs;
    int64_t altitudeDiff;
    int64_t fuselageDiffSq;
    q16_t groundDiff[3];
    q16_t fuselageDiff[3];
    q16_t groundLength;
    q16_t fuselageLength;
    q16_t airspeedQ16;
    q16_t fuselageSum[3];
    int64_t groundSum[3];
    q15_t sinTheta;
    q15_t cosTheta;
    rad_t theta;
    q16_t wind[3];
    q16_t previousLength;
    q16_t windLength;

    if (fix == NULL) {
        return;
    }
    if (s_haveFixTimestamp && fix->timestampMs == s_lastFixTimestampMs) {
        return;
    }
    s_lastFixTimestampMs = fix->timestampMs;
    s_haveFixTimestamp = true;

    altitudeQ16 = saturateQ16(((int64_t)fix->altMm * Q16_ONE) / 1000);
    elapsedMs = nowMs - s_lastValidMs;
    timeoutQ16 = ((int64_t)elapsedMs * Q16_ONE) / 1000;
    altitudeDiff = (int64_t)altitudeQ16 - s_lastValidAltitudeQ16;
    if (altitudeDiff < 0) {
        altitudeDiff = -altitudeDiff;
    }
    timeoutQ16 += (altitudeDiff * WIND_ALTITUDE_SCALE_Q16) / Q16_ONE;
    if (timeoutQ16 > (int64_t)WIND_TIMEOUT_S * Q16_ONE) {
        s_hasValidEstimate = false;
        s_estimatedWind[0] = 0;
        s_estimatedWind[1] = 0;
        s_estimatedWind[2] = 0;
    }

    if (!STATE(FIXED_WING_LEGACY) || !fix->valid || fix->fixType < 2 ||
        fix->satellites < WIND_MIN_SATELLITES ||
        fix->speedCms < WIND_MIN_HEADING_SPEED_CMS) {
        return;
    }

    windEstimatorInputsFromFix(fix, attitude, &in);
    if (!in.validVelNE || !in.validVelD) {
        return;
    }

    if (!s_haveUpdate || (nowMs - s_lastUpdateMs) > 10000U) {
        s_haveUpdate = true;
        s_lastUpdateMs = nowMs;
        for (int axis = 0; axis < 3; axis++) {
            s_lastFuselageDirection[axis] = in.fuselage[axis];
        }
        s_lastGroundVelocity[0] = in.velNE[0];
        s_lastGroundVelocity[1] = in.velNE[1];
        s_lastGroundVelocity[2] = in.velD;
        return;
    }

    groundDiff[0] = saturateQ16((int64_t)in.velNE[0] -
                                s_lastGroundVelocity[0]);
    groundDiff[1] = saturateQ16((int64_t)in.velNE[1] -
                                s_lastGroundVelocity[1]);
    groundDiff[2] = saturateQ16((int64_t)in.velD -
                                s_lastGroundVelocity[2]);
    for (int axis = 0; axis < 3; axis++) {
        fuselageDiff[axis] = saturateQ16((int64_t)in.fuselage[axis] -
                                         s_lastFuselageDirection[axis]);
    }

    fuselageDiffSq = (int64_t)fuselageDiff[0] * fuselageDiff[0] +
                     (int64_t)fuselageDiff[1] * fuselageDiff[1] +
                     (int64_t)fuselageDiff[2] * fuselageDiff[2];
    if (fuselageDiffSq <= (int64_t)WIND_DIFF_MIN_Q16 * WIND_DIFF_MIN_Q16) {
        return;
    }

    groundLength = vectorLength3(groundDiff);
    fuselageLength = vectorLength3(fuselageDiff);
    if (fuselageLength == 0) {
        return;
    }
    airspeedQ16 = saturateQ16(((int64_t)groundLength << 16) / fuselageLength);

    for (int axis = 0; axis < 3; axis++) {
        fuselageSum[axis] = saturateQ16((int64_t)in.fuselage[axis] +
                                        s_lastFuselageDirection[axis]);
    }
    groundSum[0] = (int64_t)in.velNE[0] + s_lastGroundVelocity[0];
    groundSum[1] = (int64_t)in.velNE[1] + s_lastGroundVelocity[1];
    groundSum[2] = (int64_t)in.velD + s_lastGroundVelocity[2];

    theta = radWrapPi(
        radAtan2(ratioQ15(groundDiff[1], groundLength),
                 ratioQ15(groundDiff[0], groundLength)) -
        radAtan2(ratioQ15(fuselageDiff[1], fuselageLength),
                 ratioQ15(fuselageDiff[0], fuselageLength)));
    radSinCos(theta, &sinTheta, &cosTheta);

    wind[0] = saturateQ16(
        (groundSum[0] -
         (int64_t)q16Mul(airspeedQ16,
                         (q16_t)(q16MulQ15(fuselageSum[0], cosTheta) -
                                 q16MulQ15(fuselageSum[1], sinTheta)))) /
        2);
    wind[1] = saturateQ16(
        (groundSum[1] -
         (int64_t)q16Mul(airspeedQ16,
                         (q16_t)(q16MulQ15(fuselageSum[0], sinTheta) +
                                 q16MulQ15(fuselageSum[1], cosTheta)))) /
        2);
    wind[2] = saturateQ16(
        (groundSum[2] - (int64_t)q16Mul(airspeedQ16, fuselageSum[2])) / 2);

    previousLength = vectorLength3(s_estimatedWind);
    windLength = vectorLength3(wind);
    if (windLength < previousLength + (4000L * Q16_ONE)) {
        for (int axis = 0; axis < 3; axis++) {
            s_estimatedWind[axis] =
                (q16_t)(q16Mul(s_estimatedWind[axis], WIND_FILTER_OLD_Q16) +
                        q16Mul(wind[axis], WIND_FILTER_NEW_Q16));
        }
    }

    for (int axis = 0; axis < 3; axis++) {
        s_lastFuselageDirection[axis] = in.fuselage[axis];
    }
    s_lastGroundVelocity[0] = in.velNE[0];
    s_lastGroundVelocity[1] = in.velNE[1];
    s_lastGroundVelocity[2] = in.velD;
    s_haveUpdate = true;
    s_lastUpdateMs = nowMs;
    s_lastValidMs = nowMs;
    s_lastValidAltitudeQ16 = altitudeQ16;
    s_hasValidEstimate = true;
}

bool windEstimatorValid(void)
{
    return s_hasValidEstimate;
}

q16_t windEstimatorSpeed(int axis)
{
    if (axis < 0 || axis > 2) {
        return 0;
    }
    return s_estimatedWind[axis];
}

q16_t windEstimatorHorizontalSpeed(int32_t *courseCdeg)
{
    int64_t sq = (int64_t)s_estimatedWind[0] * s_estimatedWind[0] +
                 (int64_t)s_estimatedWind[1] * s_estimatedWind[1];
    q16_t length = (q16_t)sqrtI64(sq);

    if (courseCdeg != NULL) {
        rad_t angle;

        if (length == 0) {
            *courseCdeg = 0;
        } else {
            angle = radAtan2(ratioQ15(s_estimatedWind[1], length),
                             ratioQ15(s_estimatedWind[0], length));
            if (angle < 0) {
                angle += RAD_2PI;
            }
            *courseCdeg = radToCdeg(angle);
        }
    }
    return length;
}
