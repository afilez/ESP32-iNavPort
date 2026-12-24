/*
 * N3 - GPS fix estimator producer.
 *
 * Reference: iNav 8.0 src/main/io/gps.c:226-349 and :430-444.
 * The horizontal vector is the body X axis rotated into the earth frame
 * (north/east); iNav's -rMat[1][0] sign is the left-positive body Y axis,
 * while this project's quaternion uses x forward, y right, z down.
 */

#include "nav/gps_fix_estimator.h"

#include "attitude/attitude.h"
#include "attitude/quat.h"
#include "bridge/msp_to_crsf.h"
#include "config/param.h"
#include "config/pg.h"
#include "control/control.h"
#include "fc/runtime_config.h"
#include "fixed.h"
#include "nav/nav.h"
#include "nav/position.h"
#include "nav/wind_estimator.h"
#include "platform.h"
#include "rc/rc_output.h"
#include "sensors/barometer.h"
#include "sensors/sensor_bus.h"

#include <limits.h>
#include <stddef.h>

#define SYNTH_HDOP 99U
#define SYNTH_SATELLITES 99U
#define SYNTH_EPE 100U

typedef struct {
    uint8_t allow_gps_fix_estimation;
} positionEstimationConfig_t;

static positionEstimationConfig_t s_positionEstimationConfig;
static uint32_t s_configBindGeneration;
static bool s_configBound;

static int32_t s_refLatE7;
static int32_t s_refLonE7;
static int32_t s_northCm;
static int32_t s_eastCm;
static bool s_haveLocalBaseline;
static uint32_t s_lastUpdateMs;

static void bindLiveConfig(void)
{
    uint32_t generation = paramTableGeneration();

    if (s_configBound && generation == s_configBindGeneration) {
        return;
    }
    s_configBindGeneration = generation;
    s_configBound = true;
    gpsConfigEnsureBound();
    (void)paramBind("inav_allow_gps_fix_estimation",
                    &s_positionEstimationConfig.allow_gps_fix_estimation);
}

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

static int32_t scaleByQ15(int32_t value, q15_t ratio)
{
    int64_t product = (int64_t)value * (int64_t)ratio;

    return saturateInt32(divRoundS64(product, Q15_ONE));
}

static int32_t q16ToInt(q16_t value)
{
    return saturateInt32(divRoundS64(value, Q16_ONE));
}

static int32_t normalizeHeading(int32_t cdeg)
{
    cdeg %= 36000;
    if (cdeg < 0) {
        cdeg += 36000;
    }
    return cdeg;
}

static q15_t ratioQ15(int64_t numerator, int64_t denominator)
{
    int64_t ratio;

    if (denominator == 0) {
        return 0;
    }
    ratio = (numerator << 15) / denominator;
    if (ratio > INT16_MAX) {
        return INT16_MAX;
    }
    if (ratio < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)ratio;
}

static int32_t groundCourseCdeg(int32_t northCms, int32_t eastCms,
                                int32_t groundSpeedCms)
{
    q15_t sinCourse;
    q15_t cosCourse;
    rad_t angle;

    if (groundSpeedCms <= 0) {
        return 0;
    }
    cosCourse = ratioQ15(northCms, groundSpeedCms);
    sinCourse = ratioQ15(eastCms, groundSpeedCms);
    angle = radAtan2(sinCourse, cosCourse);
    if (angle < 0) {
        angle += RAD_2PI;
    } else if (angle >= RAD_2PI) {
        angle -= RAD_2PI;
    }
    return normalizeHeading(radToCdeg(angle));
}

static bool sensorHasFix(const gnssFix_t *fix, int32_t minSats)
{
    return fix->fixType == 2U && fix->satellites >= (uint8_t)minSats;
}

static int32_t airspeedCms(void)
{
    if (bridgeHasValidReading()) {
        /*
         * The MSP bridge exposes its airspeed as float; the conversion is
         * confined to this boundary, and no float arithmetic follows.
         */
        int32_t cms = (int32_t)bridgeGetAirspeedCms();

        return cms > 0 ? cms : 0;
    }
    return controlGetFixedWingReferenceAirspeed();
}

static bool attitudeForward(q15_t forward[3])
{
    attitudeSnapshot_t attitude;
    q15_t bodyForward[3] = {32767, 0, 0};

    if (!attitudeGetSnapshot(&attitude) || !attitude.valid) {
        return false;
    }
    quatRotate(&attitude.q, bodyForward, forward);
    return true;
}

bool canEstimateGPSFix(void)
{
    bindLiveConfig();
    if (s_positionEstimationConfig.allow_gps_fix_estimation == 0U) {
        return false;
    }
    return STATE(AIRPLANE) && sensorBusBaroDetected() && baroIsHealthy() &&
           rcOutputWasEverArmed() && STATE(GPS_FIX_HOME);
}

void gpsFixEstimatorReset(void)
{
    bindLiveConfig();
    s_refLatE7 = 0;
    s_refLonE7 = 0;
    s_northCm = 0;
    s_eastCm = 0;
    s_haveLocalBaseline = false;
    s_lastUpdateMs = 0U;
}

bool updateEstimatedGPSFix(gnssFix_t *fix, uint32_t nowMs)
{
    int32_t minSats;
    int32_t speedCms;
    int32_t originAltMm;
    int32_t groundSpeedCms;
    q15_t forward[3];
    int32_t velN;
    int32_t velE;
    int32_t latE7;
    int32_t lonE7;
    uint32_t dtMs;

    if (fix == NULL) {
        return false;
    }

    bindLiveConfig();
    minSats = (int32_t)gpsConfig.gpsMinSats;
    if (sensorHasFix(fix, minSats) || !canEstimateGPSFix()) {
        s_refLatE7 = fix->latE7;
        s_refLonE7 = fix->lonE7;
        s_haveLocalBaseline = false;
        s_lastUpdateMs = nowMs;
        return false;
    }

    dtMs = nowMs - s_lastUpdateMs;
    s_lastUpdateMs = nowMs;

    if (!attitudeForward(forward) || !positionGetOriginAlt(&originAltMm)) {
        return false;
    }

    if (!s_haveLocalBaseline) {
        if (!positionProjectE7(s_refLatE7, s_refLonE7, &s_northCm,
                               &s_eastCm)) {
            return false;
        }
        s_haveLocalBaseline = true;
    }

    speedCms = airspeedCms();
    velN = scaleByQ15(speedCms, forward[0]);
    velE = scaleByQ15(speedCms, forward[1]);

    if (windEstimatorValid()) {
        velN = saturateInt32((int64_t)velN + q16ToInt(windEstimatorSpeed(0)));
        velE = saturateInt32((int64_t)velE + q16ToInt(windEstimatorSpeed(1)));
    }

    if (STATE(LANDING_DETECTED) ||
        (navRthGetPhase() == NAV_RTH_PHASE_LANDING &&
         controlGetThrottleUs() <= RC_CHANNEL_MIN_US)) {
        velN = 0;
        velE = 0;
    }

    s_northCm = saturateInt32((int64_t)s_northCm +
                              divRoundS64((int64_t)velN * (int64_t)dtMs,
                                          1000));
    s_eastCm = saturateInt32((int64_t)s_eastCm +
                             divRoundS64((int64_t)velE * (int64_t)dtMs,
                                         1000));

    if (!positionUnprojectCm(s_northCm, s_eastCm, &latE7, &lonE7)) {
        s_haveLocalBaseline = false;
        return false;
    }
    s_refLatE7 = latE7;
    s_refLonE7 = lonE7;

    groundSpeedCms = sqrtI64((int64_t)velN * velN + (int64_t)velE * velE);

    fix->latE7 = latE7;
    fix->lonE7 = lonE7;
    fix->altMm = saturateInt32((int64_t)originAltMm +
                               (int64_t)baroGetLatestAltitude() * 10);
    fix->fixType = 2U;
    fix->hdop = SYNTH_HDOP;
    fix->satellites = SYNTH_SATELLITES;
    fix->ephCm = SYNTH_EPE;
    fix->epvCm = SYNTH_EPE;
    fix->valid = true;
    fix->validVelNE = true;
    fix->validVelD = false;
    fix->validEPE = true;
    fix->validTime = false;
    fix->speedCms = groundSpeedCms;
    fix->courseCdeg = groundCourseCdeg(velN, velE, groundSpeedCms);
    fix->velNE_cms[0] = velN;
    fix->velNE_cms[1] = velE;
    fix->velD_cms = 0;

    return true;
}
