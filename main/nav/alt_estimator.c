#include "nav/alt_estimator.h"

#include <limits.h>
#include <stddef.h>

#include "nav/position.h"
#include "platform.h"

/*
 * iNav 8.0 defaults: positionEstimationConfig_t weights and uncertainties
 * (navigation/navigation_pos_estimator.c:73-94, settings.yaml:2585-2648).
 * The weights are 1/s cutoff frequencies stored as Q16.16.
 */
#define ALT_EST_W_Z_BARO_P    ((q16_t)22938) /* 0.35 */
#define ALT_EST_W_Z_BARO_V    ((q16_t)6554)  /* 0.10 */
#define ALT_EST_W_Z_GPS_P     ((q16_t)13107) /* 0.20 */
#define ALT_EST_W_Z_GPS_V     ((q16_t)6554)  /* 0.10 */
#define ALT_EST_W_Z_RES_V     ((q16_t)32768) /* 0.50 */

#define ALT_EST_BARO_EPV_CM   100
#define ALT_EST_GPS_EPV_CM    500
#define ALT_EST_MAX_EPV_CM    1000

#define ALT_EST_BARO_TIMEOUT_MS 200U
#define ALT_EST_GPS_TIMEOUT_MS  1500U
#define ALT_EST_MAX_STEP_MS     1000U

#define ALT_EST_STD_PRESSURE_PA 101325L
#define ALT_EST_CM_PER_PA_NUM   8324L
#define ALT_EST_CM_PER_PA_DEN   1000L

/* 1 Hz barometric average: RC = 1 / (2*pi) = 159 ms. */
#define ALT_EST_BARO_RC_MS      159L

static int32_t s_posCm;
static q16_t s_velQ16;
static int32_t s_epvCm;
static bool s_valid;
static uint32_t s_lastUpdateMs;
static bool s_haveUpdate;

static bool s_haveBaro;
static bool s_haveBaroGround;
static bool s_haveBaroEstimatorRef;
static bool s_everArmed;
static int32_t s_baroGroundAbsCm;
static int32_t s_baroEstimatorRefAbsCm;
static int32_t s_baroAltCm;
static int32_t s_baroSensorAltCm;
static q16_t s_baroRateQ16;
static uint32_t s_lastBaroSampleMs;
static uint32_t s_lastBaroUpdateMs;

static altEstimate_t s_estimate;

extern bool rcOutputIsArmed(void) __attribute__((weak));

static int32_t altSatI32(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static int64_t altDivRoundS64(int64_t num, int64_t den)
{
    if (den <= 0) {
        return 0;
    }
    if (num >= 0) {
        return (num + (den / 2)) / den;
    }
    return -((-num + (den / 2)) / den);
}

static int32_t altAbsI32(int32_t value)
{
    return value < 0 ? -value : value;
}

static bool altArmed(void)
{
    return rcOutputIsArmed != NULL && rcOutputIsArmed();
}

static int32_t altPressureToAltCm(int32_t pressurePa)
{
    int64_t delta = (int64_t)ALT_EST_STD_PRESSURE_PA - (int64_t)pressurePa;

    return altSatI32(altDivRoundS64(delta * ALT_EST_CM_PER_PA_NUM,
                                    ALT_EST_CM_PER_PA_DEN));
}

/* residual * w * dt, in the residual's unit; w is a Q16 1/s weight. */
static int32_t altWeighPos(int32_t residual, q16_t w, uint32_t dtMs)
{
    return altSatI32(altDivRoundS64(
        (int64_t)residual * (int64_t)w * (int64_t)dtMs,
        (int64_t)Q16_ONE * 1000));
}

/* residual * w^2 * dt, in Q16 of the residual's unit per second. */
static int32_t altWeighVel(int32_t residual, q16_t w, uint32_t dtMs)
{
    return altSatI32(altDivRoundS64(
        (int64_t)residual * (int64_t)w * (int64_t)w * (int64_t)dtMs,
        (int64_t)Q16_ONE * 1000));
}

/* Q16 velocity residual * w * dt, in Q16. */
static int32_t altWeighVelQ16(q16_t residual, q16_t w, uint32_t dtMs)
{
    return altSatI32(altDivRoundS64(
        (int64_t)residual * (int64_t)w * (int64_t)dtMs,
        (int64_t)Q16_ONE * 1000));
}

static int32_t altMulWeight(int32_t residual, q16_t w)
{
    return altSatI32(altDivRoundS64((int64_t)residual * (int64_t)w,
                                    (int64_t)Q16_ONE));
}

static int32_t altUpdateEpe(int32_t oldEpe, uint32_t dtMs, int32_t newEpe,
                            q16_t w)
{
    return altSatI32((int64_t)oldEpe +
                     altWeighPos(newEpe - oldEpe, w, dtMs));
}

/*
 * iNav estimationCalculateCorrection_Z: the baro weight fades out when the
 * GPS/baro residual exceeds the default-source EPV limit (GPS default:
 * max_eph_epv .. 2 * max_eph_epv), navigation_pos_estimator.c:566-580.
 */
static q16_t altBaroWeight(int32_t gpsZ, int32_t baroZ)
{
    int32_t residual = altAbsI32(gpsZ - baroZ);
    int32_t limit = ALT_EST_MAX_EPV_CM;

    if (residual <= limit) {
        return (q16_t)Q16_ONE;
    }
    if (residual >= 2 * limit) {
        return 0;
    }
    return (q16_t)altDivRoundS64(
        (int64_t)(2 * limit - residual) * Q16_ONE, limit);
}

static void altUpdateBaroSample(const baroSample_t *baro, uint32_t nowMs)
{
    uint32_t sampleDtMs;
    int32_t absCm;
    int32_t relCm;

    if (baro->timestampMs == s_lastBaroSampleMs && s_haveBaro) {
        return;
    }

    absCm = altPressureToAltCm(baro->pressurePa);

    /* Sensor-level ground calibration: captured once, never reset. */
    if (!s_haveBaroGround) {
        s_baroGroundAbsCm = absCm;
        s_haveBaroGround = true;
    }
    s_baroSensorAltCm =
        altSatI32((int64_t)absCm - (int64_t)s_baroGroundAbsCm);

    /*
     * Estimator reference: iNav NAV_RESET_ON_FIRST_ARM.  It re-zeroes while
     * disarmed and freezes on the first armed sample, so the fused Z stays at
     * ground zero before arming while the sensor field above still follows
     * pressure.
     */
    if (!s_haveBaroEstimatorRef) {
        s_baroEstimatorRefAbsCm = absCm;
        s_haveBaroEstimatorRef = true;
    }
    if (!s_everArmed) {
        if (altArmed()) {
            s_everArmed = true;
        } else {
            s_baroEstimatorRefAbsCm = absCm;
        }
    }

    relCm = altSatI32((int64_t)absCm -
                      (int64_t)s_baroEstimatorRefAbsCm);
    sampleDtMs = (uint32_t)(baro->timestampMs - s_lastBaroSampleMs);

    if (!s_haveBaro || sampleDtMs == 0U || sampleDtMs > ALT_EST_MAX_STEP_MS) {
        s_baroAltCm = relCm;
        s_baroRateQ16 = 0;
    } else {
        int32_t previous = s_baroAltCm;
        int32_t alphaQ16 = altSatI32(altDivRoundS64(
            (int64_t)sampleDtMs * Q16_ONE,
            (int64_t)sampleDtMs + ALT_EST_BARO_RC_MS));

        s_baroAltCm = altSatI32(
            (int64_t)previous +
            altMulWeight(relCm - previous, (q16_t)alphaQ16));
        s_baroRateQ16 = (q16_t)altSatI32(altDivRoundS64(
            (int64_t)(s_baroAltCm - previous) * Q16_ONE * 1000,
            (int64_t)sampleDtMs));
    }

    s_haveBaro = true;
    s_lastBaroSampleMs = baro->timestampMs;
    s_lastBaroUpdateMs = baro->timestampMs;
    (void)nowMs;
}

void altEstimatorReset(void)
{
    s_posCm = 0;
    s_velQ16 = 0;
    s_epvCm = ALT_EST_MAX_EPV_CM + 1;
    s_valid = false;
    s_lastUpdateMs = 0U;
    s_haveUpdate = false;
    s_haveBaro = false;
    s_haveBaroGround = false;
    s_haveBaroEstimatorRef = false;
    s_everArmed = false;
    s_baroGroundAbsCm = 0;
    s_baroEstimatorRefAbsCm = 0;
    s_baroAltCm = 0;
    s_baroSensorAltCm = 0;
    s_baroRateQ16 = 0;
    s_lastBaroSampleMs = 0U;
    s_lastBaroUpdateMs = 0U;

    s_estimate.altitudeCm = 0;
    s_estimate.climbCms = 0;
    s_estimate.epvCm = s_epvCm;
    s_estimate.valid = false;
}

void altEstimatorUpdate(const baroSample_t *baro, uint32_t nowMs)
{
    const position_t *pos = positionGet();
    uint32_t dtMs = 0U;
    int32_t posCorr = 0;
    int32_t velCorr = 0;
    int32_t newEpv;
    bool correctOk = false;
    bool gpsValid = false;
    bool baroValid;
    int32_t gpsZCm = 0;
    q16_t gpsVelQ16 = 0;
    int32_t baroWeight = Q16_ONE;

    if (baro != NULL && baro->pressurePa > 0) {
        altUpdateBaroSample(baro, nowMs);
    }

    baroValid = s_haveBaro &&
                (uint32_t)(nowMs - s_lastBaroUpdateMs) <=
                    ALT_EST_BARO_TIMEOUT_MS;

    if (pos != NULL && pos->valid &&
        (uint32_t)(nowMs - pos->timestampMs) <= ALT_EST_GPS_TIMEOUT_MS &&
        ALT_EST_GPS_EPV_CM < ALT_EST_MAX_EPV_CM) {
        gpsValid = true;
        gpsZCm = pos->gpsAltMm / 10;
        gpsVelQ16 = (q16_t)altSatI32(
            -((int64_t)pos->gpsVDown * 100));
    }

    if (s_haveUpdate) {
        dtMs = (uint32_t)(nowMs - s_lastUpdateMs);
        if (dtMs > ALT_EST_MAX_STEP_MS) {
            dtMs = ALT_EST_MAX_STEP_MS;
        }
    }
    s_lastUpdateMs = nowMs;
    s_haveUpdate = true;

    if (dtMs == 0U) {
        /* Still seed an invalid estimate from whatever source is available. */
        dtMs = 1U;
    }

    /*
     * iNav estimationPredict() Z term.  The IMU vertical acceleration term is
     * absent (recorded deviation), so only the velocity is integrated.  The
     * prediction runs only while the estimate is valid, matching iNav's
     * EST_Z_VALID guard; an invalid estimate is seeded from a measurement
     * below instead of integrating stale velocity.
     */
    if (s_epvCm < ALT_EST_MAX_EPV_CM) {
        int32_t predicted = altSatI32(altDivRoundS64(
            (int64_t)s_velQ16 * (int64_t)dtMs,
            (int64_t)Q16_ONE * 1000));

        s_posCm = altSatI32((int64_t)s_posCm + predicted);
    }

    /*
     * iNav grows the EPE by (1 + dt) every estimator step.  At the 10 Hz task
     * rate a discrete step would outrun the correction and make the validity
     * flag flicker, so the growth is applied only while no correction source
     * is available; with a live sensor the updateEPE blend dominates.  This is
     * the recorded numeric reformulation of the same intent.
     */
    newEpv = s_epvCm;
    if (!gpsValid && !baroValid && newEpv <= ALT_EST_MAX_EPV_CM) {
        newEpv = altSatI32((int64_t)newEpv +
                           altDivRoundS64((int64_t)newEpv * dtMs, 1000));
    }

    if (gpsValid && baroValid) {
        baroWeight = altBaroWeight(gpsZCm, s_baroAltCm);
    }

    if (s_epvCm >= ALT_EST_MAX_EPV_CM) {
        if (gpsValid) {
            s_posCm = gpsZCm;
            s_velQ16 = gpsVelQ16;
            newEpv = ALT_EST_GPS_EPV_CM;
        } else if (baroValid) {
            s_posCm = s_baroAltCm;
            s_velQ16 = 0;
            newEpv = ALT_EST_BARO_EPV_CM;
        }
    }

    if (baroValid && baroWeight > 0) {
        int32_t altResidual = altMulWeight(s_baroAltCm - s_posCm, baroWeight);
        int32_t velResidual =
            altMulWeight(s_baroRateQ16 - s_velQ16, baroWeight);

        posCorr += altWeighPos(altResidual, ALT_EST_W_Z_BARO_P, dtMs);
        velCorr += altWeighVel(altResidual, ALT_EST_W_Z_BARO_P, dtMs);
        velCorr += altWeighVelQ16((q16_t)velResidual, ALT_EST_W_Z_BARO_V,
                                  dtMs);
        newEpv = altUpdateEpe(newEpv, dtMs, ALT_EST_BARO_EPV_CM,
                              ALT_EST_W_Z_BARO_P);
        correctOk = s_everArmed;
    }

    if (gpsValid) {
        int32_t gpsResidual = gpsZCm - s_posCm;
        int32_t gpsVelResidual = gpsVelQ16 - s_velQ16;

        posCorr += altWeighPos(gpsResidual, ALT_EST_W_Z_GPS_P, dtMs);
        velCorr += altWeighVel(gpsResidual, ALT_EST_W_Z_GPS_P, dtMs);
        velCorr += altWeighVelQ16((q16_t)gpsVelResidual, ALT_EST_W_Z_GPS_V,
                                  dtMs);
        newEpv = altUpdateEpe(newEpv, dtMs,
                              ALT_EST_GPS_EPV_CM > altAbsI32(gpsResidual)
                                  ? ALT_EST_GPS_EPV_CM
                                  : altAbsI32(gpsResidual),
                              ALT_EST_W_Z_GPS_P);
        correctOk = s_everArmed;
    }

    if (!correctOk || newEpv > ALT_EST_MAX_EPV_CM) {
        velCorr = altWeighVelQ16((q16_t)(-s_velQ16), ALT_EST_W_Z_RES_V, dtMs);
    }

    s_posCm = altSatI32((int64_t)s_posCm + posCorr);
    s_velQ16 = (q16_t)altSatI32((int64_t)s_velQ16 + velCorr);
    s_epvCm = newEpv;
    s_valid = s_epvCm < ALT_EST_MAX_EPV_CM;

    s_estimate.altitudeCm = s_posCm;
    s_estimate.climbCms = s_valid ? s_velQ16 : 0;
    s_estimate.epvCm = s_epvCm;
    s_estimate.valid = s_valid;

    if (s_valid) {
        positionSetAltitude(altSatI32((int64_t)s_posCm * 10),
                            (q16_t)altSatI32(-(int64_t)s_velQ16));
    }
}

const altEstimate_t *altEstimatorGet(void)
{
    return &s_estimate;
}

int32_t altEstimatorBaroAltitudeCm(void)
{
    /*
     * iNav baroGetLatestAltitude() returns the last computed altitude; it is
     * not zeroed when the estimator's 200 ms freshness gate expires.  Keep the
     * fresh/stale decision in altEstimatorBaroValid() for the fusion path.
     */
    if (!s_haveBaro || !s_haveBaroGround) {
        return 0;
    }
    return s_baroSensorAltCm;
}

bool altEstimatorBaroValid(void)
{
    return s_haveBaro &&
           (uint32_t)(platformMillis() - s_lastBaroUpdateMs) <=
               ALT_EST_BARO_TIMEOUT_MS;
}

q16_t altEstimatorClimbCms(void)
{
    return s_valid ? s_velQ16 : 0;
}

bool altEstimatorClimbValid(void)
{
    return s_valid;
}

q16_t altBaroClimbCms(void)
{
    return altEstimatorClimbCms();
}

bool altBaroClimbValid(void)
{
    return altEstimatorClimbValid();
}
