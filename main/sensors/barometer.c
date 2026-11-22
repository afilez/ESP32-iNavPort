/*
 * Barometer service.  See barometer.h for the iNav ownership and deviations.
 */
#include "barometer.h"

#include <math.h>
#include <stddef.h>

#include "config/param.h"
#include "platform.h"

extern bool paramGet(const char *name, int32_t *value)
    __attribute__((weak));

typedef enum {
    BARO_CALIBRATION_IDLE = 0,
    BARO_CALIBRATION_IN_PROGRESS,
    BARO_CALIBRATION_DONE
} baroCalibrationState_t;

static float s_pressurePa;
static bool s_healthy;
static uint32_t s_sampleTimeMs;

static baroCalibrationState_t s_calibrationState;
static uint32_t s_calibrationStartMs;
static uint32_t s_calibrationSamples;
static float s_calibrationPressureSum;
static float s_calibrationMean;
static float s_calibrationM2;
static float s_calibrationStdDevLimitPa;

/* iNav baroGroundPressure / baroGroundAltitude, sensors/barometer.c:67-69. */
static float s_groundPressurePa = BARO_STANDARD_PRESSURE_PA;
static int32_t s_groundAltitudeCm;
static int32_t s_altitudeCm;

static int32_t pressureToAltitudeCm(float pressurePa)
{
    return (int32_t)(BARO_ALTITUDE_SCALE_CM *
                     (1.0f - powf(pressurePa / BARO_STANDARD_PRESSURE_PA,
                                  BARO_ALTITUDE_EXPONENT)));
}

void baroUpdate(const baroSample_t *sample)
{
    if (sample == NULL || sample->pressurePa <= 0) {
        return;
    }

    s_pressurePa = (float)sample->pressurePa;
    s_sampleTimeMs = sample->timestampMs;
    s_healthy = true;
}

void baroStartCalibration(void)
{
    int32_t toleranceCm = 150;

    if (paramGet != NULL) {
        (void)paramGet("baro_cal_tolerance", &toleranceCm);
    }
    s_calibrationStdDevLimitPa =
        BARO_STANDARD_PRESSURE_PA -
        powf(1.0f - ((float)toleranceCm / BARO_ALTITUDE_SCALE_CM),
             5.254999f) *
            BARO_STANDARD_PRESSURE_PA;
    s_calibrationState = BARO_CALIBRATION_IN_PROGRESS;
    s_calibrationStartMs = 0U;
    s_calibrationSamples = 0U;
    s_calibrationPressureSum = 0.0f;
    s_calibrationMean = 0.0f;
    s_calibrationM2 = 0.0f;
    s_altitudeCm = 0;
}

bool baroIsCalibrationComplete(void)
{
    return s_calibrationState == BARO_CALIBRATION_DONE;
}

int32_t baroCalculateAltitude(void)
{
    if (!s_healthy) {
        return s_altitudeCm;
    }

    switch (s_calibrationState) {
    case BARO_CALIBRATION_IN_PROGRESS: {
        uint32_t nowMs = platformMillis();

        /* iNav zeroCalibrationAddValueS() starts the window on the first
         * sample so acquisition latency is not counted. */
        if (s_calibrationSamples == 0U && s_calibrationStartMs == 0U) {
            s_calibrationStartMs = nowMs;
        }
        s_calibrationPressureSum += s_pressurePa;
        {
            float delta = s_pressurePa - s_calibrationMean;

            s_calibrationMean += delta / (float)(s_calibrationSamples + 1U);
            s_calibrationM2 += delta * (s_pressurePa - s_calibrationMean);
        }
        s_calibrationSamples++;

        if ((uint32_t)(nowMs - s_calibrationStartMs) >
            BARO_CALIBRATION_WINDOW_MS) {
            float variance = s_calibrationSamples > 1U
                                 ? s_calibrationM2 /
                                       (float)(s_calibrationSamples - 1U)
                                 : 0.0f;

            if (sqrtf(variance) > s_calibrationStdDevLimitPa) {
                s_calibrationStartMs = nowMs;
                s_calibrationSamples = 0U;
                s_calibrationPressureSum = 0.0f;
                s_calibrationMean = 0.0f;
                s_calibrationM2 = 0.0f;
            } else {
                s_groundPressurePa = s_calibrationPressureSum /
                                     (float)s_calibrationSamples;
                s_groundAltitudeCm = pressureToAltitudeCm(s_groundPressurePa);
                s_calibrationState = BARO_CALIBRATION_DONE;
                s_altitudeCm = 0;
            }
        } else {
            /* iNav keeps baro.BaroAlt at zero while calibrating. */
            s_altitudeCm = 0;
        }
        break;
    }

    case BARO_CALIBRATION_DONE:
        /* iNav baroCalculateAltitude(): ground-relative, positive up. */
        s_altitudeCm = pressureToAltitudeCm(s_pressurePa) - s_groundAltitudeCm;
        break;

    case BARO_CALIBRATION_IDLE:
    default:
        s_altitudeCm = 0;
        break;
    }

    return s_altitudeCm;
}

int32_t baroGetLatestAltitude(void)
{
    return s_altitudeCm;
}

uint32_t baroGetLatestSampleTimeMs(void)
{
    return s_sampleTimeMs;
}

bool baroIsHealthy(void)
{
    return s_healthy;
}
