/*
 * Barometer service.
 *
 * Port of iNav 8.0 sensors/barometer.c.  The part driver publishes one raw
 * sample per conversion; this service owns the ground zero calibration and the
 * single International Standard Atmosphere pressure -> altitude conversion.
 * `baroGetLatestAltitude()` is the ground-relative altitude in centimetres,
 * positive up, and is the exact MSP_ALTITUDE third-u32 source
 * (iNav fc_msp.c:633-639).
 *
 * iNav reference:
 *   - sensors/barometer.c:253-333 baroUpdate(), baroCalculateAltitude(),
 *     baroStartCalibration(), baroGetLatestAltitude();
 *   - baroGroundPressure / baroGroundAltitude hold the calibration.
 *
 * Deliberate deviation: the calibration window is a plain 2000 ms average with
 * no standard-deviation rejection.  The part drivers already discard failed
 * conversions, and this tree has no zeroCalibration helper.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "bmp180.h"

/* iNav pressureToAltitude(): (1 - (p / 101325) ^ 0.190295) * 4433000 cm. */
#define BARO_STANDARD_PRESSURE_PA 101325.0f
#define BARO_ALTITUDE_EXPONENT    0.190295f
#define BARO_ALTITUDE_SCALE_CM    4433000.0f

/* iNav CALIBRATING_BARO_TIME_MS (sensors/sensors.h:42). */
#define BARO_CALIBRATION_WINDOW_MS 2000U

/* Feed the latest raw driver sample.  Called by sensorBus after each new
 * conversion, and for HIL samples when the bus returns an injected sample. */
void baroUpdate(const baroSample_t *sample);

/* Start the ground zero calibration window (iNav fc_init.c:1284). */
void baroStartCalibration(void);

/* True once the window has produced baroGroundPressure/baroGroundAltitude. */
bool baroIsCalibrationComplete(void);

/* Advance the calibration or recompute the ground-relative altitude; returns
 * the same value as baroGetLatestAltitude(). */
int32_t baroCalculateAltitude(void);

/* Latest ground-relative altitude in centimetres, positive up.  Retains the
 * last computed value when samples stop, like iNav's baro.BaroAlt. */
int32_t baroGetLatestAltitude(void);

/* Timestamp of the latest raw sample; the estimator fusion path uses it for
 * the 200 ms freshness gate only. */
uint32_t baroGetLatestSampleTimeMs(void);

/* True when at least one valid raw sample has been fed. */
bool baroIsHealthy(void);
