/*
 * Barometric pressure to altitude conversion.
 *
 * iNav barometer.c:291-298 uses the International Standard Atmosphere
 * relation pressureToAltitude(pressure) =
 *   (1 - (pressure / 101325) ^ 0.190295) * 4433000 cm
 * and MSP_ALTITUDE exports the centimetres from baroGetLatestAltitude()
 * (fc_msp.c:634-643).  The OSD renders the same relation in metres.  Keeping
 * the formula in one place prevents the two consumers from drifting.
 */
#pragma once

#include <math.h>
#include <stdint.h>

#include "bmp180.h"

#define BARO_STANDARD_PRESSURE_PA 101325.0f
#define BARO_ALTITUDE_EXPONENT    0.190295f
#define BARO_ALTITUDE_SCALE_CM    4433000.0f

/* Absolute ISA altitude in centimetres.  A pressure of 101325 Pa maps to 0;
 * pressure above standard maps to a negative altitude.  Invalid non-positive
 * pressure maps to 0 (the caller has no valid sample). */
static inline int32_t baroPressureToAltitudeCm(int32_t pressurePa)
{
    float ratio;

    if (pressurePa <= 0) {
        return 0;
    }
    ratio = (float)pressurePa / BARO_STANDARD_PRESSURE_PA;
    return (int32_t)(BARO_ALTITUDE_SCALE_CM *
                     (1.0f - powf(ratio, BARO_ALTITUDE_EXPONENT)));
}

/* Read a sample's pressure field; NULL or an invalid pressure maps to 0. */
static inline int32_t baroSampleAltitudeCm(const baroSample_t *sample)
{
    if (sample == NULL) {
        return 0;
    }
    return baroPressureToAltitudeCm(sample->pressurePa);
}
