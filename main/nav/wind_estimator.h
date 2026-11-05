/*
 * P11 - wind estimator inputs.
 *
 * Provenance: iNav 8.0 src/main/flight/wind_estimator.c:93-130 reads
 * gpsSol.velNED[] with the validVelNE/validVelD flags and the fused
 * HeadVecEFFiltered (flight/imu.c:109,640-642).  This firmware has no GNSS
 * velocity vector from the NMEA parser, so the horizontal components are
 * projected from speedCms/courseCdeg exactly like N3 does; the vertical
 * component is passed through only when the driver supplied it, never
 * synthesised.  The fuselage direction is the yaw unit vector.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "attitude/attitude.h"
#include "fixed.h"
#include "nav/nmea.h"

typedef struct {
    q16_t velNE[2];   /* north, east, cm/s Q16.16 */
    q16_t velD;       /* down, cm/s Q16.16 */
    bool  validVelNE;
    bool  validVelD;
    q16_t fuselage[3]; /* earth-frame nose direction, Q16.16 unit vector */
} windEstimatorInputs_t;

/* Fill the estimator inputs from one fix and the current attitude.  A NULL
 * fix yields all-invalid inputs.  A fix without validVelNE is projected from
 * its speed/course; a fix without validVelD leaves velD invalid and zero. */
void windEstimatorInputsFromFix(const gnssFix_t *fix,
                                const attitudeSnapshot_t *attitude,
                                windEstimatorInputs_t *out);
