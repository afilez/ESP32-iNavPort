/*
 * N3 - GPS fix estimator producer.
 *
 * Ports iNav 8.0 io/gps.c:226-349 (canEstimateGPSFix/updateEstimatedGPSFix)
 * and gps.c:430-444 (timeout estimate).  The GNSS solution pipeline owns the
 * published fix and calls this module after the measured copy; the estimator
 * only decides whether the published solution is measured or synthesized.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "nav/nmea.h"

/* iNav io/gps.c:226-242. */
bool canEstimateGPSFix(void);

/*
 * Pass a measured solution through, or synthesize a 3D fix when a real fix is
 * absent and canEstimateGPSFix() is true.  Returns true when the solution was
 * synthesized (numSat == 99 sentinel).  nowMs is the caller's platform time.
 */
bool updateEstimatedGPSFix(gnssFix_t *fix, uint32_t nowMs);

/* Clear the estimator baseline (boot and host tests). */
void gpsFixEstimatorReset(void);
