/*
 * Z-axis altitude estimator.
 *
 * Port of the vertical part of iNav 8.0 navigation/navigation_pos_estimator.c
 * (estimationPredict Z, estimationCalculateCorrection_Z, updateEPE and the
 * publication through updateActualAltitudeAndClimbRate).
 *
 * The barometric input is the barometer service altitude:
 * baroGetLatestAltitude() (sensors/barometer.c), exactly as
 * updatePositionEstimator_BaroTopic() consumes baroCalculateAltitude().  The
 * service owns ground calibration and the ISA conversion; this estimator only
 * applies the iNav FIRST_ARM reference and computes the baro altitude rate.
 * The estimate is positive up, centimetres above home.  It fuses the
 * ground-relative barometric altitude with the GNSS altitude and is the single
 * published altitude for NAV targets, the fixed-wing altitude loop,
 * MSP_ALTITUDE, OSD and IBUS telemetry.
 *
 * Deviations from iNav, all recorded in docs/fc/altitude-z-estimator-gap.md:
 *   - no IMU vertical acceleration term (this tree exposes no earth-frame
 *     acceleration), so the prediction integrates velocity only;
 *   - no accelerometer bias correction and no accelerometer weight;
 *   - no surface (rangefinder) / air-cushion term (no surface sensor);
 *   - the GNSS EPV is the iNav default 500 cm (the fix carries no EPE).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"

typedef struct {
    int32_t altitudeCm; /* fused Z, positive up, cm above home */
    q16_t climbCms;     /* fused vertical speed, positive up, Q16.16 cm/s */
    int32_t epvCm;      /* EPV-equivalent vertical uncertainty, cm */
    bool valid;         /* epvCm is below the configured maximum */
} altEstimate_t;

void altEstimatorReset(void);

/*
 * One estimator step.  The GNSS input is read from the raw fields of the
 * current N3 position; the barometric input is baroGetLatestAltitude().
 * `nowMs` is the local monotonic clock and drives the freshness checks and
 * the integration step.
 */
void altEstimatorUpdate(uint32_t nowMs);

const altEstimate_t *altEstimatorGet(void);

/* Estimator fusion freshness only; the last altitude stays available through
 * baroGetLatestAltitude() after this turns false. */
bool altEstimatorBaroValid(void);

/* Fused vertical speed in the same units as the published estimate. */
q16_t altEstimatorClimbCms(void);
bool altEstimatorClimbValid(void);

/* Compatibility names consumed by the emergency controller and level trim. */
q16_t altBaroClimbCms(void);
bool altBaroClimbValid(void);
