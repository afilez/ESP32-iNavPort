/*
 * M4 - Attitude service.
 *
 * Runs the Mahony filter on IMU samples and publishes a seqlock-protected
 * snapshot for control, MSP and telemetry.
 *
 * Units follow docs/fc/02-coordinate-and-units.md: angles are int32
 * centidegrees, the quaternion is Q1.30, and timestamps are milliseconds.
 *
 * Contract: docs/fc/components/m4-attitude-service.md section 3.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"
#include "quat.h"

typedef struct {
    int32_t rollCentideg;
    int32_t pitchCentideg;
    int32_t yawCentideg;
    quat_t  q;
    uint32_t timestampMs;
    bool    valid;
} attitudeSnapshot_t;

/* Initialise gains, filter state and the first snapshot. Returns false when
 * the sensor bus reports no IMU; the getter still works and reports
 * valid = false. */
bool attitudeInit(void);

/* One attitude step: consume the latest S4 IMU sample, Mahony update,
 * normalise, Euler, publish. Never accesses I2C, never prints. An unchanged
 * sample is published for validity but not integrated or deadline-counted. */
void attitudeUpdate(void);

/* Consistent copy of the latest snapshot. Returns false for a NULL output or
 * before attitudeInit. */
bool attitudeGetSnapshot(attitudeSnapshot_t *out);

/* Number of updates whose measured duration exceeded the 2 ms deadline. */
uint32_t attitudeMissedDeadlines(void);

/* Number of times a runtime parameter change retuned the M5 gyro notch.  A
 * retune resets only the analysis state, never the attitude quaternion. */
uint32_t attitudeGyroFilterRetunes(void);

/* Apply calibration results once before the loop starts. Gyro bias is Q16.16
 * dps, accel offset is Q16.16 g, accel scale is Q15 (1.0 ~= 32767). */
void attitudeApplyCalibration(const q16_t gyroBias[3],
                              const q16_t accelOffset[3],
                              const q15_t accelScale[3]);
