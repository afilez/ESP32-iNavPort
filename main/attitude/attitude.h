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
#include "sensors/mag.h"
#include "sensors/mpu6050.h"

typedef struct {
    int32_t rollCentideg;
    int32_t pitchCentideg;
    int32_t yawCentideg;
    quat_t  q;
    uint32_t timestampMs;
    bool    valid;
} attitudeSnapshot_t;

/*
 * Published Euler contract: iNav internal Euler.
 *
 * Body frame X forward, Y left, Z up (right-handed).  roll is positive
 * right-wing-down, pitch is positive nose-down, yaw is the compass heading
 * (clockwise positive) in 0..35999 centidegrees.  This matches iNav
 * flight/imu.c:566-568 and the -yaw half-angle in
 * imuComputeQuaternionFromRPY() (imu.c:244-245).  The quaternion in
 * attitudeSnapshot_t.q stays the internal estimator quaternion; no frame
 * reflection or extra sign flip is applied when publishing the Euler fields.
 */
static inline int32_t attitudePitchToInavCdeg(int32_t inavCdeg)
{
    return inavCdeg;
}

static inline int32_t attitudePitchFromInavCdeg(int32_t inavCdeg)
{
    return inavCdeg;
}

/* Initialise gains, filter state and the first snapshot. Returns false when
 * the sensor bus reports no IMU; the getter still works and reports
 * valid = false. */
bool attitudeInit(void);

/* One attitude step: consume the latest S4 IMU sample, Mahony update,
 * normalise, Euler, publish. The calibrated body magnetometer sample, when
 * present and non-zero, is fed to Mahony as an iNav-style yaw correction.
 * Never accesses I2C, never prints. An unchanged sample is published for
 * validity but not integrated or deadline-counted. */
void attitudeUpdate(void);

/* Consistent copy of the latest snapshot. Returns false for a NULL output or
 * before attitudeInit. */
bool attitudeGetSnapshot(attitudeSnapshot_t *out);

/* Body-frame IMU sample handed to the last Mahony update: gyro bias, accel
 * calibration and board rotation applied (HIL samples stay direct), matching
 * iNav's post-alignment gyroADCf / accADCf (sensors/gyro.c:476-483). Returns
 * false for a NULL output or before the first prepared sample. */
bool attitudeGetPreparedImu(imuSample_t *out);

/* iNav 8.0 flight/imu.c:881-884 isImuHeadingValid(): a detected compass with
 * a stored non-neutral calibration.  iNav derives STATE(COMPASS_CALIBRATED)
 * from the zero/gain values in sensors/compass.c:369-381, so the local
 * magCalibLoadParams().valid test is the same predicate; sensorBusHealth()
 * supplies the sensors(SENSOR_MAG) term.  The other iNav term,
 * gpsHeadingInitialized (imu.c:742-768), has no local producer because this
 * Mahony service has no GPS course-over-ground yaw correction.  Consumers
 * that need an earth-frame acceleration vector gate on this, matching
 * navigation_pos_estimator.c:461-477. */
bool attitudeHeadingValid(void);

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
