/*
 * M3 - Mahony complementary filter.
 *
 * Corrects roll and pitch from the accelerometer while integrating the gyro.
 * Yaw is intentionally free; the z error and the z integral are not used.
 *
 * Inputs use the Q15 ratios from 02-coordinate-and-units.md:
 *   gyro[i]  = dps / GYRO_FS_DPS
 *   accel[i] = g / ACCEL_FS_G
 * The filter normalises the accelerometer to a unit gravity direction before
 * the low pass, so accelFilt holds a unit vector in Q15.
 *
 * All arithmetic goes through F1 (main/math/fixed.h).
 */
#pragma once

#include <stdint.h>

#include "fixed.h"
#include "quat.h"

#define MAHONY_INTEGRAL_LIMIT_DPS 5

/*
 * iNav 8.0 defaults (fc/settings.yaml: ahrs_dcm_kp_mag = 2000, ahrs_dcm_ki_mag
 * = 50, both /10000).  The proportional gain is 0.20 rad/s per unit error,
 * converted to this filter's gyro Q15 ratio:
 *   round(0.20 * 180/pi / GYRO_FS_DPS * 2 * 65536) = 376 for 2000 dps.
 * The integral term is 0.005 rad/s^2 -> 0.005 * 180/pi dps/s in Q16.16 = 18775.
 * The factor of two is the same convention as the accelerometer ki path.
 */
#define MAHONY_MAG_KP_Q16 376
#define MAHONY_MAG_KI_Q16 18775
/*
 * iNav anti-windup for the magnetic drift estimate: 2 deg * (dcm_kp_acc +
 * dcm_kp_mag) / 2 = 0.4 deg/s, in Q16.16 dps.  The accelerometer integral
 * keeps the existing MAHONY_INTEGRAL_LIMIT_DPS.
 */
#define MAHONY_MAG_INTEGRAL_LIMIT_Q16 26214

typedef struct {
    q16_t kp;             /* Q16.16 */
    q16_t ki;             /* Q16.16 */
    q15_t accelLpf;       /* Q15 alpha, 0..32767 */
    q16_t integral[3];    /* bias, dps Q16.16 */
    q16_t magIntegral[3]; /* iNav mag drift, dps Q16.16 */
    q15_t accelFilt[3];   /* normalized g, Q15 */
    q15_t magNorthX;      /* corrected magnetic north, earth-frame Q15 */
    q15_t magNorthY;
} mahonyState_t;

/* kp = 32768, ki = 1311, accelLpf = 7282 are the V1 defaults. */
void mahonyInit(mahonyState_t *s, q16_t kp, q16_t ki, q15_t accelLpf);

/* iNav compassConfig()->mag_declination, centi-degrees.  The corrected north
 * reference is (cos(-declination), sin(-declination), 0). */
void mahonySetMagDeclination(mahonyState_t *s, int32_t declinationCdeg);

/* dtUs outside 1..50000 leaves q and s untouched.  The hardware attitude path
 * still clamps to 10 ms; the wider limit serves the 10..25 ms HIL frame. */
void mahonyUpdate(mahonyState_t *s, const q15_t gyro[3],
                  const q15_t accel[3], uint32_t dtUs, quat_t *q);

/*
 * Same as mahonyUpdate() with an optional iNav normalized body-frame
 * magnetometer vector ((raw-zero)*1024/gain, int32).  NULL, an all-zero
 * vector or a vector with no horizontal earth-frame component performs no
 * magnetic correction.  The q15 attitude/quaternion paths are unchanged.
 */
void mahonyUpdateWithMag(mahonyState_t *s, const q15_t gyro[3],
                         const q15_t accel[3], const int32_t mag[3],
                         uint32_t dtUs, quat_t *q);

/* Clears the integral and the accelerometer filter state; gains are kept. */
void mahonyReset(mahonyState_t *s);
