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

typedef struct {
    q16_t kp;             /* Q16.16 */
    q16_t ki;             /* Q16.16 */
    q15_t accelLpf;       /* Q15 alpha, 0..32767 */
    q16_t integral[3];    /* bias, dps Q16.16 */
    q15_t accelFilt[3];   /* normalized g, Q15 */
} mahonyState_t;

/* kp = 32768, ki = 1311, accelLpf = 7282 are the V1 defaults. */
void mahonyInit(mahonyState_t *s, q16_t kp, q16_t ki, q15_t accelLpf);

/* dtUs outside 1..50000 leaves q and s untouched.  The hardware attitude path
 * still clamps to 10 ms; the wider limit serves the 10..25 ms HIL frame. */
void mahonyUpdate(mahonyState_t *s, const q15_t gyro[3],
                  const q15_t accel[3], uint32_t dtUs, quat_t *q);

/* Clears the integral and the accelerometer filter state; gains are kept. */
void mahonyReset(mahonyState_t *s);
