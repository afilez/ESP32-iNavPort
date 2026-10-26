/*
 * T4 - attitude and position reference (documented section 3 interface).
 *
 * Test-only. Never linked into firmware. The reference uses the same axis and
 * sign conventions as the fixed-point modules; differences come from
 * arithmetic, not tuning.
 */
#pragma once

#include <stdbool.h>

#include "../spec/mocks/float_ref.h"
#include "sensors/mpu6050.h"

typedef struct {
    double q[4];
    double integral[3];
    double accelFilt[3];
} attitudeRef_t;

void attitudeRefInit(attitudeRef_t *r);
void attitudeRefUpdate(attitudeRef_t *r, const imuSample_t *imu, double dt);
void attitudeRefEuler(const attitudeRef_t *r, double *roll, double *pitch,
                      double *yaw);

void positionRefInit(double originLatE7, double originLonE7);
void positionRefReset(void);
void positionRefUpdate(double latE7, double lonE7, double *northM,
                       double *eastM);
