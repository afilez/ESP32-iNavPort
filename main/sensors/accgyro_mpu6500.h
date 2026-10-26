/*
 * S1 - MPU-6500 part driver (WHO_AM_I 0x70).
 * Mirrors iNav drivers/accgyro/accgyro_mpu6500.c:67-100.
 */
#pragma once

#include "sensor_dev.h"

#define MPU6500_WHO_AM_I 0x70U

bool mpu6500GyroDetect(gyroDev_t *gyro);
bool mpu6500GyroInit(gyroDev_t *gyro);
bool mpu6500GyroRead(gyroDev_t *gyro, imuSample_t *out);
