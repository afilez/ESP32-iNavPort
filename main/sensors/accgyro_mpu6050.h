/*
 * S1 - MPU-6050 part driver (WHO_AM_I 0x68).
 * Detect/init follows iNav drivers/accgyro/accgyro_mpu6050.c:64-112.
 */
#pragma once

#include "sensor_dev.h"

#define MPU6050_WHO_AM_I 0x68U

bool mpu6050GyroDetect(gyroDev_t *gyro);
bool mpu6050GyroInit(gyroDev_t *gyro);
bool mpu6050GyroRead(gyroDev_t *gyro, imuSample_t *out);
