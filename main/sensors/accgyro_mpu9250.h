/*
 * S1 - MPU-9250 part driver (WHO_AM_I 0x71).
 *
 * iNav defines 0x71 (MPU9250) and 0x73 (MPU9255) at
 * drivers/accgyro/accgyro_mpu.h:22-24 and accepts both in one detector because
 * the register map and init sequence are the same
 * (drivers/accgyro/accgyro_mpu9250.c:104-118). This driver does the same and
 * reports both as MPU9250; the id is kept in sensorDev_t.whoAmI.
 */
#pragma once

#include "sensor_dev.h"

#define MPU9250_WHO_AM_I 0x71U
#define MPU9255_WHO_AM_I 0x73U

bool mpu9250GyroDetect(gyroDev_t *gyro);
bool mpu9250GyroInit(gyroDev_t *gyro);
bool mpu9250GyroRead(gyroDev_t *gyro, imuSample_t *out);
