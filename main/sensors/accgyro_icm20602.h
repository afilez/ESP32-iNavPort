/*
 * S1 - ICM-20602 part driver (WHO_AM_I 0x12).
 * Same register contract as the MPU-6500; kept as its own part file so the
 * init can diverge without a switch in a shared driver.
 */
#pragma once

#include "sensor_dev.h"

#define ICM20602_WHO_AM_I 0x12U

bool icm20602GyroDetect(gyroDev_t *gyro);
bool icm20602GyroInit(gyroDev_t *gyro);
bool icm20602GyroRead(gyroDev_t *gyro, imuSample_t *out);
