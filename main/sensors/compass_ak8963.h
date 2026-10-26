/*
 * S3 - AK8963 compass part driver (WHO_AM_I 0x00 = 0x48).
 *
 * Register map, fuse ROM sensitivity adjustment, measurement setup and read
 * order follow iNav drivers/compass/compass_ak8963.c. The part only answers at
 * 0x0C (compass_ak8963.c:42) when the MPU-9250 aux bus is routed to the
 * package pins; the caller
 * enables that before probing (see accgyro_mpu_common.h mpuSetI2cBypass()).
 * No I2C address lives in this file: it comes from mag->dev.busDev.
 */
#pragma once

#include "sensor_dev.h"

#define AK8963_WHO_AM_I 0x48U

bool ak8963MagDetect(magDev_t *mag);
bool ak8963MagInit(magDev_t *mag);
bool ak8963MagRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz);
