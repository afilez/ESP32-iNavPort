/*
 * S1 - MPU-9250 part driver.
 *
 * Detect/init follow iNav drivers/accgyro/accgyro_mpu9250.c:104-154. The
 * register map, WHO_AM_I (0x75) and the accel/gyro burst are shared with the
 * other MPU parts, so only detection lives here; the reset/signal-path
 * prologue and the configuration writes are the shared mpuPartInit() sequence
 * (accgyro_mpu_common.c), selected by IMU_TYPE_MPU9250.
 */
#include "accgyro_mpu9250.h"

#include "accgyro_mpu_common.h"

bool mpu9250GyroDetect(gyroDev_t *gyro)
{
    uint8_t id = 0U;

    if (gyro == NULL) {
        return false;
    }
    if (!mpuWhoAmIRead(&gyro->dev.busDev, &id)) {
        return false;
    }
    gyro->dev.whoAmI = id;
    gyro->dev.whoAmIValid = true;
    if (id != MPU9250_WHO_AM_I && id != MPU9255_WHO_AM_I) {
        return false;
    }

    gyro->type = IMU_TYPE_MPU9250;
    gyro->dev.sampleRateHz = 500U;
    gyro->initFn = mpu9250GyroInit;
    gyro->readFn = mpu9250GyroRead;
    gyro->dev.healthy = false;
    return true;
}

bool mpu9250GyroInit(gyroDev_t *gyro)
{
    if (gyro == NULL ||
        !mpuPartInit(&gyro->dev.busDev, IMU_TYPE_MPU9250)) {
        return false;
    }

    gyro->dev.healthy = true;
    return true;
}

bool mpu9250GyroRead(gyroDev_t *gyro, imuSample_t *out)
{
    if (gyro == NULL || out == NULL || !gyro->dev.healthy) {
        return false;
    }
    if (!mpuReadSample(&gyro->dev.busDev, out)) {
        gyro->dev.errors++;
        return false;
    }
    return true;
}
