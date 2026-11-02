#include "accgyro_mpu6500.h"

#include "accgyro_mpu_common.h"

bool mpu6500GyroDetect(gyroDev_t *gyro)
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
    if (id != MPU6500_WHO_AM_I) {
        return false;
    }

    gyro->type = IMU_TYPE_MPU6500;
    gyro->dev.sampleRateHz = 500U;
    gyro->initFn = mpu6500GyroInit;
    gyro->readFn = mpu6500GyroRead;
    gyro->dev.healthy = false;
    return true;
}

bool mpu6500GyroInit(gyroDev_t *gyro)
{
    if (gyro == NULL ||
        !mpuPartInit(&gyro->dev.busDev, IMU_TYPE_MPU6500)) {
        return false;
    }
    gyro->dev.healthy = true;
    return true;
}

bool mpu6500GyroRead(gyroDev_t *gyro, imuSample_t *out)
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
