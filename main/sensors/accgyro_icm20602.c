#include "accgyro_icm20602.h"

#include "accgyro_mpu_common.h"

bool icm20602GyroDetect(gyroDev_t *gyro)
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
    if (id != ICM20602_WHO_AM_I) {
        return false;
    }

    gyro->type = IMU_TYPE_ICM20602;
    gyro->dev.sampleRateHz = 500U;
    gyro->initFn = icm20602GyroInit;
    gyro->readFn = icm20602GyroRead;
    gyro->dev.healthy = false;
    return true;
}

bool icm20602GyroInit(gyroDev_t *gyro)
{
    if (gyro == NULL ||
        !mpuPartInit(&gyro->dev.busDev, IMU_TYPE_ICM20602)) {
        return false;
    }
    gyro->dev.healthy = true;
    return true;
}

bool icm20602GyroRead(gyroDev_t *gyro, imuSample_t *out)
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
