/*
 * S1 - MPU-9250 part driver.
 *
 * Detect/init follow iNav drivers/accgyro/accgyro_mpu9250.c:104-154. The
 * register map, WHO_AM_I (0x75) and the accel/gyro burst are shared with the
 * other MPU parts, so only the 9250-specific reset sequence lives here:
 *   - PWR_MGMT_1 bit 7 device reset, then signal path reset 0x07
 *     (accgyro_mpu9250.c:78-90)
 *   - wake with PWR_MGMT_1 = 0 before selecting the PLL clock
 *     (accgyro_mpu9250.c:88-95)
 * Everything after that (PLL clock, SMPLRT_DIV, DLPF, +-2000 dps, +-16 g,
 * INT_PIN_CFG bypass) is the shared mpuConfigure() sequence.
 */
#include "accgyro_mpu9250.h"

#include "accgyro_mpu_common.h"
#include "platform.h"

/* iNav drivers/accgyro/accgyro_mpu.h:111 MPU_RA_SIGNAL_PATH_RESET. */
#define MPU9250_REG_SIGNAL_PATH_RESET 0x68U
/* iNav drivers/accgyro/accgyro_mpu9250.c:82 BIT_H_RESET. */
#define MPU9250_PWR_RESET 0x80U
/* iNav drivers/accgyro/accgyro_mpu9250.c:84-86 BIT_GYRO | BIT_ACC | BIT_TEMP. */
#define MPU9250_SIGNAL_PATH_ALL 0x07U
/* iNav drivers/accgyro/accgyro_mpu9250.c:83 reset settle time. */
#define MPU9250_RESET_DELAY_MS 100U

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
    const busDevice_t *bus;

    if (gyro == NULL) {
        return false;
    }
    bus = &gyro->dev.busDev;

    if (!mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, MPU9250_PWR_RESET)) {
        return false;
    }
    platformDelayMs(MPU9250_RESET_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU9250_REG_SIGNAL_PATH_RESET,
                          MPU9250_SIGNAL_PATH_ALL)) {
        return false;
    }
    platformDelayMs(MPU9250_RESET_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, 0x00U)) {
        return false;
    }
    platformDelayMs(MPU9250_RESET_DELAY_MS);
    if (!mpuConfigure(bus)) {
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
