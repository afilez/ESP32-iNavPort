/*
 * S1 - Shared MPU-family layer implementation.
 */
#include "accgyro_mpu_common.h"

#include "hal_i2c.h"
#include "platform.h"

/* iNav driver constants: accgyro_mpu6500.c:79-108, accgyro_mpu9250.c:78-95. */
#define MPU6500_RESET_DELAY_MS 100U
#define MPU6500_STEP_DELAY_MS 15U
#define MPU6500_FINAL_DELAY_MS 100U
#define MPU9250_RESET_DELAY_MS 100U

#define MPU_PWR_RESET 0x80U
/* accgyro_mpu6050.c:85 MPU_CLK_SEL_PLLGYROZ. */
#define MPU6050_PWR_CLK_PLL_Z 0x03U
/* accgyro_mpu6500.c:90 / accgyro_mpu9250.c INV_CLK_PLL. */
#define MPU6500_PWR_CLK_PLL 0x01U

/* iNav mpuGyroConfigs: GYRO_LPF_20HZ at 500 Hz -> DLPF 0x04, divider 1. */
#define MPU_DLPF_20HZ 0x04U
#define MPU_SAMPLE_RATE_HZ 500U
/* accgyro_mpu.h:150-153, 170-173: full scale +-2000 dps and +-16 g. */
#define MPU_GYRO_FS_2000DPS 0x18U
#define MPU_ACCEL_FS_16G 0x18U
/* accgyro_mpu.h:111 MPU_RA_SIGNAL_PATH_RESET, accgyro_mpu6500.c:85 value. */
#define MPU_SIGNAL_PATH_RESET 0x68U
#define MPU_SIGNAL_PATH_ALL 0x07U

/*
 * Host test binaries that link the part drivers without a platform timer do
 * not define platformDelayMs(). Firmware platform.c supplies the strong
 * symbol, so this fallback is only reached in host builds. The MPU-9250 and
 * AK8963 reset/fuse sequences need it; the delay length is asserted by the
 * bench, not by the mock, so a no-op fallback is safe for the host tests.
 */
__attribute__((weak)) void platformDelayMs(uint32_t ms)
{
    (void)ms;
}

static bool busValid(const busDevice_t *bus)
{
    return bus != NULL && bus->type == SENSOR_BUS_I2C;
}

bool mpuRegisterWrite(const busDevice_t *bus, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };

    if (!busValid(bus)) {
        return false;
    }
    return halI2cWrite(bus->address, buf, sizeof(buf));
}

bool mpuRegisterRead(const busDevice_t *bus, uint8_t reg, uint8_t *data,
                     size_t len)
{
    if (!busValid(bus) || data == NULL || len == 0U) {
        return false;
    }
    return halI2cRead(bus->address, reg, data, len);
}

bool mpuWhoAmIRead(const busDevice_t *bus, uint8_t *whoAmI)
{
    return mpuRegisterRead(bus, MPU_REG_WHO_AM_I, whoAmI, 1U);
}

bool mpuSetI2cBypass(const busDevice_t *bus, bool enable)
{
    uint8_t cfg = 0U;

    if (!mpuRegisterRead(bus, MPU_REG_INT_PIN_CFG, &cfg, 1U)) {
        return false;
    }
    if (enable) {
        cfg |= MPU_INT_PIN_CFG_BYPASS_EN;
    } else {
        cfg &= (uint8_t)~MPU_INT_PIN_CFG_BYPASS_EN;
    }
    return mpuRegisterWrite(bus, MPU_REG_INT_PIN_CFG, cfg);
}

static uint8_t sampleRateDivider(uint8_t dlpfCfg)
{
    uint32_t outputHz = ((dlpfCfg & 0x07U) == 0x07U) ? 8000U : 1000U;

    if (outputHz <= MPU_SAMPLE_RATE_HZ) {
        return 0U;
    }
    return (uint8_t)(outputHz / MPU_SAMPLE_RATE_HZ - 1U);
}

static bool finishPartInit(bool ok)
{
    if (!halI2cSetSpeed(MPU_FAST_SPEED_HZ)) {
        return false;
    }
    return ok;
}

static bool initMpu6050Device(const busDevice_t *bus)
{
    uint8_t divider = sampleRateDivider(MPU_DLPF_20HZ);

    if (!halI2cSetSpeed(MPU_INIT_SPEED_HZ) ||
        !mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, MPU_PWR_RESET)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU6050_RESET_SETTLE_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, MPU6050_PWR_CLK_PLL_Z) ||
        !mpuRegisterWrite(bus, MPU_REG_SMPLRT_DIV, divider) ||
        !mpuRegisterWrite(bus, MPU_REG_CONFIG, MPU_DLPF_20HZ) ||
        !mpuRegisterWrite(bus, MPU_REG_GYRO_CONFIG, MPU_GYRO_FS_2000DPS) ||
        !mpuRegisterWrite(bus, MPU_REG_ACCEL_CONFIG, MPU_ACCEL_FS_16G) ||
        !mpuRegisterWrite(bus, MPU_REG_INT_PIN_CFG, MPU_INT_PIN_CFG_BYPASS_EN)) {
        return finishPartInit(false);
    }
    return finishPartInit(true);
}

/* iNav serves the MPU6500 and the ICM20602 with the same sequence
 * (accgyro_mpu6500.c:105-145); the type still selects a distinct entry point
 * so an ICM20602-only register change has a seam. */
static bool initMpu6500Family(const busDevice_t *bus, uint8_t clock)
{
    uint8_t divider = sampleRateDivider(MPU_DLPF_20HZ);

    if (!halI2cSetSpeed(MPU_INIT_SPEED_HZ) ||
        !mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, MPU_PWR_RESET)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU6500_RESET_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_SIGNAL_PATH_RESET, MPU_SIGNAL_PATH_ALL)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU6500_RESET_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, 0x00U)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU6500_RESET_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, clock)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU6500_STEP_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_GYRO_CONFIG, MPU_GYRO_FS_2000DPS)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU6500_STEP_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_ACCEL_CONFIG, MPU_ACCEL_FS_16G)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU6500_STEP_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_CONFIG, MPU_DLPF_20HZ)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU6500_STEP_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_SMPLRT_DIV, divider)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU6500_FINAL_DELAY_MS);
    return finishPartInit(true);
}

static bool initMpu9250Device(const busDevice_t *bus)
{
    uint8_t divider = sampleRateDivider(MPU_DLPF_20HZ);

    if (!halI2cSetSpeed(MPU_INIT_SPEED_HZ) ||
        !mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, MPU_PWR_RESET)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU9250_RESET_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_SIGNAL_PATH_RESET, MPU_SIGNAL_PATH_ALL)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU9250_RESET_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, 0x00U)) {
        return finishPartInit(false);
    }
    platformDelayMs(MPU9250_RESET_DELAY_MS);
    if (!mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, MPU6500_PWR_CLK_PLL) ||
        !mpuRegisterWrite(bus, MPU_REG_SMPLRT_DIV, divider) ||
        !mpuRegisterWrite(bus, MPU_REG_CONFIG, MPU_DLPF_20HZ) ||
        !mpuRegisterWrite(bus, MPU_REG_GYRO_CONFIG, MPU_GYRO_FS_2000DPS) ||
        !mpuRegisterWrite(bus, MPU_REG_ACCEL_CONFIG, MPU_ACCEL_FS_16G) ||
        !mpuRegisterWrite(bus, MPU_REG_INT_PIN_CFG, MPU_INT_PIN_CFG_BYPASS_EN)) {
        return finishPartInit(false);
    }
    return finishPartInit(true);
}

bool mpuPartInit(const busDevice_t *bus, imuType_t type)
{
    if (bus == NULL || bus->type != SENSOR_BUS_I2C) {
        return false;
    }

    switch (type) {
    case IMU_TYPE_MPU6050:
        return initMpu6050Device(bus);
    case IMU_TYPE_MPU6500:
        return initMpu6500Family(bus, MPU6500_PWR_CLK_PLL);
    case IMU_TYPE_ICM20602:
        return initMpu6500Family(bus, MPU6500_PWR_CLK_PLL);
    case IMU_TYPE_MPU9250:
        return initMpu9250Device(bus);
    default:
        return false;
    }
}

bool mpuReadSample(const busDevice_t *bus, imuSample_t *out)
{
    uint8_t buf[14];
    imuSample_t sample;
    int16_t rawTemp;

    if (out == NULL) {
        return false;
    }
    if (!mpuRegisterRead(bus, MPU_REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
        return false;
    }

    sample.ax = (int16_t)((buf[0] << 8) | buf[1]);
    sample.ay = (int16_t)((buf[2] << 8) | buf[3]);
    sample.az = (int16_t)((buf[4] << 8) | buf[5]);
    rawTemp = (int16_t)((buf[6] << 8) | buf[7]);
    sample.gx = (int16_t)((buf[8] << 8) | buf[9]);
    sample.gy = (int16_t)((buf[10] << 8) | buf[11]);
    sample.gz = (int16_t)((buf[12] << 8) | buf[13]);
    sample.tempCentiC = (int16_t)(((int32_t)rawTemp * 100 + 170) / 340 + 3653);
    sample.timestampMs = platformMillis();

    *out = sample;
    return true;
}
