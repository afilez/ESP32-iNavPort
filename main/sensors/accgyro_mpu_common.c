/*
 * S1 - Shared MPU-family layer implementation.
 */
#include "accgyro_mpu_common.h"

#include "hal_i2c.h"
#include "platform.h"

extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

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

bool mpuConfigure(const busDevice_t *bus)
{
    uint8_t preBypass = 0U;
    uint8_t postBypass = 0U;

    if (!mpuRegisterWrite(bus, MPU_REG_PWR_MGMT_1, 0x01U) ||
        !mpuRegisterWrite(bus, MPU_REG_SMPLRT_DIV, 0x00U) ||
        !mpuRegisterWrite(bus, MPU_REG_CONFIG, 0x04U) ||
        !mpuRegisterWrite(bus, MPU_REG_GYRO_CONFIG, 0x18U) ||
        !mpuRegisterWrite(bus, MPU_REG_ACCEL_CONFIG, 0x18U)) {
        return false;
    }

    (void)mpuRegisterRead(bus, MPU_REG_INT_PIN_CFG, &preBypass, 1U);
    if (!mpuRegisterWrite(bus, MPU_REG_INT_PIN_CFG, MPU_INT_PIN_CFG_BYPASS_EN)) {
        return false;
    }
    (void)mpuRegisterRead(bus, MPU_REG_INT_PIN_CFG, &postBypass, 1U);
    if (fcLogPrintf != NULL) {
        fcLogPrintf("MPU6050 INT_PIN_CFG pre=0x%02X post=0x%02X\n",
                    (unsigned)preBypass, (unsigned)postBypass);
    }

    return true;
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
