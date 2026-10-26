#include "compass_hmc5883l.h"

#include "fixed.h"
#include "hal_i2c.h"

#define HMC_REG_CONFIG_A 0x00U
#define HMC_REG_CONFIG_B 0x01U
#define HMC_REG_MODE     0x02U
#define HMC_REG_DATA     0x03U
#define HMC_REG_ID       0x0AU

bool hmc5883lMagDetect(magDev_t *mag)
{
    uint8_t id[HMC5883L_ID_LEN] = { 0U };

    if (mag == NULL) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, HMC_REG_ID, id, sizeof(id))) {
        return false;
    }
    mag->dev.whoAmI = id[0];
    mag->dev.whoAmIValid = true;
    if (id[0] != 'H' || id[1] != '4' || id[2] != '3') {
        return false;
    }

    mag->type = MAG_HMC5883L;
    mag->dev.sampleRateHz = 15U;
    mag->initFn = hmc5883lMagInit;
    mag->readFn = hmc5883lMagRead;
    mag->dev.healthy = false;
    return true;
}

bool hmc5883lMagInit(magDev_t *mag)
{
    uint8_t cfgA[2] = { HMC_REG_CONFIG_A, 0x70U };
    uint8_t cfgB[2] = { HMC_REG_CONFIG_B, 0x20U };
    uint8_t mode[2] = { HMC_REG_MODE, 0x00U };

    if (mag == NULL ||
        !halI2cWrite(mag->dev.busDev.address, cfgA, sizeof(cfgA)) ||
        !halI2cWrite(mag->dev.busDev.address, cfgB, sizeof(cfgB)) ||
        !halI2cWrite(mag->dev.busDev.address, mode, sizeof(mode))) {
        return false;
    }
    mag->dev.healthy = true;
    return true;
}

bool hmc5883lMagRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz)
{
    uint8_t buf[6];

    if (mag == NULL || mx == NULL || my == NULL || mz == NULL) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, HMC_REG_DATA, buf, sizeof(buf))) {
        return false;
    }

    int16_t x = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t z = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t y = (int16_t)((buf[4] << 8) | buf[5]);

    *mx = q15FromRat(x, 1417);
    *my = q15FromRat(y, 1417);
    *mz = q15FromRat(z, 1417);
    return true;
}
