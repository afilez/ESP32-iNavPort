#include "compass_qmc5883l.h"

#include "fixed.h"
#include "hal_i2c.h"

#define QMC_REG_DATA  0x00U
#define QMC_REG_CTRL1 0x09U
#define QMC_REG_CTRL2 0x0AU
#define QMC_REG_ID    0x0DU

bool qmc5883lMagDetect(magDev_t *mag)
{
    uint8_t id = 0U;

    if (mag == NULL) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, QMC_REG_ID, &id, 1U)) {
        return false;
    }
    mag->dev.whoAmI = id;
    mag->dev.whoAmIValid = true;
    if (id != QMC5883L_ID) {
        return false;
    }

    mag->type = MAG_QMC5883L;
    mag->dev.sampleRateHz = 200U;
    mag->initFn = qmc5883lMagInit;
    mag->readFn = qmc5883lMagRead;
    mag->dev.healthy = false;
    return true;
}

bool qmc5883lMagInit(magDev_t *mag)
{
    uint8_t ctrl1[2] = { QMC_REG_CTRL1, 0xCDU };
    uint8_t ctrl2[2] = { QMC_REG_CTRL2, 0x40U };

    if (mag == NULL || !halI2cWrite(mag->dev.busDev.address, ctrl1, sizeof(ctrl1)) ||
        !halI2cWrite(mag->dev.busDev.address, ctrl2, sizeof(ctrl2))) {
        return false;
    }
    mag->dev.healthy = true;
    return true;
}

bool qmc5883lMagRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz)
{
    uint8_t buf[6];

    if (mag == NULL || mx == NULL || my == NULL || mz == NULL) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, QMC_REG_DATA, buf, sizeof(buf))) {
        return false;
    }

    int16_t x = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t y = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t z = (int16_t)((buf[5] << 8) | buf[4]);

    *mx = q15FromRat(x, 24000);
    *my = q15FromRat(y, 24000);
    *mz = q15FromRat(z, 24000);
    return true;
}
