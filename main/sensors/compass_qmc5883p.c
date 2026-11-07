#include "compass_qmc5883p.h"

#include "fixed.h"
#include "hal_i2c.h"
#include "platform.h"

#define QMC5883P_REG_CHIP_ID   0x00U
#define QMC5883P_REG_DATA      0x01U
#define QMC5883P_REG_STATUS    0x09U
#define QMC5883P_REG_CTRL1     0x0AU
#define QMC5883P_REG_CTRL2     0x0BU
#define QMC5883P_REG_AXIS_SIGN 0x29U

/* CTRL1: DSR = 4 (bits 7:6 = 2), OSR = 4 (bits 5:4 = 1),
 * ODR = 100 Hz (bits 3:2 = 2), MODE = normal (bits 1:0 = 1). */
#define QMC5883P_CTRL1_VALUE 0x99U
/* CTRL2: RNG = 2 G (bits 3:2 = 3), SET/RESET on (bits 1:0 = 0).  The 2 G
 * range keeps one gauss inside the q15 exponent, like the QMC5883L driver's
 * 24000 LSB/G, and resolves the earth field four times finer than 8 G. */
#define QMC5883P_CTRL2_VALUE 0x0CU
#define QMC5883P_CTRL2_SOFT_RST 0x80U

/* QMC5883P datasheet Rev E sections 7.1 and 7.2: "Write Register 29H by
 * 0x06 (Define the sign for X Y and Z axis)" before the control registers. */
#define QMC5883P_AXIS_SIGN_VALUE 0x06U

/* Datasheet table 2: 15000 LSB/G at +-2 G. */
#define QMC5883P_LSB_PER_GAUSS 15000
#define QMC5883P_RESET_SETTLE_MS 50U /* datasheet 5.3: POR + soft reset */

bool qmc5883pMagDetect(magDev_t *mag)
{
    uint8_t id = 0U;

    if (mag == NULL) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, QMC5883P_REG_CHIP_ID, &id, 1U)) {
        return false;
    }
    mag->dev.whoAmI = id;
    mag->dev.whoAmIValid = true;
    if (id != QMC5883P_ID) {
        return false;
    }

    mag->type = MAG_QMC5883P;
    mag->dev.sampleRateHz = 100U;
    mag->initFn = qmc5883pMagInit;
    mag->readFn = qmc5883pMagRead;
    mag->dev.healthy = false;
    return true;
}

bool qmc5883pMagInit(magDev_t *mag)
{
    uint8_t reset[2] = { QMC5883P_REG_CTRL2, QMC5883P_CTRL2_SOFT_RST };
    uint8_t clear[2] = { QMC5883P_REG_CTRL2, 0x00U };
    uint8_t axisSign[2] = { QMC5883P_REG_AXIS_SIGN,
                            QMC5883P_AXIS_SIGN_VALUE };
    uint8_t ctrl2[2] = { QMC5883P_REG_CTRL2, QMC5883P_CTRL2_VALUE };
    uint8_t ctrl1[2] = { QMC5883P_REG_CTRL1, QMC5883P_CTRL1_VALUE };
    uint8_t id = 0U;

    if (mag == NULL) {
        return false;
    }

    /* Soft reset, then deassert it before the configuration write. */
    if (!halI2cWrite(mag->dev.busDev.address, reset, sizeof(reset))) {
        return false;
    }
    platformDelayMs(QMC5883P_RESET_SETTLE_MS);
    /* Deassert SOFT_RST before configuring; the part ignores writes while the
     * reset bit is still set. */
    if (!halI2cWrite(mag->dev.busDev.address, clear, sizeof(clear))) {
        return false;
    }
    platformDelayMs(1U);

    if (!halI2cWrite(mag->dev.busDev.address, axisSign, sizeof(axisSign)) ||
        !halI2cWrite(mag->dev.busDev.address, ctrl2, sizeof(ctrl2)) ||
        !halI2cWrite(mag->dev.busDev.address, ctrl1, sizeof(ctrl1))) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, QMC5883P_REG_CHIP_ID, &id, 1U) ||
        id != QMC5883P_ID) {
        return false;
    }
    /* Read the control registers back: a chip still in reset accepts the ID
     * read but ignores the configuration, which silently leaves the part at
     * the POR range and mode. */
    if (!halI2cRead(mag->dev.busDev.address, QMC5883P_REG_CTRL2, &id, 1U) ||
        id != QMC5883P_CTRL2_VALUE) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, QMC5883P_REG_CTRL1, &id, 1U) ||
        id != QMC5883P_CTRL1_VALUE) {
        return false;
    }

    mag->dev.healthy = true;
    return true;
}

bool qmc5883pMagRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz)
{
    uint8_t status = 0U;
    uint8_t buf[6];
    int16_t x;
    int16_t y;
    int16_t z;

    if (mag == NULL || mx == NULL || my == NULL || mz == NULL) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, QMC5883P_REG_STATUS, &status, 1U)) {
        return false;
    }
    /* Reading STATUS clears DRDY; without it the data registers still hold the
     * previous conversion. */
    if ((status & 0x01U) == 0U) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, QMC5883P_REG_DATA, buf,
                    sizeof(buf))) {
        return false;
    }

    x = (int16_t)((buf[1] << 8) | buf[0]);
    y = (int16_t)((buf[3] << 8) | buf[2]);
    z = (int16_t)((buf[5] << 8) | buf[4]);

    *mx = q15FromRat(x, QMC5883P_LSB_PER_GAUSS);
    *my = q15FromRat(y, QMC5883P_LSB_PER_GAUSS);
    *mz = q15FromRat(z, QMC5883P_LSB_PER_GAUSS);
    return true;
}
