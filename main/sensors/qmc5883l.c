/*
 * Standalone QMC5883L driver. Detection and initialization follow iNav
 * drivers/compass/compass_qmc5883l.c:75-142.
 */
#include "qmc5883l.h"

#include "fixed.h"
#include "hal_i2c.h"
#include "platform.h"

#define QMC_ADDR 0x0D
#define REG_DATA 0x00
#define REG_STATUS 0x06
#define REG_CTRL1 0x09
#define REG_CTRL2 0x0A
#define REG_RESET 0x0B
#define REG_ID 0x0D

#define ID_VALUE 0xFF
#define CTRL2_SOFT_RESET 0x80
#define CTRL1_CONTINUOUS_200HZ_8G 0x1D
#define RESET_SETTLE_MS 30U

bool qmc5883lInit(void)
{
    uint8_t id = 0U;
    uint8_t ctrl1 = 0U;
    uint8_t reset[2] = { REG_CTRL2, CTRL2_SOFT_RESET };
    uint8_t mode[2] = { REG_RESET, 0x01 };
    uint8_t config[2] = { REG_CTRL1, CTRL1_CONTINUOUS_200HZ_8G };

    if (!halI2cProbe(QMC_ADDR) ||
        !halI2cWrite(QMC_ADDR, reset, sizeof(reset))) {
        return false;
    }
    platformDelayMs(RESET_SETTLE_MS);
    if (!halI2cRead(QMC_ADDR, REG_ID, &id, 1U) || id != ID_VALUE) {
        return false;
    }
    if (!halI2cRead(QMC_ADDR, REG_CTRL1, &ctrl1, 1U) || ctrl1 != 0x00U) {
        return false;
    }
    return halI2cWrite(QMC_ADDR, mode, sizeof(mode)) &&
           halI2cWrite(QMC_ADDR, config, sizeof(config));
}

bool qmc5883lRead(int16_t *mx, int16_t *my, int16_t *mz)
{
    uint8_t buf[6];

    if (mx == NULL || my == NULL || mz == NULL) {
        return false;
    }
    if (!halI2cRead(QMC_ADDR, REG_DATA, buf, sizeof(buf))) {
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
