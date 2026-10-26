#include "qmc5883l.h"

#include "fixed.h"
#include "hal_i2c.h"

#define QMC_ADDR 0x0D
#define REG_DATA 0x00
#define REG_CTRL1 0x09
#define REG_CTRL2 0x0A
#define REG_ID 0x0D

bool qmc5883lInit(void)
{
    uint8_t id = 0;
    uint8_t ctrl1[2] = { REG_CTRL1, 0xCD };
    uint8_t ctrl2[2] = { REG_CTRL2, 0x40 };

    if (!halI2cProbe(QMC_ADDR) || !halI2cRead(QMC_ADDR, REG_ID, &id, 1) || id != 0xFF) {
        return false;
    }
    return halI2cWrite(QMC_ADDR, ctrl1, sizeof(ctrl1)) &&
           halI2cWrite(QMC_ADDR, ctrl2, sizeof(ctrl2));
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
