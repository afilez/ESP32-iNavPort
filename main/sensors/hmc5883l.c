#include "hmc5883l.h"

#include "fixed.h"
#include "hal_i2c.h"

#define HMC_ADDR 0x1E
#define REG_CONFIG_A 0x00
#define REG_CONFIG_B 0x01
#define REG_MODE 0x02
#define REG_DATA 0x03
#define REG_ID 0x0A

bool hmc5883lInit(void)
{
    uint8_t id[3] = { 0 };
    uint8_t cfgA[2] = { REG_CONFIG_A, 0x70 };
    uint8_t cfgB[2] = { REG_CONFIG_B, 0x20 };
    uint8_t mode[2] = { REG_MODE, 0x00 };

    if (!halI2cProbe(HMC_ADDR) || !halI2cRead(HMC_ADDR, REG_ID, id, sizeof(id))) {
        return false;
    }
    if (id[0] != 'H' || id[1] != '4' || id[2] != '3') {
        return false;
    }
    return halI2cWrite(HMC_ADDR, cfgA, sizeof(cfgA)) &&
           halI2cWrite(HMC_ADDR, cfgB, sizeof(cfgB)) &&
           halI2cWrite(HMC_ADDR, mode, sizeof(mode));
}

bool hmc5883lRead(int16_t *mx, int16_t *my, int16_t *mz)
{
    uint8_t buf[6];

    if (mx == NULL || my == NULL || mz == NULL) {
        return false;
    }
    if (!halI2cRead(HMC_ADDR, REG_DATA, buf, sizeof(buf))) {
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
