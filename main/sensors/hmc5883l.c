/*
 * Standalone HMC5883L driver. Register sequence and timing match iNav
 * drivers/compass/compass_hmc5883l.c:189-220.
 */
#include "hmc5883l.h"

#include "fixed.h"
#include "hal_i2c.h"
#include "platform.h"

#define HMC_ADDR 0x1E
#define REG_CONFIG_A 0x00
#define REG_CONFIG_B 0x01
#define REG_MODE 0x02
#define REG_DATA 0x03
#define REG_ID 0x0A

#define CONFIG_A_8SAMPLES_75HZ 0x78
#define CONFIG_B_1P3GA 0x20
#define CONFIG_SETTLE_MS 5U
#define MODE_SETTLE_MS 100U

bool hmc5883lInit(void)
{
    uint8_t id = 0U;
    uint8_t cfgA[2] = { REG_CONFIG_A, CONFIG_A_8SAMPLES_75HZ };
    uint8_t cfgB[2] = { REG_CONFIG_B, CONFIG_B_1P3GA };
    uint8_t mode[2] = { REG_MODE, 0x00 };

    if (!halI2cProbe(HMC_ADDR) || !halI2cRead(HMC_ADDR, REG_ID, &id, 1U)) {
        return false;
    }
    if (id != 'H') {
        return false;
    }
    if (!halI2cWrite(HMC_ADDR, cfgA, sizeof(cfgA))) {
        return false;
    }
    platformDelayMs(CONFIG_SETTLE_MS);
    if (!halI2cWrite(HMC_ADDR, cfgB, sizeof(cfgB))) {
        return false;
    }
    platformDelayMs(CONFIG_SETTLE_MS);
    if (!halI2cWrite(HMC_ADDR, mode, sizeof(mode))) {
        return false;
    }
    platformDelayMs(MODE_SETTLE_MS);
    return true;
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

    *mx = q15FromRat(x, 1090);
    *my = q15FromRat(y, 1090);
    *mz = q15FromRat(z, 1090);
    return true;
}
