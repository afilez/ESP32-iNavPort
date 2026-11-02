/*
 * S3 extension - QST QMC5883P compass part driver.
 *
 * Register map and timing from the QMC5883P datasheet (QST-PD-B002-22
 * Rev E) section 9: chip id 0x80 at 0x00, data 0x01..0x06 (X/Y/Z, LSB
 * first), STATUS 0x09 (bit0 DRDY, bit1 OVFL), CTRL1 0x0A
 * (DSR[7:6] OSR[5:4] ODR[3:2] MODE[1:0]), CTRL2 0x0B
 * (SOFT_RST[7] SELF_TEST[6] RNG[3:2] SET/RESET[1:0]).
 *
 * The part is not an iNav device: iNav only ships the QMC5883L (id 0xFF at
 * 0x0D). It answers at 0x2C, so it is registered as an extra autodetect
 * candidate and never mapped onto the QMC5883L entry.
 */
#pragma once

#include "sensor_dev.h"

#define QMC5883P_ID 0x80U
#define QMC5883P_ADDRESS 0x2CU

bool qmc5883pMagDetect(magDev_t *mag);
bool qmc5883pMagInit(magDev_t *mag);
bool qmc5883pMagRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz);
