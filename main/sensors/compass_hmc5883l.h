/*
 * S3 - HMC5883L compass part driver.
 * Register map and 1417 LSB/Gauss scaling unchanged from the old hmc5883l.c;
 * the three-byte "H43" identification is kept.
 */
#pragma once

#include "sensor_dev.h"

#define HMC5883L_ID_LEN 3U

bool hmc5883lMagDetect(magDev_t *mag);
bool hmc5883lMagInit(magDev_t *mag);
bool hmc5883lMagRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz);
