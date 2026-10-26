/*
 * S3 - QMC5883L compass part driver.
 * Register map and 24000 LSB/Gauss scaling unchanged from the old
 * qmc5883l.c; detection is now a per-part detect() with no I2C address.
 */
#pragma once

#include "sensor_dev.h"

#define QMC5883L_ID 0xFFU

bool qmc5883lMagDetect(magDev_t *mag);
bool qmc5883lMagInit(magDev_t *mag);
bool qmc5883lMagRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz);
