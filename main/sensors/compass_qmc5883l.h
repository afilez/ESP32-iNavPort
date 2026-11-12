/*
 * S3 - QMC5883L compass part driver.
 * Register map for the configured 8 G range, matching the active qmc5883l.c
 * path. Detection is a per-part detect(); the raw reader returns chip counts
 * and mag.c owns the LSB/G and axis metadata.
 */
#pragma once

#include "sensor_dev.h"

#define QMC5883L_ID 0xFFU

bool qmc5883lMagDetect(magDev_t *mag);
bool qmc5883lMagInit(magDev_t *mag);
bool qmc5883lMagRead(magDev_t *mag, int16_t raw[3]);
