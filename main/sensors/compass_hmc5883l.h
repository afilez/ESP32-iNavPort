/*
 * S3 - HMC5883L compass part driver.
 * Register map for the configured 1.3 Ga range; the three-byte "H43"
 * identification is kept.  The raw reader returns register order X, Z, Y;
 * mag.c owns the LSB/G and axis metadata.
 */
#pragma once

#include "sensor_dev.h"

#define HMC5883L_ID_LEN 3U

bool hmc5883lMagDetect(magDev_t *mag);
bool hmc5883lMagInit(magDev_t *mag);
bool hmc5883lMagRead(magDev_t *mag, int16_t raw[3]);
