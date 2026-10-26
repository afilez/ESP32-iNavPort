/*
 * S2 - BMP180 barometer part driver (WHO_AM_I register 0xD0 = 0x55).
 * The compensation math is the original bmp180.c implementation, unmodified;
 * the address now comes from the device record.
 */
#pragma once

#include "sensor_dev.h"

#define BMP180_ID 0x55U

bool bmp180BaroDetect(baroDev_t *baro);
bool bmp180BaroInit(baroDev_t *baro);
bool bmp180BaroStart(baroDev_t *baro);
bool bmp180BaroPoll(baroDev_t *baro, baroSample_t *out);
