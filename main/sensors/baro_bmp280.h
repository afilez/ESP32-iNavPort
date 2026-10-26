/*
 * S2 - BMP280 barometer part driver (chip id 0x58).
 *
 * Register set, both calibration reads and the compensation polynomial follow
 * iNav drivers/barometer/barometer_bmp280.c. iNav also accepts the BME280 chip
 * id 0x60 (barometer_bmp280.c:160-178, barometer_bmp280.h:20-21) and runs the
 * same pressure/temperature maths; this driver does the same and ignores the
 * humidity channel.
 *
 * Detection requires a non-degenerate calibration block: an address that ACKs
 * with 0x58 but returns all-0x00 or all-0xFF calibration is not a working part
 * and is declined instead of producing garbage pressure.
 */
#pragma once

#include "sensor_dev.h"

#define BMP280_CHIP_ID 0x58U
#define BME280_CHIP_ID 0x60U

bool bmp280BaroDetect(baroDev_t *baro);
bool bmp280BaroInit(baroDev_t *baro);
bool bmp280BaroStart(baroDev_t *baro);
bool bmp280BaroPoll(baroDev_t *baro, baroSample_t *out);
