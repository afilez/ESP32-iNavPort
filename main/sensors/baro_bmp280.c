/*
 * S2 - BMP280 barometer part driver.
 *
 * Non-blocking measure/poll like baro_bmp180.c: startFn() writes the forced
 * conversion command, readFn() returns false until the conversion window has
 * elapsed, then returns one sample. The polynomial is iNav's
 * drivers/barometer/barometer_bmp280.c:106-150, not the BMP180 maths.
 */
#include "baro_bmp280.h"

#include "hal_i2c.h"
#include "platform.h"

/* iNav drivers/barometer/barometer_bmp280.h:23-38. */
#define BMP280_REG_CHIP_ID   0xD0U
#define BMP280_REG_CTRL_MEAS 0xF4U
#define BMP280_REG_CONFIG    0xF5U
#define BMP280_REG_DATA      0xF7U
#define BMP280_REG_CALIB     0x88U
#define BMP280_REG_CALIB_HUM 0xE1U

/* iNav reads 24 calibration bytes (barometer_bmp280.h:37). The interface reads
 * 26 from 0x88 so the block also covers 0xA0/0xA1 (BME280 dig_H1); only the
 * first 24 are used for the BMP280 pressure/temperature maths. */
#define BMP280_CALIB_READ_LEN 26U
#define BMP280_CALIB_USED_LEN 24U

/* BME280 humidity calibration block (0xE1-0xE7). Read for completeness when a
 * BME280 chip id is accepted; the BMP280 pressure path ignores it. */
#define BMP280_CALIB_HUM_LEN 7U

/* iNav drivers/barometer/barometer_bmp280.h:55-57: pressure oversampling 8x,
 * temperature 1x, forced mode -> 0x31. */
#define BMP280_CTRL_MEAS_VALUE 0x31U
/* iNav drivers/barometer/barometer_bmp280.h:60: IIR coefficient 8. */
#define BMP280_CONFIG_VALUE 0x0CU
/* iNav drivers/barometer/barometer_bmp280.h:38: measurement frame 0xF7-0xFC. */
#define BMP280_DATA_LEN 6U

/*
 * iNav computes the conversion window in barometer_bmp280.c:204 from the
 * datasheet maxima (T_INIT_MAX 20, T_MEASURE_PER_OSRS_MAX 37,
 * T_SETUP_PRESSURE_MAX 10, all in 1/16 ms; barometer_bmp280.h:62-66):
 *   (20 + 37*(1 + 8) + 10 + 15) / 16 = 23 -> 23 ms.
 */
#define BMP280_CONVERSION_MS 23U
/* Twice the nominal window abandons a conversion, same policy as BMP180. */
#define BMP280_CONVERSION_TIMEOUT_MS (2U * BMP280_CONVERSION_MS)

typedef enum {
    BMP280_IDLE = 0,
    BMP280_WAIT
} bmp280State_t;

typedef struct {
    uint16_t digT1;
    int16_t digT2;
    int16_t digT3;
    uint16_t digP1;
    int16_t digP2;
    int16_t digP3;
    int16_t digP4;
    int16_t digP5;
    int16_t digP6;
    int16_t digP7;
    int16_t digP8;
    int16_t digP9;
    int32_t tFine;
} bmp280Calib_t;

static bmp280State_t s_state;
static uint32_t s_startMs;
static bmp280Calib_t s_cal;

static uint16_t le16u(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t le16s(const uint8_t *p)
{
    return (int16_t)le16u(p);
}

static bool calibDegenerate(const uint8_t *buf)
{
    bool allZero = true;
    bool allOnes = true;

    for (size_t i = 0U; i < BMP280_CALIB_USED_LEN; ++i) {
        if (buf[i] != 0x00U) {
            allZero = false;
        }
        if (buf[i] != 0xFFU) {
            allOnes = false;
        }
    }
    return allZero || allOnes;
}

static void calibParse(const uint8_t *buf)
{
    s_cal.digT1 = le16u(&buf[0]);
    s_cal.digT2 = le16s(&buf[2]);
    s_cal.digT3 = le16s(&buf[4]);
    s_cal.digP1 = le16u(&buf[6]);
    s_cal.digP2 = le16s(&buf[8]);
    s_cal.digP3 = le16s(&buf[10]);
    s_cal.digP4 = le16s(&buf[12]);
    s_cal.digP5 = le16s(&buf[14]);
    s_cal.digP6 = le16s(&buf[16]);
    s_cal.digP7 = le16s(&buf[18]);
    s_cal.digP8 = le16s(&buf[20]);
    s_cal.digP9 = le16s(&buf[22]);
}

bool bmp280BaroDetect(baroDev_t *baro)
{
    uint8_t id = 0U;
    uint8_t calib[BMP280_CALIB_READ_LEN];

    if (baro == NULL) {
        return false;
    }
    if (!halI2cRead(baro->dev.busDev.address, BMP280_REG_CHIP_ID, &id, 1U)) {
        return false;
    }
    baro->dev.whoAmI = id;
    baro->dev.whoAmIValid = true;
    if (id != BMP280_CHIP_ID && id != BME280_CHIP_ID) {
        return false;
    }
    if (!halI2cRead(baro->dev.busDev.address, BMP280_REG_CALIB, calib,
                    sizeof(calib))) {
        return false;
    }
    if (calibDegenerate(calib)) {
        return false;
    }

    baro->dev.sampleRateHz = 10U;
    baro->initFn = bmp280BaroInit;
    baro->startFn = bmp280BaroStart;
    baro->readFn = bmp280BaroPoll;
    baro->dev.healthy = false;
    return true;
}

bool bmp280BaroInit(baroDev_t *baro)
{
    uint8_t calib[BMP280_CALIB_READ_LEN];
    uint8_t hum[BMP280_CALIB_HUM_LEN];
    uint8_t config[2] = { BMP280_REG_CONFIG, BMP280_CONFIG_VALUE };

    if (baro == NULL) {
        return false;
    }
    if (!halI2cRead(baro->dev.busDev.address, BMP280_REG_CALIB, calib,
                    sizeof(calib)) ||
        !halI2cRead(baro->dev.busDev.address, BMP280_REG_CALIB_HUM, hum,
                    sizeof(hum))) {
        baro->dev.errors++;
        return false;
    }
    if (calibDegenerate(calib)) {
        baro->dev.errors++;
        return false;
    }
    calibParse(calib);

    if (!halI2cWrite(baro->dev.busDev.address, config, sizeof(config))) {
        baro->dev.errors++;
        return false;
    }

    baro->dev.healthy = true;
    s_state = BMP280_IDLE;
    return true;
}

bool bmp280BaroStart(baroDev_t *baro)
{
    uint8_t ctrl[2] = { BMP280_REG_CTRL_MEAS, BMP280_CTRL_MEAS_VALUE };

    if (baro == NULL || !baro->dev.healthy || s_state != BMP280_IDLE) {
        return false;
    }
    if (!halI2cWrite(baro->dev.busDev.address, ctrl, sizeof(ctrl))) {
        baro->dev.errors++;
        return false;
    }
    s_startMs = platformMillis();
    s_state = BMP280_WAIT;
    return true;
}

static int32_t bmp280CompensateT(int32_t adcT)
{
    int32_t var1;
    int32_t var2;

    var1 = ((((adcT >> 3) - ((int32_t)s_cal.digT1 << 1))) *
            ((int32_t)s_cal.digT2)) >> 11;
    var2 = (((((adcT >> 4) - ((int32_t)s_cal.digT1)) *
              ((adcT >> 4) - ((int32_t)s_cal.digT1))) >> 12) *
            ((int32_t)s_cal.digT3)) >> 14;
    s_cal.tFine = var1 + var2;
    return (s_cal.tFine * 5 + 128) >> 8;
}

static uint32_t bmp280CompensateP(int32_t adcP)
{
    int64_t var1;
    int64_t var2;
    int64_t p;

    var1 = ((int64_t)s_cal.tFine) - 128000;
    var2 = var1 * var1 * (int64_t)s_cal.digP6;
    var2 = var2 + ((var1 * (int64_t)s_cal.digP5) << 17);
    var2 = var2 + (((int64_t)s_cal.digP4) << 35);
    var1 = ((var1 * var1 * (int64_t)s_cal.digP3) >> 8) +
           ((var1 * (int64_t)s_cal.digP2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)s_cal.digP1) >> 33;
    if (var1 == 0) {
        return 0U;
    }

    p = 1048576 - adcP;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)s_cal.digP9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)s_cal.digP8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)s_cal.digP7) << 4);
    return (uint32_t)p;
}

bool bmp280BaroPoll(baroDev_t *baro, baroSample_t *out)
{
    uint32_t elapsed;
    uint8_t data[BMP280_DATA_LEN];
    int32_t adcP;
    int32_t adcT;
    int32_t temperature;
    uint32_t pressure;

    if (baro == NULL || out == NULL || !baro->dev.healthy) {
        return false;
    }
    if (s_state != BMP280_WAIT) {
        return false;
    }

    elapsed = platformMillis() - s_startMs;
    if (elapsed < BMP280_CONVERSION_MS) {
        return false;
    }
    if (elapsed > BMP280_CONVERSION_TIMEOUT_MS) {
        baro->dev.errors++;
        s_state = BMP280_IDLE;
        return false;
    }

    if (!halI2cRead(baro->dev.busDev.address, BMP280_REG_DATA, data,
                    sizeof(data))) {
        baro->dev.errors++;
        s_state = BMP280_IDLE;
        return false;
    }

    /* iNav barometer_bmp280.c:90-91: 20-bit left aligned words. */
    adcP = (int32_t)(((uint32_t)data[0] << 12) | ((uint32_t)data[1] << 4) |
                     ((uint32_t)data[2] >> 4));
    adcT = (int32_t)(((uint32_t)data[3] << 12) | ((uint32_t)data[4] << 4) |
                     ((uint32_t)data[5] >> 4));

    temperature = bmp280CompensateT(adcT);
    pressure = bmp280CompensateP(adcP);
    if (pressure == 0U) {
        baro->dev.errors++;
        s_state = BMP280_IDLE;
        return false;
    }

    /* iNav barometer_bmp280.c:145-150: p is Q24.8 Pa, T is 0.01 deg C. */
    out->pressurePa = (int32_t)(pressure / 256U);
    out->temperatureCentiC = (int16_t)temperature;
    out->timestampMs = platformMillis();

    s_state = BMP280_IDLE;
    return true;
}
