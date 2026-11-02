#include "baro_bmp180.h"

#include "hal_i2c.h"
#include "platform.h"

#define BMP_REG_CALIB 0xAAU
#define BMP_REG_CTRL  0xF4U
#define BMP_REG_DATA  0xF6U
#define BMP_REG_ID    0xD0U
#define BMP_CMD_TEMP  0x2EU

typedef enum {
    BMP_IDLE = 0,
    BMP_WAIT_TEMP,
    BMP_WAIT_PRESS
} bmpState_t;

/*
 * Conversion timing is counted in poll calls, not wall clock.  baroService()
 * runs from the 250 Hz sensor slot, whose spacing stretches to 7-12 ms when the
 * control slot executes first; a wall-clock window then aborted conversions
 * that had in fact completed.  iNav waits the same way, with ut_delay/up_delay
 * counters (drivers/barometer/barometer_bmp085.c).
 */
#define BMP_TEMP_POLLS       1U /* one poll skipped, read on the second */
#define BMP_PRESS_POLLS_OSS0 1U
#define BMP_PRESS_POLLS_OSS2 3U /* 13.5 ms at roughly 4 ms per poll */

static bmpState_t s_state;
static uint8_t s_delay;
static uint8_t s_oss;
static int32_t s_b5;

static int16_t s_ac1, s_ac2, s_ac3, s_b1, s_b2, s_mb, s_mc, s_md;
static uint16_t s_ac4, s_ac5, s_ac6;

static int16_t be16(const uint8_t *p)
{
    return (int16_t)((p[0] << 8) | p[1]);
}

static bool readCalibration(baroDev_t *baro)
{
    uint8_t buf[22];

    if (!halI2cRead(baro->dev.busDev.address, BMP_REG_CALIB, buf, sizeof(buf))) {
        return false;
    }
    s_ac1 = be16(&buf[0]);
    s_ac2 = be16(&buf[2]);
    s_ac3 = be16(&buf[4]);
    s_ac4 = (uint16_t)be16(&buf[6]);
    s_ac5 = (uint16_t)be16(&buf[8]);
    s_ac6 = (uint16_t)be16(&buf[10]);
    s_b1 = be16(&buf[12]);
    s_b2 = be16(&buf[14]);
    s_mb = be16(&buf[16]);
    s_mc = be16(&buf[18]);
    s_md = be16(&buf[20]);
    return true;
}

static bool startMeasurement(baroDev_t *baro, uint8_t cmd)
{
    uint8_t buf[2] = { BMP_REG_CTRL, cmd };

    return halI2cWrite(baro->dev.busDev.address, buf, sizeof(buf));
}

bool bmp180BaroDetect(baroDev_t *baro)
{
    uint8_t id = 0U;

    if (baro == NULL) {
        return false;
    }
    if (!halI2cRead(baro->dev.busDev.address, BMP_REG_ID, &id, 1U)) {
        return false;
    }
    baro->dev.whoAmI = id;
    baro->dev.whoAmIValid = true;
    if (id != BMP180_ID) {
        return false;
    }

    baro->dev.sampleRateHz = 10U;
    baro->initFn = bmp180BaroInit;
    baro->startFn = bmp180BaroStart;
    baro->readFn = bmp180BaroPoll;
    baro->dev.healthy = false;
    return true;
}

bool bmp180BaroInit(baroDev_t *baro)
{
    if (baro == NULL || !readCalibration(baro)) {
        if (baro != NULL) {
            baro->dev.errors++;
        }
        return false;
    }
    baro->dev.healthy = true;
    s_state = BMP_IDLE;
    s_oss = 0U;
    return true;
}

bool bmp180BaroStart(baroDev_t *baro)
{
    if (baro == NULL || s_state != BMP_IDLE) {
        return false;
    }
    if (!startMeasurement(baro, BMP_CMD_TEMP)) {
        baro->dev.errors++;
        return false;
    }
    s_delay = BMP_TEMP_POLLS;
    s_state = BMP_WAIT_TEMP;
    return true;
}

static void abandon(baroDev_t *baro)
{
    baro->dev.errors++;
    s_state = BMP_IDLE;
}

bool bmp180BaroPoll(baroDev_t *baro, baroSample_t *out)
{
    if (baro == NULL || out == NULL || !baro->dev.healthy) {
        return false;
    }

    if (s_state == BMP_WAIT_TEMP) {
        uint8_t buf[2];
        int32_t ut;
        int32_t x1;
        int32_t denom;
        int32_t x2;

        if (s_delay > 0U) {
            s_delay--;
            return false;
        }
        if (!halI2cRead(baro->dev.busDev.address, BMP_REG_DATA, buf, sizeof(buf))) {
            abandon(baro);
            return false;
        }
        ut = ((int32_t)buf[0] << 8) | buf[1];
        x1 = ((ut - (int32_t)s_ac6) * (int32_t)s_ac5) >> 15;
        denom = x1 + s_md;
        if (denom == 0) {
            abandon(baro);
            return false;
        }
        x2 = ((int32_t)s_mc << 11) / denom;
        s_b5 = x1 + x2;
        if (!startMeasurement(baro, (uint8_t)(0x34U | (s_oss << 6)))) {
            abandon(baro);
            return false;
        }
        s_delay = (s_oss == 0U) ? BMP_PRESS_POLLS_OSS0 : BMP_PRESS_POLLS_OSS2;
        s_state = BMP_WAIT_PRESS;
        return false;
    }

    if (s_state == BMP_WAIT_PRESS) {
        uint8_t buf[3];
        int32_t up;
        int32_t b6;
        int32_t x1;
        int32_t x2;
        int32_t x3;
        int32_t b3;
        uint32_t b4;
        int64_t b7;
        int32_t p;

        if (s_delay > 0U) {
            s_delay--;
            return false;
        }
        if (!halI2cRead(baro->dev.busDev.address, BMP_REG_DATA, buf, sizeof(buf))) {
            abandon(baro);
            return false;
        }
        up = (((int32_t)buf[0] << 16) | ((int32_t)buf[1] << 8) | buf[2]) >>
             (8 - s_oss);
        b6 = s_b5 - 4000;
        x1 = ((int32_t)s_b2 * ((b6 * b6) >> 12)) >> 11;
        x2 = ((int32_t)s_ac2 * b6) >> 11;
        x3 = x1 + x2;
        b3 = ((((int32_t)s_ac1 * 4 + x3) << s_oss) + 2) >> 2;
        x1 = ((int32_t)s_ac3 * b6) >> 13;
        x2 = ((int32_t)s_b1 * ((b6 * b6) >> 12)) >> 16;
        x3 = (x1 + x2 + 2) >> 2;
        b4 = ((uint32_t)s_ac4 * (uint32_t)(x3 + 32768)) >> 15;
        if (b4 == 0U) {
            abandon(baro);
            return false;
        }
        b7 = ((int64_t)up - b3) * (int64_t)(50000 >> s_oss);
        p = (b7 < 0x80000000LL) ? (int32_t)((b7 * 2) / b4)
                                : (int32_t)((b7 / b4) * 2);
        x1 = (p >> 8) * (p >> 8);
        x1 = (x1 * 3038) >> 16;
        x2 = (-7357 * p) >> 16;
        p += (x1 + x2 + 3791) >> 4;

        out->pressurePa = p;
        out->temperatureCentiC = (int16_t)(((s_b5 + 8) >> 4) * 10);
        out->timestampMs = platformMillis();
        s_state = BMP_IDLE;
        s_oss = 2U;
        return true;
    }

    return false;
}
