/*
 * S3 - AK8963 compass part driver.
 *
 * Detect/init/read follow iNav drivers/compass/compass_ak8963.c:
 *   - WHO_AM_I = 0x48 at register 0x00 (compass_ak8963.c:43-47)
 *   - power down, enter fuse ROM, read ASAX/ASAY/ASAZ (0x10-0x12)
 *     (compass_ak8963.c:88-104)
 *   - gain = fused value + 128, raw * gain / 256 (compass_ak8963.c:96-99,
 *     111-114)
 *   - 16-bit single measurement, data read from HXL through ST2 last, then the
 *     next conversion is armed (compass_ak8963.c:123-137)
 * The axis signs match iNav: X and Z are negated (compass_ak8963.c:200-202).
 */
#include "compass_ak8963.h"

#include <limits.h>

#include "fixed.h"
#include "hal_i2c.h"
#include "platform.h"

/* iNav drivers/compass/compass_ak8963.c:47-59. */
#define AK8963_REG_WHO_AM_I 0x00U
#define AK8963_REG_STATUS1  0x02U
#define AK8963_REG_HXL      0x03U
#define AK8963_REG_STATUS2  0x09U
#define AK8963_REG_CNTL     0x0AU
#define AK8963_REG_ASAX     0x10U

/* iNav drivers/compass/compass_ak8963.c:65-77. */
#define AK8963_STATUS1_DATA_READY 0x01U
#define AK8963_STATUS2_OVERFLOW   0x08U
#define AK8963_CNTL_POWER_DOWN    0x00U
#define AK8963_CNTL_FUSE_ROM      0x0FU
#define AK8963_CNTL_16BIT_ONCE    0x11U

/* Fuse ROM gain is applied as (raw * (ASA + 128)) / 256
 * (compass_ak8963.c:96-99). */
#define AK8963_ASA_BIAS 128

/*
 * Q15 normalisation: the AK8963 16-bit mode resolves 0.15 uT per LSB, i.e.
 * 1 gauss = 666.7 LSB. The project compass pipeline wants Q15 body-frame
 * values (compass_hmc5883l.c:85-87 uses the same "LSB per gauss" divisor
 * convention with 1417 for the HMC5883L), so divide by 667. iNav leaves the
 * AK8963 in LSB and normalises in the sensor layer instead
 * (compass_ak8963.c:196-202); this driver does it here to keep the magDev_t
 * contract.
 */
#define AK8963_LSB_PER_GAUSS 667

/* 16-bit single conversion needs about 9 ms; init waits one 10 ms tick so the
 * first scheduled 50 Hz read already has data (AK8963 datasheet mode 2). */
#define AK8963_CONVERSION_SETTLE_MS 10U

static int16_t s_magGain[3];

static bool ak8963WriteCntl(const busDevice_t *bus, uint8_t value)
{
    uint8_t buf[2] = { AK8963_REG_CNTL, value };

    return halI2cWrite(bus->address, buf, sizeof(buf));
}

bool ak8963MagDetect(magDev_t *mag)
{
    uint8_t id = 0U;

    if (mag == NULL) {
        return false;
    }
    if (!halI2cRead(mag->dev.busDev.address, AK8963_REG_WHO_AM_I, &id, 1U)) {
        return false;
    }
    mag->dev.whoAmI = id;
    mag->dev.whoAmIValid = true;
    if (id != AK8963_WHO_AM_I) {
        return false;
    }

    mag->type = MAG_AK8963;
    mag->dev.sampleRateHz = 50U;
    mag->initFn = ak8963MagInit;
    mag->readFn = ak8963MagRead;
    mag->dev.healthy = false;
    return true;
}

bool ak8963MagInit(magDev_t *mag)
{
    const busDevice_t *bus;
    uint8_t fuse[3] = { 0U, 0U, 0U };
    uint8_t status = 0U;

    if (mag == NULL) {
        return false;
    }
    bus = &mag->dev.busDev;

    /* Fuse ROM access is only legal from power-down (compass_ak8963.c:88-89). */
    if (!ak8963WriteCntl(bus, AK8963_CNTL_POWER_DOWN)) {
        return false;
    }
    platformDelayMs(20U);
    if (!ak8963WriteCntl(bus, AK8963_CNTL_FUSE_ROM)) {
        return false;
    }
    platformDelayMs(10U);
    if (!halI2cRead(bus->address, AK8963_REG_ASAX, fuse, sizeof(fuse))) {
        return false;
    }
    platformDelayMs(10U);

    s_magGain[0] = (int16_t)(fuse[0] + AK8963_ASA_BIAS);
    s_magGain[1] = (int16_t)(fuse[1] + AK8963_ASA_BIAS);
    s_magGain[2] = (int16_t)(fuse[2] + AK8963_ASA_BIAS);

    if (!ak8963WriteCntl(bus, AK8963_CNTL_POWER_DOWN)) {
        return false;
    }
    platformDelayMs(10U);

    /* Clear ST1/ST2 before the first measurement (compass_ak8963.c:104-106). */
    (void)halI2cRead(bus->address, AK8963_REG_STATUS1, &status, 1U);
    (void)halI2cRead(bus->address, AK8963_REG_STATUS2, &status, 1U);

    if (!ak8963WriteCntl(bus, AK8963_CNTL_16BIT_ONCE)) {
        return false;
    }
    platformDelayMs(AK8963_CONVERSION_SETTLE_MS);

    mag->dev.healthy = true;
    return true;
}

static int16_t ak8963Parse(const uint8_t *raw, uint8_t axis)
{
    int32_t value = (int32_t)(int16_t)((uint16_t)raw[1] << 8 | raw[0]);

    value = (value * (int32_t)s_magGain[axis]) / 256;
    if (value > INT16_MAX) {
        value = INT16_MAX;
    } else if (value < INT16_MIN) {
        value = INT16_MIN;
    }
    return (int16_t)value;
}

bool ak8963MagRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz)
{
    const busDevice_t *bus;
    uint8_t status = 0U;
    uint8_t buf[7];

    if (mag == NULL || mx == NULL || my == NULL || mz == NULL) {
        return false;
    }
    if (!mag->dev.healthy) {
        return false;
    }
    bus = &mag->dev.busDev;

    if (!halI2cRead(bus->address, AK8963_REG_STATUS1, &status, 1U)) {
        return false;
    }
    if ((status & AK8963_STATUS1_DATA_READY) == 0U) {
        return false;
    }

    /* HXL..HZH plus ST2 as the last byte; reading ST2 releases the data
     * latch (compass_ak8963.c:129-137). */
    if (!halI2cRead(bus->address, AK8963_REG_HXL, buf, sizeof(buf))) {
        return false;
    }
    if (!ak8963WriteCntl(bus, AK8963_CNTL_16BIT_ONCE)) {
        return false;
    }
    if ((buf[6] & AK8963_STATUS2_OVERFLOW) != 0U) {
        return false;
    }

    *mx = q15FromRat(-(int32_t)ak8963Parse(&buf[0], 0), AK8963_LSB_PER_GAUSS);
    *my = q15FromRat((int32_t)ak8963Parse(&buf[2], 1), AK8963_LSB_PER_GAUSS);
    *mz = q15FromRat(-(int32_t)ak8963Parse(&buf[4], 2), AK8963_LSB_PER_GAUSS);
    return true;
}
