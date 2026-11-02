/*
 * S3 - Compass class entry points and the directly addressed part drivers.
 *
 * The GY-87 carries a QMC5883L or an HMC5883L on the main bus. Both are driven
 * here so the sensor bus has one owner for the probe order. The AK8963 stays in
 * compass_ak8963.c because it sits behind the MPU aux bus.
 *
 * Register sequences follow iNav 6.0:
 *   - QMC5883L: reset CONF2, confirm standby CONF1, then 0x0B = 0x01 and
 *     CONF1 = continuous | 200 Hz | OSR512 | 8 G (compass_qmc5883l.c:75-142).
 *   - HMC5883L: CONFA 0x78 (8 samples, 75 Hz), CONFB 0x20 (+-1.3 Ga), mode 0,
 *     with the 5/5/100 ms settles (compass_hmc5883l.c:196-211).
 */
#include "mag.h"
#include "compass_qmc5883p.h"

#include "compass_ak8963.h"
#include "driver_registry.h"
#include "fixed.h"
#include "hal_i2c.h"
#include "platform.h"

#define QMC_ADDR 0x0DU
#define QMC_REG_DATA  0x00U
#define QMC_REG_CTRL1 0x09U
#define QMC_REG_CTRL2 0x0AU
#define QMC_REG_RESET 0x0BU
#define QMC_REG_ID    0x0DU
#define QMC_ID_VALUE  0xFFU
#define QMC_CTRL1_CONTINUOUS_200HZ_8G 0x1DU
#define QMC_CTRL2_SOFT_RESET 0x80U
#define QMC_SETTLE_MS 30U

#define HMC_ADDR 0x1EU
#define HMC_REG_CONFIG_A 0x00U
#define HMC_REG_CONFIG_B 0x01U
#define HMC_REG_MODE     0x02U
#define HMC_REG_DATA     0x03U
#define HMC_REG_ID       0x0AU
#define HMC_CONFIG_A_8SAMPLES_75HZ 0x78U
#define HMC_CONFIG_B_1P3GA 0x20U
#define HMC_MODE_CONTINUOUS 0x00U
#define HMC_CONFIG_SETTLE_MS 5U
#define HMC_MODE_SETTLE_MS 100U

#define QMC_LSB_PER_GAUSS 24000
#define HMC_LSB_PER_GAUSS 1417

static magDev_t s_mag;
static magType_t s_type = MAG_NONE;

static bool writeReg(uint8_t addr, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };

    return halI2cWrite(addr, buf, sizeof(buf));
}

static bool qmcRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz)
{
    uint8_t buf[6];
    uint8_t addr = mag->dev.busDev.address;

    if (!halI2cRead(addr, QMC_REG_DATA, buf, sizeof(buf))) {
        return false;
    }
    *mx = q15FromRat((int16_t)((buf[1] << 8) | buf[0]), QMC_LSB_PER_GAUSS);
    *my = q15FromRat((int16_t)((buf[3] << 8) | buf[2]), QMC_LSB_PER_GAUSS);
    *mz = q15FromRat((int16_t)((buf[5] << 8) | buf[4]), QMC_LSB_PER_GAUSS);
    return true;
}

static bool qmcInit(magDev_t *mag)
{
    uint8_t addr = mag->dev.busDev.address;

    return writeReg(addr, QMC_REG_RESET, 0x01U) &&
           writeReg(addr, QMC_REG_CTRL1, QMC_CTRL1_CONTINUOUS_200HZ_8G);
}

static bool hmcRead(magDev_t *mag, int16_t *mx, int16_t *my, int16_t *mz)
{
    uint8_t buf[6];
    uint8_t addr = mag->dev.busDev.address;

    if (!halI2cRead(addr, HMC_REG_DATA, buf, sizeof(buf))) {
        return false;
    }
    *mx = q15FromRat((int16_t)((buf[0] << 8) | buf[1]), HMC_LSB_PER_GAUSS);
    *mz = q15FromRat((int16_t)((buf[2] << 8) | buf[3]), HMC_LSB_PER_GAUSS);
    *my = q15FromRat((int16_t)((buf[4] << 8) | buf[5]), HMC_LSB_PER_GAUSS);
    return true;
}

static bool hmcInit(magDev_t *mag)
{
    uint8_t addr = mag->dev.busDev.address;

    if (!writeReg(addr, HMC_REG_CONFIG_A, HMC_CONFIG_A_8SAMPLES_75HZ)) {
        return false;
    }
    platformDelayMs(HMC_CONFIG_SETTLE_MS);
    if (!writeReg(addr, HMC_REG_CONFIG_B, HMC_CONFIG_B_1P3GA)) {
        return false;
    }
    platformDelayMs(HMC_CONFIG_SETTLE_MS);
    if (!writeReg(addr, HMC_REG_MODE, HMC_MODE_CONTINUOUS)) {
        return false;
    }
    platformDelayMs(HMC_MODE_SETTLE_MS);
    return true;
}

static bool qmcDetect(magDev_t *mag)
{
    uint8_t addr = mag->dev.busDev.address;
    uint8_t id = 0U;
    uint8_t ctrl1 = 0U;

    if (!writeReg(addr, QMC_REG_CTRL2, QMC_CTRL2_SOFT_RESET)) {
        return false;
    }
    platformDelayMs(QMC_SETTLE_MS);
    if (!halI2cRead(addr, QMC_REG_ID, &id, 1U) || id != QMC_ID_VALUE) {
        return false;
    }
    if (!halI2cRead(addr, QMC_REG_CTRL1, &ctrl1, 1U) || ctrl1 != 0x00U) {
        return false;
    }

    mag->type = MAG_QMC5883L;
    mag->dev.whoAmI = id;
    mag->dev.whoAmIValid = true;
    mag->dev.sampleRateHz = 200U;
    mag->initFn = qmcInit;
    mag->readFn = qmcRead;
    return true;
}

static bool hmcDetect(magDev_t *mag)
{
    uint8_t id = 0U;

    if (!halI2cRead(mag->dev.busDev.address, HMC_REG_ID, &id, 1U) ||
        id != 'H') {
        return false;
    }

    mag->type = MAG_HMC5883L;
    mag->dev.whoAmI = id;
    mag->dev.whoAmIValid = true;
    mag->dev.sampleRateHz = 75U;
    mag->initFn = hmcInit;
    mag->readFn = hmcRead;
    return true;
}

static const char *typeDriverName(magType_t type)
{
    switch (type) {
    case MAG_QMC5883L:
        return "QMC5883L";
    case MAG_HMC5883L:
        return "HMC5883L";
    case MAG_AK8963:
        return "AK8963";
    case MAG_QMC5883P:
        return "QMC5883P";
    default:
        return NULL;
    }
}

bool magDetectAndInit(magDev_t *mag, busDevice_t *bus,
                      sensorDetectResult_t *result)
{
    bool detected;

    if (mag == NULL || bus == NULL) {
        if (result != NULL) {
            result->status = SENSOR_PROBE_ABSENT;
        }
        return false;
    }

    sensorDevSetBus(&mag->dev, bus);
    if (result != NULL) {
        result->status = SENSOR_PROBE_ABSENT;
        result->whoAmI = 0U;
        result->whoAmIValid = false;
        result->driverName = NULL;
    }

    switch (bus->address) {
    case QMC_ADDR:
        detected = qmcDetect(mag);
        break;
    case HMC_ADDR:
        detected = hmcDetect(mag);
        break;
    case 0x0CU:
        detected = ak8963MagDetect(mag);
        break;
    case QMC5883P_ADDRESS:
        detected = qmc5883pMagDetect(mag);
        break;
    default:
        return false;
    }

    if (!detected) {
        if (result != NULL && mag->dev.whoAmIValid) {
            result->status = SENSOR_PROBE_WRONG_ID;
            result->whoAmI = mag->dev.whoAmI;
            result->whoAmIValid = true;
        }
        return false;
    }

    if (mag->initFn == NULL || !mag->initFn(mag)) {
        mag->dev.healthy = false;
        if (result != NULL) {
            result->status = SENSOR_PROBE_INIT_FAILED;
            result->whoAmI = mag->dev.whoAmI;
            result->whoAmIValid = mag->dev.whoAmIValid;
        }
        return false;
    }

    mag->dev.healthy = true;
    if (result != NULL) {
        result->status = SENSOR_PROBE_OK;
        result->whoAmI = mag->dev.whoAmI;
        result->whoAmIValid = mag->dev.whoAmIValid;
        result->driverName = typeDriverName(mag->type);
    }
    return true;
}

bool magReadDevice(magDev_t *mag, magSample_t *out)
{
    int16_t mx = 0;
    int16_t my = 0;
    int16_t mz = 0;

    if (mag == NULL || out == NULL || !mag->dev.healthy || mag->readFn == NULL) {
        return false;
    }
    if (!mag->readFn(mag, &mx, &my, &mz)) {
        mag->dev.errors++;
        return false;
    }

    out->mx = mx;
    out->my = my;
    out->mz = mz;
    out->timestampMs = platformMillis();
    return true;
}

bool magInit(void)
{
    size_t count = 0U;
    const uint8_t *addresses = sensorCandidateAddresses(SENSOR_CLASS_COMPASS, &count);

    if (addresses == NULL) {
        s_type = MAG_NONE;
        s_mag.dev.errors++;
        return false;
    }

    for (size_t i = 0; i < count; ++i) {
        busDevice_t bus;
        sensorDetectResult_t result;

        if (!halI2cProbe(addresses[i])) {
            continue;
        }
        bus.type = SENSOR_BUS_I2C;
        bus.instance = SENSOR_I2C_BUS_INSTANCE;
        bus.address = addresses[i];

        if (magDetectAndInit(&s_mag, &bus, &result)) {
            s_type = s_mag.type;
            return true;
        }
    }

    s_type = MAG_NONE;
    s_mag.dev.errors++;
    return false;
}

magType_t magGetType(void)
{
    return s_type;
}

bool magRead(magSample_t *out)
{
    return magReadDevice(&s_mag, out);
}

uint32_t magErrorCount(void)
{
    return s_mag.dev.errors;
}
