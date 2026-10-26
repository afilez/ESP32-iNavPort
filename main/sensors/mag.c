/*
 * S3 - Compass class entry points.
 *
 * mag.c is the compass registry front end: the part drivers
 * (compass_qmc5883l.c, compass_hmc5883l.c) are reached only through
 * driver_registry.c from here, never directly from sensor_bus.c. The legacy
 * mag.h API at the bottom keeps the host tests working on a private device.
 */
#include "mag.h"

#include "driver_registry.h"
#include "hal_i2c.h"
#include "platform.h"

static magDev_t s_mag;
static magType_t s_type = MAG_NONE;

bool magDetectAndInit(magDev_t *mag, busDevice_t *bus,
                      sensorDetectResult_t *result)
{
    return sensorDetectAndInitChain(SENSOR_CLASS_COMPASS, bus, mag, result);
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
