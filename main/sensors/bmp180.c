/*
 * S2 - Legacy barometer entry points, now a thin front end over the baro
 * detect chain. The part driver is baro_bmp180.c; this file keeps the
 * bmp180.h contract used by the host tests and any legacy caller.
 */
#include "bmp180.h"

#include "baro_bmp180.h"
#include "driver_registry.h"
#include "hal_i2c.h"

static baroDev_t s_baro;

bool bmp180Init(void)
{
    size_t count = 0U;
    const uint8_t *addresses = sensorCandidateAddresses(SENSOR_CLASS_BARO, &count);
    bool initFailed = false;

    if (addresses == NULL) {
        s_baro.dev.errors++;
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

        if (sensorDetectAndInitChain(SENSOR_CLASS_BARO, &bus, &s_baro, &result)) {
            return true;
        }
        if (result.status == SENSOR_PROBE_INIT_FAILED) {
            initFailed = true;
        }
    }

    if (!initFailed) {
        s_baro.dev.errors++;
    }
    return false;
}

bool bmp180StartConversion(void)
{
    return bmp180BaroStart(&s_baro);
}

bool bmp180Poll(baroSample_t *out)
{
    return bmp180BaroPoll(&s_baro, out);
}

uint32_t bmp180ErrorCount(void)
{
    return s_baro.dev.errors;
}
