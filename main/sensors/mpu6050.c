/*
 * S1 - MPU-family public entry points.
 *
 * Probe, detect, status and the 14-byte read live here. The per-part register
 * sequences are the single shared implementation in
 * accgyro_mpu_common.c:mpuPartInit(), called both from these entry points and
 * from the sensor-bus registry chain, so the two paths cannot diverge. That
 * implementation follows iNav accgyro_mpu6050.c:63-113,
 * accgyro_mpu6500.c:77-109 (which also serves the ICM20602) and
 * accgyro_mpu9250.c:78-95.
 */
#include "mpu6050.h"

#include "accgyro_mpu_common.h"
#include "driver_registry.h"
#include "hal_i2c.h"

#define IMU_PARAM_NAME "imu_type"

extern bool paramGet(const char *name, int32_t *out) __attribute__((weak));

static gyroDev_t s_gyro;
static bool s_ready;
static imuType_t s_detected = IMU_TYPE_UNKNOWN;
static imuProbeStatus_t s_probeStatus = IMU_PROBE_NO_DEVICE;

imuType_t mpu6050RequestedType(void)
{
    int32_t value = 0;

    if (paramGet == NULL || !paramGet(IMU_PARAM_NAME, &value)) {
        return IMU_TYPE_AUTO;
    }

    switch (value) {
    case IMU_TYPE_MPU6050:
        return IMU_TYPE_MPU6050;
    case IMU_TYPE_MPU6500:
        return IMU_TYPE_MPU6500;
    case IMU_TYPE_ICM20602:
        return IMU_TYPE_ICM20602;
    case IMU_TYPE_MPU9250:
        return IMU_TYPE_MPU9250;
    default:
        return IMU_TYPE_AUTO;
    }
}

static imuType_t typeFromWhoAmI(uint8_t id)
{
    switch (id) {
    case IMU_WHO_AM_I_MPU6050:
        return IMU_TYPE_MPU6050;
    case IMU_WHO_AM_I_MPU6500:
        return IMU_TYPE_MPU6500;
    case IMU_WHO_AM_I_MPU9250:
    case 0x73U: /* MPU9255 shares the MPU9250 driver; iNav accgyro_mpu.h:22-24. */
        return IMU_TYPE_MPU9250;
    case IMU_WHO_AM_I_ICM20602:
        return IMU_TYPE_ICM20602;
    default:
        return IMU_TYPE_UNKNOWN;
    }
}

bool mpu6050InitForType(imuType_t type)
{
    size_t count = 0U;
    const uint8_t *addresses;
    bool anyAck = false;
    bool sawId = false;
    bool idKnown = false;

    s_ready = false;
    s_detected = IMU_TYPE_UNKNOWN;

    addresses = sensorCandidateAddresses(SENSOR_CLASS_ACCGYRO, &count);
    if (addresses == NULL) {
        s_probeStatus = IMU_PROBE_NO_DEVICE;
        s_gyro.dev.errors++;
        return false;
    }

    for (size_t i = 0; i < count; ++i) {
        busDevice_t bus;
        uint8_t whoAmI = 0U;
        imuType_t detected;

        if (!halI2cProbe(addresses[i])) {
            continue;
        }
        anyAck = true;
        bus.type = SENSOR_BUS_I2C;
        bus.instance = SENSOR_I2C_BUS_INSTANCE;
        bus.address = addresses[i];

        if (!mpuWhoAmIRead(&bus, &whoAmI)) {
            continue;
        }
        sawId = true;
        detected = typeFromWhoAmI(whoAmI);
        if (detected != IMU_TYPE_UNKNOWN) {
            idKnown = true;
        }

        if (type != IMU_TYPE_AUTO && detected != type) {
            if (detected != IMU_TYPE_UNKNOWN) {
                s_probeStatus = IMU_PROBE_TYPE_MISMATCH;
            }
            continue;
        }
        if (detected == IMU_TYPE_UNKNOWN) {
            continue;
        }

        s_gyro.dev.busDev = bus;
        s_gyro.dev.whoAmI = whoAmI;
        s_gyro.dev.whoAmIValid = true;
        s_gyro.type = detected;

        if (!mpuPartInit(&bus, detected)) {
            s_probeStatus = IMU_PROBE_CONFIG_FAILED;
            s_gyro.dev.healthy = false;
            s_gyro.dev.errors++;
            return false;
        }

        s_gyro.dev.healthy = true;
        s_detected = detected;
        s_ready = true;
        s_probeStatus = IMU_PROBE_OK;
        return true;
    }

    if (!anyAck || !sawId) {
        s_probeStatus = IMU_PROBE_NO_DEVICE;
    } else if (type != IMU_TYPE_AUTO && idKnown) {
        s_probeStatus = IMU_PROBE_TYPE_MISMATCH;
    } else {
        s_probeStatus = IMU_PROBE_UNKNOWN_ID;
    }
    s_gyro.dev.errors++;
    return false;
}

bool mpu6050Init(void)
{
    return mpu6050InitForType(mpu6050RequestedType());
}

bool mpu6050Read(imuSample_t *out)
{
    if (out == NULL || !s_ready) {
        return false;
    }
    if (!mpuReadSample(&s_gyro.dev.busDev, out)) {
        s_gyro.dev.errors++;
        return false;
    }
    return true;
}

uint32_t mpu6050ErrorCount(void)
{
    return s_gyro.dev.errors;
}

imuType_t mpu6050DetectedType(void)
{
    return s_detected;
}

imuProbeStatus_t mpu6050ProbeStatus(void)
{
    return s_probeStatus;
}

const char *imuTypeName(imuType_t type)
{
    switch (type) {
    case IMU_TYPE_AUTO:
        return "auto";
    case IMU_TYPE_MPU6050:
        return "MPU6050";
    case IMU_TYPE_MPU6500:
        return "MPU6500";
    case IMU_TYPE_ICM20602:
        return "ICM20602";
    case IMU_TYPE_MPU9250:
        return "MPU9250";
    default:
        return "unknown";
    }
}

const char *imuProbeStatusName(imuProbeStatus_t status)
{
    switch (status) {
    case IMU_PROBE_OK:
        return "ok";
    case IMU_PROBE_NO_DEVICE:
        return "no device";
    case IMU_PROBE_UNKNOWN_ID:
        return "unknown id";
    case IMU_PROBE_TYPE_MISMATCH:
        return "type mismatch";
    case IMU_PROBE_CONFIG_FAILED:
        return "config failed";
    default:
        return "?";
    }
}
