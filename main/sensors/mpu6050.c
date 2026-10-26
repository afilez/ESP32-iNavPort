/*
 * S1 - Legacy IMU entry points, now a thin front end over the accgyro detect
 * chain. The per-part detect/init/read live in accgyro_mpu6050.c,
 * accgyro_mpu6500.c, accgyro_mpu9250.c and accgyro_icm20602.c; this file only keeps the public
 * mpu6050.h contract used by the MSP snapshot, calibration and the host tests.
 */
#include "mpu6050.h"

#include "accgyro_mpu_common.h"
#include "driver_registry.h"
#include "hal_i2c.h"

#define IMU_PARAM_NAME "imu_type"

/*
 * C1 is an optional link dependency: test targets that compile this driver
 * alone must still link. The pattern matches main/pwm/pwm_output.c.
 */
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

static bool knownWhoAmI(uint8_t id)
{
    size_t count = 0U;
    const accgyroDriver_t *table = sensorAccgyroDrivers(&count);

    for (size_t i = 0; i < count; ++i) {
        if (table[i].whoAmI == id) {
            return true;
        }
    }
    return false;
}

static bool detectAt(const busDevice_t *bus, imuType_t type,
                     sensorDetectResult_t *result)
{
    if (type == IMU_TYPE_AUTO) {
        return sensorDetectAndInitChain(SENSOR_CLASS_ACCGYRO, (busDevice_t *)bus,
                                        &s_gyro, result);
    }
    return sensorAccgyroInitForType(&s_gyro, bus, type, result);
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
        sensorDetectResult_t result;
        bool ok;

        if (!halI2cProbe(addresses[i])) {
            continue;
        }
        anyAck = true;
        bus.type = SENSOR_BUS_I2C;
        bus.instance = SENSOR_I2C_BUS_INSTANCE;
        bus.address = addresses[i];

        ok = detectAt(&bus, type, &result);
        if (result.whoAmIValid) {
            sawId = true;
            if (knownWhoAmI(result.whoAmI)) {
                idKnown = true;
            }
        }

        if (result.status == SENSOR_PROBE_INIT_FAILED ||
            (ok && s_gyro.initFn != NULL && !s_gyro.dev.healthy)) {
            s_probeStatus = IMU_PROBE_CONFIG_FAILED;
            s_gyro.dev.errors++;
            return false;
        }
        if (ok && result.status == SENSOR_PROBE_OK) {
            s_detected = s_gyro.type;
            s_ready = true;
            s_probeStatus = IMU_PROBE_OK;
            return true;
        }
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
    if (out == NULL || !s_ready || s_gyro.readFn == NULL) {
        return false;
    }
    return s_gyro.readFn(&s_gyro, out);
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
