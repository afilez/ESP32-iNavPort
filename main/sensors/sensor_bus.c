/*
 * S4 - Sensor bus implementation.
 *
 * S4 is the orchestrator: it builds the candidate bus addresses for each class,
 * runs the driver_registry detect chain, and owns the schedule. Scheduling uses
 * platformMicros(); drivers use platformMillis() for sample timestamps. No
 * busy-wait and no retry loop: a failed device is retried at most once per
 * second from the next service call.
 *
 * The public surface in sensor_bus.h is unchanged; the typed device records
 * (sensor_dev.h) stay private to this file.
 */
#include "sensor_bus.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "accgyro_mpu_common.h"
#include "config/param.h"
#include "driver_registry.h"
#include "hal_i2c.h"
#include "platform.h"

/*
 * The firmware and the logger-aware host tests provide fcLogPrintf.  Some host
 * test binaries build the bus without fc_log.c, so the reference is weak and
 * the call is guarded; the same weak-symbol pattern is used in msp_fc.c.
 */
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

#define SENSOR_BUS_BARO_PERIOD_US 100000U
#define SENSOR_BUS_MAG_PERIOD_US 20000U
#define SENSOR_BUS_RETRY_US 1000000U
#define SENSOR_BUS_IMU_FROZEN_SAMPLES 10U

#define SENSOR_IMU_AXES 3
#define SENSOR_IMU_PERM_COUNT 6
#define SENSOR_IMU_SIGN_MAX 0x07

/*
 * imu_axis_perm encoding, identical to C4 mag_axis_perm: body axis i takes
 * sensor axis perm[i].  The C1 description carries the full table.
 */
static const uint8_t k_imuAxisPermutations[SENSOR_IMU_PERM_COUNT][SENSOR_IMU_AXES] = {
    { 0u, 1u, 2u },
    { 0u, 2u, 1u },
    { 1u, 0u, 2u },
    { 1u, 2u, 0u },
    { 2u, 0u, 1u },
    { 2u, 1u, 0u },
};

typedef struct {
    sensorProbeStatus_t status;
    uint8_t address;
    uint8_t whoAmI;
    bool whoAmIValid;
    const char *driverName;
} probeSummary_t;

static sensorHealth_t s_health;
static bool s_initialized;
static bool s_initResult;

static imuSample_t s_imu;
static baroSample_t s_baro;
static magSample_t s_mag;
static bool s_haveImu;
static bool s_haveBaro;
static bool s_haveMag;

static gyroDev_t s_gyroDev;
static baroDev_t s_baroDev;
static magDev_t s_magDev;
static probeSummary_t s_probeSummary[SENSOR_CLASS_COUNT];

static uint32_t s_imuRetryUs;
static uint32_t s_baroRetryUs;
static uint32_t s_magRetryUs;
static uint32_t s_baroLastStartUs;
static uint32_t s_magLastUs;

static uint8_t s_imuPerm[SENSOR_IMU_AXES] = { 0u, 1u, 2u };
static uint8_t s_imuSign;
static bool s_imuMountWarned;

static uint32_t s_imuSoakLastUs;
static bool s_imuSoakHaveLastUs;
static uint32_t s_imuSoakMaxGapUs;
static imuSample_t s_imuSoakPrev;
static bool s_imuSoakHavePrev;
static uint32_t s_imuSoakIdentical;
static bool s_imuSoakFrozen;

static void imuSoakReset(void)
{
    s_imuSoakLastUs = 0U;
    s_imuSoakHaveLastUs = false;
    s_imuSoakMaxGapUs = 0U;
    memset(&s_imuSoakPrev, 0, sizeof(s_imuSoakPrev));
    s_imuSoakHavePrev = false;
    s_imuSoakIdentical = 0U;
    s_imuSoakFrozen = false;
}

static bool imuPayloadEqual(const imuSample_t *a, const imuSample_t *b)
{
    return a->ax == b->ax && a->ay == b->ay && a->az == b->az &&
           a->gx == b->gx && a->gy == b->gy && a->gz == b->gz &&
           a->tempCentiC == b->tempCentiC;
}

static void imuSoakUpdate(const imuSample_t *sample, uint32_t nowUs)
{
    if (s_imuSoakHaveLastUs) {
        uint32_t gapUs = (uint32_t)(nowUs - s_imuSoakLastUs);

        if (gapUs > s_imuSoakMaxGapUs) {
            s_imuSoakMaxGapUs = gapUs;
        }
    }
    s_imuSoakLastUs = nowUs;
    s_imuSoakHaveLastUs = true;

    if (s_imuSoakHavePrev && imuPayloadEqual(&s_imuSoakPrev, sample)) {
        if (s_imuSoakIdentical < UINT32_MAX) {
            s_imuSoakIdentical++;
        }
    } else {
        s_imuSoakIdentical = 1U;
        s_imuSoakFrozen = false;
    }

    if (s_imuSoakIdentical >= SENSOR_BUS_IMU_FROZEN_SAMPLES) {
        s_imuSoakFrozen = true;
    }

    s_imuSoakPrev = *sample;
    s_imuSoakHavePrev = true;
}

static bool due(uint32_t nowUs, uint32_t lastUs, uint32_t periodUs)
{
    return (uint32_t)(nowUs - lastUs) >= periodUs;
}

static void imuMountLoad(void)
{
    int32_t perm = 0;
    int32_t sign = 0;

    if (!paramGet("imu_axis_perm", &perm) || !paramGet("imu_axis_sign", &sign)) {
        perm = 0;
        sign = 0;
    } else if (perm < 0 || perm >= SENSOR_IMU_PERM_COUNT ||
               sign < 0 || sign > SENSOR_IMU_SIGN_MAX) {
        if (!s_imuMountWarned) {
            if (fcLogPrintf != NULL) {
                fcLogPrintf("IMU mount invalid (perm %ld sign %ld), using identity\n",
                            (long)perm, (long)sign);
            }
            s_imuMountWarned = true;
        }
        perm = 0;
        sign = 0;
    }

    for (int axis = 0; axis < SENSOR_IMU_AXES; ++axis) {
        s_imuPerm[axis] = k_imuAxisPermutations[perm][axis];
    }
    s_imuSign = (uint8_t)sign;
}

static int16_t imuMapValue(int16_t value, bool invert)
{
    if (!invert) {
        return value;
    }
    return (value == INT16_MIN) ? INT16_MAX : (int16_t)(-(int32_t)value);
}

static void imuMountApply(imuSample_t *sample)
{
    int16_t accel[SENSOR_IMU_AXES] = { sample->ax, sample->ay, sample->az };
    int16_t gyro[SENSOR_IMU_AXES] = { sample->gx, sample->gy, sample->gz };
    int16_t mappedAccel[SENSOR_IMU_AXES];
    int16_t mappedGyro[SENSOR_IMU_AXES];

    if (s_imuPerm[0] == 0u && s_imuPerm[1] == 1u && s_imuPerm[2] == 2u &&
        s_imuSign == 0u) {
        return;
    }

    for (int axis = 0; axis < SENSOR_IMU_AXES; ++axis) {
        bool invert = (s_imuSign & (uint8_t)(1u << axis)) != 0u;

        mappedAccel[axis] = imuMapValue(accel[s_imuPerm[axis]], invert);
        mappedGyro[axis] = imuMapValue(gyro[s_imuPerm[axis]], invert);
    }

    sample->ax = mappedAccel[0];
    sample->ay = mappedAccel[1];
    sample->az = mappedAccel[2];
    sample->gx = mappedGyro[0];
    sample->gy = mappedGyro[1];
    sample->gz = mappedGyro[2];
}

static busDevice_t busDeviceFor(uint8_t address)
{
    busDevice_t bus;

    bus.type = SENSOR_BUS_I2C;
    bus.instance = SENSOR_I2C_BUS_INSTANCE;
    bus.address = address;
    return bus;
}

static int probeRank(sensorProbeStatus_t status)
{
    switch (status) {
    case SENSOR_PROBE_OK:
        return 4;
    case SENSOR_PROBE_INIT_FAILED:
        return 3;
    case SENSOR_PROBE_WRONG_ID:
        return 2;
    case SENSOR_PROBE_ABSENT:
    default:
        return 1;
    }
}

static void probeRecord(probeSummary_t *summary, uint8_t address,
                        const sensorDetectResult_t *result)
{
    /*
     * The chain is only called after halI2cProbe() acknowledged, so an ABSENT
     * result here means the address ACKed but no detector could read an id.
     * That is reported as wrong-id, keeping absent for "no ACK at all".
     */
    sensorProbeStatus_t effective =
        (result->status == SENSOR_PROBE_ABSENT) ? SENSOR_PROBE_WRONG_ID
                                               : result->status;

    if (probeRank(effective) > probeRank(summary->status)) {
        summary->status = effective;
        summary->address = address;
    }
    if (result->whoAmIValid) {
        summary->whoAmI = result->whoAmI;
        summary->whoAmIValid = true;
    }
    if (result->driverName != NULL) {
        summary->driverName = result->driverName;
    }
}

static void probeStore(sensorClass_t sensorClass, const probeSummary_t *summary)
{
    s_probeSummary[sensorClass] = *summary;
}

static bool accgyroInitDev(void)
{
    size_t count = 0U;
    const uint8_t *addresses =
        sensorCandidateAddresses(SENSOR_CLASS_ACCGYRO, &count);
    probeSummary_t summary = { SENSOR_PROBE_ABSENT, 0U, 0U, false, NULL };
    imuType_t requested = mpu6050RequestedType();

    if (addresses == NULL) {
        probeStore(SENSOR_CLASS_ACCGYRO, &summary);
        return false;
    }

    for (size_t i = 0; i < count; ++i) {
        busDevice_t bus;
        sensorDetectResult_t result;

        if (!halI2cProbe(addresses[i])) {
            continue;
        }
        bus = busDeviceFor(addresses[i]);
        if (requested == IMU_TYPE_AUTO) {
            if (sensorDetectAndInitChain(SENSOR_CLASS_ACCGYRO, &bus, &s_gyroDev,
                                         &result)) {
                probeRecord(&summary, addresses[i], &result);
                probeStore(SENSOR_CLASS_ACCGYRO, &summary);
                return true;
            }
        } else if (sensorAccgyroInitForType(&s_gyroDev, &bus, requested,
                                            &result)) {
            probeRecord(&summary, addresses[i], &result);
            probeStore(SENSOR_CLASS_ACCGYRO, &summary);
            return true;
        }
        probeRecord(&summary, addresses[i], &result);
    }

    probeStore(SENSOR_CLASS_ACCGYRO, &summary);
    return false;
}

static bool baroInitDev(void)
{
    size_t count = 0U;
    const uint8_t *addresses = sensorCandidateAddresses(SENSOR_CLASS_BARO, &count);
    probeSummary_t summary = { SENSOR_PROBE_ABSENT, 0U, 0U, false, NULL };

    if (addresses == NULL) {
        probeStore(SENSOR_CLASS_BARO, &summary);
        return false;
    }

    for (size_t i = 0; i < count; ++i) {
        busDevice_t bus;
        sensorDetectResult_t result;

        if (!halI2cProbe(addresses[i])) {
            continue;
        }
        bus = busDeviceFor(addresses[i]);
        if (sensorDetectAndInitChain(SENSOR_CLASS_BARO, &bus, &s_baroDev,
                                     &result)) {
            probeRecord(&summary, addresses[i], &result);
            probeStore(SENSOR_CLASS_BARO, &summary);
            return true;
        }
        probeRecord(&summary, addresses[i], &result);
    }

    probeStore(SENSOR_CLASS_BARO, &summary);
    return false;
}

static bool magInitDev(void)
{
    size_t count = 0U;
    const uint8_t *addresses =
        sensorCandidateAddresses(SENSOR_CLASS_COMPASS, &count);
    probeSummary_t summary = { SENSOR_PROBE_ABSENT, 0U, 0U, false, NULL };

    if (addresses == NULL) {
        probeStore(SENSOR_CLASS_COMPASS, &summary);
        return false;
    }

    /*
     * An AK8963 at 0x0C is only visible after the MPU aux I2C bus is routed
     * to the package pins. The MPU part owns INT_PIN_CFG and the compass part
     * cannot know the MPU address, so the orchestrator - the only owner of
     * both busDevice_t records - enables the bypass before probing. Without
     * an IMU there is nothing to enable and the directly addressed compass
     * parts are still probed below.
     */
    if (s_health.imuPresent) {
        (void)mpuSetI2cBypass(&s_gyroDev.dev.busDev, true);
    }

    for (size_t i = 0; i < count; ++i) {
        busDevice_t bus;
        sensorDetectResult_t result;

        if (!halI2cProbe(addresses[i])) {
            continue;
        }
        bus = busDeviceFor(addresses[i]);
        if (magDetectAndInit(&s_magDev, &bus, &result)) {
            probeRecord(&summary, addresses[i], &result);
            probeStore(SENSOR_CLASS_COMPASS, &summary);
            return true;
        }
        probeRecord(&summary, addresses[i], &result);
    }

    probeStore(SENSOR_CLASS_COMPASS, &summary);
    return false;
}

static void imuService(void)
{
    uint32_t nowUs = platformMicros();
    imuSample_t sample;

    if (!s_health.imuPresent) {
        if (!due(nowUs, s_imuRetryUs, SENSOR_BUS_RETRY_US)) {
            return;
        }
        if (!accgyroInitDev()) {
            s_health.imuErrors++;
            s_health.imuType = IMU_TYPE_UNKNOWN;
            s_imuRetryUs = nowUs;
            return;
        }
        s_health.imuPresent = true;
        s_health.imuType = s_gyroDev.type;
    }

    if (s_gyroDev.readFn != NULL && s_gyroDev.readFn(&s_gyroDev, &sample)) {
        imuMountApply(&sample);
        s_imu = sample;
        s_haveImu = true;
        s_health.imuSamples++;
        imuSoakUpdate(&sample, nowUs);
        return;
    }

    s_health.imuErrors++;
    s_health.imuPresent = false;
    s_health.imuType = IMU_TYPE_UNKNOWN;
    s_imuRetryUs = nowUs;
}

static void baroService(void)
{
    uint32_t nowUs = platformMicros();
    baroSample_t sample;
    uint32_t errorsBefore;

    if (!s_health.baroPresent) {
        if (!due(nowUs, s_baroRetryUs, SENSOR_BUS_RETRY_US)) {
            return;
        }
        if (!baroInitDev()) {
            s_health.baroErrors++;
            s_baroRetryUs = nowUs;
            return;
        }
        s_health.baroPresent = true;
        s_baroLastStartUs = nowUs - SENSOR_BUS_BARO_PERIOD_US;
    }

    errorsBefore = s_baroDev.dev.errors;

    if (due(nowUs, s_baroLastStartUs, SENSOR_BUS_BARO_PERIOD_US)) {
        if (s_baroDev.startFn != NULL && s_baroDev.startFn(&s_baroDev)) {
            s_baroLastStartUs = nowUs;
        }
    }

    if (s_baroDev.readFn != NULL && s_baroDev.readFn(&s_baroDev, &sample)) {
        s_baro = sample;
        s_haveBaro = true;
        s_health.baroSamples++;
    }

    uint32_t errors = s_baroDev.dev.errors - errorsBefore;
    if (errors != 0U) {
        s_health.baroErrors += errors;
        s_baroDev.dev.healthy = false;
        s_health.baroPresent = false;
        s_baroRetryUs = nowUs;
    }
}

static void magService(void)
{
    uint32_t nowUs = platformMicros();
    magSample_t sample;

    if (!s_health.magPresent) {
        if (!due(nowUs, s_magRetryUs, SENSOR_BUS_RETRY_US)) {
            return;
        }
        if (!magInitDev()) {
            s_health.magErrors++;
            s_magRetryUs = nowUs;
            return;
        }
        s_health.magPresent = true;
        s_magLastUs = nowUs - SENSOR_BUS_MAG_PERIOD_US;
    }

    if (!due(nowUs, s_magLastUs, SENSOR_BUS_MAG_PERIOD_US)) {
        return;
    }

    if (magReadDevice(&s_magDev, &sample)) {
        s_mag = sample;
        s_haveMag = true;
        s_health.magSamples++;
        s_magLastUs = nowUs;
        return;
    }

    s_health.magErrors++;
    s_magDev.dev.healthy = false;
    s_health.magPresent = false;
    s_magRetryUs = nowUs;
}

bool sensorBusInit(void)
{
    uint32_t nowUs;

    if (s_initialized) {
        return s_initResult;
    }

    memset(&s_health, 0, sizeof(s_health));
    memset(s_probeSummary, 0, sizeof(s_probeSummary));
    s_haveImu = false;
    s_haveBaro = false;
    s_haveMag = false;
    imuSoakReset();

    imuMountLoad();

    s_health.imuPresent = accgyroInitDev();
    s_health.imuType = s_health.imuPresent ? s_gyroDev.type : IMU_TYPE_UNKNOWN;
    s_health.baroPresent = baroInitDev();
    s_health.magPresent = magInitDev();

    nowUs = platformMicros();
    s_imuRetryUs = nowUs;
    s_baroRetryUs = nowUs;
    s_magRetryUs = nowUs;
    s_baroLastStartUs = nowUs - SENSOR_BUS_BARO_PERIOD_US;
    s_magLastUs = nowUs - SENSOR_BUS_MAG_PERIOD_US;

    s_initResult = s_health.imuPresent || s_health.baroPresent ||
                   s_health.magPresent;
    s_initialized = true;
    return s_initResult;
}

void sensorBusProcess500Hz(void)
{
    if (!s_initialized) {
        return;
    }

    imuService();
    baroService();
    magService();
}

void sensorBusProcess10Hz(void)
{
    if (!s_initialized) {
        return;
    }

    baroService();
}

bool sensorBusGetImu(imuSample_t *out)
{
    if (out == NULL || !s_health.imuPresent || !s_haveImu) {
        return false;
    }
    *out = s_imu;
    return true;
}

bool sensorBusGetBaro(baroSample_t *out)
{
    if (out == NULL || !s_health.baroPresent || !s_haveBaro) {
        return false;
    }
    *out = s_baro;
    return true;
}

bool sensorBusGetMag(magSample_t *out)
{
    if (out == NULL || !s_health.magPresent || !s_haveMag) {
        return false;
    }
    *out = s_mag;
    return true;
}

const sensorHealth_t *sensorBusHealth(void)
{
    return &s_health;
}

bool sensorBusGetStatus(sensorDevice_t device, sensorStatus_t *out)
{
    if (out == NULL) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->imuType = IMU_TYPE_UNKNOWN;
    out->imuName = imuTypeName(IMU_TYPE_UNKNOWN);
    switch (device) {
    case SENSOR_DEVICE_IMU:
        out->present = s_health.imuPresent;
        out->valid = s_health.imuPresent && s_haveImu;
        out->samples = s_health.imuSamples;
        out->errors = s_health.imuErrors;
        out->imuType = s_health.imuType;
        out->imuName = imuTypeName(s_health.imuType);
        out->maxGapUs = s_imuSoakMaxGapUs;
        out->frozen = s_imuSoakFrozen;
        if (out->valid) {
            out->ageMs = platformMillis() - s_imu.timestampMs;
        }
        return true;
    case SENSOR_DEVICE_BARO:
        out->present = s_health.baroPresent;
        out->valid = s_health.baroPresent && s_haveBaro;
        out->samples = s_health.baroSamples;
        out->errors = s_health.baroErrors;
        if (out->valid) {
            out->ageMs = platformMillis() - s_baro.timestampMs;
        }
        return true;
    case SENSOR_DEVICE_MAG:
        out->present = s_health.magPresent;
        out->valid = s_health.magPresent && s_haveMag;
        out->samples = s_health.magSamples;
        out->errors = s_health.magErrors;
        if (out->valid) {
            out->ageMs = platformMillis() - s_mag.timestampMs;
        }
        return true;
    default:
        return false;
    }
}

bool sensorBusProbeStatus(sensorClass_t sensorClass, sensorProbeStatus_t *status,
                          uint8_t *address, uint8_t *whoAmI, bool *whoAmIValid,
                          const char **driverName)
{
    if (sensorClass < 0 || sensorClass >= SENSOR_CLASS_COUNT || status == NULL) {
        return false;
    }

    *status = s_probeSummary[sensorClass].status;
    if (address != NULL) {
        *address = s_probeSummary[sensorClass].address;
    }
    if (whoAmI != NULL) {
        *whoAmI = s_probeSummary[sensorClass].whoAmI;
    }
    if (whoAmIValid != NULL) {
        *whoAmIValid = s_probeSummary[sensorClass].whoAmIValid;
    }
    if (driverName != NULL) {
        *driverName = s_probeSummary[sensorClass].driverName;
    }
    return true;
}

#if defined(TEST_MODE)
void sensorBusTestReset(void)
{
    memset(&s_health, 0, sizeof(s_health));
    memset(&s_imu, 0, sizeof(s_imu));
    memset(&s_baro, 0, sizeof(s_baro));
    memset(&s_mag, 0, sizeof(s_mag));
    memset(&s_gyroDev, 0, sizeof(s_gyroDev));
    memset(&s_baroDev, 0, sizeof(s_baroDev));
    memset(&s_magDev, 0, sizeof(s_magDev));
    memset(s_probeSummary, 0, sizeof(s_probeSummary));
    s_initialized = false;
    s_initResult = false;
    s_haveImu = false;
    s_haveBaro = false;
    s_haveMag = false;
    s_health.imuType = IMU_TYPE_UNKNOWN;
    s_imuRetryUs = 0;
    s_baroRetryUs = 0;
    s_magRetryUs = 0;
    s_baroLastStartUs = 0;
    s_magLastUs = 0;
    s_imuPerm[0] = 0u;
    s_imuPerm[1] = 1u;
    s_imuPerm[2] = 2u;
    s_imuSign = 0u;
    s_imuMountWarned = false;
    imuSoakReset();
}
#endif
