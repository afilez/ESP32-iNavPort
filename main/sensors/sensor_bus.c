/*
 * S4 - Sensor bus implementation.
 *
 * Scheduling uses platformMicros(); drivers use platformMillis() for sample
 * timestamps. No busy-wait and no retry loop: a failed device is retried at
 * most once per second from the next service call.
 */
#include "sensor_bus.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "config/param.h"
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

static sensorHealth_t s_health;
static bool s_initialized;
static bool s_initResult;

static imuSample_t s_imu;
static baroSample_t s_baro;
static magSample_t s_mag;
static bool s_haveImu;
static bool s_haveBaro;
static bool s_haveMag;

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

static void imuService(void)
{
    uint32_t nowUs = platformMicros();
    imuSample_t sample;

    if (!s_health.imuPresent) {
        if (!due(nowUs, s_imuRetryUs, SENSOR_BUS_RETRY_US)) {
            return;
        }
        if (!mpu6050Init()) {
            s_health.imuErrors++;
            s_health.imuType = IMU_TYPE_UNKNOWN;
            s_imuRetryUs = nowUs;
            return;
        }
        s_health.imuPresent = true;
        s_health.imuType = mpu6050DetectedType();
    }

    if (mpu6050Read(&sample)) {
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
        if (!bmp180Init()) {
            s_health.baroErrors++;
            s_baroRetryUs = nowUs;
            return;
        }
        s_health.baroPresent = true;
        s_baroLastStartUs = nowUs - SENSOR_BUS_BARO_PERIOD_US;
    }

    errorsBefore = bmp180ErrorCount();

    if (due(nowUs, s_baroLastStartUs, SENSOR_BUS_BARO_PERIOD_US)) {
        if (bmp180StartConversion()) {
            s_baroLastStartUs = nowUs;
        }
    }

    if (bmp180Poll(&sample)) {
        s_baro = sample;
        s_haveBaro = true;
        s_health.baroSamples++;
    }

    uint32_t errors = bmp180ErrorCount() - errorsBefore;
    if (errors != 0U) {
        s_health.baroErrors += errors;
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
        if (!magInit()) {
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

    if (magRead(&sample)) {
        s_mag = sample;
        s_haveMag = true;
        s_health.magSamples++;
        s_magLastUs = nowUs;
        return;
    }

    s_health.magErrors++;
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
    s_haveImu = false;
    s_haveBaro = false;
    s_haveMag = false;
    imuSoakReset();

    imuMountLoad();

    s_health.imuPresent = mpu6050Init();
    s_health.imuType = s_health.imuPresent ? mpu6050DetectedType()
                                           : IMU_TYPE_UNKNOWN;
    s_health.baroPresent = bmp180Init();
    s_health.magPresent = magInit();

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

#if defined(TEST_MODE)
void sensorBusTestReset(void)
{
    memset(&s_health, 0, sizeof(s_health));
    memset(&s_imu, 0, sizeof(s_imu));
    memset(&s_baro, 0, sizeof(s_baro));
    memset(&s_mag, 0, sizeof(s_mag));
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
