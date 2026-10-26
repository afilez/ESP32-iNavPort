#include "mpu6050.h"

#include "hal_i2c.h"
#include "platform.h"

#define MPU_ADDR 0x68
#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_INT_PIN_CFG 0x37
#define REG_PWR_MGMT_1 0x6B
#define REG_WHO_AM_I 0x75

/*
 * MPU6050 register map 4.6 (RM-MPU-6000A-00): INT_PIN_CFG bit 1 BYPASS_EN
 * connects the auxiliary I2C pins to the host bus while the MPU6050 stays out
 * of I2C master mode. The register resets to 0x00; the other bits only affect
 * the interrupt pin, which this target does not use.
 */
#define INT_PIN_CFG_BYPASS_EN 0x02

#define IMU_PARAM_NAME "imu_type"

/*
 * C1 is an optional link dependency: test targets that compile this driver
 * alone must still link. The pattern matches main/pwm/pwm_output.c.
 */
extern bool paramGet(const char *name, int32_t *out) __attribute__((weak));
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

static uint32_t s_errors;
static bool s_ready;
static imuType_t s_detected = IMU_TYPE_UNKNOWN;
static imuProbeStatus_t s_probeStatus = IMU_PROBE_NO_DEVICE;

static bool writeReg(uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };
    return halI2cWrite(MPU_ADDR, buf, sizeof(buf));
}

static imuType_t typeFromWhoAmI(uint8_t id)
{
    switch (id) {
    case IMU_WHO_AM_I_MPU6050:
        return IMU_TYPE_MPU6050;
    case IMU_WHO_AM_I_MPU6500:
        return IMU_TYPE_MPU6500;
    case IMU_WHO_AM_I_ICM20602:
        return IMU_TYPE_ICM20602;
    default:
        return IMU_TYPE_UNKNOWN;
    }
}

static imuType_t requestedType(void)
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
    default:
        return IMU_TYPE_AUTO;
    }
}

static bool configure(void)
{
    /*
     * MPU6050 register map 4.2 (RM-MPU-6000A-00), MPU6500 register map 2.1
     * (RM-MPU-6500A-00) and ICM20602 register map 1.0 (RM-ICM-20602A-00) use
     * the same addresses and encodings for these five writes. No per-part
     * difference is implemented.
     */
    uint8_t preBypass = 0;
    uint8_t postBypass = 0;

    if (!writeReg(REG_PWR_MGMT_1, 0x01) ||
        !writeReg(REG_SMPLRT_DIV, 0x00) ||
        !writeReg(REG_CONFIG, 0x04) ||
        !writeReg(REG_GYRO_CONFIG, 0x18) ||
        !writeReg(REG_ACCEL_CONFIG, 0x18)) {
        return false;
    }

    (void)halI2cRead(MPU_ADDR, REG_INT_PIN_CFG, &preBypass, 1);
    if (!writeReg(REG_INT_PIN_CFG, INT_PIN_CFG_BYPASS_EN)) {
        return false;
    }
    (void)halI2cRead(MPU_ADDR, REG_INT_PIN_CFG, &postBypass, 1);
    if (fcLogPrintf != NULL) {
        fcLogPrintf("MPU6050 INT_PIN_CFG pre=0x%02X post=0x%02X\n",
                    (unsigned)preBypass, (unsigned)postBypass);
    }

    return true;
}

bool mpu6050InitForType(imuType_t type)
{
    uint8_t id = 0;
    imuType_t detected;

    s_ready = false;
    s_detected = IMU_TYPE_UNKNOWN;

    if (!halI2cProbe(MPU_ADDR) ||
        !halI2cRead(MPU_ADDR, REG_WHO_AM_I, &id, 1)) {
        s_probeStatus = IMU_PROBE_NO_DEVICE;
        s_errors++;
        return false;
    }

    detected = typeFromWhoAmI(id);
    if (detected == IMU_TYPE_UNKNOWN) {
        s_probeStatus = IMU_PROBE_UNKNOWN_ID;
        s_errors++;
        return false;
    }
    if (type != IMU_TYPE_AUTO && type != detected) {
        s_probeStatus = IMU_PROBE_TYPE_MISMATCH;
        s_errors++;
        return false;
    }
    if (!configure()) {
        s_probeStatus = IMU_PROBE_CONFIG_FAILED;
        s_errors++;
        return false;
    }

    s_detected = detected;
    s_probeStatus = IMU_PROBE_OK;
    s_ready = true;
    return true;
}

bool mpu6050Init(void)
{
    return mpu6050InitForType(requestedType());
}

bool mpu6050Read(imuSample_t *out)
{
    uint8_t buf[14];
    imuSample_t sample;

    if (out == NULL || !s_ready) {
        return false;
    }
    if (!halI2cRead(MPU_ADDR, REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
        s_errors++;
        return false;
    }

    sample.ax = (int16_t)((buf[0] << 8) | buf[1]);
    sample.ay = (int16_t)((buf[2] << 8) | buf[3]);
    sample.az = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t rawTemp = (int16_t)((buf[6] << 8) | buf[7]);
    sample.gx = (int16_t)((buf[8] << 8) | buf[9]);
    sample.gy = (int16_t)((buf[10] << 8) | buf[11]);
    sample.gz = (int16_t)((buf[12] << 8) | buf[13]);
    sample.tempCentiC = (int16_t)(((int32_t)rawTemp * 100 + 170) / 340 + 3653);
    sample.timestampMs = platformMillis();

    *out = sample;
    return true;
}

uint32_t mpu6050ErrorCount(void)
{
    return s_errors;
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
