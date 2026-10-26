#include "unity.h"
#include "mpu6050.h"
#include "mocks/mock_i2c.h"

#include <stdint.h>

static uint32_t s_nowMs;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

void setUp(void)
{
    mockI2cReset();
    mockI2cSetDevice(0x68, true);
    mockI2cSetRegister(0x68, 0x75, 0x68);
    s_nowMs = 1000;
}

void tearDown(void)
{
}

static void set16(uint8_t addr, uint8_t reg, int16_t value)
{
    mockI2cSetRegister(addr, reg, (uint8_t)((uint16_t)value >> 8));
    mockI2cSetRegister(addr, (uint8_t)(reg + 1), (uint8_t)((uint16_t)value & 0xFF));
}

static void setBurst(int16_t ax, int16_t ay, int16_t az, int16_t temp,
                     int16_t gx, int16_t gy, int16_t gz)
{
    set16(0x68, 0x3B, ax);
    set16(0x68, 0x3D, ay);
    set16(0x68, 0x3F, az);
    set16(0x68, 0x41, temp);
    set16(0x68, 0x43, gx);
    set16(0x68, 0x45, gy);
    set16(0x68, 0x47, gz);
}

static void test_init_detects_correct_id(void)
{
    TEST_ASSERT_TRUE(mpu6050Init());
}

static void test_init_rejects_wrong_id(void)
{
    uint32_t before = mpu6050ErrorCount();
    mockI2cSetRegister(0x68, 0x75, 0x69);
    TEST_ASSERT_FALSE(mpu6050Init());
    TEST_ASSERT_EQUAL_UINT32(before + 1, mpu6050ErrorCount());
}

static void test_burst_decode(void)
{
    imuSample_t sample;
    TEST_ASSERT_TRUE(mpu6050Init());
    setBurst(0x4000, -0x4000, 0x7FFF, 0, -0x8000, 0x7FFF, 0);

    TEST_ASSERT_TRUE(mpu6050Read(&sample));
    TEST_ASSERT_EQUAL_INT16(16384, sample.ax);
    TEST_ASSERT_EQUAL_INT16(-16384, sample.ay);
    TEST_ASSERT_EQUAL_INT16(32767, sample.az);
    TEST_ASSERT_EQUAL_INT16(-32768, sample.gx);
    TEST_ASSERT_EQUAL_INT16(32767, sample.gy);
    TEST_ASSERT_EQUAL_INT16(0, sample.gz);
    TEST_ASSERT_EQUAL_INT16(3653, sample.tempCentiC);
    TEST_ASSERT_EQUAL_UINT32(1000, sample.timestampMs);
}

static void test_read_failure_keeps_output(void)
{
    imuSample_t sample;
    sample.ax = 111;
    sample.gx = 222;
    sample.timestampMs = 333;
    uint32_t before = mpu6050ErrorCount();

    TEST_ASSERT_TRUE(mpu6050Init());
    mockI2cSetTimeout(0x68, true);
    TEST_ASSERT_FALSE(mpu6050Read(&sample));
    TEST_ASSERT_EQUAL_INT16(111, sample.ax);
    TEST_ASSERT_EQUAL_INT16(222, sample.gx);
    TEST_ASSERT_EQUAL_UINT32(333, sample.timestampMs);
    TEST_ASSERT_EQUAL_UINT32(before + 1, mpu6050ErrorCount());
}

static void test_read_requires_init(void)
{
    imuSample_t sample;
    mockI2cSetDevice(0x68, false);
    TEST_ASSERT_FALSE(mpu6050Init());
    TEST_ASSERT_FALSE(mpu6050Read(&sample));
}

static void test_auto_detects_mpu6050(void)
{
    mockI2cSetRegister(0x68, 0x75, 0x68);
    TEST_ASSERT_TRUE(mpu6050Init());
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6050, mpu6050DetectedType());
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_OK, mpu6050ProbeStatus());
    TEST_ASSERT_EQUAL_STRING("MPU6050", imuTypeName(mpu6050DetectedType()));
}

static void test_auto_detects_mpu6500(void)
{
    mockI2cSetRegister(0x68, 0x75, 0x70);
    TEST_ASSERT_TRUE(mpu6050Init());
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6500, mpu6050DetectedType());
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_OK, mpu6050ProbeStatus());
    TEST_ASSERT_EQUAL_STRING("MPU6500", imuTypeName(mpu6050DetectedType()));
}

static void test_auto_detects_icm20602(void)
{
    mockI2cSetRegister(0x68, 0x75, 0x12);
    TEST_ASSERT_TRUE(mpu6050Init());
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_ICM20602, mpu6050DetectedType());
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_OK, mpu6050ProbeStatus());
    TEST_ASSERT_EQUAL_STRING("ICM20602", imuTypeName(mpu6050DetectedType()));
}

static void test_forced_match_succeeds(void)
{
    mockI2cSetRegister(0x68, 0x75, 0x70);
    TEST_ASSERT_TRUE(mpu6050InitForType(IMU_TYPE_MPU6500));
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6500, mpu6050DetectedType());
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_OK, mpu6050ProbeStatus());
}

static void test_forced_mismatch_fails(void)
{
    uint32_t before = mpu6050ErrorCount();

    mockI2cSetRegister(0x68, 0x75, 0x70);
    TEST_ASSERT_FALSE(mpu6050InitForType(IMU_TYPE_MPU6050));
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_TYPE_MISMATCH, mpu6050ProbeStatus());
    TEST_ASSERT_EQUAL_UINT32(before + 1, mpu6050ErrorCount());
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_UNKNOWN, mpu6050DetectedType());
}

static void test_forced_icm20602_mismatch_fails(void)
{
    mockI2cSetRegister(0x68, 0x75, 0x12);
    TEST_ASSERT_FALSE(mpu6050InitForType(IMU_TYPE_MPU6500));
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_TYPE_MISMATCH, mpu6050ProbeStatus());
}

static void test_unknown_who_am_i_fails_auto(void)
{
    uint32_t before = mpu6050ErrorCount();

    mockI2cSetRegister(0x68, 0x75, 0x55);
    TEST_ASSERT_FALSE(mpu6050Init());
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_UNKNOWN_ID, mpu6050ProbeStatus());
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_UNKNOWN, mpu6050DetectedType());
    TEST_ASSERT_EQUAL_UINT32(before + 1, mpu6050ErrorCount());
}

static void test_absent_device_reports_no_device(void)
{
    uint32_t before = mpu6050ErrorCount();

    mockI2cSetDevice(0x68, false);
    TEST_ASSERT_FALSE(mpu6050Init());
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_NO_DEVICE, mpu6050ProbeStatus());
    TEST_ASSERT_EQUAL_UINT32(before + 1, mpu6050ErrorCount());
}

static void test_forced_type_reads_sample(void)
{
    imuSample_t sample;

    mockI2cSetRegister(0x68, 0x75, 0x12);
    TEST_ASSERT_TRUE(mpu6050InitForType(IMU_TYPE_ICM20602));
    setBurst(1, 2, 3, 4, 5, 6, 7);

    TEST_ASSERT_TRUE(mpu6050Read(&sample));
    TEST_ASSERT_EQUAL_INT16(1, sample.ax);
    TEST_ASSERT_EQUAL_INT16(7, sample.gz);
}

static void test_names(void)
{
    TEST_ASSERT_EQUAL_STRING("auto", imuTypeName(IMU_TYPE_AUTO));
    TEST_ASSERT_EQUAL_STRING("unknown", imuTypeName(IMU_TYPE_UNKNOWN));
    TEST_ASSERT_EQUAL_STRING("MPU6050", imuTypeName(IMU_TYPE_MPU6050));
    TEST_ASSERT_EQUAL_STRING("MPU6500", imuTypeName(IMU_TYPE_MPU6500));
    TEST_ASSERT_EQUAL_STRING("ICM20602", imuTypeName(IMU_TYPE_ICM20602));

    TEST_ASSERT_EQUAL_STRING("ok", imuProbeStatusName(IMU_PROBE_OK));
    TEST_ASSERT_EQUAL_STRING("no device", imuProbeStatusName(IMU_PROBE_NO_DEVICE));
    TEST_ASSERT_EQUAL_STRING("unknown id", imuProbeStatusName(IMU_PROBE_UNKNOWN_ID));
    TEST_ASSERT_EQUAL_STRING("type mismatch",
                             imuProbeStatusName(IMU_PROBE_TYPE_MISMATCH));
    TEST_ASSERT_EQUAL_STRING("config failed",
                             imuProbeStatusName(IMU_PROBE_CONFIG_FAILED));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_detects_correct_id);
    RUN_TEST(test_init_rejects_wrong_id);
    RUN_TEST(test_burst_decode);
    RUN_TEST(test_read_failure_keeps_output);
    RUN_TEST(test_read_requires_init);
    RUN_TEST(test_auto_detects_mpu6050);
    RUN_TEST(test_auto_detects_mpu6500);
    RUN_TEST(test_auto_detects_icm20602);
    RUN_TEST(test_forced_match_succeeds);
    RUN_TEST(test_forced_mismatch_fails);
    RUN_TEST(test_forced_icm20602_mismatch_fails);
    RUN_TEST(test_unknown_who_am_i_fails_auto);
    RUN_TEST(test_absent_device_reports_no_device);
    RUN_TEST(test_forced_type_reads_sample);
    RUN_TEST(test_names);
    return UNITY_END();
}
