#include "unity.h"
#include "mpu6050.h"
#include "mocks/fake_clock.h"
#include "mocks/mock_i2c.h"

#include <stdint.h>

uint8_t mockI2cGetRegister(uint8_t addr, uint8_t reg);
void mockI2cFailRegisterWrite(uint8_t addr, uint8_t reg, int count);
int mockI2cSpeedChangeCount(void);
uint32_t mockI2cSpeedAt(int index);
uint32_t mockI2cCurrentSpeed(void);
int mockI2cWriteCount(uint8_t addr, uint8_t reg, uint8_t value);

void setUp(void)
{
    mockI2cReset();
    mockI2cSetDevice(0x68, true);
    mockI2cSetRegister(0x68, 0x75, 0x68);
    fakeClockReset(1000U);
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
    TEST_ASSERT_EQUAL_UINT32(1150, sample.timestampMs);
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

static void test_mpu6050_reset_delay_and_speed_switch(void)
{
    uint32_t start = fakeClockNowMs();

    TEST_ASSERT_TRUE(mpu6050InitForType(IMU_TYPE_MPU6050));

    TEST_ASSERT_EQUAL_UINT32(150U, fakeClockNowMs() - start);
    TEST_ASSERT_EQUAL_INT(2, mockI2cSpeedChangeCount());
    TEST_ASSERT_EQUAL_UINT32(400000U, mockI2cSpeedAt(0));
    TEST_ASSERT_EQUAL_UINT32(400000U, mockI2cSpeedAt(1));
    TEST_ASSERT_EQUAL_UINT32(400000U, mockI2cCurrentSpeed());

    TEST_ASSERT_GREATER_OR_EQUAL_INT(1, mockI2cWriteCount(0x68, 0x6B, 0x80U));
    TEST_ASSERT_EQUAL_UINT8(0x03U, mockI2cGetRegister(0x68, 0x6B));
    TEST_ASSERT_EQUAL_INT(0, mockI2cWriteCount(0x68, 0x68, 0x07U));
    TEST_ASSERT_EQUAL_UINT8(1U, mockI2cGetRegister(0x68, 0x19));
    TEST_ASSERT_EQUAL_UINT8(0x04U, mockI2cGetRegister(0x68, 0x1A));
    TEST_ASSERT_EQUAL_UINT8(0x18U, mockI2cGetRegister(0x68, 0x1B));
    TEST_ASSERT_EQUAL_UINT8(0x18U, mockI2cGetRegister(0x68, 0x1C));
    TEST_ASSERT_EQUAL_UINT8(0x02U, mockI2cGetRegister(0x68, 0x37));
    TEST_ASSERT_EQUAL_UINT8(0U, mockI2cGetRegister(0x68, 0x68));
}

static void test_mpu6500_uses_signal_path_reset(void)
{
    uint32_t start = fakeClockNowMs();

    mockI2cSetRegister(0x68, 0x75, 0x70);
    TEST_ASSERT_TRUE(mpu6050InitForType(IMU_TYPE_MPU6500));

    TEST_ASSERT_EQUAL_UINT32(460U, fakeClockNowMs() - start);
    TEST_ASSERT_EQUAL_UINT8(0x07U, mockI2cGetRegister(0x68, 0x68));
    TEST_ASSERT_EQUAL_UINT8(0x01U, mockI2cGetRegister(0x68, 0x6B));
    TEST_ASSERT_EQUAL_UINT8(1U, mockI2cGetRegister(0x68, 0x19));
    TEST_ASSERT_EQUAL_UINT8(0x04U, mockI2cGetRegister(0x68, 0x1A));
    TEST_ASSERT_EQUAL_INT(2, mockI2cSpeedChangeCount());
    TEST_ASSERT_EQUAL_UINT32(400000U, mockI2cCurrentSpeed());
}

static void test_icm20602_uses_its_own_entry_point(void)
{
    uint32_t start = fakeClockNowMs();

    mockI2cSetRegister(0x68, 0x75, 0x12);
    TEST_ASSERT_TRUE(mpu6050InitForType(IMU_TYPE_ICM20602));

    TEST_ASSERT_EQUAL_UINT32(460U, fakeClockNowMs() - start);
    TEST_ASSERT_EQUAL_UINT8(0x07U, mockI2cGetRegister(0x68, 0x68));
    TEST_ASSERT_EQUAL_UINT8(0x01U, mockI2cGetRegister(0x68, 0x6B));
    TEST_ASSERT_EQUAL_INT(2, mockI2cSpeedChangeCount());
}

static void test_mpu9250_keeps_reset_and_signal_path(void)
{
    uint32_t start = fakeClockNowMs();

    mockI2cSetRegister(0x68, 0x75, 0x71);
    TEST_ASSERT_TRUE(mpu6050InitForType(IMU_TYPE_MPU9250));

    TEST_ASSERT_EQUAL_UINT32(300U, fakeClockNowMs() - start);
    TEST_ASSERT_EQUAL_UINT8(0x07U, mockI2cGetRegister(0x68, 0x68));
    TEST_ASSERT_EQUAL_UINT8(0x01U, mockI2cGetRegister(0x68, 0x6B));
    TEST_ASSERT_EQUAL_INT(2, mockI2cSpeedChangeCount());
}

static void test_init_write_failure_reports_config_failed(void)
{
    uint32_t before = mpu6050ErrorCount();

    mockI2cFailRegisterWrite(0x68, 0x1A, 1);
    TEST_ASSERT_FALSE(mpu6050Init());
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_CONFIG_FAILED, mpu6050ProbeStatus());
    TEST_ASSERT_EQUAL_UINT32(before + 1, mpu6050ErrorCount());
    TEST_ASSERT_EQUAL_UINT32(400000U, mockI2cCurrentSpeed());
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
    RUN_TEST(test_mpu6050_reset_delay_and_speed_switch);
    RUN_TEST(test_mpu6500_uses_signal_path_reset);
    RUN_TEST(test_icm20602_uses_its_own_entry_point);
    RUN_TEST(test_mpu9250_keeps_reset_and_signal_path);
    RUN_TEST(test_init_write_failure_reports_config_failed);
    RUN_TEST(test_names);
    return UNITY_END();
}
