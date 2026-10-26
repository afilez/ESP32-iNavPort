#include "unity.h"
#include "mag.h"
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
    s_nowMs = 2000;
}

void tearDown(void)
{
}

static void setQmcDevice(void)
{
    mockI2cSetDevice(0x0D, true);
    mockI2cSetRegister(0x0D, 0x0D, 0xFF);
}

static void setHmcDevice(void)
{
    mockI2cSetDevice(0x1E, true);
    mockI2cSetRegister(0x1E, 0x0A, 'H');
    mockI2cSetRegister(0x1E, 0x0B, '4');
    mockI2cSetRegister(0x1E, 0x0C, '3');
}

static void setQmcData(int16_t x, int16_t y, int16_t z)
{
    mockI2cSetRegister(0x0D, 0x00, (uint8_t)((uint16_t)x & 0xFF));
    mockI2cSetRegister(0x0D, 0x01, (uint8_t)((uint16_t)x >> 8));
    mockI2cSetRegister(0x0D, 0x02, (uint8_t)((uint16_t)y & 0xFF));
    mockI2cSetRegister(0x0D, 0x03, (uint8_t)((uint16_t)y >> 8));
    mockI2cSetRegister(0x0D, 0x04, (uint8_t)((uint16_t)z & 0xFF));
    mockI2cSetRegister(0x0D, 0x05, (uint8_t)((uint16_t)z >> 8));
}

static void setHmcData(int16_t x, int16_t z, int16_t y)
{
    mockI2cSetRegister(0x1E, 0x03, (uint8_t)((uint16_t)x >> 8));
    mockI2cSetRegister(0x1E, 0x04, (uint8_t)((uint16_t)x & 0xFF));
    mockI2cSetRegister(0x1E, 0x05, (uint8_t)((uint16_t)z >> 8));
    mockI2cSetRegister(0x1E, 0x06, (uint8_t)((uint16_t)z & 0xFF));
    mockI2cSetRegister(0x1E, 0x07, (uint8_t)((uint16_t)y >> 8));
    mockI2cSetRegister(0x1E, 0x08, (uint8_t)((uint16_t)y & 0xFF));
}

static void test_qmc_detected_and_decoded(void)
{
    magSample_t sample;
    setQmcDevice();
    setQmcData(12000, -6000, 24000);

    TEST_ASSERT_TRUE(magInit());
    TEST_ASSERT_EQUAL_INT(MAG_QMC5883L, magGetType());
    TEST_ASSERT_TRUE(magRead(&sample));
    TEST_ASSERT_EQUAL_INT16(16384, sample.mx);
    TEST_ASSERT_EQUAL_INT16(-8192, sample.my);
    TEST_ASSERT_EQUAL_INT16(32767, sample.mz);
    TEST_ASSERT_EQUAL_UINT32(2000, sample.timestampMs);
}

static void test_hmc_fallback(void)
{
    magSample_t sample;
    setHmcDevice();
    setHmcData(709, 1417, -709);

    TEST_ASSERT_TRUE(magInit());
    TEST_ASSERT_EQUAL_INT(MAG_HMC5883L, magGetType());
    TEST_ASSERT_TRUE(magRead(&sample));
    TEST_ASSERT_INT16_WITHIN(2, 16396, sample.mx);
    TEST_ASSERT_INT16_WITHIN(2, -16396, sample.my);
    TEST_ASSERT_EQUAL_INT16(32767, sample.mz);
}

static void test_raw_axes_keep_chip_z_sign(void)
{
    magSample_t sample;
    setQmcDevice();
    setQmcData(-12000, 6000, -24000);

    TEST_ASSERT_TRUE(magInit());
    TEST_ASSERT_TRUE(magRead(&sample));
    TEST_ASSERT_EQUAL_INT16(-16384, sample.mx);
    TEST_ASSERT_EQUAL_INT16(8192, sample.my);
    TEST_ASSERT_EQUAL_INT16(-32768, sample.mz);
}

static void test_qmc_nack_falls_back_to_hmc(void)
{
    setQmcDevice();
    setHmcDevice();
    mockI2cFailNext(0x0D, 10);

    TEST_ASSERT_TRUE(magInit());
    TEST_ASSERT_EQUAL_INT(MAG_HMC5883L, magGetType());
}

static void test_no_device(void)
{
    magSample_t sample;
    TEST_ASSERT_FALSE(magInit());
    TEST_ASSERT_EQUAL_INT(MAG_NONE, magGetType());
    TEST_ASSERT_FALSE(magRead(&sample));
}

static void test_read_failure_keeps_sample_and_type(void)
{
    magSample_t sample;
    sample.mx = 7;
    sample.my = 8;
    sample.mz = 9;
    sample.timestampMs = 10;

    setQmcDevice();
    setQmcData(12000, -6000, 24000);
    TEST_ASSERT_TRUE(magInit());
    uint32_t before = magErrorCount();
    mockI2cSetTimeout(0x0D, true);

    TEST_ASSERT_FALSE(magRead(&sample));
    TEST_ASSERT_EQUAL_INT16(7, sample.mx);
    TEST_ASSERT_EQUAL_INT16(8, sample.my);
    TEST_ASSERT_EQUAL_INT16(9, sample.mz);
    TEST_ASSERT_EQUAL_UINT32(10, sample.timestampMs);
    TEST_ASSERT_EQUAL_INT(MAG_QMC5883L, magGetType());
    TEST_ASSERT_EQUAL_UINT32(before + 1, magErrorCount());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_qmc_detected_and_decoded);
    RUN_TEST(test_hmc_fallback);
    RUN_TEST(test_raw_axes_keep_chip_z_sign);
    RUN_TEST(test_qmc_nack_falls_back_to_hmc);
    RUN_TEST(test_no_device);
    RUN_TEST(test_read_failure_keeps_sample_and_type);
    return UNITY_END();
}
