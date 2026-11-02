#include "unity.h"
#include "bmp180.h"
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
    mockI2cSetDevice(0x77, true);
    mockI2cSetRegister(0x77, 0xD0, 0x55);
    s_nowMs = 1000;
}

void tearDown(void)
{
}

static void set16(uint8_t addr, uint8_t reg, uint16_t value)
{
    mockI2cSetRegister(addr, reg, (uint8_t)(value >> 8));
    mockI2cSetRegister(addr, (uint8_t)(reg + 1), (uint8_t)(value & 0xFF));
}

static void setCalibration(void)
{
    set16(0x77, 0xAA, 408);
    set16(0x77, 0xAC, (uint16_t)-72);
    set16(0x77, 0xAE, (uint16_t)-14383);
    set16(0x77, 0xB0, 32741);
    set16(0x77, 0xB2, 32757);
    set16(0x77, 0xB4, 23153);
    set16(0x77, 0xB6, 6190);
    set16(0x77, 0xB8, 4);
    set16(0x77, 0xBA, (uint16_t)-32768);
    set16(0x77, 0xBC, (uint16_t)-8711);
    set16(0x77, 0xBE, 2868);
}

static void setTempRaw(uint16_t ut)
{
    set16(0x77, 0xF6, ut);
}

static void setPressRaw(uint32_t reg)
{
    mockI2cSetRegister(0x77, 0xF6, (uint8_t)(reg >> 16));
    mockI2cSetRegister(0x77, 0xF7, (uint8_t)(reg >> 8));
    mockI2cSetRegister(0x77, 0xF8, (uint8_t)(reg & 0xFF));
}

static void test_init_and_wrong_id(void)
{
    setCalibration();
    TEST_ASSERT_TRUE(bmp180Init());

    mockI2cReset();
    mockI2cSetDevice(0x77, true);
    mockI2cSetRegister(0x77, 0xD0, 0x56);
    uint32_t before = bmp180ErrorCount();
    TEST_ASSERT_FALSE(bmp180Init());
    TEST_ASSERT_EQUAL_UINT32(before + 1, bmp180ErrorCount());
}

static void test_datasheet_cycle(void)
{
    baroSample_t sample;
    setCalibration();
    TEST_ASSERT_TRUE(bmp180Init());
    setTempRaw(27898);

    TEST_ASSERT_TRUE(bmp180StartConversion());
    /* delay counter: 1 skipped poll, then the temperature read starts the
     * pressure conversion, 1 more skipped poll, then the sample. */
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    setPressRaw((uint32_t)23843 << 8);
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_TRUE(bmp180Poll(&sample));

    TEST_ASSERT_INT32_WITHIN(1, 69964, sample.pressurePa);
    TEST_ASSERT_EQUAL_INT16(1500, sample.temperatureCentiC);
    TEST_ASSERT_EQUAL_UINT32(s_nowMs, sample.timestampMs);
}

static void test_second_cycle_uses_oss2(void)
{
    baroSample_t sample;
    setCalibration();
    TEST_ASSERT_TRUE(bmp180Init());
    setTempRaw(27898);

    TEST_ASSERT_TRUE(bmp180StartConversion());
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    setPressRaw((uint32_t)23843 << 8);
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_TRUE(bmp180Poll(&sample));

    setTempRaw(27898);
    TEST_ASSERT_TRUE(bmp180StartConversion());
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    setPressRaw((uint32_t)23843 << 6);
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_TRUE(bmp180Poll(&sample));
}

static void test_early_poll_emits_nothing(void)
{
    baroSample_t sample;
    setCalibration();
    TEST_ASSERT_TRUE(bmp180Init());
    setTempRaw(27898);

    TEST_ASSERT_TRUE(bmp180StartConversion());
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
}

static void test_i2c_failure_counts_error_and_recovers(void)
{
    baroSample_t sample;
    setCalibration();
    TEST_ASSERT_TRUE(bmp180Init());
    setTempRaw(27898);
    uint32_t before = bmp180ErrorCount();

    TEST_ASSERT_TRUE(bmp180StartConversion());
    mockI2cFailNext(0x77, 1);
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_FALSE(bmp180Poll(&sample));
    TEST_ASSERT_EQUAL_UINT32(before + 1, bmp180ErrorCount());

    TEST_ASSERT_TRUE(bmp180StartConversion());
}

static void test_probe_nack_fails_init(void)
{
    setCalibration();
    mockI2cFailNext(0x77, 1);
    TEST_ASSERT_FALSE(bmp180Init());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_and_wrong_id);
    RUN_TEST(test_datasheet_cycle);
    RUN_TEST(test_second_cycle_uses_oss2);
    RUN_TEST(test_early_poll_emits_nothing);
    RUN_TEST(test_i2c_failure_counts_error_and_recovers);
    RUN_TEST(test_probe_nack_fails_init);
    return UNITY_END();
}
