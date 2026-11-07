#include "unity.h"
#include "mag.h"
#include "compass_qmc5883p.h"
#include "driver_registry.h"
#include "mocks/mock_i2c.h"

#include <stdint.h>
#include <string.h>

uint8_t mockI2cGetRegister(uint8_t addr, uint8_t reg);
int mockI2cWriteCount(uint8_t addr, uint8_t reg, uint8_t value);

static uint32_t s_nowMs;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

void platformDelayMs(uint32_t ms)
{
    (void)ms;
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

static void setQmc5883pDevice(void)
{
    mockI2cSetDevice(0x2C, true);
    mockI2cSetRegister(0x2C, 0x00, 0x80);
}

static void setQmc5883pData(int16_t x, int16_t y, int16_t z)
{
    mockI2cSetRegister(0x2C, 0x09, 0x01); /* DRDY */
    mockI2cSetRegister(0x2C, 0x01, (uint8_t)((uint16_t)x & 0xFF));
    mockI2cSetRegister(0x2C, 0x02, (uint8_t)((uint16_t)x >> 8));
    mockI2cSetRegister(0x2C, 0x03, (uint8_t)((uint16_t)y & 0xFF));
    mockI2cSetRegister(0x2C, 0x04, (uint8_t)((uint16_t)y >> 8));
    mockI2cSetRegister(0x2C, 0x05, (uint8_t)((uint16_t)z & 0xFF));
    mockI2cSetRegister(0x2C, 0x06, (uint8_t)((uint16_t)z >> 8));
}

static void test_qmc5883p_detect_init_and_read(void)
{
    magDev_t mag;
    int16_t x = 0;
    int16_t y = 0;
    int16_t z = 0;

    setQmc5883pDevice();
    memset(&mag, 0, sizeof(mag));
    mag.dev.busDev.address = 0x2C;

    TEST_ASSERT_TRUE(qmc5883pMagDetect(&mag));
    TEST_ASSERT_EQUAL(MAG_QMC5883P, mag.type);
    TEST_ASSERT_EQUAL_UINT8(0x80, mag.dev.whoAmI);
    TEST_ASSERT_EQUAL_UINT32(100, mag.dev.sampleRateHz);
    TEST_ASSERT_TRUE(qmc5883pMagInit(&mag));
    TEST_ASSERT_TRUE(mag.dev.healthy);
    TEST_ASSERT_EQUAL_INT(1, mockI2cWriteCount(0x2C, 0x29, 0x06));
    TEST_ASSERT_EQUAL_UINT8(0x06, mockI2cGetRegister(0x2C, 0x29));

    setQmc5883pData(15000, -15000, 0);
    TEST_ASSERT_TRUE(qmc5883pMagRead(&mag, &x, &y, &z));
    TEST_ASSERT_INT16_WITHIN(2, 32767, x);
    TEST_ASSERT_INT16_WITHIN(2, -32768, y);
    TEST_ASSERT_INT16_WITHIN(2, 0, z);

    /* DRDY clear: the part has no new conversion, the read must not repeat
     * the stale registers. */
    mockI2cSetRegister(0x2C, 0x09, 0x00);
    TEST_ASSERT_FALSE(qmc5883pMagRead(&mag, &x, &y, &z));
}

static void test_qmc5883p_rejects_other_id(void)
{
    magDev_t mag;

    mockI2cSetDevice(0x2C, true);
    mockI2cSetRegister(0x2C, 0x00, 0xFF);
    memset(&mag, 0, sizeof(mag));
    mag.dev.busDev.address = 0x2C;

    TEST_ASSERT_FALSE(qmc5883pMagDetect(&mag));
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

static void test_qmc5883p_init_failure_stays_unhealthy(void)
{
    magDev_t mag;
    busDevice_t bus;
    sensorDetectResult_t result;
    magSample_t sample;

    setQmc5883pDevice();
    memset(&mag, 0, sizeof(mag));
    memset(&bus, 0, sizeof(bus));
    memset(&result, 0, sizeof(result));
    bus.type = SENSOR_BUS_I2C;
    bus.instance = SENSOR_I2C_BUS_INSTANCE;
    bus.address = 0x2C;
    mockI2cFailRegisterWrite(0x2C, 0x0A, 1);

    TEST_ASSERT_FALSE(magDetectAndInit(&mag, &bus, &result));
    TEST_ASSERT_FALSE(mag.dev.healthy);
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_INIT_FAILED, result.status);
    TEST_ASSERT_FALSE(magReadDevice(&mag, &sample));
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
    RUN_TEST(test_qmc5883p_detect_init_and_read);
    RUN_TEST(test_qmc5883p_rejects_other_id);
    RUN_TEST(test_qmc_detected_and_decoded);
    RUN_TEST(test_hmc_fallback);
    RUN_TEST(test_raw_axes_keep_chip_z_sign);
    RUN_TEST(test_qmc_nack_falls_back_to_hmc);
    RUN_TEST(test_no_device);
    RUN_TEST(test_qmc5883p_init_failure_stays_unhealthy);
    RUN_TEST(test_read_failure_keeps_sample_and_type);
    return UNITY_END();
}
