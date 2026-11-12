#include "unity.h"
#include "mag.h"
#include "compass_hmc5883l.h"
#include "compass_qmc5883p.h"
#include "driver_registry.h"
#include "fixed.h"
#include "mocks/mock_i2c.h"

#include <limits.h>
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
    int16_t raw[3];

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
    TEST_ASSERT_TRUE(qmc5883pMagRead(&mag, raw));
    TEST_ASSERT_EQUAL_INT16(15000, raw[0]);
    TEST_ASSERT_EQUAL_INT16(-15000, raw[1]);
    TEST_ASSERT_EQUAL_INT16(0, raw[2]);

    /* DRDY clear: the part has no new conversion, the read must not repeat
     * the stale registers. */
    mockI2cSetRegister(0x2C, 0x09, 0x00);
    TEST_ASSERT_FALSE(qmc5883pMagRead(&mag, raw));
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
    setQmcData(750, -375, 1500);

    TEST_ASSERT_TRUE(magInit());
    TEST_ASSERT_EQUAL_INT(MAG_QMC5883L, magGetType());
    TEST_ASSERT_TRUE(magRead(&sample));
    TEST_ASSERT_EQUAL_INT16(8192, sample.mx);
    TEST_ASSERT_EQUAL_INT16(-4096, sample.my);
    TEST_ASSERT_EQUAL_INT16(16384, sample.mz);
    TEST_ASSERT_EQUAL_UINT32(2000, sample.timestampMs);
}

static void test_hmc_fallback(void)
{
    magSample_t sample;
    setHmcDevice();
    setHmcData(545, 545, -545);

    TEST_ASSERT_TRUE(magInit());
    TEST_ASSERT_EQUAL_INT(MAG_HMC5883L, magGetType());
    TEST_ASSERT_TRUE(magRead(&sample));
    TEST_ASSERT_INT16_WITHIN(2, 16384, sample.mx);
    TEST_ASSERT_INT16_WITHIN(2, -16384, sample.my);
    TEST_ASSERT_INT16_WITHIN(2, 16384, sample.mz);
}

static void test_raw_axes_keep_chip_z_sign(void)
{
    magSample_t sample;
    setQmcDevice();
    setQmcData(-750, 375, -1500);

    TEST_ASSERT_TRUE(magInit());
    TEST_ASSERT_TRUE(magRead(&sample));
    TEST_ASSERT_EQUAL_INT16(-8192, sample.mx);
    TEST_ASSERT_EQUAL_INT16(4096, sample.my);
    TEST_ASSERT_EQUAL_INT16(-16384, sample.mz);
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
    setQmcData(750, -375, 1500);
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

static void test_t1_type_metadata_table(void)
{
    static const struct {
        magType_t type;
        int32_t lsbPerGauss;
        int8_t axisMap[3];
        uint8_t axisSign[3];
    } cases[] = {
        { MAG_NONE, 0, { 0, 1, 2 }, { 0, 0, 0 } },
        { MAG_QMC5883L, 3000, { 0, 1, 2 }, { 0, 0, 0 } },
        { MAG_QMC5883P, 15000, { 0, 1, 2 }, { 0, 0, 0 } },
        { MAG_HMC5883L, 1090, { 0, 2, 1 }, { 0, 0, 0 } },
        { MAG_AK8963, 667, { 0, 1, 2 }, { 1, 0, 1 } },
    };

    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        const magMetadata_t *metadata = magTypeMetadata(cases[i].type);

        TEST_ASSERT_NOT_NULL(metadata);
        TEST_ASSERT_EQUAL_INT32(cases[i].lsbPerGauss, metadata->lsbPerGauss);
        for (size_t axis = 0U; axis < 3U; ++axis) {
            TEST_ASSERT_EQUAL_INT8(cases[i].axisMap[axis],
                                   metadata->axisMap[axis]);
            TEST_ASSERT_EQUAL_UINT8(cases[i].axisSign[axis],
                                    metadata->axisSign[axis]);
        }
    }

    const magMetadata_t *none = magTypeMetadata(MAG_NONE);
    TEST_ASSERT_NOT_NULL(none);
    TEST_ASSERT_EQUAL_INT32(0, none->lsbPerGauss);
    TEST_ASSERT_EQUAL_INT8(0, none->axisMap[0]);
    TEST_ASSERT_EQUAL_INT8(1, none->axisMap[1]);
    TEST_ASSERT_EQUAL_INT8(2, none->axisMap[2]);
    TEST_ASSERT_NULL(magTypeMetadata((magType_t)99));

    /* T1: one gauss is full Q15 scale for every real part. */
    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        const magMetadata_t *metadata = magTypeMetadata(cases[i].type);

        if (cases[i].type == MAG_NONE) {
            continue;
        }
        TEST_ASSERT_EQUAL_INT16(INT16_MAX,
                                q15FromRat(metadata->lsbPerGauss,
                                           metadata->lsbPerGauss));
    }
}

static void test_qmc5883l_raw_preserved(void)
{
    magDev_t mag;
    busDevice_t bus;
    sensorDetectResult_t result;
    magRawSample_t raw;

    setQmcDevice();
    setQmcData(24000, -24000, 12000);
    memset(&mag, 0, sizeof(mag));
    memset(&bus, 0, sizeof(bus));
    bus.type = SENSOR_BUS_I2C;
    bus.instance = SENSOR_I2C_BUS_INSTANCE;
    bus.address = 0x0D;

    TEST_ASSERT_TRUE(magDetectAndInit(&mag, &bus, &result));
    TEST_ASSERT_EQUAL_INT(MAG_QMC5883L, mag.type);
    TEST_ASSERT_EQUAL_INT32(3000, mag.lsbPerGauss);
    TEST_ASSERT_TRUE(magReadDeviceRaw(&mag, &raw));
    TEST_ASSERT_EQUAL_INT16(24000, raw.mx);
    TEST_ASSERT_EQUAL_INT16(-24000, raw.my);
    TEST_ASSERT_EQUAL_INT16(12000, raw.mz);
    TEST_ASSERT_EQUAL_UINT32(2000, raw.timestampMs);
}

static void test_hmc_raw_register_order_mapped(void)
{
    magDev_t mag;
    busDevice_t bus;
    sensorDetectResult_t result;
    magRawSample_t sample;
    int16_t raw[3];

    setHmcDevice();
    setHmcData(545, 545, -545);
    memset(&mag, 0, sizeof(mag));
    memset(&bus, 0, sizeof(bus));
    bus.type = SENSOR_BUS_I2C;
    bus.instance = SENSOR_I2C_BUS_INSTANCE;
    bus.address = 0x1E;

    TEST_ASSERT_TRUE(magDetectAndInit(&mag, &bus, &result));
    TEST_ASSERT_EQUAL_INT(MAG_HMC5883L, mag.type);
    TEST_ASSERT_TRUE(hmc5883lMagRead(&mag, raw));
    TEST_ASSERT_EQUAL_INT16(545, raw[0]);
    TEST_ASSERT_EQUAL_INT16(545, raw[1]);
    TEST_ASSERT_EQUAL_INT16(-545, raw[2]);

    TEST_ASSERT_TRUE(magReadDeviceRaw(&mag, &sample));
    TEST_ASSERT_EQUAL_INT16(545, sample.mx);
    TEST_ASSERT_EQUAL_INT16(-545, sample.my);
    TEST_ASSERT_EQUAL_INT16(545, sample.mz);
}

static bool fakeAkRaw(magDev_t *mag, int16_t raw[3])
{
    (void)mag;
    raw[0] = 1000;
    raw[1] = 2000;
    raw[2] = 3000;
    return true;
}

static void test_ak8963_axis_sign_folded_once(void)
{
    magDev_t mag;
    magRawSample_t sample;
    int16_t raw[3];

    memset(&mag, 0, sizeof(mag));
    magDevReset(&mag);
    mag.type = MAG_AK8963;
    mag.rawReadFn = fakeAkRaw;
    mag.readFn = fakeAkRaw;
    magDevApplyMetadata(&mag);
    mag.dev.healthy = true;

    TEST_ASSERT_TRUE(fakeAkRaw(&mag, raw));
    TEST_ASSERT_EQUAL_INT16(1000, raw[0]);
    TEST_ASSERT_EQUAL_INT16(2000, raw[1]);
    TEST_ASSERT_EQUAL_INT16(3000, raw[2]);

    TEST_ASSERT_TRUE(magReadDeviceRaw(&mag, &sample));
    TEST_ASSERT_EQUAL_INT16(-1000, sample.mx);
    TEST_ASSERT_EQUAL_INT16(2000, sample.my);
    TEST_ASSERT_EQUAL_INT16(-3000, sample.mz);
}

static void test_mag_none_device_raw_and_q15_read_fail(void)
{
    magDev_t mag;
    magRawSample_t raw;
    magSample_t sample;

    memset(&mag, 0, sizeof(mag));
    magDevReset(&mag);

    TEST_ASSERT_EQUAL_INT(MAG_NONE, mag.type);
    TEST_ASSERT_NULL(mag.rawReadFn);
    TEST_ASSERT_NULL(mag.readFn);
    TEST_ASSERT_FALSE(magReadDeviceRaw(&mag, &raw));
    TEST_ASSERT_FALSE(magReadDevice(&mag, &sample));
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
    RUN_TEST(test_t1_type_metadata_table);
    RUN_TEST(test_qmc5883l_raw_preserved);
    RUN_TEST(test_hmc_raw_register_order_mapped);
    RUN_TEST(test_ak8963_axis_sign_folded_once);
    RUN_TEST(test_mag_none_device_raw_and_q15_read_fail);
    return UNITY_END();
}
