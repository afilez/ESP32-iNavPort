/*
 * S4 - Sensor bus host tests.
 *
 * Contract: docs/fc/components/s4-sensor-bus.md section 7.
 */
#include "unity.h"

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "driver_registry.h"
#include "fc_log.h"
#include "hal_i2c.h"
#include "param.h"
#include "sensor_bus.h"

void sensorBusTestReset(void);

#define MOCK_LOG_MAX 2048

static uint8_t s_regs[128][256];
static bool s_present[128];
static int s_fail[128];
static bool s_timeout[128];
static int s_callsTo[128];
static uint8_t s_log[MOCK_LOG_MAX];
static int s_logLen;

typedef struct {
    uint8_t addr;
    uint8_t reg;
    uint8_t len;
    uint8_t value;
    bool write;
} mockEvent_t;

#define MOCK_EVENT_MAX 2048

static mockEvent_t s_events[MOCK_EVENT_MAX];
static int s_eventLen;

static void recordEvent(uint8_t addr, uint8_t reg, uint8_t len, uint8_t value,
                        bool write)
{
    if (s_eventLen < MOCK_EVENT_MAX) {
        s_events[s_eventLen].addr = addr;
        s_events[s_eventLen].reg = reg;
        s_events[s_eventLen].len = len;
        s_events[s_eventLen].value = value;
        s_events[s_eventLen].write = write;
        s_eventLen++;
    }
}
static int s_tempStarts;
static int s_pressStarts;
static uint32_t s_nowUs;

static int32_t s_paramPerm;
static int32_t s_paramSign;
static bool s_paramPresent = true;
static int s_paramLogCount;

bool paramGet(const char *name, int32_t *out)
{
    if (!s_paramPresent) {
        return false;
    }
    if (strcmp(name, "imu_axis_perm") == 0) {
        if (out != NULL) {
            *out = s_paramPerm;
        }
        return true;
    }
    if (strcmp(name, "imu_axis_sign") == 0) {
        if (out != NULL) {
            *out = s_paramSign;
        }
        return true;
    }
    return false;
}

void fcLogPrintf(const char *fmt, ...)
{
    if (fmt != NULL && strstr(fmt, "IMU mount") != NULL) {
        s_paramLogCount++;
    }
}

uint32_t platformMicros(void)
{
    return s_nowUs;
}

uint32_t platformMillis(void)
{
    return s_nowUs / 1000U;
}

static void record(uint8_t addr)
{
    if (s_logLen < MOCK_LOG_MAX) {
        s_log[s_logLen++] = addr;
    }
    if (addr < 128) {
        s_callsTo[addr]++;
    }
}

static bool usable(uint8_t addr)
{
    record(addr);
    if (addr >= 128 || !s_present[addr] || s_timeout[addr]) {
        return false;
    }
    if (s_fail[addr] > 0) {
        s_fail[addr]--;
        return false;
    }
    return true;
}

bool halI2cInit(const hal_i2c_config_t *cfg)
{
    return cfg != NULL;
}

bool halI2cProbe(uint8_t addr7)
{
    return usable(addr7);
}

bool halI2cWrite(uint8_t addr7, const uint8_t *data, size_t len)
{
    if (len == 0 || data == NULL || !usable(addr7)) {
        return false;
    }
    uint8_t reg = data[0];
    recordEvent(addr7, data[0], (uint8_t)(len - 1), len >= 2 ? data[1] : 0U,
                true);
    for (size_t i = 1; i < len; i++) {
        s_regs[addr7][reg++] = data[i];
    }
    if (addr7 == 0x77 && data[0] == 0xF4 && len >= 2) {
        if (data[1] == 0x2E) {
            s_tempStarts++;
        } else if ((data[1] & 0x3F) == 0x34) {
            s_pressStarts++;
        }
    }
    return true;
}

bool halI2cRead(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    if (data == NULL || !usable(addr7)) {
        return false;
    }
    recordEvent(addr7, reg, (uint8_t)len, 0U, false);
    for (size_t i = 0; i < len; i++) {
        data[i] = s_regs[addr7][(uint8_t)(reg + i)];
    }
    return true;
}

static void mockReset(void)
{
    memset(s_regs, 0, sizeof(s_regs));
    memset(s_present, 0, sizeof(s_present));
    memset(s_fail, 0, sizeof(s_fail));
    memset(s_timeout, 0, sizeof(s_timeout));
    memset(s_callsTo, 0, sizeof(s_callsTo));
    memset(s_log, 0, sizeof(s_log));
    s_logLen = 0;
    memset(s_events, 0, sizeof(s_events));
    s_eventLen = 0;
    s_tempStarts = 0;
    s_pressStarts = 0;
}

void setUp(void)
{
    mockReset();
    sensorBusTestReset();
    s_nowUs = 1000000U;
    s_paramPerm = 0;
    s_paramSign = 0;
    s_paramPresent = true;
    s_paramLogCount = 0;
}

void tearDown(void)
{
}

static void set16(uint8_t addr, uint8_t reg, uint16_t value)
{
    s_regs[addr][reg] = (uint8_t)(value >> 8);
    s_regs[addr][(uint8_t)(reg + 1)] = (uint8_t)(value & 0xFF);
}

static void addMpu(void)
{
    s_present[0x68] = true;
    s_regs[0x68][0x75] = 0x68;
}

static void addMpuWithId(uint8_t id)
{
    s_present[0x68] = true;
    s_regs[0x68][0x75] = id;
}

static void setMpuBurst(int16_t ax, int16_t ay, int16_t az, int16_t temp,
                        int16_t gx, int16_t gy, int16_t gz)
{
    set16(0x68, 0x3B, (uint16_t)ax);
    set16(0x68, 0x3D, (uint16_t)ay);
    set16(0x68, 0x3F, (uint16_t)az);
    set16(0x68, 0x41, (uint16_t)temp);
    set16(0x68, 0x43, (uint16_t)gx);
    set16(0x68, 0x45, (uint16_t)gy);
    set16(0x68, 0x47, (uint16_t)gz);
}

static void addBmp(void)
{
    s_present[0x77] = true;
    s_regs[0x77][0xD0] = 0x55;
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
    set16(0x77, 0xF6, 27898);
}

static void setPressRaw(void)
{
    uint32_t value = (uint32_t)23843 << 8;
    s_regs[0x77][0xF6] = (uint8_t)(value >> 16);
    s_regs[0x77][0xF7] = (uint8_t)(value >> 8);
    s_regs[0x77][0xF8] = (uint8_t)value;
}

static void addQmc(void)
{
    s_present[0x0D] = true;
    s_regs[0x0D][0x0D] = 0xFF;
    s_regs[0x0D][0x00] = 0xD0;
    s_regs[0x0D][0x01] = 0x2E;
    s_regs[0x0D][0x02] = 0x10;
    s_regs[0x0D][0x03] = 0x00;
    s_regs[0x0D][0x04] = 0x00;
    s_regs[0x0D][0x05] = 0x00;
}

static void advanceUs(uint32_t deltaUs)
{
    s_nowUs += deltaUs;
}

static int firstIndex(uint8_t addr)
{
    for (int i = 0; i < s_logLen; i++) {
        if (s_log[i] == addr) {
            return i;
        }
    }
    return -1;
}

static int eventReadIndex(uint8_t addr, uint8_t reg, uint8_t len)
{
    for (int i = 0; i < s_eventLen; i++) {
        if (!s_events[i].write && s_events[i].addr == addr &&
            s_events[i].reg == reg && s_events[i].len == len) {
            return i;
        }
    }
    return -1;
}

static int eventWriteIndex(uint8_t addr, uint8_t reg)
{
    for (int i = 0; i < s_eventLen; i++) {
        if (s_events[i].write && s_events[i].addr == addr &&
            s_events[i].reg == reg) {
            return i;
        }
    }
    return -1;
}

static int eventWriteValueIndex(uint8_t addr, uint8_t reg, uint8_t value)
{
    for (int i = 0; i < s_eventLen; i++) {
        if (s_events[i].write && s_events[i].addr == addr &&
            s_events[i].reg == reg && s_events[i].value == value) {
            return i;
        }
    }
    return -1;
}

static int firstEventIndexForAddr(uint8_t addr)
{
    for (int i = 0; i < s_eventLen; i++) {
        if (s_events[i].addr == addr) {
            return i;
        }
    }
    return -1;
}

static void set16le(uint8_t addr, uint8_t reg, uint16_t value)
{
    s_regs[addr][reg] = (uint8_t)(value & 0xFF);
    s_regs[addr][(uint8_t)(reg + 1)] = (uint8_t)(value >> 8);
}

static void addAk8963(void)
{
    s_present[0x0C] = true;
    s_regs[0x0C][0x00] = 0x48;
    s_regs[0x0C][0x02] = 0x01;
    s_regs[0x0C][0x09] = 0x00;
    s_regs[0x0C][0x10] = 0xB0;
    s_regs[0x0C][0x11] = 0xB0;
    s_regs[0x0C][0x12] = 0xB0;
    set16le(0x0C, 0x03, (uint16_t)100);
    set16le(0x0C, 0x05, (uint16_t)-200);
    set16le(0x0C, 0x07, (uint16_t)300);
}

static void addBmp280(uint8_t addr)
{
    s_present[addr] = true;
    s_regs[addr][0xD0] = 0x58;
    set16le(addr, 0x88, 27504);
    set16le(addr, 0x8A, (uint16_t)26435);
    set16le(addr, 0x8C, (uint16_t)-1000);
    set16le(addr, 0x8E, 36477);
    set16le(addr, 0x90, (uint16_t)-10685);
    set16le(addr, 0x92, 3024);
    set16le(addr, 0x94, 2855);
    set16le(addr, 0x96, 140);
    set16le(addr, 0x98, (uint16_t)-7);
    set16le(addr, 0x9A, 15500);
    set16le(addr, 0x9C, (uint16_t)-14600);
    set16le(addr, 0x9E, 6000);
    /* adc_P = 415148, adc_T = 519888 (BME280 datasheet reference sample). */
    s_regs[addr][0xF7] = 0x65;
    s_regs[addr][0xF8] = 0x5A;
    s_regs[addr][0xF9] = 0xC0;
    s_regs[addr][0xFA] = 0x7E;
    s_regs[addr][0xFB] = 0xED;
    s_regs[addr][0xFC] = 0x00;
}

static void test_init_probe_order(void)
{
    addMpu();
    addBmp();
    addQmc();

    TEST_ASSERT_TRUE(sensorBusInit());

    int imu = firstIndex(0x68);
    int baro = firstIndex(0x77);
    int mag = firstIndex(0x0D);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, imu);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, baro);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, mag);
    TEST_ASSERT_LESS_THAN_INT(baro, imu);
    TEST_ASSERT_LESS_THAN_INT(mag, baro);

    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_TRUE(health->imuPresent);
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6050, health->imuType);
    TEST_ASSERT_TRUE(health->baroPresent);
    TEST_ASSERT_TRUE(health->magPresent);
    TEST_ASSERT_EQUAL_UINT32(0, health->imuSamples);
    TEST_ASSERT_EQUAL_UINT32(0, health->baroErrors);
}

static void test_all_devices_absent(void)
{
    imuSample_t imu = { .ax = 11, .ay = 12, .az = 13 };
    baroSample_t baro = { .pressurePa = 14 };
    magSample_t mag = { .mx = 15 };

    TEST_ASSERT_FALSE(sensorBusInit());

    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_FALSE(health->imuPresent);
    TEST_ASSERT_FALSE(health->baroPresent);
    TEST_ASSERT_FALSE(health->magPresent);
    TEST_ASSERT_EQUAL_UINT32(0, health->imuErrors);

    TEST_ASSERT_FALSE(sensorBusGetImu(&imu));
    TEST_ASSERT_EQUAL_INT16(11, imu.ax);
    TEST_ASSERT_FALSE(sensorBusGetBaro(&baro));
    TEST_ASSERT_EQUAL_INT32(14, baro.pressurePa);
    TEST_ASSERT_FALSE(sensorBusGetMag(&mag));
    TEST_ASSERT_EQUAL_INT16(15, mag.mx);
    TEST_ASSERT_FALSE(sensorBusGetImu(NULL));
    TEST_ASSERT_FALSE(sensorBusGetBaro(NULL));
    TEST_ASSERT_FALSE(sensorBusGetMag(NULL));
}

static void test_missing_device_does_not_block_others(void)
{
    addBmp();

    TEST_ASSERT_TRUE(sensorBusInit());
    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_FALSE(health->imuPresent);
    TEST_ASSERT_TRUE(health->baroPresent);
    TEST_ASSERT_FALSE(health->magPresent);

    sensorBusProcess500Hz();
    advanceUs(6000);
    sensorBusProcess500Hz();
    setPressRaw();
    advanceUs(5000);
    sensorBusProcess500Hz();

    baroSample_t baro;
    TEST_ASSERT_TRUE(sensorBusGetBaro(&baro));
    TEST_ASSERT_INT32_WITHIN(2, 69964, baro.pressurePa);
    TEST_ASSERT_EQUAL_INT16(1500, baro.temperatureCentiC);
    TEST_ASSERT_EQUAL_UINT32(1, health->baroSamples);
    TEST_ASSERT_EQUAL_UINT32(0, health->imuErrors);
    TEST_ASSERT_EQUAL_UINT32(0, health->magErrors);
}

static void test_baro_started_at_10hz_not_every_call(void)
{
    addMpu();
    addBmp();
    addQmc();
    TEST_ASSERT_TRUE(sensorBusInit());

    for (int i = 0; i < 4; i++) {
        sensorBusProcess500Hz();
        advanceUs(2000);
    }
    setPressRaw();
    for (int i = 0; i < 46; i++) {
        sensorBusProcess500Hz();
        advanceUs(2000);
    }
    TEST_ASSERT_EQUAL_INT(1, s_tempStarts);
    TEST_ASSERT_EQUAL_UINT32(1, sensorBusHealth()->baroSamples);

    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_INT(2, s_tempStarts);
}

static void test_imu_sample_freshness(void)
{
    addMpu();
    setMpuBurst(0x4000, -0x4000, 0x7FFF, 0, -0x8000, 0x7FFF, 0);
    TEST_ASSERT_TRUE(sensorBusInit());

    imuSample_t first;
    TEST_ASSERT_FALSE(sensorBusGetImu(&first));

    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetImu(&first));
    TEST_ASSERT_EQUAL_INT16(16384, first.ax);
    TEST_ASSERT_EQUAL_INT16(-16384, first.ay);
    TEST_ASSERT_EQUAL_INT16(32767, first.az);
    TEST_ASSERT_EQUAL_INT16(-32768, first.gx);
    TEST_ASSERT_EQUAL_INT16(32767, first.gy);
    TEST_ASSERT_EQUAL_UINT32(1000, first.timestampMs);

    advanceUs(2000);
    sensorBusProcess500Hz();
    imuSample_t second;
    TEST_ASSERT_TRUE(sensorBusGetImu(&second));
    TEST_ASSERT_EQUAL_UINT32(1002, second.timestampMs);
    TEST_ASSERT_EQUAL_UINT32(2, sensorBusHealth()->imuSamples);
}

static void test_imu_max_gap_ignores_failed_reads(void)
{
    sensorStatus_t status;

    addMpu();
    setMpuBurst(1, 2, 3, 4, 5, 6, 7);
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(0, status.maxGapUs);
    TEST_ASSERT_FALSE(status.frozen);

    s_timeout[0x68] = true;
    advanceUs(7000);
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(1, status.errors);
    TEST_ASSERT_EQUAL_UINT32(0, status.maxGapUs);

    s_timeout[0x68] = false;
    advanceUs(1000000);
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(2, status.samples);
    TEST_ASSERT_EQUAL_UINT32(1007000, status.maxGapUs);
}

static void test_imu_max_gap_records_10ms_gap(void)
{
    sensorStatus_t status;

    addMpu();
    setMpuBurst(1, 2, 3, 4, 5, 6, 7);
    TEST_ASSERT_TRUE(sensorBusInit());

    sensorBusProcess500Hz();
    advanceUs(10000);
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(10000, status.maxGapUs);

    advanceUs(2000);
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(10000, status.maxGapUs);
}

static void test_imu_frozen_after_ten_identical_samples(void)
{
    sensorStatus_t status;

    addMpu();
    setMpuBurst(1, 2, 3, 4, 5, 6, 7);
    TEST_ASSERT_TRUE(sensorBusInit());

    for (int i = 0; i < 9; i++) {
        sensorBusProcess500Hz();
        TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
        TEST_ASSERT_EQUAL_UINT32((uint32_t)(i + 1), status.samples);
        TEST_ASSERT_FALSE(status.frozen);
        advanceUs(2000);
    }

    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(10, status.samples);
    TEST_ASSERT_TRUE(status.frozen);

    setMpuBurst(1, 2, 3, 4, 5, 6, 8);
    advanceUs(2000);
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(11, status.samples);
    TEST_ASSERT_FALSE(status.frozen);
}

static void test_imu_failure_health_and_retry(void)
{
    addMpu();
    setMpuBurst(1, 2, 3, 4, 5, 6, 7);
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_UINT32(1, sensorBusHealth()->imuSamples);

    imuSample_t held = {
        .ax = 777,
        .ay = 778,
        .az = 779,
        .gx = 780,
        .gy = 781,
        .gz = 782,
        .tempCentiC = 783,
        .timestampMs = 784,
    };

    s_timeout[0x68] = true;
    advanceUs(2000);
    sensorBusProcess500Hz();

    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_FALSE(health->imuPresent);
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_UNKNOWN, health->imuType);
    TEST_ASSERT_EQUAL_UINT32(1, health->imuErrors);
    TEST_ASSERT_FALSE(sensorBusGetImu(&held));
    TEST_ASSERT_EQUAL_INT16(777, held.ax);
    TEST_ASSERT_EQUAL_UINT32(784, held.timestampMs);

    int calls = s_callsTo[0x68];
    advanceUs(500000);
    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_INT(calls, s_callsTo[0x68]);

    s_timeout[0x68] = false;
    advanceUs(600000);
    sensorBusProcess500Hz();

    TEST_ASSERT_TRUE(health->imuPresent);
    TEST_ASSERT_EQUAL_UINT32(2, health->imuSamples);
    TEST_ASSERT_GREATER_THAN_INT(calls, s_callsTo[0x68]);
    imuSample_t recovered;
    TEST_ASSERT_TRUE(sensorBusGetImu(&recovered));
    TEST_ASSERT_EQUAL_INT16(1, recovered.ax);
}

static void test_baro_failure_increments_errors(void)
{
    addMpu();
    addBmp();
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
    advanceUs(6000);
    sensorBusProcess500Hz();

    s_timeout[0x77] = true;
    advanceUs(5000);
    sensorBusProcess500Hz();

    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_FALSE(health->baroPresent);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, health->baroErrors);
    baroSample_t baro;
    TEST_ASSERT_FALSE(sensorBusGetBaro(&baro));
    TEST_ASSERT_TRUE(health->imuPresent);
}

static void test_mag_failure_increments_errors(void)
{
    addMpu();
    addQmc();
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_UINT32(1, sensorBusHealth()->magSamples);

    s_timeout[0x0D] = true;
    advanceUs(20000);
    sensorBusProcess500Hz();

    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_FALSE(health->magPresent);
    TEST_ASSERT_EQUAL_UINT32(1, health->magErrors);
    magSample_t mag;
    TEST_ASSERT_FALSE(sensorBusGetMag(&mag));
    TEST_ASSERT_EQUAL_UINT32(2, health->imuSamples);
}

static void test_no_double_init(void)
{
    addMpu();
    addBmp();
    addQmc();
    TEST_ASSERT_TRUE(sensorBusInit());

    int calls = s_logLen;
    uint32_t imuSamples = sensorBusHealth()->imuSamples;
    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_EQUAL_INT(calls, s_logLen);
    TEST_ASSERT_EQUAL_UINT32(imuSamples, sensorBusHealth()->imuSamples);
}

static void test_counters_wrap(void)
{
    addMpu();
    setMpuBurst(1, 2, 3, 4, 5, 6, 7);
    TEST_ASSERT_TRUE(sensorBusInit());

    sensorHealth_t *health = (sensorHealth_t *)sensorBusHealth();
    health->imuSamples = UINT32_MAX;
    health->imuErrors = UINT32_MAX;

    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_UINT32(0, health->imuSamples);

    s_timeout[0x68] = true;
    advanceUs(2000);
    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_UINT32(0, health->imuErrors);
}

static void test_imu_status_sample_count_tracks_valid_reads(void)
{
    sensorStatus_t status;

    addMpu();
    setMpuBurst(1, 2, 3, 4, 5, 6, 7);
    TEST_ASSERT_TRUE(sensorBusInit());

    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(0, status.samples);

    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(1, status.samples);

    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(2, status.samples);

    s_timeout[0x68] = true;
    advanceUs(2000);
    sensorBusProcess500Hz();

    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_UINT32(2, status.samples);
    TEST_ASSERT_EQUAL_UINT32(1, status.errors);
}

static void test_process_before_init_is_safe(void)
{
    sensorBusProcess500Hz();
    sensorBusProcess10Hz();
    TEST_ASSERT_EQUAL_UINT32(0, sensorBusHealth()->imuSamples);
}

static void test_imu_type_mpu6500_in_status(void)
{
    sensorStatus_t status;

    addMpuWithId(0x70);
    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6500, sensorBusHealth()->imuType);
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6500, status.imuType);
    TEST_ASSERT_EQUAL_STRING("MPU6500", status.imuName);
}

static void test_imu_type_icm20602_in_status(void)
{
    sensorStatus_t status;

    addMpuWithId(0x12);
    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_ICM20602, sensorBusHealth()->imuType);
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_ICM20602, status.imuType);
    TEST_ASSERT_EQUAL_STRING("ICM20602", status.imuName);
}

static void test_imu_unknown_id_marks_absent(void)
{
    sensorStatus_t status;

    addMpuWithId(0x55);
    TEST_ASSERT_FALSE(sensorBusInit());
    TEST_ASSERT_FALSE(sensorBusHealth()->imuPresent);
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_UNKNOWN, sensorBusHealth()->imuType);
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_FALSE(status.present);
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_UNKNOWN, status.imuType);
    TEST_ASSERT_EQUAL_STRING("unknown", status.imuName);
}

static const uint8_t k_expectedPerm[6][3] = {
    { 0u, 1u, 2u },
    { 0u, 2u, 1u },
    { 1u, 0u, 2u },
    { 1u, 2u, 0u },
    { 2u, 0u, 1u },
    { 2u, 1u, 0u },
};

static void initMountedSample(int32_t perm, int32_t sign,
                              int16_t ax, int16_t ay, int16_t az,
                              int16_t gx, int16_t gy, int16_t gz)
{
    s_paramPerm = perm;
    s_paramSign = sign;
    addMpu();
    setMpuBurst(ax, ay, az, 0, gx, gy, gz);
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
}

static void test_imu_mount_identity_is_noop(void)
{
    imuSample_t out;

    initMountedSample(0, 0, 111, 222, 333, 444, 555, 666);
    TEST_ASSERT_TRUE(sensorBusGetImu(&out));
    TEST_ASSERT_EQUAL_INT16(111, out.ax);
    TEST_ASSERT_EQUAL_INT16(222, out.ay);
    TEST_ASSERT_EQUAL_INT16(333, out.az);
    TEST_ASSERT_EQUAL_INT16(444, out.gx);
    TEST_ASSERT_EQUAL_INT16(555, out.gy);
    TEST_ASSERT_EQUAL_INT16(666, out.gz);
    TEST_ASSERT_EQUAL_UINT32(1000, out.timestampMs);
}

static void test_imu_mount_axis_permutations(void)
{
    const int16_t accel[3] = { 111, 222, 333 };
    const int16_t gyro[3] = { 444, 555, 666 };

    for (int perm = 0; perm < 6; ++perm) {
        imuSample_t out;

        mockReset();
        sensorBusTestReset();
        s_nowUs = 1000000U;
        initMountedSample(perm, 0, accel[0], accel[1], accel[2],
                          gyro[0], gyro[1], gyro[2]);
        TEST_ASSERT_TRUE(sensorBusGetImu(&out));

        TEST_ASSERT_EQUAL_INT16(accel[k_expectedPerm[perm][0]], out.ax);
        TEST_ASSERT_EQUAL_INT16(accel[k_expectedPerm[perm][1]], out.ay);
        TEST_ASSERT_EQUAL_INT16(accel[k_expectedPerm[perm][2]], out.az);
        TEST_ASSERT_EQUAL_INT16(gyro[k_expectedPerm[perm][0]], out.gx);
        TEST_ASSERT_EQUAL_INT16(gyro[k_expectedPerm[perm][1]], out.gy);
        TEST_ASSERT_EQUAL_INT16(gyro[k_expectedPerm[perm][2]], out.gz);
        TEST_ASSERT_EQUAL_UINT32(1000, out.timestampMs);
    }
}

static void test_imu_mount_sign_bits(void)
{
    const int16_t accel[3] = { 111, 222, 333 };
    const int16_t gyro[3] = { 444, 555, 666 };

    for (int32_t sign = 0; sign <= 7; ++sign) {
        imuSample_t out;

        mockReset();
        sensorBusTestReset();
        s_nowUs = 1000000U;
        initMountedSample(0, sign, accel[0], accel[1], accel[2],
                          gyro[0], gyro[1], gyro[2]);
        TEST_ASSERT_TRUE(sensorBusGetImu(&out));

        TEST_ASSERT_EQUAL_INT16((sign & 0x01) ? -accel[0] : accel[0], out.ax);
        TEST_ASSERT_EQUAL_INT16((sign & 0x02) ? -accel[1] : accel[1], out.ay);
        TEST_ASSERT_EQUAL_INT16((sign & 0x04) ? -accel[2] : accel[2], out.az);
        TEST_ASSERT_EQUAL_INT16((sign & 0x01) ? -gyro[0] : gyro[0], out.gx);
        TEST_ASSERT_EQUAL_INT16((sign & 0x02) ? -gyro[1] : gyro[1], out.gy);
        TEST_ASSERT_EQUAL_INT16((sign & 0x04) ? -gyro[2] : gyro[2], out.gz);
    }
}

static void test_imu_mount_sign_saturates_int16_min(void)
{
    imuSample_t out;

    initMountedSample(0, 7, INT16_MIN, INT16_MIN, INT16_MIN,
                      INT16_MIN, INT16_MIN, INT16_MIN);
    TEST_ASSERT_TRUE(sensorBusGetImu(&out));
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, out.ax);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, out.ay);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, out.az);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, out.gx);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, out.gy);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, out.gz);
}

static void test_imu_mount_permutation_with_sign(void)
{
    imuSample_t out;

    initMountedSample(1, 4, 111, -222, 333, 444, -555, 666);
    TEST_ASSERT_TRUE(sensorBusGetImu(&out));
    TEST_ASSERT_EQUAL_INT16(111, out.ax);
    TEST_ASSERT_EQUAL_INT16(333, out.ay);
    TEST_ASSERT_EQUAL_INT16(222, out.az);
    TEST_ASSERT_EQUAL_INT16(444, out.gx);
    TEST_ASSERT_EQUAL_INT16(666, out.gy);
    TEST_ASSERT_EQUAL_INT16(555, out.gz);
}

static void test_imu_mount_invalid_perm_falls_back_to_identity(void)
{
    imuSample_t out;

    initMountedSample(6, 0, 111, 222, 333, 444, 555, 666);
    TEST_ASSERT_TRUE(sensorBusGetImu(&out));
    TEST_ASSERT_EQUAL_INT16(111, out.ax);
    TEST_ASSERT_EQUAL_INT16(222, out.ay);
    TEST_ASSERT_EQUAL_INT16(333, out.az);
    TEST_ASSERT_EQUAL_INT16(444, out.gx);
    TEST_ASSERT_EQUAL_INT16(555, out.gy);
    TEST_ASSERT_EQUAL_INT16(666, out.gz);
    TEST_ASSERT_EQUAL_INT(1, s_paramLogCount);
}

static void test_imu_mount_invalid_sign_falls_back_to_identity(void)
{
    imuSample_t out;

    initMountedSample(0, 8, 111, 222, 333, 444, 555, 666);
    TEST_ASSERT_TRUE(sensorBusGetImu(&out));
    TEST_ASSERT_EQUAL_INT16(111, out.ax);
    TEST_ASSERT_EQUAL_INT16(222, out.ay);
    TEST_ASSERT_EQUAL_INT16(333, out.az);
    TEST_ASSERT_EQUAL_INT16(444, out.gx);
    TEST_ASSERT_EQUAL_INT16(555, out.gy);
    TEST_ASSERT_EQUAL_INT16(666, out.gz);
    TEST_ASSERT_EQUAL_INT(1, s_paramLogCount);
}

static void test_imu_mount_missing_params_use_identity(void)
{
    imuSample_t out;

    s_paramPresent = false;
    addMpu();
    setMpuBurst(111, 222, 333, 0, 444, 555, 666);
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetImu(&out));
    TEST_ASSERT_EQUAL_INT16(111, out.ax);
    TEST_ASSERT_EQUAL_INT16(222, out.ay);
    TEST_ASSERT_EQUAL_INT16(333, out.az);
    TEST_ASSERT_EQUAL_INT(0, s_paramLogCount);
}

static void test_mpu9250_detected_and_initialised(void)
{
    sensorStatus_t status;
    sensorProbeStatus_t probe;
    const char *name = NULL;
    uint8_t address = 0U;
    uint8_t whoAmI = 0U;
    bool whoAmIValid = false;
    imuSample_t sample;

    addMpuWithId(0x71);
    setMpuBurst(1, 2, 3, 4, 5, 6, 7);

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU9250, sensorBusHealth()->imuType);
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_IMU, &status));
    TEST_ASSERT_EQUAL_STRING("MPU9250", status.imuName);
    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_ACCGYRO, &probe, &address,
                                          &whoAmI, &whoAmIValid, &name));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_OK, probe);
    TEST_ASSERT_EQUAL_UINT8(0x68, address);
    TEST_ASSERT_EQUAL_UINT8(0x71, whoAmI);
    TEST_ASSERT_TRUE(whoAmIValid);
    TEST_ASSERT_EQUAL_STRING("MPU9250", name);

    /* 9250-specific reset sequence (accgyro_mpu9250.c:78-95). */
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, eventWriteValueIndex(0x68, 0x6B, 0x80));
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, eventWriteIndex(0x68, 0x68));
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, eventWriteValueIndex(0x68, 0x6B, 0x01));

    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetImu(&sample));
    TEST_ASSERT_EQUAL_INT16(1, sample.ax);
    TEST_ASSERT_EQUAL_INT16(7, sample.gz);
}

static void test_accgyro_known_ids_still_detected(void)
{
    static const struct {
        uint8_t id;
        imuType_t type;
        const char *name;
    } k_parts[] = {
        { 0x68, IMU_TYPE_MPU6050, "MPU6050" },
        { 0x70, IMU_TYPE_MPU6500, "MPU6500" },
        { 0x71, IMU_TYPE_MPU9250, "MPU9250" },
        { 0x12, IMU_TYPE_ICM20602, "ICM20602" },
    };

    for (size_t i = 0U; i < sizeof(k_parts) / sizeof(k_parts[0]); ++i) {
        mockReset();
        sensorBusTestReset();
        s_nowUs = 1000000U;
        addMpuWithId(k_parts[i].id);

        TEST_ASSERT_TRUE(sensorBusInit());
        TEST_ASSERT_EQUAL_INT(k_parts[i].type, sensorBusHealth()->imuType);
        TEST_ASSERT_EQUAL_STRING(k_parts[i].name,
                                 imuTypeName(sensorBusHealth()->imuType));
    }
}

static void test_ak8963_fuse_rom_asa_and_st2_order(void)
{
    sensorProbeStatus_t probe;
    const char *name = NULL;
    uint8_t address = 0U;
    uint8_t whoAmI = 0U;
    bool whoAmIValid = false;
    magSample_t mag;
    int fuse;
    int data;
    int armAfter;
    int bypass;
    int firstAk;

    addMpu();
    addAk8963();

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHealth()->magPresent);

    /* The MPU bypass must be enabled before 0x0C is touched. */
    bypass = eventWriteValueIndex(0x68, 0x37, 0x02);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, bypass);
    firstAk = firstEventIndexForAddr(0x0C);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, firstAk);
    TEST_ASSERT_LESS_THAN_INT(firstAk, bypass);

    /* Fuse ROM access is entered, then the three ASA bytes are read. */
    fuse = eventReadIndex(0x0C, 0x10, 3);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, fuse);
    TEST_ASSERT_EQUAL_UINT8(0x12,
                            (uint8_t)(s_events[fuse].reg + s_events[fuse].len - 1));
    TEST_ASSERT_LESS_THAN_INT(fuse, eventWriteValueIndex(0x0C, 0x0A, 0x0F));

    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_COMPASS, &probe, &address,
                                          &whoAmI, &whoAmIValid, &name));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_OK, probe);
    TEST_ASSERT_EQUAL_UINT8(0x0C, address);
    TEST_ASSERT_EQUAL_UINT8(0x48, whoAmI);
    TEST_ASSERT_TRUE(whoAmIValid);
    TEST_ASSERT_EQUAL_STRING("AK8963", name);

    sensorBusProcess500Hz();

    /* HXL..HZH plus ST2: the burst is 7 bytes and its last register is 0x09,
     * immediately followed by the re-arm write. */
    data = eventReadIndex(0x0C, 0x03, 7);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, data);
    TEST_ASSERT_EQUAL_UINT8(0x09,
                            (uint8_t)(s_events[data].reg + s_events[data].len - 1));
    armAfter = -1;
    for (int i = data + 1; i < s_eventLen; ++i) {
        if (s_events[i].write && s_events[i].addr == 0x0C &&
            s_events[i].reg == 0x0A && s_events[i].value == 0x11U) {
            armAfter = i;
            break;
        }
    }
    TEST_ASSERT_EQUAL_INT(data + 1, armAfter);

    /* ASA 0xB0 -> gain 304; raw (100, -200, 300) with X/Z negated. */
    TEST_ASSERT_TRUE(sensorBusGetMag(&mag));
    TEST_ASSERT_EQUAL_INT16(-5797, mag.mx);
    TEST_ASSERT_EQUAL_INT16(-11643, mag.my);
    TEST_ASSERT_EQUAL_INT16(-17489, mag.mz);
}

static void test_ak8963_absent_leaves_imu_ok(void)
{
    imuSample_t sample;
    sensorProbeStatus_t probe;
    uint8_t address = 0x5AU;
    uint8_t whoAmI = 0x5AU;
    bool whoAmIValid = true;

    addMpu();
    setMpuBurst(11, 22, 33, 0, 44, 55, 66);

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHealth()->imuPresent);
    TEST_ASSERT_FALSE(sensorBusHealth()->magPresent);
    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_COMPASS, &probe, &address,
                                          &whoAmI, &whoAmIValid, NULL));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_ABSENT, probe);
    TEST_ASSERT_EQUAL_UINT8(0, address);
    TEST_ASSERT_FALSE(whoAmIValid);

    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetImu(&sample));
    TEST_ASSERT_EQUAL_INT16(11, sample.ax);
    TEST_ASSERT_EQUAL_UINT32(0, sensorBusHealth()->magSamples);
}

static void runBmp280SampleAt(uint8_t address)
{
    baroSample_t baro;
    sensorStatus_t status;
    sensorProbeStatus_t probe;
    const char *name = NULL;
    uint8_t probed = 0U;
    uint8_t whoAmI = 0U;
    bool whoAmIValid = false;

    addMpu();
    addBmp280(address);

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHealth()->baroPresent);
    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_BARO, &probe, &probed,
                                          &whoAmI, &whoAmIValid, &name));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_OK, probe);
    TEST_ASSERT_EQUAL_UINT8(address, probed);
    TEST_ASSERT_EQUAL_UINT8(0x58, whoAmI);
    TEST_ASSERT_TRUE(whoAmIValid);
    TEST_ASSERT_EQUAL_STRING("BMP280", name);

    sensorBusProcess500Hz();
    advanceUs(24000);
    sensorBusProcess500Hz();

    TEST_ASSERT_TRUE(sensorBusGetBaro(&baro));
    TEST_ASSERT_INT32_WITHIN(1, 100653, baro.pressurePa);
    TEST_ASSERT_EQUAL_INT16(2508, baro.temperatureCentiC);
    TEST_ASSERT_TRUE(sensorBusGetStatus(SENSOR_DEVICE_BARO, &status));
    TEST_ASSERT_TRUE(status.valid);
    TEST_ASSERT_EQUAL_UINT32(1, status.samples);
}

static void test_bmp280_at_0x76_compensates(void)
{
    runBmp280SampleAt(0x76);
}

static void test_bmp280_at_0x77_compensates(void)
{
    runBmp280SampleAt(0x77);
}

static void test_bmp280_degenerate_calibration_absent(void)
{
    for (int variant = 0; variant < 2; ++variant) {
        sensorProbeStatus_t probe;
        const char *name = NULL;
        uint8_t address = 0U;
        uint8_t whoAmI = 0U;
        bool whoAmIValid = false;
        baroSample_t baro;

        mockReset();
        sensorBusTestReset();
        s_nowUs = 1000000U;

        addMpu();
        s_present[0x76] = true;
        s_regs[0x76][0xD0] = 0x58;
        for (unsigned reg = 0x88U; reg <= 0xA1U; ++reg) {
            s_regs[0x76][reg] = (variant == 0) ? 0x00U : 0xFFU;
        }

        TEST_ASSERT_TRUE(sensorBusInit());
        TEST_ASSERT_TRUE(sensorBusHealth()->imuPresent);
        TEST_ASSERT_FALSE(sensorBusHealth()->baroPresent);

        TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_BARO, &probe,
                                              &address, &whoAmI, &whoAmIValid,
                                              &name));
        TEST_ASSERT_NOT_EQUAL(SENSOR_PROBE_OK, probe);
        TEST_ASSERT_EQUAL_UINT8(0x76, address);
        TEST_ASSERT_EQUAL_UINT8(0x58, whoAmI);
        TEST_ASSERT_TRUE(whoAmIValid);

        sensorBusProcess500Hz();
        TEST_ASSERT_EQUAL_UINT32(0, sensorBusHealth()->baroSamples);
        TEST_ASSERT_FALSE(sensorBusGetBaro(&baro));
        TEST_ASSERT_EQUAL_INT(-1, eventReadIndex(0x76, 0xF7, 6));
        TEST_ASSERT_EQUAL_INT(-1, eventWriteIndex(0x76, 0xF4));
    }
}

static void test_bmp280_absent_leaves_imu_and_compass_ok(void)
{
    imuSample_t sample;
    sensorProbeStatus_t probe;
    uint8_t address = 0x5AU;
    uint8_t whoAmI = 0x5AU;
    bool whoAmIValid = true;

    addMpu();
    setMpuBurst(11, 22, 33, 0, 44, 55, 66);
    addQmc();

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHealth()->imuPresent);
    TEST_ASSERT_TRUE(sensorBusHealth()->magPresent);
    TEST_ASSERT_FALSE(sensorBusHealth()->baroPresent);
    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_BARO, &probe, &address,
                                          &whoAmI, &whoAmIValid, NULL));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_ABSENT, probe);
    TEST_ASSERT_EQUAL_UINT8(0, address);
    TEST_ASSERT_FALSE(whoAmIValid);

    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetImu(&sample));
    TEST_ASSERT_EQUAL_INT16(11, sample.ax);
    TEST_ASSERT_EQUAL_UINT32(1, sensorBusHealth()->magSamples);
    TEST_ASSERT_EQUAL_UINT32(0, sensorBusHealth()->baroSamples);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_probe_order);
    RUN_TEST(test_all_devices_absent);
    RUN_TEST(test_missing_device_does_not_block_others);
    RUN_TEST(test_baro_started_at_10hz_not_every_call);
    RUN_TEST(test_imu_sample_freshness);
    RUN_TEST(test_imu_max_gap_ignores_failed_reads);
    RUN_TEST(test_imu_max_gap_records_10ms_gap);
    RUN_TEST(test_imu_frozen_after_ten_identical_samples);
    RUN_TEST(test_imu_failure_health_and_retry);
    RUN_TEST(test_baro_failure_increments_errors);
    RUN_TEST(test_mag_failure_increments_errors);
    RUN_TEST(test_no_double_init);
    RUN_TEST(test_counters_wrap);
    RUN_TEST(test_imu_status_sample_count_tracks_valid_reads);
    RUN_TEST(test_process_before_init_is_safe);
    RUN_TEST(test_imu_type_mpu6500_in_status);
    RUN_TEST(test_imu_type_icm20602_in_status);
    RUN_TEST(test_imu_unknown_id_marks_absent);
    RUN_TEST(test_imu_mount_identity_is_noop);
    RUN_TEST(test_imu_mount_axis_permutations);
    RUN_TEST(test_imu_mount_sign_bits);
    RUN_TEST(test_imu_mount_sign_saturates_int16_min);
    RUN_TEST(test_imu_mount_permutation_with_sign);
    RUN_TEST(test_imu_mount_invalid_perm_falls_back_to_identity);
    RUN_TEST(test_imu_mount_invalid_sign_falls_back_to_identity);
    RUN_TEST(test_imu_mount_missing_params_use_identity);
    RUN_TEST(test_mpu9250_detected_and_initialised);
    RUN_TEST(test_accgyro_known_ids_still_detected);
    RUN_TEST(test_ak8963_fuse_rom_asa_and_st2_order);
    RUN_TEST(test_ak8963_absent_leaves_imu_ok);
    RUN_TEST(test_bmp280_at_0x76_compensates);
    RUN_TEST(test_bmp280_at_0x77_compensates);
    RUN_TEST(test_bmp280_degenerate_calibration_absent);
    RUN_TEST(test_bmp280_absent_leaves_imu_and_compass_ok);
    return UNITY_END();
}
