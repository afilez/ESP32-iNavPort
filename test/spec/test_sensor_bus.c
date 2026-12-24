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
#include "fc/hil.h"
#include "fc_log.h"
#include "fixed.h"
#include "hal_i2c.h"
#include "mocks/fake_clock.h"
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
    uint32_t speed;
} mockEvent_t;

#define MOCK_EVENT_MAX 2048

static uint32_t s_currentSpeed = 400000U;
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
        s_events[s_eventLen].speed = write ? s_currentSpeed : 0U;
        s_eventLen++;
    }
}
static int s_tempStarts;
static int s_pressStarts;

#define MOCK_SPEED_MAX 16
static uint32_t s_speeds[MOCK_SPEED_MAX];
static int s_speedLen;
static uint8_t s_failReg;
static int s_failRegCount;

static int32_t s_paramAccHardware = 1;
static int32_t s_paramBaroHardware = 1;
static int32_t s_paramMagHardware = 1;
static int32_t s_paramPitotHardware = 6;
static int32_t s_paramRangeHardware = 0;
static int32_t s_paramOpflowHardware = 0;
static int32_t s_paramI2cSpeed = 0;
static int32_t s_paramMagZero[3] = { 0, 0, 0 };
static int32_t s_paramMagGain[3] = { 1024, 1024, 1024 };
static int32_t s_paramAlignMag = 0;
static int32_t s_paramAlignMagRoll = 0;
static int32_t s_paramAlignMagPitch = 0;
static int32_t s_paramAlignMagYaw = 0;
static int32_t s_paramAlignBoardRoll = 0;
static int32_t s_paramAlignBoardPitch = 0;
static int32_t s_paramAlignBoardYaw = 0;
static uint32_t s_paramChangeCount;
static bool s_paramPresent = true;
static int s_hardwareLogCount;

#define MOCK_PARAM_BINDS 32
typedef struct {
    const char *name;
    void *field;
    uint8_t width;
} mockParamBind_t;

static mockParamBind_t s_paramBinds[MOCK_PARAM_BINDS];
static size_t s_paramBindCount;
static uint32_t s_paramGetCalls;

static void mockParamBindReset(void)
{
    s_paramBindCount = 0U;
}

static void mockParamBindWrite(void *field, uint8_t width, int32_t value)
{
    if (width == 1U) {
        *(uint8_t *)field = (uint8_t)value;
    } else {
        *(int32_t *)field = value;
    }
}

static uint8_t mockParamBindWidth(const char *name)
{
    if (strcmp(name, "acc_hardware") == 0 ||
        strcmp(name, "baro_hardware") == 0 ||
        strcmp(name, "mag_hardware") == 0 ||
        strcmp(name, "align_mag") == 0) {
        return 1U;
    }
    return 4U;
}

bool paramGet(const char *name, int32_t *out)
{
    s_paramGetCalls++;
    if (!s_paramPresent) {
        return false;
    }
    if (strcmp(name, "acc_hardware") == 0) {
        if (out != NULL) {
            *out = s_paramAccHardware;
        }
        return true;
    }
    if (strcmp(name, "baro_hardware") == 0) {
        if (out != NULL) {
            *out = s_paramBaroHardware;
        }
        return true;
    }
    if (strcmp(name, "mag_hardware") == 0) {
        if (out != NULL) {
            *out = s_paramMagHardware;
        }
        return true;
    }
    if (strcmp(name, "pitot_hardware") == 0) {
        if (out != NULL) {
            *out = s_paramPitotHardware;
        }
        return true;
    }
    if (strcmp(name, "rangefinder_hardware") == 0) {
        if (out != NULL) {
            *out = s_paramRangeHardware;
        }
        return true;
    }
    if (strcmp(name, "opflow_hardware") == 0) {
        if (out != NULL) {
            *out = s_paramOpflowHardware;
        }
        return true;
    }
    if (strcmp(name, "i2c_speed") == 0) {
        if (out != NULL) {
            *out = s_paramI2cSpeed;
        }
        return true;
    }
    if (strcmp(name, "magzero_x") == 0 ||
        strcmp(name, "magzero_y") == 0 ||
        strcmp(name, "magzero_z") == 0) {
        if (out != NULL) {
            *out = s_paramMagZero[name[8] - 'x'];
        }
        return true;
    }
    if (strcmp(name, "maggain_x") == 0 ||
        strcmp(name, "maggain_y") == 0 ||
        strcmp(name, "maggain_z") == 0) {
        if (out != NULL) {
            *out = s_paramMagGain[name[8] - 'x'];
        }
        return true;
    }
    if (strcmp(name, "align_mag") == 0) {
        if (out != NULL) {
            *out = s_paramAlignMag;
        }
        return true;
    }
    if (strcmp(name, "align_mag_roll") == 0) {
        if (out != NULL) {
            *out = s_paramAlignMagRoll;
        }
        return true;
    }
    if (strcmp(name, "align_mag_pitch") == 0) {
        if (out != NULL) {
            *out = s_paramAlignMagPitch;
        }
        return true;
    }
    if (strcmp(name, "align_mag_yaw") == 0) {
        if (out != NULL) {
            *out = s_paramAlignMagYaw;
        }
        return true;
    }
    if (strcmp(name, "align_board_roll") == 0) {
        if (out != NULL) {
            *out = s_paramAlignBoardRoll;
        }
        return true;
    }
    if (strcmp(name, "align_board_pitch") == 0) {
        if (out != NULL) {
            *out = s_paramAlignBoardPitch;
        }
        return true;
    }
    if (strcmp(name, "align_board_yaw") == 0) {
        if (out != NULL) {
            *out = s_paramAlignBoardYaw;
        }
        return true;
    }
    return false;
}

bool paramBind(const char *name, void *field)
{
    int32_t value = 0;

    if (name == NULL || field == NULL) {
        return false;
    }
    for (size_t i = 0U; i < s_paramBindCount; ++i) {
        if (strcmp(s_paramBinds[i].name, name) == 0) {
            s_paramBinds[i].field = field;
            if (paramGet(name, &value)) {
                mockParamBindWrite(field, s_paramBinds[i].width, value);
            }
            return true;
        }
    }
    if (s_paramBindCount >= MOCK_PARAM_BINDS) {
        return false;
    }
    s_paramBinds[s_paramBindCount].name = name;
    s_paramBinds[s_paramBindCount].field = field;
    s_paramBinds[s_paramBindCount].width = mockParamBindWidth(name);
    ++s_paramBindCount;
    if (paramGet(name, &value)) {
        mockParamBindWrite(field, s_paramBinds[s_paramBindCount - 1U].width,
                           value);
    }
    return true;
}

static void mockParamBindUpdate(const char *name, int32_t value)
{
    for (size_t i = 0U; i < s_paramBindCount; ++i) {
        if (strcmp(s_paramBinds[i].name, name) == 0) {
            mockParamBindWrite(s_paramBinds[i].field, s_paramBinds[i].width,
                               value);
            return;
        }
    }
}

static bool setMockParam(const char *name, int32_t *target, int32_t in,
                         int32_t *applied)
{
    *target = in;
    mockParamBindUpdate(name, in);
    if (applied != NULL) {
        *applied = in;
    }
    ++s_paramChangeCount;
    return true;
}

bool paramSet(const char *name, int32_t in, int32_t *applied)
{
    if (strcmp(name, "acc_hardware") == 0) {
        return setMockParam(name, &s_paramAccHardware, in, applied);
    }
    if (strcmp(name, "baro_hardware") == 0) {
        return setMockParam(name, &s_paramBaroHardware, in, applied);
    }
    if (strcmp(name, "mag_hardware") == 0) {
        return setMockParam(name, &s_paramMagHardware, in, applied);
    }
    if (strcmp(name, "magzero_x") == 0 ||
        strcmp(name, "magzero_y") == 0 ||
        strcmp(name, "magzero_z") == 0) {
        return setMockParam(name, &s_paramMagZero[name[8] - 'x'], in, applied);
    }
    if (strcmp(name, "maggain_x") == 0 ||
        strcmp(name, "maggain_y") == 0 ||
        strcmp(name, "maggain_z") == 0) {
        return setMockParam(name, &s_paramMagGain[name[8] - 'x'], in, applied);
    }
    if (strcmp(name, "align_mag") == 0) {
        return setMockParam(name, &s_paramAlignMag, in, applied);
    }
    if (strcmp(name, "align_mag_roll") == 0) {
        return setMockParam(name, &s_paramAlignMagRoll, in, applied);
    }
    if (strcmp(name, "align_mag_pitch") == 0) {
        return setMockParam(name, &s_paramAlignMagPitch, in, applied);
    }
    if (strcmp(name, "align_mag_yaw") == 0) {
        return setMockParam(name, &s_paramAlignMagYaw, in, applied);
    }
    if (strcmp(name, "align_board_roll") == 0) {
        return setMockParam(name, &s_paramAlignBoardRoll, in, applied);
    }
    if (strcmp(name, "align_board_pitch") == 0) {
        return setMockParam(name, &s_paramAlignBoardPitch, in, applied);
    }
    if (strcmp(name, "align_board_yaw") == 0) {
        return setMockParam(name, &s_paramAlignBoardYaw, in, applied);
    }
    (void)name;
    if (applied != NULL) {
        *applied = in;
    }
    return false;
}

uint32_t paramChangeCount(void)
{
    return s_paramChangeCount;
}

void fcLogPrintf(const char *fmt, ...)
{
    if (fmt != NULL && strstr(fmt, "unsupported") != NULL) {
        s_hardwareLogCount++;
    }
}

uint32_t platformMicros(void)
{
    return fakeClockNowUs();
}

uint32_t platformMillis(void)
{
    return fakeClockNowMs();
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

bool halI2cSetSpeed(uint32_t hz)
{
    if (hz == 0U) {
        return false;
    }
    if (s_speedLen < MOCK_SPEED_MAX) {
        s_speeds[s_speedLen++] = hz;
    }
    s_currentSpeed = hz;
    return true;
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
    if (s_failRegCount > 0 && data[0] == s_failReg) {
        s_failRegCount--;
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
    memset(s_speeds, 0, sizeof(s_speeds));
    s_speedLen = 0;
    s_currentSpeed = 400000U;
    s_failReg = 0U;
    s_failRegCount = 0;
}

void setUp(void)
{
    mockReset();
    mockParamBindReset();
    s_paramGetCalls = 0U;
    sensorBusTestReset();
    fakeClockReset(1000U);
    s_paramAccHardware = 1;
    s_paramBaroHardware = 1;
    s_paramMagHardware = 1;
    s_paramPitotHardware = 6;
    s_paramRangeHardware = 0;
    s_paramOpflowHardware = 0;
    s_paramI2cSpeed = 0;
    for (int axis = 0; axis < 3; ++axis) {
        s_paramMagZero[axis] = 0;
        s_paramMagGain[axis] = 1024;
    }
    s_paramAlignMag = 0;
    s_paramAlignMagRoll = 0;
    s_paramAlignMagPitch = 0;
    s_paramAlignMagYaw = 0;
    s_paramAlignBoardRoll = 0;
    s_paramAlignBoardPitch = 0;
    s_paramAlignBoardYaw = 0;
    s_paramChangeCount = 0U;
    s_paramPresent = true;
    s_hardwareLogCount = 0;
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

static void setQmcRaw(int16_t x, int16_t y, int16_t z)
{
    s_regs[0x0D][0x00] = (uint8_t)((uint16_t)x & 0xFF);
    s_regs[0x0D][0x01] = (uint8_t)((uint16_t)x >> 8);
    s_regs[0x0D][0x02] = (uint8_t)((uint16_t)y & 0xFF);
    s_regs[0x0D][0x03] = (uint8_t)((uint16_t)y >> 8);
    s_regs[0x0D][0x04] = (uint8_t)((uint16_t)z & 0xFF);
    s_regs[0x0D][0x05] = (uint8_t)((uint16_t)z >> 8);
}

static void advanceUs(uint32_t deltaUs)
{
    fakeClockAdvanceUs(deltaUs);
}

static void failRegisterWrite(uint8_t reg, int count)
{
    s_failReg = reg;
    s_failRegCount = count;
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

static void addQmc5883p(void)
{
    s_present[0x2C] = true;
    s_regs[0x2C][0x00] = 0x80;
    s_regs[0x2C][0x09] = 0x01;
    set16le(0x2C, 0x01, 7500);
    set16le(0x2C, 0x03, (uint16_t)-2500);
    set16le(0x2C, 0x05, 0);
}

static void setQmc5883pData(int16_t x, int16_t y, int16_t z)
{
    s_regs[0x2C][0x09] = 0x01;
    set16le(0x2C, 0x01, (uint16_t)x);
    set16le(0x2C, 0x03, (uint16_t)y);
    set16le(0x2C, 0x05, (uint16_t)z);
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
    TEST_ASSERT_FALSE(sensorBusGetMagPhysical(&mag));
    TEST_ASSERT_EQUAL_INT16(15, mag.mx);
    TEST_ASSERT_FALSE(sensorBusGetImu(NULL));
    TEST_ASSERT_FALSE(sensorBusGetBaro(NULL));
    TEST_ASSERT_FALSE(sensorBusGetMagPhysical(NULL));
}

static void test_missing_device_does_not_block_others(void)
{
    addBmp();

    TEST_ASSERT_TRUE(sensorBusInit());
    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_FALSE(health->imuPresent);
    TEST_ASSERT_TRUE(health->baroPresent);
    TEST_ASSERT_FALSE(health->magPresent);

    /* BMP085: one skipped poll, temperature read + pressure start, one skipped
     * poll, then the sample. */
    sensorBusProcess500Hz();
    sensorBusProcess500Hz();
    sensorBusProcess500Hz();
    setPressRaw();
    sensorBusProcess500Hz();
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
    TEST_ASSERT_EQUAL_UINT32(1150, first.timestampMs);

    advanceUs(2000);
    sensorBusProcess500Hz();
    imuSample_t second;
    TEST_ASSERT_TRUE(sensorBusGetImu(&second));
    TEST_ASSERT_EQUAL_UINT32(1152, second.timestampMs);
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

static void test_imu_failure_keeps_driver_and_recovers(void)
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
    /* iNav keeps the detected part; a failed read is not a re-probe. */
    TEST_ASSERT_TRUE(health->imuPresent);
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6050, health->imuType);
    TEST_ASSERT_EQUAL_UINT32(1, health->imuErrors);
    TEST_ASSERT_FALSE(sensorBusGetImu(&held));
    TEST_ASSERT_EQUAL_INT16(777, held.ax);
    TEST_ASSERT_EQUAL_UINT32(784, held.timestampMs);

    int calls = s_callsTo[0x68];
    advanceUs(500000);
    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_INT(calls + 1, s_callsTo[0x68]);

    s_timeout[0x68] = false;
    advanceUs(600000);
    sensorBusProcess500Hz();

    TEST_ASSERT_TRUE(health->imuPresent);
    TEST_ASSERT_EQUAL_UINT32(2, health->imuSamples);
    TEST_ASSERT_EQUAL_INT(calls + 2, s_callsTo[0x68]);
    imuSample_t recovered;
    TEST_ASSERT_TRUE(sensorBusGetImu(&recovered));
    TEST_ASSERT_EQUAL_INT16(1, recovered.ax);
}

static void test_baro_failure_keeps_driver_and_reports_errors(void)
{
    addMpu();
    addBmp();
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
    sensorBusProcess500Hz();
    sensorBusProcess500Hz();

    s_timeout[0x77] = true;
    sensorBusProcess500Hz();
    sensorBusProcess500Hz();
    sensorBusProcess500Hz();

    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_TRUE(health->baroPresent);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, health->baroErrors);
    baroSample_t baro;
    TEST_ASSERT_FALSE(sensorBusGetBaro(&baro));
    TEST_ASSERT_TRUE(health->imuPresent);
}

static void test_mag_failure_keeps_driver_and_reports_errors(void)
{
    addMpu();
    addQmc();
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_UINT32(1, sensorBusHealth()->magSamples);

    magSample_t first;
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&first));

    s_timeout[0x0D] = true;
    advanceUs(20000);
    sensorBusProcess500Hz();

    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_TRUE(health->magPresent);
    TEST_ASSERT_EQUAL_UINT32(1, health->magErrors);
    magSample_t retained;
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&retained));
    TEST_ASSERT_EQUAL_INT16(first.mx, retained.mx);
    TEST_ASSERT_EQUAL_INT16(first.my, retained.my);
    TEST_ASSERT_EQUAL_INT16(first.mz, retained.mz);
    TEST_ASSERT_EQUAL_UINT32(2, health->imuSamples);

    advanceUs(1100000);
    sensorBusProcess500Hz();
    magSample_t stale;
    TEST_ASSERT_FALSE(sensorBusGetMagPhysical(&stale));
}

static void test_qmc5883p_drdy_miss_keeps_sample_and_recovers(void)
{
    addMpu();
    addQmc5883p();
    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHealth()->magPresent);
    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_UINT32(1, sensorBusHealth()->magSamples);

    magSample_t first;
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&first));
    TEST_ASSERT_INT16_WITHIN(2, 16384, first.mx);

    s_regs[0x2C][0x09] = 0x00;
    advanceUs(20000);
    sensorBusProcess500Hz();

    const sensorHealth_t *health = sensorBusHealth();
    TEST_ASSERT_TRUE(health->magPresent);
    TEST_ASSERT_EQUAL_UINT32(1, health->magErrors);
    magSample_t retained;
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&retained));
    TEST_ASSERT_EQUAL_INT16(first.mx, retained.mx);
    TEST_ASSERT_EQUAL_INT16(first.my, retained.my);
    TEST_ASSERT_EQUAL_INT16(first.mz, retained.mz);

    setQmc5883pData(15000, -15000, 0);
    advanceUs(20000);
    sensorBusProcess500Hz();

    magSample_t recovered;
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&recovered));
    TEST_ASSERT_INT16_WITHIN(2, 32767, recovered.mx);
    TEST_ASSERT_INT16_WITHIN(2, -32768, recovered.my);
    TEST_ASSERT_INT16_WITHIN(2, 0, recovered.mz);
    TEST_ASSERT_EQUAL_UINT32(2, health->magSamples);
    TEST_ASSERT_EQUAL_UINT32(1, health->magErrors);
}

static void test_qmc5883p_init_failure_stays_absent(void)
{
    magSample_t mag;

    addMpu();
    addQmc5883p();
    failRegisterWrite(0x0A, 1);

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_FALSE(sensorBusHealth()->magPresent);
    sensorBusProcess500Hz();
    TEST_ASSERT_FALSE(sensorBusGetMagPhysical(&mag));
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
        fakeClockReset(1000U);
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
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&mag));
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
        fakeClockReset(1000U);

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


static void test_hil_baro_injection_marks_the_sensor_present(void)
{
    baroSample_t baro = { 101325, 2500, 0 };

    mockReset();
    sensorBusTestReset();
    hilInit();

    TEST_ASSERT_FALSE(sensorBusBaroDetected());

    TEST_ASSERT_TRUE(hilSetActive(true));
    hilInjectBaro(&baro);
    TEST_ASSERT_TRUE(sensorBusBaroDetected());

    TEST_ASSERT_FALSE(hilSetActive(false));
    TEST_ASSERT_FALSE(sensorBusBaroDetected());
}

static void test_hil_stale_imu_does_not_fall_back_to_hardware(void)
{
    imuSample_t sample;
    imuSample_t injected = { 1, 2, 3, 4, 5, 6, 2500, 0 };

    addMpu();
    setMpuBurst(11, 22, 33, 0, 44, 55, 66);
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetImu(&sample));
    TEST_ASSERT_EQUAL_INT16(11, sample.ax);

    TEST_ASSERT_TRUE(hilSetActive(true));
    hilInjectImu(&injected);
    TEST_ASSERT_TRUE(sensorBusGetImu(&sample));
    TEST_ASSERT_EQUAL_INT16(1, sample.ax);

    fakeClockAdvanceMs(HIL_SAMPLE_TIMEOUT_MS + 1U);
    TEST_ASSERT_FALSE(sensorBusGetImu(&sample));
    TEST_ASSERT_FALSE(hilSetActive(false));
}

static void test_mpu6050_init_uses_150ms_and_speed_switch(void)
{
    uint32_t start;

    addMpu();
    start = fakeClockNowMs();
    TEST_ASSERT_TRUE(mpu6050InitForType(IMU_TYPE_MPU6050));

    TEST_ASSERT_EQUAL_UINT32(150U, fakeClockNowMs() - start);
    TEST_ASSERT_EQUAL_INT(2, s_speedLen);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[0]);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[1]);

    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, eventWriteValueIndex(0x68, 0x6B, 0x80));
    TEST_ASSERT_EQUAL_UINT8(1U, s_regs[0x68][0x19]);
    TEST_ASSERT_EQUAL_UINT8(0x04U, s_regs[0x68][0x1A]);
    TEST_ASSERT_EQUAL_INT(-1, eventWriteIndex(0x68, 0x68));
}

static void test_mpu6500_init_uses_signal_path_sequence(void)
{
    uint32_t start;

    addMpuWithId(0x70);
    start = fakeClockNowMs();
    TEST_ASSERT_TRUE(mpu6050InitForType(IMU_TYPE_MPU6500));

    TEST_ASSERT_EQUAL_UINT32(460U, fakeClockNowMs() - start);
    TEST_ASSERT_EQUAL_UINT8(0x07U, s_regs[0x68][0x68]);
    TEST_ASSERT_EQUAL_UINT8(0x01U, s_regs[0x68][0x6B]);
    TEST_ASSERT_EQUAL_UINT8(1U, s_regs[0x68][0x19]);
    TEST_ASSERT_EQUAL_INT(2, s_speedLen);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[1]);
}

static void test_icm20602_init_uses_signal_path_sequence(void)
{
    uint32_t start;

    addMpuWithId(0x12);
    start = fakeClockNowMs();
    TEST_ASSERT_TRUE(mpu6050InitForType(IMU_TYPE_ICM20602));

    TEST_ASSERT_EQUAL_UINT32(460U, fakeClockNowMs() - start);
    TEST_ASSERT_EQUAL_UINT8(0x07U, s_regs[0x68][0x68]);
    TEST_ASSERT_EQUAL_UINT8(0x01U, s_regs[0x68][0x6B]);
    TEST_ASSERT_EQUAL_INT(2, s_speedLen);
}

static void test_mpu6050_write_failure_reports_config_failed(void)
{
    uint32_t before = mpu6050ErrorCount();

    addMpu();
    failRegisterWrite(0x1A, 1);
    TEST_ASSERT_FALSE(mpu6050InitForType(IMU_TYPE_MPU6050));
    TEST_ASSERT_EQUAL_INT(IMU_PROBE_CONFIG_FAILED, mpu6050ProbeStatus());
    TEST_ASSERT_EQUAL_UINT32(before + 1, mpu6050ErrorCount());
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[s_speedLen - 1]);
}

static void test_sensor_bus_init_mpu6050_reset_at_init_speed(void)
{
    int reset;
    int clock;
    int divider;
    int dlpf;
    int gyroFs;
    int accelFs;
    int bypass;

    addMpu();
    TEST_ASSERT_TRUE(sensorBusInit());

    reset = eventWriteValueIndex(0x68, 0x6B, 0x80U);
    clock = eventWriteValueIndex(0x68, 0x6B, 0x03U);
    divider = eventWriteValueIndex(0x68, 0x19, 1U);
    dlpf = eventWriteValueIndex(0x68, 0x1A, 0x04U);
    gyroFs = eventWriteValueIndex(0x68, 0x1B, 0x18U);
    accelFs = eventWriteValueIndex(0x68, 0x1C, 0x18U);
    bypass = eventWriteValueIndex(0x68, 0x37, 0x02U);

    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, reset);
    TEST_ASSERT_GREATER_THAN_INT(reset, clock);
    TEST_ASSERT_GREATER_THAN_INT(clock, divider);
    TEST_ASSERT_GREATER_THAN_INT(divider, dlpf);
    TEST_ASSERT_GREATER_THAN_INT(dlpf, gyroFs);
    TEST_ASSERT_GREATER_THAN_INT(gyroFs, accelFs);
    TEST_ASSERT_GREATER_THAN_INT(accelFs, bypass);

    /* Every write before the switch runs at the initialization clock. */
    TEST_ASSERT_EQUAL_UINT32(400000U, s_events[reset].speed);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_events[accelFs].speed);

    TEST_ASSERT_EQUAL_INT(3, s_speedLen);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[0]);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[1]);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[2]);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_currentSpeed);

    /* 20 Hz DLPF at 500 Hz gives divider 1; no signal-path reset. */
    TEST_ASSERT_EQUAL_UINT8(1U, s_regs[0x68][0x19]);
    TEST_ASSERT_EQUAL_INT(-1, eventWriteIndex(0x68, 0x68));
    TEST_ASSERT_TRUE(sensorBusHealth()->imuPresent);
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6050, sensorBusHealth()->imuType);
}

static void test_sensor_bus_init_mpu6050_spends_150ms_settle(void)
{
    uint32_t start;

    addMpu();
    start = fakeClockNowMs();
    TEST_ASSERT_TRUE(sensorBusInit());

    TEST_ASSERT_EQUAL_UINT32(150U, fakeClockNowMs() - start);
}

static void test_sensor_bus_init_mpu6500_signal_path_sequence(void)
{
    uint32_t start;
    int reset;
    int signalPath;
    int clock;
    int dlpf;
    int divider;

    addMpuWithId(0x70);
    start = fakeClockNowMs();
    TEST_ASSERT_TRUE(sensorBusInit());

    reset = eventWriteValueIndex(0x68, 0x6B, 0x80U);
    signalPath = eventWriteValueIndex(0x68, 0x68, 0x07U);
    clock = eventWriteValueIndex(0x68, 0x6B, 0x01U);
    dlpf = eventWriteValueIndex(0x68, 0x1A, 0x04U);
    divider = eventWriteValueIndex(0x68, 0x19, 1U);

    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, reset);
    TEST_ASSERT_GREATER_THAN_INT(reset, signalPath);
    TEST_ASSERT_GREATER_THAN_INT(signalPath, clock);
    TEST_ASSERT_GREATER_THAN_INT(clock, dlpf);
    TEST_ASSERT_GREATER_THAN_INT(dlpf, divider);

    TEST_ASSERT_EQUAL_UINT32(400000U, s_events[reset].speed);
    TEST_ASSERT_EQUAL_UINT32(460U, fakeClockNowMs() - start);
    TEST_ASSERT_EQUAL_INT(3, s_speedLen);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_currentSpeed);
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6500, sensorBusHealth()->imuType);
}

static void test_sensor_bus_init_part_sequences_differ(void)
{
    addMpu();
    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_EQUAL_INT(-1, eventWriteIndex(0x68, 0x68));
    TEST_ASSERT_EQUAL_UINT8(0x03U, s_regs[0x68][0x6B]);
    TEST_ASSERT_EQUAL_INT(3, s_speedLen);

    mockReset();
    sensorBusTestReset();
    fakeClockReset(1000U);

    addMpuWithId(0x70);
    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, eventWriteValueIndex(0x68, 0x68, 0x07U));
    TEST_ASSERT_EQUAL_UINT8(0x01U, s_regs[0x68][0x6B]);
    TEST_ASSERT_EQUAL_INT(3, s_speedLen);
}

static void test_sensor_bus_init_nack_restores_fast_clock(void)
{
    addMpu();
    failRegisterWrite(0x1A, 1);
    TEST_ASSERT_FALSE(sensorBusInit());
    TEST_ASSERT_FALSE(sensorBusHealth()->imuPresent);
    TEST_ASSERT_EQUAL_INT(3, s_speedLen);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[0]);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[1]);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[2]);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_currentSpeed);

    mockReset();
    sensorBusTestReset();
    fakeClockReset(1000U);

    addMpu();
    failRegisterWrite(0x6B, 1);
    TEST_ASSERT_FALSE(sensorBusInit());
    TEST_ASSERT_EQUAL_INT(3, s_speedLen);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_currentSpeed);
}

static void test_qmc_init_follows_inav_sequence(void)
{
    sensorProbeStatus_t probe;
    const char *name = NULL;
    uint8_t address = 0U;
    uint8_t whoAmI = 0U;
    bool whoAmIValid = false;

    addMpu();
    addQmc();
    TEST_ASSERT_TRUE(sensorBusInit());

    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_COMPASS, &probe,
                                          &address, &whoAmI, &whoAmIValid,
                                          &name));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_OK, probe);
    TEST_ASSERT_EQUAL_STRING("QMC5883L", name);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0,
        eventWriteValueIndex(0x0D, 0x0A, 0x80U));
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0,
        eventWriteValueIndex(0x0D, 0x0B, 0x01U));
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0,
        eventWriteValueIndex(0x0D, 0x09, 0x1DU));
}

static void test_hmc_init_follows_inav_sequence(void)
{
    sensorProbeStatus_t probe;
    const char *name = NULL;
    uint8_t address = 0U;
    uint8_t whoAmI = 0U;
    bool whoAmIValid = false;

    addMpu();
    s_present[0x1E] = true;
    s_regs[0x1E][0x0A] = 'H';
    TEST_ASSERT_TRUE(sensorBusInit());

    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_COMPASS, &probe,
                                          &address, &whoAmI, &whoAmIValid,
                                          &name));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_OK, probe);
    TEST_ASSERT_EQUAL_STRING("HMC5883L", name);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0,
        eventWriteValueIndex(0x1E, 0x00, 0x78U));
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0,
        eventWriteValueIndex(0x1E, 0x01, 0x20U));
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0,
        eventWriteValueIndex(0x1E, 0x02, 0x00U));
}

static void test_bmp180_wrong_id_leaves_baro_absent(void)
{
    addMpu();
    s_present[0x77] = true;
    s_regs[0x77][0xD0] = 0x56U;

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHealth()->imuPresent);
    TEST_ASSERT_FALSE(sensorBusHealth()->baroPresent);
    TEST_ASSERT_EQUAL_INT(-1, eventReadIndex(0x77, 0xF7, 6));
}


static void test_hardware_none_skips_classes(void)
{
    s_paramAccHardware = 0;
    s_paramBaroHardware = 0;
    s_paramMagHardware = 0;
    addMpu();
    addBmp();
    addQmc();

    TEST_ASSERT_FALSE(sensorBusInit());
    TEST_ASSERT_FALSE(sensorBusHealth()->imuPresent);
    TEST_ASSERT_FALSE(sensorBusHealth()->baroPresent);
    TEST_ASSERT_FALSE(sensorBusHealth()->magPresent);
    TEST_ASSERT_EQUAL_INT(0, s_logLen);

    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_UINT32(0, sensorBusHealth()->imuErrors);
    TEST_ASSERT_EQUAL_UINT32(0, sensorBusHealth()->baroErrors);
    TEST_ASSERT_EQUAL_UINT32(0, sensorBusHealth()->magErrors);
    /* i2c_speed is still applied once. */
    TEST_ASSERT_EQUAL_INT(1, s_speedLen);
    TEST_ASSERT_EQUAL_UINT32(400000U, s_speeds[0]);
}

static void test_forced_acc_hardware_selects_part(void)
{
    addMpuWithId(0x70);
    s_paramAccHardware = 11; /* ACC_MPU6050 */

    TEST_ASSERT_FALSE(sensorBusInit());
    TEST_ASSERT_FALSE(sensorBusHealth()->imuPresent);

    sensorBusTestReset();
    s_paramAccHardware = 3; /* ACC_MPU6500 */
    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_EQUAL_INT(IMU_TYPE_MPU6500, sensorBusHealth()->imuType);
}

static void test_forced_baro_hardware_selects_bmp180(void)
{
    sensorProbeStatus_t probe;
    const char *name = NULL;

    addBmp();
    s_paramBaroHardware = 2; /* BARO_BMP085 (BMP180 register map) */

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHealth()->baroPresent);
    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_BARO, &probe, NULL,
                                          NULL, NULL, &name));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_OK, probe);
    TEST_ASSERT_EQUAL_STRING("BMP085", name);

    sensorBusTestReset();
    mockReset();
    fakeClockReset(1000U);
    addBmp280(0x77);
    TEST_ASSERT_FALSE(sensorBusInit());
    TEST_ASSERT_FALSE(sensorBusHealth()->baroPresent);
}

static void test_forced_mag_hardware_selects_part(void)
{
    sensorProbeStatus_t probe;
    const char *name = NULL;

    addMpu();
    addQmc();
    s_paramMagHardware = 2; /* MAG_HMC5883 */

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHealth()->imuPresent);
    TEST_ASSERT_FALSE(sensorBusHealth()->magPresent);

    s_present[0x1E] = true;
    s_regs[0x1E][0x0A] = 'H';
    sensorBusTestReset();
    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHealth()->magPresent);
    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_COMPASS, &probe, NULL,
                                          NULL, NULL, &name));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_OK, probe);
    TEST_ASSERT_EQUAL_STRING("HMC5883L", name);
}

static void test_unsupported_hardware_reports_error(void)
{
    sensorProbeStatus_t probe = SENSOR_PROBE_OK;

    s_paramAccHardware = 12; /* ACC_FAKE: no driver */
    addBmp();
    addQmc();

    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_FALSE(sensorBusHealth()->imuPresent);
    TEST_ASSERT_TRUE(sensorBusHealth()->baroPresent);
    TEST_ASSERT_TRUE(sensorBusHealth()->magPresent);
    TEST_ASSERT_TRUE(sensorBusProbeStatus(SENSOR_CLASS_ACCGYRO, &probe, NULL,
                                          NULL, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(SENSOR_PROBE_WRONG_ID, probe);
    TEST_ASSERT_EQUAL_INT(0, s_hardwareLogCount);
    TEST_ASSERT_EQUAL_INT(0, s_callsTo[0x68]);
}

static void test_i2c_speed_maps_index_to_hal(void)
{
    static const struct {
        int32_t index;
        uint32_t hz;
    } k_speeds[] = {
        {0, 400000U},
        {1, 800000U},
        {2, 100000U},
        {3, 200000U},
    };

    for (size_t i = 0U; i < sizeof(k_speeds) / sizeof(k_speeds[0]); ++i) {
        mockReset();
        sensorBusTestReset();
        fakeClockReset(1000U);
        s_paramI2cSpeed = k_speeds[i].index;

        TEST_ASSERT_FALSE(sensorBusInit());
        TEST_ASSERT_EQUAL_INT(1, s_speedLen);
        TEST_ASSERT_EQUAL_UINT32(k_speeds[i].hz, s_speeds[0]);
        TEST_ASSERT_EQUAL_UINT32(k_speeds[i].hz, s_currentSpeed);
    }
}

static void test_t2_raw_counts_not_clipped_and_physical_q15(void)
{
    magRawSample_t raw;
    magSample_t phys;

    addMpu();
    addQmc();
    setQmcRaw(24000, -24000, 12000);

    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();

    TEST_ASSERT_TRUE(sensorBusGetMagRaw(&raw));
    TEST_ASSERT_EQUAL_INT16(24000, raw.mx);
    TEST_ASSERT_EQUAL_INT16(-24000, raw.my);
    TEST_ASSERT_EQUAL_INT16(12000, raw.mz);

    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&phys));
    TEST_ASSERT_EQUAL_INT16(q15FromRat(24000, 3000), phys.mx);
    TEST_ASSERT_EQUAL_INT16(q15FromRat(-24000, 3000), phys.my);
    TEST_ASSERT_EQUAL_INT16(q15FromRat(12000, 3000), phys.mz);

    TEST_ASSERT_TRUE(paramSet("magzero_x", 24000, NULL));
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&phys));
    TEST_ASSERT_EQUAL_INT16(0, phys.mx);
}

static void test_t5_physical_and_normalized_formulas_and_mount(void)
{
    magSample_t physBefore;
    magSample_t physAfter;
    magNormalizedSample_t normBefore;
    magNormalizedSample_t normAfter;

    addMpu();
    addQmc();
    setQmcRaw(6000, 3000, 0);
    TEST_ASSERT_TRUE(paramSet("magzero_x", 1000, NULL));
    TEST_ASSERT_TRUE(paramSet("magzero_y", 500, NULL));

    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();

    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&physBefore));
    TEST_ASSERT_TRUE(sensorBusGetMagNormalized(&normBefore));
    TEST_ASSERT_EQUAL_INT16(q15FromRat(5000, 3000), physBefore.mx);
    TEST_ASSERT_EQUAL_INT16(q15FromRat(2500, 3000), physBefore.my);
    TEST_ASSERT_EQUAL_INT16(0, physBefore.mz);
    TEST_ASSERT_EQUAL_INT32(5000, normBefore.x);
    TEST_ASSERT_EQUAL_INT32(2500, normBefore.y);
    TEST_ASSERT_EQUAL_INT32(0, normBefore.z);

    /* maggain_y 2048 halves only the normalized y view. */
    TEST_ASSERT_TRUE(paramSet("maggain_y", 2048, NULL));
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&physAfter));
    TEST_ASSERT_TRUE(sensorBusGetMagNormalized(&normAfter));
    TEST_ASSERT_EQUAL_INT16(physBefore.mx, physAfter.mx);
    TEST_ASSERT_EQUAL_INT16(physBefore.my, physAfter.my);
    TEST_ASSERT_EQUAL_INT32(5000, normAfter.x);
    TEST_ASSERT_EQUAL_INT32(1250, normAfter.y);

    /* CW90 mount applies once to both views: x' = y, y' = -x. */
    TEST_ASSERT_TRUE(paramSet("align_mag", 2, NULL));
    sensorBusProcess500Hz();
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&physAfter));
    TEST_ASSERT_TRUE(sensorBusGetMagNormalized(&normAfter));
    TEST_ASSERT_EQUAL_INT16(q15FromRat(2500, 3000), physAfter.mx);
    TEST_ASSERT_EQUAL_INT16((int16_t)-q15FromRat(5000, 3000), physAfter.my);
    TEST_ASSERT_EQUAL_INT32(1250, normAfter.x);
    TEST_ASSERT_EQUAL_INT32(-5000, normAfter.y);
}

static void test_hardware_healthy_follows_bound_fields_without_param_get(void)
{
    s_paramAccHardware = SENSOR_HARDWARE_NONE;
    s_paramBaroHardware = SENSOR_HARDWARE_NONE;
    s_paramMagHardware = SENSOR_HARDWARE_NONE;
    TEST_ASSERT_FALSE(sensorBusInit());
    TEST_ASSERT_TRUE(sensorBusHardwareHealthy());

    TEST_ASSERT_TRUE(paramSet("acc_hardware", SENSOR_HARDWARE_AUTODETECT, NULL));
    s_paramGetCalls = 0U;
    TEST_ASSERT_FALSE(sensorBusHardwareHealthy());
    TEST_ASSERT_EQUAL_UINT32(0U, s_paramGetCalls);

    TEST_ASSERT_TRUE(paramSet("acc_hardware", SENSOR_HARDWARE_NONE, NULL));
    TEST_ASSERT_TRUE(paramSet("baro_hardware", SENSOR_HARDWARE_AUTODETECT, NULL));
    s_paramGetCalls = 0U;
    TEST_ASSERT_FALSE(sensorBusHardwareHealthy());
    TEST_ASSERT_EQUAL_UINT32(0U, s_paramGetCalls);

    TEST_ASSERT_TRUE(paramSet("baro_hardware", SENSOR_HARDWARE_NONE, NULL));
    TEST_ASSERT_TRUE(paramSet("mag_hardware", SENSOR_HARDWARE_AUTODETECT, NULL));
    s_paramGetCalls = 0U;
    TEST_ASSERT_FALSE(sensorBusHardwareHealthy());
    TEST_ASSERT_EQUAL_UINT32(0U, s_paramGetCalls);

    TEST_ASSERT_TRUE(paramSet("mag_hardware", SENSOR_HARDWARE_NONE, NULL));
    s_paramGetCalls = 0U;
    TEST_ASSERT_TRUE(sensorBusHardwareHealthy());
    TEST_ASSERT_EQUAL_UINT32(0U, s_paramGetCalls);
}

static void test_mag_pipeline_refresh_reads_bound_fields_without_param_get(void)
{
    addMpu();
    addQmc();
    setQmcRaw(6000, 0, 0);
    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();

    TEST_ASSERT_TRUE(paramSet("align_mag", 2, NULL));
    s_paramGetCalls = 0U;
    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_UINT32(0U, s_paramGetCalls);

    TEST_ASSERT_TRUE(paramSet("align_board_yaw", 90, NULL));
    s_paramGetCalls = 0U;
    sensorBusProcess500Hz();
    TEST_ASSERT_EQUAL_UINT32(0U, s_paramGetCalls);
}

static void test_t10_hil_normalized_bypasses_mount(void)
{
    magNormalizedSample_t in = { 0, 100, 0, 0 };
    magNormalizedSample_t out;
    magRawSample_t raw;
    magSample_t phys;

    TEST_ASSERT_TRUE(paramSet("align_mag", 2, NULL));
    sensorBusTestReset();
    hilInit();
    TEST_ASSERT_TRUE(hilSetActive(true));
    hilInjectMag(&in);

    TEST_ASSERT_TRUE(sensorBusGetMagNormalized(&out));
    TEST_ASSERT_EQUAL_INT32(0, out.x);
    TEST_ASSERT_EQUAL_INT32(100, out.y);
    TEST_ASSERT_EQUAL_INT32(0, out.z);
    TEST_ASSERT_FALSE(sensorBusGetMagRaw(&raw));
    TEST_ASSERT_FALSE(sensorBusGetMagPhysical(&phys));

    fakeClockAdvanceMs(HIL_SAMPLE_TIMEOUT_MS + 1U);
    TEST_ASSERT_FALSE(sensorBusGetMagNormalized(&out));
    hilSetActive(false);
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
    RUN_TEST(test_imu_failure_keeps_driver_and_recovers);
    RUN_TEST(test_baro_failure_keeps_driver_and_reports_errors);
    RUN_TEST(test_mag_failure_keeps_driver_and_reports_errors);
    RUN_TEST(test_qmc5883p_drdy_miss_keeps_sample_and_recovers);
    RUN_TEST(test_qmc5883p_init_failure_stays_absent);
    RUN_TEST(test_no_double_init);
    RUN_TEST(test_counters_wrap);
    RUN_TEST(test_imu_status_sample_count_tracks_valid_reads);
    RUN_TEST(test_process_before_init_is_safe);
    RUN_TEST(test_imu_type_mpu6500_in_status);
    RUN_TEST(test_imu_type_icm20602_in_status);
    RUN_TEST(test_imu_unknown_id_marks_absent);
    RUN_TEST(test_mpu9250_detected_and_initialised);
    RUN_TEST(test_accgyro_known_ids_still_detected);
    RUN_TEST(test_ak8963_fuse_rom_asa_and_st2_order);
    RUN_TEST(test_ak8963_absent_leaves_imu_ok);
    RUN_TEST(test_bmp280_at_0x76_compensates);
    RUN_TEST(test_bmp280_at_0x77_compensates);
    RUN_TEST(test_bmp280_degenerate_calibration_absent);
    RUN_TEST(test_bmp280_absent_leaves_imu_and_compass_ok);
    RUN_TEST(test_hil_baro_injection_marks_the_sensor_present);
    RUN_TEST(test_hil_stale_imu_does_not_fall_back_to_hardware);
    RUN_TEST(test_mpu6050_init_uses_150ms_and_speed_switch);
    RUN_TEST(test_mpu6500_init_uses_signal_path_sequence);
    RUN_TEST(test_icm20602_init_uses_signal_path_sequence);
    RUN_TEST(test_mpu6050_write_failure_reports_config_failed);
    RUN_TEST(test_sensor_bus_init_mpu6050_reset_at_init_speed);
    RUN_TEST(test_sensor_bus_init_mpu6050_spends_150ms_settle);
    RUN_TEST(test_sensor_bus_init_mpu6500_signal_path_sequence);
    RUN_TEST(test_sensor_bus_init_part_sequences_differ);
    RUN_TEST(test_sensor_bus_init_nack_restores_fast_clock);
    RUN_TEST(test_qmc_init_follows_inav_sequence);
    RUN_TEST(test_hmc_init_follows_inav_sequence);
    RUN_TEST(test_bmp180_wrong_id_leaves_baro_absent);
    RUN_TEST(test_hardware_none_skips_classes);
    RUN_TEST(test_forced_acc_hardware_selects_part);
    RUN_TEST(test_forced_baro_hardware_selects_bmp180);
    RUN_TEST(test_forced_mag_hardware_selects_part);
    RUN_TEST(test_unsupported_hardware_reports_error);
    RUN_TEST(test_i2c_speed_maps_index_to_hal);
    RUN_TEST(test_t2_raw_counts_not_clipped_and_physical_q15);
    RUN_TEST(test_t5_physical_and_normalized_formulas_and_mount);
    RUN_TEST(test_hardware_healthy_follows_bound_fields_without_param_get);
    RUN_TEST(test_mag_pipeline_refresh_reads_bound_fields_without_param_get);
    RUN_TEST(test_t10_hil_normalized_bypasses_mount);
    return UNITY_END();
}
