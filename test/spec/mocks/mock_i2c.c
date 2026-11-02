#include "mock_i2c.h"
#include "hal_i2c.h"

#include <string.h>

static uint8_t s_regs[128][256];
static bool s_present[128];
static int s_fail[128];
static bool s_timeout[128];
static int s_calls;
static int s_lastAddr = -1;

#define MOCK_SPEED_MAX 64
static uint32_t s_speeds[MOCK_SPEED_MAX];
static int s_speedLen;
static uint32_t s_currentSpeed = 400000U;

static uint8_t s_failReg;
static int s_failRegCount;

typedef struct {
    uint8_t addr;
    uint8_t reg;
    uint8_t value;
} mockWrite_t;

#define MOCK_WRITE_MAX 256
static mockWrite_t s_writes[MOCK_WRITE_MAX];
static int s_writeLen;

void mockI2cReset(void)
{
    memset(s_regs, 0, sizeof(s_regs));
    memset(s_present, 0, sizeof(s_present));
    memset(s_fail, 0, sizeof(s_fail));
    memset(s_timeout, 0, sizeof(s_timeout));
    s_calls = 0;
    s_lastAddr = -1;
    memset(s_speeds, 0, sizeof(s_speeds));
    s_speedLen = 0;
    s_currentSpeed = 400000U;
    s_failReg = 0U;
    s_failRegCount = 0;
    memset(s_writes, 0, sizeof(s_writes));
    s_writeLen = 0;
}

void mockI2cSetDevice(uint8_t addr, bool present)
{
    if (addr < 128) {
        s_present[addr] = present;
    }
}

void mockI2cSetRegister(uint8_t addr, uint8_t reg, uint8_t value)
{
    if (addr < 128) {
        s_regs[addr][reg] = value;
    }
}

uint8_t mockI2cGetRegister(uint8_t addr, uint8_t reg)
{
    if (addr >= 128) {
        return 0U;
    }
    return s_regs[addr][reg];
}

void mockI2cFailNext(uint8_t addr, int count)
{
    if (addr < 128) {
        s_fail[addr] = count;
    }
}

void mockI2cFailRegisterWrite(uint8_t addr, uint8_t reg, int count)
{
    (void)addr;
    s_failReg = reg;
    s_failRegCount = count;
}

void mockI2cSetTimeout(uint8_t addr, bool enabled)
{
    if (addr < 128) {
        s_timeout[addr] = enabled;
    }
}

int mockI2cCallCount(void)
{
    return s_calls;
}

int mockI2cLastAddr(void)
{
    return s_lastAddr;
}

int mockI2cSpeedChangeCount(void)
{
    return s_speedLen;
}

uint32_t mockI2cSpeedAt(int index)
{
    if (index < 0 || index >= s_speedLen) {
        return 0U;
    }
    return s_speeds[index];
}

uint32_t mockI2cCurrentSpeed(void)
{
    return s_currentSpeed;
}

int mockI2cWriteCount(uint8_t addr, uint8_t reg, uint8_t value)
{
    int count = 0;

    for (int i = 0; i < s_writeLen; ++i) {
        if (s_writes[i].addr == addr && s_writes[i].reg == reg &&
            s_writes[i].value == value) {
            count++;
        }
    }
    return count;
}

static bool usable(uint8_t addr)
{
    s_calls++;
    s_lastAddr = addr;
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
    if (s_writeLen < MOCK_WRITE_MAX) {
        s_writes[s_writeLen].addr = addr7;
        s_writes[s_writeLen].reg = data[0];
        s_writes[s_writeLen].value = (len >= 2U) ? data[1] : 0U;
        s_writeLen++;
    }
    uint8_t reg = data[0];
    for (size_t i = 1; i < len; i++) {
        s_regs[addr7][reg++] = data[i];
    }
    return true;
}

bool halI2cRead(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    if (data == NULL || !usable(addr7)) {
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        data[i] = s_regs[addr7][(uint8_t)(reg + i)];
    }
    return true;
}
