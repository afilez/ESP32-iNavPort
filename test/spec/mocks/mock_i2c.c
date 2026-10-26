#include "mock_i2c.h"
#include "hal_i2c.h"

#include <string.h>

static uint8_t s_regs[128][256];
static bool s_present[128];
static int s_fail[128];
static bool s_timeout[128];
static int s_calls;
static int s_lastAddr = -1;

void mockI2cReset(void)
{
    memset(s_regs, 0, sizeof(s_regs));
    memset(s_present, 0, sizeof(s_present));
    memset(s_fail, 0, sizeof(s_fail));
    memset(s_timeout, 0, sizeof(s_timeout));
    s_calls = 0;
    s_lastAddr = -1;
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

void mockI2cFailNext(uint8_t addr, int count)
{
    if (addr < 128) {
        s_fail[addr] = count;
    }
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
