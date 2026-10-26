#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t addr;
    uint8_t reg;
    uint8_t value;
} mock_reg_t;

void mockI2cReset(void);
void mockI2cSetDevice(uint8_t addr, bool present);
void mockI2cSetRegister(uint8_t addr, uint8_t reg, uint8_t value);
void mockI2cFailNext(uint8_t addr, int count);
void mockI2cSetTimeout(uint8_t addr, bool enabled);
int mockI2cCallCount(void);
int mockI2cLastAddr(void);
