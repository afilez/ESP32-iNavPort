#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t port;
    uint8_t sda;
    uint8_t scl;
    uint32_t hz;
} hal_i2c_config_t;

bool halI2cInit(const hal_i2c_config_t *cfg);

/*
 * Change the bus clock after init. Devices that use a lower initialization
 * clock (for example the MPU-family reset sequence) switch up to the fast
 * clock once their configuration is complete. hz must be non-zero; a zero
 * clock or a call before halI2cInit() returns false and leaves the current
 * clock untouched. Implementations may round hz to a supported value; the
 * only speeds this project configures are 100 kHz (initialization) and
 * 400 kHz (fast).
 */
bool halI2cSetSpeed(uint32_t hz);

bool halI2cProbe(uint8_t addr7);
bool halI2cWrite(uint8_t addr7, const uint8_t *data, size_t len);
bool halI2cRead(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len);
