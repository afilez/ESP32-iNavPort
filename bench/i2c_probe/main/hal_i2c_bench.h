/* Bench-only extensions to the production I2C HAL.
 *
 * The production HAL (hw/hal_i2c.h) has no deinit, so a master bus cannot be
 * re-bound to another pin pair. The bench probe needs exactly that, so this
 * header adds deinit and a probe timeout control. The production HAL source is
 * left untouched. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Release the master bus and every cached device handle. Safe to call twice. */
bool halI2cDeinitExt(void);

/* Probe timeout in milliseconds (default 20). */
void halI2cSetTimeoutExt(uint32_t ms);
