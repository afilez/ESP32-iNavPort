/*
 * Host fake for the IBUS ESC voltage source.
 *
 * battery.c reads the pack voltage through ibusEscGetVoltage().  The real
 * implementation is the UART master and is not linked into the host battery
 * tests, so the fake reproduces the same accessor contract: a voltage in
 * 0.01 V, a validity flag and the millisecond stamp of the last update.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

void fakeIbusEscReset(void);

/* Publish `voltage01V` as the most recent ESC sample taken at `lastUpdateMs`.
 * The caller controls the stamp so a test can express a stale sample. */
void fakeIbusEscSetVoltage(uint16_t voltage01V, uint32_t lastUpdateMs);
