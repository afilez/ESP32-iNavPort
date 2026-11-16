/*
 * FlySky iBUS telemetry sensor protocol (device side).
 *
 * Reference: Betaflight src/main/telemetry/ibus_shared.c, EdgeTX
 * radio/src/telemetry/flysky_ibus.cpp, iNav 7.1.0-RC1 src/main/telemetry/ibus.c.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define IBUS_BAUDRATE 115200

/* Master request commands (high nibble); address is the low nibble. */
#define IBUS_DISCOVER_SENSOR 0x80
#define IBUS_SENSOR_TYPE     0x90
#define IBUS_MEASUREMENT     0xA0

/* A single sensor sits at position 1 in the chain; address 0 is reserved for
 * the receiver's internal voltage measurement. */
#define IBUS_SENSOR_ADDRESS  1

/* Speed, 2 bytes, km/h. EdgeTX maps this id to ASPD (airspeed). */
#define IBUS_TYPE_SPE        0x7E

bool ibusInit(void);
void ibusProcess(void);
bool ibusHasValidReading(void);
float ibusGetAirspeedKmh(void);
uint16_t ibusCalculateChecksum(const uint8_t *buf, size_t len);
