/* IBUS telemetry protocol header */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* IBUS baud rate */
#define IBUS_BAUDRATE    115200

/* Frame constants */
#define IBUS_DISCOVER_SENSOR   0x80
#define IBUS_SENSOR_TYPE       0x90
#define IBUS_MEASUREMENT       0xA0
#define IBUS_MAX_ADDR          16

bool ibusInit(void);
void ibusProcess(void);
bool ibusHasValidReading(void);
float ibusGetAirspeedKmh(void);
uint16_t ibusCalculateChecksum(const uint8_t *buf, size_t len);
