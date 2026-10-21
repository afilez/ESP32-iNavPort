/*
 * IBUS master for a FlySky sensor chain.
 *
 * The bridge is the upstream master: it assigns addresses by discovery and
 * polls type/measurement.  Chain sensors may aggregate downstream sensors, so
 * type and measurement frames from any address are stored, not only the
 * address currently being polled.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define IBUS_MASTER_MAX_SENSORS 16

typedef struct {
    uint8_t address;
    uint8_t type;
    uint8_t size;
    uint32_t value;
    bool present;
    bool valid;
    uint32_t lastUpdateMs;
} ibusSensor_t;

bool ibusMasterInit(void);
void ibusMasterProcess(void);

uint8_t ibusMasterGetSensorCount(void);
const ibusSensor_t *ibusMasterGetSensor(uint8_t index);
bool ibusMasterGetValue(uint8_t type, uint32_t *value);
