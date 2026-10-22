/*
 * FlySky iBUS receiver-side slave.
 *
 * Exposes the raw IA6B servo channels received from the receiver and the
 * telemetry values that the receiver polls.  Modules above this one map the
 * raw values to microseconds and decide which measurement is valid.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define IBUS_SLAVE_CHANNEL_COUNT 16

typedef struct {
    uint16_t raw[IBUS_SLAVE_CHANNEL_COUNT];
    uint8_t count;
    bool valid;
    uint32_t lastUpdateMs;
} ibusSlaveChannels_t;

bool ibusSlaveInit(void);
void ibusSlaveProcess(void);
const ibusSlaveChannels_t *ibusSlaveGetChannels(void);
void ibusSlaveSetMeasurements(uint16_t voltage01V, bool voltageValid,
                              uint16_t airspeedKmh, bool airspeedValid);
