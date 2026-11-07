/*
 * Host fake for the ESC telemetry sample source.
 *
 * battery.c reads the pack voltage and current through escSensorGetData().
 * test_esc_sensor drives the real parser; the battery tests only need to
 * publish a sample with a chosen data age.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

void fakeEscSensorReset(void);
void fakeEscSensorSet(uint16_t voltage01V, int32_t current, uint8_t dataAge);
void fakeEscSensorSetAge(uint8_t dataAge);
