/*
 * iNav-compatible ESC telemetry (BLHeli/KISS 10-byte frame).
 *
 * Provenance: iNav 8.0.0 src/main/sensors/esc_sensor.h:29-50 and
 * src/main/sensors/esc_sensor.c:61-293.  The link is FUNCTION_ESCSERIAL,
 * 115200 8N1, receive-only.  This board has no DSHOT output, so it cannot
 * request motor telemetry; the driver runs the iNav state machine in its
 * listen-only form.  That is the default and the only mode here.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t dataAge;
    int16_t temperature;
    int16_t voltage;   /* 0.01 V */
    int32_t current;   /* 0.01 A */
    uint32_t rpm;
} escSensorData_t;

#define ESC_DATA_MAX_AGE 10
#define ESC_DATA_INVALID 255
#define ERPM_PER_LSB     100u

/* Bind to the live PORT_FUNCTION_ESC_SENSOR usage record.  Returns false and
 * leaves the driver idle when no such port is open. */
bool escSensorInitialize(void);
bool escSensorInit(void);

/* One scheduler tick; iNav fc_core.c:1008 runs it from the 100 Hz loop. */
void escSensorUpdate(uint32_t nowMs);

/* NULL before the bind, after it is lost, or when the sample is invalid.  A
 * consumer must still compare dataAge against ESC_DATA_MAX_AGE. */
escSensorData_t *escSensorGetData(void);

/* Single-sensor board: index 0 is the live sample. */
escSensorData_t *getEscTelemetry(uint8_t esc);
uint32_t computeRpm(int16_t erpm);
/* Deterministic helper for tests; runtime computeRpm() reads the configured
 * pole count.  Values below 4 fall back to the 14-pole default. */
uint32_t escSensorComputeRpmForPoles(int16_t erpm, uint8_t motorPoles);
