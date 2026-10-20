/*
 * MSP Airspeed Sensor Interface
 *
 * Define MSP sensor message structure and provide API
 * for reading airspeed data from MSP protocol sensor.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

/* MSPv2 sensor airspeed message payload.
 * Mirrors mspSensorAirspeedDataMessage_t in iNav 6.0
 * src/main/msp/msp_protocol_v2_sensor_msg.h (11 bytes, packed). */
typedef struct __attribute__((packed)) {
    uint8_t  instance;          /* Sensor instance number */
    uint32_t timeMs;            /* Sensor timestamp, ms */
    float    diffPressurePa;    /* Differential pressure, Pa */
    int16_t  temperature;       /* Temperature, centi-degrees C */
} mspSensorAirspeedMessage_t;

/* Initialize MSP sensor interface */
bool mspSensorInit(void);

/* Process incoming MSP packets */
void mspSensorProcess(void);

/* Get differential pressure from latest reading (Pa) */
float mspSensorGetDiffPressure(void);

/* Get temperature from latest reading (centi-degrees C) */
int16_t mspSensorGetTemperature(void);

/* Check if sensor data is valid */
bool mspSensorIsValid(void);

/* Check whether the pitot zero calibration has completed */
bool mspSensorIsCalibrated(void);

/* Get the calibrated zero offset (Pa) */
float mspSensorGetPressureZero(void);

/* Get age of latest sensor reading in milliseconds */
uint32_t mspSensorGetAgeMs(void);

/* Calculate airspeed from pressure using Bernoulli equation */
float mspSensorCalculateAirspeedCms(int32_t pressurePa, float scale);
