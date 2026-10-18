/*
 * MSP Airspeed Sensor Interface
 *
 * Define MSP sensor message structure and provide API
 * for reading airspeed data from MSP protocol sensor.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

/* MSPv2 sensor airspeed message payload */
typedef struct __attribute__((packed)) {
    int32_t diffPressurePa;  /* Differential pressure (Pa * 10000) */
    int32_t temperatureK;    /* Temperature (Kelvin * 100) */
} mspSensorAirspeedMessage_t;

/* Initialize MSP sensor interface */
bool mspSensorInit(void);

/* Process incoming MSP packets */
void mspSensorProcess(void);

/* Get differential pressure from latest reading */
int32_t mspSensorGetDiffPressure(void);

/* Get temperature from latest reading */
int32_t mspSensorGetTemperature(void);

/* Check if sensor data is valid */
bool mspSensorIsValid(void);

/* Get age of latest sensor reading in milliseconds */
uint32_t mspSensorGetAgeMs(void);

/* Calculate airspeed from pressure using Bernoulli equation */
float mspSensorCalculateAirspeedCms(int32_t pressurePa, float scale);
