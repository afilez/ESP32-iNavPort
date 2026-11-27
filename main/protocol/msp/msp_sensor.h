/*
 * MSP Airspeed Sensor Interface
 *
 * Define MSP sensor message structure and provide API
 * for reading airspeed data from MSP protocol sensor.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "msp_protocol.h"

/* MSPv2 sensor airspeed message payload.
 * Mirrors mspSensorAirspeedDataMessage_t in iNav 7.1.0-RC1
 * src/main/msp/msp_protocol_v2_sensor_msg.h (11 bytes, packed). */
typedef struct __attribute__((packed)) {
    uint8_t  instance;          /* Sensor instance number */
    uint32_t timeMs;            /* Sensor timestamp, ms */
    float    diffPressurePa;    /* Differential pressure, Pa */
    int16_t  temperature;       /* Temperature, centi-degrees C */
} mspSensorAirspeedMessage_t;

/* Initialize MSP sensor interface */
bool mspSensorInit(void);

/* Process incoming MSP packets from the shared parser. */
void mspSensorProcess(void);

/* Consume one complete packet from an MSP port.  Only MSPv2 native airspeed
 * frames are accepted; every other packet increments the rejected counter.
 * Returns true when the packet was accepted. */
bool mspSensorProcessPacket(const mspPacket_t *packet);

/*
 * Legacy byte-parser entry point for MSPv2 sensor frames.  The runtime path
 * does not use it: `mspSerialProcessCommand()` dispatches sensor messages to
 * `mspSensorProcessPacket()` on every runtime `PORT_FUNCTION_MSP` port, so the
 * passive airspeed stream is not tied to a dedicated or RX-only UART.
 */
void mspSensorFeedByte(uint8_t byte);

/* Get differential pressure from latest reading (Pa, cold boundary) */
float mspSensorGetDiffPressure(void);

/* Integer millipascal accessors for the 100 Hz bridge (audit section 5.3). */
int32_t mspSensorGetDiffPressureMpa(void);

/* Apply the iNav PT1 low-pass filter to the raw differential pressure.
 * Called once per control slot; safe when no new frame arrived.  No update
 * happens before the pitot zero calibration completes. */
void mspSensorUpdate(void);

/* Get temperature from latest reading (centi-degrees C) */
int16_t mspSensorGetTemperature(void);

/* Check if sensor data is valid */
bool mspSensorIsValid(void);

/* Check whether the pitot zero calibration has completed */
bool mspSensorIsCalibrated(void);

/* Get the calibrated zero offset (Pa, cold boundary) */
float mspSensorGetPressureZero(void);
int32_t mspSensorGetPressureZeroMpa(void);

/* Get age of latest sensor reading in milliseconds.
 * Before the first reading this is the age since mspSensorInit(); afterwards
 * it is the age of the last accepted frame.  It never reports a stale 0. */
uint32_t mspSensorGetAgeMs(void);

/* Number of accepted MSP2_SENSOR_AIRSPEED frames */
uint32_t mspSensorGetFrameCount(void);

/* Received COMMAND_RECEIVED frames rejected by the airspeed layer */
uint32_t mspSensorGetRejectedFrameCount(void);

/* Cumulative parser checksum failures (v1 XOR and v2 CRC8-DVB-S2) */
uint32_t mspSensorGetChecksumErrorCount(void);

/* One-line diagnostic state for a console 'pitot' command to print later */
const char *mspSensorGetStatusString(void);

/* Fixed-point Bernoulli helper: cm/s from differential pressure in mPa. */
int32_t mspSensorAirspeedCmsFromDpMpa(int32_t dpMpa);

/* Calculate airspeed from pressure using Bernoulli equation (scale Q16.16). */
int32_t mspSensorCalculateAirspeedCms(int32_t pressurePa, uint16_t scaleQ16);

/* True while the simulator airspeed is fresh and HIL owns the source.
 * Equivalent to iNav's simulated SENSOR_PITOT availability for the iBUS
 * type-4/6 VSPEED branch. */
bool mspSensorHilAirspeedFresh(void);

/* Publish a HIL airspeed (cm/s) into the pitot store.  iNav overrides the
 * pitot estimate with the simulator airspeed (pitotmeter.c:284-285); this
 * stores the equivalent differential pressure and marks the reading fresh. */
void mspSensorInjectAirspeedCms(uint16_t airspeedCms);
