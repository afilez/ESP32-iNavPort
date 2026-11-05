/*
 * HIL (hardware in the loop) injection.
 *
 * X-Plane 12 and other simulators drive the flight controller through
 * MSP_SIMULATOR (0x201F).  While HIL is active the sensor bus and the
 * receiver publish the injected samples instead of reading hardware, so the
 * whole production control path (attitude, control, mixer, outputs) runs
 * unchanged against simulated physics.
 *
 * Units are the ones the project already uses on the hardware paths:
 *   - IMU:  imuSample_t, raw sensor LSB in the body frame
 *   - baro: baroSample_t, pressure in Pa
 *   - mag:  magSample_t, raw chip-frame LSB
 *   - RC:   microseconds, 1000..2000
 *   - vbat: deci-volts (iNav SIMULATOR_FULL_BATTERY is 126 = 12.6 V)
 *   - airspeed: cm/s, the unit the iNav HITL airspeed field carries
 *
 * Injected samples go stale after HIL_SAMPLE_TIMEOUT_MS; the bus then reports
 * no data and the failsafe path engages, exactly as with a real sensor that
 * stopped answering.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sensors/bmp180.h"
#include "sensors/mag.h"
#include "sensors/mpu6050.h"

#define HIL_RC_CHANNELS         16
#define HIL_SAMPLE_TIMEOUT_MS  200U

/* Simulator flags word bit used to gate the simulator battery voltage.
 * iNav runtime_config.h:186-197 (HITL_SIMULATE_BATTERY = 1 << 1). */
#define HIL_FLAG_SIMULATE_BATTERY (1u << 1)

/* Clear every injected sample and leave HIL inactive. */
void hilInit(void);

/* Enter or leave HIL.  Leaving clears the injected samples so a later entry
 * never starts on stale physics. Returns the new state. */
bool hilSetActive(bool active);
bool hilIsActive(void);

void hilInjectImu(const imuSample_t *sample);
bool hilGetImu(imuSample_t *out);

void hilInjectBaro(const baroSample_t *sample);
bool hilGetBaro(baroSample_t *out);

/* True once a baro sample has been injected in the current HIL session.
 * iNav sets SENSOR_BARO when HITL is enabled (fc_msp.c:3974); this is the
 * project's equivalent presence evidence for the same sensor gate. */
bool hilHasBaro(void);

void hilInjectMag(const magSample_t *sample);
bool hilGetMag(magSample_t *out);

void hilInjectVbat(uint8_t deciVolt);
bool hilGetVbat(uint8_t *out);

void hilInjectAirspeed(uint16_t airspeedCms);
bool hilGetAirspeed(uint16_t *out);

/* MSP_SIMULATOR flags word.  Bits 0..7 come from the first flags byte and
 * bits 8..15 from the HITL_EXTENDED_FLAGS byte (fc_msp.c:3949,4081-4083). */
void hilSetSimulatorFlags(uint16_t flags);
uint16_t hilGetSimulatorFlags(void);

void hilInjectRc(const uint16_t *us, uint8_t count, uint32_t nowMs);
bool hilGetRc(uint16_t *us, uint8_t *count);
