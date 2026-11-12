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
 *   - mag:  magNormalizedSample_t, normalized body-frame (1024 unity)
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

/*
 * Session exit timeout (design: 500 ms).  A live simulator frame refreshes the
 * session timestamp; hilTick() exits the session when no frame arrived within
 * this window.  It is longer than the 10..25 ms plugin frame period so a short
 * USB/console stall does not end the session, while a paused simulator still
 * stops the outputs promptly.
 */
#define HIL_TIMEOUT_MS         500U

/*
 * Maximum age for an injected sample that feeds attitude and control.
 * The X-Plane plugin frame period is 10..25 ms and the console pump can add
 * jitter, so 50 ms tolerates one dropped frame while still invalidating a
 * paused simulator.  The hardware paths keep their 20 ms gate.
 */
#define HIL_MAX_SAMPLE_AGE_MS   50U

/* Simulator flags word bits used by this tree.
 * iNav runtime_config.h:186-197:
 *   HITL_SIMULATE_BATTERY = 1 << 1
 *   HITL_USE_IMU          = 1 << 3
 */
#define HIL_FLAG_SIMULATE_BATTERY (1u << 1)
#define HIL_FLAG_USE_IMU          (1u << 3)

/*
 * Injected attitude truth (deci-degrees on the wire, centi-degrees here).
 * iNav fc_msp.c:4031-4037 consumes the triple in both HITL_USE_IMU branches;
 * when HITL_USE_IMU is clear the values are the airframe truth and Mahony must
 * not run.  The timestamp is the injection time in milliseconds.
 */
typedef struct {
    int32_t  rollCentideg;
    int32_t  pitchCentideg;
    int32_t  yawCentideg;
    uint32_t timestampMs;
} hilAttitudeTruth_t;

/* Clear every injected sample and leave HIL inactive. */
void hilInit(void);

/* Enter or leave HIL.  Entering refreshes the session timestamp; leaving
 * clears the injected samples so a later entry never starts on stale physics.
 * An initial entry drives the output layer's disarm/rearm latch; a re-entry
 * after a timeout preserves the arm state.  An explicit disconnect (active ==
 * false) always forces disarm.  Returns the new state. */
bool hilSetActive(bool active);
bool hilIsActive(void);

/* Periodic session check, called from the control slot.  Exits the session
 * when no live simulator frame arrived within HIL_TIMEOUT_MS.  A timeout exit
 * does not drive the output layer's disarm/rearm latch. */
void hilTick(uint32_t nowMs);

/* Number of timeout-driven session exits since hilInit(). */
uint32_t hilTimeoutCount(void);

void hilInjectImu(const imuSample_t *sample);
bool hilGetImu(imuSample_t *out);

/* True while the injected IMU sample is within HIL_MAX_SAMPLE_AGE_MS. */
bool hilImuFresh(void);

/* Attitude truth from the simulator.  The MSP handler injects it only when
 * HITL_USE_IMU is clear; attitudeUpdate() then publishes it without running
 * Mahony.  hilGetAttitudeTruth() returns false when the sample is stale. */
void hilInjectAttitudeTruth(int32_t rollCdeg, int32_t pitchCdeg,
                            int32_t yawCdeg);
bool hilGetAttitudeTruth(hilAttitudeTruth_t *out);

void hilInjectBaro(const baroSample_t *sample);
bool hilGetBaro(baroSample_t *out);

/* True once a baro sample has been injected in the current HIL session.
 * iNav sets SENSOR_BARO when HITL is enabled (fc_msp.c:3974); this is the
 * project's equivalent presence evidence for the same sensor gate. */
bool hilHasBaro(void);

/* MAG is injected as the iNav normalized body-frame vector
 * ((raw-zero)*1024/gain), not raw chip counts; no calibration or mount is
 * applied on this path. */
void hilInjectMag(const magNormalizedSample_t *sample);
bool hilGetMag(magNormalizedSample_t *out);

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
