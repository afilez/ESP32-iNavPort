/*
 * S4 - Sensor bus.
 *
 * Owns the sensor schedule and publishes the latest samples plus per-device
 * health counters. Units and signs follow docs/fc/02-coordinate-and-units.md.
 *
 * IMU samples are published in the body frame: the C1 imu_axis_perm and
 * imu_axis_sign mounting map is applied to accelerometer and gyro before the
 * sample is stored, so attitude, calibration and the MSP raw snapshot all see
 * the mounted sample rather than the chip axes.
 *
 * Contract: docs/fc/components/s4-sensor-bus.md section 3.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "bmp180.h"
#include "mag.h"
#include "mpu6050.h"

typedef struct {
    uint32_t imuSamples;
    uint32_t imuErrors;
    uint32_t baroSamples;
    uint32_t baroErrors;
    uint32_t magSamples;
    uint32_t magErrors;
    bool imuPresent;
    bool baroPresent;
    bool magPresent;
    imuType_t imuType;
} sensorHealth_t;

typedef enum {
    SENSOR_DEVICE_IMU = 0,
    SENSOR_DEVICE_BARO,
    SENSOR_DEVICE_MAG,
    SENSOR_DEVICE_COUNT
} sensorDevice_t;

/* Read-only per-device snapshot for diagnostics. valid is true only while the
 * device is present and the bus holds a sample from it; ageMs is then the time
 * since that sample, and 0 when valid is false. Samples and errors mirror
 * sensorHealth_t. */
typedef struct {
    bool present;
    bool valid;
    uint32_t samples;
    uint32_t errors;
    uint32_t ageMs;
    imuType_t imuType;
    const char *imuName;
    /* IMU soak metrics. Filled for SENSOR_DEVICE_IMU only, zero elsewhere.
     * maxGapUs is the largest interval in microseconds, on the
     * platformMicros() clock, between two consecutive successful IMU reads
     * since init/reset. frozen is true while the last
     * SENSOR_BUS_IMU_FROZEN_SAMPLES successful reads returned the same payload
     * (every field except the timestamp) and clears on the next differing
     * sample. */
    uint32_t maxGapUs;
    bool frozen;
} sensorStatus_t;

/* Initialise S1, S2 and S3 in that order. A missing device is marked absent
 * and does not stop the remaining devices. Returns true when at least one
 * device responded. A second call without an intervening TEST_MODE reset is
 * a no-op returning the first result. */
bool sensorBusInit(void);

/* 500 Hz entry point: read the IMU, advance the barometer state machine and
 * service the 50 Hz magnetometer slot. */
void sensorBusProcess500Hz(void);

/* 10 Hz entry point used by the housekeeping schedule. */
void sensorBusProcess10Hz(void);

/* Copy the latest sample. Returns false for a NULL output, an absent device
 * or before the first successful sample; the caller buffer is untouched. */
bool sensorBusGetImu(imuSample_t *out);
bool sensorBusGetBaro(baroSample_t *out);
bool sensorBusGetMag(magSample_t *out);

/* Never NULL; the returned storage is owned by the bus. */
const sensorHealth_t *sensorBusHealth(void);

/* Copy the diagnostic snapshot for one device. Returns false for a NULL
 * output or an unknown device index; never reports a sample for a device that
 * is absent or has not produced one since the last successful read. */
bool sensorBusGetStatus(sensorDevice_t device, sensorStatus_t *out);
