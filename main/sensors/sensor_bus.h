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

/*
 * Sensor hardware-id values shared by the MSP sensor-config handlers and the
 * probe path. They are iNav 6.0's sensor-type enums: acceleration.h:35-49,
 * barometer.h:24-37 (BARO_BMP085 is the BMP180 register-map id), compass.h:29-46,
 * pitotmeter.h:31-40. The I2C speed order is iNav's deliberately compatible
 * index, drivers/bus_i2c.h:31-34.
 *
 * Only the ids this firmware can drive are accepted; these predicates are the
 * single authority, so MSP validation and `sensorBusInit()` cannot disagree.
 */
#define SENSOR_HARDWARE_NONE       0
#define SENSOR_HARDWARE_AUTODETECT 1

#define SENSOR_ACC_MPU6000  2
#define SENSOR_ACC_MPU6500  3
#define SENSOR_ACC_MPU9250  4
#define SENSOR_ACC_MPU6050 11

#define SENSOR_BARO_BMP180 2

#define SENSOR_MAG_HMC5883 2
#define SENSOR_MAG_QMC5883 7

#define SENSOR_PITOT_MSP 6

#define SENSOR_I2C_SPEED_400KHZ 0
#define SENSOR_I2C_SPEED_800KHZ 1
#define SENSOR_I2C_SPEED_100KHZ 2
#define SENSOR_I2C_SPEED_200KHZ 3

static inline bool sensorHardwareAccSupported(uint8_t id)
{
    return id == SENSOR_HARDWARE_NONE || id == SENSOR_HARDWARE_AUTODETECT ||
           id == SENSOR_ACC_MPU6000 || id == SENSOR_ACC_MPU6050 ||
           id == SENSOR_ACC_MPU6500 || id == SENSOR_ACC_MPU9250;
}

static inline bool sensorHardwareBaroSupported(uint8_t id)
{
    return id == SENSOR_HARDWARE_NONE || id == SENSOR_HARDWARE_AUTODETECT ||
           id == SENSOR_BARO_BMP180;
}

static inline bool sensorHardwareMagSupported(uint8_t id)
{
    return id == SENSOR_HARDWARE_NONE || id == SENSOR_HARDWARE_AUTODETECT ||
           id == SENSOR_MAG_HMC5883 || id == SENSOR_MAG_QMC5883;
}

static inline bool sensorHardwarePitotSupported(uint8_t id)
{
    return id == SENSOR_HARDWARE_NONE || id == SENSOR_HARDWARE_AUTODETECT ||
           id == SENSOR_PITOT_MSP;
}

static inline bool sensorHardwareRangeSupported(uint8_t id)
{
    return id == SENSOR_HARDWARE_NONE;
}

static inline bool sensorHardwareOpflowSupported(uint8_t id)
{
    return id == SENSOR_HARDWARE_NONE;
}

static inline uint32_t sensorHardwareI2cSpeedHz(uint8_t index)
{
    switch (index) {
    case SENSOR_I2C_SPEED_800KHZ:
        return 800000U;
    case SENSOR_I2C_SPEED_100KHZ:
        return 100000U;
    case SENSOR_I2C_SPEED_200KHZ:
        return 200000U;
    case SENSOR_I2C_SPEED_400KHZ:
    default:
        return 400000U;
    }
}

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

/* iNav sensors(SENSOR_BARO) equivalent: true when a barometer was detected or
 * HIL has injected a baro sample in the current session. */
bool sensorBusBaroDetected(void);
bool sensorBusGetMag(magSample_t *out);

/* Copy the raw chip-frame magnetometer sample, before calibration and before
 * any alignment.  The C3/C4 calibration state machine consumes this form;
 * sensorBusGetMag() is the calibrated and aligned airframe sample. */
bool sensorBusGetMagRaw(magSample_t *out);

/* Persist align_mag and refresh the cached calibration step count.
 * Returns false for an out-of-range value or an uninitialised table. */
bool sensorBusSetMagAlign(int32_t align);

/* Never NULL; the returned storage is owned by the bus. */
const sensorHealth_t *sensorBusHealth(void);

/* Copy the diagnostic snapshot for one device. Returns false for a NULL
 * output or an unknown device index; never reports a sample for a device that
 * is absent or has not produced one since the last successful read. */
bool sensorBusGetStatus(sensorDevice_t device, sensorStatus_t *out);
