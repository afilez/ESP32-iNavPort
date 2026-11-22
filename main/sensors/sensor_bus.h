/*
 * S4 - Sensor bus.
 *
 * Owns the sensor schedule and publishes the latest samples plus per-device
 * health counters. Units and signs follow docs/fc/02-coordinate-and-units.md.
 *
 * IMU samples are published as the chip/body sample straight from the driver
 * (plus the existing calibration); the single rotation layer is the standard
 * iNav board alignment align_board_roll/pitch/yaw in main/attitude/attitude.c.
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
 * probe path. They are iNav 7.1.0-RC1's sensor-type enums: acceleration.h:35-49,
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

/* iNav sensors/rangefinder.h:24-37; only the ported drivers are selectable. */
#define SENSOR_RANGEFINDER_MSP  3
#define SENSOR_RANGEFINDER_FAKE 8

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
    return id == SENSOR_HARDWARE_NONE || id == SENSOR_RANGEFINDER_MSP ||
           id == SENSOR_RANGEFINDER_FAKE;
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

/* IMU/attitude entry point: read the IMU once per call. */
void sensorBusProcessImu(void);

/* Slow-sensor entry point: advance the barometer state machine (100 ms starts,
 * read polled) and service the 20 ms magnetometer slot. */
void sensorBusProcessSlow(void);

/* Compatibility entry point: sensorBusProcessImu() followed by
 * sensorBusProcessSlow(), preserving the historical single-callback order.
 * Firmware callers use the two split entry points. */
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

/* Copy the raw chip-frame magnetometer counts, after the driver axis map/sign
 * and before zero/gain or mount.  The C3/C4 calibration state machine consumes
 * this form.  Returns false in HIL. */
bool sensorBusGetMagRaw(magRawSample_t *out);

/* Q15 gauss physical view: round((raw - zero) * 32768 / lsb), then the
 * configured mount once.  Returns false in HIL. */
bool sensorBusGetMagPhysical(magSample_t *out);

/* iNav normalized body-frame view: (raw - zero) * 1024 / gain in int32, then
 * the same mount once.  In HIL this returns the injected normalized sample. */
bool sensorBusGetMagNormalized(magNormalizedSample_t *out);

/* Persist align_mag and refresh the cached calibration step count.
 * Returns false for an out-of-range value or an uninitialised table. */
bool sensorBusSetMagAlign(int32_t align);

/* Never NULL; the returned storage is owned by the bus. */
const sensorHealth_t *sensorBusHealth(void);

/* iNav isHardwareHealthy() for the bus-owned sensors: a configured but absent
 * device is a hardware failure.  HIL substitutes the simulator. */
bool sensorBusHardwareHealthy(void);

/* Copy the diagnostic snapshot for one device. Returns false for a NULL
 * output or an unknown device index; never reports a sample for a device that
 * is absent or has not produced one since the last successful read. */
bool sensorBusGetStatus(sensorDevice_t device, sensorStatus_t *out);
