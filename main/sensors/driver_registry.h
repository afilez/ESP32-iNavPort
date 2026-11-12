/*
 * S1/S2/S3 - Driver registry and detect chains.
 *
 * Mirrors iNav sensors/gyro.c:132-198: detect is a chain of per-part
 * xxxGyroDetect() calls, each of which may decline, and the first accept wins.
 * The WHO_AM_I constants follow iNav drivers/accgyro/accgyro_mpu.h:20-40.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sensor_dev.h"

typedef struct {
    const char *name;
    uint8_t whoAmI;
    imuType_t type;
    sensorGyroDetectFuncPtr detect;
} accgyroDriver_t;

typedef struct {
    const char *name;
    sensorMagDetectFuncPtr detect;
} compassDriver_t;

typedef struct {
    const char *name;
    sensorBaroDetectFuncPtr detect;
} baroDriver_t;

typedef enum {
    SENSOR_PROBE_ABSENT = 0,  /* no ACK on any candidate address */
    SENSOR_PROBE_WRONG_ID,    /* ACKed, but no detector claimed the id */
    SENSOR_PROBE_INIT_FAILED, /* detector claimed the id, init failed */
    SENSOR_PROBE_OK
} sensorProbeStatus_t;

typedef struct {
    sensorProbeStatus_t status;
    uint8_t whoAmI;
    bool whoAmIValid;
    const char *driverName;
} sensorDetectResult_t;

void sensorDevSetBus(sensorDev_t *dev, const busDevice_t *bus);

const accgyroDriver_t *sensorAccgyroDrivers(size_t *count);
const compassDriver_t *sensorCompassDrivers(size_t *count);
const baroDriver_t *sensorBaroDrivers(size_t *count);

/* Probe candidates per class. The caller builds a busDevice_t from each one
 * and runs the chain; absent addresses cost one HAL probe. */
const uint8_t *sensorCandidateAddresses(sensorClass_t sensorClass, size_t *count);

/* Walk one class table on one bus address. busDev is copied into the device
 * before every detect() call. On success the device is populated and init is
 * not run; use sensorDetectAndInitChain() for the normal path. */
bool sensorDetectChain(sensorClass_t sensorClass, busDevice_t *bus,
                       void *device, sensorDetectResult_t *result);

/* Detect and initialise. An init failure continues the walk, so a QMC5883L
 * that ACKs but rejects its configuration still falls back to the HMC5883L. */
bool sensorDetectAndInitChain(sensorClass_t sensorClass, busDevice_t *bus,
                              void *device, sensorDetectResult_t *result);

/* Legacy imu_type forcing: run only the part whose type matches. */
bool sensorAccgyroDetectForType(gyroDev_t *gyro, const busDevice_t *bus,
                                imuType_t type, sensorDetectResult_t *result);

/* Forced detect plus part init; an init failure is reported as
 * SENSOR_PROBE_INIT_FAILED. IMU_TYPE_AUTO must go through the chain instead. */
bool sensorAccgyroInitForType(gyroDev_t *gyro, const busDevice_t *bus,
                              imuType_t type, sensorDetectResult_t *result);

const char *sensorProbeStatusName(sensorProbeStatus_t status);

/* Compass-class entry points implemented by mag.c so the compass drivers are
 * reached through its registry, never directly from sensor_bus.c. */
bool magDetectAndInit(magDev_t *mag, busDevice_t *bus,
                      sensorDetectResult_t *result);
bool magReadDevice(magDev_t *mag, magSample_t *out);
bool magReadDeviceRaw(magDev_t *mag, magRawSample_t *out);

/* Per-class outcome recorded by sensorBusInit()/sensorBusProcess500Hz().
 * Implemented in sensor_bus.c; declared here so the diagnostic command can
 * print it while sensor_bus.h stays frozen.
 *
 * address is the candidate that produced the recorded result, or 0 when no
 * candidate acknowledged. whoAmI is meaningful only while whoAmIValid is true;
 * driverName is the detector that claimed the part, or NULL. */
bool sensorBusProbeStatus(sensorClass_t sensorClass, sensorProbeStatus_t *status,
                          uint8_t *address, uint8_t *whoAmI, bool *whoAmIValid,
                          const char **driverName);

