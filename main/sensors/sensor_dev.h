/*
 * S1/S2/S3 - Sensor device descriptors.
 *
 * One busDevice_t per device plus one typed device record per sensor class.
 * Shape mirrors iNav:
 *   drivers/sensor.h:39-48        sensorReadFuncPtr style function pointers
 *   drivers/accgyro/accgyro.h     gyroDev_t, accDev_t
 *   drivers/compass/compass.h     magDev_t
 *   drivers/barometer/barometer.h baroDev_t
 *   drivers/bus.h                 busDevice_t (bus instance + 7-bit address)
 *
 * A driver never owns an I2C address: the orchestrator fills busDev before
 * detect() is called, exactly like iNav's busDeviceOpen() does.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "bmp180.h"   /* baroSample_t */
#include "mag.h"      /* magSample_t, magType_t */
#include "mpu6050.h"  /* imuSample_t, imuType_t */

/* The platforms in this project have one physical I2C bus. */
#define SENSOR_I2C_BUS_INSTANCE 0U

typedef enum {
    SENSOR_BUS_NONE = 0,
    SENSOR_BUS_I2C
} sensorBusType_t;

typedef struct {
    sensorBusType_t type;
    uint8_t instance;
    uint8_t address;      /* 7-bit */
} busDevice_t;

/* Fields every device shares. */
typedef struct {
    busDevice_t busDev;
    uint8_t whoAmI;       /* value read from the part's id register */
    bool whoAmIValid;     /* true when the id register read succeeded */
    bool healthy;         /* true after a successful init */
    uint16_t sampleRateHz;
    uint32_t errors;
} sensorDev_t;

typedef enum {
    SENSOR_CLASS_ACCGYRO = 0,
    SENSOR_CLASS_COMPASS,
    SENSOR_CLASS_BARO,
    SENSOR_CLASS_COUNT
} sensorClass_t;

struct gyroDev_s;
typedef bool (*sensorGyroDetectFuncPtr)(struct gyroDev_s *gyro);
typedef bool (*sensorGyroInitFuncPtr)(struct gyroDev_s *gyro);
typedef bool (*sensorGyroReadFuncPtr)(struct gyroDev_s *gyro, imuSample_t *out);

typedef struct gyroDev_s {
    sensorDev_t dev;
    imuType_t type;
    sensorGyroInitFuncPtr initFn;
    sensorGyroReadFuncPtr readFn;
} gyroDev_t;

struct accDev_s;
typedef bool (*sensorAccInitFuncPtr)(struct accDev_s *acc);
typedef bool (*sensorAccReadFuncPtr)(struct accDev_s *acc, imuSample_t *out);

/* Accelerometer half of an accgyro part. The parts implemented here read
 * accel and gyro in one 14-byte burst, so the accel record is a view over the
 * same bus device; it exists so a future split has the seam. */
typedef struct accDev_s {
    sensorDev_t dev;
    sensorAccInitFuncPtr initFn;
    sensorAccReadFuncPtr readFn;
} accDev_t;

struct magDev_s;
typedef bool (*sensorMagDetectFuncPtr)(struct magDev_s *mag);
typedef bool (*sensorMagInitFuncPtr)(struct magDev_s *mag);
/* Both readers return chip-native raw counts in register order; the common
 * layer applies axis map/sign and the Q15 conversion. */
typedef bool (*sensorMagReadFuncPtr)(struct magDev_s *mag, int16_t raw[3]);
typedef bool (*sensorMagRawReadFuncPtr)(struct magDev_s *mag, int16_t raw[3]);

typedef struct magDev_s {
    sensorDev_t dev;
    magType_t type;
    int32_t lsbPerGauss;
    int8_t axisMap[3];    /* source raw index for output x/y/z */
    uint8_t axisSign[3];  /* 0 = positive, 1 = negated */
    sensorMagInitFuncPtr initFn;
    sensorMagReadFuncPtr readFn;
    sensorMagRawReadFuncPtr rawReadFn;
} magDev_t;

struct baroDev_s;
typedef bool (*sensorBaroDetectFuncPtr)(struct baroDev_s *baro);
typedef bool (*sensorBaroInitFuncPtr)(struct baroDev_s *baro);
typedef bool (*sensorBaroStartFuncPtr)(struct baroDev_s *baro);
typedef bool (*sensorBaroReadFuncPtr)(struct baroDev_s *baro, baroSample_t *out);

typedef struct baroDev_s {
    sensorDev_t dev;
    sensorBaroInitFuncPtr initFn;
    sensorBaroStartFuncPtr startFn;
    sensorBaroReadFuncPtr readFn;
} baroDev_t;
