/*
 * S1 - IMU driver: MPU6050 / MPU6500 / MPU9250 / ICM20602.
 *
 * The three parts share the register map used here (WHO_AM_I 0x75,
 * PWR_MGMT_1 0x6B, SMPLRT_DIV 0x19, CONFIG 0x1A, GYRO_CONFIG 0x1B,
 * ACCEL_CONFIG 0x1C, ACCEL_XOUT_H 0x3B). Selection is by WHO_AM_I unless the
 * C1 imu_type parameter forces a part. Sources: docs/fc/evidence/S1/
 * imu-selection.md.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    int16_t tempCentiC;
    uint32_t timestampMs;
} imuSample_t;

/*
 * imu_type parameter values 0..4 are also the probe request values.
 * IMU_TYPE_UNKNOWN (0xFF) is only a detected-state marker.
 */
typedef enum {
    IMU_TYPE_AUTO     = 0,
    IMU_TYPE_MPU6050  = 1,
    IMU_TYPE_MPU6500  = 2,
    IMU_TYPE_ICM20602 = 3,
    IMU_TYPE_MPU9250  = 4,
    IMU_TYPE_UNKNOWN  = 0xFF
} imuType_t;

typedef enum {
    IMU_PROBE_OK = 0,
    IMU_PROBE_NO_DEVICE,
    IMU_PROBE_UNKNOWN_ID,
    IMU_PROBE_TYPE_MISMATCH,
    IMU_PROBE_CONFIG_FAILED
} imuProbeStatus_t;

#define IMU_WHO_AM_I_MPU6050  0x68u
#define IMU_WHO_AM_I_MPU6500  0x70u
#define IMU_WHO_AM_I_MPU9250  0x71u
#define IMU_WHO_AM_I_ICM20602 0x12u

/* Probe using the imu_type parameter when C1 is linked, auto otherwise. */
bool mpu6050Init(void);

/* The imu_type request, or IMU_TYPE_AUTO when the parameter is unavailable.
 * sensor_bus.c uses it so the detect chain still honours C1. */
imuType_t mpu6050RequestedType(void);

/* Probe with an explicit request. IMU_TYPE_AUTO detects from WHO_AM_I; a
 * forced type must match WHO_AM_I or the probe fails. */
bool mpu6050InitForType(imuType_t type);

bool mpu6050Read(imuSample_t *out);
uint32_t mpu6050ErrorCount(void);

/* Result of the last probe. */
imuType_t mpu6050DetectedType(void);
imuProbeStatus_t mpu6050ProbeStatus(void);

const char *imuTypeName(imuType_t type);
const char *imuProbeStatusName(imuProbeStatus_t status);
