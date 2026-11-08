/*
 * C3 - accelerometer and gyroscope calibration.
 *
 * Contract: docs/fc/components/c3-calibration.md sections 3, 4 and 5.
 * Path: the generation task places the component beside the S4 sensor bus
 * (main/sensors/calibration.*); the document names main/calibration/calib.h.
 *
 * Numeric convention: q15_t values are normalised to the configured full
 * scale (GYRO_FS_DPS = 2000 dps, ACCEL_FS_G = 16 g).  One gyro LSB is
 * 2000/32768 dps and one accel LSB is 16/32768 g.  The MPU6050 returns raw
 * counts at 16.4 LSB/dps and 2048 LSB/g, so raw counts and normalised q15
 * differ by less than 0.1%: 2 dps is 33 LSB, 1 g is 2048 LSB.
 *
 * C1 parameters (persisted by C2):
 *   gyro_bias_x/y/z    Q15 normalised dps, stored after clamping to +-5 dps
 *   accel_ofs_x/y/z    Q15 normalised g, stored after clamping to +-1 g
 *   accel_scale_x/y/z  Q15 ratio, 32767 is unity (2^-15 saturation)
 *
 * Apply: gyro = raw - bias, accel = (raw - offset) * scale / 32768.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"
#include "mag.h"
#include "mpu6050.h"

#define CALIB_GYRO_SAMPLES          200U
#define CALIB_ACCEL_SAMPLES_PER_FACE 200U
#define CALIB_ACCEL_FACES           6U
#define CALIB_TIMEOUT_MS            60000U

#define CALIB_GYRO_BIAS_LIMIT_Q15   81    /* floor(5 dps * 32768 / 2000) */
#define CALIB_ACCEL_OFFSET_LIMIT_Q15 2048 /* 1 g in normalised q15 */
#define CALIB_ACCEL_SCALE_UNITY     32767

#define CALIB_VALID_GYRO            0x01u
#define CALIB_VALID_ACCEL           0x02u
#define CALIB_VALID_MAG             0x04u

typedef enum {
    CALIB_IDLE = 0,
    CALIB_GYRO,
    CALIB_ACCEL,
    CALIB_MAG,
    CALIB_DONE,
    CALIB_ERROR
} calibState_t;

typedef struct {
    q15_t gyroBias[3];
    q15_t accelOffset[3];
    q15_t accelScale[3];
    q15_t magOffset[3];
    q15_t magMatrix[9];
    uint8_t validMask;
} calibResult_t;

/* Accelerometer trim as the MSP_CALIBRATION_DATA mapping carries it: the offset
 * is normalised q15 g and the scale is the q15 ratio with CALIB_ACCEL_SCALE_UNITY
 * as unity. */
typedef struct {
    q15_t offset[3];
    q15_t scale[3];
} calibAccelCalibration_t;

/* Reset the state machine, reload C1 values and validate them.  Returns false
 * when a parameter is missing or a stored group is out of range; the affected
 * group still falls back to identity and calibRejectCount() is incremented for
 * out-of-range values. */
bool calibInit(void);

/* Start one calibration.  GYRO and ACCEL require the last sample seen by
 * calibProcess() to be stationary.  MAG requires at least one magnetometer
 * sample and runs C4's magCalibStart/Sample/Finish/StoreParams; C3 owns the
 * state machine, C4 owns the sphere fit. */
bool calibStart(calibState_t kind);

/* Abort the active run.  The previous result and its validMask are kept. */
void calibAbort(void);

/* Feed one raw IMU sample.  Only the active state consumes data; the last
 * sample is retained so calibStart() can gate on motion.  Timeout is checked
 * on every call. */
void calibProcess(const imuSample_t *imu, const magSample_t *mag);

calibState_t calibGetState(void);
uint8_t calibGetProgress(void);
const calibResult_t *calibGetResult(void);

/* Read/write the C1 group.  calibLoadParams() leaves invalid groups at
 * identity and returns false; calibStoreParams() clamps to the documented
 * ranges before writing. */
bool calibLoadParams(calibResult_t *out);
bool calibStoreParams(const calibResult_t *r);

/* Set the live accelerometer trim.  Both arrays are validated against the C1
 * ranges before anything changes; on success the result and the C1 parameters
 * both carry the trim (RAM only, no persistence).  Returns false for NULL or
 * an unrepresentable value. */
bool calibSetAccelCalibration(const calibAccelCalibration_t *in);

/* Correct a raw sample in place using a result.  Null-safe. */
void calibApplyImu(const calibResult_t *r, imuSample_t *inout);

/* Convert the normalised q15 result into the physical Q16.16 arrays expected
 * by M4 attitudeApplyCalibration().  Returns false for a NULL result. */
bool calibFillAttitude(const calibResult_t *r, q16_t gyroBias[3],
                       q16_t accelOffset[3], q15_t accelScale[3]);

/* Bitmap of the accelerometer faces collected so far, iNav MSP_CALIBRATION_DATA
 * byte 0 semantics: a face bit is set once that face reached
 * CALIB_ACCEL_SAMPLES_PER_FACE (wire bit order from
 * accGetCalibrationAxisFlags()), and all six bits are set only when a
 * non-neutral stored calibration exists. */
uint8_t calibAccelFaceMask(void);

/* Number of out-of-range C1 groups rejected since calibInit(). */
uint32_t calibRejectCount(void);

/* Reason for the last refused start; never NULL. */
const char *calibLastReason(void);
