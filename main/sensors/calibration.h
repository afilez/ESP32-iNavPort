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
#define CALIB_GYRO_BOOT_WINDOW_MS   2000U
#define CALIB_GYRO_BOOT_STDDEV     32.0f
#define CALIB_ACCEL_FACES           6U
#define CALIB_TIMEOUT_MS            60000U

#define CALIB_GYRO_BIAS_LIMIT_Q15   81    /* floor(5 dps * 32768 / 2000) */
#define CALIB_ACCEL_OFFSET_LIMIT_Q15 2048 /* 1 g in normalised q15 */
#define CALIB_ACCEL_SCALE_UNITY     32767
/* iNav mag_calibration_time default is 30 s, range 20..120
 * (settings.yaml:606-611, compass.c:76,413).  This task uses the default
 * constant rather than adding a persisted parameter. */
#define CALIB_MAG_TIME_MS           30000U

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
    int16_t magZero[3];
    int16_t magGain[3];
    uint8_t validMask;
} calibResult_t;

/* Accelerometer trim as the MSP_CALIBRATION_DATA mapping carries it: the offset
 * is normalised q15 g and the scale is the q15 ratio with CALIB_ACCEL_SCALE_UNITY
 * as unity. */
typedef struct {
    q15_t offset[3];
    q15_t scale[3];
} calibAccelCalibration_t;

/* Magnetometer trim from MSP_CALIBRATION_DATA: zero is raw chip counts and
 * gain is the iNav raw gain with 1024 unity. */
typedef struct {
    int16_t zero[3];
    int16_t gain[3];
} calibMagCalibration_t;

/* Reset the state machine, reload C1 values and validate them.  Returns false
 * when a parameter is missing or a stored group is out of range; the affected
 * group still falls back to identity and calibRejectCount() is incremented for
 * out-of-range values. */
bool calibInit(void);

/* Start one calibration.  GYRO requires the last sample seen by
 * calibProcess() to be stationary.  MAG follows iNav compass.c:383-409: a
 * start zeroes the offsets, sets 1024 gains, resets the rotation gate state
 * and the offset solve, and a repeated command while the run is active
 * re-arms the 30 s window.  ACCEL follows iNav accStartCalibration()
 * (acceleration.c:358-395): the last sample selects the face, a +Z start is a
 * top-up that clears every face and the calibrated state, and a repeated
 * start while the accel run is active is accepted. */
bool calibStart(calibState_t kind);

/* iNav gyroStartCalibration(): start the boot bias window without requiring a
 * sample yet.  Samples are added by calibProcess(); the window is complete
 * after CALIBRATING_GYRO_TIME_MS and the iNav variance gate. */
bool calibStartBootGyro(void);

/* Abort the active run.  The previous result and its validMask are kept. */
void calibAbort(void);

/* HIL owns the sensor stream and feeds already-calibrated body rates, so the
 * board calibration must not learn a bias from simulated motion.
 *   active=true  : skip an in-progress boot gyro run without writing a bias
 *                  (state CALIB_DONE, gyro complete, reason "hil") and abort
 *                  an ACCEL/MAG run;
 *   active=false : if the boot gyro run was skipped for HIL, mark the gyro
 *                  incomplete again and restart boot calibration; otherwise
 *                  leave a normally completed calibration untouched. */
void calibHilSetActive(bool active);

/* Feed one raw IMU sample.  Only the active state consumes data; the last
 * sample is retained so calibStart() can gate on motion and detect the accel
 * face.  CALIB_TIMEOUT_MS aborts GYRO; the MAG window is CALIB_MAG_TIME_MS and
 * the accelerometer face windows are bounded by iNav's 500 ms
 * CALIBRATING_ACC_TIME_MS. */
void calibProcess(const imuSample_t *imu, const magRawSample_t *mag);

calibState_t calibGetState(void);
uint8_t calibGetProgress(void);
bool calibGyroCalibrationComplete(void);
bool calibAccelCalibrationComplete(void);
bool calibMagCalibrationComplete(void);
bool calibIsAnyCalibrating(void);
/* Accepted magnetometer samples in the current or last MAG run.  iNav has no
 * such counter; it exists so host tests and the CLI can observe the 8-degree
 * rotation gate. */
uint16_t calibMagSampleCount(void);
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

/* Set the live magnetometer trim.  All three gains must be at least 1; the
 * result and the magzero_/maggain_ parameters are updated together, but no
 * EEPROM save is requested.  Returns false for NULL or an invalid gain,
 * leaving the previous trim untouched. */
bool calibSetMagCalibration(const calibMagCalibration_t *in);

/* Correct a raw sample in place using a result.  Null-safe. */
void calibApplyImu(const calibResult_t *r, imuSample_t *inout);

/* Convert the normalised q15 result into the physical Q16.16 arrays expected
 * by M4 attitudeApplyCalibration().  Returns false for a NULL result. */
bool calibFillAttitude(const calibResult_t *r, q16_t gyroBias[3],
                       q16_t accelOffset[3], q15_t accelScale[3]);

/* Bitmap of the accelerometer faces collected so far, iNav MSP_CALIBRATION_DATA
 * byte 0 semantics: 0x3F when the calibrated state is set (a non-neutral
 * stored calibration exists), otherwise the per-face progress bits in iNav's
 * accGetCalibrationAxisFlags() order (bitMap {0,1,3,5,2,4},
 * acceleration.c:324-341). */
uint8_t calibAccelFaceMask(void);

/* Number of out-of-range C1 groups rejected since calibInit(). */
uint32_t calibRejectCount(void);

/* Reason for the last refused start; never NULL. */
const char *calibLastReason(void);
