/*
 * C3 - accelerometer and gyroscope calibration implementation.
 *
 * The calibration consumes raw IMU samples and never touches the sensor bus.
 * The accelerometer flow is a port of iNav 8.0 acceleration.c:
 *   - face detection is getPrimaryAxisIndex() (acceleration.c:339-356),
 *   - each face is a zeroCalibrationStartV() window of 500 ms with a 5% of
 *     1 g standard-deviation limit and allowFailure=true
 *     (sensors/sensors.h:45, acceleration.c:392),
 *   - the offset/scale solve is common/maths.c:392-535.
 * A run is committed to the result and to C1 only after every axis validates.
 */
#include "calibration.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "config/param.h"
#include "fc/runtime_config.h"
#include "mag_cal.h"
#include "platform.h"

/* iNav saves the configuration after a successful accelerometer or compass
 * calibration (acceleration.c:506-508, compass.c:440-456).  The firmware links
 * config/storage.c, which owns the parameter table and the NVS backend; the
 * weak reference keeps narrow host binaries linkable.  This is the same
 * explicit save path MSP_EEPROM_WRITE uses, not a second storage owner. */
extern bool storageSaveForce(void) __attribute__((weak));

#define CALIB_AXES 3

#define ACCEL_ONE_G_Q15    2048
/* One-g sanity band for the gyro start/ingest motion gate only.  It is not
 * the accelerometer face window: face detection uses iNav's
 * getPrimaryAxisIndex() tolerance below. */
#define ACCEL_1G_MIN_Q15   1843
#define ACCEL_1G_MAX_Q15   2253
/* iNav CALIBRATING_ACC_TIME_MS (sensors/sensors.h:45). */
#define ACCEL_CAL_WINDOW_MS 500U
/* iNav starts the accelerometer window with acc.dev.acc_1G * 0.05f
 * (acceleration.c:392).  This firmware expresses 1 g as ACCEL_ONE_G_Q15, so
 * the accepted standard deviation is 5% of that value. */
#define ACCEL_CAL_STDDEV_Q15 (0.05f * (float)ACCEL_ONE_G_Q15)
/* Motion gate.  A stationary gyro still carries its bias, which calibration is
 * meant to remove: the fitted IMU sits at about -3.5 dps (-57 LSB) on X, well
 * inside the +-5 dps clamp.  The gate therefore looks at an 8-sample mean and
 * only rejects motion above GYRO_MOTION_LIMIT_Q15, the documented clamp: a
 * bias the calibration can remove cannot block the calibration.  Until the
 * window fills (boot, just after calibInit) the conservative 2 dps limit is
 * used instead. */
#define GYRO_STILL_LIMIT_Q15 33
#define GYRO_MOTION_LIMIT_Q15 82 /* floor(5 dps * 32768 / 2000), +1 LSB */
#define GYRO_STILL_WINDOW 8

/* Accelerometer face order is iNav's position index order
 * (acceleration.c:339-356): 0 = +Z, 1 = -Z, 2 = +X, 3 = -X, 4 = +Y, 5 = -Y. */

static const char *const k_gyroNames[CALIB_AXES] = {
    "gyro_bias_x", "gyro_bias_y", "gyro_bias_z",
};
static const char *const k_accelOffsetNames[CALIB_AXES] = {
    "accel_ofs_x", "accel_ofs_y", "accel_ofs_z",
};
static const char *const k_accelScaleNames[CALIB_AXES] = {
    "accel_scale_x", "accel_scale_y", "accel_scale_z",
};

static calibResult_t s_result;
static calibState_t s_state;
static uint8_t s_progress;
static uint32_t s_startMs;
static uint32_t s_rejectCount;
static const char *s_reason = "idle";

static bool s_haveImu;
static imuSample_t s_lastImu;

static bool s_haveMag;
static uint32_t s_lastMagMs;
static uint16_t s_magAccepted;

static int64_t s_gyroSum[CALIB_AXES];
static uint16_t s_gyroCount;

static bool s_bootGyro;
static bool s_gyroCalibrationComplete;
static bool s_bootGyroSkippedForHil;
static bool s_accelCalibrationComplete;
static uint32_t s_bootGyroStartMs;
static uint32_t s_bootGyroSamples;
static int64_t s_bootGyroSumSq[CALIB_AXES];

static int16_t s_gyroWindow[GYRO_STILL_WINDOW][CALIB_AXES];
static uint8_t s_gyroWindowCount;
static uint8_t s_gyroWindowNext;

/* iNav calibratedPosition[]/accSamples[] (acceleration.c:321-322). */
static bool s_faceDone[CALIB_ACCEL_FACES];
static float s_faceSample[CALIB_ACCEL_FACES][CALIB_AXES];

/* iNav zeroCalibrationVector_t plus its state machine (common/calibration.c:
 * 25-180, common/calibration.h:47-68).  A fresh struct is
 * ZERO_CALIBRATION_NONE, which zeroCalibrationIsCompleteV() reports as
 * complete; only zeroCalibrationStartV() makes it IN_PROGRESS. */
typedef enum {
    ACC_WINDOW_NONE = 0,
    ACC_WINDOW_IN_PROGRESS,
    ACC_WINDOW_DONE,
    ACC_WINDOW_FAIL,
} accWindowState_t;

/* iNav stdev_t (common/maths.h:129-132). */
typedef struct {
    float m_oldM;
    float m_newM;
    float m_oldS;
    float m_newS;
    int m_n;
} accStdev_t;

typedef struct {
    accWindowState_t state;
    uint32_t startMs;
    unsigned sampleCount;
    float accumulated[CALIB_AXES];
    accStdev_t dev[CALIB_AXES];
} accWindow_t;

static accWindow_t s_accWindow;

static void persistCalibration(void);

static q15_t satQ15(int64_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)v;
}

static int64_t abs64(int64_t v)
{
    return v < 0 ? -v : v;
}

static int64_t divRound(int64_t sum, int64_t n)
{
    if (n <= 0) {
        return 0;
    }
    if (sum >= 0) {
        return (sum + n / 2) / n;
    }
    return -((-sum + n / 2) / n);
}

static void identityResult(calibResult_t *r)
{
    memset(r, 0, sizeof(*r));
    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        r->accelScale[axis] = CALIB_ACCEL_SCALE_UNITY;
        r->magGain[axis] = MAG_CAL_GAIN_UNITY;
    }
}

static void syncCalibrationStates(void)
{
    s_accelCalibrationComplete =
        (s_result.validMask & CALIB_VALID_ACCEL) != 0U;
    if (s_accelCalibrationComplete) {
        ENABLE_STATE(ACCELEROMETER_CALIBRATED);
    } else {
        DISABLE_STATE(ACCELEROMETER_CALIBRATED);
    }
    if ((s_result.validMask & CALIB_VALID_MAG) != 0U) {
        ENABLE_STATE(COMPASS_CALIBRATED);
    } else {
        DISABLE_STATE(COMPASS_CALIBRATED);
    }
}

/*
 * iNav keeps no separate persisted "accelerometer calibrated" flag: it derives
 * STATE(ACCELEROMETER_CALIBRATED) from the stored trim, and the neutral trim
 * (all zero offsets, unity gain) means not calibrated (acceleration.c:652-661,
 * accSetCalibrationValues()).  Mirror that rule here so the neutral parameter
 * defaults do not masquerade as a completed six-face calibration.
 */
static bool accelCalibrationIsNeutral(const calibResult_t *r)
{
    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        if (r->accelOffset[axis] != 0 ||
            r->accelScale[axis] != CALIB_ACCEL_SCALE_UNITY) {
            return false;
        }
    }
    return true;
}

/*
 * iNav accGetCalibrationAxisFlags() maps position index to wire bit with
 * bitMap[6] = { 0, 1, 3, 5, 2, 4 } (acceleration.c:332).  The position order
 * is +Z, -Z, +X, -X, +Y, -Y (acceleration.c:339-356), which yields
 * {0x01, 0x02, 0x08, 0x20, 0x04, 0x10}.
 */
static const uint8_t k_faceWireBit[CALIB_ACCEL_FACES] = {
    0x01u, 0x02u, 0x08u, 0x20u, 0x04u, 0x10u,
};

static bool activeState(void)
{
    return s_state == CALIB_GYRO || s_state == CALIB_ACCEL ||
           s_state == CALIB_MAG;
}

static void resetRun(void)
{
    memset(s_gyroSum, 0, sizeof(s_gyroSum));
    memset(s_bootGyroSumSq, 0, sizeof(s_bootGyroSumSq));
    s_gyroCount = 0;
    s_bootGyroSamples = 0;
    s_progress = 0;
}

static void resetAccelRun(void)
{
    memset(s_faceDone, 0, sizeof(s_faceDone));
    memset(s_faceSample, 0, sizeof(s_faceSample));
    memset(&s_accWindow, 0, sizeof(s_accWindow));
    s_accWindow.state = ACC_WINDOW_NONE;
}

static void resetGyroWindow(void)
{
    memset(s_gyroWindow, 0, sizeof(s_gyroWindow));
    s_gyroWindowCount = 0;
    s_gyroWindowNext = 0;
}

static void pushGyroWindow(const imuSample_t *s)
{
    s_gyroWindow[s_gyroWindowNext][0] = s->gx;
    s_gyroWindow[s_gyroWindowNext][1] = s->gy;
    s_gyroWindow[s_gyroWindowNext][2] = s->gz;
    s_gyroWindowNext = (uint8_t)((s_gyroWindowNext + 1U) % GYRO_STILL_WINDOW);
    if (s_gyroWindowCount < GYRO_STILL_WINDOW) {
        ++s_gyroWindowCount;
    }
}

static bool gyroStill(const imuSample_t *s)
{
    int64_t limit = s_gyroWindowCount >= GYRO_STILL_WINDOW
                        ? GYRO_MOTION_LIMIT_Q15
                        : GYRO_STILL_LIMIT_Q15;
    int64_t sum[CALIB_AXES] = { 0, 0, 0 };

    if (s_gyroWindowCount == 0) {
        return abs64(s->gx) < GYRO_STILL_LIMIT_Q15 &&
               abs64(s->gy) < GYRO_STILL_LIMIT_Q15 &&
               abs64(s->gz) < GYRO_STILL_LIMIT_Q15;
    }

    for (uint8_t i = 0; i < s_gyroWindowCount; ++i) {
        for (int axis = 0; axis < CALIB_AXES; ++axis) {
            sum[axis] += s_gyroWindow[i][axis];
        }
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        if (abs64(divRound(sum[axis], s_gyroWindowCount)) >= limit) {
            return false;
        }
    }
    return true;
}

static bool imuStationary(const imuSample_t *s)
{
    int64_t sq = (int64_t)s->ax * s->ax + (int64_t)s->ay * s->ay +
                 (int64_t)s->az * s->az;
    int64_t lo = (int64_t)ACCEL_1G_MIN_Q15 * ACCEL_1G_MIN_Q15;
    int64_t hi = (int64_t)ACCEL_1G_MAX_Q15 * ACCEL_1G_MAX_Q15;

    if (!gyroStill(s)) {
        return false;
    }
    return sq >= lo && sq <= hi;
}

/*
 * iNav getPrimaryAxisIndex() (acceleration.c:339-356).  It works on a copy of
 * accADC after applySensorAlignment(); iNav accInit() sets accAlign to
 * ALIGN_DEFAULT (acceleration.c:127), so the project's sensor-frame sample is
 * the same vector and no alignment step is needed.  The /1.5 tolerance is
 * atan(1 / 1.5) = 33 deg, not a face window.
 */
static int getPrimaryAxisIndex(const imuSample_t *s)
{
    float x = fabsf((float)s->ax);
    float y = fabsf((float)s->ay);
    float z = fabsf((float)s->az);

    if ((z / 1.5f) > x && (z / 1.5f) > y) {
        return s->az > 0 ? 0 : 1;
    }
    if ((x / 1.5f) > y && (x / 1.5f) > z) {
        return s->ax > 0 ? 2 : 3;
    }
    if ((y / 1.5f) > x && (y / 1.5f) > z) {
        return s->ay > 0 ? 4 : 5;
    }
    return -1;
}

/*
 * Welford accumulator and standard deviation, ported from iNav
 * common/maths.c:188-215 so the 5% acceptance test is the same statistic.
 */
static void accDevClear(accStdev_t *dev)
{
    dev->m_n = 0;
}

static void accDevPush(accStdev_t *dev, float x)
{
    dev->m_n++;
    if (dev->m_n == 1) {
        dev->m_oldM = dev->m_newM = x;
        dev->m_oldS = 0.0f;
    } else {
        dev->m_newM = dev->m_oldM + (x - dev->m_oldM) / dev->m_n;
        dev->m_newS = dev->m_oldS + (x - dev->m_oldM) * (x - dev->m_newM);
        dev->m_oldM = dev->m_newM;
        dev->m_oldS = dev->m_newS;
    }
}

static float accDevStandardDeviation(const accStdev_t *dev)
{
    float variance = dev->m_n > 1 ? dev->m_newS / (dev->m_n - 1) : 0.0f;

    return sqrtf(variance);
}

/* iNav zeroCalibrationStartV() (common/calibration.c:112-129). */
static void accWindowStart(void)
{
    s_accWindow.state = ACC_WINDOW_IN_PROGRESS;
    s_accWindow.startMs = platformMillis();
    s_accWindow.sampleCount = 0;
    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        s_accWindow.accumulated[axis] = 0.0f;
        accDevClear(&s_accWindow.dev[axis]);
    }
}

/* iNav zeroCalibrationAddValueV() (common/calibration.c:143-191). */
static void accWindowAdd(const float value[CALIB_AXES])
{
    if (s_accWindow.state != ACC_WINDOW_IN_PROGRESS) {
        return;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        s_accWindow.accumulated[axis] += value[axis];
        accDevPush(&s_accWindow.dev[axis], value[axis]);
    }
    s_accWindow.sampleCount++;

    if ((platformMillis() - s_accWindow.startMs) > ACCEL_CAL_WINDOW_MS) {
        bool failed = false;

        for (int axis = 0; axis < CALIB_AXES; ++axis) {
            if (accDevStandardDeviation(&s_accWindow.dev[axis]) >
                ACCEL_CAL_STDDEV_Q15) {
                failed = true;
            }
        }

        if (failed) {
            s_accWindow.state = ACC_WINDOW_FAIL;
        } else {
            for (int axis = 0; axis < CALIB_AXES; ++axis) {
                s_accWindow.accumulated[axis] /=
                    (float)s_accWindow.sampleCount;
            }
            s_accWindow.state = ACC_WINDOW_DONE;
        }
    }
}

static void finishGyroCalibration(uint32_t sampleCount)
{
    calibResult_t next = s_result;

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        int64_t mean = divRound(s_gyroSum[axis], sampleCount);
        next.gyroBias[axis] = satQ15(mean);
        if (next.gyroBias[axis] > CALIB_GYRO_BIAS_LIMIT_Q15) {
            next.gyroBias[axis] = CALIB_GYRO_BIAS_LIMIT_Q15;
        }
        if (next.gyroBias[axis] < -CALIB_GYRO_BIAS_LIMIT_Q15) {
            next.gyroBias[axis] = -CALIB_GYRO_BIAS_LIMIT_Q15;
        }
    }
    next.validMask |= CALIB_VALID_GYRO;

    if (!calibStoreParams(&next)) {
        s_state = CALIB_ERROR;
        s_gyroCalibrationComplete = false;
        s_reason = "parameter store failed";
        return;
    }

    persistCalibration();

    s_result = next;
    s_state = CALIB_DONE;
    s_gyroCalibrationComplete = true;
    s_bootGyro = false;
    s_progress = 100U;
    s_reason = "done";
}

static void processBootGyro(const imuSample_t *s)
{
    uint32_t nowMs = platformMillis();

    if (s_bootGyroSamples == 0U) {
        s_bootGyroStartMs = nowMs;
    }
    s_gyroSum[0] += s->gx;
    s_gyroSum[1] += s->gy;
    s_gyroSum[2] += s->gz;
    s_bootGyroSumSq[0] += (int64_t)s->gx * s->gx;
    s_bootGyroSumSq[1] += (int64_t)s->gy * s->gy;
    s_bootGyroSumSq[2] += (int64_t)s->gz * s->gz;
    ++s_bootGyroSamples;
    s_progress = (uint8_t)(((uint32_t)(nowMs - s_bootGyroStartMs) * 100U) /
                           CALIB_GYRO_BOOT_WINDOW_MS);

    if ((uint32_t)(nowMs - s_bootGyroStartMs) <= CALIB_GYRO_BOOT_WINDOW_MS) {
        return;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        double n = (double)s_bootGyroSamples;
        double sum = (double)s_gyroSum[axis];
        double variance = (n * (double)s_bootGyroSumSq[axis] - sum * sum) /
                          (n * n);

        if (variance < 0.0) {
            variance = 0.0;
        }
        if (sqrt(variance) > CALIB_GYRO_BOOT_STDDEV) {
            memset(s_gyroSum, 0, sizeof(s_gyroSum));
            memset(s_bootGyroSumSq, 0, sizeof(s_bootGyroSumSq));
            s_bootGyroSamples = 0U;
            s_bootGyroStartMs = nowMs;
            s_progress = 0U;
            return;
        }
    }

    finishGyroCalibration(s_bootGyroSamples);
}

static void processGyro(const imuSample_t *s)
{
    int16_t raw[CALIB_AXES] = { s->gx, s->gy, s->gz };

    if (s_bootGyro) {
        processBootGyro(s);
        return;
    }

    if (!imuStationary(s) || s_gyroCount >= CALIB_GYRO_SAMPLES) {
        return;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        s_gyroSum[axis] += raw[axis];
    }
    ++s_gyroCount;
    s_progress = (uint8_t)((s_gyroCount * 100U) / CALIB_GYRO_SAMPLES);

    if (s_gyroCount < CALIB_GYRO_SAMPLES) {
        return;
    }

    finishGyroCalibration(s_gyroCount);
}

/*
 * Exact port of iNav common/maths.c:392-535: sensorCalibrationResetState,
 * PushSampleForOffsetCalculation, PushSampleForScaleCalculation, the Gauss
 * LR decomposition and the two solves.  iNav's validate helper tests
 * `isnan(x) && isinf(x)` (maths.c:445-452), which is never true, so the solve
 * result is instead checked for non-finite values before lrintf() below.
 */
typedef struct {
    float XtX[4][4];
    float XtY[4];
} sensorCalState_t;

/* iNav compass.c:368-370 state: the accumulated offset solve, the previous
 * accepted sample and the largest per-axis deviation from zero. */
static sensorCalState_t s_magSolve;
static int16_t s_magPrev[CALIB_AXES];
static int16_t s_magAxisDeviation[CALIB_AXES];

static void sensorCalReset(sensorCalState_t *state)
{
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            state->XtX[i][j] = 0.0f;
        }
        state->XtY[i] = 0.0f;
    }
}

static void sensorCalPushOffset(sensorCalState_t *state, const float sample[3])
{
    state->XtX[0][0] += sample[0] * sample[0];
    state->XtX[0][1] += sample[0] * sample[1];
    state->XtX[0][2] += sample[0] * sample[2];
    state->XtX[0][3] += sample[0];

    state->XtX[1][0] += sample[1] * sample[0];
    state->XtX[1][1] += sample[1] * sample[1];
    state->XtX[1][2] += sample[1] * sample[2];
    state->XtX[1][3] += sample[1];

    state->XtX[2][0] += sample[2] * sample[0];
    state->XtX[2][1] += sample[2] * sample[1];
    state->XtX[2][2] += sample[2] * sample[2];
    state->XtX[2][3] += sample[2];

    state->XtX[3][0] += sample[0];
    state->XtX[3][1] += sample[1];
    state->XtX[3][2] += sample[2];
    state->XtX[3][3] += 1.0f;

    float squareSum = (sample[0] * sample[0]) + (sample[1] * sample[1]) +
                      (sample[2] * sample[2]);
    state->XtY[0] += sample[0] * squareSum;
    state->XtY[1] += sample[1] * squareSum;
    state->XtY[2] += sample[2] * squareSum;
    state->XtY[3] += squareSum;
}

static void sensorCalPushScale(sensorCalState_t *state, int axis,
                               const float sample[3], int target)
{
    for (int i = 0; i < 3; i++) {
        float scaledSample = sample[i] / (float)target;

        state->XtX[axis][i] += scaledSample * scaledSample;
        state->XtX[3][i] += scaledSample * scaledSample;
    }

    state->XtX[axis][3] += 1.0f;
    state->XtY[axis] += 1.0f;
    state->XtY[3] += 1.0f;
}

static void sensorCalGaussLr(float mat[4][4])
{
    uint8_t n = 4;

    for (int i = 0; i < 4; i++) {
        for (int j = i; j < 4; j++) {
            for (int k = 0; k < i; k++) {
                mat[i][j] -= mat[i][k] * mat[k][j];
            }
        }
        for (int j = i + 1; j < n; j++) {
            for (int k = 0; k < i; k++) {
                mat[j][i] -= mat[j][k] * mat[k][i];
            }
            mat[j][i] /= mat[i][i];
        }
    }
}

static void sensorCalForwardSubstitution(float lr[4][4], float y[4],
                                         const float b[4])
{
    for (int i = 0; i < 4; ++i) {
        y[i] = b[i];
        for (int k = 0; k < i; ++k) {
            y[i] -= lr[i][k] * y[k];
        }
    }
}

static void sensorCalBackwardSubstitution(float lr[4][4], float x[4],
                                          float y[4])
{
    for (int i = 3; i >= 0; --i) {
        x[i] = y[i];
        for (int k = i + 1; k < 4; ++k) {
            x[i] -= lr[i][k] * x[k];
        }
        x[i] /= lr[i][i];
    }
}

static void sensorCalSolveLgs(float a[4][4], float x[4], const float b[4])
{
    float y[4] = { 0.0f, 0.0f, 0.0f, 0.0f };

    sensorCalGaussLr(a);
    sensorCalForwardSubstitution(a, y, b);
    sensorCalBackwardSubstitution(a, x, y);
}

static bool sensorCalFinite(const float result[3])
{
    for (int i = 0; i < 3; i++) {
        if (!isfinite(result[i])) {
            return false;
        }
    }
    return true;
}

static bool sensorCalSolveForOffset(sensorCalState_t *state, float result[3])
{
    float beta[4];

    sensorCalSolveLgs(state->XtX, beta, state->XtY);
    for (int i = 0; i < 3; i++) {
        result[i] = beta[i] / 2.0f;
    }
    return sensorCalFinite(result);
}

static bool sensorCalSolveForScale(sensorCalState_t *state, float result[3])
{
    float beta[4];

    sensorCalSolveLgs(state->XtX, beta, state->XtY);
    for (int i = 0; i < 3; i++) {
        result[i] = sqrtf(beta[i]);
    }
    return sensorCalFinite(result);
}

static void persistCalibration(void)
{
    if (storageSaveForce != NULL) {
        (void)storageSaveForce();
    }
}

static bool allFacesDone(void)
{
    for (uint8_t face = 0; face < CALIB_ACCEL_FACES; ++face) {
        if (!s_faceDone[face]) {
            return false;
        }
    }
    return true;
}

/*
 * iNav acceleration.c:454-508.  The offset is solved from the six face means,
 * then the scale solve pushes each mean minus the offset with the 1 g target.
 * iNav's acc.dev.acc_1G is expressed here as ACCEL_ONE_G_Q15 (2048), the
 * project's q15 1 g; the offset result is therefore already in project q15 g.
 * iNav stores gain as result * 4096 (acceleration.c:497) and applies it as
 * gain / 4096 (acceleration.c:118); this project applies scale / 32768
 * (calibApplyImu), so the same multiplier is stored as result * 32768.
 * Q15 cannot hold 32768, so the unity case saturates to
 * CALIB_ACCEL_SCALE_UNITY, the existing project wire limit.
 */
static bool solveAccel(calibResult_t *next)
{
    sensorCalState_t state;
    float result[3];
    float offset[3];
    bool failed = false;

    sensorCalReset(&state);
    for (int face = 0; face < (int)CALIB_ACCEL_FACES; ++face) {
        sensorCalPushOffset(&state, s_faceSample[face]);
    }
    if (!sensorCalSolveForOffset(&state, result)) {
        result[0] = 0.0f;
        result[1] = 0.0f;
        result[2] = 0.0f;
        failed = true;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        offset[axis] = result[axis];
        if (!isfinite(result[axis]) ||
            offset[axis] < -(float)CALIB_ACCEL_OFFSET_LIMIT_Q15 ||
            offset[axis] > (float)CALIB_ACCEL_OFFSET_LIMIT_Q15) {
            failed = true;
        }
        next->accelOffset[axis] = (q15_t)lrintf(offset[axis]);
    }

    sensorCalReset(&state);
    for (int face = 0; face < (int)CALIB_ACCEL_FACES; ++face) {
        float accSample[3];

        for (int axis = 0; axis < CALIB_AXES; ++axis) {
            accSample[axis] = s_faceSample[face][axis] - offset[axis];
        }
        sensorCalPushScale(&state, face / 2, accSample, ACCEL_ONE_G_Q15);
    }
    if (!sensorCalSolveForScale(&state, result)) {
        result[0] = 1.0f;
        result[1] = 1.0f;
        result[2] = 1.0f;
        failed = true;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        float scaled = result[axis] * 32768.0f;

        if (!isfinite(result[axis]) || scaled < 1.0f) {
            failed = true;
            next->accelScale[axis] = (q15_t)CALIB_ACCEL_SCALE_UNITY;
            continue;
        }
        if (scaled > (float)CALIB_ACCEL_SCALE_UNITY) {
            scaled = (float)CALIB_ACCEL_SCALE_UNITY;
        }
        next->accelScale[axis] = (q15_t)lrintf(scaled);
    }

    return !failed;
}

static uint8_t accelFaceProgress(void)
{
    uint8_t done = 0;

    for (uint8_t face = 0; face < CALIB_ACCEL_FACES; ++face) {
        if (s_faceDone[face]) {
            ++done;
        }
    }
    return (uint8_t)((uint32_t)done * 100U / CALIB_ACCEL_FACES);
}

/*
 * iNav performAcclerationCalibration() (acceleration.c:398-512).  Only a
 * sample whose own getPrimaryAxisIndex() is not yet calibrated is added; a
 * wrong pose therefore stalls instead of corrupting a face mean.  The window
 * is DONE/FAIL when the 500 ms period ends, so the caller needs a new
 * accStartCalibration() for the next face.
 */
static void processAccel(const imuSample_t *s)
{
    int face;

    if ((s_result.validMask & CALIB_VALID_ACCEL) != 0u) {
        return;
    }
    if (s_accWindow.state != ACC_WINDOW_IN_PROGRESS) {
        return;
    }

    face = getPrimaryAxisIndex(s);
    if (face < 0 || s_faceDone[face]) {
        return;
    }

    {
        float value[CALIB_AXES] = { (float)s->ax, (float)s->ay, (float)s->az };

        accWindowAdd(value);
    }

    if (s_accWindow.state == ACC_WINDOW_DONE) {
        for (int axis = 0; axis < CALIB_AXES; ++axis) {
            s_faceSample[face][axis] = s_accWindow.accumulated[axis];
        }
        s_faceDone[face] = true;
    } else if (s_accWindow.state == ACC_WINDOW_FAIL) {
        s_faceDone[face] = false;
    }

    /* iNav beeps twice for either window outcome (acceleration.c:444).  This
     * firmware has no beeper subsystem; battery.c:363-364 records the same
     * omission for the iNav battery beeps. */

    if (!allFacesDone()) {
        s_progress = accelFaceProgress();
        return;
    }

    {
        calibResult_t next = s_result;

        if (!solveAccel(&next)) {
            memset(s_faceDone, 0, sizeof(s_faceDone));
            s_progress = 0;
            s_reason = "invalid result";
            return;
        }
        next.validMask |= CALIB_VALID_ACCEL;

        if (!calibStoreParams(&next)) {
            s_state = CALIB_ERROR;
            s_reason = "parameter store failed";
            return;
        }

        persistCalibration();

        if (accelCalibrationIsNeutral(&next)) {
            next.validMask &= (uint8_t)~CALIB_VALID_ACCEL;
        }

        s_result = next;
        syncCalibrationStates();
        s_state = CALIB_DONE;
        s_progress = 100U;
        s_reason = "done";
    }
}

static void resetMagSolve(void)
{
    sensorCalReset(&s_magSolve);
    memset(s_magPrev, 0, sizeof(s_magPrev));
    memset(s_magAxisDeviation, 0, sizeof(s_magAxisDeviation));
    s_magAccepted = 0;
}

static void resetMagResult(void)
{
    memset(s_result.magZero, 0, sizeof(s_result.magZero));
    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        s_result.magGain[axis] = MAG_CAL_GAIN_UNITY;
    }
    s_result.validMask &= (uint8_t)~CALIB_VALID_MAG;
}

/* A failed run keeps the previously persisted result (the task requirement
 * that overrides iNav's write-even-when-invalid behavior). */
static void restoreMagResult(void)
{
    magCalib_t previous;

    resetMagResult();
    if (magCalibLoadParams(&previous) && previous.valid) {
        memcpy(s_result.magZero, previous.zero, sizeof(s_result.magZero));
        memcpy(s_result.magGain, previous.gain, sizeof(s_result.magGain));
        s_result.validMask |= CALIB_VALID_MAG;
    }
}

/*
 * iNav compass.c:438-452.  The hard-iron zero comes from the Gauss LR solve
 * (common/maths.c:392-535) and magGain[axis] is ABS(deviation - zero) in raw
 * sensor counts.  Both terms are already raw chip counts, so no unit
 * conversion is applied.  A non-finite solve, a zero/negative gain or an
 * unrepresentable value restores the persisted trim and reports an error.
 */
static void completeMagCalibration(void)
{
    float zeroF[3];
    int16_t zero[CALIB_AXES];
    int16_t gain[CALIB_AXES];
    magCalib_t mag;
    calibResult_t next = s_result;

    if (!sensorCalSolveForOffset(&s_magSolve, zeroF)) {
        restoreMagResult();
        s_state = CALIB_ERROR;
        s_progress = 0U;
        s_reason = "invalid result";
        return;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        int32_t rawGain;

        if (!isfinite(zeroF[axis])) {
            restoreMagResult();
            s_state = CALIB_ERROR;
            s_progress = 0U;
            s_reason = "invalid result";
            return;
        }
        zero[axis] = satQ15((int64_t)lrintf(zeroF[axis]));
        rawGain = (int32_t)s_magAxisDeviation[axis] - (int32_t)zero[axis];
        if (rawGain < 0) {
            rawGain = -rawGain;
        }
        if (rawGain > INT16_MAX) {
            rawGain = INT16_MAX;
        }
        if (rawGain <= 0) {
            restoreMagResult();
            s_state = CALIB_ERROR;
            s_progress = 0U;
            s_reason = "invalid result";
            return;
        }
        gain[axis] = (int16_t)rawGain;
    }

    memset(&mag, 0, sizeof(mag));
    memcpy(mag.zero, zero, sizeof(mag.zero));
    memcpy(mag.gain, gain, sizeof(mag.gain));
    mag.valid = !magCalibIsNeutral(&mag);

    if (!magCalibStoreParams(&mag)) {
        restoreMagResult();
        s_state = CALIB_ERROR;
        s_progress = 0U;
        s_reason = "parameter store failed";
        return;
    }

    persistCalibration();

    memcpy(next.magZero, mag.zero, sizeof(next.magZero));
    memcpy(next.magGain, mag.gain, sizeof(next.magGain));
    if (mag.valid) {
        next.validMask |= CALIB_VALID_MAG;
    } else {
        next.validMask &= (uint8_t)~CALIB_VALID_MAG;
    }

    s_result = next;
    syncCalibrationStates();
    s_state = CALIB_DONE;
    s_progress = 100U;
    s_reason = "done";
}

/*
 * iNav compass.c:411-436.  Every sample inside the window updates
 * magAxisDeviation; the offset solve only takes samples where
 * avgMag > 0.01 and diffMag / avgMag > 0.14^2, which is the ~8 degree
 * rotation gate (tan(8 deg) = 0.14).
 */
static void feedMagSample(const magRawSample_t *mag)
{
    int16_t current[CALIB_AXES];
    float diffMag = 0.0f;
    float avgMag = 0.0f;

    if (s_state != CALIB_MAG) {
        return;
    }
    if (s_haveMag && mag->timestampMs == s_lastMagMs) {
        return;
    }

    s_lastMagMs = mag->timestampMs;
    s_haveMag = true;

    if ((uint32_t)(platformMillis() - s_startMs) >= CALIB_MAG_TIME_MS) {
        return;
    }

    current[0] = mag->mx;
    current[1] = mag->my;
    current[2] = mag->mz;

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        float d = (float)current[axis] - (float)s_magPrev[axis];
        float a = (float)current[axis] + (float)s_magPrev[axis];
        int32_t magnitude = current[axis];
        int32_t deviation = s_magAxisDeviation[axis];

        diffMag += d * d;
        avgMag += (a * a) / 4.0f;

        if (magnitude < 0) {
            magnitude = -magnitude;
        }
        if (deviation < 0) {
            deviation = -deviation;
        }
        if (magnitude > deviation) {
            s_magAxisDeviation[axis] = current[axis];
        }
    }

    if (avgMag > 0.01f && (diffMag / avgMag) > (0.14f * 0.14f)) {
        float sample[CALIB_AXES] = {
            (float)current[0], (float)current[1], (float)current[2],
        };

        sensorCalPushOffset(&s_magSolve, sample);
        memcpy(s_magPrev, current, sizeof(s_magPrev));
        if (s_magAccepted < UINT16_MAX) {
            ++s_magAccepted;
        }
    }
}

bool calibLoadParams(calibResult_t *out)
{
    calibResult_t tmp;
    bool allRead = true;
    bool gyroValid = true;
    bool accelValid = true;
    int32_t v = 0;

    if (out == NULL) {
        return false;
    }

    identityResult(&tmp);

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        if (!paramGet(k_gyroNames[axis], &v)) {
            allRead = false;
            continue;
        }
        if (v < -CALIB_GYRO_BIAS_LIMIT_Q15 ||
            v > CALIB_GYRO_BIAS_LIMIT_Q15) {
            gyroValid = false;
            continue;
        }
        tmp.gyroBias[axis] = (q15_t)v;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        if (!paramGet(k_accelOffsetNames[axis], &v)) {
            allRead = false;
            continue;
        }
        if (v < -CALIB_ACCEL_OFFSET_LIMIT_Q15 ||
            v > CALIB_ACCEL_OFFSET_LIMIT_Q15) {
            accelValid = false;
            continue;
        }
        tmp.accelOffset[axis] = (q15_t)v;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        if (!paramGet(k_accelScaleNames[axis], &v)) {
            allRead = false;
            continue;
        }
        if (v < 1 || v > CALIB_ACCEL_SCALE_UNITY) {
            accelValid = false;
            continue;
        }
        tmp.accelScale[axis] = (q15_t)v;
    }

    if (allRead && gyroValid) {
        tmp.validMask |= CALIB_VALID_GYRO;
    }
    if (allRead && accelValid && !accelCalibrationIsNeutral(&tmp)) {
        tmp.validMask |= CALIB_VALID_ACCEL;
    }
    if ((!gyroValid || !accelValid) && allRead) {
        ++s_rejectCount;
    }

    *out = tmp;
    return allRead && gyroValid && accelValid;
}

bool calibStoreParams(const calibResult_t *r)
{
    bool ok = true;

    if (r == NULL) {
        return false;
    }

    if ((r->validMask & CALIB_VALID_GYRO) != 0u) {
        for (int axis = 0; axis < CALIB_AXES; ++axis) {
            int32_t v = r->gyroBias[axis];
            if (v > CALIB_GYRO_BIAS_LIMIT_Q15) {
                v = CALIB_GYRO_BIAS_LIMIT_Q15;
            }
            if (v < -CALIB_GYRO_BIAS_LIMIT_Q15) {
                v = -CALIB_GYRO_BIAS_LIMIT_Q15;
            }
            ok = paramSet(k_gyroNames[axis], v, NULL) && ok;
        }
    }

    if ((r->validMask & CALIB_VALID_ACCEL) != 0u) {
        for (int axis = 0; axis < CALIB_AXES; ++axis) {
            int32_t v = r->accelOffset[axis];
            if (v > CALIB_ACCEL_OFFSET_LIMIT_Q15) {
                v = CALIB_ACCEL_OFFSET_LIMIT_Q15;
            }
            if (v < -CALIB_ACCEL_OFFSET_LIMIT_Q15) {
                v = -CALIB_ACCEL_OFFSET_LIMIT_Q15;
            }
            ok = paramSet(k_accelOffsetNames[axis], v, NULL) && ok;

            v = r->accelScale[axis];
            if (v < 0) {
                v = 0;
            }
            if (v > CALIB_ACCEL_SCALE_UNITY) {
                v = CALIB_ACCEL_SCALE_UNITY;
            }
            ok = paramSet(k_accelScaleNames[axis], v, NULL) && ok;
        }
    }

    return ok;
}

bool calibSetAccelCalibration(const calibAccelCalibration_t *in)
{
    calibResult_t next;

    if (in == NULL) {
        return false;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        if (in->offset[axis] < -CALIB_ACCEL_OFFSET_LIMIT_Q15 ||
            in->offset[axis] > CALIB_ACCEL_OFFSET_LIMIT_Q15) {
            return false;
        }
        if (in->scale[axis] < 1) {
            return false;
        }
    }

    next = s_result;
    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        next.accelOffset[axis] = in->offset[axis];
        next.accelScale[axis] = in->scale[axis];
    }
    next.validMask |= CALIB_VALID_ACCEL;

    if (!calibStoreParams(&next)) {
        return false;
    }

    if (accelCalibrationIsNeutral(&next)) {
        next.validMask &= (uint8_t)~CALIB_VALID_ACCEL;
    }

    s_result = next;
    syncCalibrationStates();
    return true;
}

bool calibSetMagCalibration(const calibMagCalibration_t *in)
{
    calibResult_t next;
    magCalib_t mag;

    if (in == NULL) {
        return false;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        if (in->gain[axis] < 1) {
            return false;
        }
    }

    memset(&mag, 0, sizeof(mag));
    next = s_result;
    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        next.magZero[axis] = in->zero[axis];
        next.magGain[axis] = in->gain[axis];
        mag.zero[axis] = in->zero[axis];
        mag.gain[axis] = in->gain[axis];
    }
    mag.valid = !magCalibIsNeutral(&mag);

    if (!magCalibStoreParams(&mag)) {
        return false;
    }

    if (!mag.valid) {
        next.validMask &= (uint8_t)~CALIB_VALID_MAG;
    } else {
        next.validMask |= CALIB_VALID_MAG;
    }

    s_result = next;
    syncCalibrationStates();
    return true;
}

bool calibInit(void)
{
    identityResult(&s_result);
    s_state = CALIB_IDLE;
    s_progress = 0;
    s_startMs = 0;
    s_rejectCount = 0;
    s_reason = "idle";
    s_bootGyro = false;
    s_gyroCalibrationComplete = false;
    s_bootGyroSkippedForHil = false;
    s_accelCalibrationComplete = false;
    DISABLE_STATE(SMALL_ANGLE);
    DISABLE_STATE(ACCELEROMETER_CALIBRATED);
    DISABLE_STATE(COMPASS_CALIBRATED);
    s_haveImu = false;
    memset(&s_lastImu, 0, sizeof(s_lastImu));
    s_haveMag = false;
    s_lastMagMs = 0U;
    resetRun();
    resetAccelRun();
    resetGyroWindow();
    resetMagSolve();
    (void)magCalibInit();
    {
        bool paramsOk = calibLoadParams(&s_result);
        magCalib_t mag;

        /* calibLoadParams() starts from identityResult(), so load the mag
         * extension after it, not before. */
        if (magCalibLoadParams(&mag) && mag.valid) {
            memcpy(s_result.magZero, mag.zero, sizeof(s_result.magZero));
            memcpy(s_result.magGain, mag.gain, sizeof(s_result.magGain));
            s_result.validMask |= CALIB_VALID_MAG;
        }
        syncCalibrationStates();
        {
            int32_t initGyroCal = 1;

            (void)paramGet("init_gyro_cal", &initGyroCal);
            s_gyroCalibrationComplete = initGyroCal == 0;
        }
        return paramsOk;
    }
}

/*
 * iNav accStartCalibration() (acceleration.c:358-395).  There is no motion
 * gate: face detection is the only start condition.  A fully calibrated
 * accelerometer ignores a non-top-up start, and a +Z start is a top-up that
 * discards every face and restarts the 500 ms window.
 */
static bool startAccelCalibration(void)
{
    int position;

    if (s_state == CALIB_GYRO || s_state == CALIB_MAG) {
        s_reason = "busy";
        return false;
    }
    if (!s_haveImu) {
        s_reason = "no imu sample";
        return false;
    }

    position = getPrimaryAxisIndex(&s_lastImu);
    if (position < 0) {
        s_reason = "face undetectable";
        return false;
    }
    if ((s_result.validMask & CALIB_VALID_ACCEL) != 0u && position != 0) {
        s_reason = "already calibrated";
        return false;
    }
    if (position == 0) {
        /* iNav DISABLE_STATE(ACCELEROMETER_CALIBRATED) (acceleration.c:385)
         * without touching the stored trim; the flag is re-derived only after
         * a successful solve. */
        s_result.validMask &= (uint8_t)~CALIB_VALID_ACCEL;
        syncCalibrationStates();
        resetAccelRun();
    }

    s_state = CALIB_ACCEL;
    s_startMs = platformMillis();
    s_reason = "running";
    accWindowStart();
    return true;
}

/*
 * iNav compass.c:383-409.  A command does not need a sample in hand: it only
 * clears the stored zero/gain, resets the gate and solve state and opens the
 * window.  A repeated command while the run is active re-arms that window
 * instead of reporting busy.
 */
static bool startMagCalibration(void)
{
    if (s_state == CALIB_GYRO || s_state == CALIB_ACCEL) {
        s_reason = "busy";
        return false;
    }

    resetRun();
    resetMagSolve();
    resetMagResult();
    s_state = CALIB_MAG;
    s_startMs = platformMillis();
    s_reason = "running";
    return true;
}

bool calibStartBootGyro(void)
{
    if (activeState()) {
        s_reason = "busy";
        return false;
    }

    resetRun();
    s_bootGyro = true;
    s_gyroCalibrationComplete = false;
    s_state = CALIB_GYRO;
    s_startMs = platformMillis();
    s_bootGyroStartMs = s_startMs;
    s_reason = "running";
    return true;
}

bool calibStart(calibState_t kind)
{
    if (kind == CALIB_ACCEL) {
        return startAccelCalibration();
    }
    if (kind == CALIB_MAG) {
        return startMagCalibration();
    }
    if (activeState()) {
        s_reason = "busy";
        return false;
    }
    if (kind != CALIB_GYRO) {
        s_reason = "invalid calibration";
        return false;
    }
    s_bootGyro = false;
    s_gyroCalibrationComplete = false;
    if (!s_haveImu) {
        s_reason = "no imu sample";
        return false;
    }
    if (!imuStationary(&s_lastImu)) {
        s_reason = "motion detected";
        return false;
    }

    resetRun();
    s_state = kind;
    s_startMs = platformMillis();
    s_reason = "running";
    return true;
}

void calibAbort(void)
{
    if (!activeState()) {
        s_reason = "not running";
        return;
    }
    if (s_state == CALIB_MAG) {
        resetMagSolve();
        restoreMagResult();
    }
    if (s_state == CALIB_ACCEL) {
        resetAccelRun();
    }
    resetRun();
    s_state = CALIB_IDLE;
    s_reason = "aborted";
}

void calibHilSetActive(bool active)
{
    if (!active) {
        if (!s_bootGyroSkippedForHil) {
            return;
        }
        s_bootGyroSkippedForHil = false;
        s_gyroCalibrationComplete = false;
        s_state = CALIB_IDLE;
        s_reason = "hil disconnected";
        (void)calibStartBootGyro();
        return;
    }

    bool abortedRun = s_state == CALIB_ACCEL || s_state == CALIB_MAG;

    if (abortedRun) {
        calibAbort();
        s_reason = "hil";
    }

    if (!s_gyroCalibrationComplete) {
        /* A HIL sample is a calibrated body rate, so the boot bias estimator
         * must not consume it (iNav gyro.c:579-586 bypasses the hardware gyro
         * update under HITL).  Leave the stored result untouched. */
        s_bootGyroSkippedForHil = true;
        resetRun();
        resetGyroWindow();
        s_bootGyro = false;
        /* calibAbort() already chose CALIB_IDLE as the terminal state. */
        if (!abortedRun) {
            s_state = CALIB_DONE;
        }
        s_gyroCalibrationComplete = true;
        s_progress = 0U;
        s_reason = "hil";
    }
}

void calibProcess(const imuSample_t *imu, const magRawSample_t *mag)
{
    if (mag != NULL) {
        feedMagSample(mag);
    }

    if (imu != NULL) {
        s_lastImu = *imu;
        s_haveImu = true;
        pushGyroWindow(imu);
    }

    if (!activeState()) {
        return;
    }

    if (s_state == CALIB_MAG) {
        uint32_t elapsed = (uint32_t)(platformMillis() - s_startMs);

        if (elapsed >= CALIB_MAG_TIME_MS) {
            completeMagCalibration();
        } else {
            s_progress = (uint8_t)((elapsed * 100U) / CALIB_MAG_TIME_MS);
        }
        return;
    }

    /* iNav has no accelerometer run timeout: the face windows are bounded by
     * CALIBRATING_ACC_TIME_MS.  Only GYRO keeps CALIB_TIMEOUT_MS. */
    if (s_state == CALIB_GYRO &&
        (uint32_t)(platformMillis() - s_startMs) > CALIB_TIMEOUT_MS) {
        s_state = CALIB_ERROR;
        s_progress = 0;
        s_reason = "timeout";
        return;
    }

    if (s_state == CALIB_GYRO) {
        if (imu != NULL) {
            processGyro(imu);
        }
    } else if (s_state == CALIB_ACCEL) {
        if (imu != NULL) {
            processAccel(imu);
        }
    } else if (s_state == CALIB_MAG) {
        completeMagCalibration();
    }
}

calibState_t calibGetState(void)
{
    return s_state;
}

uint8_t calibAccelFaceMask(void)
{
    uint8_t mask = 0;

    if ((s_result.validMask & CALIB_VALID_ACCEL) != 0u) {
        /* iNav accGetCalibrationAxisFlags() returns 0x3F when the calibrated
         * state is set (acceleration.c:324-328). */
        return (uint8_t)((1u << CALIB_ACCEL_FACES) - 1u);
    }
    for (uint8_t face = 0; face < CALIB_ACCEL_FACES; ++face) {
        if (s_faceDone[face]) {
            mask |= k_faceWireBit[face];
        }
    }
    return mask;
}

uint8_t calibGetProgress(void)
{
    return s_progress;
}

bool calibGyroCalibrationComplete(void)
{
    return s_gyroCalibrationComplete;
}

bool calibAccelCalibrationComplete(void)
{
    return s_accelCalibrationComplete;
}

bool calibMagCalibrationComplete(void)
{
    return (s_result.validMask & CALIB_VALID_MAG) != 0U;
}

bool calibIsAnyCalibrating(void)
{
    return activeState();
}

uint16_t calibMagSampleCount(void)
{
    return s_magAccepted;
}

const calibResult_t *calibGetResult(void)
{
    return &s_result;
}

void calibApplyImu(const calibResult_t *r, imuSample_t *inout)
{
    if (r == NULL || inout == NULL) {
        return;
    }

    inout->gx = satQ15((int32_t)inout->gx - r->gyroBias[0]);
    inout->gy = satQ15((int32_t)inout->gy - r->gyroBias[1]);
    inout->gz = satQ15((int32_t)inout->gz - r->gyroBias[2]);

    if (r->accelScale[0] > 0) {
        int64_t v = (int64_t)((int32_t)inout->ax - r->accelOffset[0]) *
                    r->accelScale[0];
        inout->ax = satQ15((v + 0x4000) >> 15);
    }
    if (r->accelScale[1] > 0) {
        int64_t v = (int64_t)((int32_t)inout->ay - r->accelOffset[1]) *
                    r->accelScale[1];
        inout->ay = satQ15((v + 0x4000) >> 15);
    }
    if (r->accelScale[2] > 0) {
        int64_t v = (int64_t)((int32_t)inout->az - r->accelOffset[2]) *
                    r->accelScale[2];
        inout->az = satQ15((v + 0x4000) >> 15);
    }
}

bool calibFillAttitude(const calibResult_t *r, q16_t gyroBias[3],
                       q16_t accelOffset[3], q15_t accelScale[3])
{
    if (r == NULL || gyroBias == NULL || accelOffset == NULL ||
        accelScale == NULL) {
        return false;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        gyroBias[axis] = (q16_t)((int32_t)r->gyroBias[axis] * 4000);
        accelOffset[axis] = (q16_t)((int32_t)r->accelOffset[axis] * 32);
        accelScale[axis] = r->accelScale[axis] > 0
                               ? r->accelScale[axis]
                               : CALIB_ACCEL_SCALE_UNITY;
    }
    return true;
}

uint32_t calibRejectCount(void)
{
    return s_rejectCount;
}

const char *calibLastReason(void)
{
    return s_reason;
}
