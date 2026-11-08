/*
 * C3 - accelerometer and gyroscope calibration implementation.
 *
 * The calibration consumes raw IMU samples and never touches the sensor bus.
 * Six-face accel accepts a sample only when it matches the expected face, so
 * a wrong pose simply stalls progress instead of corrupting a mean.  A run is
 * committed to the result and to C1 only after every axis validates.
 */
#include "calibration.h"

#include <stddef.h>
#include <string.h>

#include "config/param.h"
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
#define ACCEL_FACE_MIN_Q15 1843
#define ACCEL_FACE_MAX_Q15 2253
#define ACCEL_OFF_AXIS_Q15 1024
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

#define ACCEL_SCALE_NUM 134217728LL

static const uint8_t k_faceAxis[CALIB_ACCEL_FACES] = { 2u, 2u, 1u, 1u, 0u, 0u };
static const int8_t k_faceSign[CALIB_ACCEL_FACES] = { 1, -1, 1, -1, 1, -1 };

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
static uint16_t s_magSamples;

static int64_t s_gyroSum[CALIB_AXES];
static uint16_t s_gyroCount;

static int16_t s_gyroWindow[GYRO_STILL_WINDOW][CALIB_AXES];
static uint8_t s_gyroWindowCount;
static uint8_t s_gyroWindowNext;

static int64_t s_faceSum[CALIB_ACCEL_FACES][CALIB_AXES];
static uint16_t s_faceCount[CALIB_ACCEL_FACES];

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
        r->magMatrix[axis * CALIB_AXES + axis] =
            CALIB_ACCEL_SCALE_UNITY;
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
 * Map this module's face order (+Z, -Z, +Y, -Y, +X, -X) to the axis-flag bits
 * of iNav accGetCalibrationAxisFlags() (acceleration.c:324-339).  iNav
 * position order is +Z, -Z, +X, -X, +Y, -Y and bitMap[] maps position to wire
 * bit {0, 1, 3, 5, 2, 4}, so the resulting face-to-bit table is
 * {0x01, 0x02, 0x04, 0x10, 0x08, 0x20}.
 */
static const uint8_t k_faceWireBit[CALIB_ACCEL_FACES] = {
    0x01u, 0x02u, 0x04u, 0x10u, 0x08u, 0x20u,
};

static bool activeState(void)
{
    return s_state == CALIB_GYRO || s_state == CALIB_ACCEL ||
           s_state == CALIB_MAG;
}

static void resetRun(void)
{
    memset(s_gyroSum, 0, sizeof(s_gyroSum));
    s_gyroCount = 0;
    memset(s_faceSum, 0, sizeof(s_faceSum));
    memset(s_faceCount, 0, sizeof(s_faceCount));
    s_progress = 0;
    s_magSamples = 0;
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
    int64_t lo = (int64_t)ACCEL_FACE_MIN_Q15 * ACCEL_FACE_MIN_Q15;
    int64_t hi = (int64_t)ACCEL_FACE_MAX_Q15 * ACCEL_FACE_MAX_Q15;

    if (!gyroStill(s)) {
        return false;
    }
    return sq >= lo && sq <= hi;
}

static bool faceMatches(uint8_t face, const imuSample_t *s)
{
    int16_t v[CALIB_AXES] = { s->ax, s->ay, s->az };
    uint8_t axis = k_faceAxis[face];
    int8_t sign = k_faceSign[face];
    int16_t dominant = (int16_t)(sign * v[axis]);

    if (!imuStationary(s)) {
        return false;
    }
    if (dominant < ACCEL_FACE_MIN_Q15 || dominant > ACCEL_FACE_MAX_Q15) {
        return false;
    }
    for (int other = 0; other < CALIB_AXES; ++other) {
        if (other == (int)axis) {
            continue;
        }
        if (abs64(v[other]) > ACCEL_OFF_AXIS_Q15) {
            return false;
        }
        if (abs64(v[other]) > abs64(dominant)) {
            return false;
        }
    }
    return true;
}

static void processGyro(const imuSample_t *s)
{
    int16_t raw[CALIB_AXES] = { s->gx, s->gy, s->gz };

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

    calibResult_t next = s_result;

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        int64_t mean = divRound(s_gyroSum[axis], s_gyroCount);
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
        s_reason = "parameter store failed";
        return;
    }

    persistCalibration();

    s_result = next;
    s_state = CALIB_DONE;
    s_progress = 100U;
    s_reason = "done";
}

static int faceIndexFor(uint8_t axis, int8_t sign)
{
    for (int face = 0; face < (int)CALIB_ACCEL_FACES; ++face) {
        if (k_faceAxis[face] == axis && k_faceSign[face] == sign) {
            return face;
        }
    }
    return -1;
}

static bool solveAccel(calibResult_t *next)
{
    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        int posFace = faceIndexFor((uint8_t)axis, 1);
        int negFace = faceIndexFor((uint8_t)axis, -1);
        int64_t pos;
        int64_t neg;
        int64_t offset;
        int64_t den;
        int64_t scale;

        if (posFace < 0 || negFace < 0 ||
            s_faceCount[posFace] != CALIB_ACCEL_SAMPLES_PER_FACE ||
            s_faceCount[negFace] != CALIB_ACCEL_SAMPLES_PER_FACE) {
            return false;
        }

        pos = divRound(s_faceSum[posFace][axis], s_faceCount[posFace]);
        neg = divRound(s_faceSum[negFace][axis], s_faceCount[negFace]);
        offset = divRound(pos + neg, 2);
        den = pos - neg;

        if (den <= 0 || abs64(offset) > CALIB_ACCEL_OFFSET_LIMIT_Q15) {
            return false;
        }

        scale = (ACCEL_SCALE_NUM + den / 2) / den;
        if (scale < 1) {
            return false;
        }
        /* A nominal 2048-LSB/g sensor gives exactly 32768 here; Q15 cannot
         * represent that value, so clamp the unity case instead of rejecting
         * an otherwise valid one-g face pair. */
        if (scale > CALIB_ACCEL_SCALE_UNITY) {
            scale = CALIB_ACCEL_SCALE_UNITY;
        }

        next->accelOffset[axis] = satQ15(offset);
        next->accelScale[axis] = (q15_t)scale;
    }

    return true;
}

static void persistCalibration(void)
{
    if (storageSaveForce != NULL) {
        (void)storageSaveForce();
    }
}

static uint16_t accelAcceptedCount(void)
{
    uint16_t accepted = 0;

    for (uint8_t face = 0; face < CALIB_ACCEL_FACES; ++face) {
        accepted += s_faceCount[face] < CALIB_ACCEL_SAMPLES_PER_FACE
                        ? s_faceCount[face]
                        : CALIB_ACCEL_SAMPLES_PER_FACE;
    }
    return accepted;
}

static void processAccel(const imuSample_t *s)
{
    int16_t raw[CALIB_AXES] = { s->ax, s->ay, s->az };
    int face = -1;

    for (uint8_t candidate = 0; candidate < CALIB_ACCEL_FACES; ++candidate) {
        if (s_faceCount[candidate] < CALIB_ACCEL_SAMPLES_PER_FACE &&
            faceMatches(candidate, s)) {
            face = (int)candidate;
            break;
        }
    }
    if (face < 0) {
        return;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        s_faceSum[face][axis] += raw[axis];
    }
    ++s_faceCount[face];

    s_progress = (uint8_t)(((uint32_t)accelAcceptedCount() * 100U) /
                           (CALIB_ACCEL_FACES * CALIB_ACCEL_SAMPLES_PER_FACE));

    if (s_faceCount[face] < CALIB_ACCEL_SAMPLES_PER_FACE) {
        return;
    }

    for (uint8_t candidate = 0; candidate < CALIB_ACCEL_FACES; ++candidate) {
        if (s_faceCount[candidate] < CALIB_ACCEL_SAMPLES_PER_FACE) {
            return;
        }
    }

    calibResult_t next = s_result;

    if (!solveAccel(&next)) {
        s_state = CALIB_ERROR;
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
    s_state = CALIB_DONE;
    s_progress = 100U;
    s_reason = "done";
}

static void completeMagCalibration(void)
{
    magCalib_t magCalib;
    calibResult_t next = s_result;

    if (!magCalibFinish(&magCalib)) {
        /* Not enough coverage yet; keep collecting until CALIB_TIMEOUT_MS. */
        return;
    }

    for (int axis = 0; axis < CALIB_AXES; ++axis) {
        next.magOffset[axis] = magCalib.offset[axis];
    }
    for (int i = 0; i < CALIB_AXES * CALIB_AXES; ++i) {
        next.magMatrix[i] = magCalib.matrix[i];
    }
    next.validMask |= CALIB_VALID_MAG;

    if (!magCalibStoreParams(&magCalib)) {
        s_state = CALIB_ERROR;
        s_reason = "parameter store failed";
        return;
    }

    persistCalibration();

    s_result = next;
    s_state = CALIB_DONE;
    s_progress = 100U;
    s_reason = "done";
}

/* Feed one distinct raw chip-frame magnetometer sample to C4's sphere fit.
 * C3 owns the state machine; mag_cal.c owns the fit and its own sample
 * buffer, so there is no second calibration state here. */
static void feedMagSample(const magSample_t *mag)
{
    if (s_haveMag && mag->timestampMs == s_lastMagMs) {
        return;
    }

    s_lastMagMs = mag->timestampMs;
    s_haveMag = true;

    if (s_state != CALIB_MAG) {
        return;
    }

    magCalibSample(mag);
    if (s_magSamples < MAG_CAL_SAMPLES) {
        ++s_magSamples;
    }
    s_progress = (uint8_t)(((uint32_t)s_magSamples * 100U) /
                           MAG_CAL_SAMPLES);

    if (s_magSamples >= MAG_CAL_SAMPLES) {
        completeMagCalibration();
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
    s_haveImu = false;
    memset(&s_lastImu, 0, sizeof(s_lastImu));
    s_haveMag = false;
    s_lastMagMs = 0U;
    resetRun();
    resetGyroWindow();
    (void)magCalibInit();
    {
        bool paramsOk = calibLoadParams(&s_result);
        magCalib_t mag;

        /* calibLoadParams() starts from identityResult(), so load the mag
         * extension after it, not before. */
        if (magCalibLoadParams(&mag) && mag.valid) {
            s_result.magOffset[0] = mag.offset[0];
            s_result.magOffset[1] = mag.offset[1];
            s_result.magOffset[2] = mag.offset[2];
            memcpy(s_result.magMatrix, mag.matrix,
                   sizeof(s_result.magMatrix));
            s_result.validMask |= CALIB_VALID_MAG;
        }
        return paramsOk;
    }
}

bool calibStart(calibState_t kind)
{
    if (activeState()) {
        s_reason = "busy";
        return false;
    }
    if (kind == CALIB_MAG) {
        if (!s_haveMag) {
            s_reason = "no mag sample";
            return false;
        }
        resetRun();
        magCalibStart();
        s_state = CALIB_MAG;
        s_startMs = platformMillis();
        s_reason = "running";
        return true;
    }
    if (kind != CALIB_GYRO && kind != CALIB_ACCEL) {
        s_reason = "invalid calibration";
        return false;
    }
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
        magCalibAbort();
    }
    resetRun();
    s_state = CALIB_IDLE;
    s_reason = "aborted";
}

void calibProcess(const imuSample_t *imu, const magSample_t *mag)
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

    if ((uint32_t)(platformMillis() - s_startMs) > CALIB_TIMEOUT_MS) {
        if (s_state == CALIB_MAG) {
            magCalibAbort();
        }
        s_state = CALIB_ERROR;
        s_progress = 0;
        s_reason = "timeout";
        return;
    }

    if (s_state == CALIB_GYRO) {
        processGyro(imu);
    } else if (s_state == CALIB_ACCEL) {
        processAccel(imu);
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

    if (s_state == CALIB_ACCEL) {
        for (uint8_t face = 0; face < CALIB_ACCEL_FACES; ++face) {
            if (s_faceCount[face] >= CALIB_ACCEL_SAMPLES_PER_FACE) {
                mask |= k_faceWireBit[face];
            }
        }
        return mask;
    }
    if ((s_result.validMask & CALIB_VALID_ACCEL) != 0u) {
        return (uint8_t)((1u << CALIB_ACCEL_FACES) - 1u);
    }
    return 0u;
}

uint8_t calibGetProgress(void)
{
    return s_progress;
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
