/*
 * C3 - accelerometer and gyroscope calibration host tests.
 *
 * Contract: docs/fc/components/c3-calibration.md section 7.
 * Synthetic samples use the driver scale: 1 g is 2048 LSB and 1 dps is about
 * 16.4 LSB, which the normalised q15 result treats as 1:1.
 */
#include "unity.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "calibration.h"
#include "fake_storage.h"
#include "mag_cal.h"
#include "msp_fc.h"
#include "param.h"
#include "storage.h"

#define ACCEL_ONE_G 2048
#define TRUE_OFFSET 100
#define TRUE_SCALE_NUM 98
#define TRUE_SCALE_DEN 100

#define GYRO_BIAS_3_5_DPS 57
#define GYRO_NOISE_1_DPS  16
#define GYRO_ROTATION_8_DPS 131

static uint32_t s_nowMs;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

void setUp(void)
{
    fakeStorageReset();
    s_nowMs = 1000U;
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(calibInit());
}

void tearDown(void)
{
}

static imuSample_t levelSample(void)
{
    imuSample_t s = { 0 };

    s.az = ACCEL_ONE_G;
    s.timestampMs = s_nowMs;
    return s;
}

/* A real six-face run never holds the board perfectly perpendicular: iNav
 * tolerates up to 33 deg of tilt (acceleration.c:341-345), which leaves a
 * non-zero cross-axis component.  Model about 2.8 deg so the exact Gauss LR
 * scale solve has a non-zero pivot and the dominant component keeps the 1 g
 * magnitude: 2043^2 + 2 * 100^2 ~= 2048^2. */
#define FACE_TILT_LSB 100
#define FACE_DOMINANT_LSB 2043

static int16_t faceRawValue(uint8_t face, int axis)
{
    /* iNav position order: +Z, -Z, +X, -X, +Y, -Y (acceleration.c:339-356). */
    static const uint8_t axisOfFace[6] = { 2u, 2u, 0u, 0u, 1u, 1u };
    static const int8_t signOfFace[6] = { 1, -1, 1, -1, 1, -1 };
    int32_t physical;
    int32_t raw;

    physical = (int)axis == (int)axisOfFace[face]
                   ? (int32_t)signOfFace[face] * FACE_DOMINANT_LSB
                   : FACE_TILT_LSB;
    raw = physical * TRUE_SCALE_DEN / TRUE_SCALE_NUM + TRUE_OFFSET;
    return (int16_t)raw;
}

static imuSample_t faceSample(uint8_t face)
{
    imuSample_t s = { 0 };

    s.ax = faceRawValue(face, 0);
    s.ay = faceRawValue(face, 1);
    s.az = faceRawValue(face, 2);
    s.timestampMs = s_nowMs;
    return s;
}

static void calibrateGyro(int16_t bias)
{
    imuSample_t s = levelSample();

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_GYRO));

    for (uint16_t i = 0; i < CALIB_GYRO_SAMPLES; ++i) {
        s = levelSample();
        s.gx = bias;
        s.gy = (int16_t)-15;
        s.gz = (int16_t)8;
        calibProcess(&s, NULL);
    }

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
}

#define ACCEL_WINDOW_STEP_MS 10U
#define ACCEL_WINDOW_TEST_MS 550U

/* iNav starts a new 500 ms window per face whenever the Configurator re-sends
 * MSP_ACC_CALIBRATION (acceleration.c:392).  The state machine adds only
 * samples whose own primary axis still needs data, and the window completes on
 * the first sample after > 500 ms. */
static void collectFace(uint8_t face)
{
    imuSample_t s = faceSample(face);
    uint32_t start;

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));

    start = s_nowMs;
    while ((s_nowMs - start) <= ACCEL_WINDOW_TEST_MS) {
        s_nowMs += ACCEL_WINDOW_STEP_MS;
        s = faceSample(face);
        calibProcess(&s, NULL);
    }
}

static void calibrateAccel(void)
{
    imuSample_t s = levelSample();

    calibProcess(&s, NULL);
    for (uint8_t face = 0; face < CALIB_ACCEL_FACES; ++face) {
        collectFace(face);
    }

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
}

static void calibrateAccelOrder(const uint8_t *order)
{
    imuSample_t s = levelSample();

    calibProcess(&s, NULL);
    for (uint8_t i = 0; i < CALIB_ACCEL_FACES; ++i) {
        collectFace(order[i]);
    }

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
}

static void magSampleOnSphere(uint16_t index, uint16_t count, magRawSample_t *s)
{
    const int32_t cx = 4000;
    const int32_t cy = -3500;
    const int32_t cz = 2500;
    const double radius = 8000.0;
    double t = ((double)index + 0.5) / (double)count;
    double z = 1.0 - 2.0 * t;
    double ring = sqrt(1.0 - z * z);
    double phi = 2.399963229728653 * (double)index;

    s->mx = (int16_t)lround((double)cx + radius * ring * cos(phi));
    s->my = (int16_t)lround((double)cy + radius * ring * sin(phi));
    s->mz = (int16_t)lround((double)cz + radius * z);
    s->timestampMs = (uint32_t)index + 1U;
}

static void test_progress_reaches_fifty_percent(void)
{
    imuSample_t s = levelSample();

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_GYRO));
    TEST_ASSERT_EQUAL_UINT8(0, calibGetProgress());

    for (uint16_t i = 0; i < CALIB_GYRO_SAMPLES / 2; ++i) {
        s = levelSample();
        s.gx = 10;
        calibProcess(&s, NULL);
    }

    TEST_ASSERT_EQUAL(CALIB_GYRO, calibGetState());
    TEST_ASSERT_EQUAL_UINT8(50, calibGetProgress());
}

static void test_gyro_bias_from_stationary_samples(void)
{
    const calibResult_t *r;

    calibrateGyro(20);
    r = calibGetResult();

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_EQUAL_UINT8(100, calibGetProgress());
    TEST_ASSERT_EQUAL_INT16(20, r->gyroBias[0]);
    TEST_ASSERT_EQUAL_INT16(-15, r->gyroBias[1]);
    TEST_ASSERT_EQUAL_INT16(8, r->gyroBias[2]);
    TEST_ASSERT_BITS(CALIB_VALID_GYRO, CALIB_VALID_GYRO, r->validMask);
}

static void test_accel_six_face_bias_and_scale(void)
{
    const calibResult_t *r;

    calibrateAccel();
    r = calibGetResult();

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_EQUAL_UINT8(100, calibGetProgress());
    TEST_ASSERT_BITS(CALIB_VALID_ACCEL, CALIB_VALID_ACCEL, r->validMask);

    for (int axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_INT16_WITHIN(2, TRUE_OFFSET, r->accelOffset[axis]);
        /* iNav solves the gain scale from measured / target where target is
         * acc_1G; this project's target is ACCEL_ONE_G_Q15 and its gain unity
         * is 32768.  The synthetic raw value is the integer truncation of
         * 98/100, so the fitted scale is 32125. */
        TEST_ASSERT_INT16_WITHIN(4, 32125, r->accelScale[axis]);
    }
}

static void test_accel_six_face_completes_out_of_order(void)
{
    /* Face 0 (+Z) is a top-up that clears every earlier face, so it has to
     * come first; the remaining five are collected out of order
     * (acceleration.c:372-386). */
    static const uint8_t order[CALIB_ACCEL_FACES] = { 0, 4, 1, 5, 3, 2 };
    const calibResult_t *r;

    calibrateAccelOrder(order);
    r = calibGetResult();

    TEST_ASSERT_EQUAL_UINT8(100, calibGetProgress());
    TEST_ASSERT_BITS(CALIB_VALID_ACCEL, CALIB_VALID_ACCEL, r->validMask);
    for (int axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_INT16_WITHIN(2, TRUE_OFFSET, r->accelOffset[axis]);
        TEST_ASSERT_INT16_WITHIN(4, 32125, r->accelScale[axis]);
    }
}

static void test_accel_face_mask_reports_completed_faces(void)
{
    static const uint8_t order[CALIB_ACCEL_FACES] = { 0, 5, 1, 3, 4, 2 };
    /* iNav accGetCalibrationAxisFlags() wire bits for position order
     * (+Z, -Z, +X, -X, +Y, -Y): bitMap {0, 1, 3, 5, 2, 4}. */
    static const uint8_t wireBit[CALIB_ACCEL_FACES] = {
        0x01u, 0x02u, 0x08u, 0x20u, 0x04u, 0x10u,
    };
    imuSample_t s = levelSample();
    uint8_t expected = 0;

    calibProcess(&s, NULL);
    TEST_ASSERT_EQUAL_UINT8(0, calibAccelFaceMask());

    for (uint8_t i = 0; i < CALIB_ACCEL_FACES; ++i) {
        uint8_t face = order[i];
        uint32_t start;

        s = faceSample(face);
        calibProcess(&s, NULL);
        TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));
        TEST_ASSERT_EQUAL_UINT8(expected, calibAccelFaceMask());

        start = s_nowMs;
        while ((s_nowMs - start) <= ACCEL_WINDOW_TEST_MS) {
            s_nowMs += ACCEL_WINDOW_STEP_MS;
            s = faceSample(face);
            calibProcess(&s, NULL);
        }

        expected |= wireBit[face];
        TEST_ASSERT_EQUAL_UINT8(expected, calibAccelFaceMask());
    }

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_EQUAL_HEX8(0x3F, calibAccelFaceMask());
}

static void test_accel_calibration_requests_forced_save(void)
{
    int32_t value = 0;
    int16_t expectedOffset;

    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());
    calibrateAccel();
    TEST_ASSERT_GREATER_THAN(0, fakeStorageWriteCount());
    expectedOffset = calibGetResult()->accelOffset[0];

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(calibInit());

    TEST_ASSERT_TRUE(paramGet("accel_ofs_x", &value));
    TEST_ASSERT_EQUAL_INT32(expectedOffset, value);
}

#define MAG_RUN_SAMPLES 30U

static magRawSample_t s_magRunSamples[MAG_RUN_SAMPLES];
static uint16_t s_magRunSampleCount;

static void runMagCalibration(void)
{
    magRawSample_t sample;
    uint32_t start;

    TEST_ASSERT_TRUE(calibStart(CALIB_MAG));
    start = s_nowMs;
    s_magRunSampleCount = 0U;
    for (uint16_t i = 0; (s_nowMs - start) < CALIB_MAG_TIME_MS; ++i) {
        s_nowMs += 1000U;
        magSampleOnSphere(i, MAG_RUN_SAMPLES, &sample);
        sample.timestampMs = s_nowMs;
        if (s_magRunSampleCount < MAG_RUN_SAMPLES) {
            s_magRunSamples[s_magRunSampleCount++] = sample;
        }
        calibProcess(NULL, &sample);
    }
    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
}

/* Mirrors feedMagSample(): the signed sample with the largest absolute value. */
static int16_t expectedMagDeviation(uint8_t axis)
{
    int16_t deviation = 0;

    for (uint16_t i = 0; i < s_magRunSampleCount; ++i) {
        int16_t value = axis == 0 ? s_magRunSamples[i].mx
                          : axis == 1 ? s_magRunSamples[i].my
                                      : s_magRunSamples[i].mz;
        int32_t magnitude = value < 0 ? -value : value;
        int32_t current = deviation < 0 ? -deviation : deviation;

        if (magnitude > current) {
            deviation = value;
        }
    }
    return deviation;
}

static int32_t expectedMagRawGain(uint8_t axis, int16_t zero)
{
    int32_t deviation = expectedMagDeviation(axis);
    int32_t gain = deviation - (int32_t)zero;

    return gain < 0 ? -gain : gain;
}

static void test_mag_calibration_requests_forced_save(void)
{
    int32_t value = 0;
    int16_t expectedZero[3];
    int16_t expectedGain[3];
    int writes;

    runMagCalibration();

    TEST_ASSERT_BITS(CALIB_VALID_MAG, CALIB_VALID_MAG,
                     calibGetResult()->validMask);
    writes = fakeStorageWriteCount();
    TEST_ASSERT_GREATER_THAN(0, writes);

    for (uint8_t axis = 0; axis < 3; ++axis) {
        int32_t rawGain;

        expectedZero[axis] = calibGetResult()->magZero[axis];
        expectedGain[axis] = calibGetResult()->magGain[axis];
        rawGain = expectedMagRawGain(axis, expectedZero[axis]);
        if (rawGain > INT16_MAX) {
            rawGain = INT16_MAX;
        }
        TEST_ASSERT_EQUAL_INT16(rawGain, expectedGain[axis]);
        TEST_ASSERT_NOT_EQUAL_INT16(MAG_CAL_GAIN_UNITY, expectedGain[axis]);
    }

    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(expectedZero[0], value);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(expectedGain[0], value);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(calibInit());

    TEST_ASSERT_BITS(CALIB_VALID_MAG, CALIB_VALID_MAG,
                     calibGetResult()->validMask);
    for (uint8_t axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_EQUAL_INT16(expectedZero[axis],
                                calibGetResult()->magZero[axis]);
        TEST_ASSERT_EQUAL_INT16(expectedGain[axis],
                                calibGetResult()->magGain[axis]);
    }
}

static void test_mag_gain_uses_raw_deviation_minus_zero(void)
{
    runMagCalibration();

    for (uint8_t axis = 0; axis < 3; ++axis) {
        int16_t zero = calibGetResult()->magZero[axis];
        int16_t gain = calibGetResult()->magGain[axis];
        int32_t rawGain = expectedMagRawGain(axis, zero);

        TEST_ASSERT_GREATER_THAN(0, rawGain);
        if (rawGain > INT16_MAX) {
            rawGain = INT16_MAX;
        }
        TEST_ASSERT_EQUAL_INT16(rawGain, gain);
        TEST_ASSERT_NOT_EQUAL_INT16(MAG_CAL_GAIN_UNITY, gain);
    }
}

static int runMspCalibrationRead(uint8_t *reply, int replySize);

static void test_msp_reports_calibrated_mag_gain(void)
{
    uint8_t reply[27];
    const calibResult_t *result;

    runMagCalibration();
    result = calibGetResult();

    TEST_ASSERT_EQUAL_INT(27, runMspCalibrationRead(reply, (int)sizeof(reply)));
    for (uint8_t axis = 0; axis < 3; ++axis) {
        uint16_t wire = (uint16_t)(reply[21 + axis * 2] |
                                   (reply[22 + axis * 2] << 8));

        TEST_ASSERT_EQUAL_UINT16((uint16_t)result->magGain[axis], wire);
        TEST_ASSERT_NOT_EQUAL_UINT16(MAG_CAL_GAIN_UNITY, wire);
    }
}

static void test_mag_repeated_start_restarts_run(void)
{
    magRawSample_t sample;

    TEST_ASSERT_TRUE(calibStart(CALIB_MAG));
    for (uint16_t i = 0; i < 5; ++i) {
        s_nowMs += 1000U;
        magSampleOnSphere(i, 100U, &sample);
        sample.timestampMs = s_nowMs;
        calibProcess(NULL, &sample);
    }
    TEST_ASSERT_TRUE(calibMagSampleCount() > 0U);

    TEST_ASSERT_TRUE(calibStart(CALIB_MAG));
    TEST_ASSERT_EQUAL(CALIB_MAG, calibGetState());
    TEST_ASSERT_EQUAL_UINT16(0, calibMagSampleCount());
    TEST_ASSERT_EQUAL_UINT8(0, calibGetResult()->validMask & CALIB_VALID_MAG);
    for (int axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_EQUAL_INT16(0, calibGetResult()->magZero[axis]);
        TEST_ASSERT_EQUAL_INT16(MAG_CAL_GAIN_UNITY,
                                calibGetResult()->magGain[axis]);
    }
}

static void test_mag_rotation_gate_rejects_identical_sample(void)
{
    magRawSample_t sample = { 1000, 2000, 3000, 0 };
    magRawSample_t rotated;
    uint16_t accepted;

    TEST_ASSERT_TRUE(calibStart(CALIB_MAG));
    s_nowMs += 1000U;
    sample.timestampMs = s_nowMs;
    calibProcess(NULL, &sample);
    accepted = calibMagSampleCount();
    TEST_ASSERT_EQUAL_UINT16(1, accepted);

    for (uint16_t i = 0; i < 5; ++i) {
        s_nowMs += 1000U;
        sample.timestampMs = s_nowMs;
        calibProcess(NULL, &sample);
    }
    TEST_ASSERT_EQUAL_UINT16(accepted, calibMagSampleCount());

    s_nowMs += 1000U;
    magSampleOnSphere(7U, 100U, &rotated);
    rotated.timestampMs = s_nowMs;
    calibProcess(NULL, &rotated);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(accepted + 1U),
                             calibMagSampleCount());
}

static void test_mag_failed_solve_keeps_previous_result(void)
{
    calibResult_t before;
    magRawSample_t sample = { 100, 200, 300, 0 };
    uint32_t start;
    int writes;

    runMagCalibration();
    before = *calibGetResult();
    writes = fakeStorageWriteCount();

    TEST_ASSERT_TRUE(calibStart(CALIB_MAG));
    start = s_nowMs;
    for (uint16_t i = 0; (s_nowMs - start) < CALIB_MAG_TIME_MS; ++i) {
        s_nowMs += 1000U;
        sample.timestampMs = s_nowMs;
        calibProcess(NULL, &sample);
    }

    TEST_ASSERT_EQUAL(CALIB_ERROR, calibGetState());
    TEST_ASSERT_EQUAL_INT(writes, fakeStorageWriteCount());
    TEST_ASSERT_EQUAL_MEMORY(&before, calibGetResult(), sizeof(before));
}

/*
 * T3: a sphere of integer points around (1200,-800,500) whose largest
 * absolute sample per axis is (5000,4100,3900).  The algebraic sphere solve
 * returns the centre exactly, and the raw gain is abs(deviation-zero).
 */
static const int16_t k_t3Points[][3] = {
    { -2336, -510, 3900 },
    { 836, 4100, 570 },
    { 5000, -3336, 2310 },
    { 3918, 1504, 3884 },
    { -2484, -4052, 506 },
    { -2792, 2064, 594 },
    { -324, -4052, 3854 },
    { -94, 2528, 3876 },
    { 4452, 2884, 506 },
    { -3688, -1074, 924 },
    { 2686, -4096, 3828 },
    { 4766, -1096, 3868 },
    { 2364, 3436, 2702 },
    { -2590, -2880, 2836 },
    { -2200, 1800, 2914 },
    { -906, 3412, 1904 },
    { 4942, 1896, 2196 },
    { 2786, 3840, 820 },
    { 4884, -4052, 506 },
    { -3256, 318, 2244 },
};

static void runMagCalibrationWithPoints(const int16_t points[][3],
                                        size_t count)
{
    magRawSample_t sample;
    uint32_t start;
    size_t i = 0U;

    TEST_ASSERT_TRUE(calibStart(CALIB_MAG));
    start = s_nowMs;
    s_magRunSampleCount = 0U;
    while ((s_nowMs - start) < CALIB_MAG_TIME_MS) {
        s_nowMs += 1000U;
        sample.mx = points[i % count][0];
        sample.my = points[i % count][1];
        sample.mz = points[i % count][2];
        sample.timestampMs = s_nowMs;
        if (s_magRunSampleCount < MAG_RUN_SAMPLES) {
            s_magRunSamples[s_magRunSampleCount++] = sample;
        }
        calibProcess(NULL, &sample);
        ++i;
    }
}

static void test_t3_raw_zero_and_gain_from_sphere(void)
{
    const calibResult_t *r;

    runMagCalibrationWithPoints(k_t3Points,
                                sizeof(k_t3Points) / sizeof(k_t3Points[0]));
    r = calibGetResult();

    TEST_ASSERT_EQUAL_INT16(1200, r->magZero[0]);
    TEST_ASSERT_EQUAL_INT16(-800, r->magZero[1]);
    TEST_ASSERT_EQUAL_INT16(500, r->magZero[2]);
    TEST_ASSERT_EQUAL_INT16(3800, r->magGain[0]);
    TEST_ASSERT_EQUAL_INT16(4900, r->magGain[1]);
    TEST_ASSERT_EQUAL_INT16(3400, r->magGain[2]);
    TEST_ASSERT_BITS(CALIB_VALID_MAG, CALIB_VALID_MAG, r->validMask);
}

static void test_t4_invalid_solve_restores_persisted(void)
{
    static const int16_t identical[][3] = { { 100, 200, 300 } };
    calibResult_t before;
    int32_t value = 0;
    int writes;

    TEST_ASSERT_TRUE(paramSet("magzero_x", 111, NULL));
    TEST_ASSERT_TRUE(paramSet("magzero_y", -222, NULL));
    TEST_ASSERT_TRUE(paramSet("magzero_z", 333, NULL));
    TEST_ASSERT_TRUE(paramSet("maggain_x", 1300, NULL));
    TEST_ASSERT_TRUE(paramSet("maggain_y", 1400, NULL));
    TEST_ASSERT_TRUE(paramSet("maggain_z", 1500, NULL));
    TEST_ASSERT_TRUE(calibInit());
    before = *calibGetResult();
    writes = fakeStorageWriteCount();

    runMagCalibrationWithPoints(identical, 1U);
    TEST_ASSERT_EQUAL(CALIB_ERROR, calibGetState());
    TEST_ASSERT_EQUAL_INT(writes, fakeStorageWriteCount());
    TEST_ASSERT_EQUAL_MEMORY(&before, calibGetResult(), sizeof(before));

    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(111, value);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(1300, value);
}

static void test_t4_zero_gain_solve_is_rejected(void)
{
    static const int16_t flatX[][3] = {
        { 0, 4000, 0 },
        { 0, -4000, 0 },
        { 0, 0, 4000 },
        { 0, 0, -4000 },
        { 0, 2000, 3000 },
        { 0, -2000, -3000 },
    };
    calibResult_t before;
    int32_t value = 0;
    int writes;

    TEST_ASSERT_TRUE(paramSet("magzero_x", 77, NULL));
    TEST_ASSERT_TRUE(paramSet("maggain_x", 1200, NULL));
    TEST_ASSERT_TRUE(paramSet("maggain_y", 1200, NULL));
    TEST_ASSERT_TRUE(paramSet("maggain_z", 1200, NULL));
    TEST_ASSERT_TRUE(calibInit());
    before = *calibGetResult();
    writes = fakeStorageWriteCount();

    runMagCalibrationWithPoints(flatX, sizeof(flatX) / sizeof(flatX[0]));
    TEST_ASSERT_EQUAL(CALIB_ERROR, calibGetState());
    TEST_ASSERT_EQUAL_INT(writes, fakeStorageWriteCount());
    TEST_ASSERT_EQUAL_MEMORY(&before, calibGetResult(), sizeof(before));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(77, value);
}

static void test_t4_gain_max_boundary_is_not_wrapped(void)
{
    calibMagCalibration_t trim = {
        { 0, 0, 0 },
        { INT16_MAX, INT16_MAX, INT16_MAX },
    };
    int32_t value = 0;

    TEST_ASSERT_TRUE(calibSetMagCalibration(&trim));
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, calibGetResult()->magGain[0]);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, calibGetResult()->magGain[1]);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, calibGetResult()->magGain[2]);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(INT16_MAX, value);
}

static void test_t4_mag_gain_policy_rejects_zero(void)
{
    calibMagCalibration_t trim = {
        { 0, 0, 0 },
        { 1024, 0, 1024 },
    };

    TEST_ASSERT_FALSE(calibSetMagCalibration(&trim));
}

static void test_apply_path_uses_offset_and_scale(void)
{
    calibResult_t r;
    imuSample_t s = { 0 };

    memset(&r, 0, sizeof(r));
    r.gyroBias[0] = 10;
    r.gyroBias[1] = -20;
    r.gyroBias[2] = 30;
    r.accelOffset[0] = TRUE_OFFSET;
    r.accelScale[0] = 32122;
    r.accelScale[1] = CALIB_ACCEL_SCALE_UNITY;
    r.accelScale[2] = CALIB_ACCEL_SCALE_UNITY;
    r.validMask = CALIB_VALID_GYRO | CALIB_VALID_ACCEL;

    s.ax = 2189;
    s.gx = 50;
    s.gy = -20;
    s.gz = 30;
    calibApplyImu(&r, &s);

    TEST_ASSERT_INT16_WITHIN(2, 2048, s.ax);
    TEST_ASSERT_EQUAL_INT16(40, s.gx);
    TEST_ASSERT_EQUAL_INT16(0, s.gy);
    TEST_ASSERT_EQUAL_INT16(0, s.gz);

    calibApplyImu(NULL, &s);
    calibApplyImu(&r, NULL);
}

static void test_start_refused_when_moving(void)
{
    imuSample_t s;
    calibResult_t before;

    calibrateGyro(20);
    before = *calibGetResult();

    TEST_ASSERT_TRUE(calibInit());
    s = levelSample();
    s.gx = 41;
    calibProcess(&s, NULL);

    TEST_ASSERT_FALSE(calibStart(CALIB_GYRO));
    TEST_ASSERT_EQUAL(CALIB_IDLE, calibGetState());
    TEST_ASSERT_EQUAL_MEMORY(&before, calibGetResult(), sizeof(before));
    TEST_ASSERT_EQUAL_STRING("motion detected", calibLastReason());
}

static void test_gyro_bias_above_legacy_limit_is_accepted(void)
{
    imuSample_t s = levelSample();
    const calibResult_t *r;

    for (int i = 0; i < 8; ++i) {
        s = levelSample();
        s.gx = (int16_t)(GYRO_BIAS_3_5_DPS +
                          ((i & 1) ? GYRO_NOISE_1_DPS : -GYRO_NOISE_1_DPS));
        calibProcess(&s, NULL);
    }

    TEST_ASSERT_TRUE(calibStart(CALIB_GYRO));

    for (uint16_t i = 0; i < CALIB_GYRO_SAMPLES; ++i) {
        s = levelSample();
        s.gx = (int16_t)(GYRO_BIAS_3_5_DPS +
                          ((i & 1) ? GYRO_NOISE_1_DPS : -GYRO_NOISE_1_DPS));
        calibProcess(&s, NULL);
    }

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    r = calibGetResult();
    TEST_ASSERT_INT16_WITHIN(2, GYRO_BIAS_3_5_DPS, r->gyroBias[0]);
}

static void test_sustained_rotation_is_rejected(void)
{
    imuSample_t s = levelSample();

    for (int i = 0; i < 8; ++i) {
        s = levelSample();
        s.gx = GYRO_ROTATION_8_DPS;
        calibProcess(&s, NULL);
    }

    TEST_ASSERT_FALSE(calibStart(CALIB_GYRO));
    TEST_ASSERT_EQUAL(CALIB_IDLE, calibGetState());
    TEST_ASSERT_EQUAL_STRING("motion detected", calibLastReason());
}

static void test_gyro_timeout_aborts_and_keeps_previous_result(void)
{
    imuSample_t s = levelSample();
    calibResult_t before;
    uint8_t mask;

    calibrateGyro(20);
    before = *calibGetResult();
    mask = before.validMask;

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_GYRO));

    for (uint16_t i = 0; i < 100; ++i) {
        s = levelSample();
        calibProcess(&s, NULL);
    }
    TEST_ASSERT_EQUAL(CALIB_GYRO, calibGetState());

    s_nowMs += CALIB_TIMEOUT_MS + 1U;
    s = levelSample();
    calibProcess(&s, NULL);

    TEST_ASSERT_EQUAL(CALIB_ERROR, calibGetState());
    TEST_ASSERT_EQUAL_UINT8(0, calibGetProgress());
    TEST_ASSERT_EQUAL_UINT8(mask, calibGetResult()->validMask);
    TEST_ASSERT_EQUAL_MEMORY(&before, calibGetResult(), sizeof(before));
}

static void test_abort_keeps_previous_result(void)
{
    imuSample_t s = levelSample();
    calibResult_t before;
    uint8_t mask;

    calibrateGyro(20);
    before = *calibGetResult();
    mask = before.validMask;

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_GYRO));
    for (uint16_t i = 0; i < 10; ++i) {
        s = levelSample();
        calibProcess(&s, NULL);
    }

    calibAbort();

    TEST_ASSERT_EQUAL(CALIB_IDLE, calibGetState());
    TEST_ASSERT_EQUAL_UINT8(mask, calibGetResult()->validMask);
    TEST_ASSERT_EQUAL_MEMORY(&before, calibGetResult(), sizeof(before));
}

static void test_result_survives_simulated_power_cycle(void)
{
    calibResult_t saved;
    int32_t value = 0;
    imuSample_t s;

    calibrateGyro(20);
    calibrateAccel();
    saved = *calibGetResult();

    TEST_ASSERT_TRUE(storageSave());

    TEST_ASSERT_TRUE(paramGet("gyro_bias_x", &value));
    TEST_ASSERT_EQUAL_INT32(saved.gyroBias[0], value);
    TEST_ASSERT_TRUE(paramGet("accel_ofs_x", &value));
    TEST_ASSERT_EQUAL_INT32(saved.accelOffset[0], value);
    TEST_ASSERT_TRUE(paramGet("accel_scale_x", &value));
    TEST_ASSERT_EQUAL_INT32(saved.accelScale[0], value);

    s_nowMs += 2000U;
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(calibInit());

    TEST_ASSERT_EQUAL_MEMORY(&saved, calibGetResult(), sizeof(saved));

    memset(&s, 0, sizeof(s));
    s.ax = TRUE_OFFSET;
    s.ay = TRUE_OFFSET;
    s.az = ACCEL_ONE_G * TRUE_SCALE_DEN / TRUE_SCALE_NUM + TRUE_OFFSET;
    calibApplyImu(calibGetResult(), &s);
    TEST_ASSERT_INT16_WITHIN(2, ACCEL_ONE_G, s.az);
}

static void test_invalid_stored_gyro_bias_is_rejected(void)
{
    TEST_ASSERT_TRUE(paramSet("gyro_bias_x", 100, NULL));

    TEST_ASSERT_FALSE(calibInit());

    TEST_ASSERT_EQUAL_UINT8(0, calibGetResult()->validMask & CALIB_VALID_GYRO);
    TEST_ASSERT_EQUAL_INT16(0, calibGetResult()->gyroBias[0]);
    TEST_ASSERT_EQUAL_UINT32(1, calibRejectCount());
}

static void test_start_without_sample_is_refused(void)
{
    TEST_ASSERT_FALSE(calibStart(CALIB_ACCEL));
    TEST_ASSERT_EQUAL(CALIB_IDLE, calibGetState());
    TEST_ASSERT_EQUAL_STRING("no imu sample", calibLastReason());
}

static void putWireI16(uint8_t *dst, int16_t value)
{
    dst[0] = (uint8_t)((uint16_t)value & 0xFFu);
    dst[1] = (uint8_t)(((uint16_t)value >> 8) & 0xFFu);
}

static void putWireU16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static void buildMspCalibrationRequest(uint8_t *payload, const int16_t zero[3],
                                       const uint16_t gain[3])
{
    /* The 18-byte form also carries the raw mag-zero triple at 12..17; the
     * accel-only callers leave it neutral. */
    memset(payload, 0, 18);
    for (int axis = 0; axis < 3; ++axis) {
        putWireI16(&payload[axis * 2], zero[axis]);
        putWireU16(&payload[6 + axis * 2], gain[axis]);
    }
}

static void runMspCalibrationWrite(const uint8_t *payload, int payloadLen)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = MSP_FC_SET_CALIBRATION_DATA;
    request.dataSize = (uint16_t)payloadLen;
    memcpy(request.payload, payload, (size_t)payloadLen);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static int runMspCalibrationRead(uint8_t *reply, int replySize)
{
    mspPacket_t request;
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = MSP_FC_CALIBRATION_DATA;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, replySize, &replyLen));
    return replyLen;
}

static void test_msp_write_reaches_calibration_api(void)
{
    const int16_t zero[3] = { -300, 0, 125 };
    const uint16_t gain[3] = { 4096, 2048, 1024 };
    const uint8_t expected[27] = {
        0x3F,
        0xD4, 0xFE, 0x00, 0x00, 0x7D, 0x00,
        0x00, 0x10, 0x00, 0x08, 0x00, 0x04,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00,
        0x00, 0x04, 0x00, 0x04, 0x00, 0x04,
    };
    uint8_t payload[18];
    uint8_t reply[27];
    const calibResult_t *result;
    imuSample_t sample = { 0 };

    buildMspCalibrationRequest(payload, zero, gain);
    runMspCalibrationWrite(payload, (int)sizeof(payload));

    result = calibGetResult();
    TEST_ASSERT_EQUAL_INT16(-300, result->accelOffset[0]);
    TEST_ASSERT_EQUAL_INT16(0, result->accelOffset[1]);
    TEST_ASSERT_EQUAL_INT16(125, result->accelOffset[2]);
    TEST_ASSERT_EQUAL_INT16(CALIB_ACCEL_SCALE_UNITY, result->accelScale[0]);
    TEST_ASSERT_EQUAL_INT16(16384, result->accelScale[1]);
    TEST_ASSERT_EQUAL_INT16(8192, result->accelScale[2]);
    TEST_ASSERT_TRUE((result->validMask & CALIB_VALID_ACCEL) != 0u);

    sample.ax = 0;
    sample.az = 0;
    calibApplyImu(result, &sample);
    TEST_ASSERT_EQUAL_INT16(300, sample.ax);
    TEST_ASSERT_EQUAL_INT16(-31, sample.az);

    TEST_ASSERT_EQUAL_INT(27, runMspCalibrationRead(reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, sizeof(expected));
}

static void test_msp_calibration_survives_save_and_reload(void)
{
    const int16_t zero[3] = { 2048, -2048, 7 };
    const uint16_t gain[3] = { 4096, 1, 2048 };
    const uint8_t expected[27] = {
        0x3F,
        0x00, 0x08, 0x00, 0xF8, 0x07, 0x00,
        0x00, 0x10, 0x01, 0x00, 0x00, 0x08,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00,
        0x00, 0x04, 0x00, 0x04, 0x00, 0x04,
    };
    uint8_t payload[18];
    uint8_t reply[27];
    const calibResult_t *result;

    buildMspCalibrationRequest(payload, zero, gain);
    runMspCalibrationWrite(payload, (int)sizeof(payload));
    TEST_ASSERT_EQUAL_INT(27, runMspCalibrationRead(reply, (int)sizeof(reply)));
    TEST_ASSERT_TRUE(storageSaveForce());

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(calibInit());

    result = calibGetResult();
    TEST_ASSERT_EQUAL_INT16(2048, result->accelOffset[0]);
    TEST_ASSERT_EQUAL_INT16(-2048, result->accelOffset[1]);
    TEST_ASSERT_EQUAL_INT16(7, result->accelOffset[2]);
    TEST_ASSERT_EQUAL_INT16(CALIB_ACCEL_SCALE_UNITY, result->accelScale[0]);
    TEST_ASSERT_EQUAL_INT16(8, result->accelScale[1]);
    TEST_ASSERT_EQUAL_INT16(16384, result->accelScale[2]);

    TEST_ASSERT_EQUAL_INT(27, runMspCalibrationRead(reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, sizeof(expected));
}

static void test_neutral_defaults_are_not_reported_as_calibrated(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, calibGetResult()->validMask & CALIB_VALID_ACCEL);
    TEST_ASSERT_EQUAL_UINT8(0, calibAccelFaceMask());
    TEST_ASSERT_EQUAL_UINT32(0, calibRejectCount());
}

static void test_msp_neutral_write_clears_calibration_state(void)
{
    const int16_t offset[3] = { 100, 0, 0 };
    const int16_t zero[3] = { 0, 0, 0 };
    const uint16_t gain[3] = { 4096, 4096, 4096 };
    uint8_t payload[18];
    int32_t value = -1;

    buildMspCalibrationRequest(payload, offset, gain);
    runMspCalibrationWrite(payload, (int)sizeof(payload));
    TEST_ASSERT_EQUAL_HEX8(0x3F, calibAccelFaceMask());

    buildMspCalibrationRequest(payload, zero, gain);
    runMspCalibrationWrite(payload, (int)sizeof(payload));

    TEST_ASSERT_EQUAL_UINT8(0, calibGetResult()->validMask & CALIB_VALID_ACCEL);
    TEST_ASSERT_EQUAL_UINT8(0, calibAccelFaceMask());
    TEST_ASSERT_TRUE(paramGet("accel_ofs_x", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("accel_scale_x", &value));
    TEST_ASSERT_EQUAL_INT32(CALIB_ACCEL_SCALE_UNITY, value);
}

static int runMspStatusExRead(uint8_t *reply, int replySize)
{
    mspPacket_t request;
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = MSP_FC_STATUS_EX;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, replySize, &replyLen));
    return replyLen;
}

/* iNav accStartCalibration() has no motion gate (acceleration.c:358-395). */
static void test_accel_start_has_no_motion_gate(void)
{
    imuSample_t s = faceSample(0);

    s.gx = 1000;
    s.gy = 1000;
    s.gz = 1000;
    calibProcess(&s, NULL);

    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));
    TEST_ASSERT_EQUAL(CALIB_ACCEL, calibGetState());
}

/* iNav acceleration.c:372-386: a +Z start clears every calibratedPosition[]
 * bit, the accumulated samples and the calibrated state. */
static void test_accel_topup_restart_clears_completed_faces(void)
{
    collectFace(1);
    TEST_ASSERT_EQUAL_HEX8(0x02, calibAccelFaceMask());

    {
        imuSample_t s = faceSample(0);

        calibProcess(&s, NULL);
        TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));
    }

    TEST_ASSERT_EQUAL_HEX8(0x00, calibAccelFaceMask());
    TEST_ASSERT_EQUAL(CALIB_ACCEL, calibGetState());
}

/* iNav CALIBRATING_ACC_TIME_MS is 500 ms (sensors/sensors.h:45). */
static void test_accel_window_requires_500ms(void)
{
    imuSample_t s = faceSample(0);
    uint32_t start;

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));
    start = s_nowMs;

    while ((s_nowMs - start) <= 400U) {
        s_nowMs += ACCEL_WINDOW_STEP_MS;
        s = faceSample(0);
        calibProcess(&s, NULL);
    }
    TEST_ASSERT_EQUAL_HEX8(0x00, calibAccelFaceMask());

    while ((s_nowMs - start) <= ACCEL_WINDOW_TEST_MS) {
        s_nowMs += ACCEL_WINDOW_STEP_MS;
        s = faceSample(0);
        calibProcess(&s, NULL);
    }
    TEST_ASSERT_EQUAL_HEX8(0x01, calibAccelFaceMask());
}

/* iNav acceleration.c:424-452: stddev above acc_1G * 0.05 marks the face not
 * done and the run waits for the next accStartCalibration(). */
static void test_accel_failed_stddev_face_does_not_complete(void)
{
    imuSample_t s = faceSample(0);
    uint32_t start;
    int16_t noise = 200;

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));
    start = s_nowMs;

    while ((s_nowMs - start) <= ACCEL_WINDOW_TEST_MS) {
        s_nowMs += ACCEL_WINDOW_STEP_MS;
        s = faceSample(0);
        s.az = (int16_t)(ACCEL_ONE_G + noise);
        noise = (int16_t)-noise;
        calibProcess(&s, NULL);
    }

    TEST_ASSERT_EQUAL(CALIB_ACCEL, calibGetState());
    TEST_ASSERT_EQUAL_HEX8(0x00, calibAccelFaceMask());
}

/* iNav acceleration.c:362-366: a fully calibrated accelerometer ignores a
 * non-top-up start; the top-up start still clears the faces. */
static void test_accel_calibrated_ignores_non_topup_start(void)
{
    imuSample_t s;

    calibrateAccel();

    s = faceSample(1);
    calibProcess(&s, NULL);
    TEST_ASSERT_FALSE(calibStart(CALIB_ACCEL));
    TEST_ASSERT_EQUAL_STRING("already calibrated", calibLastReason());
    TEST_ASSERT_EQUAL_HEX8(0x3F, calibAccelFaceMask());

    s = faceSample(0);
    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));
    TEST_ASSERT_EQUAL_HEX8(0x00, calibAccelFaceMask());
}

/* 0x000E byte 0 and 0x0096 byte 15 both carry accGetCalibrationAxisFlags()
 * (iNav fc_msp.c:1389-1424, :435-454). */
static void test_boot_gyro_calibration_runs_without_a_prior_sample(void)
{
    imuSample_t sample = levelSample();

    sample.gx = GYRO_BIAS_3_5_DPS;
    TEST_ASSERT_TRUE(calibStartBootGyro());
    TEST_ASSERT_FALSE(calibGyroCalibrationComplete());

    for (uint16_t i = 0; i < 205U; ++i) {
        s_nowMs += 10U;
        sample.timestampMs = s_nowMs;
        calibProcess(&sample, NULL);
    }

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_TRUE(calibGyroCalibrationComplete());
    TEST_ASSERT_INT16_WITHIN(1, GYRO_BIAS_3_5_DPS,
                             calibGetResult()->gyroBias[0]);
}

static void feedBootGyroSamples(uint16_t count)
{
    imuSample_t sample = levelSample();

    sample.gx = GYRO_BIAS_3_5_DPS;
    for (uint16_t i = 0; i < count; ++i) {
        s_nowMs += 10U;
        sample.timestampMs = s_nowMs;
        calibProcess(&sample, NULL);
    }
}

static void test_hil_skips_in_progress_boot_gyro(void)
{
    calibResult_t before;

    TEST_ASSERT_TRUE(calibStartBootGyro());
    feedBootGyroSamples(10U);
    TEST_ASSERT_EQUAL(CALIB_GYRO, calibGetState());
    TEST_ASSERT_FALSE(calibGyroCalibrationComplete());
    before = *calibGetResult();

    calibHilSetActive(true);

    TEST_ASSERT_TRUE(calibGyroCalibrationComplete());
    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_FALSE(calibIsAnyCalibrating());
    TEST_ASSERT_EQUAL_UINT8(0U, calibGetProgress());
    TEST_ASSERT_EQUAL_STRING("hil", calibLastReason());
    TEST_ASSERT_EQUAL_INT16(before.gyroBias[0],
                            calibGetResult()->gyroBias[0]);
    TEST_ASSERT_EQUAL_INT16(before.gyroBias[1],
                            calibGetResult()->gyroBias[1]);
    TEST_ASSERT_EQUAL_INT16(before.gyroBias[2],
                            calibGetResult()->gyroBias[2]);
    TEST_ASSERT_EQUAL_UINT8(before.validMask, calibGetResult()->validMask);
}

static void test_hil_skips_timed_out_boot_gyro(void)
{
    calibResult_t before;

    TEST_ASSERT_TRUE(calibStartBootGyro());
    s_nowMs += CALIB_TIMEOUT_MS + 1U;
    calibProcess(NULL, NULL);
    TEST_ASSERT_EQUAL(CALIB_ERROR, calibGetState());
    TEST_ASSERT_FALSE(calibGyroCalibrationComplete());
    before = *calibGetResult();

    calibHilSetActive(true);

    TEST_ASSERT_TRUE(calibGyroCalibrationComplete());
    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_FALSE(calibIsAnyCalibrating());
    TEST_ASSERT_EQUAL_STRING("hil", calibLastReason());
    TEST_ASSERT_EQUAL_INT16(before.gyroBias[0],
                            calibGetResult()->gyroBias[0]);
    TEST_ASSERT_EQUAL_INT16(before.gyroBias[1],
                            calibGetResult()->gyroBias[1]);
    TEST_ASSERT_EQUAL_INT16(before.gyroBias[2],
                            calibGetResult()->gyroBias[2]);
    TEST_ASSERT_EQUAL_UINT8(before.validMask, calibGetResult()->validMask);
}

static void test_hil_disconnect_restarts_skipped_boot_gyro(void)
{
    TEST_ASSERT_TRUE(calibStartBootGyro());
    feedBootGyroSamples(10U);
    calibHilSetActive(true);

    calibHilSetActive(false);

    TEST_ASSERT_FALSE(calibGyroCalibrationComplete());
    TEST_ASSERT_EQUAL(CALIB_GYRO, calibGetState());
    TEST_ASSERT_TRUE(calibIsAnyCalibrating());
    TEST_ASSERT_EQUAL_UINT8(0U, calibGetProgress());

    feedBootGyroSamples(205U);

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_TRUE(calibGyroCalibrationComplete());
    TEST_ASSERT_INT16_WITHIN(1, GYRO_BIAS_3_5_DPS,
                             calibGetResult()->gyroBias[0]);
}

static void test_hil_does_not_invalidate_completed_boot_gyro(void)
{
    int16_t bias;

    TEST_ASSERT_TRUE(calibStartBootGyro());
    feedBootGyroSamples(205U);
    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_TRUE(calibGyroCalibrationComplete());
    bias = calibGetResult()->gyroBias[0];

    calibHilSetActive(true);
    TEST_ASSERT_TRUE(calibGyroCalibrationComplete());
    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());

    calibHilSetActive(false);
    TEST_ASSERT_TRUE(calibGyroCalibrationComplete());
    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_EQUAL_INT16(bias, calibGetResult()->gyroBias[0]);
}

static void test_hil_entry_aborts_accel_and_mag(void)
{
    imuSample_t s = levelSample();

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));
    TEST_ASSERT_TRUE(calibIsAnyCalibrating());

    calibHilSetActive(true);

    TEST_ASSERT_FALSE(calibIsAnyCalibrating());
    TEST_ASSERT_EQUAL(CALIB_IDLE, calibGetState());

    TEST_ASSERT_TRUE(calibStart(CALIB_MAG));
    TEST_ASSERT_TRUE(calibIsAnyCalibrating());

    calibHilSetActive(true);

    TEST_ASSERT_FALSE(calibIsAnyCalibrating());
    TEST_ASSERT_EQUAL(CALIB_IDLE, calibGetState());
}

static void test_face_flags_bit_order_reaches_msp(void)
{
    uint8_t reply[27];
    uint8_t status[16];

    /* position 1 (-Z) -> bit 1 (0x02), position 2 (+X) -> bit 3 (0x08),
     * position 4 (+Y) -> bit 2 (0x04), per iNav bitMap {0, 1, 3, 5, 2, 4}. */
    collectFace(1);
    TEST_ASSERT_EQUAL_HEX8(0x02, calibAccelFaceMask());
    collectFace(2);
    TEST_ASSERT_EQUAL_HEX8(0x0A, calibAccelFaceMask());
    collectFace(4);
    TEST_ASSERT_EQUAL_HEX8(0x0E, calibAccelFaceMask());

    TEST_ASSERT_EQUAL_INT(27, runMspCalibrationRead(reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(0x0E, reply[0]);

    TEST_ASSERT_EQUAL_INT(16, runMspStatusExRead(status, (int)sizeof(status)));
    TEST_ASSERT_EQUAL_HEX8(0x0E, status[15]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_progress_reaches_fifty_percent);
    RUN_TEST(test_gyro_bias_from_stationary_samples);
    RUN_TEST(test_accel_six_face_bias_and_scale);
    RUN_TEST(test_accel_six_face_completes_out_of_order);
    RUN_TEST(test_accel_face_mask_reports_completed_faces);
    RUN_TEST(test_accel_calibration_requests_forced_save);
    RUN_TEST(test_mag_calibration_requests_forced_save);
    RUN_TEST(test_mag_gain_uses_raw_deviation_minus_zero);
    RUN_TEST(test_msp_reports_calibrated_mag_gain);
    RUN_TEST(test_mag_repeated_start_restarts_run);
    RUN_TEST(test_mag_rotation_gate_rejects_identical_sample);
    RUN_TEST(test_mag_failed_solve_keeps_previous_result);
    RUN_TEST(test_t3_raw_zero_and_gain_from_sphere);
    RUN_TEST(test_t4_invalid_solve_restores_persisted);
    RUN_TEST(test_t4_zero_gain_solve_is_rejected);
    RUN_TEST(test_t4_gain_max_boundary_is_not_wrapped);
    RUN_TEST(test_t4_mag_gain_policy_rejects_zero);
    RUN_TEST(test_apply_path_uses_offset_and_scale);
    RUN_TEST(test_start_refused_when_moving);
    RUN_TEST(test_gyro_bias_above_legacy_limit_is_accepted);
    RUN_TEST(test_sustained_rotation_is_rejected);
    RUN_TEST(test_gyro_timeout_aborts_and_keeps_previous_result);
    RUN_TEST(test_abort_keeps_previous_result);
    RUN_TEST(test_result_survives_simulated_power_cycle);
    RUN_TEST(test_invalid_stored_gyro_bias_is_rejected);
    RUN_TEST(test_start_without_sample_is_refused);
    RUN_TEST(test_msp_write_reaches_calibration_api);
    RUN_TEST(test_msp_calibration_survives_save_and_reload);
    RUN_TEST(test_neutral_defaults_are_not_reported_as_calibrated);
    RUN_TEST(test_msp_neutral_write_clears_calibration_state);
    RUN_TEST(test_accel_start_has_no_motion_gate);
    RUN_TEST(test_accel_topup_restart_clears_completed_faces);
    RUN_TEST(test_accel_window_requires_500ms);
    RUN_TEST(test_accel_failed_stddev_face_does_not_complete);
    RUN_TEST(test_accel_calibrated_ignores_non_topup_start);
    RUN_TEST(test_face_flags_bit_order_reaches_msp);
    RUN_TEST(test_boot_gyro_calibration_runs_without_a_prior_sample);
    RUN_TEST(test_hil_skips_in_progress_boot_gyro);
    RUN_TEST(test_hil_skips_timed_out_boot_gyro);
    RUN_TEST(test_hil_disconnect_restarts_skipped_boot_gyro);
    RUN_TEST(test_hil_does_not_invalidate_completed_boot_gyro);
    RUN_TEST(test_hil_entry_aborts_accel_and_mag);
    return UNITY_END();
}
