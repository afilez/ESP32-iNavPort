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

static int16_t faceRawValue(uint8_t face, int axis)
{
    static const uint8_t axisOfFace[6] = { 2u, 2u, 1u, 1u, 0u, 0u };
    static const int8_t signOfFace[6] = { 1, -1, 1, -1, 1, -1 };
    int32_t physical = 0;
    int32_t raw;

    if ((int)axis == (int)axisOfFace[face]) {
        physical = (int32_t)signOfFace[face] * ACCEL_ONE_G;
    }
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

static void calibrateAccel(void)
{
    imuSample_t s = levelSample();

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));

    for (uint8_t face = 0; face < CALIB_ACCEL_FACES; ++face) {
        for (uint16_t i = 0; i < CALIB_ACCEL_SAMPLES_PER_FACE; ++i) {
            s = faceSample(face);
            calibProcess(&s, NULL);
        }
    }

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
}

static void calibrateAccelOrder(const uint8_t *order)
{
    imuSample_t s = levelSample();

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));

    for (uint8_t i = 0; i < CALIB_ACCEL_FACES; ++i) {
        for (uint16_t n = 0; n < CALIB_ACCEL_SAMPLES_PER_FACE; ++n) {
            s = faceSample(order[i]);
            calibProcess(&s, NULL);
        }
    }

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
}

static void magSampleOnSphere(uint16_t index, uint16_t count, magSample_t *s)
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
        TEST_ASSERT_INT16_WITHIN(60, 32122, r->accelScale[axis]);
    }
}

static void test_accel_six_face_completes_out_of_order(void)
{
    static const uint8_t order[CALIB_ACCEL_FACES] = { 4, 1, 5, 0, 3, 2 };
    const calibResult_t *r;

    calibrateAccelOrder(order);
    r = calibGetResult();

    TEST_ASSERT_EQUAL_UINT8(100, calibGetProgress());
    TEST_ASSERT_BITS(CALIB_VALID_ACCEL, CALIB_VALID_ACCEL, r->validMask);
    for (int axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_INT16_WITHIN(2, TRUE_OFFSET, r->accelOffset[axis]);
        TEST_ASSERT_INT16_WITHIN(60, 32122, r->accelScale[axis]);
    }
}

static void test_accel_face_mask_reports_completed_faces(void)
{
    static const uint8_t order[CALIB_ACCEL_FACES] = { 5, 1, 3, 0, 4, 2 };
    /* iNav accGetCalibrationAxisFlags() wire bits for this module's face
     * order (+Z, -Z, +Y, -Y, +X, -X). */
    static const uint8_t wireBit[CALIB_ACCEL_FACES] = {
        0x01u, 0x02u, 0x04u, 0x10u, 0x08u, 0x20u,
    };
    imuSample_t s = levelSample();
    uint8_t expected = 0;

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));
    TEST_ASSERT_EQUAL_UINT8(0, calibAccelFaceMask());

    for (uint8_t i = 0; i < CALIB_ACCEL_FACES; ++i) {
        uint8_t face = order[i];

        for (uint16_t n = 0; n < CALIB_ACCEL_SAMPLES_PER_FACE; ++n) {
            s = faceSample(face);
            calibProcess(&s, NULL);
            if (n + 1U < CALIB_ACCEL_SAMPLES_PER_FACE) {
                TEST_ASSERT_EQUAL_UINT8(expected, calibAccelFaceMask());
            }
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

static void test_mag_calibration_requests_forced_save(void)
{
    magSample_t sample;
    int32_t value = 0;
    int16_t expectedOffset;

    magSampleOnSphere(0, MAG_CAL_SAMPLES, &sample);
    sample.timestampMs = 0;
    calibProcess(NULL, &sample);
    TEST_ASSERT_TRUE(calibStart(CALIB_MAG));

    for (uint16_t i = 0; i < MAG_CAL_SAMPLES; ++i) {
        magSampleOnSphere(i, MAG_CAL_SAMPLES, &sample);
        calibProcess(NULL, &sample);
    }

    TEST_ASSERT_EQUAL(CALIB_DONE, calibGetState());
    TEST_ASSERT_BITS(CALIB_VALID_MAG, CALIB_VALID_MAG,
                     calibGetResult()->validMask);
    TEST_ASSERT_GREATER_THAN(0, fakeStorageWriteCount());
    expectedOffset = calibGetResult()->magOffset[0];

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(calibInit());

    TEST_ASSERT_TRUE(paramGet("mag_ofs_x", &value));
    TEST_ASSERT_EQUAL_INT32(expectedOffset, value);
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

static void test_timeout_aborts_and_keeps_previous_result(void)
{
    imuSample_t s = levelSample();
    calibResult_t before;
    uint8_t mask;

    calibrateGyro(20);
    before = *calibGetResult();
    mask = before.validMask;

    calibProcess(&s, NULL);
    TEST_ASSERT_TRUE(calibStart(CALIB_ACCEL));

    for (uint16_t i = 0; i < 100; ++i) {
        s = faceSample(0);
        calibProcess(&s, NULL);
    }
    TEST_ASSERT_EQUAL(CALIB_ACCEL, calibGetState());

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

    s = faceSample(0);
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
        0x00, 0x10, 0x00, 0x10, 0x00, 0x10,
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
        0x00, 0x10, 0x00, 0x10, 0x00, 0x10,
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
    RUN_TEST(test_apply_path_uses_offset_and_scale);
    RUN_TEST(test_start_refused_when_moving);
    RUN_TEST(test_gyro_bias_above_legacy_limit_is_accepted);
    RUN_TEST(test_sustained_rotation_is_rejected);
    RUN_TEST(test_timeout_aborts_and_keeps_previous_result);
    RUN_TEST(test_abort_keeps_previous_result);
    RUN_TEST(test_result_survives_simulated_power_cycle);
    RUN_TEST(test_invalid_stored_gyro_bias_is_rejected);
    RUN_TEST(test_start_without_sample_is_refused);
    RUN_TEST(test_msp_write_reaches_calibration_api);
    RUN_TEST(test_msp_calibration_survives_save_and_reload);
    RUN_TEST(test_neutral_defaults_are_not_reported_as_calibrated);
    RUN_TEST(test_msp_neutral_write_clears_calibration_state);
    return UNITY_END();
}
