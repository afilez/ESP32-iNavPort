#include "unity.h"

#include "fake_storage.h"
#include "mag_cal.h"
#include "param.h"
#include "storage.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#define TOLERANCE_5PCT 400
#define TOLERANCE_10PCT(value) ((int16_t)((value) / 10))

void setUp(void)
{
    fakeStorageReset();
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(magCalibInit());
}

void tearDown(void)
{
}

static void makePoint(uint16_t index, uint16_t count, int32_t cx, int32_t cy,
                      int32_t cz, double rx, double ry, double rz,
                      magSample_t *s)
{
    double t = ((double)index + 0.5) / (double)count;
    double z = 1.0 - 2.0 * t;
    double ring = sqrt(1.0 - z * z);
    double phi = 2.399963229728653 * (double)index;

    s->mx = (int16_t)lround((double)cx + rx * ring * cos(phi));
    s->my = (int16_t)lround((double)cy + ry * ring * sin(phi));
    s->mz = (int16_t)lround((double)cz + rz * z);
    s->timestampMs = index;
}

static void collectSphere(int32_t cx, int32_t cy, int32_t cz, double radius,
                          uint16_t count)
{
    magCalibStart();

    for (uint16_t i = 0; i < count; ++i) {
        magSample_t sample;

        makePoint(i, count, cx, cy, cz, radius, radius, radius, &sample);
        magCalibSample(&sample);
    }
}

static void makeCalibration(magCalib_t *c, const q15_t offset[3],
                            const q15_t diag[3])
{
    memset(c, 0, sizeof(*c));

    for (int axis = 0; axis < 3; ++axis) {
        c->offset[axis] = offset[axis];
        c->matrix[axis * 3 + axis] = diag[axis];
    }
    c->valid = true;
}

static void assertSentinel(const magCalib_t *out)
{
    TEST_ASSERT_EQUAL_INT16(111, out->offset[0]);
    TEST_ASSERT_EQUAL_INT16(222, out->offset[1]);
    TEST_ASSERT_EQUAL_INT16(333, out->offset[2]);
    TEST_ASSERT_EQUAL_INT16(444, out->fieldMagnitude);
    TEST_ASSERT_TRUE(out->valid);
}

static void fillSentinel(magCalib_t *out)
{
    memset(out, 0, sizeof(*out));
    out->offset[0] = 111;
    out->offset[1] = 222;
    out->offset[2] = 333;
    out->fieldMagnitude = 444;
    out->valid = true;
}

static void test_sphere_fit_recovers_offset(void)
{
    magCalib_t out;

    fillSentinel(&out);
    collectSphere(4000, -3500, 2500, 8000.0, MAG_CAL_SAMPLES);

    TEST_ASSERT_TRUE(magCalibFinish(&out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_INT16_WITHIN(TOLERANCE_5PCT, 4000, out.offset[0]);
    TEST_ASSERT_INT16_WITHIN(TOLERANCE_5PCT, -3500, out.offset[1]);
    TEST_ASSERT_INT16_WITHIN(TOLERANCE_5PCT, 2500, out.offset[2]);
    TEST_ASSERT_INT16_WITHIN(TOLERANCE_5PCT, 8000, out.fieldMagnitude);
    TEST_ASSERT_EQUAL_INT16(0, out.matrix[1]);
    TEST_ASSERT_EQUAL_INT16(0, out.matrix[3]);
    TEST_ASSERT_EQUAL_INT16(0, out.matrix[5]);
    TEST_ASSERT_EQUAL_INT16(0, out.matrix[7]);
}

static void test_ellipsoid_recovers_diagonal_matrix(void)
{
    magCalib_t out;

    fillSentinel(&out);
    magCalibStart();
    for (uint16_t i = 0; i < MAG_CAL_SAMPLES; ++i) {
        magSample_t sample;

        makePoint(i, MAG_CAL_SAMPLES, 1000, -500, 200, 6400.0, 9600.0,
                  8000.0, &sample);
        magCalibSample(&sample);
    }

    TEST_ASSERT_TRUE(magCalibFinish(&out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_INT16_WITHIN(TOLERANCE_10PCT(32767), 32767, out.matrix[0]);
    TEST_ASSERT_INT16_WITHIN(TOLERANCE_10PCT(21845), 21845, out.matrix[4]);
    TEST_ASSERT_INT16_WITHIN(TOLERANCE_10PCT(26214), 26214, out.matrix[8]);
    TEST_ASSERT_EQUAL_INT16(0, out.matrix[1]);
    TEST_ASSERT_EQUAL_INT16(0, out.matrix[3]);
    TEST_ASSERT_EQUAL_INT16(0, out.matrix[5]);
    TEST_ASSERT_EQUAL_INT16(0, out.matrix[7]);
}

static void test_poor_coverage_rejected(void)
{
    magCalib_t out;
    magSample_t sample;

    fillSentinel(&out);
    magCalibStart();
    for (int i = 0; i < MAG_CAL_SAMPLES; ++i) {
        sample.mx = (int16_t)(4000 + (i % 17));
        sample.my = (int16_t)(3000 + (i % 19));
        sample.mz = (int16_t)(2000 + (i % 23));
        sample.timestampMs = (uint32_t)i;
        magCalibSample(&sample);
    }

    TEST_ASSERT_FALSE(magCalibFinish(&out));
    assertSentinel(&out);
}

static void test_299_samples_rejected(void)
{
    magCalib_t out;

    fillSentinel(&out);
    collectSphere(0, 0, 0, 8000.0, MAG_CAL_SAMPLES - 1);

    TEST_ASSERT_FALSE(magCalibFinish(&out));
    assertSentinel(&out);
}

static void test_disturbed_field_is_invalid(void)
{
    magCalib_t out;

    fillSentinel(&out);
    magCalibStart();
    for (uint16_t i = 0; i < MAG_CAL_SAMPLES; ++i) {
        magSample_t sample;
        double radius = ((i % 2u) == 0u) ? 8000.0 : 12800.0;

        makePoint(i, MAG_CAL_SAMPLES, 0, 0, 0, radius, radius, radius,
                  &sample);
        magCalibSample(&sample);
    }

    TEST_ASSERT_TRUE(magCalibFinish(&out));
    TEST_ASSERT_FALSE(out.valid);
}

static void test_each_axis_permutation(void)
{
    static const int16_t expected[6][3] = {
        { 1000, 2000, 3000 },
        { 1000, 3000, 2000 },
        { 2000, 1000, 3000 },
        { 2000, 3000, 1000 },
        { 3000, 1000, 2000 },
        { 3000, 2000, 1000 },
    };
    magSample_t in = { 1000, 2000, 3000, 77 };
    magSample_t out;
    magMount_t mount;

    for (int code = 0; code < 6; ++code) {
        TEST_ASSERT_TRUE(paramSet("mag_axis_perm", code, NULL));
        TEST_ASSERT_TRUE(paramSet("mag_axis_sign", 0, NULL));
        TEST_ASSERT_TRUE(magMountFromParams(&mount));
        magMountApply(&mount, &in, &out);

        TEST_ASSERT_EQUAL_INT16(expected[code][0], out.mx);
        TEST_ASSERT_EQUAL_INT16(expected[code][1], out.my);
        TEST_ASSERT_EQUAL_INT16(expected[code][2], out.mz);
        TEST_ASSERT_EQUAL_UINT32(77, out.timestampMs);
    }
}

static void test_default_mount_is_identity_z_down(void)
{
    magMount_t mount;
    magSample_t in = { 100, 200, 300, 42 };
    magSample_t out;

    magMountDefault(&mount);
    TEST_ASSERT_EQUAL_UINT8(0, mount.perm[0]);
    TEST_ASSERT_EQUAL_UINT8(1, mount.perm[1]);
    TEST_ASSERT_EQUAL_UINT8(2, mount.perm[2]);
    TEST_ASSERT_EQUAL_UINT8(MAG_AXIS_SIGN_Z, mount.sign);

    magMountApply(&mount, &in, &out);
    TEST_ASSERT_EQUAL_INT16(100, out.mx);
    TEST_ASSERT_EQUAL_INT16(200, out.my);
    TEST_ASSERT_EQUAL_INT16(-300, out.mz);
    TEST_ASSERT_EQUAL_UINT32(42, out.timestampMs);
}

static void test_axis_sign_bits(void)
{
    magMount_t mount;
    magSample_t in = { 100, 200, 300, 0 };
    magSample_t out;

    magMountDefault(&mount);
    mount.sign = 0;

    for (uint8_t sign = 0; sign < 8u; ++sign) {
        mount.sign = sign;
        magMountApply(&mount, &in, &out);

        TEST_ASSERT_EQUAL_INT16((sign & MAG_AXIS_SIGN_X) ? -100 : 100, out.mx);
        TEST_ASSERT_EQUAL_INT16((sign & MAG_AXIS_SIGN_Y) ? -200 : 200, out.my);
        TEST_ASSERT_EQUAL_INT16((sign & MAG_AXIS_SIGN_Z) ? -300 : 300, out.mz);
    }
}

static void test_hard_iron_subtraction(void)
{
    const q15_t offset[3] = { 1000, -2000, 3000 };
    const q15_t diag[3] = { 32767, 32767, 32767 };
    magCalib_t calib;
    magSample_t sample = { 6000, 2000, -7000, 11 };

    makeCalibration(&calib, offset, diag);
    magCalibApply(&calib, &sample);

    TEST_ASSERT_INT16_WITHIN(1, 5000, sample.mx);
    TEST_ASSERT_INT16_WITHIN(1, 4000, sample.my);
    TEST_ASSERT_INT16_WITHIN(1, -10000, sample.mz);
    TEST_ASSERT_EQUAL_UINT32(11, sample.timestampMs);
}

static void test_soft_iron_diagonal_scaling(void)
{
    const q15_t offset[3] = { 1000, -2000, 3000 };
    const q15_t diag[3] = { 32767, 16384, 8192 };
    magCalib_t calib;
    magSample_t sample = { 5000, 6000, -1000, 0 };

    makeCalibration(&calib, offset, diag);
    magCalibApply(&calib, &sample);

    TEST_ASSERT_INT16_WITHIN(1, 4000, sample.mx);
    TEST_ASSERT_INT16_WITHIN(1, 4000, sample.my);
    TEST_ASSERT_INT16_WITHIN(1, -1000, sample.mz);
}

static void test_apply_saturates(void)
{
    const q15_t offsetNeg[3] = { -32768, -32768, -32768 };
    const q15_t offsetPos[3] = { 32767, 32767, 32767 };
    const q15_t diag[3] = { 32767, 32767, 32767 };
    magCalib_t calib;
    magSample_t sample;

    makeCalibration(&calib, offsetNeg, diag);
    sample.mx = 32767;
    sample.my = 32767;
    sample.mz = 32767;
    magCalibApply(&calib, &sample);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, sample.mx);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, sample.my);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, sample.mz);

    makeCalibration(&calib, offsetPos, diag);
    sample.mx = -32768;
    sample.my = -32768;
    sample.mz = -32768;
    magCalibApply(&calib, &sample);
    TEST_ASSERT_EQUAL_INT16(INT16_MIN, sample.mx);
    TEST_ASSERT_EQUAL_INT16(INT16_MIN, sample.my);
    TEST_ASSERT_EQUAL_INT16(INT16_MIN, sample.mz);
}

static void test_mount_apply_saturates_on_sign_flip(void)
{
    magMount_t mount;
    magSample_t sample = { INT16_MIN, INT16_MAX, INT16_MIN, 0 };
    magSample_t out;

    magMountDefault(&mount);
    mount.sign = (uint8_t)(MAG_AXIS_SIGN_X | MAG_AXIS_SIGN_Y | MAG_AXIS_SIGN_Z);
    magMountApply(&mount, &sample, &out);

    TEST_ASSERT_EQUAL_INT16(INT16_MAX, out.mx);
    TEST_ASSERT_EQUAL_INT16(-INT16_MAX, out.my);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, out.mz);
}

static void test_apply_mounted_runs_calibration_then_mount(void)
{
    const q15_t offset[3] = { 1000, 0, 0 };
    const q15_t diag[3] = { 32767, 32767, 32767 };
    magCalib_t calib;
    magMount_t mount;
    magSample_t sample = { 2000, 300, 400, 0 };

    makeCalibration(&calib, offset, diag);
    magMountDefault(&mount);
    magCalibApplyMounted(&calib, &mount, &sample);

    TEST_ASSERT_INT16_WITHIN(1, 1000, sample.mx);
    TEST_ASSERT_INT16_WITHIN(1, 300, sample.my);
    TEST_ASSERT_INT16_WITHIN(1, -400, sample.mz);
}

static void test_calibration_and_mount_param_helpers(void)
{
    const q15_t offset[3] = { 100, -200, 300 };
    const q15_t diag[3] = { 32000, 31000, 30000 };
    magCalib_t stored;
    magCalib_t loaded;
    magMount_t mount;
    magMount_t loadedMount;

    makeCalibration(&stored, offset, diag);
    TEST_ASSERT_TRUE(magCalibStoreParams(&stored));
    TEST_ASSERT_TRUE(magCalibLoadParams(&loaded));

    for (int axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_EQUAL_INT16(offset[axis], loaded.offset[axis]);
        TEST_ASSERT_EQUAL_INT16(diag[axis], loaded.matrix[axis * 3 + axis]);
    }
    TEST_ASSERT_EQUAL_INT16(0, loaded.matrix[1]);
    TEST_ASSERT_EQUAL_INT16(0, loaded.matrix[3]);
    TEST_ASSERT_EQUAL_INT16(0, loaded.matrix[5]);
    TEST_ASSERT_EQUAL_INT16(0, loaded.matrix[7]);
    TEST_ASSERT_TRUE(loaded.valid);

    mount.perm[0] = 2;
    mount.perm[1] = 1;
    mount.perm[2] = 0;
    mount.sign = 7;
    TEST_ASSERT_TRUE(magMountToParams(&mount));
    TEST_ASSERT_TRUE(magMountFromParams(&loadedMount));
    TEST_ASSERT_EQUAL_UINT8(2, loadedMount.perm[0]);
    TEST_ASSERT_EQUAL_UINT8(1, loadedMount.perm[1]);
    TEST_ASSERT_EQUAL_UINT8(0, loadedMount.perm[2]);
    TEST_ASSERT_EQUAL_UINT8(7, loadedMount.sign);
}

static void test_mag_params_round_trip_through_storage(void)
{
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("mag_ofs_x", -1234, NULL));
    TEST_ASSERT_TRUE(paramSet("mag_ofs_y", 2345, NULL));
    TEST_ASSERT_TRUE(paramSet("mag_ofs_z", -3456, NULL));
    TEST_ASSERT_TRUE(paramSet("mag_scale_x", 20000, NULL));
    TEST_ASSERT_TRUE(paramSet("mag_scale_z", 12345, NULL));
    TEST_ASSERT_TRUE(paramSet("mag_axis_perm", 3, NULL));
    TEST_ASSERT_TRUE(paramSet("mag_axis_sign", 5, NULL));

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());

    TEST_ASSERT_TRUE(paramGet("mag_ofs_x", &value));
    TEST_ASSERT_EQUAL_INT32(-1234, value);
    TEST_ASSERT_TRUE(paramGet("mag_ofs_y", &value));
    TEST_ASSERT_EQUAL_INT32(2345, value);
    TEST_ASSERT_TRUE(paramGet("mag_ofs_z", &value));
    TEST_ASSERT_EQUAL_INT32(-3456, value);
    TEST_ASSERT_TRUE(paramGet("mag_scale_x", &value));
    TEST_ASSERT_EQUAL_INT32(20000, value);
    TEST_ASSERT_TRUE(paramGet("mag_scale_z", &value));
    TEST_ASSERT_EQUAL_INT32(12345, value);
    TEST_ASSERT_TRUE(paramGet("mag_axis_perm", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
    TEST_ASSERT_TRUE(paramGet("mag_axis_sign", &value));
    TEST_ASSERT_EQUAL_INT32(5, value);
}

static void test_abort_discards_samples(void)
{
    magCalib_t out;

    fillSentinel(&out);
    collectSphere(0, 0, 0, 8000.0, 100);
    magCalibAbort();

    for (int i = 0; i < MAG_CAL_SAMPLES; ++i) {
        magSample_t sample = { 0, 0, 0, 0 };

        magCalibSample(&sample);
    }

    TEST_ASSERT_FALSE(magCalibFinish(&out));
    assertSentinel(&out);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_sphere_fit_recovers_offset);
    RUN_TEST(test_ellipsoid_recovers_diagonal_matrix);
    RUN_TEST(test_poor_coverage_rejected);
    RUN_TEST(test_299_samples_rejected);
    RUN_TEST(test_disturbed_field_is_invalid);
    RUN_TEST(test_each_axis_permutation);
    RUN_TEST(test_default_mount_is_identity_z_down);
    RUN_TEST(test_axis_sign_bits);
    RUN_TEST(test_hard_iron_subtraction);
    RUN_TEST(test_soft_iron_diagonal_scaling);
    RUN_TEST(test_apply_saturates);
    RUN_TEST(test_mount_apply_saturates_on_sign_flip);
    RUN_TEST(test_apply_mounted_runs_calibration_then_mount);
    RUN_TEST(test_calibration_and_mount_param_helpers);
    RUN_TEST(test_mag_params_round_trip_through_storage);
    RUN_TEST(test_abort_discards_samples);
    return UNITY_END();
}
