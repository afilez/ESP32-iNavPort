#include "unity.h"

#include "fake_storage.h"
#include "mag_cal.h"
#include "param.h"
#include "storage.h"

#include <stdint.h>
#include <string.h>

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

static void makeCalibration(magCalib_t *c, const int16_t zero[3],
                            const int16_t gain[3])
{
    memset(c, 0, sizeof(*c));
    for (int axis = 0; axis < 3; ++axis) {
        c->zero[axis] = zero[axis];
        c->gain[axis] = gain[axis];
    }
    c->valid = true;
}

static int paramIndex(const char *name)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);

        if (p != NULL && p->name != NULL && strcmp(p->name, name) == 0) {
            return i;
        }
    }
    return -1;
}

static void test_neutral_defaults_are_not_calibrated(void)
{
    magCalib_t calib;

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(magCalibLoadParams(&calib));
    TEST_ASSERT_TRUE(magCalibIsNeutral(&calib));
    TEST_ASSERT_FALSE(calib.valid);
    for (int axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_EQUAL_INT16(0, calib.zero[axis]);
        TEST_ASSERT_EQUAL_INT16(MAG_CAL_GAIN_UNITY, calib.gain[axis]);
    }
}

static void test_non_neutral_params_are_calibrated(void)
{
    magCalib_t calib;

    TEST_ASSERT_TRUE(paramSet("magzero_x", 17, NULL));
    TEST_ASSERT_TRUE(magCalibLoadParams(&calib));
    TEST_ASSERT_FALSE(magCalibIsNeutral(&calib));
    TEST_ASSERT_TRUE(calib.valid);
    TEST_ASSERT_EQUAL_INT16(17, calib.zero[0]);
    TEST_ASSERT_EQUAL_INT16(MAG_CAL_GAIN_UNITY, calib.gain[0]);
}

static void test_param_round_trip(void)
{
    const int16_t zero[3] = { 100, -200, 300 };
    const int16_t gain[3] = { 1200, 1500, 2048 };
    magCalib_t stored;
    magCalib_t loaded;

    makeCalibration(&stored, zero, gain);
    TEST_ASSERT_TRUE(magCalibStoreParams(&stored));
    TEST_ASSERT_TRUE(magCalibLoadParams(&loaded));

    for (int axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_EQUAL_INT16(zero[axis], loaded.zero[axis]);
        TEST_ASSERT_EQUAL_INT16(gain[axis], loaded.gain[axis]);
    }
    TEST_ASSERT_TRUE(loaded.valid);
    TEST_ASSERT_FALSE(magCalibIsNeutral(&loaded));
}

static void test_gain_table_clamps_to_one_through_max(void)
{
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("maggain_x", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramSet("maggain_y", 40000, &applied));
    TEST_ASSERT_EQUAL_INT32(32767, applied);
    TEST_ASSERT_TRUE(paramSet("maggain_z", -5, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
}

static void test_zero_gain_read_guard_falls_back_to_unity(void)
{
    magCalib_t calib;
    int index;

    /*
     * The table clamps a storage write of 0 to the 1..32767 minimum, so a
     * persisted zero cannot occur through the normal path.  Pin that clamp.
     */
    TEST_ASSERT_TRUE(paramSetFromStorage("maggain_x", 0));
    TEST_ASSERT_TRUE(magCalibLoadParams(&calib));
    TEST_ASSERT_EQUAL_INT16(1, calib.gain[0]);

    /*
     * T4 read-side guard: simulate a corrupt slot that bypassed the table
     * clamp.  magCalibLoadParams() must repair it to 1024 instead of letting a
     * later (raw-zero)*1024/gain divide by zero.
     */
    index = paramIndex("maggain_x");
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, index);
    TEST_ASSERT_NOT_NULL(paramAt(index)->value);
    *(int32_t *)paramAt(index)->value = 0;
    TEST_ASSERT_TRUE(magCalibLoadParams(&calib));
    TEST_ASSERT_EQUAL_INT16(MAG_CAL_GAIN_UNITY, calib.gain[0]);
}

static void test_mag_params_round_trip_through_storage(void)
{
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("magzero_x", -1234, NULL));
    TEST_ASSERT_TRUE(paramSet("magzero_y", 2345, NULL));
    TEST_ASSERT_TRUE(paramSet("magzero_z", -3456, NULL));
    TEST_ASSERT_TRUE(paramSet("maggain_x", 2048, NULL));
    TEST_ASSERT_TRUE(paramSet("maggain_z", 1234, NULL));

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());

    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(-1234, value);
    TEST_ASSERT_TRUE(paramGet("magzero_y", &value));
    TEST_ASSERT_EQUAL_INT32(2345, value);
    TEST_ASSERT_TRUE(paramGet("magzero_z", &value));
    TEST_ASSERT_EQUAL_INT32(-3456, value);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(2048, value);
    TEST_ASSERT_TRUE(paramGet("maggain_z", &value));
    TEST_ASSERT_EQUAL_INT32(1234, value);
    TEST_ASSERT_FALSE(paramGet("mag_axis_perm", &value));
    TEST_ASSERT_FALSE(paramGet("mag_axis_sign", &value));
}

static void test_live_bound_fields_see_param_set_immediately(void)
{
    magCalib_t calib;

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_FALSE(magCalibValid());

    TEST_ASSERT_TRUE(paramSet("magzero_x", 42, NULL));
    TEST_ASSERT_TRUE(magCalibLoadParams(&calib));
    TEST_ASSERT_TRUE(calib.valid);
    TEST_ASSERT_EQUAL_INT16(42, calib.zero[0]);
    TEST_ASSERT_TRUE(magCalibValid());

    TEST_ASSERT_TRUE(paramSet("magzero_x", 0, NULL));
    TEST_ASSERT_FALSE(magCalibValid());
    TEST_ASSERT_TRUE(paramSet("maggain_y", 2048, NULL));
    TEST_ASSERT_TRUE(magCalibLoadParams(&calib));
    TEST_ASSERT_TRUE(calib.valid);
    TEST_ASSERT_EQUAL_INT16(2048, calib.gain[1]);
    TEST_ASSERT_TRUE(magCalibValid());

    TEST_ASSERT_TRUE(paramSet("maggain_y", MAG_CAL_GAIN_UNITY, NULL));
    TEST_ASSERT_FALSE(magCalibValid());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_neutral_defaults_are_not_calibrated);
    RUN_TEST(test_non_neutral_params_are_calibrated);
    RUN_TEST(test_param_round_trip);
    RUN_TEST(test_gain_table_clamps_to_one_through_max);
    RUN_TEST(test_zero_gain_read_guard_falls_back_to_unity);
    RUN_TEST(test_mag_params_round_trip_through_storage);
    RUN_TEST(test_live_bound_fields_see_param_set_immediately);
    return UNITY_END();
}
