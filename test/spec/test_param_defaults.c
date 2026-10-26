#include "unity.h"
#include "param_defaults.h"

#include <limits.h>
#include <stdio.h>
#include <string.h>

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_count_and_names(void)
{
    TEST_ASSERT_EQUAL_INT(154, g_paramDefaultCount);

    for (int i = 0; i < g_paramDefaultCount; i++) {
        TEST_ASSERT_NOT_NULL(g_paramDefaults[i].name);
        TEST_ASSERT_TRUE(strlen(g_paramDefaults[i].name) > 0);
        for (int j = i + 1; j < g_paramDefaultCount; j++) {
            TEST_ASSERT_TRUE(strcmp(g_paramDefaults[i].name, g_paramDefaults[j].name) != 0);
        }
    }
}

static void test_defaults_within_range(void)
{
    for (int i = 0; i < g_paramDefaultCount; i++) {
        TEST_ASSERT_TRUE(g_paramDefaults[i].defaultValue >= g_paramDefaults[i].min);
        TEST_ASSERT_TRUE(g_paramDefaults[i].defaultValue <= g_paramDefaults[i].max);
    }
}

static void test_v1_values(void)
{
    for (int i = 0; i < g_paramDefaultCount; i++) {
        const paramDefault_t *p = &g_paramDefaults[i];
        if (strcmp(p->name, "att_kp") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q16, p->type);
            TEST_ASSERT_EQUAL_INT32(32768, p->defaultValue);
        } else if (strcmp(p->name, "att_ki") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q16, p->type);
            TEST_ASSERT_EQUAL_INT32(1311, p->defaultValue);
        } else if (strcmp(p->name, "att_accel_lpf") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q15, p->type);
            TEST_ASSERT_EQUAL_INT32(7282, p->defaultValue);
        } else if (strcmp(p->name, "att_yaw_ref") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT(-18000, p->min);
            TEST_ASSERT_EQUAL_INT(18000, p->max);
        } else if (strncmp(p->name, "gyro_bias_", 10) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q15, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "accel_ofs_", 10) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q15, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "accel_scale_", 12) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q15, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "mag_", 4) == 0) {
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "pid_", 4) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "mix_", 4) == 0) {
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "serial_port_", 12) == 0) {
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "serialrx_provider") == 0 ||
                   strcmp(p->name, "serialrx_uart") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "imu_type") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(3, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "mode_operator") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(1, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strncmp(p->name, "mode_activation_", 16) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "imu_axis_perm") == 0 ||
                   strcmp(p->name, "imu_axis_sign") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "led_enable") == 0 ||
                   strcmp(p->name, "led_brightness") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "pwm_min_us") == 0 ||
                   strcmp(p->name, "pwm_max_us") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, p->type);
            TEST_ASSERT_EQUAL_STRING("us", p->unit);
            TEST_ASSERT_TRUE(p->defaultValue >= 500);
            TEST_ASSERT_TRUE(p->defaultValue <= 2500);
        } else if (strncmp(p->name, "failsafe_", 9) == 0) {
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else {
            TEST_FAIL_MESSAGE("unexpected parameter name");
        }
    }
}

static const paramDefault_t *findDefault(const char *name)
{
    for (int i = 0; i < g_paramDefaultCount; i++) {
        if (strcmp(g_paramDefaults[i].name, name) == 0) {
            return &g_paramDefaults[i];
        }
    }
    return NULL;
}

static void test_mixer_default_table(void)
{
    static const struct {
        const char *name;
        int32_t value;
    } expected[] = {
        { "mix_0_src",     1 },
        { "mix_0_rate",    32768000 },
        { "mix_0_neutral", 1500 },
        { "mix_1_src",     2 },
        { "mix_1_rate",    32768000 },
        { "mix_2_src",     4 },
        { "mix_2_rate",    65536000 },
        { "mix_2_neutral", 1000 },
        { "mix_3_src",     3 },
        { "mix_4_src",     0 },
        { "mix_5_src",     0 },
        { "mix_8_neutral", 1500 },
    };

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        const paramDefault_t *p = findDefault(expected[i].name);
        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_EQUAL_INT32(expected[i].value, p->defaultValue);
    }
}

static void test_mag_default_table(void)
{
    const paramDefault_t *ofs = findDefault("mag_ofs_x");
    const paramDefault_t *scale = findDefault("mag_scale_x");
    const paramDefault_t *perm = findDefault("mag_axis_perm");
    const paramDefault_t *sign = findDefault("mag_axis_sign");

    TEST_ASSERT_NOT_NULL(ofs);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q15, ofs->type);
    TEST_ASSERT_EQUAL_INT32(0, ofs->defaultValue);
    TEST_ASSERT_EQUAL_STRING("gauss", ofs->unit);

    TEST_ASSERT_NOT_NULL(scale);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q15, scale->type);
    TEST_ASSERT_EQUAL_INT32(32767, scale->defaultValue);
    TEST_ASSERT_EQUAL_STRING("ratio", scale->unit);

    TEST_ASSERT_NOT_NULL(perm);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, perm->type);
    TEST_ASSERT_EQUAL_INT32(0, perm->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, perm->min);
    TEST_ASSERT_EQUAL_INT32(5, perm->max);

    TEST_ASSERT_NOT_NULL(sign);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, sign->type);
    TEST_ASSERT_EQUAL_INT32(4, sign->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, sign->min);
    TEST_ASSERT_EQUAL_INT32(7, sign->max);
}

static void test_pid_default_table(void)
{
    static const struct {
        const char *name;
        int32_t value;
    } expected[] = {
        { "pid_roll_p",   3277 },
        { "pid_roll_i",   6554 },
        { "pid_roll_d",   0 },
        { "pid_roll_ff",  0 },
        { "pid_pitch_p",  3277 },
        { "pid_pitch_i",  6554 },
        { "pid_pitch_d",  0 },
        { "pid_pitch_ff", 0 },
        { "pid_yaw_p",    19661 },
        { "pid_yaw_i",    6554 },
        { "pid_yaw_d",    0 },
        { "pid_yaw_ff",   0 },
    };

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        const paramDefault_t *p = findDefault(expected[i].name);
        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q16, p->type);
        TEST_ASSERT_EQUAL_INT32(expected[i].value, p->defaultValue);
    }
}

static void test_pwm_range_default_table(void)
{
    const paramDefault_t *minUs = findDefault("pwm_min_us");
    const paramDefault_t *maxUs = findDefault("pwm_max_us");

    TEST_ASSERT_NOT_NULL(minUs);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, minUs->type);
    TEST_ASSERT_EQUAL_INT32(1000, minUs->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, minUs->min);
    TEST_ASSERT_EQUAL_INT32(65535, minUs->max);
    TEST_ASSERT_EQUAL_STRING("us", minUs->unit);

    TEST_ASSERT_NOT_NULL(maxUs);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, maxUs->type);
    TEST_ASSERT_EQUAL_INT32(2000, maxUs->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, maxUs->min);
    TEST_ASSERT_EQUAL_INT32(65535, maxUs->max);
    TEST_ASSERT_EQUAL_STRING("us", maxUs->unit);
}

static void test_imu_mount_default_table(void)
{
    const paramDefault_t *perm = findDefault("imu_axis_perm");
    const paramDefault_t *sign = findDefault("imu_axis_sign");

    TEST_ASSERT_NOT_NULL(perm);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, perm->type);
    TEST_ASSERT_EQUAL_INT32(0, perm->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, perm->min);
    TEST_ASSERT_EQUAL_INT32(5, perm->max);
    TEST_ASSERT_EQUAL_STRING("-", perm->unit);

    TEST_ASSERT_NOT_NULL(sign);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, sign->type);
    TEST_ASSERT_EQUAL_INT32(0, sign->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, sign->min);
    TEST_ASSERT_EQUAL_INT32(7, sign->max);
    TEST_ASSERT_EQUAL_STRING("-", sign->unit);
}

static void test_led_default_table(void)
{
    const paramDefault_t *enable = findDefault("led_enable");
    const paramDefault_t *brightness = findDefault("led_brightness");

    TEST_ASSERT_NOT_NULL(enable);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, enable->type);
    TEST_ASSERT_EQUAL_INT32(1, enable->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, enable->min);
    TEST_ASSERT_EQUAL_INT32(1, enable->max);
    TEST_ASSERT_EQUAL_STRING("-", enable->unit);

    TEST_ASSERT_NOT_NULL(brightness);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, brightness->type);
    TEST_ASSERT_EQUAL_INT32(64, brightness->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, brightness->min);
    TEST_ASSERT_EQUAL_INT32(255, brightness->max);
    TEST_ASSERT_EQUAL_STRING("-", brightness->unit);
}

static void test_imu_type_default_table(void)
{
    const paramDefault_t *imu = findDefault("imu_type");

    TEST_ASSERT_NOT_NULL(imu);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, imu->type);
    TEST_ASSERT_EQUAL_INT32(0, imu->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, imu->min);
    TEST_ASSERT_EQUAL_INT32(3, imu->max);
    TEST_ASSERT_EQUAL_STRING("-", imu->unit);
}

static void test_mode_activation_default_table(void)
{
    const paramDefault_t *operator = findDefault("mode_operator");
    const paramDefault_t *box = findDefault("mode_activation_1_box");
    const paramDefault_t *armAux = findDefault("mode_activation_1_aux");
    const paramDefault_t *armStart = findDefault("mode_activation_1_start");
    const paramDefault_t *armEnd = findDefault("mode_activation_1_end");

    TEST_ASSERT_NOT_NULL(operator);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, operator->type);
    TEST_ASSERT_EQUAL_INT32(0, operator->defaultValue);
    TEST_ASSERT_EQUAL_INT32(1, operator->max);

    TEST_ASSERT_NOT_NULL(box);
    TEST_ASSERT_EQUAL_INT32(0, box->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, box->min);
    TEST_ASSERT_EQUAL_INT32(255, box->max);
    TEST_ASSERT_NOT_NULL(armAux);
    TEST_ASSERT_EQUAL_INT32(0, armAux->defaultValue);
    TEST_ASSERT_EQUAL_INT32(11, armAux->max);
    TEST_ASSERT_NOT_NULL(armStart);
    TEST_ASSERT_EQUAL_INT32(24, armStart->defaultValue);
    TEST_ASSERT_EQUAL_INT32(48, armStart->max);
    TEST_ASSERT_NOT_NULL(armEnd);
    TEST_ASSERT_EQUAL_INT32(48, armEnd->defaultValue);

    for (int slot = 2; slot <= 12; slot++) {
        char name[32];

        snprintf(name, sizeof(name), "mode_activation_%d_box", slot);
        const paramDefault_t *unused = findDefault(name);
        TEST_ASSERT_NOT_NULL(unused);
        TEST_ASSERT_EQUAL_INT32(255, unused->defaultValue);

        snprintf(name, sizeof(name), "mode_activation_%d_aux", slot);
        TEST_ASSERT_NOT_NULL(findDefault(name));
        TEST_ASSERT_EQUAL_INT32(0, findDefault(name)->defaultValue);

        snprintf(name, sizeof(name), "mode_activation_%d_start", slot);
        TEST_ASSERT_NOT_NULL(findDefault(name));
        TEST_ASSERT_EQUAL_INT32(0, findDefault(name)->defaultValue);

        snprintf(name, sizeof(name), "mode_activation_%d_end", slot);
        TEST_ASSERT_NOT_NULL(findDefault(name));
        TEST_ASSERT_EQUAL_INT32(0, findDefault(name)->defaultValue);
    }
}

static void test_failsafe_default_table(void)
{
    static const struct {
        const char *name;
        paramDefaultType_t type;
        int32_t defaultValue;
        int32_t min;
        int32_t max;
        const char *unit;
    } expected[] = {
        { "failsafe_delay",                  PARAM_DEF_U8,  1,    0,    200,   "ds" },
        { "failsafe_recovery_delay",         PARAM_DEF_U8,  1,    0,    200,   "ds" },
        { "failsafe_off_delay",              PARAM_DEF_U8,  200,  0,    200,   "ds" },
        { "failsafe_throttle_low_delay",     PARAM_DEF_I32, 0,    0,    300,   "ds" },
        { "failsafe_procedure",              PARAM_DEF_U8,  0,    0,    3,     "-" },
        { "failsafe_stick_threshold",        PARAM_DEF_I32, 50,   0,    500,   "-" },
        { "failsafe_fw_roll_angle",          PARAM_DEF_I32, -200, -800, 800,   "ddeg" },
        { "failsafe_fw_pitch_angle",         PARAM_DEF_I32, 100,  -800, 800,   "ddeg" },
        { "failsafe_fw_yaw_rate",            PARAM_DEF_I32, -45,  -1000, 1000, "dps" },
        { "failsafe_min_distance",           PARAM_DEF_I32, 0,    0,    65000, "cm" },
        { "failsafe_min_distance_procedure", PARAM_DEF_U8,  1,    0,    3,     "-" },
        { "failsafe_mission_delay",          PARAM_DEF_I32, 0,    -1,   600,   "s" },
    };

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        const paramDefault_t *p = findDefault(expected[i].name);

        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_EQUAL_INT(expected[i].type, p->type);
        TEST_ASSERT_EQUAL_INT32(expected[i].defaultValue, p->defaultValue);
        TEST_ASSERT_EQUAL_INT32(expected[i].min, p->min);
        TEST_ASSERT_EQUAL_INT32(expected[i].max, p->max);
        TEST_ASSERT_EQUAL_STRING(expected[i].unit, p->unit);
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_count_and_names);
    RUN_TEST(test_defaults_within_range);
    RUN_TEST(test_v1_values);
    RUN_TEST(test_mixer_default_table);
    RUN_TEST(test_mag_default_table);
    RUN_TEST(test_pid_default_table);
    RUN_TEST(test_pwm_range_default_table);
    RUN_TEST(test_led_default_table);
    RUN_TEST(test_imu_type_default_table);
    RUN_TEST(test_imu_mount_default_table);
    RUN_TEST(test_mode_activation_default_table);
    RUN_TEST(test_failsafe_default_table);
    return UNITY_END();
}
