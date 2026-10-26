#include "unity.h"
#include "param.h"
#include "param_defaults.h"

#include <limits.h>
#include <string.h>

static int s_logCount;

void fcLogPrintf(const char *fmt, ...)
{
    (void)fmt;
    s_logCount++;
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
}

void tearDown(void)
{
}

static int indexOf(const char *name)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);
        if (p != NULL && strcmp(p->name, name) == 0) {
            return i;
        }
    }
    return -1;
}

static void test_count_matches_defaults(void)
{
    TEST_ASSERT_EQUAL_INT(142, g_paramDefaultCount);
    TEST_ASSERT_EQUAL_INT(g_paramDefaultCount, paramCount());
    TEST_ASSERT_NOT_NULL(paramAt(0));
    TEST_ASSERT_NULL(paramAt(paramCount()));
    TEST_ASSERT_NULL(paramAt(-1));
}

static void test_names_unique(void)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *a = paramAt(i);
        TEST_ASSERT_NOT_NULL(a);
        TEST_ASSERT_NOT_NULL(a->name);
        TEST_ASSERT_TRUE(a->name[0] != '\0');
        for (int j = i + 1; j < paramCount(); ++j) {
            const paramDef_t *b = paramAt(j);
            TEST_ASSERT_NOT_NULL(b);
            TEST_ASSERT_TRUE(strcmp(a->name, b->name) != 0);
        }
    }
}

static void test_defaults_within_range(void)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);
        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_TRUE(p->defaultValue >= p->min);
        TEST_ASSERT_TRUE(p->defaultValue <= p->max);
    }
}

static void test_get_known_and_unknown(void)
{
    int32_t v = 0;

    TEST_ASSERT_TRUE(paramGet("att_kp", &v));
    TEST_ASSERT_EQUAL_INT32(32768, v);

    TEST_ASSERT_TRUE(paramGet("ATT_KP", &v));
    TEST_ASSERT_EQUAL_INT32(32768, v);

    v = -12345;
    TEST_ASSERT_FALSE(paramGet("no_such", &v));
    TEST_ASSERT_EQUAL_INT32(-12345, v);
}

static void test_set_normal(void)
{
    int32_t applied = 0;
    int32_t v = 0;

    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 1234, &applied));
    TEST_ASSERT_EQUAL_INT32(1234, applied);
    TEST_ASSERT_TRUE(paramGet("att_yaw_ref", &v));
    TEST_ASSERT_EQUAL_INT32(1234, v);
}

static void test_set_clamps_low(void)
{
    int32_t applied = 0;
    int32_t v = 0;

    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", -20000, &applied));
    TEST_ASSERT_EQUAL_INT32(-18000, applied);
    TEST_ASSERT_TRUE(paramGet("att_yaw_ref", &v));
    TEST_ASSERT_EQUAL_INT32(-18000, v);
}

static void test_set_clamps_high(void)
{
    int32_t applied = 0;
    int32_t v = 0;

    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 20000, &applied));
    TEST_ASSERT_EQUAL_INT32(18000, applied);
    TEST_ASSERT_TRUE(paramGet("att_yaw_ref", &v));
    TEST_ASSERT_EQUAL_INT32(18000, v);
}

static void test_set_unknown_leaves_applied(void)
{
    int32_t applied = 777;

    TEST_ASSERT_FALSE(paramSet("no_such", 1, &applied));
    TEST_ASSERT_EQUAL_INT32(777, applied);

    applied = 888;
    TEST_ASSERT_FALSE(paramSet("no_such", 1, NULL));
    TEST_ASSERT_EQUAL_INT32(888, applied);
}

static void test_defaults_restore(void)
{
    int32_t applied = 0;
    int32_t v = 0;

    TEST_ASSERT_TRUE(paramSet("att_accel_lpf", 123, &applied));
    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 99, &applied));

    TEST_ASSERT_TRUE(paramDefaults());

    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);
        int32_t live = 0;
        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_TRUE(paramGet(p->name, &live));
        TEST_ASSERT_EQUAL_INT32(p->defaultValue, live);
    }

    TEST_ASSERT_TRUE(paramGet("att_accel_lpf", &v));
    TEST_ASSERT_EQUAL_INT32(7282, v);
    TEST_ASSERT_TRUE(paramGet("att_yaw_ref", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
}

static void test_param_at_value_pointer_reflects_set(void)
{
    int32_t applied = 0;
    int index = indexOf("att_yaw_ref");
    TEST_ASSERT_TRUE(index >= 0);

    const paramDef_t *p = paramAt(index);
    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_NOT_NULL(p->value);
    TEST_ASSERT_EQUAL_STRING("att_yaw_ref", p->name);
    TEST_ASSERT_EQUAL_INT(PARAM_I32, p->type);
    TEST_ASSERT_EQUAL_INT32(-18000, p->min);
    TEST_ASSERT_EQUAL_INT32(18000, p->max);
    TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
    TEST_ASSERT_NOT_NULL(p->unit);

    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 4321, &applied));
    TEST_ASSERT_EQUAL_INT32(4321, *(const int32_t *)p->value);

    const paramDef_t *q15 = paramAt(indexOf("att_accel_lpf"));
    TEST_ASSERT_NOT_NULL(q15);
    TEST_ASSERT_EQUAL_INT(PARAM_Q15, q15->type);
    TEST_ASSERT_EQUAL_INT32(7282, *(const int32_t *)q15->value);
}

static void test_version_nonzero_and_stable(void)
{
    uint16_t v1 = paramVersion();
    uint16_t v2 = paramVersion();

    TEST_ASSERT_TRUE(v1 != 0);
    TEST_ASSERT_EQUAL_UINT16(v1, v2);
    TEST_ASSERT_EQUAL_UINT16(9, v1);
}

static void test_q15_clamps(void)
{
    int32_t applied = 0;
    int32_t v = 0;

    TEST_ASSERT_TRUE(paramSet("att_accel_lpf", -40000, &applied));
    TEST_ASSERT_EQUAL_INT32(-32768, applied);
    TEST_ASSERT_TRUE(paramGet("att_accel_lpf", &v));
    TEST_ASSERT_EQUAL_INT32(-32768, v);

    TEST_ASSERT_TRUE(paramSet("att_accel_lpf", 40000, &applied));
    TEST_ASSERT_EQUAL_INT32(32767, applied);
    TEST_ASSERT_TRUE(paramGet("att_accel_lpf", &v));
    TEST_ASSERT_EQUAL_INT32(32767, v);
}

static void test_q16_full_range(void)
{
    int32_t applied = 0;
    int32_t v = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", INT32_MIN, &applied));
    TEST_ASSERT_EQUAL_INT32(INT32_MIN, applied);
    TEST_ASSERT_TRUE(paramGet("att_kp", &v));
    TEST_ASSERT_EQUAL_INT32(INT32_MIN, v);

    TEST_ASSERT_TRUE(paramSet("att_kp", INT32_MAX, &applied));
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, applied);
    TEST_ASSERT_TRUE(paramGet("att_kp", &v));
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, v);
}

static void test_mag_parameter_defaults_and_clamps(void)
{
    int32_t v = 0;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramGet("mag_ofs_x", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("mag_scale_x", &v));
    TEST_ASSERT_EQUAL_INT32(32767, v);
    TEST_ASSERT_TRUE(paramGet("mag_axis_perm", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("mag_axis_sign", &v));
    TEST_ASSERT_EQUAL_INT32(4, v);

    TEST_ASSERT_TRUE(paramSet("mag_axis_perm", 9, &applied));
    TEST_ASSERT_EQUAL_INT32(5, applied);
    TEST_ASSERT_TRUE(paramSet("mag_scale_y", -1, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(paramSet("mag_ofs_z", 40000, &applied));
    TEST_ASSERT_EQUAL_INT32(32767, applied);
}

static void test_pid_parameter_roundtrip(void)
{
    int32_t applied = 0;
    int32_t v = 0;

    TEST_ASSERT_TRUE(paramGet("pid_roll_p", &v));
    TEST_ASSERT_EQUAL_INT32(3277, v);
    TEST_ASSERT_TRUE(paramGet("pid_pitch_i", &v));
    TEST_ASSERT_EQUAL_INT32(6554, v);
    TEST_ASSERT_TRUE(paramGet("pid_yaw_p", &v));
    TEST_ASSERT_EQUAL_INT32(19661, v);
    TEST_ASSERT_TRUE(paramGet("pid_yaw_ff", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);

    TEST_ASSERT_TRUE(paramSet("pid_roll_p", 12345, &applied));
    TEST_ASSERT_EQUAL_INT32(12345, applied);
    TEST_ASSERT_TRUE(paramGet("pid_roll_p", &v));
    TEST_ASSERT_EQUAL_INT32(12345, v);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("pid_roll_p", &v));
    TEST_ASSERT_EQUAL_INT32(3277, v);
}

static void test_pwm_range_parameters(void)
{
    int32_t v = 0;
    int32_t applied = 0;

    /*
     * The stored range is deliberately wider than the valid pulse range so the
     * PWM resolver, not paramSet(), is the authority on 500..2500 with
     * min < max.
     */
    TEST_ASSERT_TRUE(paramGet("pwm_min_us", &v));
    TEST_ASSERT_EQUAL_INT32(1000, v);
    TEST_ASSERT_TRUE(paramGet("pwm_max_us", &v));
    TEST_ASSERT_EQUAL_INT32(2000, v);

    TEST_ASSERT_TRUE(paramSet("pwm_min_us", 500, &applied));
    TEST_ASSERT_EQUAL_INT32(500, applied);
    TEST_ASSERT_TRUE(paramSet("pwm_max_us", 2500, &applied));
    TEST_ASSERT_EQUAL_INT32(2500, applied);

    TEST_ASSERT_TRUE(paramSet("pwm_min_us", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(paramSet("pwm_max_us", 2501, &applied));
    TEST_ASSERT_EQUAL_INT32(2501, applied);

    TEST_ASSERT_TRUE(paramSet("pwm_min_us", -5, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("pwm_min_us", &v));
    TEST_ASSERT_EQUAL_INT32(1000, v);
    TEST_ASSERT_TRUE(paramGet("pwm_max_us", &v));
    TEST_ASSERT_EQUAL_INT32(2000, v);
}

static void test_imu_type_parameter(void)
{
    int32_t v = -1;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramGet("imu_type", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);

    TEST_ASSERT_TRUE(paramSet("imu_type", 2, &applied));
    TEST_ASSERT_EQUAL_INT32(2, applied);
    TEST_ASSERT_TRUE(paramGet("imu_type", &v));
    TEST_ASSERT_EQUAL_INT32(2, v);

    TEST_ASSERT_TRUE(paramSet("imu_type", 9, &applied));
    TEST_ASSERT_EQUAL_INT32(3, applied);
    TEST_ASSERT_TRUE(paramSet("imu_type", -1, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("imu_type", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
}

static void test_imu_mount_parameters(void)
{
    int32_t v = -1;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramGet("imu_axis_perm", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("imu_axis_sign", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);

    TEST_ASSERT_TRUE(paramSet("imu_axis_perm", 3, &applied));
    TEST_ASSERT_EQUAL_INT32(3, applied);
    TEST_ASSERT_TRUE(paramSet("imu_axis_sign", 5, &applied));
    TEST_ASSERT_EQUAL_INT32(5, applied);
    TEST_ASSERT_TRUE(paramGet("imu_axis_perm", &v));
    TEST_ASSERT_EQUAL_INT32(3, v);

    TEST_ASSERT_TRUE(paramSet("imu_axis_perm", 9, &applied));
    TEST_ASSERT_EQUAL_INT32(5, applied);
    TEST_ASSERT_TRUE(paramSet("imu_axis_perm", -1, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(paramSet("imu_axis_sign", 9, &applied));
    TEST_ASSERT_EQUAL_INT32(7, applied);
    TEST_ASSERT_TRUE(paramSet("imu_axis_sign", -1, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("imu_axis_perm", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("imu_axis_sign", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
}

static void test_led_parameters(void)
{
    int32_t v = -1;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramGet("led_enable", &v));
    TEST_ASSERT_EQUAL_INT32(1, v);
    TEST_ASSERT_TRUE(paramGet("led_brightness", &v));
    TEST_ASSERT_EQUAL_INT32(64, v);

    TEST_ASSERT_TRUE(paramSet("led_enable", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(paramSet("led_enable", 2, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);

    TEST_ASSERT_TRUE(paramSet("led_brightness", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(paramSet("led_brightness", 300, &applied));
    TEST_ASSERT_EQUAL_INT32(255, applied);
    TEST_ASSERT_TRUE(paramSet("led_brightness", -1, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("led_brightness", &v));
    TEST_ASSERT_EQUAL_INT32(64, v);
}

static void test_mode_activation_parameters(void)
{
    int32_t v = 0;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramGet("mode_operator", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramSet("mode_operator", 2, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramSet("mode_operator", 1, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);

    TEST_ASSERT_TRUE(paramGet("mode_activation_1_box", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("mode_activation_1_aux", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("mode_activation_1_start", &v));
    TEST_ASSERT_EQUAL_INT32(24, v);
    TEST_ASSERT_TRUE(paramGet("mode_activation_1_end", &v));
    TEST_ASSERT_EQUAL_INT32(48, v);

    TEST_ASSERT_TRUE(paramGet("mode_activation_2_box", &v));
    TEST_ASSERT_EQUAL_INT32(255, v);
    TEST_ASSERT_TRUE(paramGet("mode_activation_2_aux", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("mode_activation_2_start", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("mode_activation_2_end", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);

    TEST_ASSERT_TRUE(paramGet("mode_activation_3_box", &v));
    TEST_ASSERT_EQUAL_INT32(255, v);
    TEST_ASSERT_TRUE(paramGet("mode_activation_4_box", &v));
    TEST_ASSERT_EQUAL_INT32(255, v);
    TEST_ASSERT_TRUE(paramGet("mode_activation_5_box", &v));
    TEST_ASSERT_EQUAL_INT32(255, v);

    TEST_ASSERT_TRUE(paramSet("mode_activation_1_box", 300, &applied));
    TEST_ASSERT_EQUAL_INT32(255, applied);
    TEST_ASSERT_TRUE(paramSet("mode_activation_1_aux", 12, &applied));
    TEST_ASSERT_EQUAL_INT32(11, applied);
    TEST_ASSERT_TRUE(paramSet("mode_activation_1_start", 49, &applied));
    TEST_ASSERT_EQUAL_INT32(48, applied);
    TEST_ASSERT_TRUE(paramSet("mode_activation_1_end", 49, &applied));
    TEST_ASSERT_EQUAL_INT32(48, applied);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("mode_activation_1_box", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("mode_activation_1_start", &v));
    TEST_ASSERT_EQUAL_INT32(24, v);
}

static void test_channel_resolve_falls_back(void)
{
    TEST_ASSERT_EQUAL_UINT8(1, paramChannelResolve(1, 5));
    TEST_ASSERT_EQUAL_UINT8(16, paramChannelResolve(16, 5));
    TEST_ASSERT_EQUAL_UINT8(5, paramChannelResolve(0, 5));
    TEST_ASSERT_EQUAL_UINT8(5, paramChannelResolve(17, 5));
    TEST_ASSERT_EQUAL_UINT8(7, paramChannelResolve(-3, 7));
}

static void test_missing_channel_param_uses_fallback(void)
{
    uint8_t channel = 0;

    TEST_ASSERT_FALSE(paramGetChannel("no_such_channel", 9, &channel));
    TEST_ASSERT_EQUAL_UINT8(9, channel);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_count_matches_defaults);
    RUN_TEST(test_names_unique);
    RUN_TEST(test_defaults_within_range);
    RUN_TEST(test_get_known_and_unknown);
    RUN_TEST(test_set_normal);
    RUN_TEST(test_set_clamps_low);
    RUN_TEST(test_set_clamps_high);
    RUN_TEST(test_set_unknown_leaves_applied);
    RUN_TEST(test_defaults_restore);
    RUN_TEST(test_param_at_value_pointer_reflects_set);
    RUN_TEST(test_version_nonzero_and_stable);
    RUN_TEST(test_q15_clamps);
    RUN_TEST(test_q16_full_range);
    RUN_TEST(test_mag_parameter_defaults_and_clamps);
    RUN_TEST(test_pid_parameter_roundtrip);
    RUN_TEST(test_pwm_range_parameters);
    RUN_TEST(test_led_parameters);
    RUN_TEST(test_imu_type_parameter);
    RUN_TEST(test_imu_mount_parameters);
    RUN_TEST(test_mode_activation_parameters);
    RUN_TEST(test_channel_resolve_falls_back);
    RUN_TEST(test_missing_channel_param_uses_fallback);
    return UNITY_END();
}
