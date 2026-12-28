#include "unity.h"
#include "param.h"
#include "param_defaults.h"

#include <limits.h>
#include <stdio.h>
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

/* The parameter table is append-only: 9 mix_*_condition entries were appended
 * after these, so positional anchors are not stable. Look names up instead. */
static const paramDef_t *lookupParam(const char *name)
{
    for (uint16_t i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);
        if (def != NULL && strcmp(def->name, name) == 0) {
            return def;
        }
    }
    return NULL;
}

static void test_count_matches_defaults(void)
{
    TEST_ASSERT_GREATER_THAN_INT(0, g_paramDefaultCount);
    TEST_ASSERT_EQUAL_INT(g_paramDefaultCount, paramCount());
    TEST_ASSERT_EQUAL_INT(387, paramCount());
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
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, v);

    TEST_ASSERT_TRUE(paramGet("ATT_KP", &v));
    TEST_ASSERT_EQUAL_INT32(13107, v);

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
    TEST_ASSERT_EQUAL_UINT16(18, v1);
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

    TEST_ASSERT_TRUE(paramGet("magzero_x", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &v));
    TEST_ASSERT_EQUAL_INT32(1024, v);
    TEST_ASSERT_TRUE(paramGet("mag_declination", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_FALSE(paramGet("mag_ofs_x", &v)); /* historical name check */
    TEST_ASSERT_FALSE(paramGet("mag_scale_x", &v)); /* historical name check */
    TEST_ASSERT_FALSE(paramGet("mag_axis_perm", &v));
    TEST_ASSERT_FALSE(paramGet("mag_axis_sign", &v));

    TEST_ASSERT_TRUE(paramSet("maggain_y", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramSet("maggain_z", 40000, &applied));
    TEST_ASSERT_EQUAL_INT32(32767, applied);
    TEST_ASSERT_TRUE(paramSet("mag_declination", 20000, &applied));
    TEST_ASSERT_EQUAL_INT32(18000, applied);
    TEST_ASSERT_TRUE(paramSet("mag_declination", -20000, &applied));
    TEST_ASSERT_EQUAL_INT32(-18000, applied);
    TEST_ASSERT_TRUE(paramSet("magzero_z", 40000, &applied));
    TEST_ASSERT_EQUAL_INT32(32767, applied);
    TEST_ASSERT_TRUE(paramSet("magzero_z", -40000, &applied));
    TEST_ASSERT_EQUAL_INT32(-32768, applied);
}

static void test_t8_mag_surface_is_i16_only(void)
{
    int magRows = 0;
    int32_t value = 0;
    int32_t applied = 0;

    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);

        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_NOT_NULL(p->name);
        if (strncmp(p->name, "magzero_", 8) == 0 ||
            strncmp(p->name, "maggain_", 8) == 0) {
            ++magRows;
            TEST_ASSERT_EQUAL_INT(PARAM_I16, p->type);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        }
        TEST_ASSERT_TRUE(strncmp(p->name, "mag_scale_", 10) != 0); /* historical name check */
        TEST_ASSERT_TRUE(strncmp(p->name, "mag_ofs_", 8) != 0); /* historical name check */
    }
    TEST_ASSERT_EQUAL_INT(6, magRows);

    TEST_ASSERT_TRUE(paramSet("magzero_x", -1234, &applied));
    TEST_ASSERT_EQUAL_INT32(-1234, applied);
    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(-1234, value);

    TEST_ASSERT_TRUE(paramSetFromStorage("magzero_x", -4321));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(-4321, value);
    TEST_ASSERT_TRUE(paramSetFromStorage("magzero_x", -40000));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(-32768, value);

    TEST_ASSERT_FALSE(paramSetU32Bits("magzero_x", 1u));
    TEST_ASSERT_TRUE(paramSetU32Bits("feature_mask", 1u));
}

static void test_pid_parameter_roundtrip(void)
{
    int32_t applied = 0;
    int32_t v = 0;

    TEST_ASSERT_TRUE(paramGet("mc_p_roll", &v));
    TEST_ASSERT_EQUAL_INT32(40, v);
    TEST_ASSERT_TRUE(paramGet("mc_i_pitch", &v));
    TEST_ASSERT_EQUAL_INT32(30, v);
    TEST_ASSERT_TRUE(paramGet("fw_p_yaw", &v));
    TEST_ASSERT_EQUAL_INT32(6, v);
    TEST_ASSERT_TRUE(paramGet("fw_ff_yaw", &v));
    TEST_ASSERT_EQUAL_INT32(60, v);

    TEST_ASSERT_TRUE(paramSet("mc_p_roll", 123, &applied));
    TEST_ASSERT_EQUAL_INT32(123, applied);
    TEST_ASSERT_TRUE(paramGet("mc_p_roll", &v));
    TEST_ASSERT_EQUAL_INT32(123, v);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("mc_p_roll", &v));
    TEST_ASSERT_EQUAL_INT32(40, v);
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

static void test_battery_parameters(void)
{
    int32_t v = 0;
    int32_t applied = 0;

    TEST_ASSERT_EQUAL_INT(PARAM_U8, paramAt(indexOf("vbat_meter_type"))->type);
    TEST_ASSERT_EQUAL_INT(PARAM_U16, paramAt(indexOf("vbat_scale"))->type);
    TEST_ASSERT_EQUAL_INT(PARAM_U32,
                          paramAt(indexOf("battery_capacity"))->type);
    TEST_ASSERT_EQUAL_INT(PARAM_I32,
                          paramAt(indexOf("current_meter_scale"))->type);

    TEST_ASSERT_TRUE(paramGet("vbat_scale", &v));
    TEST_ASSERT_EQUAL_INT32(1076, v);
    TEST_ASSERT_TRUE(paramSet("vbat_scale", 65535, &applied));
    TEST_ASSERT_EQUAL_INT32(65535, applied);
    TEST_ASSERT_TRUE(paramSet("vbat_scale", -1, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);

    TEST_ASSERT_TRUE(paramSet("bat_cells", 99, &applied));
    TEST_ASSERT_EQUAL_INT32(12, applied);
    TEST_ASSERT_TRUE(paramSet("current_meter_scale", -20000, &applied));
    TEST_ASSERT_EQUAL_INT32(-10000, applied);
    TEST_ASSERT_TRUE(paramSet("current_meter_offset", 40000, &applied));
    TEST_ASSERT_EQUAL_INT32(32767, applied);

    TEST_ASSERT_EQUAL_INT(PARAM_U8, paramAt(indexOf("vbat_adc_channel"))->type);
    TEST_ASSERT_EQUAL_INT(PARAM_U8,
                          paramAt(indexOf("current_adc_channel"))->type);
    TEST_ASSERT_TRUE(paramGet("vbat_adc_channel", &v));
    TEST_ASSERT_EQUAL_INT32(1, v);
    TEST_ASSERT_TRUE(paramGet("current_adc_channel", &v));
    TEST_ASSERT_EQUAL_INT32(2, v);
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 9, &applied));
    TEST_ASSERT_EQUAL_INT32(2, applied);

    {
        const paramEnum_t *voltage = paramEnumByName("vbat_meter_type");
        const paramEnum_t *current = paramEnumByName("current_meter_type");
        const paramEnum_t *source = paramEnumByName("bat_voltage_src");

        TEST_ASSERT_NOT_NULL(voltage);
        TEST_ASSERT_EQUAL_UINT16(3, voltage->count);
        TEST_ASSERT_EQUAL_STRING("NONE", paramEnumValueName(voltage, 0));
        TEST_ASSERT_EQUAL_STRING("ADC", paramEnumValueName(voltage, 1));
        TEST_ASSERT_EQUAL_STRING("ESC", paramEnumValueName(voltage, 2));

        TEST_ASSERT_NOT_NULL(current);
        TEST_ASSERT_EQUAL_UINT16(6, current->count);
        TEST_ASSERT_EQUAL_STRING("NONE", paramEnumValueName(current, 0));
        TEST_ASSERT_EQUAL_STRING("ADC", paramEnumValueName(current, 1));
        TEST_ASSERT_EQUAL_STRING("VIRTUAL", paramEnumValueName(current, 2));
        TEST_ASSERT_EQUAL_STRING("FAKE", paramEnumValueName(current, 3));
        TEST_ASSERT_EQUAL_STRING("ESC", paramEnumValueName(current, 4));
        TEST_ASSERT_EQUAL_STRING("HALL_ADC", paramEnumValueName(current, 5));

        TEST_ASSERT_NOT_NULL(source);
        TEST_ASSERT_EQUAL_UINT16(2, source->count);
        TEST_ASSERT_EQUAL_STRING("RAW", paramEnumValueName(source, 0));
        TEST_ASSERT_EQUAL_STRING("SAG_COMP", paramEnumValueName(source, 1));
    }

    TEST_ASSERT_TRUE(paramSet("battery_capacity", -5, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(paramSet("battery_capacity", 2147483647, &applied));
    TEST_ASSERT_EQUAL_INT32(2147483647, applied);
    TEST_ASSERT_TRUE(paramSet("vbat_cell_detect_voltage", 99, &applied));
    TEST_ASSERT_EQUAL_INT32(100, applied);
    TEST_ASSERT_TRUE(paramSet("vbat_cell_detect_voltage", 501, &applied));
    TEST_ASSERT_EQUAL_INT32(500, applied);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("vbat_cell_detect_voltage", &v));
    TEST_ASSERT_EQUAL_INT32(425, v);
}

static void test_rx_display_parameters(void)
{
    int32_t v = 0;
    int32_t applied = 0;

    TEST_ASSERT_EQUAL_INT(PARAM_U8, paramAt(indexOf("rssi_channel"))->type);
    TEST_ASSERT_EQUAL_INT(PARAM_U16,
                          paramAt(indexOf("failsafe_throttle"))->type);

    TEST_ASSERT_TRUE(paramGet("rssi_channel", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramSet("rssi_channel", 18, &applied));
    TEST_ASSERT_EQUAL_INT32(18, applied);
    TEST_ASSERT_TRUE(paramSet("rssi_channel", 19, &applied));
    TEST_ASSERT_EQUAL_INT32(18, applied);
    TEST_ASSERT_TRUE(paramSet("rssi_channel", -1, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);

    TEST_ASSERT_TRUE(paramGet("failsafe_throttle", &v));
    TEST_ASSERT_EQUAL_INT32(1000, v);
    TEST_ASSERT_TRUE(paramSet("failsafe_throttle", 999, &applied));
    TEST_ASSERT_EQUAL_INT32(1000, applied);
    TEST_ASSERT_TRUE(paramSet("failsafe_throttle", 2001, &applied));
    TEST_ASSERT_EQUAL_INT32(2000, applied);
    TEST_ASSERT_TRUE(paramSet("failsafe_throttle", 1500, &applied));
    TEST_ASSERT_EQUAL_INT32(1500, applied);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("failsafe_throttle", &v));
    TEST_ASSERT_EQUAL_INT32(1000, v);
}

static void test_gyro_notch_parameters(void)
{
    int32_t v = -1;
    int32_t applied = 0;

    TEST_ASSERT_EQUAL_INT(PARAM_U8,
                          paramAt(indexOf("dynamic_gyro_notch_enabled"))->type);
    TEST_ASSERT_EQUAL_INT(PARAM_U16,
                          paramAt(indexOf("dynamic_gyro_notch_q"))->type);
    TEST_ASSERT_EQUAL_INT(PARAM_U16,
                          paramAt(indexOf("dynamic_gyro_notch_min_hz"))->type);
    TEST_ASSERT_EQUAL_INT(PARAM_U8,
                          paramAt(indexOf("dynamic_gyro_notch_mode"))->type);
    TEST_ASSERT_EQUAL_INT(PARAM_U16,
                          paramAt(indexOf("dynamic_gyro_notch_3d_q"))->type);

    TEST_ASSERT_TRUE(paramGet("dynamic_gyro_notch_enabled", &v));
    TEST_ASSERT_EQUAL_INT32(1, v);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_enabled", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_enabled", 2, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);

    TEST_ASSERT_TRUE(paramGet("dynamic_gyro_notch_q", &v));
    TEST_ASSERT_EQUAL_INT32(120, v);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_q", 1, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_q", 1001, &applied));
    TEST_ASSERT_EQUAL_INT32(1000, applied);

    TEST_ASSERT_TRUE(paramGet("dynamic_gyro_notch_min_hz", &v));
    TEST_ASSERT_EQUAL_INT32(50, v);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_min_hz", 29, &applied));
    TEST_ASSERT_EQUAL_INT32(30, applied);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_min_hz", 251, &applied));
    TEST_ASSERT_EQUAL_INT32(250, applied);

    TEST_ASSERT_TRUE(paramGet("dynamic_gyro_notch_mode", &v));
    TEST_ASSERT_EQUAL_INT32(0, v);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_mode", 7, &applied));
    TEST_ASSERT_EQUAL_INT32(7, applied);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_mode", 8, &applied));
    TEST_ASSERT_EQUAL_INT32(7, applied);

    TEST_ASSERT_TRUE(paramGet("dynamic_gyro_notch_3d_q", &v));
    TEST_ASSERT_EQUAL_INT32(200, v);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_3d_q", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_3d_q", 2000, &applied));
    TEST_ASSERT_EQUAL_INT32(1000, applied);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("dynamic_gyro_notch_q", &v));
    TEST_ASSERT_EQUAL_INT32(120, v);
}

static void test_param_change_count(void)
{
    uint32_t before = paramChangeCount();
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 1234, &applied));
    TEST_ASSERT_TRUE(paramChangeCount() > before);

    before = paramChangeCount();
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramChangeCount() > before);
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

static void test_enum_metadata_present_and_dense(void)
{
    static const char *const functionNames[] = {
        "NONE", "MSP", "SERIAL_RX", "IBUS_MASTER", "GNSS", "ESC_SENSOR",
        "SBUS_OUTPUT", "TELEMETRY_IBUS",
    };
    static const char *const providerNames[] = {
        "CRSF", "IBUS", "SBUS", "JETIEXBUS",
    };
    static const char *const functionParams[] = {
        "serial_port_0_function",
        "serial_port_1_function",
        "serial_port_2_function",
        "serial_port_3_function",
    };

    for (size_t i = 0; i < sizeof(functionParams) / sizeof(functionParams[0]);
         ++i) {
        const paramEnum_t *enums = paramEnumByName(functionParams[i]);

        TEST_ASSERT_NOT_NULL(enums);
        TEST_ASSERT_EQUAL_UINT16(8, enums->count);
        TEST_ASSERT_EQUAL_PTR(enums, paramAt(indexOf(functionParams[i]))->enumTable);
        for (uint16_t v = 0; v < enums->count; ++v) {
            TEST_ASSERT_EQUAL_STRING(functionNames[v],
                                     paramEnumValueName(enums, (int32_t)v));
        }
    }

    const paramEnum_t *provider = paramEnumByName("serialrx_provider");
    TEST_ASSERT_NOT_NULL(provider);
    TEST_ASSERT_EQUAL_UINT16(4, provider->count);
    for (uint16_t v = 0; v < provider->count; ++v) {
        TEST_ASSERT_EQUAL_STRING(providerNames[v],
                                 paramEnumValueName(provider, (int32_t)v));
    }

    /* Numeric entries keep their stored bounds and report no lookup table. */
    TEST_ASSERT_NULL(paramEnumByName("att_kp"));
    TEST_ASSERT_NULL(paramAt(indexOf("serial_port_0_baud"))->enumTable);
    TEST_ASSERT_NULL(paramAt(indexOf("serialrx_uart"))->enumTable);
}

static void test_enum_lookup_missing_or_out_of_range(void)
{
    const paramEnum_t *enums = paramEnumByName("serialrx_provider");

    TEST_ASSERT_NOT_NULL(enums);
    TEST_ASSERT_NULL(paramEnumByName("no_such_param"));
    TEST_ASSERT_NULL(paramEnumByName(NULL));
    TEST_ASSERT_NULL(paramEnumValueName(NULL, 0));
    TEST_ASSERT_NULL(paramEnumValueName(enums, -1));
    TEST_ASSERT_NULL(paramEnumValueName(enums, (int32_t)enums->count));
    TEST_ASSERT_EQUAL_STRING("JETIEXBUS",
                             paramEnumValueName(enums, (int32_t)enums->count - 1));
}

static void test_sensor_enum_tables_bound(void)
{
    static const struct {
        const char *name;
        uint16_t    count;
        const char *first;
        const char *last;
    } specs[] = {
        {"acc_hardware", 13, "NONE", "FAKE"},
        {"baro_hardware", 13, "NONE", "FAKE"},
        {"mag_hardware", 16, "NONE", "FAKE"},
        {"pitot_hardware", 8, "NONE", "DLVR-L10D"},
        {"rangefinder_hardware", 12, "NONE", "NRA"},
        {"opflow_hardware", 4, "NONE", "FAKE"},
        {"i2c_speed", 4, "400KHZ", "200KHZ"},
    };

    for (size_t i = 0; i < sizeof(specs) / sizeof(specs[0]); ++i) {
        const paramEnum_t *enums = paramEnumByName(specs[i].name);
        int index = indexOf(specs[i].name);

        TEST_ASSERT_TRUE(index >= 0);
        TEST_ASSERT_NOT_NULL(enums);
        TEST_ASSERT_EQUAL_PTR(enums, paramAt(index)->enumTable);
        TEST_ASSERT_EQUAL_UINT16(specs[i].count, enums->count);
        TEST_ASSERT_EQUAL_STRING(specs[i].first, paramEnumValueName(enums, 0));
        TEST_ASSERT_EQUAL_STRING(specs[i].last,
                                 paramEnumValueName(enums,
                                                    (int32_t)enums->count - 1));
        TEST_ASSERT_NULL(paramEnumValueName(enums, -1));
        TEST_ASSERT_NULL(paramEnumValueName(enums, (int32_t)enums->count));
    }

    TEST_ASSERT_NULL(paramEnumByName("no_such_sensor_enum"));
}

static void assertEnumNames(const char *param, const char *const *names,
                            uint16_t count)
{
    const paramEnum_t *enums = paramEnumByName(param);

    TEST_ASSERT_NOT_NULL(enums);
    TEST_ASSERT_EQUAL_UINT16(count, enums->count);
    for (uint16_t v = 0; v < count; ++v) {
        TEST_ASSERT_EQUAL_STRING(names[v], paramEnumValueName(enums, (int32_t)v));
    }
}

static void test_sensor_enum_names_match_inav(void)
{
    static const char *const acc[] = {
        "NONE", "AUTO", "MPU6000", "MPU6500", "MPU9250", "BMI160", "ICM20689",
        "BMI088", "ICM42605", "BMI270", "LSM6DXX", "MPU6050", "FAKE",
    };
    static const char *const baro[] = {
        "NONE", "AUTO", "BMP085", "MS5611", "BMP280", "MS5607", "LPS25H",
        "SPL06", "BMP388", "DPS310", "B2SMPB", "MSP", "FAKE",
    };
    static const char *const mag[] = {
        "NONE", "AUTO", "HMC5883", "AK8975", "MAG3110", "AK8963", "IST8310",
        "QMC5883", "MPU9250", "IST8308", "LIS3MDL", "MSP", "RM3100", "VCM5883",
        "MLX90393", "FAKE",
    };
    static const char *const pitot[] = {
        "NONE", "AUTO", "MS4525", "ADC", "VIRTUAL", "FAKE", "MSP",
        "DLVR-L10D",
    };
    static const char *const rangefinder[] = {
        "NONE", "SRF10", "VL53L0X", "MSP", "BENEWAKE", "VL53L1X", "US42",
        "TOF10120_I2C", "FAKE", "TERARANGER_EVO", "USD1_V0", "NRA",
    };
    static const char *const opflow[] = {"NONE", "CXOF", "MSP", "FAKE"};
    static const char *const i2cSpeed[] = {
        "400KHZ", "800KHZ", "100KHZ", "200KHZ",
    };

    assertEnumNames("acc_hardware", acc,
                    (uint16_t)(sizeof(acc) / sizeof(acc[0])));
    assertEnumNames("baro_hardware", baro,
                    (uint16_t)(sizeof(baro) / sizeof(baro[0])));
    assertEnumNames("mag_hardware", mag,
                    (uint16_t)(sizeof(mag) / sizeof(mag[0])));
    assertEnumNames("pitot_hardware", pitot,
                    (uint16_t)(sizeof(pitot) / sizeof(pitot[0])));
    assertEnumNames("rangefinder_hardware", rangefinder,
                    (uint16_t)(sizeof(rangefinder) / sizeof(rangefinder[0])));
    assertEnumNames("opflow_hardware", opflow,
                    (uint16_t)(sizeof(opflow) / sizeof(opflow[0])));
    assertEnumNames("i2c_speed", i2cSpeed,
                    (uint16_t)(sizeof(i2cSpeed) / sizeof(i2cSpeed[0])));
}

static void test_dynamic_notch_mode_enum(void)
{
    static const char *const modes[] = {
        "2D", "3D_R", "3D_P", "3D_Y", "3D_RP", "3D_RY", "3D_PY", "3D",
    };

    assertEnumNames("dynamic_gyro_notch_mode", modes,
                    (uint16_t)(sizeof(modes) / sizeof(modes[0])));
}

static void test_advanced_tuning_select_enum_tables(void)
{
    static const char *const userControlMode[] = { "ATTI", "CRUISE" };
    static const char *const altHoldThrottle[] = {
        "STICK", "MID_STICK", "HOVER",
    };
    static const char *const trackbackMode[] = { "OFF", "ON", "FS" };
    static const char *const safehomeUsage[] = { "OFF", "RTH", "RTH_FS" };
    static const char *const overridesMotorStop[] = {
        "OFF_ALWAYS", "OFF", "AUTO_ONLY", "ALL_NAV",
    };
    static const char *const turnSmoothing[] = { "OFF", "ON", "ON-CUT" };
    static const char *const missionRestart[] = {
        "START", "RESUME", "SWITCH",
    };

    assertEnumNames("nav_user_control_mode", userControlMode,
                    (uint16_t)(sizeof(userControlMode)
                               / sizeof(userControlMode[0])));
    assertEnumNames("nav_mc_althold_throttle", altHoldThrottle,
                    (uint16_t)(sizeof(altHoldThrottle)
                               / sizeof(altHoldThrottle[0])));
    assertEnumNames("nav_rth_trackback_mode", trackbackMode,
                    (uint16_t)(sizeof(trackbackMode)
                               / sizeof(trackbackMode[0])));
    assertEnumNames("safehome_usage_mode", safehomeUsage,
                    (uint16_t)(sizeof(safehomeUsage)
                               / sizeof(safehomeUsage[0])));
    assertEnumNames("nav_overrides_motor_stop", overridesMotorStop,
                    (uint16_t)(sizeof(overridesMotorStop)
                               / sizeof(overridesMotorStop[0])));
    assertEnumNames("nav_fw_wp_turn_smoothing", turnSmoothing,
                    (uint16_t)(sizeof(turnSmoothing)
                               / sizeof(turnSmoothing[0])));
    assertEnumNames("nav_wp_mission_restart", missionRestart,
                    (uint16_t)(sizeof(missionRestart)
                               / sizeof(missionRestart[0])));
}

static void test_advanced_tuning_bool_enum_tables(void)
{
    static const char *const bools[] = {
        "nav_fw_allow_manual_thr_increase",
        "nav_fw_soaring_motor_stop",
        "nav_mc_wp_slowdown",
        "nav_rth_climb_ignore_emerg",
        "nav_rth_tail_first",
        "nav_wp_load_on_boot",
    };
    static const char *const offOn[] = { "OFF", "ON" };

    for (size_t i = 0; i < sizeof(bools) / sizeof(bools[0]); ++i) {
        assertEnumNames(bools[i], offOn,
                        (uint16_t)(sizeof(offOn) / sizeof(offOn[0])));
    }
}

static void test_capacity_has_headroom(void)
{
    TEST_ASSERT_EQUAL_INT(400, paramCapacity());
    TEST_ASSERT_TRUE(paramCount() < paramCapacity());
    TEST_ASSERT_TRUE(paramCount() <= 400);
}

static void test_rx2_parameters_appended(void)
{
    /* was paramAt(paramCount()-7): 9 mix_*_condition params now follow the rx2 block */
    const paramDef_t *receiver = lookupParam("receiver2_type");
    /* was paramAt(paramCount()-6): positional anchor shifted by the 9 appended mix params */
    const paramDef_t *provider = lookupParam("serialrx_provider_rx2");
    /* was paramAt(paramCount()-5): positional anchor shifted by the 9 appended mix params */
    const paramDef_t *failsafe = lookupParam("failsafe_channel_rx2");
    const paramEnum_t *receiverEnum;
    const paramEnum_t *providerEnum;
    const paramEnum_t *primaryEnum;
    int32_t applied = 0;
    int32_t value = -1;

    TEST_ASSERT_NOT_NULL(receiver);
    TEST_ASSERT_NOT_NULL(provider);
    TEST_ASSERT_NOT_NULL(failsafe);
    TEST_ASSERT_EQUAL_STRING("receiver2_type", receiver->name);
    TEST_ASSERT_EQUAL_STRING("serialrx_provider_rx2", provider->name);
    TEST_ASSERT_EQUAL_STRING("failsafe_channel_rx2", failsafe->name);

    TEST_ASSERT_EQUAL_INT(PARAM_U8, receiver->type);
    TEST_ASSERT_EQUAL_INT32(0, receiver->defaultValue);
    TEST_ASSERT_EQUAL_INT32(3, receiver->max);
    TEST_ASSERT_EQUAL_INT(PARAM_U8, provider->type);
    TEST_ASSERT_EQUAL_INT32(0, provider->defaultValue);
    TEST_ASSERT_EQUAL_INT(PARAM_U8, failsafe->type);
    TEST_ASSERT_EQUAL_INT32(0, failsafe->defaultValue);
    TEST_ASSERT_EQUAL_INT32(16, failsafe->max);

    receiverEnum = paramEnumByName("receiver2_type");
    TEST_ASSERT_NOT_NULL(receiverEnum);
    TEST_ASSERT_EQUAL_UINT16(4, receiverEnum->count);
    TEST_ASSERT_EQUAL_STRING("NONE", paramEnumValueName(receiverEnum, 0));
    TEST_ASSERT_EQUAL_STRING("SERIAL", paramEnumValueName(receiverEnum, 1));
    TEST_ASSERT_EQUAL_STRING("MSP", paramEnumValueName(receiverEnum, 2));
    TEST_ASSERT_EQUAL_STRING("SIM (SITL)", paramEnumValueName(receiverEnum, 3));

    providerEnum = paramEnumByName("serialrx_provider_rx2");
    primaryEnum = paramEnumByName("serialrx_provider");
    TEST_ASSERT_NOT_NULL(providerEnum);
    TEST_ASSERT_NOT_NULL(primaryEnum);
    TEST_ASSERT_EQUAL_UINT16(primaryEnum->count, providerEnum->count);
    for (int32_t i = 0; i < (int32_t)primaryEnum->count; ++i) {
        TEST_ASSERT_EQUAL_STRING(paramEnumValueName(primaryEnum, i),
                                 paramEnumValueName(providerEnum, i));
    }

    TEST_ASSERT_TRUE(paramSet("failsafe_channel_rx2", 99, &applied));
    TEST_ASSERT_EQUAL_INT32(16, applied);
    TEST_ASSERT_TRUE(paramGet("failsafe_channel_rx2", &value));
    TEST_ASSERT_EQUAL_INT32(16, value);
}

static void test_failsafe_window_parameters(void)
{
    static const struct {
        const char *name;
        paramType_t type;
        int32_t max;
        const char *unit;
    } expected[] = {
        { "failsafe_channel",  PARAM_U8,  16,   "-" },
        { "failsafe_min",      PARAM_U16, 2250, "us" },
        { "failsafe_max",      PARAM_U16, 2250, "us" },
        { "failsafe_min_rx2",  PARAM_U16, 2250, "us" },
        { "failsafe_max_rx2",  PARAM_U16, 2250, "us" },
    };
    int32_t applied = 0;
    int32_t value = -1;

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        const paramDef_t *def = lookupParam(expected[i].name);

        TEST_ASSERT_NOT_NULL(def);
        TEST_ASSERT_EQUAL_STRING(expected[i].name, def->name);
        TEST_ASSERT_EQUAL_INT(expected[i].type, def->type);
        TEST_ASSERT_EQUAL_INT32(0, def->defaultValue);
        TEST_ASSERT_EQUAL_INT32(0, def->min);
        TEST_ASSERT_EQUAL_INT32(expected[i].max, def->max);
        TEST_ASSERT_EQUAL_STRING(expected[i].unit, def->unit);
    }

    TEST_ASSERT_TRUE(paramSet("failsafe_channel", 99, &applied));
    TEST_ASSERT_EQUAL_INT32(16, applied);
    TEST_ASSERT_TRUE(paramGet("failsafe_channel", &value));
    TEST_ASSERT_EQUAL_INT32(16, value);

    TEST_ASSERT_TRUE(paramSet("failsafe_min", 3000, &applied));
    TEST_ASSERT_EQUAL_INT32(2250, applied);
    TEST_ASSERT_TRUE(paramSet("failsafe_max_rx2", 1000, &applied));
    TEST_ASSERT_EQUAL_INT32(1000, applied);
    TEST_ASSERT_TRUE(paramGet("failsafe_max_rx2", &value));
    TEST_ASSERT_EQUAL_INT32(1000, value);
}

static void test_receiver_type_parameter_appended(void)
{
    /* was paramAt(paramCount()-1): 9 mix_*_condition params now come after receiver_type */
    const paramDef_t *type = lookupParam("receiver_type");
    const paramEnum_t *enums = paramEnumByName("receiver_type");
    int32_t value = -1;

    TEST_ASSERT_NOT_NULL(type);
    TEST_ASSERT_EQUAL_STRING("receiver_type", type->name);
    TEST_ASSERT_EQUAL_INT(PARAM_U8, type->type);
    TEST_ASSERT_EQUAL_INT32(0, type->min);
    TEST_ASSERT_EQUAL_INT32(3, type->max);
    TEST_ASSERT_TRUE(type->defaultValue >= type->min);
    TEST_ASSERT_TRUE(type->defaultValue <= type->max);
    TEST_ASSERT_NOT_NULL(enums);
    TEST_ASSERT_EQUAL_UINT16(4, enums->count);
    TEST_ASSERT_EQUAL_STRING("NONE", paramEnumValueName(enums, 0));
    TEST_ASSERT_EQUAL_STRING("SERIAL", paramEnumValueName(enums, 1));
    TEST_ASSERT_EQUAL_STRING("MSP", paramEnumValueName(enums, 2));
    TEST_ASSERT_EQUAL_STRING("SIM (SITL)", paramEnumValueName(enums, 3));
    TEST_ASSERT_TRUE(paramGet("receiver_type", &value));
    TEST_ASSERT_EQUAL_INT32(type->defaultValue, value);
}

static void test_feature_parameters_appended(void)
{
    /* was paramAt(paramCount()-4): 9 mix_*_condition params now follow the feature block */
    const paramDef_t *beeper = lookupParam("feature_beeper");
    /* was paramAt(paramCount()-3): positional anchor shifted by the 9 appended mix params */
    const paramDef_t *statusLed = lookupParam("feature_status_led");
    /* was paramAt(paramCount()-2): positional anchor shifted by the 9 appended mix params */
    const paramDef_t *pin = lookupParam("beeper_pin");
    const paramEnum_t *beeperEnum;
    const paramEnum_t *statusLedEnum;
    int32_t applied = 0;
    int32_t value = -1;

    TEST_ASSERT_NOT_NULL(beeper);
    TEST_ASSERT_NOT_NULL(statusLed);
    TEST_ASSERT_NOT_NULL(pin);
    TEST_ASSERT_EQUAL_STRING("feature_beeper", beeper->name);
    TEST_ASSERT_EQUAL_STRING("feature_status_led", statusLed->name);
    TEST_ASSERT_EQUAL_STRING("beeper_pin", pin->name);

    TEST_ASSERT_EQUAL_INT(PARAM_U8, beeper->type);
    TEST_ASSERT_EQUAL_INT32(0, beeper->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, beeper->min);
    TEST_ASSERT_EQUAL_INT32(1, beeper->max);
    TEST_ASSERT_EQUAL_INT(PARAM_U8, statusLed->type);
    TEST_ASSERT_EQUAL_INT32(1, statusLed->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, statusLed->min);
    TEST_ASSERT_EQUAL_INT32(1, statusLed->max);
    TEST_ASSERT_EQUAL_INT(PARAM_U8, pin->type);
    TEST_ASSERT_EQUAL_INT32(255, pin->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, pin->min);
    TEST_ASSERT_EQUAL_INT32(255, pin->max);

    beeperEnum = paramEnumByName("feature_beeper");
    statusLedEnum = paramEnumByName("feature_status_led");
    TEST_ASSERT_NOT_NULL(beeperEnum);
    TEST_ASSERT_NOT_NULL(statusLedEnum);
    TEST_ASSERT_EQUAL_STRING("OFF", paramEnumValueName(beeperEnum, 0));
    TEST_ASSERT_EQUAL_STRING("ON", paramEnumValueName(beeperEnum, 1));
    TEST_ASSERT_EQUAL_STRING("OFF", paramEnumValueName(statusLedEnum, 0));
    TEST_ASSERT_EQUAL_STRING("ON", paramEnumValueName(statusLedEnum, 1));

    TEST_ASSERT_TRUE(paramSet("beeper_pin", 300, &applied));
    TEST_ASSERT_EQUAL_INT32(255, applied);
    TEST_ASSERT_TRUE(paramGet("beeper_pin", &value));
    TEST_ASSERT_EQUAL_INT32(255, value);
}

static void test_motor_control_parameters(void)
{
    const paramDef_t *protocol = lookupParam("motor_pwm_protocol");
    const paramDef_t *motorRate = lookupParam("motor_pwm_rate");
    const paramDef_t *servoRate = lookupParam("servo_pwm_rate");
    const paramDef_t *minCommand = lookupParam("min_command");
    const paramDef_t *maxThrottle = lookupParam("max_throttle");
    const paramEnum_t *enums = paramEnumByName("motor_pwm_protocol");
    const char *reason = NULL;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_NOT_NULL(protocol);
    TEST_ASSERT_NOT_NULL(motorRate);
    TEST_ASSERT_NOT_NULL(servoRate);
    TEST_ASSERT_NOT_NULL(minCommand);
    TEST_ASSERT_NOT_NULL(maxThrottle);
    TEST_ASSERT_EQUAL_INT32(0, protocol->min);
    TEST_ASSERT_EQUAL_INT32(6, protocol->max);
    TEST_ASSERT_EQUAL_INT32(0, protocol->defaultValue);
    TEST_ASSERT_EQUAL_INT32(50, motorRate->min);
    TEST_ASSERT_EQUAL_INT32(32000, motorRate->max);
    TEST_ASSERT_EQUAL_INT32(16000, motorRate->defaultValue);
    TEST_ASSERT_EQUAL_INT32(50, servoRate->min);
    TEST_ASSERT_EQUAL_INT32(498, servoRate->max);
    TEST_ASSERT_EQUAL_INT32(50, servoRate->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, minCommand->min);
    TEST_ASSERT_EQUAL_INT32(2000, minCommand->max);
    TEST_ASSERT_EQUAL_INT32(1000, minCommand->defaultValue);
    TEST_ASSERT_EQUAL_INT32(1000, maxThrottle->min);
    TEST_ASSERT_EQUAL_INT32(2000, maxThrottle->max);
    TEST_ASSERT_EQUAL_INT32(1850, maxThrottle->defaultValue);
    TEST_ASSERT_TRUE(paramGet("max_throttle", &value));
    TEST_ASSERT_EQUAL_INT32(1850, value);

    TEST_ASSERT_NOT_NULL(enums);
    TEST_ASSERT_EQUAL_UINT16(7, enums->count);
    TEST_ASSERT_EQUAL_STRING("STANDARD", paramEnumValueName(enums, 0));
    TEST_ASSERT_EQUAL_STRING("ONESHOT125", paramEnumValueName(enums, 1));
    TEST_ASSERT_EQUAL_STRING("MULTISHOT", paramEnumValueName(enums, 2));
    TEST_ASSERT_EQUAL_STRING("BRUSHED", paramEnumValueName(enums, 3));
    TEST_ASSERT_EQUAL_STRING("DSHOT150", paramEnumValueName(enums, 4));
    TEST_ASSERT_EQUAL_STRING("DSHOT300", paramEnumValueName(enums, 5));
    TEST_ASSERT_EQUAL_STRING("DSHOT600", paramEnumValueName(enums, 6));

    /* The restore path bypasses the cross-field rule: an intermediate inverted
     * pair must be accepted in dump-file order. */
    TEST_ASSERT_TRUE(paramSetFromStorage("min_command", 1900));
    TEST_ASSERT_TRUE(paramGet("min_command", &value));
    TEST_ASSERT_EQUAL_INT32(1900, value);
    TEST_ASSERT_FALSE(paramSetChecked("min_command", 1950, &applied, &reason));
    TEST_ASSERT_EQUAL_STRING("min_command must be below max_throttle", reason);

    /* Equality is inverted as well. */
    reason = NULL;
    TEST_ASSERT_FALSE(paramSetChecked("min_command", 1850, &applied, &reason));
    TEST_ASSERT_EQUAL_STRING("min_command must be below max_throttle", reason);
    TEST_ASSERT_FALSE(paramSetChecked("max_throttle", 1700, &applied, &reason));
    TEST_ASSERT_EQUAL_STRING("min_command must be below max_throttle", reason);

    /* Fixing the pair through the storage path unblocks checked writes. */
    TEST_ASSERT_TRUE(paramSetFromStorage("max_throttle", 2000));
    TEST_ASSERT_TRUE(paramSetChecked("min_command", 1200, &applied, &reason));
    TEST_ASSERT_EQUAL_INT32(1200, applied);
    reason = NULL;
    TEST_ASSERT_FALSE(paramSetChecked("nope", 1, &applied, &reason));
    TEST_ASSERT_NULL(reason);
}

static void test_serialrx_provider_accepts_jetiexbus(void)
{
    const paramEnum_t *enums = paramEnumByName("serialrx_provider");
    int32_t applied = -1;
    int32_t value = -1;

    TEST_ASSERT_NOT_NULL(enums);
    TEST_ASSERT_EQUAL_UINT16(4u, enums->count);
    TEST_ASSERT_EQUAL_STRING("JETIEXBUS", paramEnumValueName(enums, 3));
    TEST_ASSERT_TRUE(paramSet("serialrx_provider", 3, &applied));
    TEST_ASSERT_EQUAL_INT32(3, applied);
    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
}

static void test_servo_protocol_parameter(void)
{
    const paramDef_t *p = lookupParam("servo_protocol");
    const paramEnum_t *enums = paramEnumByName("servo_protocol");
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_INT(PARAM_U8, p->type);
    TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, p->min);
    TEST_ASSERT_EQUAL_INT32(2, p->max);
    TEST_ASSERT_NOT_NULL(enums);
    TEST_ASSERT_EQUAL_UINT16(3, enums->count);
    TEST_ASSERT_EQUAL_STRING("PWM", paramEnumValueName(enums, 0));
    TEST_ASSERT_EQUAL_STRING("SBUS", paramEnumValueName(enums, 1));
    TEST_ASSERT_EQUAL_STRING("SBUS_PWM", paramEnumValueName(enums, 2));

    TEST_ASSERT_TRUE(paramSet("servo_protocol", 1, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramGet("servo_protocol", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramSet("servo_protocol", 9, &applied));
    TEST_ASSERT_EQUAL_INT32(2, applied);
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("servo_protocol", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
}

static void test_motor_poles_clamps(void)
{
    const paramDef_t *p = lookupParam("motor_poles");
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_INT(PARAM_U8, p->type);
    TEST_ASSERT_EQUAL_INT32(14, p->defaultValue);
    TEST_ASSERT_EQUAL_INT32(4, p->min);
    TEST_ASSERT_EQUAL_INT32(255, p->max);

    TEST_ASSERT_TRUE(paramSet("motor_poles", 3, &applied));
    TEST_ASSERT_EQUAL_INT32(4, applied);
    TEST_ASSERT_TRUE(paramGet("motor_poles", &value));
    TEST_ASSERT_EQUAL_INT32(4, value);

    TEST_ASSERT_TRUE(paramSet("motor_poles", 256, &applied));
    TEST_ASSERT_EQUAL_INT32(255, applied);
    TEST_ASSERT_TRUE(paramGet("motor_poles", &value));
    TEST_ASSERT_EQUAL_INT32(255, value);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("motor_poles", &value));
    TEST_ASSERT_EQUAL_INT32(14, value);
}

static void test_report_cell_voltage_parameter(void)
{
    const paramDef_t *p = lookupParam("report_cell_voltage");
    int32_t applied = -1;
    int32_t value = -1;

    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_INT(PARAM_U8, p->type);
    TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, p->min);
    TEST_ASSERT_EQUAL_INT32(1, p->max);
    TEST_ASSERT_EQUAL_STRING("-", p->unit);

    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 1, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 2, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_count_matches_defaults);
    RUN_TEST(test_capacity_has_headroom);
    RUN_TEST(test_rx2_parameters_appended);
    RUN_TEST(test_failsafe_window_parameters);
    RUN_TEST(test_receiver_type_parameter_appended);
    RUN_TEST(test_feature_parameters_appended);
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
    RUN_TEST(test_t8_mag_surface_is_i16_only);
    RUN_TEST(test_pid_parameter_roundtrip);
    RUN_TEST(test_pwm_range_parameters);
    RUN_TEST(test_led_parameters);
    RUN_TEST(test_imu_type_parameter);
    RUN_TEST(test_mode_activation_parameters);
    RUN_TEST(test_battery_parameters);
    RUN_TEST(test_rx_display_parameters);
    RUN_TEST(test_gyro_notch_parameters);
    RUN_TEST(test_param_change_count);
    RUN_TEST(test_channel_resolve_falls_back);
    RUN_TEST(test_missing_channel_param_uses_fallback);
    RUN_TEST(test_enum_metadata_present_and_dense);
    RUN_TEST(test_enum_lookup_missing_or_out_of_range);
    RUN_TEST(test_sensor_enum_tables_bound);
    RUN_TEST(test_sensor_enum_names_match_inav);
    RUN_TEST(test_dynamic_notch_mode_enum);
    RUN_TEST(test_advanced_tuning_select_enum_tables);
    RUN_TEST(test_advanced_tuning_bool_enum_tables);
    RUN_TEST(test_motor_control_parameters);
    RUN_TEST(test_serialrx_provider_accepts_jetiexbus);
    RUN_TEST(test_servo_protocol_parameter);
    RUN_TEST(test_motor_poles_clamps);
    RUN_TEST(test_report_cell_voltage_parameter);
    return UNITY_END();
}
