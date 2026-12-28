#include "unity.h"

#include <stdbool.h>
#include "param_defaults.h"
#include "target_config.h"

#include <limits.h>
#include <stdio.h>
#include <string.h>

_Static_assert(TARGET_MAG_ALIGN == 0,
               "target MAG 90-degree align default must be iNav zero");
_Static_assert(TARGET_MAG_ALIGN_ROLL == 0,
               "target MAG roll default must be zero");
_Static_assert(TARGET_MAG_ALIGN_PITCH == 0,
               "target MAG pitch default must be zero");
_Static_assert(TARGET_MAG_ALIGN_YAW == 0,
               "target MAG yaw default must be zero");

void setUp(void)
{
}

void tearDown(void)
{
}

static const char *const s_rateProfileDefaultNames[] = {
    "thr_mid", "thr_expo", "tpa_rate", "tpa_breakpoint", "tpa_on_yaw",
    "fw_tpa_time_constant", "rc_expo", "rc_yaw_expo", "roll_rate",
    "pitch_rate", "yaw_rate", "manual_rc_expo", "manual_rc_yaw_expo",
    "manual_roll_rate", "manual_pitch_rate", "manual_yaw_rate",
    "fpv_mix_degrees", "rate_dynamics_center_sensitivity",
    "rate_dynamics_end_sensitivity", "rate_dynamics_center_correction",
    "rate_dynamics_end_correction", "rate_dynamics_center_weight",
    "rate_dynamics_end_weight",
};

static bool isRateProfileDefault(const char *name)
{
    for (size_t i = 0;
         i < sizeof(s_rateProfileDefaultNames) / sizeof(s_rateProfileDefaultNames[0]);
         ++i) {
        if (strcmp(s_rateProfileDefaultNames[i], name) == 0) {
            return true;
        }
    }
    return false;
}

static void test_count_and_names(void)
{
    TEST_ASSERT_EQUAL_INT(387, g_paramDefaultCount);
    TEST_ASSERT_GREATER_THAN_INT(0, g_paramDefaultCount);

    for (int i = 0; i < g_paramDefaultCount; i++) {
        TEST_ASSERT_NOT_NULL(g_paramDefaults[i].name);
        TEST_ASSERT_TRUE(strlen(g_paramDefaults[i].name) > 0);
        for (int j = i + 1; j < g_paramDefaultCount; j++) {
            TEST_ASSERT_TRUE(strcmp(g_paramDefaults[i].name, g_paramDefaults[j].name) != 0);
        }
    }
}

static void test_no_soft_pwm_parameters(void)
{
    for (int i = 0; i < g_paramDefaultCount; ++i) {
        TEST_ASSERT_NULL(strstr(g_paramDefaults[i].name, "soft"));
    }
}

static void test_defaults_within_range(void)
{
    for (int i = 0; i < g_paramDefaultCount; i++) {
        TEST_ASSERT_TRUE(g_paramDefaults[i].defaultValue >= g_paramDefaults[i].min);
        TEST_ASSERT_TRUE(g_paramDefaults[i].defaultValue <= g_paramDefaults[i].max);
    }
}

static bool isAdvancedTuningCompat(const char *name)
{
    static const char *const names[] = {
        "cruise_power", "idle_power", "inav_allow_dead_reckoning",
        "nav_auto_speed", "nav_cruise_yaw_rate", "nav_manual_speed",
        "nav_max_altitude", "nav_max_auto_speed", "nav_user_control_mode",
        "nav_overrides_motor_stop", "nav_min_rth_distance",
        "nav_rth_climb_ignore_emerg", "nav_rth_tail_first",
        "nav_rth_trackback_mode", "nav_rth_trackback_distance",
        "rth_energy_margin", "safehome_usage_mode",
        "nav_wp_enforce_altitude", "nav_wp_load_on_boot",
        "nav_wp_max_safe_distance", "nav_wp_mission_restart",
        "nav_wp_radius", "nav_mc_althold_throttle",
        "nav_mc_auto_climb_rate", "nav_mc_bank_angle",
        "nav_mc_braking_bank_angle",
        "nav_mc_braking_boost_disengage_speed",
        "nav_mc_braking_boost_factor",
        "nav_mc_braking_boost_speed_threshold",
        "nav_mc_braking_boost_timeout",
        "nav_mc_braking_disengage_speed",
        "nav_mc_braking_speed_threshold", "nav_mc_braking_timeout",
        "nav_mc_hover_thr", "nav_mc_manual_climb_rate",
        "nav_mc_wp_slowdown"
    };

    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); ++i) {
        if (strcmp(name, names[i]) == 0) {
            return true;
        }
    }
    return false;
}

static void test_v1_values(void)
{
    for (int i = 0; i < g_paramDefaultCount; i++) {
        const paramDefault_t *p = &g_paramDefaults[i];
        if (strcmp(p->name, "att_kp") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q16, p->type);
            /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 -> 0.2 */
            TEST_ASSERT_EQUAL_INT32(13107, p->defaultValue);
        } else if (strcmp(p->name, "att_ki") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q16, p->type);
            /* iNav 8.0 settings.yaml ahrs_dcm_ki 50 / imu.c 10000 */
            TEST_ASSERT_EQUAL_INT32(328, p->defaultValue);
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
        } else if (strncmp(p->name, "magzero_", 8) == 0 ||
                   strncmp(p->name, "maggain_", 8) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strncmp(p->name, "mag_", 4) == 0) {
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "pid_type") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(3, p->defaultValue);
            TEST_ASSERT_EQUAL_INT(0, p->min);
            TEST_ASSERT_EQUAL_INT(3, p->max);
        } else if (strncmp(p->name, "pid_", 4) == 0 &&
                   strcmp(p->name, "pid_iterm_limit_percent") != 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "rangefinder_median_filter") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(1, p->max);
        } else if (strncmp(p->name, "serial_port_", 12) == 0) {
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "serialrx_provider") == 0 ||
                   strcmp(p->name, "serialrx_uart") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "feature_led_strip") == 0 ||
                   strcmp(p->name, "ledstrip_length") == 0 ||
                   strcmp(p->name, "ledstrip_visual_beeper") == 0) {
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
        } else if (strcmp(p->name, "applied_defaults") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(99, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strncmp(p->name, "failsafe_", 9) == 0) {
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (isRateProfileDefault(p->name)) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "dynamic_gyro_notch_", 19) == 0) {
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "rssi_channel") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "vbat_meter_type") == 0 ||
                   strcmp(p->name, "current_meter_type") == 0 ||
                   strcmp(p->name, "bat_voltage_src") == 0 ||
                   strcmp(p->name, "vbat_adc_channel") == 0 ||
                   strcmp(p->name, "current_adc_channel") == 0 ||
                   strcmp(p->name, "bat_cells") == 0 ||
                   strcmp(p->name, "battery_capacity_unit") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "vbat_scale") == 0 ||
                   strcmp(p->name, "vbat_cell_detect_voltage") == 0 ||
                   strcmp(p->name, "vbat_max_cell_voltage") == 0 ||
                   strcmp(p->name, "vbat_min_cell_voltage") == 0 ||
                   strcmp(p->name, "vbat_warning_cell_voltage") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "battery_capacity", 16) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U32, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "current_meter_scale") == 0 ||
                   strcmp(p->name, "current_meter_offset") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "align_board_", 12) == 0 ||
                   strncmp(p->name, "align_mag_", 10) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, p->type);
            TEST_ASSERT_EQUAL_INT32(-1800, p->min);
            TEST_ASSERT_EQUAL_INT32(3600, p->max);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_STRING("cdeg", p->unit);
        } else if (strcmp(p->name, "motor_pwm_protocol") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "motor_poles") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(14, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(4, p->min);
            TEST_ASSERT_EQUAL_INT32(255, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "servo_protocol") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(2, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "report_cell_voltage") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(1, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "min_check") == 0 ||
                   strcmp(p->name, "max_check") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_EQUAL_INT32(1000, p->min);
            TEST_ASSERT_EQUAL_INT32(2000, p->max);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
            TEST_ASSERT_EQUAL_STRING("us", p->unit);
        } else if (strcmp(p->name, "motor_pwm_rate") == 0 ||
                   strcmp(p->name, "servo_pwm_rate") == 0 ||
                   strcmp(p->name, "min_command") == 0 ||
                   strcmp(p->name, "airmode_throttle_threshold") == 0 ||
                   strcmp(p->name, "rx_min_usec") == 0 ||
                   strcmp(p->name, "rx_max_usec") == 0 ||
                   strcmp(p->name, "max_throttle") == 0 ||
                   strcmp(p->name, "fw_iterm_lock_time_max_ms") == 0 ||
                   strcmp(p->name, "pid_iterm_limit_percent") == 0 ||
                   strcmp(p->name, "max_angle_inclination_rll") == 0 ||
                   strcmp(p->name, "max_angle_inclination_pit") == 0 ||
                   strcmp(p->name, "fw_reference_airspeed") == 0 ||
                   strcmp(p->name, "fw_yaw_iterm_freeze_bank_angle") == 0 ||
                   strcmp(p->name, "fw_min_throttle_down_pitch") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "inav_allow_gps_fix_estimation") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(1, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "gps_provider") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(3, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "gps_sbas_mode") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(6, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(6, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "gps_dyn_model") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(3, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(6, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "gps_auto_config") == 0 ||
                   strcmp(p->name, "gps_auto_baud") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(1, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(1, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "gps_auto_baud_max_supported") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(5, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(7, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "gps_ublox_use_galileo") == 0 ||
                   strcmp(p->name, "gps_ublox_use_beidou") == 0 ||
                   strcmp(p->name, "gps_ublox_use_glonass") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(1, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "gps_min_sats") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(6, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(5, p->min);
            TEST_ASSERT_EQUAL_INT32(10, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "gps_ublox_nav_hz") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(10, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(5, p->min);
            TEST_ASSERT_EQUAL_INT32(200, p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "align_mag") == 0 ||
                   strncmp(p->name, "gps_", 4) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
            TEST_ASSERT_EQUAL_STRING("-", p->unit);
        } else if (strcmp(p->name, "looptime") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "fw_level_pitch_trim") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT(-10, p->min);
            TEST_ASSERT_EQUAL_INT(10, p->max);
        } else if (strcmp(p->name, "tz_offset") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "acc_hardware") == 0 ||
                   strcmp(p->name, "baro_hardware") == 0 ||
                   strcmp(p->name, "mag_hardware") == 0 ||
                   strcmp(p->name, "pitot_hardware") == 0 ||
                   strcmp(p->name, "rangefinder_hardware") == 0 ||
                   strcmp(p->name, "opflow_hardware") == 0 ||
                   strcmp(p->name, "i2c_speed") == 0 ||
                   strcmp(p->name, "receiver2_type") == 0 ||
                   strcmp(p->name, "serialrx_provider_rx2") == 0 ||
                   strcmp(p->name, "failsafe_channel_rx2") == 0 ||
                   strcmp(p->name, "feature_beeper") == 0 ||
                   strcmp(p->name, "feature_status_led") == 0 ||
                   strcmp(p->name, "beeper_pin") == 0 ||
                   strcmp(p->name, "receiver_type") == 0 ||
                   strcmp(p->name, "airmode_type") == 0 ||
                   strcmp(p->name, "motor_direction_inverted") == 0 ||
                   strcmp(p->name, "tz_automatic_dst") == 0 ||
                   strcmp(p->name, "servo_autotrim_rotation_limit") == 0 ||
                   strcmp(p->name, "fw_iterm_lock_rate_threshold") == 0 ||
                   strcmp(p->name, "fw_iterm_lock_engage_threshold") == 0 ||
                   strcmp(p->name, "fw_p_level") == 0 ||
                   strcmp(p->name, "fw_i_level") == 0 ||
                   strcmp(p->name, "fw_d_level") == 0 ||
                   strcmp(p->name, "fw_level_pitch_gain") == 0 ||
                   strncmp(p->name, "mc_", 3) == 0 ||
                   strncmp(p->name, "fw_p_", 5) == 0 ||
                   strncmp(p->name, "fw_i_", 5) == 0 ||
                   strncmp(p->name, "fw_d_", 5) == 0 ||
                   strncmp(p->name, "fw_ff_", 6) == 0 ||
                   strncmp(p->name, "fw_autotune_", 12) == 0 ||
                   strcmp(p->name, "fw_loiter_direction") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "nav_fw_auto_climb_rate") == 0 ||
                   strcmp(p->name, "nav_fw_manual_climb_rate") == 0 ||
                   strcmp(p->name, "nav_fw_cruise_thr") == 0 ||
                   strcmp(p->name, "nav_fw_min_thr") == 0 ||
                   strcmp(p->name, "nav_fw_max_thr") == 0 ||
                   strcmp(p->name, "nav_fw_pitch2thr_threshold") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "nav_min_ground_speed") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "nav_fw_pos_hdg_pidsum_limit") == 0 ||
                   strcmp(p->name, "nav_fw_loiter_radius") == 0 ||
                   strcmp(p->name, "nav_fw_cruise_speed") == 0 ||
                   strcmp(p->name, "nav_fw_land_final_approach_pitch2throttle_mod") == 0 ||
                   strcmp(p->name, "nav_fw_land_glide_alt") == 0 ||
                   strcmp(p->name, "nav_fw_land_flare_alt") == 0 ||
                   strcmp(p->name, "nav_fw_land_max_tailwind") == 0 ||
                   strcmp(p->name, "nav_fw_launch_thr") == 0 ||
                   strcmp(p->name, "nav_fw_launch_idle_thr") == 0 ||
                   strcmp(p->name, "nav_fw_launch_velocity") == 0 ||
                   strcmp(p->name, "nav_fw_launch_accel") == 0 ||
                   strcmp(p->name, "nav_fw_launch_detect_time") == 0 ||
                   strcmp(p->name, "nav_fw_launch_idle_motor_delay") == 0 ||
                   strcmp(p->name, "nav_fw_launch_motor_delay") == 0 ||
                   strcmp(p->name, "nav_fw_launch_spinup_time") == 0 ||
                   strcmp(p->name, "nav_fw_launch_end_time") == 0 ||
                   strcmp(p->name, "nav_fw_launch_min_time") == 0 ||
                   strcmp(p->name, "nav_fw_launch_timeout") == 0 ||
                   strcmp(p->name, "nav_fw_launch_max_altitude") == 0 ||
                   strcmp(p->name, "nav_fw_launch_land_abort_deadband") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "nav_fw_land_approach_length") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U32, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "nav_fw_land_dive_angle") == 0 ||
                   strcmp(p->name, "nav_fw_land_glide_pitch") == 0 ||
                   strcmp(p->name, "nav_fw_land_flare_pitch") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "nav_land_detect_sensitivity") == 0 ||
                   strcmp(p->name, "nav_landing_bump_detection") == 0 ||
                   strcmp(p->name, "nav_position_timeout") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "nav_land_minalt_vspd") == 0 ||
                   strcmp(p->name, "nav_land_maxalt_vspd") == 0 ||
                   strcmp(p->name, "nav_land_slowdown_minalt") == 0 ||
                   strcmp(p->name, "nav_land_slowdown_maxalt") == 0 ||
                   strcmp(p->name, "nav_emerg_landing_speed") == 0 ||
                   strcmp(p->name, "nav_auto_disarm_delay") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "nav_rth_altitude") == 0 ||
                   strcmp(p->name, "nav_rth_home_altitude") == 0 ||
                   strcmp(p->name, "nav_rth_climb_first_stage_altitude") == 0 ||
                   strcmp(p->name, "nav_rth_abort_threshold") == 0 ||
                   strcmp(p->name, "nav_rth_linear_descent_start_distance") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "nav_rth_alt_mode") == 0 ||
                   strcmp(p->name, "nav_rth_climb_first") == 0 ||
                   strcmp(p->name, "nav_rth_climb_first_stage_mode") == 0 ||
                   strcmp(p->name, "nav_rth_allow_landing") == 0 ||
                   strcmp(p->name, "nav_rth_alt_control_override") == 0 ||
                   strcmp(p->name, "nav_rth_use_linear_descent") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "safehome_max_distance") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strncmp(p->name, "nav_fw_", 7) == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "feature_mask") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U32, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "angle_kp") == 0 ||
                   strcmp(p->name, "fw_turn_assist_yaw_gain") == 0 ||
                   strcmp(p->name, "fw_turn_assist_pitch_gain") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_Q16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "servo_lpf_hz") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_EQUAL_INT32(20, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(400, p->max);
            TEST_ASSERT_EQUAL_STRING("Hz", p->unit);
        } else if (strcmp(p->name, "fixed_wing_auto_arm") == 0) {
            /* iNav 8.0 rc_controls.c SETTING_FIXED_WING_AUTO_ARM_DEFAULT */
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "disarm_always") == 0) {
            /* iNav 8.0 rc_controls.c SETTING_DISARM_ALWAYS_DEFAULT */
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(1, p->defaultValue);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "switch_disarm_delay") == 0) {
            /* iNav 8.0 rc_controls.c SETTING_SWITCH_DISARM_DELAY_DEFAULT */
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_EQUAL_INT32(250, p->defaultValue);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (strcmp(p->name, "init_gyro_cal") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(1, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(1, p->max);
        } else if (strcmp(p->name, "baro_cal_tolerance") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_EQUAL_INT32(150, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(1000, p->max);
        } else if (strcmp(p->name, "small_angle") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(25, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(180, p->max);
        } else if (strcmp(p->name, "prearm_timeout") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_EQUAL_INT32(10000, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(10000, p->max);
        } else if (strcmp(p->name, "nav_use_fw_yaw_control") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(1, p->max);
        } else if (strcmp(p->name, "ibus_telemetry_type") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
            TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
            TEST_ASSERT_EQUAL_INT32(0, p->min);
            TEST_ASSERT_EQUAL_INT32(255, p->max);
        } else if (strcmp(p->name, "3d_deadband_low") == 0 ||
                   strcmp(p->name, "3d_deadband_high") == 0 ||
                   strcmp(p->name, "3d_neutral") == 0 ||
                   strcmp(p->name, "3d_deadband_throttle") == 0) {
            TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
            TEST_ASSERT_TRUE(p->defaultValue >= p->min);
            TEST_ASSERT_TRUE(p->defaultValue <= p->max);
        } else if (isAdvancedTuningCompat(p->name)) {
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

static void test_rx_check_default_table(void)
{
    static const struct {
        const char *name;
        int32_t defaultValue;
        int32_t min;
        int32_t max;
    } expected[] = {
        { "min_check", 1100, 1000, 2000 },
        { "max_check", 1900, 1000, 2000 },
        { "rx_max_usec", 2115, 750, 2250 },
    };

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        const paramDefault_t *p = findDefault(expected[i].name);

        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_EQUAL_INT(PARAM_DEF_U16, p->type);
        TEST_ASSERT_EQUAL_INT32(expected[i].defaultValue, p->defaultValue);
        TEST_ASSERT_EQUAL_INT32(expected[i].min, p->min);
        TEST_ASSERT_EQUAL_INT32(expected[i].max, p->max);
        TEST_ASSERT_EQUAL_STRING("us", p->unit);
    }
}

static void test_mag_default_table(void)
{
    static const char *const zeroNames[3] = {
        "magzero_x", "magzero_y", "magzero_z"
    };
    static const char *const gainNames[3] = {
        "maggain_x", "maggain_y", "maggain_z"
    };
    const paramDefault_t *declination = findDefault("mag_declination");

    for (size_t i = 0; i < 3; ++i) {
        const paramDefault_t *zero = findDefault(zeroNames[i]);
        const paramDefault_t *gain = findDefault(gainNames[i]);

        TEST_ASSERT_NOT_NULL(zero);
        TEST_ASSERT_EQUAL_INT(PARAM_DEF_I16, zero->type);
        TEST_ASSERT_EQUAL_INT32(0, zero->defaultValue);
        TEST_ASSERT_EQUAL_INT32(-32768, zero->min);
        TEST_ASSERT_EQUAL_INT32(32767, zero->max);
        TEST_ASSERT_EQUAL_STRING("-", zero->unit);

        TEST_ASSERT_NOT_NULL(gain);
        TEST_ASSERT_EQUAL_INT(PARAM_DEF_I16, gain->type);
        TEST_ASSERT_EQUAL_INT32(1024, gain->defaultValue);
        TEST_ASSERT_EQUAL_INT32(1, gain->min);
        TEST_ASSERT_EQUAL_INT32(32767, gain->max);
        TEST_ASSERT_EQUAL_STRING("-", gain->unit);
    }

    TEST_ASSERT_NOT_NULL(declination);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_I32, declination->type);
    TEST_ASSERT_EQUAL_INT32(0, declination->defaultValue);
    TEST_ASSERT_EQUAL_INT32(-18000, declination->min);
    TEST_ASSERT_EQUAL_INT32(18000, declination->max);
    TEST_ASSERT_EQUAL_STRING("cdeg", declination->unit);

    TEST_ASSERT_NULL(findDefault("mag_ofs_x")); /* historical name check */
    TEST_ASSERT_NULL(findDefault("mag_scale_x")); /* historical name check */
    TEST_ASSERT_NULL(findDefault("mag_axis_perm"));
    TEST_ASSERT_NULL(findDefault("mag_axis_sign"));
}

static void test_target_mag_align_defaults_are_explicit(void)
{
    const paramDefault_t *align = findDefault("align_mag");
    const paramDefault_t *roll = findDefault("align_mag_roll");
    const paramDefault_t *pitch = findDefault("align_mag_pitch");
    const paramDefault_t *yaw = findDefault("align_mag_yaw");

    TEST_ASSERT_NOT_NULL(align);
    TEST_ASSERT_NOT_NULL(roll);
    TEST_ASSERT_NOT_NULL(pitch);
    TEST_ASSERT_NOT_NULL(yaw);
    TEST_ASSERT_EQUAL_INT32(TARGET_MAG_ALIGN, align->defaultValue);
    TEST_ASSERT_EQUAL_INT32(TARGET_MAG_ALIGN_ROLL, roll->defaultValue);
    TEST_ASSERT_EQUAL_INT32(TARGET_MAG_ALIGN_PITCH, pitch->defaultValue);
    TEST_ASSERT_EQUAL_INT32(TARGET_MAG_ALIGN_YAW, yaw->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, align->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, roll->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, pitch->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, yaw->defaultValue);
}

static void test_pid_default_table(void)
{
    static const struct {
        const char *name;
        paramDefaultType_t type;
        int32_t value;
    } expected[] = {
        {"mc_p_pitch", PARAM_DEF_U8, 40},
        {"mc_i_pitch", PARAM_DEF_U8, 30},
        {"mc_d_pitch", PARAM_DEF_U8, 23},
        {"mc_cd_pitch", PARAM_DEF_U8, 60},
        {"mc_p_roll", PARAM_DEF_U8, 40},
        {"mc_i_roll", PARAM_DEF_U8, 30},
        {"mc_d_roll", PARAM_DEF_U8, 23},
        {"mc_cd_roll", PARAM_DEF_U8, 60},
        {"mc_p_yaw", PARAM_DEF_U8, 85},
        {"mc_i_yaw", PARAM_DEF_U8, 45},
        {"mc_d_yaw", PARAM_DEF_U8, 0},
        {"mc_cd_yaw", PARAM_DEF_U8, 60},
        {"mc_p_level", PARAM_DEF_U8, 20},
        {"mc_i_level", PARAM_DEF_U8, 15},
        {"mc_d_level", PARAM_DEF_U8, 75},
        {"fw_p_pitch", PARAM_DEF_U8, 5},
        {"fw_i_pitch", PARAM_DEF_U8, 7},
        {"fw_d_pitch", PARAM_DEF_U8, 0},
        {"fw_ff_pitch", PARAM_DEF_U8, 50},
        {"fw_p_roll", PARAM_DEF_U8, 5},
        {"fw_i_roll", PARAM_DEF_U8, 7},
        {"fw_d_roll", PARAM_DEF_U8, 0},
        {"fw_ff_roll", PARAM_DEF_U8, 50},
        {"fw_p_yaw", PARAM_DEF_U8, 6},
        {"fw_i_yaw", PARAM_DEF_U8, 10},
        {"fw_d_yaw", PARAM_DEF_U8, 0},
        {"fw_ff_yaw", PARAM_DEF_U8, 60},
        {"fw_p_level", PARAM_DEF_U8, 20},
        {"fw_i_level", PARAM_DEF_U8, 5},
        {"fw_d_level", PARAM_DEF_U8, 75},
        {"fw_reference_airspeed", PARAM_DEF_U16, 1500},
        {"fw_turn_assist_yaw_gain", PARAM_DEF_Q16, 65536},
        {"fw_turn_assist_pitch_gain", PARAM_DEF_Q16, 65536},
        {"fw_yaw_iterm_freeze_bank_angle", PARAM_DEF_U16, 0},
        {"fw_autotune_min_stick", PARAM_DEF_U8, 50},
        {"fw_autotune_rate_adjustment", PARAM_DEF_U8, 2},
        {"fw_autotune_max_rate_deflection", PARAM_DEF_U8, 80},
        {"fw_min_throttle_down_pitch", PARAM_DEF_U16, 0},
        {"fw_loiter_direction", PARAM_DEF_U8, 0},
        {"max_angle_inclination_rll", PARAM_DEF_U16, 450},
        {"max_angle_inclination_pit", PARAM_DEF_U16, 450},
        {"fw_level_pitch_gain", PARAM_DEF_U8, 5},
        {"fw_level_pitch_trim", PARAM_DEF_I32, 0},
    };

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        const paramDefault_t *p = findDefault(expected[i].name);
        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_EQUAL_INT(expected[i].type, p->type);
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

static void test_led_strip_scalar_default_table(void)
{
    const paramDefault_t *feature = findDefault("feature_led_strip");
    const paramDefault_t *length = findDefault("ledstrip_length");
    const paramDefault_t *beeper = findDefault("ledstrip_visual_beeper");

    TEST_ASSERT_NOT_NULL(feature);
    TEST_ASSERT_EQUAL_INT32(1, feature->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, feature->min);
    TEST_ASSERT_EQUAL_INT32(1, feature->max);

    TEST_ASSERT_NOT_NULL(length);
    TEST_ASSERT_EQUAL_INT32(1, length->defaultValue);
    TEST_ASSERT_EQUAL_INT32(1, length->min);
    TEST_ASSERT_EQUAL_INT32(128, length->max);

    TEST_ASSERT_NOT_NULL(beeper);
    TEST_ASSERT_EQUAL_INT32(0, beeper->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, beeper->min);
    TEST_ASSERT_EQUAL_INT32(1, beeper->max);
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
        { "failsafe_delay",                  PARAM_DEF_U8,  5,    0,    200,   "ds" },
        { "failsafe_throttle",               PARAM_DEF_U16, 1000, 1000, 2000,  "us" },
        { "failsafe_recovery_delay",         PARAM_DEF_U8,  5,    0,    200,   "ds" },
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

static void test_battery_default_table(void)
{
    static const struct {
        const char *name;
        paramDefaultType_t type;
        int32_t defaultValue;
        int32_t min;
        int32_t max;
        const char *unit;
    } expected[] = {
        { "vbat_meter_type",           PARAM_DEF_U8,  1,   0,     2,          "-" },
        { "vbat_scale",                PARAM_DEF_U16, 1076, 0,    65535,      "-" },
        { "current_meter_scale",       PARAM_DEF_I32, 376, -10000, 10000,     "-" },
        { "current_meter_offset",      PARAM_DEF_I32, 1,   -32768, 32767,     "mV" },
        { "current_meter_type",        PARAM_DEF_U8,  1,   0,     5,          "-" },
        { "bat_voltage_src",           PARAM_DEF_U8,  0,   0,     1,          "-" },
        { "vbat_adc_channel",          PARAM_DEF_U8,  1,   0,     2,          "-" },
        { "current_adc_channel",       PARAM_DEF_U8,  2,   0,     2,          "-" },
        { "bat_cells",                 PARAM_DEF_U8,  0,   0,     12,         "-" },
        { "vbat_cell_detect_voltage",  PARAM_DEF_U16, 425, 100,   500,        "0.01V" },
        { "vbat_max_cell_voltage",     PARAM_DEF_U16, 420, 100,   500,        "0.01V" },
        { "vbat_min_cell_voltage",     PARAM_DEF_U16, 330, 100,   500,        "0.01V" },
        { "vbat_warning_cell_voltage", PARAM_DEF_U16, 350, 100,   500,        "0.01V" },
        { "battery_capacity",          PARAM_DEF_U32, 0,   0,     2147483647, "-" },
        { "battery_capacity_warning",  PARAM_DEF_U32, 0,   0,     2147483647, "-" },
        { "battery_capacity_critical", PARAM_DEF_U32, 0,   0,     2147483647, "-" },
        { "battery_capacity_unit",     PARAM_DEF_U8,  0,   0,     1,          "-" },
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

static void test_sensor_hardware_default_table(void)
{
    static const struct {
        const char *name;
        int32_t defaultValue;
        int32_t max;
    } expected[] = {
        { "acc_hardware",         1, 255 },
        { "baro_hardware",        1, 255 },
        { "mag_hardware",         1, 255 },
        { "pitot_hardware",       6, 255 },
        { "rangefinder_hardware", 0, 255 },
        { "opflow_hardware",      0, 255 },
        { "i2c_speed",            0, 3 },
    };

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        const paramDefault_t *p = findDefault(expected[i].name);

        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
        TEST_ASSERT_EQUAL_INT32(expected[i].defaultValue, p->defaultValue);
        TEST_ASSERT_EQUAL_INT32(0, p->min);
        TEST_ASSERT_EQUAL_INT32(expected[i].max, p->max);
        TEST_ASSERT_EQUAL_STRING("-", p->unit);
    }
}

static void test_rx_display_default_table(void)
{
    static const struct {
        const char *name;
        int32_t defaultValue;
        int32_t min;
        int32_t max;
    } expected[] = {
        { "rssi_channel", 0, 0, 18 },
    };

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        const paramDefault_t *p = findDefault(expected[i].name);

        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
        TEST_ASSERT_EQUAL_INT32(expected[i].defaultValue, p->defaultValue);
        TEST_ASSERT_EQUAL_INT32(expected[i].min, p->min);
        TEST_ASSERT_EQUAL_INT32(expected[i].max, p->max);
        TEST_ASSERT_EQUAL_STRING("-", p->unit);
    }
}

static void test_safehome_usage_mode_default_is_rth(void)
{
    const paramDefault_t *p = findDefault("safehome_usage_mode");

    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
    TEST_ASSERT_EQUAL_INT32(1, p->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, p->min);
    TEST_ASSERT_EQUAL_INT32(2, p->max);
}

static void test_gyro_notch_default_table(void)
{
    static const struct {
        const char *name;
        paramDefaultType_t type;
        int32_t defaultValue;
        int32_t min;
        int32_t max;
        const char *unit;
    } expected[] = {
        { "dynamic_gyro_notch_enabled", PARAM_DEF_U8,  1,   0,  1,    "-" },
        { "dynamic_gyro_notch_q",       PARAM_DEF_U16, 120, 1,  1000, "-" },
        { "dynamic_gyro_notch_min_hz",  PARAM_DEF_U16, 50,  30, 250,  "Hz" },
        { "dynamic_gyro_notch_mode",    PARAM_DEF_U8,  0,   0,  7,    "-" },
        { "dynamic_gyro_notch_3d_q",    PARAM_DEF_U16, 200, 1,  1000, "-" },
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


static void test_ibus_telemetry_type_default(void)
{
    const paramDefault_t *p = findDefault("ibus_telemetry_type");

    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
    TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, p->min);
    TEST_ASSERT_EQUAL_INT32(255, p->max);
}

static void test_motor_poles_default(void)
{
    const paramDefault_t *p = findDefault("motor_poles");

    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
    TEST_ASSERT_EQUAL_INT32(14, p->defaultValue);
    TEST_ASSERT_EQUAL_INT32(4, p->min);
    TEST_ASSERT_EQUAL_INT32(255, p->max);
    TEST_ASSERT_EQUAL_STRING("-", p->unit);
}

static void test_report_cell_voltage_default(void)
{
    const paramDefault_t *p = findDefault("report_cell_voltage");

    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, p->type);
    TEST_ASSERT_EQUAL_INT32(0, p->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, p->min);
    TEST_ASSERT_EQUAL_INT32(1, p->max);
    TEST_ASSERT_EQUAL_STRING("-", p->unit);
}

static void test_rx2_defaults(void)
{
    const paramDefault_t *receiver = NULL;
    const paramDefault_t *provider = NULL;
    const paramDefault_t *failsafe = NULL;

    for (int i = 0; i < g_paramDefaultCount; ++i) {
        const paramDefault_t *p = &g_paramDefaults[i];

        if (strcmp(p->name, "receiver2_type") == 0) {
            receiver = p;
        } else if (strcmp(p->name, "serialrx_provider_rx2") == 0) {
            provider = p;
        } else if (strcmp(p->name, "failsafe_channel_rx2") == 0) {
            failsafe = p;
        }
    }

    TEST_ASSERT_NOT_NULL(receiver);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, receiver->type);
    TEST_ASSERT_EQUAL_INT32(0, receiver->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, receiver->min);
    TEST_ASSERT_EQUAL_INT32(3, receiver->max);

    TEST_ASSERT_NOT_NULL(provider);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, provider->type);
    TEST_ASSERT_EQUAL_INT32(0, provider->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, provider->min);
    TEST_ASSERT_EQUAL_INT32(255, provider->max);

    TEST_ASSERT_NOT_NULL(failsafe);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, failsafe->type);
    TEST_ASSERT_EQUAL_INT32(0, failsafe->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, failsafe->min);
    TEST_ASSERT_EQUAL_INT32(16, failsafe->max);
}

static void test_feature_defaults(void)
{
    const paramDefault_t *beeper = NULL;
    const paramDefault_t *statusLed = NULL;
    const paramDefault_t *pin = NULL;

    for (int i = 0; i < g_paramDefaultCount; ++i) {
        const paramDefault_t *p = &g_paramDefaults[i];

        if (strcmp(p->name, "feature_beeper") == 0) {
            beeper = p;
        } else if (strcmp(p->name, "feature_status_led") == 0) {
            statusLed = p;
        } else if (strcmp(p->name, "beeper_pin") == 0) {
            pin = p;
        }
    }

    TEST_ASSERT_NOT_NULL(beeper);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, beeper->type);
    TEST_ASSERT_EQUAL_INT32(0, beeper->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, beeper->min);
    TEST_ASSERT_EQUAL_INT32(1, beeper->max);

    TEST_ASSERT_NOT_NULL(statusLed);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, statusLed->type);
    TEST_ASSERT_EQUAL_INT32(1, statusLed->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, statusLed->min);
    TEST_ASSERT_EQUAL_INT32(1, statusLed->max);

    TEST_ASSERT_NOT_NULL(pin);
    TEST_ASSERT_EQUAL_INT(PARAM_DEF_U8, pin->type);
    TEST_ASSERT_EQUAL_INT32(255, pin->defaultValue);
    TEST_ASSERT_EQUAL_INT32(0, pin->min);
    TEST_ASSERT_EQUAL_INT32(255, pin->max);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_count_and_names);
    RUN_TEST(test_no_soft_pwm_parameters);
    RUN_TEST(test_defaults_within_range);
    RUN_TEST(test_rx2_defaults);
    RUN_TEST(test_feature_defaults);
    RUN_TEST(test_v1_values);
    RUN_TEST(test_rx_check_default_table);
    RUN_TEST(test_mag_default_table);
    RUN_TEST(test_target_mag_align_defaults_are_explicit);
    RUN_TEST(test_pid_default_table);
    RUN_TEST(test_pwm_range_default_table);
    RUN_TEST(test_led_default_table);
    RUN_TEST(test_led_strip_scalar_default_table);
    RUN_TEST(test_imu_type_default_table);
    RUN_TEST(test_mode_activation_default_table);
    RUN_TEST(test_failsafe_default_table);
    RUN_TEST(test_battery_default_table);
    RUN_TEST(test_sensor_hardware_default_table);
    RUN_TEST(test_rx_display_default_table);
    RUN_TEST(test_safehome_usage_mode_default_is_rth);
    RUN_TEST(test_gyro_notch_default_table);
    RUN_TEST(test_ibus_telemetry_type_default);
    RUN_TEST(test_motor_poles_default);
    RUN_TEST(test_report_cell_voltage_default);
    return UNITY_END();
}
