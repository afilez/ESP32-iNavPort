/*
 * Generated from iNav 8.0.0 settings.yaml order.
 *
 * The six raw MAG rows (magzero_x/y/z, maggain_x/y/z) were appended by hand
 * with hand-picked unique indices 146..151; they are not part of the generated
 * settings.yaml order.  Do not edit the generated rows by hand.
 */
#include "config/param_inav_index.h"

#include <string.h>

typedef struct { uint16_t index; const char *name; } paramInavIndex_t;

static const paramInavIndex_t s_inavIndex[] = {
    {1u, "acc_hardware"},
    {2u, "rangefinder_hardware"},
    {3u, "mag_hardware"},
    {4u, "opflow_hardware"},
    {5u, "baro_hardware"},
    {6u, "pitot_hardware"},
    {7u, "receiver_type"},
    {8u, "receiver2_type"},
    {12u, "motor_pwm_protocol"},
    {14u, "failsafe_procedure"},
    {18u, "gps_provider"},
    {19u, "gps_sbas_mode"},
    {20u, "gps_dyn_model"},
    {32u, "i2c_speed"},
    {42u, "tz_automatic_dst"},
    {67u, "dynamic_gyro_notch_mode"},
    {77u, "looptime"},
    {86u, "dynamic_gyro_notch_enabled"},
    {87u, "dynamic_gyro_notch_q"},
    {88u, "dynamic_gyro_notch_min_hz"},
    {90u, "dynamic_gyro_notch_3d_q"},
    {131u, "mag_declination"},
    {132u, "align_mag"},
    {143u, "align_mag_roll"},
    {144u, "align_mag_pitch"},
    {145u, "align_mag_yaw"},
    {146u, "magzero_x"},
    {147u, "magzero_y"},
    {148u, "magzero_z"},
    {149u, "maggain_x"},
    {150u, "maggain_y"},
    {151u, "maggain_z"},
    {158u, "rssi_channel"},
    {165u, "serialrx_provider"},
    {174u, "failsafe_channel"},
    {175u, "failsafe_min"},
    {176u, "failsafe_max"},
    {189u, "serialrx_provider_rx2"},
    {198u, "failsafe_channel_rx2"},
    {199u, "failsafe_min_rx2"},
    {200u, "failsafe_max_rx2"},
    {207u, "min_command"},
    {208u, "motor_pwm_rate"},
    {212u, "failsafe_delay"},
    {213u, "failsafe_recovery_delay"},
    {214u, "failsafe_off_delay"},
    {215u, "failsafe_throttle_low_delay"},
    {217u, "failsafe_stick_threshold"},
    {218u, "failsafe_fw_roll_angle"},
    {219u, "failsafe_fw_pitch_angle"},
    {220u, "failsafe_fw_yaw_rate"},
    {221u, "failsafe_min_distance"},
    {222u, "failsafe_min_distance_procedure"},
    {223u, "failsafe_mission_delay"},
    {230u, "align_board_roll"},
    {231u, "align_board_pitch"},
    {232u, "align_board_yaw"},
    {234u, "vbat_meter_type"},
    {235u, "vbat_scale"},
    {236u, "battery_capacity_unit"},
    {237u, "current_meter_scale"},
    {238u, "current_meter_offset"},
    {239u, "current_meter_type"},
    {240u, "bat_voltage_src"},
    {246u, "bat_cells"},
    {247u, "vbat_cell_detect_voltage"},
    {248u, "vbat_max_cell_voltage"},
    {249u, "vbat_min_cell_voltage"},
    {250u, "vbat_warning_cell_voltage"},
    {251u, "battery_capacity"},
    {252u, "battery_capacity_warning"},
    {253u, "battery_capacity_critical"},
    {258u, "failsafe_throttle"},
    {275u, "motor_direction_inverted"},
    {291u, "servo_pwm_rate"},
    {297u, "thr_mid"},
    {298u, "thr_expo"},
    {299u, "tpa_rate"},
    {300u, "tpa_breakpoint"},
    {301u, "tpa_on_yaw"},
    {302u, "fw_tpa_time_constant"},
    {303u, "rc_expo"},
    {304u, "rc_yaw_expo"},
    {305u, "roll_rate"},
    {306u, "pitch_rate"},
    {307u, "yaw_rate"},
    {308u, "manual_rc_expo"},
    {309u, "manual_rc_yaw_expo"},
    {310u, "manual_roll_rate"},
    {311u, "manual_pitch_rate"},
    {312u, "manual_yaw_rate"},
    {313u, "fpv_mix_degrees"},
    {314u, "rate_dynamics_center_sensitivity"},
    {315u, "rate_dynamics_end_sensitivity"},
    {316u, "rate_dynamics_center_correction"},
    {317u, "rate_dynamics_end_correction"},
    {318u, "rate_dynamics_center_weight"},
    {319u, "rate_dynamics_end_weight"},
    {339u, "applied_defaults"},
    {360u, "gps_auto_config"},
    {361u, "gps_auto_baud"},
    {362u, "gps_auto_baud_max_supported"},
    {363u, "gps_ublox_use_galileo"},
    {364u, "gps_ublox_use_beidou"},
    {365u, "gps_ublox_use_glonass"},
    {366u, "gps_min_sats"},
    {367u, "gps_ublox_nav_hz"},
    {737u, "tz_offset"},
    {738u, "airmode_type"},
    {739u, "airmode_throttle_threshold"},
    {740u, "rx_min_usec"},
    {741u, "servo_autotrim_rotation_limit"},
    {742u, "pid_type"},
    {743u, "fw_iterm_lock_time_max_ms"},
    {744u, "fw_iterm_lock_rate_threshold"},
    {745u, "fw_iterm_lock_engage_threshold"},
    {746u, "pid_iterm_limit_percent"},
    {747u, "fw_p_level"},
    {748u, "fw_i_level"},
    {749u, "fw_d_level"},
    {750u, "max_angle_inclination_rll"},
    {751u, "max_angle_inclination_pit"},
    {752u, "fw_level_pitch_gain"},
    {753u, "fw_level_pitch_trim"},
    {754u, "mc_p_pitch"},
    {755u, "mc_i_pitch"},
    {756u, "mc_d_pitch"},
    {757u, "mc_cd_pitch"},
    {758u, "mc_p_roll"},
    {759u, "mc_i_roll"},
    {760u, "mc_d_roll"},
    {761u, "mc_cd_roll"},
    {762u, "mc_p_yaw"},
    {763u, "mc_i_yaw"},
    {764u, "mc_d_yaw"},
    {765u, "mc_cd_yaw"},
    {766u, "mc_p_level"},
    {767u, "mc_i_level"},
    {768u, "mc_d_level"},
    {769u, "fw_p_pitch"},
    {770u, "fw_i_pitch"},
    {771u, "fw_d_pitch"},
    {772u, "fw_ff_pitch"},
    {773u, "fw_p_roll"},
    {774u, "fw_i_roll"},
    {775u, "fw_d_roll"},
    {776u, "fw_ff_roll"},
    {777u, "fw_p_yaw"},
    {778u, "fw_i_yaw"},
    {779u, "fw_d_yaw"},
    {780u, "fw_ff_yaw"},
    {781u, "fw_reference_airspeed"},
    {782u, "fw_turn_assist_yaw_gain"},
    {783u, "fw_turn_assist_pitch_gain"},
    {784u, "fw_yaw_iterm_freeze_bank_angle"},
    {785u, "fw_autotune_min_stick"},
    {786u, "fw_autotune_rate_adjustment"},
    {787u, "fw_autotune_max_rate_deflection"},
    {788u, "fw_min_throttle_down_pitch"},
    {789u, "fw_loiter_direction"},
    {790u, "nav_fw_auto_climb_rate"},
    {791u, "nav_fw_manual_climb_rate"},
    {792u, "nav_fw_climb_angle"},
    {793u, "nav_fw_dive_angle"},
    {794u, "nav_fw_alt_control_response"},
    {795u, "nav_fw_control_smoothness"},
    {796u, "nav_fw_cruise_thr"},
    {797u, "nav_fw_min_thr"},
    {798u, "nav_fw_max_thr"},
    {799u, "nav_fw_pitch2thr"},
    {800u, "nav_fw_pitch2thr_smoothing"},
    {801u, "nav_fw_pitch2thr_threshold"},
    {802u, "nav_fw_allow_manual_thr_increase"},
    {803u, "nav_min_ground_speed"},
    {804u, "nav_fw_bank_angle"},
    {805u, "nav_fw_pos_z_p"},
    {806u, "nav_fw_pos_z_i"},
    {807u, "nav_fw_pos_z_d"},
    {808u, "nav_fw_pos_xy_p"},
    {809u, "nav_fw_pos_xy_i"},
    {810u, "nav_fw_pos_xy_d"},
    {811u, "nav_fw_heading_p"},
    {812u, "nav_fw_pos_hdg_p"},
    {813u, "nav_fw_pos_hdg_i"},
    {814u, "nav_fw_pos_hdg_d"},
    {815u, "nav_fw_pos_hdg_pidsum_limit"},
    {816u, "nav_fw_wp_tracking_accuracy"},
    {817u, "nav_fw_wp_tracking_max_angle"},
    {818u, "nav_fw_wp_turn_smoothing"},
    {819u, "nav_fw_soaring_motor_stop"},
    {820u, "nav_fw_soaring_pitch_deadband"},
    {821u, "nav_fw_loiter_radius"},
    {822u, "nav_fw_cruise_speed"},
    {823u, "nav_fw_land_dive_angle"},
    {824u, "nav_fw_land_approach_length"},
    {825u, "nav_fw_land_final_approach_pitch2throttle_mod"},
    {826u, "nav_fw_land_glide_alt"},
    {827u, "nav_fw_land_flare_alt"},
    {828u, "nav_fw_land_glide_pitch"},
    {829u, "nav_fw_land_flare_pitch"},
    {830u, "nav_fw_land_max_tailwind"},
    {831u, "nav_fw_launch_thr"},
    {832u, "nav_fw_launch_idle_thr"},
    {833u, "nav_fw_launch_velocity"},
    {834u, "nav_fw_launch_accel"},
    {835u, "nav_fw_launch_max_angle"},
    {836u, "nav_fw_launch_detect_time"},
    {837u, "nav_fw_launch_idle_motor_delay"},
    {838u, "nav_fw_launch_wiggle_to_wake_idle"},
    {839u, "nav_fw_launch_motor_delay"},
    {840u, "nav_fw_launch_spinup_time"},
    {841u, "nav_fw_launch_end_time"},
    {842u, "nav_fw_launch_min_time"},
    {843u, "nav_fw_launch_timeout"},
    {844u, "nav_fw_launch_max_altitude"},
    {845u, "nav_fw_launch_climb_angle"},
    {846u, "nav_fw_launch_manual_throttle"},
    {847u, "nav_fw_launch_land_abort_deadband"},
    {848u, "nav_fw_yaw_deadband"},
    {849u, "nav_land_detect_sensitivity"},
    {850u, "nav_landing_bump_detection"},
    {1120u, "init_gyro_cal"},
    {1121u, "baro_cal_tolerance"},
    {1122u, "small_angle"},
    {1123u, "prearm_timeout"},
    {1124u, "nav_use_fw_yaw_control"},
    {851u, "nav_land_minalt_vspd"},
    {852u, "nav_land_maxalt_vspd"},
    {853u, "nav_land_slowdown_minalt"},
    {854u, "nav_land_slowdown_maxalt"},
    {855u, "nav_emerg_landing_speed"},
    {856u, "nav_auto_disarm_delay"},
    {1000u, "cruise_power"},
    {1001u, "idle_power"},
    {1002u, "inav_allow_dead_reckoning"},
    {1003u, "nav_auto_speed"},
    {1004u, "nav_cruise_yaw_rate"},
    {1005u, "nav_manual_speed"},
    {1006u, "nav_max_altitude"},
    {1007u, "nav_max_auto_speed"},
    {1008u, "nav_user_control_mode"},
    {1009u, "nav_overrides_motor_stop"},
    {1010u, "nav_min_rth_distance"},
    {1011u, "nav_rth_climb_ignore_emerg"},
    {1012u, "nav_rth_tail_first"},
    {1013u, "nav_rth_trackback_mode"},
    {1014u, "nav_rth_trackback_distance"},
    {1015u, "rth_energy_margin"},
    {1016u, "safehome_usage_mode"},
    {1017u, "nav_wp_enforce_altitude"},
    {1018u, "nav_wp_load_on_boot"},
    {1019u, "nav_wp_max_safe_distance"},
    {1020u, "nav_wp_mission_restart"},
    {1021u, "nav_wp_radius"},
    {1022u, "nav_mc_althold_throttle"},
    {1023u, "nav_mc_auto_climb_rate"},
    {1024u, "nav_mc_bank_angle"},
    {1025u, "nav_mc_braking_bank_angle"},
    {1026u, "nav_mc_braking_boost_disengage_speed"},
    {1027u, "nav_mc_braking_boost_factor"},
    {1028u, "nav_mc_braking_boost_speed_threshold"},
    {1029u, "nav_mc_braking_boost_timeout"},
    {1030u, "nav_mc_braking_disengage_speed"},
    {1031u, "nav_mc_braking_speed_threshold"},
    {1032u, "nav_mc_braking_timeout"},
    {1033u, "nav_mc_hover_thr"},
    {1034u, "nav_mc_manual_climb_rate"},
    {1035u, "nav_mc_wp_slowdown"},
    {1100u, "nav_rth_altitude"},
    {1101u, "nav_rth_alt_mode"},
    {1102u, "nav_rth_home_altitude"},
    {1103u, "nav_rth_climb_first"},
    {1104u, "nav_rth_climb_first_stage_mode"},
    {1105u, "nav_rth_climb_first_stage_altitude"},
    {1106u, "nav_rth_allow_landing"},
    {1107u, "nav_rth_alt_control_override"},
    {1108u, "nav_rth_abort_threshold"},
    {1109u, "nav_rth_use_linear_descent"},
    {1110u, "nav_rth_linear_descent_start_distance"},
    {1111u, "safehome_max_distance"},
    /* Appended by hand: iNav 8.0.0 settings.yaml:2150. The index is this
     * firmware's own key, so a new row takes the next free value. */
    {1112u, "nav_fw_pos_z_ff"},
    {1113u, "fixed_wing_auto_arm"},
    {1114u, "disarm_always"},
    {1115u, "switch_disarm_delay"},
    /* Appended by hand after the r73 arming block: the index is this
     * firmware's own key, so the new row takes the next free value. */
    {1116u, "rangefinder_median_filter"},
    /* Appended by hand for the iNav 8.0 PG_RX_CONFIG min_check/max_check
     * settings (fc/settings.yaml:675-687); the index is this firmware's own
     * key, so a new row takes the next free value. */
    {1117u, "min_check"},
    {1118u, "max_check"},
    /* iNav 8.0 fc/settings.yaml:762-766 rx_max_usec; next free key. */
    {1119u, "rx_max_usec"},
    /* iNav 8.0 fc/settings.yaml:3273-3278 ibus_telemetry_type; next free key. */
    {1125u, "ibus_telemetry_type"},
    /* iNav 8.0 PG_ADC_CHANNEL_CONFIG members (settings.yaml:421-447). */
    {1126u, "vbat_adc_channel"},
    {1127u, "current_adc_channel"},
    /* iNav 8.0 PG_REVERSIBLE_MOTORS_CONFIG and 3d_deadband_throttle; next
     * free keys for the appended rows. */
    {1128u, "3d_deadband_low"},
    {1129u, "3d_deadband_high"},
    {1130u, "3d_neutral"},
    {1131u, "3d_deadband_throttle"},
    /* iNav 8.0 PG_MOTOR_CONFIG motorPoleCount (fc/settings.yaml:1000); next
     * free key for the appended row. */
    {1132u, "motor_poles"},
    /* iNav 8.0 PG_SERVO_CONFIG servo_protocol (fc/settings.yaml:1455-1459);
     * next free key for the appended row. */
    {1133u, "servo_protocol"},
    /* iNav 8.0 PG_TELEMETRY_CONFIG report_cell_voltage
     * (tools/reference/inav/src/main/fc/settings.yaml:3251-3254); next free
     * key for the appended row. */
    {1134u, "report_cell_voltage"},
};

const char *paramNameFromInavIndex(uint16_t index)
{
    for (size_t i = 0; i < sizeof(s_inavIndex) / sizeof(s_inavIndex[0]); i++) {
        if (s_inavIndex[i].index == index) {
            return s_inavIndex[i].name;
        }
    }
    return NULL;
}

int paramInavIndexForName(const char *name)
{
    if (name == NULL) {
        return -1;
    }
    for (size_t i = 0; i < sizeof(s_inavIndex) / sizeof(s_inavIndex[0]); i++) {
        if (strcmp(s_inavIndex[i].name, name) == 0) {
            return (int)s_inavIndex[i].index;
        }
    }
    return -1;
}

size_t paramInavIndexCount(void)
{
    return sizeof(s_inavIndex) / sizeof(s_inavIndex[0]);
}

bool paramInavIndexAt(size_t row, uint16_t *index, const char **name)
{
    if (row >= paramInavIndexCount()) {
        return false;
    }
    if (index != NULL) {
        *index = s_inavIndex[row].index;
    }
    if (name != NULL) {
        *name = s_inavIndex[row].name;
    }
    return true;
}
