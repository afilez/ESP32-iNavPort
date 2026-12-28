/*
 * Parameter-group registry, data and prefix matching.
 *
 * Group ids follow iNav where a counterpart exists; see pg_registry.h for the
 * citation and the INVENTED local range.
 *
 * Index space: every index reported or accepted here is an absolute setting
 * index, i.e. a position in the single ordered table exposed by paramAt() and
 * paramCount().  That is the same space iNav uses for MSP2_COMMON_PG_LIST,
 * MSP2_COMMON_SETTING_INFO and the index form of MSP2_COMMON_SETTING; see the
 * citations on pgRegistryParamRange() in pg_registry.h.
 *
 * Invariant (the assertion the MSP suite should pin; test/spec/test_msp_fc.c
 * is owned elsewhere):
 *   - every parameter resolves through pgRegistryFindByParam();
 *   - every advertised (start, end) range is contiguous and every index in it
 *     belongs to the advertising group;
 *   - pgRegistryParamRange() refuses a group whose parameters are split.
 * The range builder below enforces the second and third points, so a table
 * reorder can drop a group from PG_LIST but can never relabel a foreign
 * setting.
 */
#include "pg_registry.h"

#include "param.h"

#include <string.h>

#define PG_REGISTRY_VERSION_LAYOUT 1

/*
 * Ordered by id so PG_LIST output is stable and pgRegistryFind() can scan the
 * same array without a second index. Prefixes are disjoint on purpose: the
 * first match wins, so two groups must never claim the same parameter.
 *
 *    1 failsafe        PG_FAILSAFE_CONFIG                   parameter_group_ids.h:20
 *    2 board_alignment PG_BOARD_ALIGNMENT                   parameter_group_ids.h:21
 *   10 gyro            PG_GYRO_CONFIG                      parameter_group_ids.h:29
 *   11 battery_profiles PG_BATTERY_PROFILES                parameter_group_ids.h:30
 *   12 control_rate_profiles PG_CONTROL_RATE_PROFILES      parameter_group_ids.h:31
 *   13 serial          PG_SERIAL_CONFIG                     parameter_group_ids.h:32
 *   14 pid             PG_PID_PROFILE                      parameter_group_ids.h:33
 *   18 system          PG_SYSTEM_CONFIG                    parameter_group_ids.h:37
 *   19 features        PG_FEATURE_CONFIG                   parameter_group_ids.h:38
 *   20 mixer           PG_MIXER_PROFILE                    parameter_group_ids.h:39
 *   22 imu             PG_IMU_CONFIG                       parameter_group_ids.h:41
 *   24 rx              PG_RX_CONFIG                        parameter_group_ids.h:43
 *   25 rc_controls     PG_RC_CONTROLS_CONFIG               parameter_group_ids.h:44
 *   27 led             PG_LED_STRIP_CONFIG                 parameter_group_ids.h:46
 *   30 gps             PG_GPS_CONFIG                       parameter_group_ids.h:49
 *   35 accelerometer   PG_ACCELEROMETER_CONFIG             parameter_group_ids.h:54
 *   37 adjustment_ranges PG_ADJUSTMENT_RANGE_CONFIG        parameter_group_ids.h:57
 *   40 compass         PG_COMPASS_CONFIG                   parameter_group_ids.h:60
 *   41 modes           PG_MODE_ACTIVATION_PROFILE          parameter_group_ids.h:61
 *   42 servo           PG_SERVO_PARAMS                     parameter_group_ids.h:63
 *   44 rx_range        PG_RX_CHANNEL_RANGE_CONFIG          parameter_group_ids.h:65 (no C1 params)
 *   45 battery_meters  PG_BATTERY_METERS_CONFIG            parameter_group_ids.h:66
 *   52 servo_config   PG_SERVO_CONFIG                     parameter_group_ids.h:74
 *
 * rx_range owns the v18 receiver input block (channelMap and rxrangeMin/Max).
 * It is block-only: the map/rxrange values are not in the C1 parameter table,
 * so the entry has no prefix and adds no setting indexes.
 * 1003 mode_operator   PG_MODE_ACTIVATION_OPERATOR_CONFIG  parameter_group_ids.h:93
 * 1016 logic_conditions PG_LOGIC_CONDITIONS             parameter_group_ids.h:106 (no C1 params)
 * 1019 general_settings PG_GENERAL_SETTINGS                 parameter_group_ids.h:109
 * 1026 safehome        PG_SAFE_HOME_CONFIG                 parameter_group_ids.h:116 (no C1 params)
 * 1006 rangefinder     PG_RANGEFINDER_CONFIG               parameter_group_ids.h:96
 *   2001 attitude        INVENTED: attitude gains have no iNav PG
 *   2002 pwm             INVENTED: pulse range has no iNav PG
 *   2004 status_led      INVENTED: H6's led_enable/led_brightness block is
 *                      not iNav PG_LED_STRIP_CONFIG data; PG 27 owns the
 *                      ledstrip_* strip configuration appended by r65b.
 *   2003 sensor_hardware INVENTED: iNav's PG_ACCELEROMETER_CONFIG (35) and
 *                      PG_COMPASS_CONFIG (40) already own accel_* and the
 *                      raw magzero_/maggain_ parameters.  Registering
 *                      acc_hardware/mag_hardware there would split those
 *                      groups into two runs, and pgRegistryParamRange()
 *                      refuses a split group, so the whole sensor-hardware
 *                      block uses one local group instead.
 *   2011 rx_display      INVENTED: iNav owns rssi_channel in PG_RX_CONFIG
 *                      and failsafe_throttle in the battery profile, but
 *                      this firmware appends them as one receiver-page
 *                      block; listing the two names exactly keeps PG 1
 *                      (failsafe_) and PG 24 (serialrx_) intact.
 *   2012 gyro_analysis   INVENTED: iNav owns dynamic_gyro_notch_* in
 *                      PG_GYRO_CONFIG (10), but the parameters are appended
 *                      after the receiver block; adding them to group 10 would
 *                      split its gyro_bias_* run and pgRegistryParamRange()
 *                      refuses a split group, so the appended block gets its
 *                      own local id.
 *   2013 rx2              INVENTED: local iNav PG_RX_CONFIG (129) owns far
 *                      more fields than this firmware ports.  The three
 *                      appended settings are a contiguous run after the LED
 *                      block, so they get one local id; the exact names win
 *                      over PG 24's serialrx_ prefix and PG 1's failsafe_
 *                      prefix, and PG 24 keeps its own broad prefix.
 *   2021 rx_bounds        INVENTED: rx_min_usec belongs to iNav PG_RX_CONFIG
 *                      (24) but is appended after the airmode run, so PG 24
 *                      cannot advertise it; the exact name lives here.
 *   2023 pid_fw_iterm    INVENTED: the four PIFF/TPA settings belong to
 *                      PG_PID_PROFILE (14), but they are appended after
 *                      pid_type while the pid_* legacy mirrors sit mid-table.
 *                      pid_iterm_limit_percent would prefix-match PG 14's
 *                      "pid_" and split it, so the contiguous tail run gets
 *                      an exact-name group; the longest token wins over the
 *                      pid_ prefix.
 *   2024 pid_fw_level    INVENTED: the fixed-wing level controller settings
 *                      also belong to PG_PID_PROFILE (14) and are appended
 *                      after pid_fw_iterm, so the same split rule applies.
 *                      The tail run lists its own prefixes; none of them is
 *                      claimed by an earlier group.
 *
 * Prefix ownership follows iNav's setting -> PG mapping where a counterpart
 * exists: serialrx_* is PG_RX_CONFIG (settings.yaml:608,673-687) and
 * mode_operator is PG_MODE_ACTIVATION_OPERATOR_CONFIG (settings.yaml:3736).
 * PG_BOARD_ALIGNMENT (settings.yaml:871-890) is block-only here because the
 * standard align_board_* settings sit in the appended tail run below.
 *
 * A prefix field may list several comma-separated prefixes when a group's
 * settings share no single prefix.  The two battery groups need that: iNav
 * groups them by struct field, not by name, so all fifteen names are listed
 * explicitly (settings.yaml:897-1040).
 *
 * Ownership is resolved in one place: the longest matching token wins.  The
 * rx_display group (r60) lists failsafe_throttle by exact name, so PG 1 lists
 * its twelve settings exactly as well; otherwise "failsafe_throttle" would
 * also prefix-match failsafe_throttle_low_delay and steal it from PG 1.  Size
 * and range use the same resolution, so a group can never advertise an index
 * owned by another group.
 */
static const pgRegistryEntry_t s_groups[] = {
    {1,    PG_REGISTRY_VERSION_LAYOUT, "failsafe",
     "failsafe_delay,failsafe_recovery_delay,failsafe_off_delay,"
     "failsafe_throttle_low_delay,failsafe_procedure,"
     "failsafe_stick_threshold,failsafe_fw_roll_angle,"
     "failsafe_fw_pitch_angle,failsafe_fw_yaw_rate,failsafe_min_distance,"
     "failsafe_min_distance_procedure,failsafe_mission_delay"},
    {2,    PG_REGISTRY_VERSION_LAYOUT, "board_alignment", NULL},
    {10,   PG_REGISTRY_VERSION_LAYOUT, "gyro",            "gyro_"},
    {11,   PG_REGISTRY_VERSION_LAYOUT, "battery_profiles",
     "bat_cells,vbat_cell_detect_voltage,vbat_max_cell_voltage,"
     "vbat_min_cell_voltage,vbat_warning_cell_voltage,battery_capacity,"
     "battery_capacity_warning,battery_capacity_critical,battery_capacity_unit"},
    {12,   PG_REGISTRY_VERSION_LAYOUT, "control_rate_profiles",
     "thr_mid,thr_expo,tpa_rate,tpa_breakpoint,tpa_on_yaw,"
     "fw_tpa_time_constant,rc_expo,rc_yaw_expo,roll_rate,pitch_rate,yaw_rate,"
     "manual_rc_expo,manual_rc_yaw_expo,manual_roll_rate,manual_pitch_rate,"
     "manual_yaw_rate,fpv_mix_degrees,rate_dynamics_center_sensitivity,"
     "rate_dynamics_end_sensitivity,rate_dynamics_center_correction,"
     "rate_dynamics_end_correction,rate_dynamics_center_weight,"
     "rate_dynamics_end_weight"},
    {13,   PG_REGISTRY_VERSION_LAYOUT, "serial",          "serial_port_"},
    {14,   PG_REGISTRY_VERSION_LAYOUT, "pid",             "pid_"},
    {18,   PG_REGISTRY_VERSION_LAYOUT, "system_config",   NULL},
    {19,   PG_REGISTRY_VERSION_LAYOUT, "features",
     "feature_beeper,feature_status_led,beeper_pin"},
    {20,   PG_REGISTRY_VERSION_LAYOUT, "mixer",
     "mix_,motor_direction_inverted"},
    {22,   PG_REGISTRY_VERSION_LAYOUT, "imu",             "imu_type"},
    {24,   PG_REGISTRY_VERSION_LAYOUT, "rx",              "serialrx_"},
    {25,   PG_REGISTRY_VERSION_LAYOUT, "rc_controls",     "airmode_"},
    {27,   PG_REGISTRY_VERSION_LAYOUT, "led",
     "ledstrip_,feature_led_strip"},
    {30,   PG_REGISTRY_VERSION_LAYOUT, "gps",             "gps_"},
    {35,   PG_REGISTRY_VERSION_LAYOUT, "accelerometer",   "accel_"},
    {37,   PG_REGISTRY_VERSION_LAYOUT, "adjustment_ranges", NULL},
    {40,   PG_REGISTRY_VERSION_LAYOUT, "compass",
     "magzero_,maggain_"},
    {41,   PG_REGISTRY_VERSION_LAYOUT, "modes",           "mode_activation_"},
    {42,   PG_REGISTRY_VERSION_LAYOUT, "servo",
     "servo_autotrim_rotation_limit"},
    {44,   PG_REGISTRY_VERSION_LAYOUT, "rx_range",        NULL},
    {45,   PG_REGISTRY_VERSION_LAYOUT, "battery_meters",
     "vbat_meter_type,vbat_scale,current_meter_scale,current_meter_offset,"
     "current_meter_type,bat_voltage_src"},
    /* iNav PG_SERVO_CONFIG (parameter_group_ids.h:74).  Only the appended
     * servo_lpf_hz row is present here; PG 42 owns the autotrim setting. */
    {52,   PG_REGISTRY_VERSION_LAYOUT, "servo_config",   "servo_lpf_hz"},
    {1003, PG_REGISTRY_VERSION_LAYOUT, "mode_operator",   "mode_operator"},
    /* iNav PG_RANGEFINDER_CONFIG (parameter_group_ids.h:96).  The hardware
     * row already belongs to the sensor_hardware block; this group advertises
     * the appended median-filter row. */
    {1006, PG_REGISTRY_VERSION_LAYOUT, "rangefinder",
     "rangefinder_median_filter"},
    /* iNav PG_ADC_CHANNEL_CONFIG (parameter_group_ids.h:96 is rangefinder;
     * ADC channel config is PG 1010 in the same iNav id range).  The parameter
     * table carries the two members; a separate PG struct would create a
     * second writable owner. */
    {1010, PG_REGISTRY_VERSION_LAYOUT, "adc_channel",
     "vbat_adc_channel,current_adc_channel"},
    {1011, PG_REGISTRY_VERSION_LAYOUT, "time",            "tz_offset,tz_automatic_dst"},
    {1016, PG_REGISTRY_VERSION_LAYOUT, "logic_conditions", NULL},
    {1019, PG_REGISTRY_VERSION_LAYOUT, "general_settings", "applied_defaults"},
    /* Official PG id PG_SAFE_HOME_CONFIG 1026 (parameter_group_ids.h:116);
     * the block-only group has no C1 parameters and therefore no prefix. */
    {1026, PG_REGISTRY_VERSION_LAYOUT, "safehome",         NULL},
    {1032, PG_REGISTRY_VERSION_LAYOUT, "timer_overrides",  NULL},
    {2001, PG_REGISTRY_VERSION_LAYOUT, "attitude",        "att_"},
    {2002, PG_REGISTRY_VERSION_LAYOUT, "pwm",             "pwm_"},
    {2003, PG_REGISTRY_VERSION_LAYOUT, "sensor_hardware",
     "acc_hardware,baro_hardware,mag_hardware,pitot_hardware,"
     "rangefinder_hardware,opflow_hardware,i2c_speed"},
    {2004, PG_REGISTRY_VERSION_LAYOUT, "status_led",     "led_"},
    {2011, PG_REGISTRY_VERSION_LAYOUT, "rx_display",
     "rssi_channel,failsafe_throttle"},
    {2012, PG_REGISTRY_VERSION_LAYOUT, "gyro_analysis",
     "dynamic_gyro_notch_enabled,dynamic_gyro_notch_q,"
     "dynamic_gyro_notch_min_hz,dynamic_gyro_notch_mode,"
     "dynamic_gyro_notch_3d_q"},
    {2013, PG_REGISTRY_VERSION_LAYOUT, "rx2",
     "receiver2_type,serialrx_provider_rx2,failsafe_channel_rx2"},
    /*
     * iNav owns receiver_type in PG_RX_CONFIG (24).  It is appended after the
     * r70 feature block so old parameter indexes stay valid; a non-contiguous
     * range cannot belong to PG 24, so the primary receiver type gets its own
     * local group with the exact setting name.
     */
    {2014, PG_REGISTRY_VERSION_LAYOUT, "receiver_primary", "receiver_type"},
    /*
     * Storage id 2 is the board-alignment block and storage id 40 is the
     * compass-config block; registry id 40 owns the raw magzero_/maggain_ tail
     * run.  The appended alignment parameters form one tail run, so they take
     * fresh INVENTED ids instead.
     */
    {2015, PG_REGISTRY_VERSION_LAYOUT, "board_alignment_angles", "align_board_"},
    {2016, PG_REGISTRY_VERSION_LAYOUT, "compass_alignment", "align_mag"},
    /* Appended output/PWM parameters form one tail run; "servo_" does not
     * prefix-match them, and PG 42 owns only the autotrim rotation limit. */
    {2017, PG_REGISTRY_VERSION_LAYOUT, "motor_control",
     "motor_pwm_,servo_pwm_,min_command,max_throttle"},
    /*
     * iNav owns looptime in PG_GYRO_CONFIG (10), but that block sits mid-table
     * while looptime is appended at the tail, so the group would be split and
     * could not advertise a range.  The tail run gets a local id, like
     * receiver_primary and the alignment groups above.
     */
    {2018, PG_REGISTRY_VERSION_LAYOUT, "gyro_loop_time",  "looptime"},
    {2019, PG_REGISTRY_VERSION_LAYOUT, "angle_control",    "angle_"},
    {2020, PG_REGISTRY_VERSION_LAYOUT, "feature_mask",      "feature_mask"},
    /*
     * iNav owns rx_min_usec in PG_RX_CONFIG (24), but the append-only
     * parameter table puts this setting after the airmode block while the
     * serialrx_ parameters sit mid-table.  A PG 24 prefix list would make the
     * group non-contiguous, so pgRegistryParamRange() would refuse to
     * advertise it and the setting would be unreachable.  The exact name in a
     * local group keeps the group invariant and cannot steal serialrx_*.
     */
    {2021, PG_REGISTRY_VERSION_LAYOUT, "rx_bounds",        "rx_min_usec"},
    /*
     * iNav owns pid_type in PG_PID_PROFILE (14), but the appended parameter
     * sits at the table tail while the pid_* legacy mirrors sit mid-table.  An
     * exact-name token wins over the "pid_" prefix, so PG 14 keeps its
     * contiguous mirror run and pid_type gets its own range.
     */
    {2022, PG_REGISTRY_VERSION_LAYOUT, "pid_controller_type", "pid_type"},
    /*
     * The four PIFF/TPA settings are iNav PG_PID_PROFILE (14) data, but the
     * append-only table puts them after pid_type while the pid_* mirrors sit
     * mid-table.  pid_iterm_limit_percent would otherwise be claimed by PG
     * 14's "pid_" prefix and split the group, so the whole contiguous tail run
     * is listed here; the exact name beats the broader prefix.
     */
    {2023, PG_REGISTRY_VERSION_LAYOUT, "pid_fw_iterm",
     "fw_iterm_lock_,pid_iterm_limit_percent"},
    /*
     * The fixed-wing level controller settings (settings.yaml:2122-2152,
     * 2445-2478) are iNav PG_PID_PROFILE (14) data appended after the
     * pid_fw_iterm run, so they form one contiguous tail run with their own
     * names; the tilt limits are the CLI projection of the profile's
     * max_angle_inclination[] and share the run.
     */
    /*
     * iNav PG_PID_PROFILE (14) rows.  mc_* is bank_mc and the fw_* run is
     * bank_fw; the longer fw_iterm_lock_, fw_tpa_time_constant,
     * fw_autotune_ and fw_min_throttle_down_pitch/fw_loiter_direction tokens
     * keep those rows in their own groups.  max_angle_inclination_* is the
     * CLI projection of the profile field.
     */
    {2024, PG_REGISTRY_VERSION_LAYOUT, "pid_banks",
     "mc_,fw_,max_angle_inclination_"},
    /* iNav PG_PID_AUTOTUNE (settings.yaml:2501-2518). */
    {2025, PG_REGISTRY_VERSION_LAYOUT, "pid_autotune", "fw_autotune_"},
    /* iNav PG_NAV_CONFIG fw.* (settings.yaml:3083-3105). */
    {2026, PG_REGISTRY_VERSION_LAYOUT, "nav_fw_config",
     "nav_fw_,nav_land_,nav_landing_bump_detection,nav_min_ground_speed,fw_min_throttle_down_pitch,fw_loiter_direction,nav_emerg_landing_speed,nav_auto_disarm_delay"},
    /*
     * The LP UART (port 3) mirror pair is appended at the table tail so old
     * storage indexes stay valid.  A PG 13 prefix range would then be split,
     * so the exact names take a local group; a longer exact token wins over
     * PG 13's serial_port_ prefix.
     */
    {2027, PG_REGISTRY_VERSION_LAYOUT, "serial_lp_port",
     "serial_port_3_function,serial_port_3_baud"},
    /*
     * Appended RTH block: the append-only table places the iNav PG_NAV_CONFIG
     * general RTH settings after the serial aliases, so they cannot join the
     * mid-table nav_fw run.  The whole contiguous tail run is one local group.
     */
    {2028, PG_REGISTRY_VERSION_LAYOUT, "nav_rth",
     "nav_rth_,safehome_max_distance"},
    {2029, PG_REGISTRY_VERSION_LAYOUT, "advanced_tuning_compat",
     "cruise_power,idle_power,inav_allow_dead_reckoning,nav_auto_speed,"
     "nav_cruise_yaw_rate,nav_manual_speed,nav_max_altitude,"
     "nav_max_auto_speed,nav_user_control_mode,nav_overrides_motor_stop,"
     "nav_min_rth_distance,nav_rth_climb_ignore_emerg,nav_rth_tail_first,"
     "nav_rth_trackback_mode,nav_rth_trackback_distance,"
     "rth_energy_margin,safehome_usage_mode,nav_wp_enforce_altitude,"
     "nav_wp_load_on_boot,nav_wp_max_safe_distance,"
     "nav_wp_mission_restart,nav_wp_radius,"
     "nav_mc_althold_throttle,nav_mc_auto_climb_rate,nav_mc_bank_angle,"
     "nav_mc_braking_bank_angle,nav_mc_braking_boost_disengage_speed,"
     "nav_mc_braking_boost_factor,nav_mc_braking_boost_speed_threshold,"
     "nav_mc_braking_boost_timeout,nav_mc_braking_disengage_speed,"
     "nav_mc_braking_speed_threshold,nav_mc_braking_timeout,"
     "nav_mc_hover_thr,nav_mc_manual_climb_rate,nav_mc_wp_slowdown"},
    /*
     * iNav owns the primary window in PG_RX_CONFIG (24) and the _rx2 trio in
     * PG_RX2_CONFIG (129).  Both source groups sit mid-table while these five
     * names are the append-only tail run, so they take one local id instead of
     * splitting an existing range.
     */
    {2030, PG_REGISTRY_VERSION_LAYOUT, "failsafe_window",
     "failsafe_channel,failsafe_min,failsafe_max,failsafe_min_rx2,"
     "failsafe_max_rx2"},
    /*
     * iNav owns mag_declination in PG_COMPASS_CONFIG (40), but group 40 owns
     * the magzero_/maggain_ tail run and declination is a separate row before
     * it.  Splitting PG 40 would make its range unadvertisable, so the exact
     * name takes a local tail group.
     */
    {2031, PG_REGISTRY_VERSION_LAYOUT, "compass_declination",
     "mag_declination"},
    /*
     * iNav owns these three GPS settings in PG_GPS_CONFIG (30), but the
     * append-only table puts them after the raw maggain_ run.  A PG 30 prefix
     * range would then be split, so the contiguous tail run takes a local
     * group with the exact names; each is longer than "gps_" and therefore
     * wins the longest-token resolution.
     */
    {2032, PG_REGISTRY_VERSION_LAYOUT, "gps_tail",
     "gps_dyn_model,gps_min_sats,gps_auto_baud_max_supported,"
     "failsafe_gps_fix_estimation_delay,inav_allow_gps_fix_estimation,"
     "nav_position_timeout"},
    /* iNav PG_ARMING_CONFIG tail names (settings.yaml:1545-1559). */
    {2033, PG_REGISTRY_VERSION_LAYOUT, "arming_config",
     "fixed_wing_auto_arm,disarm_always,switch_disarm_delay"},
    /*
     * iNav owns min_check/max_check/rx_max_usec in PG_RX_CONFIG (24), but the
     * append-only table puts them after the rangefinder tail while
     * serialrx_/rx_min_usec sit mid-table.  PG 24 and rx_bounds would then be
     * split, so the final contiguous run takes a local group.
     */
    {2034, PG_REGISTRY_VERSION_LAYOUT, "rx_bounds_tail",
     "min_check,max_check,rx_max_usec"},
    {2035, PG_REGISTRY_VERSION_LAYOUT, "arming_calibration_tail",
     "init_gyro_cal,baro_cal_tolerance,small_angle,prearm_timeout,"
     "nav_use_fw_yaw_control,ibus_telemetry_type"},
    /* iNav PG_REVERSIBLE_MOTORS_CONFIG and 3d_deadband_throttle tail run. */
    {2036, PG_REGISTRY_VERSION_LAYOUT, "reversible_motors",
     "3d_deadband_low,3d_deadband_high,3d_neutral,3d_deadband_throttle"},
    /*
     * iNav owns motor_poles in PG_MOTOR_CONFIG (6), but the append-only
     * parameter table places it at the tail after other groups.  A local tail
     * group keeps the contiguous-span invariant without merging it into the
     * mid-table motor_control group or advertising a split PG 6.
     */
    {2037, PG_REGISTRY_VERSION_LAYOUT, "motor_params", "motor_poles"},
    /*
     * iNav owns servo_protocol in PG_SERVO_CONFIG (52), but the append-only
     * C1 table places it after motor_poles.  The tail group keeps the
     * parameter contiguous without splitting the PG 52 servo_lpf_hz run.
     */
    {2038, PG_REGISTRY_VERSION_LAYOUT, "servo_protocol_config",
     "servo_protocol"},
    /*
     * iNav owns report_cell_voltage in PG_TELEMETRY_CONFIG (31,
     * parameter_group_ids.h:50), but the append-only C1 table places it after
     * servo_protocol.  The tail group keeps the parameter contiguous without
     * registering a partial PG 31 or splitting an existing group.
     */
    {2039, PG_REGISTRY_VERSION_LAYOUT, "telemetry_report_cell_voltage",
     "report_cell_voltage"},
};

static int groupCount(void)
{
    return (int)(sizeof(s_groups) / sizeof(s_groups[0]));
}

/*
 * A prefix list is one or more prefixes separated by commas; a plain single
 * prefix (every pre-r50 entry) is a one-token list and behaves as before.
 * The longest matching token wins, not the first group: PG 1 and PG 2011
 * both need that so failsafe_throttle stays out of the broader failsafe set.
 */
static size_t prefixMatchLength(const char *name, const char *prefixList)
{
    const char *token = prefixList;
    size_t best = 0;

    if (name == NULL || prefixList == NULL) {
        return 0;
    }
    while (*token != '\0') {
        const char *comma = strchr(token, ',');
        size_t length = comma != NULL ? (size_t)(comma - token) : strlen(token);

        if (length > best && strncmp(name, token, length) == 0) {
            best = length;
        }
        if (comma == NULL) {
            break;
        }
        token = comma + 1;
    }
    return best;
}

static uint16_t paramStorageSize(paramType_t type)
{
    switch (type) {
    case PARAM_U8:
    case PARAM_BOOL:
        return 1;
    case PARAM_U16:
    case PARAM_I16:
        return 2;
    case PARAM_U32:
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    default:
        return 4;
    }
}

int pgRegistryCount(void)
{
    return groupCount();
}

const pgRegistryEntry_t *pgRegistryAt(int index)
{
    if (index < 0 || index >= groupCount()) {
        return NULL;
    }
    return &s_groups[index];
}

const pgRegistryEntry_t *pgRegistryFind(uint16_t id)
{
    for (int i = 0; i < groupCount(); i++) {
        if (s_groups[i].id == id) {
            return &s_groups[i];
        }
    }
    return NULL;
}

const pgRegistryEntry_t *pgRegistryFindByParam(const char *paramName)
{
    const pgRegistryEntry_t *best = NULL;
    size_t bestLength = 0;

    for (int i = 0; i < groupCount(); i++) {
        size_t length =
            prefixMatchLength(paramName, s_groups[i].paramPrefix);

        if (length > bestLength) {
            bestLength = length;
            best = &s_groups[i];
        }
    }
    return best;
}

static bool paramOwnedBy(const pgRegistryEntry_t *entry, const char *name)
{
    return entry != NULL && pgRegistryFindByParam(name) == entry;
}

uint16_t pgRegistrySize(const pgRegistryEntry_t *entry)
{
    uint16_t size = 0;

    if (entry == NULL || entry->paramPrefix == NULL) {
        return 0;
    }
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        if (def != NULL && paramOwnedBy(entry, def->name)) {
            size = (uint16_t)(size + paramStorageSize(def->type));
        }
    }
    return size;
}

bool pgRegistryDescribe(int index, uint16_t *id, const char **name,
                        uint16_t *size, uint16_t *version)
{
    const pgRegistryEntry_t *entry = pgRegistryAt(index);

    if (entry == NULL) {
        return false;
    }
    if (id != NULL) {
        *id = entry->id;
    }
    if (name != NULL) {
        *name = entry->name;
    }
    if (size != NULL) {
        *size = pgRegistrySize(entry);
    }
    if (version != NULL) {
        *version = entry->version;
    }
    return true;
}

bool pgRegistryParamRange(const pgRegistryEntry_t *entry, uint16_t *start,
                          uint16_t *end)
{
    int first = -1;
    int last = -1;

    if (entry == NULL || entry->paramPrefix == NULL) {
        return false;
    }
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        if (def == NULL || !paramOwnedBy(entry, def->name)) {
            continue;
        }
        if (first < 0) {
            first = i;
        } else if (i != last + 1) {
            /*
             * PG_LIST can carry one (start, end) span per pgId
             * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:3502-3524) and the Configurator
             * labels every index inside that span with this pgId, so a group
             * whose parameters are split must not be advertised at all. The
             * alternative, emitting the enclosing min..max range, is the
             * silent mislabel/mis-write this check exists to prevent.
             */
            return false;
        }
        last = i;
    }
    if (first < 0) {
        return false;
    }
    if (start != NULL) {
        *start = (uint16_t)first;
    }
    if (end != NULL) {
        *end = (uint16_t)last;
    }
    return true;
}
