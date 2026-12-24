/* Minimal paramBind() for host targets that keep their own paramGet() stub.
 * It copies the current stub value into the bound field and records the field
 * so stub-driven parameter writes (paramBindStubSet) reach the module. */
#include "config/param.h"

#include <stddef.h>
#include <string.h>

typedef struct {
    const char *name;
    void *field;
    uint8_t width;
} paramBindStub_t;

static paramBindStub_t s_binds[64];
static size_t s_bindCount;
static uint32_t s_tableGeneration;

static uint8_t bindWidth(const char *name)
{
    static const char *const u8Names[] = {
        "nav_fw_wp_turn_smoothing", "nav_fw_wp_tracking_accuracy",
        "nav_fw_wp_tracking_max_angle", "nav_rth_alt_mode",
        "nav_rth_climb_first", "nav_rth_climb_first_stage_mode",
        "nav_rth_use_linear_descent", "nav_rth_allow_landing",
        "nav_rth_alt_control_override", "nav_position_timeout",
        "safehome_usage_mode", "nav_fw_pitch2thr_smoothing",
        "nav_fw_pitch2thr", "nav_min_ground_speed",
        "nav_fw_allow_manual_thr_increase", "nav_fw_alt_control_response",
        "nav_fw_climb_angle", "nav_fw_dive_angle",
        "nav_fw_control_smoothness", "fw_loiter_direction",
        "nav_fw_bank_angle", "nav_use_fw_yaw_control",
        "nav_fw_yaw_deadband", "fw_autotune_min_stick",
        "fw_autotune_rate_adjustment", "fw_autotune_max_rate_deflection",
        "nav_fw_launch_max_angle", "nav_fw_launch_wiggle_to_wake_idle",
        "nav_fw_launch_climb_angle", "nav_fw_launch_manual_throttle",
    };
    static const char *const u16Names[] = {
        "nav_wp_radius", "nav_wp_enforce_altitude", "nav_rth_abort_threshold",
        "nav_fw_loiter_radius", "nav_rth_altitude",
        "nav_rth_climb_first_stage_altitude", "nav_rth_home_altitude",
        "nav_rth_linear_descent_start_distance",
        "nav_fw_launch_land_abort_deadband", "nav_emerg_landing_speed",
        "nav_wp_max_safe_distance", "nav_max_altitude",
        "nav_min_rth_distance", "nav_land_minalt_vspd",
        "nav_land_maxalt_vspd", "nav_land_slowdown_minalt",
        "nav_land_slowdown_maxalt", "safehome_max_distance",
        "nav_fw_pitch2thr_threshold", "nav_fw_cruise_thr",
        "nav_fw_min_thr", "nav_fw_max_thr",
        "nav_fw_land_final_approach_pitch2throttle_mod",
        "max_throttle", "nav_fw_auto_climb_rate",
        "nav_fw_pos_hdg_pidsum_limit",
        "nav_fw_launch_thr", "nav_fw_launch_idle_thr",
        "nav_fw_launch_velocity", "nav_fw_launch_accel",
        "nav_fw_launch_detect_time", "nav_fw_launch_idle_motor_delay",
        "nav_fw_launch_motor_delay", "nav_fw_launch_spinup_time",
        "nav_fw_launch_end_time", "nav_fw_launch_min_time",
        "nav_fw_launch_timeout", "nav_fw_launch_max_altitude",
        "nav_fw_land_glide_alt", "nav_fw_land_flare_alt",
        "nav_fw_land_max_tailwind",
    };

    for (size_t i = 0; i < sizeof(u8Names) / sizeof(u8Names[0]); i++) {
        if (strcmp(name, u8Names[i]) == 0) {
            return 1;
        }
    }
    for (size_t i = 0; i < sizeof(u16Names) / sizeof(u16Names[0]); i++) {
        if (strcmp(name, u16Names[i]) == 0) {
            return 2;
        }
    }
    return 4;
}


static const struct {
    const char *name;
    int32_t value;
} s_paramDefaults[] = {
    {"nav_wp_radius", 100},
    {"nav_fw_wp_turn_smoothing", 0},
    {"nav_wp_enforce_altitude", 0},
    {"nav_rth_abort_threshold", 50000},
    {"nav_fw_loiter_radius", 7500},
    {"nav_fw_wp_tracking_accuracy", 0},
    {"nav_fw_wp_tracking_max_angle", 60},
    {"nav_rth_altitude", 1000},
    {"nav_rth_alt_mode", 4},
    {"nav_rth_climb_first", 1},
    {"nav_rth_climb_first_stage_mode", 0},
    {"nav_rth_climb_first_stage_altitude", 0},
    {"nav_rth_home_altitude", 0},
    {"nav_rth_linear_descent_start_distance", 0},
    {"nav_rth_use_linear_descent", 0},
    {"nav_rth_allow_landing", 1},
    {"nav_rth_alt_control_override", 0},
    {"nav_fw_launch_land_abort_deadband", 100},
    {"failsafe_fw_roll_angle", -200},
    {"failsafe_fw_yaw_rate", -45},
    {"nav_emerg_landing_speed", 500},
    {"failsafe_fw_pitch_angle", 100},
    {"nav_wp_max_safe_distance", 100},
    {"nav_max_altitude", 0},
    {"nav_min_rth_distance", 500},
    {"nav_position_timeout", 5},
    {"nav_land_minalt_vspd", 50},
    {"nav_land_maxalt_vspd", 200},
    {"nav_land_slowdown_minalt", 500},
    {"nav_land_slowdown_maxalt", 2000},
    {"safehome_usage_mode", 1},
    {"safehome_max_distance", 20000},
    {"nav_fw_land_approach_length", 35000},
    {"nav_fw_land_final_approach_pitch2throttle_mod", 100},
    {"nav_fw_land_glide_alt", 200},
    {"nav_fw_land_flare_alt", 150},
    {"nav_fw_land_flare_pitch", 8},
    {"nav_fw_land_max_tailwind", 140},
    {"nav_fw_land_glide_pitch", 0},
    {"nav_fw_launch_thr", 1700},
    {"nav_fw_launch_idle_thr", 1000},
    {"nav_fw_launch_velocity", 300},
    {"nav_fw_launch_accel", 1863},
    {"nav_fw_launch_max_angle", 45},
    {"nav_fw_launch_detect_time", 40},
    {"nav_fw_launch_idle_motor_delay", 0},
    {"nav_fw_launch_wiggle_to_wake_idle", 0},
    {"nav_fw_launch_motor_delay", 500},
    {"nav_fw_launch_spinup_time", 100},
    {"nav_fw_launch_end_time", 3000},
    {"nav_fw_launch_min_time", 0},
    {"nav_fw_launch_timeout", 5000},
    {"nav_fw_launch_max_altitude", 0},
    {"nav_fw_launch_climb_angle", 18},
    {"nav_fw_launch_manual_throttle", 0},
};

static bool defaultFor(const char *name, int32_t *out)
{
    for (size_t i = 0; i < sizeof(s_paramDefaults) / sizeof(s_paramDefaults[0]);
         i++) {
        if (strcmp(name, s_paramDefaults[i].name) == 0) {
            *out = s_paramDefaults[i].value;
            return true;
        }
    }
    return false;
}

static void writeField(void *field, uint8_t width, int32_t value)
{
    if (width == 1) {
        *(uint8_t *)field = (uint8_t)value;
    } else if (width == 2) {
        *(uint16_t *)field = (uint16_t)value;
    } else {
        *(int32_t *)field = value;
    }
}

bool paramBind(const char *name, void *field)
{
    int32_t value;

    if (name == NULL || field == NULL) {
        return false;
    }
    for (size_t i = 0; i < s_bindCount; i++) {
        if (strcmp(s_binds[i].name, name) == 0) {
            s_binds[i].field = field;
            if (paramGet(name, &value) || defaultFor(name, &value)) {
                writeField(field, s_binds[i].width, value);
            }
            return true;
        }
    }
    if (s_bindCount >= sizeof(s_binds) / sizeof(s_binds[0])) {
        return false;
    }
    s_binds[s_bindCount].name = name;
    s_binds[s_bindCount].field = field;
    s_binds[s_bindCount].width = bindWidth(name);
    s_bindCount++;
    if (paramGet(name, &value) || defaultFor(name, &value)) {
        writeField(field, s_binds[s_bindCount - 1].width, value);
    }
    return true;
}

void paramBindStubSet(const char *name, int32_t value)
{
    for (size_t i = 0; i < s_bindCount; i++) {
        if (strcmp(s_binds[i].name, name) == 0) {
            writeField(s_binds[i].field, s_binds[i].width, value);
            return;
        }
    }
}

void paramBindStubReset(void)
{
    s_bindCount = 0;
    ++s_tableGeneration;
}

uint32_t paramTableGeneration(void)
{
    return s_tableGeneration;
}
