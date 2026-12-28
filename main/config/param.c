/*
 * C1 parameter table implementation. Defaults are owned by param_defaults.c;
 * this file owns the live storage and maps defaults onto it.
 */
#include "param.h"
#include "param_defaults.h"

#include <stddef.h>

#define PARAM_MAX_ENTRIES 400
#define PARAM_TABLE_VERSION 18u

/*
 * The table itself is the authority on stored bounds; the logger is optional so
 * the reduced link targets that compile param.c without fc_log.c still resolve.
 */
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

typedef union {
    uint8_t u8;
    uint16_t u16;
    uint32_t u32;
    int32_t i32;
    bool b;
} paramStorage_t;

static paramStorage_t s_storage[PARAM_MAX_ENTRIES];
static paramDef_t s_table[PARAM_MAX_ENTRIES];
static bool s_channelFallbackLogged[PARAM_MAX_ENTRIES];
static int s_count;
static bool s_initialized;
static uint32_t s_changeCount;
static uint32_t s_tableGeneration;
static paramRuntimeGuard_t s_runtimeGuard;

/*
 * Enum value tables, in the iNav lookup-table shape: value N is named by
 * values[N] and the valid range is 0..count-1 (settings.c:262-275).  The
 * spellings mirror the runtime authorities portFunctionName() and
 * portProviderName() in main/config/port_config.c; test_console pins that
 * equality.  iNav has no per-port function setting (it configures ports with a
 * function bitmask, io/serial.h:31-60) and its serial_rx table orders the
 * provider names differently (settings.yaml:27), so both value sets are local;
 * see docs/fc/components/c1-param-table.md section 10.
 */
static const char *const s_portFunctionNames[] = {
    "NONE",
    "MSP",
    "SERIAL_RX",
    "IBUS_MASTER",
    "GNSS",
    "ESC_SENSOR",
    "SBUS_OUTPUT",
    "TELEMETRY_IBUS",
};

static const char *const s_portProviderNames[] = {
    "CRSF",
    "IBUS",
    "SBUS",
    "JETIEXBUS",
};

static const paramEnum_t s_portFunctionEnum = {
    s_portFunctionNames,
    (uint16_t)(sizeof(s_portFunctionNames) / sizeof(s_portFunctionNames[0])),
};

static const paramEnum_t s_portProviderEnum = {
    s_portProviderNames,
    (uint16_t)(sizeof(s_portProviderNames) / sizeof(s_portProviderNames[0])),
};

/*
 * Sensor hardware lookups, copied from iNav's settings.yaml tables
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/settings.yaml:6-22) and the sensor enums they name:
 * accelerationSensor_e (sensors/acceleration.h:35-49), baroSensor_e
 * (sensors/barometer.h:24-37), magSensor_e (sensors/compass.h:29-46),
 * pitotSensor_e (sensors/pitotmeter.h:31-40) and rangefinderType_e
 * (sensors/rangefinder.h:24-34).  i2c_speed is iNav's I2CSpeed index, not a
 * frequency: 0 = 400 kHz (drivers/bus_i2c.h:31-34).
 *
 * Index N is the stored parameter value.  The stored min/max stay 0..255 in
 * param_defaults.c; only the MSP2/CLI surfaces treat count-1 as the bound, the
 * same split the port tables above use.
 *
 * Guarded like the parameter block itself: param_defaults.c omits these seven
 * entries under PARAM_DEFAULTS_NO_MIXER (the reduced console fixture), and a
 * binding for an absent parameter makes paramInit() fail.
 */
#ifndef PARAM_DEFAULTS_NO_MIXER
/*
 * receiver_type table of the local iNav fork (settings.yaml:25-28).  Only
 * NONE and SERIAL select a receiver instance in this firmware; MSP and
 * SIM (SITL) are stored for fork parity and leave the instance idle.
 */
static const char *const s_receiverTypeNames[] = {
    "NONE",
    "SERIAL",
    "MSP",
    "SIM (SITL)",
};

static const paramEnum_t s_receiverTypeEnum = {
    s_receiverTypeNames,
    (uint16_t)(sizeof(s_receiverTypeNames) / sizeof(s_receiverTypeNames[0])),
};

static const char *const s_accHardwareNames[] = {
    "NONE", "AUTO", "MPU6000", "MPU6500", "MPU9250", "BMI160", "ICM20689",
    "BMI088", "ICM42605", "BMI270", "LSM6DXX", "MPU6050", "FAKE",
};

static const char *const s_baroHardwareNames[] = {
    "NONE", "AUTO", "BMP085", "MS5611", "BMP280", "MS5607", "LPS25H",
    "SPL06", "BMP388", "DPS310", "B2SMPB", "MSP", "FAKE",
};

static const char *const s_magHardwareNames[] = {
    "NONE", "AUTO", "HMC5883", "AK8975", "MAG3110", "AK8963", "IST8310",
    "QMC5883", "MPU9250", "IST8308", "LIS3MDL", "MSP", "RM3100", "VCM5883",
    "MLX90393", "FAKE",
};

static const char *const s_pitotHardwareNames[] = {
    "NONE", "AUTO", "MS4525", "ADC", "VIRTUAL", "FAKE", "MSP", "DLVR-L10D",
};

static const char *const s_rangefinderHardwareNames[] = {
    "NONE", "SRF10", "VL53L0X", "MSP", "BENEWAKE", "VL53L1X", "US42",
    "TOF10120_I2C", "FAKE", "TERARANGER_EVO", "USD1_V0", "NRA",
};

static const char *const s_opflowHardwareNames[] = {
    "NONE", "CXOF", "MSP", "FAKE",
};

static const char *const s_i2cSpeedNames[] = {
    "400KHZ", "800KHZ", "100KHZ", "200KHZ",
};

static const paramEnum_t s_accHardwareEnum = {
    s_accHardwareNames,
    (uint16_t)(sizeof(s_accHardwareNames) / sizeof(s_accHardwareNames[0])),
};

static const paramEnum_t s_baroHardwareEnum = {
    s_baroHardwareNames,
    (uint16_t)(sizeof(s_baroHardwareNames) / sizeof(s_baroHardwareNames[0])),
};

static const paramEnum_t s_magHardwareEnum = {
    s_magHardwareNames,
    (uint16_t)(sizeof(s_magHardwareNames) / sizeof(s_magHardwareNames[0])),
};

static const paramEnum_t s_pitotHardwareEnum = {
    s_pitotHardwareNames,
    (uint16_t)(sizeof(s_pitotHardwareNames)
               / sizeof(s_pitotHardwareNames[0])),
};

static const paramEnum_t s_rangefinderHardwareEnum = {
    s_rangefinderHardwareNames,
    (uint16_t)(sizeof(s_rangefinderHardwareNames)
               / sizeof(s_rangefinderHardwareNames[0])),
};

static const paramEnum_t s_opflowHardwareEnum = {
    s_opflowHardwareNames,
    (uint16_t)(sizeof(s_opflowHardwareNames)
               / sizeof(s_opflowHardwareNames[0])),
};

static const paramEnum_t s_i2cSpeedEnum = {
    s_i2cSpeedNames,
    (uint16_t)(sizeof(s_i2cSpeedNames) / sizeof(s_i2cSpeedNames[0])),
};

/*
 * iNav 7.1.0-RC1 dynamic_gyro_notch_mode table, values verbatim
 * (src/main/fc/settings.yaml:184-186).  Index 0 is the default 2D mode.
 */
static const char *const s_dynamicNotchModeNames[] = {
    "2D", "3D_R", "3D_P", "3D_Y", "3D_RP", "3D_RY", "3D_PY", "3D",
};

static const paramEnum_t s_dynamicNotchModeEnum = {
    s_dynamicNotchModeNames,
    (uint16_t)(sizeof(s_dynamicNotchModeNames)
               / sizeof(s_dynamicNotchModeNames[0])),
};

#endif

/*
 * The GPS boolean settings live outside PARAM_DEFAULTS_NO_MIXER, so their
 * lookup table must too; the guarded entries above also use it.
 */
static const char *const s_offOnNames[] = {
    "OFF", "ON",
};

/* iNav 8.0 battery_config_structs.h:25-43 value names.  FAKE stays in the
 * current-sensor enum for parity but has no source in this firmware. */
static const char *const s_voltageSensorNames[] = {
    "NONE",
    "ADC",
    "ESC",
};

static const paramEnum_t s_voltageSensorEnum = {
    s_voltageSensorNames,
    (uint16_t)(sizeof(s_voltageSensorNames) /
               sizeof(s_voltageSensorNames[0])),
};

static const char *const s_currentSensorNames[] = {
    "NONE",
    "ADC",
    "VIRTUAL",
    "FAKE",
    "ESC",
    "HALL_ADC",
};

static const paramEnum_t s_currentSensorEnum = {
    s_currentSensorNames,
    (uint16_t)(sizeof(s_currentSensorNames) /
               sizeof(s_currentSensorNames[0])),
};

static const char *const s_batVoltageSourceNames[] = {
    "RAW",
    "SAG_COMP",
};

static const paramEnum_t s_batVoltageSourceEnum = {
    s_batVoltageSourceNames,
    (uint16_t)(sizeof(s_batVoltageSourceNames) /
               sizeof(s_batVoltageSourceNames[0])),
};

static const paramEnum_t s_offOnEnum = {
    s_offOnNames,
    (uint16_t)(sizeof(s_offOnNames) / sizeof(s_offOnNames[0])),
};

/*
 * motor_pwm_protocol follows the settings.yaml:31-32 *lookup table* order,
 * not iNav's C enum in flight/mixer.h: STANDARD=0, ONESHOT125=1, MULTISHOT=2,
 * BRUSHED=3, DSHOT150=4, DSHOT300=5, DSHOT600=6.  The table lives outside the
 * PARAM_DEFAULTS_NO_MIXER guard because the parameter is appended outside it.
 */
static const char *const s_motorPwmProtocolNames[] = {
    "STANDARD", "ONESHOT125", "MULTISHOT", "BRUSHED",
    "DSHOT150", "DSHOT300", "DSHOT600",
};

static const paramEnum_t s_motorPwmProtocolEnum = {
    s_motorPwmProtocolNames,
    (uint16_t)(sizeof(s_motorPwmProtocolNames)
               / sizeof(s_motorPwmProtocolNames[0])),
};

/* iNav 8.0 settings.yaml:37-38 table: PWM=0, SBUS=1, SBUS_PWM=2. */
static const char *const s_servoProtocolNames[] = {
    "PWM", "SBUS", "SBUS_PWM",
};

static const paramEnum_t s_servoProtocolEnum = {
    s_servoProtocolNames,
    (uint16_t)(sizeof(s_servoProtocolNames)
               / sizeof(s_servoProtocolNames[0])),
};

/*
 * iNav settings.yaml tables, index N is the stored parameter value.
 *
 * align_mag: settings.yaml:2-3, the same order as sensorAlignment_e.
 * gps_provider: settings.yaml:50-52, identical to iNav 8.0 io/gps.h:33-39:
 * UBLOX=0, MSP=1, FAKE=2, NMEA=3.
 * gps_sbas_mode: settings.yaml:49-50, identical to io/gps.h:44-52.
 */
static const char *const s_alignMagNames[] = {
    "DEFAULT", "CW0", "CW90", "CW180", "CW270",
    "CW0FLIP", "CW90FLIP", "CW180FLIP", "CW270FLIP",
};

static const paramEnum_t s_alignMagEnum = {
    s_alignMagNames,
    (uint16_t)(sizeof(s_alignMagNames) / sizeof(s_alignMagNames[0])),
};

static const char *const s_gpsProviderNames[] = {
    "UBLOX", "MSP", "FAKE", "NMEA",
};

static const paramEnum_t s_gpsProviderEnum = {
    s_gpsProviderNames,
    (uint16_t)(sizeof(s_gpsProviderNames) / sizeof(s_gpsProviderNames[0])),
};

static const char *const s_gpsSbasModeNames[] = {
    "AUTO", "EGNOS", "WAAS", "MSAS", "GAGAN", "SPAN", "NONE",
};

static const paramEnum_t s_gpsSbasModeEnum = {
    s_gpsSbasModeNames,
    (uint16_t)(sizeof(s_gpsSbasModeNames) / sizeof(s_gpsSbasModeNames[0])),
};

/* iNav io/gps.h:54-62 dynModel_e order. */
static const char *const s_gpsDynModelNames[] = {
    "PEDESTRIAN", "AUTOMOTIVE", "AIR_1G", "AIR_2G", "AIR_4G", "SEA", "MOWER",
};

static const paramEnum_t s_gpsDynModelEnum = {
    s_gpsDynModelNames,
    (uint16_t)(sizeof(s_gpsDynModelNames) / sizeof(s_gpsDynModelNames[0])),
};

/* iNav settings.yaml:192-194 baud lookup, index N is the stored parameter. */
static const char *const s_gpsAutoBaudMaxNames[] = {
    "115200", "57600", "38400", "19200", "9600", "230400", "460800", "921600",
};

static const paramEnum_t s_gpsAutoBaudMaxEnum = {
    s_gpsAutoBaudMaxNames,
    (uint16_t)(sizeof(s_gpsAutoBaudMaxNames)
               / sizeof(s_gpsAutoBaudMaxNames[0])),
};

/* iNav airmodeHandlingType_e and settings.yaml:135 value order. */
static const char *const s_airmodeTypeNames[] = {
    "STICK_CENTER",
    "THROTTLE_THRESHOLD",
    "STICK_CENTER_ONCE",
};

static const paramEnum_t s_airmodeTypeEnum = {
    s_airmodeTypeNames,
    (uint16_t)(sizeof(s_airmodeTypeNames) / sizeof(s_airmodeTypeNames[0])),
};

/* iNav settings.yaml:143 pidTypeTable and pid.h:75-80 pidType_e order. */
static const char *const s_pidTypeNames[] = {
    "NONE",
    "PID",
    "PIFF",
    "AUTO",
};

static const paramEnum_t s_pidTypeEnum = {
    s_pidTypeNames,
    (uint16_t)(sizeof(s_pidTypeNames) / sizeof(s_pidTypeNames[0])),
};

/* iNav settings.yaml:168 autotune_rate_adjustment table order. */
static const char *const s_autotuneRateAdjustmentNames[] = {
    "FIXED",
    "LIMIT",
    "AUTO",
};

static const paramEnum_t s_autotuneRateAdjustmentEnum = {
    s_autotuneRateAdjustmentNames,
    (uint16_t)(sizeof(s_autotuneRateAdjustmentNames) /
               sizeof(s_autotuneRateAdjustmentNames[0])),
};

/* iNav settings.yaml:61 direction table order. */
static const char *const s_directionNames[] = {
    "RIGHT",
    "LEFT",
    "YAW",
};

static const paramEnum_t s_directionEnum = {
    s_directionNames,
    (uint16_t)(sizeof(s_directionNames) / sizeof(s_directionNames[0])),
};

/*
 * iNav 8.0 RTH lookup tables (settings.yaml:65-67,103,174,2825-2915).  The
 * indexes are the stored parameter values, exactly as settings.yaml defines
 * them, so the Configurator and CLI see the iNav names.
 */
static const char *const s_rthAltModeNames[] = {
    "CURRENT", "EXTRA", "FIXED", "MAX", "AT_LEAST",
};

static const paramEnum_t s_rthAltModeEnum = {
    s_rthAltModeNames,
    (uint16_t)(sizeof(s_rthAltModeNames) / sizeof(s_rthAltModeNames[0])),
};

static const char *const s_rthClimbFirstStageModeNames[] = {
    "AT_LEAST", "EXTRA",
};

static const paramEnum_t s_rthClimbFirstStageModeEnum = {
    s_rthClimbFirstStageModeNames,
    (uint16_t)(sizeof(s_rthClimbFirstStageModeNames) /
               sizeof(s_rthClimbFirstStageModeNames[0])),
};

static const char *const s_rthAllowLandingNames[] = {
    "NEVER", "ALWAYS", "FS_ONLY",
};

static const paramEnum_t s_rthAllowLandingEnum = {
    s_rthAllowLandingNames,
    (uint16_t)(sizeof(s_rthAllowLandingNames) /
               sizeof(s_rthAllowLandingNames[0])),
};

static const char *const s_rthClimbFirstNames[] = {
    "OFF", "ON", "ON_FW_SPIRAL",
};

static const paramEnum_t s_rthClimbFirstEnum = {
    s_rthClimbFirstNames,
    (uint16_t)(sizeof(s_rthClimbFirstNames) /
               sizeof(s_rthClimbFirstNames[0])),
};

static const char *const s_rthOffOnNames[] = {
    "OFF", "ON",
};

static const paramEnum_t s_rthOffOnEnum = {
    s_rthOffOnNames,
    (uint16_t)(sizeof(s_rthOffOnNames) / sizeof(s_rthOffOnNames[0])),
};

/*
 * iNav 8.0.0 lookup tables for the appended Advanced Tuning block
 * (settings.yaml:57-58,157-159,165-167,171-179,183-191,207-211,2529,2519,
 * 2753,2770,2652,2587,2563,3049).  Index N is the stored parameter value; only
 * the MSP2/CLI enum surfaces use count-1 as their bound.
 */
static const char *const s_navUserControlModeNames[] = {
    "ATTI", "CRUISE",
};

static const paramEnum_t s_navUserControlModeEnum = {
    s_navUserControlModeNames,
    (uint16_t)(sizeof(s_navUserControlModeNames)
               / sizeof(s_navUserControlModeNames[0])),
};

static const char *const s_navMcAltHoldThrottleNames[] = {
    "STICK", "MID_STICK", "HOVER",
};

static const paramEnum_t s_navMcAltHoldThrottleEnum = {
    s_navMcAltHoldThrottleNames,
    (uint16_t)(sizeof(s_navMcAltHoldThrottleNames)
               / sizeof(s_navMcAltHoldThrottleNames[0])),
};

static const char *const s_rthTrackbackModeNames[] = {
    "OFF", "ON", "FS",
};

static const paramEnum_t s_rthTrackbackModeEnum = {
    s_rthTrackbackModeNames,
    (uint16_t)(sizeof(s_rthTrackbackModeNames)
               / sizeof(s_rthTrackbackModeNames[0])),
};

static const char *const s_safehomeUsageModeNames[] = {
    "OFF", "RTH", "RTH_FS",
};

static const paramEnum_t s_safehomeUsageModeEnum = {
    s_safehomeUsageModeNames,
    (uint16_t)(sizeof(s_safehomeUsageModeNames)
               / sizeof(s_safehomeUsageModeNames[0])),
};

static const char *const s_navOverridesMotorStopNames[] = {
    "OFF_ALWAYS", "OFF", "AUTO_ONLY", "ALL_NAV",
};

static const paramEnum_t s_navOverridesMotorStopEnum = {
    s_navOverridesMotorStopNames,
    (uint16_t)(sizeof(s_navOverridesMotorStopNames)
               / sizeof(s_navOverridesMotorStopNames[0])),
};

static const char *const s_navFwWpTurnSmoothingNames[] = {
    "OFF", "ON", "ON-CUT",
};

static const paramEnum_t s_navFwWpTurnSmoothingEnum = {
    s_navFwWpTurnSmoothingNames,
    (uint16_t)(sizeof(s_navFwWpTurnSmoothingNames)
               / sizeof(s_navFwWpTurnSmoothingNames[0])),
};

static const char *const s_navWpMissionRestartNames[] = {
    "START", "RESUME", "SWITCH",
};

static const paramEnum_t s_navWpMissionRestartEnum = {
    s_navWpMissionRestartNames,
    (uint16_t)(sizeof(s_navWpMissionRestartNames)
               / sizeof(s_navWpMissionRestartNames[0])),
};

/*
 * Enum metadata is bound by parameter name; the value, bounds and default stay
 * in param_defaults.c, so the two tables cannot disagree about a value.
 * paramInit() refuses a binding whose parameter is absent, so a typo fails at
 * startup instead of silently dropping the metadata.
 */
typedef struct {
    const char *name;
    const paramEnum_t *enums;
} paramEnumBinding_t;

static const paramEnumBinding_t s_enumBindings[] = {
    {"serial_port_0_function", &s_portFunctionEnum},
    {"serial_port_1_function", &s_portFunctionEnum},
    {"serial_port_2_function", &s_portFunctionEnum},
    {"serial_port_3_function", &s_portFunctionEnum},
    {"serialrx_provider", &s_portProviderEnum},
#ifndef PARAM_DEFAULTS_NO_MIXER
    {"receiver_type", &s_receiverTypeEnum},
    {"receiver2_type", &s_receiverTypeEnum},
    {"serialrx_provider_rx2", &s_portProviderEnum},
    {"acc_hardware", &s_accHardwareEnum},
    {"baro_hardware", &s_baroHardwareEnum},
    {"mag_hardware", &s_magHardwareEnum},
    {"pitot_hardware", &s_pitotHardwareEnum},
    {"rangefinder_hardware", &s_rangefinderHardwareEnum},
    {"opflow_hardware", &s_opflowHardwareEnum},
    {"i2c_speed", &s_i2cSpeedEnum},
    {"dynamic_gyro_notch_mode", &s_dynamicNotchModeEnum},
    {"ledstrip_visual_beeper", &s_offOnEnum},
    {"vbat_meter_type", &s_voltageSensorEnum},
    {"current_meter_type", &s_currentSensorEnum},
    {"bat_voltage_src", &s_batVoltageSourceEnum},
    {"feature_beeper", &s_offOnEnum},
    {"feature_status_led", &s_offOnEnum},
#endif
    {"motor_pwm_protocol", &s_motorPwmProtocolEnum},
    {"servo_protocol", &s_servoProtocolEnum},
    {"airmode_type", &s_airmodeTypeEnum},
    {"pid_type", &s_pidTypeEnum},
    {"fw_autotune_rate_adjustment", &s_autotuneRateAdjustmentEnum},
    {"fw_loiter_direction", &s_directionEnum},
    {"align_mag", &s_alignMagEnum},
    {"gps_provider", &s_gpsProviderEnum},
    {"gps_sbas_mode", &s_gpsSbasModeEnum},
    {"gps_dyn_model", &s_gpsDynModelEnum},
    {"gps_auto_baud_max_supported", &s_gpsAutoBaudMaxEnum},
    {"gps_auto_config", &s_offOnEnum},
    {"gps_auto_baud", &s_offOnEnum},
    {"gps_ublox_use_galileo", &s_offOnEnum},
    {"gps_ublox_use_beidou", &s_offOnEnum},
    {"gps_ublox_use_glonass", &s_offOnEnum},
    {"nav_rth_alt_mode", &s_rthAltModeEnum},
    {"nav_rth_climb_first_stage_mode", &s_rthClimbFirstStageModeEnum},
    {"nav_rth_allow_landing", &s_rthAllowLandingEnum},
    {"nav_rth_climb_first", &s_rthClimbFirstEnum},
    {"nav_rth_alt_control_override", &s_rthOffOnEnum},
    {"nav_rth_use_linear_descent", &s_rthOffOnEnum},
    {"nav_user_control_mode", &s_navUserControlModeEnum},
    {"nav_mc_althold_throttle", &s_navMcAltHoldThrottleEnum},
    {"nav_rth_trackback_mode", &s_rthTrackbackModeEnum},
    {"safehome_usage_mode", &s_safehomeUsageModeEnum},
    {"nav_overrides_motor_stop", &s_navOverridesMotorStopEnum},
    {"nav_fw_wp_turn_smoothing", &s_navFwWpTurnSmoothingEnum},
    {"nav_wp_mission_restart", &s_navWpMissionRestartEnum},
    {"nav_fw_allow_manual_thr_increase", &s_offOnEnum},
    {"nav_fw_soaring_motor_stop", &s_offOnEnum},
    {"nav_mc_wp_slowdown", &s_offOnEnum},
    {"nav_rth_climb_ignore_emerg", &s_offOnEnum},
    {"nav_rth_tail_first", &s_offOnEnum},
    {"nav_wp_load_on_boot", &s_offOnEnum},
};

static char lowerAscii(char c)
{
    if (c >= 'A' && c <= 'Z') {
        return (char)(c - 'A' + 'a');
    }
    return c;
}

static bool nameEquals(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (lowerAscii(*a) != lowerAscii(*b)) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

static bool mapDefaultType(paramDefaultType_t in, paramType_t *out)
{
    switch (in) {
    case PARAM_DEF_I32:
        *out = PARAM_I32;
        return true;
    case PARAM_DEF_Q16:
        *out = PARAM_Q16;
        return true;
    case PARAM_DEF_Q15:
        *out = PARAM_Q15;
        return true;
    case PARAM_DEF_U8:
        *out = PARAM_U8;
        return true;
    case PARAM_DEF_U16:
        *out = PARAM_U16;
        return true;
    case PARAM_DEF_U32:
        *out = PARAM_U32;
        return true;
    case PARAM_DEF_I16:
        *out = PARAM_I16;
        return true;
    default:
        return false;
    }
}

static void *valuePointer(paramStorage_t *slot, paramType_t type)
{
    switch (type) {
    case PARAM_U8:
        return &slot->u8;
    case PARAM_U16:
        return &slot->u16;
    case PARAM_U32:
        return &slot->u32;
    case PARAM_BOOL:
        return &slot->b;
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    case PARAM_I16:
    default:
        return &slot->i32;
    }
}

static int32_t clampInt32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static int32_t clampForEntry(const paramDef_t *p, int32_t in)
{
    int32_t v = in;

    if (v < p->min) {
        v = p->min;
    }
    if (v > p->max) {
        v = p->max;
    }

    switch (p->type) {
    case PARAM_U8:
        return clampInt32(v, 0, UINT8_MAX);
    case PARAM_U16:
        return clampInt32(v, 0, (int32_t)UINT16_MAX);
    case PARAM_U32:
        return v < 0 ? 0 : v;
    case PARAM_Q15:
    case PARAM_I16:
        return clampInt32(v, INT16_MIN, INT16_MAX);
    case PARAM_BOOL:
        return clampInt32(v, 0, 1);
    case PARAM_I32:
    case PARAM_Q16:
    default:
        return v;
    }
}

/* Runtime access goes through the bound pointer in s_table[].value.  An
 * unbound parameter still points at s_storage[index] (see paramInit), so its
 * behaviour is unchanged. */
static void writeTyped(void *value, paramType_t type, int32_t v)
{
    switch (type) {
    case PARAM_U8:
        *(uint8_t *)value = (uint8_t)v;
        break;
    case PARAM_U16:
        *(uint16_t *)value = (uint16_t)v;
        break;
    case PARAM_U32:
        *(uint32_t *)value = (uint32_t)v;
        break;
    case PARAM_BOOL:
        *(bool *)value = (v != 0);
        break;
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    case PARAM_I16:
    default:
        *(int32_t *)value = v;
        break;
    }
}

static int32_t readTyped(const void *value, paramType_t type)
{
    switch (type) {
    case PARAM_U8:
        return (int32_t)*(const uint8_t *)value;
    case PARAM_U16:
        return (int32_t)*(const uint16_t *)value;
    case PARAM_U32:
        return (int32_t)*(const uint32_t *)value;
    case PARAM_BOOL:
        return *(const bool *)value ? 1 : 0;
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    case PARAM_I16:
    default:
        return *(const int32_t *)value;
    }
}

static void storeValue(int index, int32_t v)
{
    writeTyped(s_table[index].value, s_table[index].type, v);
}

static int32_t loadValue(int index)
{
    return readTyped(s_table[index].value, s_table[index].type);
}

#if defined(TEST_MODE)
static uint32_t s_findIndexCalls;

uint32_t paramFindIndexCount(void)
{
    return s_findIndexCalls;
}

void paramFindIndexReset(void)
{
    s_findIndexCalls = 0;
}
#endif

static int findIndex(const char *name)
{
#if defined(TEST_MODE)
    s_findIndexCalls++;
#endif
    for (int i = 0; i < s_count; ++i) {
        if (nameEquals(s_table[i].name, name)) {
            return i;
        }
    }
    return -1;
}

static const paramEnum_t *enumBinding(const char *name)
{
    for (size_t i = 0; i < sizeof(s_enumBindings) / sizeof(s_enumBindings[0]);
         ++i) {
        if (nameEquals(s_enumBindings[i].name, name)) {
            return s_enumBindings[i].enums;
        }
    }
    return NULL;
}

static bool enumBindingsResolve(void)
{
    for (size_t i = 0; i < sizeof(s_enumBindings) / sizeof(s_enumBindings[0]);
         ++i) {
        if (findIndex(s_enumBindings[i].name) < 0) {
            return false;
        }
    }
    return true;
}

/*
 * Per-parameter value rules consulted by paramSetChecked().  The table grows by
 * rows only; callers never change.  paramSetFromStorage() bypasses it so a dump
 * restore may pass through a temporarily inverted min_command/max_throttle pair.
 */
typedef bool (*paramValueCheck_t)(int32_t in, const char **reason);

static bool checkMinCommand(int32_t in, const char **reason)
{
    int32_t maxThrottle = 0;

    if (!paramGet("max_throttle", &maxThrottle)) {
        return true;
    }
    if (in >= maxThrottle) {
        if (reason != NULL) {
            *reason = "min_command must be below max_throttle";
        }
        return false;
    }
    return true;
}

static bool checkMaxThrottle(int32_t in, const char **reason)
{
    int32_t minCommand = 0;

    if (!paramGet("min_command", &minCommand)) {
        return true;
    }
    if (minCommand >= in) {
        if (reason != NULL) {
            *reason = "min_command must be below max_throttle";
        }
        return false;
    }
    return true;
}

static const struct {
    const char *name;
    paramValueCheck_t check;
} s_paramChecks[] = {
    {"min_command", checkMinCommand},
    {"max_throttle", checkMaxThrottle},
};

bool paramInit(void)
{
    static paramType_t s_types[PARAM_MAX_ENTRIES];

    s_count = 0;
    s_initialized = false;
    /* Monotonic: cached snapshots survive a re-init and must refresh. */
    s_changeCount++;
    s_tableGeneration++;
    for (int i = 0; i < PARAM_MAX_ENTRIES; ++i) {
        s_channelFallbackLogged[i] = false;
    }

    if (g_paramDefaultCount < 0 || g_paramDefaultCount > PARAM_MAX_ENTRIES) {
        return false;
    }

    for (int i = 0; i < g_paramDefaultCount; ++i) {
        const paramDefault_t *d = &g_paramDefaults[i];

        if (d->name == NULL || d->name[0] == '\0') {
            return false;
        }
        if (!mapDefaultType(d->type, &s_types[i])) {
            return false;
        }
        for (int j = 0; j < i; ++j) {
            if (nameEquals(g_paramDefaults[j].name, d->name)) {
                return false;
            }
        }
    }

    for (int i = 0; i < g_paramDefaultCount; ++i) {
        const paramDefault_t *d = &g_paramDefaults[i];

        s_table[i].name = d->name;
        s_table[i].type = s_types[i];
        s_table[i].value = valuePointer(&s_storage[i], s_types[i]);
        s_table[i].min = d->min;
        s_table[i].max = d->max;
        s_table[i].defaultValue = d->defaultValue;
        s_table[i].unit = d->unit;
        s_table[i].enumTable = enumBinding(d->name);
        storeValue(i, clampForEntry(&s_table[i], d->defaultValue));
    }

    s_count = g_paramDefaultCount;
    if (!enumBindingsResolve()) {
        return false;
    }
    s_initialized = true;
    return true;
}

bool paramGet(const char *name, int32_t *out)
{
    if (!s_initialized || name == NULL) {
        return false;
    }

    int index = findIndex(name);
    if (index < 0) {
        return false;
    }

    if (out != NULL) {
        *out = loadValue(index);
    }
    return true;
}

static bool storeParamInternal(const char *name, int32_t in,
                               int32_t *applied, bool runGuard,
                               const char **reason)
{
    if (!s_initialized || name == NULL) {
        return false;
    }

    int index = findIndex(name);
    if (index < 0) {
        return false;
    }

    int32_t v = clampForEntry(&s_table[index], in);
    if (runGuard && s_runtimeGuard != NULL &&
        !s_runtimeGuard(name, v, reason)) {
        return false;
    }
    storeValue(index, v);
    s_changeCount++;

    if (applied != NULL) {
        *applied = v;
    }
    return true;
}

static bool storeParam(const char *name, int32_t in, int32_t *applied)
{
    return storeParamInternal(name, in, applied, false, NULL);
}

bool paramBind(const char *name, void *field)
{
    int index;

    if (!s_initialized || name == NULL || field == NULL) {
        return false;
    }
    index = findIndex(name);
    if (index < 0) {
        return false;
    }
    /* Idempotent re-bind of the same field is allowed (module init can run
     * again after paramInit).  A different external field is a duplicate. */
    if (s_table[index].value == field) {
        return true;
    }
    if (s_table[index].value != (void *)&s_storage[index]) {
        return false;
    }
    {
        int32_t current = loadValue(index);

        s_table[index].value = field;
        writeTyped(field, s_table[index].type, current);
    }
    return true;
}

void paramSetRuntimeGuard(paramRuntimeGuard_t guard)
{
    s_runtimeGuard = guard;
}

bool paramSet(const char *name, int32_t in, int32_t *applied)
{
    return storeParamInternal(name, in, applied, true, NULL);
}

bool paramSetU32Bits(const char *name, uint32_t value)
{
    int index;

    if (!s_initialized || name == NULL) {
        return false;
    }
    index = findIndex(name);
    if (index < 0 || s_table[index].type != PARAM_U32) {
        return false;
    }
    *(uint32_t *)s_table[index].value = value;
    s_changeCount++;
    return true;
}

bool paramSetChecked(const char *name, int32_t in, int32_t *applied,
                     const char **reason)
{
    if (reason != NULL) {
        *reason = NULL;
    }
    if (!s_initialized || name == NULL || findIndex(name) < 0) {
        return false;
    }
    for (size_t i = 0; i < sizeof(s_paramChecks) / sizeof(s_paramChecks[0]);
         ++i) {
        if (nameEquals(s_paramChecks[i].name, name) &&
            !s_paramChecks[i].check(in, reason)) {
            return false;
        }
    }
    return storeParamInternal(name, in, applied, true, reason);
}

bool paramSetFromStorage(const char *name, int32_t value)
{
    int index = findIndex(name);

    if (index >= 0 && s_table[index].type == PARAM_U32) {
        return paramSetU32Bits(name, (uint32_t)value);
    }
    return storeParam(name, value, NULL);
}

/*
 * Frozen legacy mirrors.  The invented pid_<axis>_<term> rows were removed in
 * task 5.4; mc_* and fw_* are the iNav surface.  TODO 3 (mix_*), TODO 7
 * (mode_activation_*) and TODO 8 (battery_capacity*, current_meter_*,
 * bat_voltage_src) append their names here once the PG blocks are the only
 * writers.  Writes to mode_activation_* are refused now that
 * modeActivationConditions is the only source.
 */
#define DEPRECATED_MODE_CONDITION(n) \
    "mode_activation_" #n "_box",   \
    "mode_activation_" #n "_aux",   \
    "mode_activation_" #n "_start", \
    "mode_activation_" #n "_end",

static const char *const s_deprecatedParams[] = {
    DEPRECATED_MODE_CONDITION(1)
    DEPRECATED_MODE_CONDITION(2)
    DEPRECATED_MODE_CONDITION(3)
    DEPRECATED_MODE_CONDITION(4)
    DEPRECATED_MODE_CONDITION(5)
    DEPRECATED_MODE_CONDITION(6)
    DEPRECATED_MODE_CONDITION(7)
    DEPRECATED_MODE_CONDITION(8)
    DEPRECATED_MODE_CONDITION(9)
    DEPRECATED_MODE_CONDITION(10)
    DEPRECATED_MODE_CONDITION(11)
    DEPRECATED_MODE_CONDITION(12)
    "battery_capacity",
    "battery_capacity_warning",
    "battery_capacity_critical",
    "battery_capacity_unit",
    "current_meter_scale",
    "current_meter_offset",
    "current_meter_type",
    "bat_voltage_src",
};

#undef DEPRECATED_MODE_CONDITION

bool paramIsDeprecated(const char *name)
{
    if (name == NULL) {
        return false;
    }
    for (size_t i = 0;
         i < sizeof(s_deprecatedParams) / sizeof(s_deprecatedParams[0]); ++i) {
        if (s_deprecatedParams[i] != NULL &&
            nameEquals(name, s_deprecatedParams[i])) {
            return true;
        }
    }
    return false;
}

bool paramDefaults(void)
{
    if (!s_initialized) {
        return false;
    }

    for (int i = 0; i < s_count; ++i) {
        storeValue(i, clampForEntry(&s_table[i], s_table[i].defaultValue));
    }
    s_changeCount++;
    return true;
}

int paramCount(void)
{
    return s_initialized ? s_count : 0;
}

int paramCapacity(void)
{
    return PARAM_MAX_ENTRIES;
}

const paramDef_t *paramAt(int index)
{
    if (!s_initialized || index < 0 || index >= s_count) {
        return NULL;
    }
    return &s_table[index];
}

uint16_t paramVersion(void)
{
    return PARAM_TABLE_VERSION;
}

uint32_t paramChangeCount(void)
{
    return s_changeCount;
}

uint32_t paramTableGeneration(void)
{
    return s_tableGeneration;
}

uint8_t paramChannelResolve(int32_t value, uint8_t fallback)
{
    if (value < PARAM_CHANNEL_MIN || value > PARAM_CHANNEL_MAX) {
        return fallback;
    }
    return (uint8_t)value;
}

bool paramGetChannel(const char *name, uint8_t fallback, uint8_t *out)
{
    int index;
    int32_t value;
    uint8_t resolved;

    if (out != NULL) {
        *out = fallback;
    }
    if (!s_initialized || name == NULL) {
        return false;
    }

    index = findIndex(name);
    if (index < 0) {
        return false;
    }

    value = loadValue(index);
    resolved = paramChannelResolve(value,
                                   (uint8_t)s_table[index].defaultValue);
    if (resolved != (uint8_t)value && !s_channelFallbackLogged[index]) {
        s_channelFallbackLogged[index] = true;
        if (fcLogPrintf != NULL) {
            fcLogPrintf("param: %s=%ld out of range, using %u\n", name,
                        (long)value, (unsigned)resolved);
        }
    }
    if (out != NULL) {
        *out = resolved;
    }
    return true;
}

const paramEnum_t *paramEnumByName(const char *name)
{
    int index;

    if (!s_initialized || name == NULL) {
        return NULL;
    }
    index = findIndex(name);
    if (index < 0) {
        return NULL;
    }
    return s_table[index].enumTable;
}

const char *paramEnumValueName(const paramEnum_t *enums, int32_t value)
{
    if (enums == NULL || enums->values == NULL || enums->count == 0) {
        return NULL;
    }
    if (value < 0 || value >= (int32_t)enums->count) {
        return NULL;
    }
    return enums->values[value];
}
