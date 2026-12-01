/*
 * OSD element layout and character grid.
 *
 * The element order below is INAV io/osd.h osd_items_e verbatim, so the
 * MSP item indexes and the default layout values are the same ones INAV
 * hands to the Configurator and to the X-Plane HITL plugin.  There is no OSD
 * chip on this board; the grid is a max7456-compatible character buffer that
 * the HITL reply streams out with INAV's run-length encoding.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define OSD_LAYOUT_COUNT 4
#define OSD_COLS 30
#define OSD_ROWS 16
#define OSD_VISIBLE_FLAG 0x2000u

/* iNav io/osd.c:149; the system-message field is exactly this wide. */
#define OSD_MESSAGE_LENGTH 28

/*
 * iNav io/osd.h arming-disabled strings, at their exact upstream lines.
 * FIRST WP TOO FAR is built with a distance suffix by io/osd.c:809-811; this
 * tree's message field has no room for the suffix, so the reason is reported
 * without it.
 */
#define OSD_MSG_DISABLED_BY_FS      "DISABLED BY FAILSAFE"   /* osd.h:59 */
#define OSD_MSG_WAITING_GPS_FIX     "WAITING FOR GPS FIX"    /* osd.h:63 */
#define OSD_MSG_DISABLE_NAV_FIRST   "DISABLE NAVIGATION FIRST" /* osd.h:64 */
#define OSD_MSG_FIRST_WP_TOO_FAR    "FIRST WP TOO FAR"       /* osd.c:809-811 */
#define OSD_MSG_FS_EN               "FAILSAFE MODE ENABLED"  /* osd.h:77 */
#define OSD_MSG_NO_RC_LINK          "NO RC LINK"             /* osd.h:78 */
#define OSD_MSG_THROTTLE_NOT_LOW    "THROTTLE IS NOT LOW"    /* osd.h:79 */
#define OSD_MSG_AIRCRAFT_UNLEVEL    "AIRCRAFT IS NOT LEVEL"
#define OSD_MSG_SENSORS_CAL         "SENSORS CALIBRATING"
#define OSD_MSG_SYS_OVERLOADED      "SYSTEM OVERLOADED"
#define OSD_MSG_MAG_NOT_CAL         "COMPASS NOT CALIBRATED"
#define OSD_MSG_ACC_NOT_CAL         "ACCELEROMETER NOT CALIBRATED"
#define OSD_MSG_DISARM_1ST          "DISABLE ARM SWITCH FIRST"
#define OSD_MSG_HW_FAIL             "HARDWARE FAILURE"
#define OSD_MSG_ROLLPITCH_OFFCENTER "ROLLPITCH NOT CENTERED"
#define OSD_MSG_AUTOTRIM_ACTIVE     "AUTOTRIM IS ACTIVE"
#define OSD_MSG_CLI_ACTIVE          "CLI IS ACTIVE"
#define OSD_MSG_PWM_INIT_ERROR      "PWM INIT ERROR"
#define OSD_MSG_NO_PREARM           "NO PREARM"
#define OSD_MSG_LANDING             "LANDING"


/*
 * Artificial horizon geometry, INAV io/osd_common.h:55-59.  The AHI symbols
 * live in the high font bank (osd_symbols.h:218-219), so the character grid
 * is 16-bit and the HITL encoder has to switch banks.
 */
#define OSD_AHI_WIDTH 11
#define OSD_AHI_HEIGHT 9
#define OSD_AHI_PREV_SIZE 11
#define OSD_AHI_H_SYM_COUNT 9
#define OSD_AHI_V_SYM_COUNT 6
#define OSD_AHI_MAX_PITCH_DEG 20

#define SYM_BLANK 0x20u
#define SYM_AH_H_START 0x14Cu
#define SYM_AH_V_START 0x15Au

/* INAV drivers/osd_symbols.h:156-161 heading-graph glyphs. */
#define SYM_HEADING_N 0xC8u
#define SYM_HEADING_S 0xC9u
#define SYM_HEADING_E 0xCAu
#define SYM_HEADING_W 0xCBu
#define SYM_HEADING_DIVIDED_LINE 0xCCu
#define SYM_HEADING_LINE 0xCDu

/* INAV io/osd_common.h:61; the graph is a nine-character window. */
#define OSD_HEADING_GRAPH_WIDTH 9

/* INAV drivers/osd_symbols.h values used by the wind elements. */
#define SYM_AH_DECORATION_UP 0x15u
#define SYM_AH_DECORATION_DOWN 0x16u
#define SYM_DECORATION 0x17u
#define SYM_WIND_HORIZONTAL 0x86u
#define SYM_WIND_VERTICAL 0x87u
#define SYM_KMH 0x90u

/* INAV drivers/osd_symbols.h glyphs used by the battery, speed, altitude,
 * heading, throttle, attitude and time elements. */
#define SYM_VOLT 0x1Fu
#define SYM_AMP  0x6Au
#define SYM_MAH  0x99u
#define SYM_AH   0xD3u
#define SYM_ALT_M   0x76u
#define SYM_ALT_KM  0x77u
#define SYM_ALT_FT  0x78u
#define SYM_ALT_KFT 0x79u
#define SYM_AIR  0x8Cu
#define SYM_MS   0x8Fu
#define SYM_MPH  0x91u
#define SYM_KT   0x92u
#define SYM_THR  0x95u
#define SYM_ON_H  0x9Au
#define SYM_FLY_H 0x9Bu
#define SYM_ON_M  0x9Eu
#define SYM_FLY_M 0x9Fu
#define SYM_ROLL_LEVEL 0xAEu
#define SYM_PITCH_UP   0xB0u
#define SYM_PITCH_DOWN 0xBBu
#define SYM_HEADING 0x0Cu
#define SYM_DEGREES 0x0Bu
#define SYM_RSSI    0x01u
#define SYM_CLOCK   0xA0u
#define SYM_GROUND_COURSE 0xDCu
#define SYM_AZIMUTH 0x05u
#define SYM_IMU_TEMP 0xC1u
#define SYM_BARO_TEMP 0xC0u
#define SYM_TEMP_C  0x97u
#define SYM_PROFILE 0xCFu
#define SYM_WATT    0x71u
#define SYM_KILOWATT 0x73u
#define SYM_HOME    0x10u
#define SYM_DIST_M  0x7Au
#define SYM_DIST_KM 0x7Eu
#define SYM_DIST_FT 0x7Fu
#define SYM_DIST_MI 0x80u
#define SYM_WH      0x6Du
#define SYM_TOTAL   0x75u
#define SYM_M       0x82u
#define SYM_KM      0x83u
#define SYM_MI      0x84u
#define SYM_NM      0x85u
#define SYM_FT      0x74u
#define SYM_FTS     0x8Du
#define SYM_GFORCE  0xBCu
#define SYM_MAX     0xCEu
#define SYM_ODOMETER 0x168u
#define SYM_SCALE   0x0Du
#define SYM_HOME_NEAR 0x0Au
#define SYM_ARROW_UP   0x13Cu
#define SYM_ARROW_DOWN 0x144u
#define SYM_VARIO_UP_2A   0x155u
#define SYM_VARIO_UP_1A   0x156u
#define SYM_VARIO_DOWN_1A 0x157u
#define SYM_VARIO_DOWN_2A 0x158u

/* INAV io/osd.h osd_unit_e, in upstream order. */
typedef enum {
    OSD_UNIT_IMPERIAL = 0,
    OSD_UNIT_METRIC,
    OSD_UNIT_METRIC_MPH,
    OSD_UNIT_UK,
    OSD_UNIT_GA,
} osdUnit_e;
#define SYM_ZERO_HALF_TRAILING_DOT 0xA1u
#define SYM_ZERO_HALF_LEADING_DOT 0xB1u

/* INAV drivers/osd_symbols.h GPS and alert glyphs. */
#define SYM_LAT 0x03u
#define SYM_LON 0x04u
#define SYM_SAT_L 0x08u
#define SYM_SAT_R 0x09u
#define SYM_HDP_L 0x0Eu
#define SYM_HDP_R 0x0Fu
#define SYM_ALERT 0xDDu

#define OSD_POS(x, y) (((x) & 0x3Fu) | (((y) & 0x3Fu) << 6))
#define OSD_X(pos) ((uint8_t)((pos) & 0x3Fu))
#define OSD_Y(pos) ((uint8_t)(((pos) >> 6) & 0x3Fu))

typedef enum {
    OSD_RSSI_VALUE,
    OSD_MAIN_BATT_VOLTAGE,
    OSD_CROSSHAIRS,
    OSD_ARTIFICIAL_HORIZON,
    OSD_HORIZON_SIDEBARS,
    OSD_ONTIME,
    OSD_FLYTIME,
    OSD_FLYMODE,
    OSD_CRAFT_NAME,
    OSD_THROTTLE_POS,
    OSD_VTX_CHANNEL,
    OSD_CURRENT_DRAW,
    OSD_MAH_DRAWN,
    OSD_GPS_SPEED,
    OSD_GPS_SATS,
    OSD_ALTITUDE,
    OSD_ROLL_PIDS,
    OSD_PITCH_PIDS,
    OSD_YAW_PIDS,
    OSD_POWER,
    OSD_GPS_LON,
    OSD_GPS_LAT,
    OSD_HOME_DIR,
    OSD_HOME_DIST,
    OSD_HEADING,
    OSD_VARIO,
    OSD_VARIO_NUM,
    OSD_AIR_SPEED,
    OSD_ONTIME_FLYTIME,
    OSD_RTC_TIME,
    OSD_MESSAGES,
    OSD_GPS_HDOP,
    OSD_MAIN_BATT_CELL_VOLTAGE,
    OSD_SCALED_THROTTLE_POS,
    OSD_HEADING_GRAPH,
    OSD_EFFICIENCY_MAH_PER_KM,
    OSD_WH_DRAWN,
    OSD_BATTERY_REMAINING_CAPACITY,
    OSD_BATTERY_REMAINING_PERCENT,
    OSD_EFFICIENCY_WH_PER_KM,
    OSD_TRIP_DIST,
    OSD_ATTITUDE_PITCH,
    OSD_ATTITUDE_ROLL,
    OSD_MAP_NORTH,
    OSD_MAP_TAKEOFF,
    OSD_RADAR,
    OSD_WIND_SPEED_HORIZONTAL,
    OSD_WIND_SPEED_VERTICAL,
    OSD_REMAINING_FLIGHT_TIME_BEFORE_RTH,
    OSD_REMAINING_DISTANCE_BEFORE_RTH,
    OSD_HOME_HEADING_ERROR,
    OSD_COURSE_HOLD_ERROR,
    OSD_COURSE_HOLD_ADJUSTMENT,
    OSD_SAG_COMPENSATED_MAIN_BATT_VOLTAGE,
    OSD_MAIN_BATT_SAG_COMPENSATED_CELL_VOLTAGE,
    OSD_POWER_SUPPLY_IMPEDANCE,
    OSD_LEVEL_PIDS,
    OSD_POS_XY_PIDS,
    OSD_POS_Z_PIDS,
    OSD_VEL_XY_PIDS,
    OSD_VEL_Z_PIDS,
    OSD_HEADING_P,
    OSD_BOARD_ALIGN_ROLL,
    OSD_BOARD_ALIGN_PITCH,
    OSD_RC_EXPO,
    OSD_RC_YAW_EXPO,
    OSD_THROTTLE_EXPO,
    OSD_PITCH_RATE,
    OSD_ROLL_RATE,
    OSD_YAW_RATE,
    OSD_MANUAL_RC_EXPO,
    OSD_MANUAL_RC_YAW_EXPO,
    OSD_MANUAL_PITCH_RATE,
    OSD_MANUAL_ROLL_RATE,
    OSD_MANUAL_YAW_RATE,
    OSD_NAV_FW_CRUISE_THR,
    OSD_NAV_FW_PITCH2THR,
    OSD_FW_MIN_THROTTLE_DOWN_PITCH_ANGLE,
    OSD_DEBUG,
    OSD_FW_ALT_PID_OUTPUTS,
    OSD_FW_POS_PID_OUTPUTS,
    OSD_MC_VEL_X_PID_OUTPUTS,
    OSD_MC_VEL_Y_PID_OUTPUTS,
    OSD_MC_VEL_Z_PID_OUTPUTS,
    OSD_MC_POS_XYZ_P_OUTPUTS,
    OSD_3D_SPEED,
    OSD_IMU_TEMPERATURE,
    OSD_BARO_TEMPERATURE,
    OSD_TEMP_SENSOR_0_TEMPERATURE,
    OSD_TEMP_SENSOR_1_TEMPERATURE,
    OSD_TEMP_SENSOR_2_TEMPERATURE,
    OSD_TEMP_SENSOR_3_TEMPERATURE,
    OSD_TEMP_SENSOR_4_TEMPERATURE,
    OSD_TEMP_SENSOR_5_TEMPERATURE,
    OSD_TEMP_SENSOR_6_TEMPERATURE,
    OSD_TEMP_SENSOR_7_TEMPERATURE,
    OSD_ALTITUDE_MSL,
    OSD_PLUS_CODE,
    OSD_MAP_SCALE,
    OSD_MAP_REFERENCE,
    OSD_GFORCE,
    OSD_GFORCE_X,
    OSD_GFORCE_Y,
    OSD_GFORCE_Z,
    OSD_RC_SOURCE,
    OSD_VTX_POWER,
    OSD_ESC_RPM,
    OSD_ESC_TEMPERATURE,
    OSD_AZIMUTH,
    OSD_CRSF_RSSI_DBM,
    OSD_CRSF_LQ,
    OSD_CRSF_SNR_DB,
    OSD_CRSF_TX_POWER,
    OSD_GVAR_0,
    OSD_GVAR_1,
    OSD_GVAR_2,
    OSD_GVAR_3,
    OSD_TPA,
    OSD_NAV_FW_CONTROL_SMOOTHNESS,
    OSD_VERSION,
    OSD_RANGEFINDER,
    OSD_PLIMIT_REMAINING_BURST_TIME,
    OSD_PLIMIT_ACTIVE_CURRENT_LIMIT,
    OSD_PLIMIT_ACTIVE_POWER_LIMIT,
    OSD_GLIDESLOPE,
    OSD_GPS_MAX_SPEED,
    OSD_3D_MAX_SPEED,
    OSD_AIR_MAX_SPEED,
    OSD_ACTIVE_PROFILE,
    OSD_MISSION,
    OSD_SWITCH_INDICATOR_0,
    OSD_SWITCH_INDICATOR_1,
    OSD_SWITCH_INDICATOR_2,
    OSD_SWITCH_INDICATOR_3,
    OSD_TPA_TIME_CONSTANT,
    OSD_FW_LEVEL_TRIM,
    OSD_GLIDE_TIME_REMAINING,
    OSD_GLIDE_RANGE,
    OSD_CLIMB_EFFICIENCY,
    OSD_NAV_WP_MULTI_MISSION_INDEX,
    OSD_GROUND_COURSE,
    OSD_CROSS_TRACK_ERROR,
    OSD_PILOT_NAME,
    OSD_PAN_SERVO_CENTRED,
    OSD_MULTI_FUNCTION,
    OSD_ODOMETER,
    OSD_PILOT_LOGO,
    OSD_CUSTOM_ELEMENT_1,
    OSD_CUSTOM_ELEMENT_2,
    OSD_CUSTOM_ELEMENT_3,
    OSD_ADSB_WARNING,
    OSD_ADSB_INFO,
    OSD_BLACKBOX,
    OSD_FORMATION_FLIGHT,
    OSD_CUSTOM_ELEMENT_4,
    OSD_CUSTOM_ELEMENT_5,
    OSD_CUSTOM_ELEMENT_6,
    OSD_CUSTOM_ELEMENT_7,
    OSD_CUSTOM_ELEMENT_8,
    /* iNav io/osd.h:308-315, the official tail items. */
    OSD_LQ_DOWNLINK,
    OSD_RX_POWER_DOWNLINK,
    OSD_RX_BAND,
    OSD_RX_MODE,
    OSD_COURSE_TO_FENCE,
    OSD_H_DIST_TO_FENCE,
    OSD_V_DIST_TO_FENCE,
    OSD_NAV_FW_ALT_CONTROL_RESPONSE,
    OSD_ITEM_COUNT
} osdItem_e;

/*
 * Item count and persisted layout size are frozen here: Task 4 registers the
 * storage block against OSD_LAYOUTS_BLOB_SIZE (config/pg.h), so a change to
 * the enum or OSD_LAYOUT_COUNT must be an explicit storage decision.
 * 8 items x 4 layouts x uint16_t = 64 B over the previous 1272 B.
 */
#define OSD_ITEM_COUNT_PINNED 167
#define OSD_LAYOUTS_BLOB_BYTES_PINNED 1336u

typedef struct {
    uint16_t item_pos[OSD_LAYOUT_COUNT][OSD_ITEM_COUNT];
} osdLayoutsConfig_t;

_Static_assert(OSD_ITEM_COUNT == OSD_ITEM_COUNT_PINNED,
               "OSD_ITEM_COUNT changed without a storage decision");
_Static_assert(sizeof(osdLayoutsConfig_t) == OSD_LAYOUTS_BLOB_BYTES_PINNED,
               "OSD layout blob size changed without a storage decision");

typedef struct {
    uint8_t video_system;
    uint8_t units;
    uint8_t rssi_alarm;
    uint16_t capacity_warning;
    uint16_t time_alarm;
    uint16_t alt_alarm;
    uint16_t dist_alarm;
    uint16_t neg_alt_alarm;
    int16_t gforce_alarm_milli;
    int16_t gforce_axis_alarm_min_milli;
    int16_t gforce_axis_alarm_max_milli;
    uint8_t current_alarm;
    int16_t imu_temp_alarm_min;
    int16_t imu_temp_alarm_max;
    int16_t baro_temp_alarm_min;
    int16_t baro_temp_alarm_max;
    uint16_t adsb_distance_warning;
    uint16_t adsb_distance_alert;
    uint8_t main_voltage_decimals;
    uint8_t ahi_reverse_roll;
    uint8_t crosshairs_style;
    uint8_t left_sidebar_scroll;
    uint8_t right_sidebar_scroll;
    uint8_t sidebar_scroll_arrows;
    uint8_t stats_energy_unit;
} osdConfig_t;

extern osdConfig_t osdConfig;

void osdInit(void);
osdConfig_t *osdConfigGet(void);
osdLayoutsConfig_t *osdLayouts(void);
/* Factory layout, used at init and by every layout reset path. */
void osdLayoutsReset(void);
/* PG block 57 wire form: sizeof(osdLayoutsConfig_t) bytes. */
size_t osdLayoutsStorageBlob(uint8_t *out, size_t capacity);
bool osdLayoutsStorageLoad(const uint8_t *in, size_t length);
void osdSetLayout(uint8_t layout);
uint8_t osdGetLayout(void);
void osdRender(void);

/*
 * Flight statistics accumulator consumed by the OSD summary elements
 * (FLYTIME, TRIP_DIST, ODOMETER, WH_DRAWN, GPS/3D_MAX_SPEED).  iNav keeps the
 * same figures in navigation stats; this board has no persistent stats store,
 * so they reset at boot.  Call osdStatsUpdate() at a fixed low rate with the
 * elapsed microseconds; it reads the armed state, position and battery.
 */
void osdStatsUpdate(uint32_t dtUs);
void osdStatsReset(void);
uint16_t osdCharAt(uint8_t x, uint8_t y);
