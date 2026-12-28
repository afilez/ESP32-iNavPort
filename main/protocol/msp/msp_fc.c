/*
 * MSP Flight Controller Command Handler
 *
 * Fills response payloads for the iNav Configurator command set.
 * Framing and CRC are the caller's job (msp_protocol.c).
 *
 * One command table drives both the reply-length check and the payload writer,
 * so a new command is registered in exactly one place.
 *
 * Contract: docs/fc/components/p1-msp-fc.md
 */

#include "msp_fc.h"

#include "uart/uart_config.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "config/feature_map.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/param_defaults.h"
#include "config/param_inav_index.h"
#include "config/pg.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "config/pg_registry.h"
#include "config/port_config.h"
#include "config/port_config_defaults.h"
#include "config/storage.h"
#include "control/control.h"
#include "control/mixer.h"
#include "fc/hil.h"
#include "fc/input_table.h"
#include "fc/logic_conditions.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "led/led_config.h"
#include "math/div64.h"
#include "math/fixed.h"
#include "msp_sensor.h"
#include "osd/osd.h"
#include "nav/fw_autoland.h"
#include "nav/safehome.h"
#include "nav/alt_estimator.h"
#include "nav/gnss_solution.h"
#include "nav/gnss_uart.h"
#include "nav/nmea.h"
#include "sensors/diagnostics.h"

/* Optional scheduler load getter. Host targets that do not link the scheduler
 * fall back to 0 instead of failing the whole MSP layer. */
uint32_t schedulerGetSystemLoadPercent(void) __attribute__((weak));

/* Optional rangefinder service.  Targets that do not link it keep the old
 * zero-status/zero-bit behaviour instead of failing the whole MSP layer. */
__attribute__((weak)) bool rangefinderIsDetected(void);
__attribute__((weak)) hardwareSensorStatus_e getHwRangefinderStatus(void);
__attribute__((weak)) void mspRangefinderReceiveNewData(uint8_t *bufferPtr);

/* Optional GNSS pipeline for MSP commands: targets that do not link it reply
 * ERROR instead of crashing. */
__attribute__((weak)) void gnssSolutionWriteDriver(const gnssFix_t *fix);
__attribute__((weak)) void gnssSolutionPublish(bool timeout);
__attribute__((weak)) void gnssSolutionWriteHil(const gnssFix_t *fix);
__attribute__((weak)) void gnssSolutionPublishHil(bool timeout);
__attribute__((weak)) bool gnssSolutionGetDriver(gnssFix_t *out);
__attribute__((weak)) uint8_t gnssSolutionHwStatus(void);
__attribute__((weak)) gnssStats_t gnssStatsSnapshot(void);
__attribute__((weak)) bool gnssUartIsReady(void);
__attribute__((weak)) int uartWriteGNSS(const uint8_t *data, int len);
#include "nav/position.h"
#include "nav/waypoint.h"
#include "platform.h"
#include "pwm/output_slot.h"
#include "pwm/output_model.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "sensors/battery.h"


/* The battery monitor is shared with host MSP fixtures that do not link
 * sensors/battery.c.  Missing symbols read as the not-present neutral value;
 * the firmware resolves every one of them. */
extern bool batteryWasFullWhenPluggedIn(void) __attribute__((weak));
extern bool batteryUsesCapacityThresholds(void) __attribute__((weak));
extern batteryState_e getBatteryState(void) __attribute__((weak));
extern uint8_t getBatteryCellCount(void) __attribute__((weak));
extern uint32_t getBatteryRemainingCapacity(void) __attribute__((weak));

#include "sensors/calibration.h"
#include "sensors/sensor_bus.h"
#include "target_config.h"

/*
 * Navigation sources are referenced weakly on purpose: the MSP handler also
 * links into test binaries that do not pull in nav/nmea.c or nav/position.c,
 * and a missing symbol then reads as NULL instead of failing the link. The
 * firmware links both modules, so the production build always resolves them.
 */
__attribute__((weak)) bool gnssGetFix(gnssFix_t *out);
__attribute__((weak)) void gnssInjectFix(const gnssFix_t *fix);
__attribute__((weak)) const position_t *positionGet(void);
__attribute__((weak)) bool positionGetOrigin(int32_t *latE7, int32_t *lonE7);
__attribute__((weak)) bool positionGetOriginAlt(int32_t *altMm);
__attribute__((weak)) bool waypointGet(uint16_t wpNumber, waypoint_t *out);
__attribute__((weak)) bool waypointSet(uint8_t number, const waypoint_t *wp);
__attribute__((weak)) bool waypointListValid(void);
__attribute__((weak)) uint16_t waypointCount(void);
__attribute__((weak)) const navFwAutolandApproach_t *fwAutolandApproach(
    uint8_t index);
__attribute__((weak)) bool fwAutolandSetApproach(
    uint8_t index, const navFwAutolandApproach_t *approach);
__attribute__((weak)) void resetFwAutolandApproach(int8_t index);
__attribute__((weak)) const navSafeHome_t *safeHomeConfigAt(uint8_t index);
__attribute__((weak)) navSafeHome_t *safeHomeConfigMutable(uint8_t index);
__attribute__((weak)) bool loadNonVolatileWaypointList(bool clearIfLoaded);
__attribute__((weak)) bool saveNonVolatileWaypointList(void);
__attribute__((weak)) bool sensorBusGetBaro(baroSample_t *out);
__attribute__((weak)) const altEstimate_t *altEstimatorGet(void);
__attribute__((weak)) int32_t baroGetLatestAltitude(void);
uint16_t rxConfigMincheck(void) __attribute__((weak));
void rxConfigSetMincheck(uint16_t mincheck) __attribute__((weak));
uint16_t rxConfigMaxcheck(void) __attribute__((weak));
void rxConfigSetMaxcheck(uint16_t maxcheck) __attribute__((weak));
uint16_t rxConfigMinUs(void) __attribute__((weak));
void rxConfigSetMinUs(uint16_t rxMinUs) __attribute__((weak));
uint16_t rxConfigMaxUs(void) __attribute__((weak));
void rxConfigSetMaxUs(uint16_t maxUs) __attribute__((weak));

/*
 * The port-configuration resolver lives in main/config/port_config.c.  Every
 * firmware build and test_port_config link it, but the narrow test_msp_fc
 * binary does not.  The weak reference keeps that binary linkable; a missing
 * resolver fails the write closed and the caller rolls its parameters back.
 */
extern bool portConfigResolve(portConfig_t *out, char *err, size_t errLen)
    __attribute__((weak));

/* Commands answered by this component (iNav MSP v1 set). */
#define MSP_FC_API_VERSION   1
#define MSP_FC_VARIANT       2
#define MSP_FC_VERSION       3
#define MSP_FC_BOARD_INFO    4
#define MSP_FC_BUILD_INFO    5
#define MSP_FC_MODE_RANGES    34
#define MSP_FC_SET_MODE_RANGE 35
#define MSP_FC_MIXER         42
#define MSP_FC_STATUS        101
#define MSP_FC_RAW_IMU       102
#define MSP_FC_SET_RAW_RC    200

/* iNav runtime_config.h:181-193 simulator flags. */
#define MSP_FC_SIMULATOR_VERSION 2
/* X-Plane plugin disconnect frame: simulator version 1 with flags 0. */
#define MSP_FC_SIMULATOR_DISCONNECT_VERSION 1
#define MSP_FC_SIMULATOR_FULL_BATTERY 126u
/* version+flags, GPS, attitude, accel, gyro, baro and mag (fc_msp.c:3990-4065). */
#define MSP_FC_SIMULATOR_BASE_SIZE (2 + 24 + 6 + 6 + 6 + 4 + 6)
#define MSP_FC_SIMULATOR_OSD_SIZE 400u
/* Maximum reply capacity, not the transmitted length: handleSimulator()
 * returns 19 + osdLen. */
#define MSP_FC_SIMULATOR_REPLY_SIZE 424u
#define MSP_FC_SERVO         103
#define MSP_FC_MOTOR         104
#define MSP_FC_RC            105
#define MSP_FC_ATTITUDE      108
#define MSP_FC_ANALOG        110
#define MSP_FC_BOXNAMES      116
#define MSP_FC_BOXIDS        119
#define MSP_FC_UID           160
#define MSP_FC_EEPROM_WRITE  250
#define MSP2_PID             0x2030
#define MSP2_SET_PID         0x2031
#define MSP2_PID_TERM_COUNT  4

/* iNav v1 commands that were absent from the local table. */
#define MSP_FC_INAV_PID            6
#define MSP_FC_SET_INAV_PID        7
#define MSP_FC_SONAR              58
#define MSP_FC_FILTER_CONFIG      92
#define MSP_FC_SET_FILTER_CONFIG  93
#define MSP_FC_PID_ADVANCED       94
#define MSP_FC_SET_PID_ADVANCED   95
#define MSP_FC_RC_TUNING         111
#define MSP_FC_SET_RC_TUNING     204
#define MSP_FC_PIDNAMES          117
#define MSP_FC_3D                124
#define MSP_FC_SET_3D            217
#define MSP_FC_RC_DEADBAND       125
#define MSP_FC_SET_RC_DEADBAND   218
#define MSP_FC_ADJUSTMENT_RANGES  52
#define MSP_FC_SET_ADJUSTMENT_RANGE 53
#define MSP_FC_ACC_TRIM          240
#define MSP_FC_SET_ACC_TRIM      239
#define MSP_FC_SET_ADVANCED_CONFIG 91
#define MSP_FC_SET_VTX_CONFIG      89
/* iNav v1/v2 commands that were absent from the local table. */
#define MSP_FC_LOOP_TIME           73
#define MSP_FC_SET_LOOP_TIME       74
#define MSP_FC_RESET_CONF         208
#define MSP_FC_SET_HEAD           211
#define MSP_FC_RTC                246
#define MSP_FC_SET_RTC            247
#define MSP_FC_DEBUG              254
#define MSP2_COMMON_TZ           0x1001
#define MSP2_COMMON_SET_TZ       0x1002
#define MSP_FC_SERVO_MIX_RULES    241
#define MSP_FC_SET_SERVO_MIX_RULE 242
#define MSP_FC_VOLTAGE_METER_CONFIG      56
#define MSP_FC_SET_VOLTAGE_METER_CONFIG  57
#define MSP_FC_SERVO_MIX_RULE_WIRE_SIZE   8
#define MSP_FC_NAV_POSHOLD             12
#define MSP_FC_POSITION_ESTIMATION_CONFIG 16
#define MSP_FC_RTH_AND_LAND_CONFIG     21
#define MSP_FC_FW_CONFIG               23
#define MSP_FC_SDCARD_SUMMARY          79
#define MSP_FC_BLACKBOX_CONFIG         80
#define MSP_FC_OSD_CONFIG              84
#define MSP_FC_SET_OSD_CONFIG          85
#define MSP2_INAV_OSD_LAYOUTS        0x2012
#define MSP2_INAV_OSD_SET_LAYOUT_ITEM 0x2013
#define MSP_FC_OSD_CONFIG_SIZE        332
#define MSP_FC_OSD_ALARMS_SIZE         28
#define MSP_FC_SET_OSD_ALARMS_SIZE     24
#define MSP_FC_OSD_PREFERENCES_SIZE     9
#define MSP2_INAV_OSD_ALARMS         0x2014
#define MSP2_INAV_OSD_SET_ALARMS     0x2015
#define MSP2_INAV_OSD_PREFERENCES    0x2016
#define MSP2_INAV_OSD_SET_PREFERENCES 0x2017

#define MSP_FC_WP                     118
#define MSP_FC_WP_MISSION_LOAD         18
#define MSP_FC_WP_MISSION_SAVE         19
#define MSP2_BLACKBOX_CONFIG          0x201A
#define MSP_FC_SET_NAV_POSHOLD         13
#define MSP_FC_SET_POSITION_ESTIMATION_CONFIG 17
#define MSP_FC_WP_GETINFO              20
#define MSP_FC_SET_RTH_AND_LAND_CONFIG 22
#define MSP_FC_SET_FW_CONFIG           24
#define MSP_FC_SET_TX_INFO            186
#define MSP_FC_TX_INFO                187
#define MSP_FC_SET_WP                 209
#define MSP2_INAV_OPTICAL_FLOW       0x2001
#define MSP2_INAV_MC_BRAKING         0x200B
#define MSP2_INAV_SET_MC_BRAKING     0x200C
#define MSP2_INAV_OUTPUT_MAPPING_EXT 0x200D
#define MSP2_ADSB_VEHICLE_LIST       0x2090
#define MSP2_BETAFLIGHT_BIND         0x3000
#define MSP2_COMMON_SET_RADAR_POS    0x100B
#define MSP2_INAV_SET_TIMER_OUTPUT_MODE 0x200F
#define MSP_FC_SET_SENSOR_ALIGNMENT   220




#define MSP2_INAV_GVAR_STATUS    0x2027
#define MSP2_INAV_PROGRAMMING_PID 0x2028
#define MSP2_INAV_SET_PROGRAMMING_PID 0x2029
#define MSP2_INAV_PROGRAMMING_PID_STATUS 0x202A
#define MSP2_INAV_TEMPERATURES   0x201E
#define MSP2_INAV_LOGIC_CONDITIONS 0x2022
#define MSP2_INAV_EZ_TUNE        0x2070
#define MSP2_INAV_EZ_TUNE_SET    0x2071

#define MSP_FC_MISC_SIZE              22
#define MSP_FC_3D_SIZE                 6
#define MSP_FC_RC_DEADBAND_SIZE        5
#define MSP_FC_INAV_PID_SIZE          15
#define MSP_FC_PID_ADVANCED_SIZE      17
#define MSP_FC_FILTER_CONFIG_SIZE     23
#define MSP_FC_RC_TUNING_SIZE         11
#define MSP_FC_ADJUSTMENT_SIZE        (MSP_LEGACY_ADJUSTMENT_RANGE_COUNT * 6)
#define MSP_FC_GVAR_SIZE              (MSP_LEGACY_GVAR_COUNT * 4)
#define MSP_FC_PROGRAMMING_PID_SIZE   (MSP_LEGACY_PROGRAMMING_PID_COUNT * MSP_LEGACY_PROGRAMMING_PID_SIZE)
#define MSP_FC_PROGRAMMING_PID_STATUS_SIZE (MSP_LEGACY_PROGRAMMING_PID_COUNT * 4)
#define MSP_FC_SONAR_SIZE              4
#define MSP_FC_TEMPERATURES_SIZE      16

/* Payload sizes, each verified against the iNav handler named at the writer. */
#define MSP_FC_ANALOG_SIZE                7
#define MSP_FC_INAV_ANALOG_SIZE          24
#define MSP_FC_AIR_SPEED_SIZE             4
#define MSP_FC_RX_CONFIG_SIZE            24
#define MSP_FC_RSSI_CONFIG_SIZE           1
#define MSP_FC_RX_MAP_SIZE                4
#define MSP_FC_NON_AUX_CHANNEL_COUNT      4
#define MSP_FC_FAILSAFE_CONFIG_SIZE      20
#define MSP_FC_FAILSAFE_PROCEDURE_MAX     3
#define MSP_FC_INAV_MISC_SIZE            41
#define MSP_FC_INAV_MISC2_SIZE           10
#define MSP_FC_INAV_BATTERY_CONFIG_SIZE  29
#define MSP_FC_ARMING_CONFIG_SIZE         2
#define MSP_FC_BOARD_ALIGNMENT_SIZE       6
#define MSP_FC_SENSOR_ALIGNMENT_SIZE      4
#define MSP_FC_ADVANCED_CONFIG_SIZE       9
#define MSP_FC_VTX_CONFIG_SIZE            1
#define MSP_FC_CURRENT_METER_CONFIG_SIZE  7
#define MSP_FC_SENSOR_CONFIG_SIZE         6
#define MSP_FC_RATE_PROFILE_SIZE         15
/*
 * Rate wire limits from iNav 7.1.0-RC1 src/main/fc/settings.yaml: roll/pitch
 * ROLL_PITCH_RATE_MIN/MAX = 4/180, yaw yaw_rate min/max = 1/180.  fc_msp.c
 * applies them on every write.
 */
#define MSP_FC_RATE_ROLL_PITCH_MIN       4
#define MSP_FC_RATE_ROLL_PITCH_MAX       180
#define MSP_FC_RATE_YAW_MIN              1
#define MSP_FC_RATE_YAW_MAX              180
#define MSP_FC_SAFEHOME_SIZE             10
#define MSP_FC_LOGIC_CONDITIONS_STATUS_SIZE 256
#define MSP_FC_LOGIC_CONDITION_SET_SIZE  (1 + LOGIC_CONDITION_WIRE_SIZE)
#define MSP_FC_ALTITUDE_SIZE             10
#define MSP_FC_RAW_GPS_SIZE              18
#define MSP_FC_COMP_GPS_SIZE              5
#define MSP_FC_SENSOR_STATUS_SIZE         9
/* iNav 8.0 boxBitmask_t is BITARRAY_DECLARE(bits, CHECKBOX_ITEM_COUNT), and
 * CHECKBOX_ITEM_COUNT exceeds 32, so the wire width is two u32 (8 bytes).
 * MSP_ACTIVEBOXES and MSP2_INAV_STATUS carry that width unchanged: the client
 * copies sizeof(boxBitmask_t) bytes in both directions. */
#define MSP_FC_ACTIVEBOXES_SIZE           8
#define MSP_FC_INAV_STATUS_SIZE          22
#define MSP_FC_CALIBRATION_DATA_SIZE     27
#define MSP_FC_INAV_SERVO_CONFIG_SIZE     7
#define MSP_FC_OUTPUT_MAPPING_EXT2_ENTRY_SIZE 6
#define MSP_FC_GPS_STATISTICS_SIZE       20
#define MSP_FC_GPSSVINFO_SIZE            5
#define MSP_FC_SET_MOTOR_COUNT            8
#define MSP_FC_DEBUG_SIZE                32
#define MSP_FC_RATE_DYNAMICS_SIZE         6

/*
 * MSP2_COMMON_MOTOR_MIXER (0x1005) is always the two-segment dump iNav sends
 * when MAX_MIXER_PROFILE_COUNT > 1 (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:584-598):
 * 12 motors * 4 axes * u16 per segment, 96 bytes each.  This firmware stores
 * one motor profile, so the second segment is all zeros by design.
 */
#define MSP_FC_COMMON_MOTOR_MIXER_SEGMENTS      2
#define MSP_FC_COMMON_MOTOR_MIXER_ENTRY_SIZE    8
#define MSP_FC_COMMON_MOTOR_MIXER_SEGMENT_SIZE \
    (MAX_SUPPORTED_MOTORS * MSP_FC_COMMON_MOTOR_MIXER_ENTRY_SIZE)
#define MSP_FC_COMMON_MOTOR_MIXER_SIZE \
    (MSP_FC_COMMON_MOTOR_MIXER_SEGMENTS * MSP_FC_COMMON_MOTOR_MIXER_SEGMENT_SIZE)
#define MSP_FC_COMMON_SET_MOTOR_MIXER_SIZE \
    (1 + MSP_FC_COMMON_MOTOR_MIXER_ENTRY_SIZE)

/* iNav accelerometer gain wire unit: unity is 4096 (fc_msp.c:1358 reads
 * accGain.raw, acceleration.c:495 stores scale * 4096).  The project scale is
 * q15 with CALIB_ACCEL_SCALE_UNITY (32767) as unity. */
#define MSP_FC_ACCEL_GAIN_UNITY 4096

/* iNav accGetCalibrationAxisFlags() returns 0x3F once all six faces are
 * calibrated (acceleration.c:323-336).  This firmware stores the accelerometer
 * trim as one group, so the group is either in effect (all six bits) or not. */
#define MSP_FC_CALIB_AXIS_ALL 0x3F

#define MSP_FC_TIM_USE_MOTOR 0x04
#define MSP_FC_TIM_USE_SERVO 0x08
#define MSP_FC_TIM_USE_OUTPUT_AUTO 0x0C
#define MSP_FC_TIM_USE_LED 0x01000000

#if defined(TARGET_PWM_CHANNELS)
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
#define MSP_FC_OUTPUT_MAPPING_COUNT TARGET_OUTPUT_CANDIDATE_COUNT
#else
#define MSP_FC_OUTPUT_MAPPING_COUNT TARGET_PWM_CHANNELS
#endif
#else
#define MSP_FC_OUTPUT_MAPPING_COUNT 0
#endif

#define MSP_FC_OUTPUT_MAPPING_MAX_ENTRIES 32u
_Static_assert(MSP_FC_OUTPUT_MAPPING_COUNT <= MSP_FC_OUTPUT_MAPPING_MAX_ENTRIES,
               "output mapping entry count exceeds local capacity");
_Static_assert(MSP_FC_OUTPUT_MAPPING_COUNT * 2u <=
                   MSP_FC_OUTPUT_MAPPING_MAX_ENTRIES,
               "padded EXT2 mapping entries exceed local capacity");
#if defined(TARGET_PWM_CHANNELS) && TARGET_OUTPUT_MODEL_CANDIDATE_S
_Static_assert(MSP_PORT_OUTBUF_SIZE >
                   (int)(MSP_FC_OUTPUT_MAPPING_MAX_ENTRIES *
                         MSP_FC_OUTPUT_MAPPING_EXT2_ENTRY_SIZE),
               "output mapping EXT2 payload must fit the MSP output buffer");
#endif

typedef struct {
    uint8_t  timerId;    /* grouped virtual timer ID from the candidate table */
    uint32_t usageFlags; /* iNav TIM_USE_* bits */
    uint8_t  pinLabel;   /* PIN_LABEL_LED (1) on the LED strip candidate pin */
} outputMappingEntry_t;

/*
 * Model-aware output-mapping view.  Candidate targets expose one entry per
 * physical sourceS slot in fixed TARGET order, including holes for occupied
 * or unusable slots (usageFlags 0x00).  EXT2 adds trailing compatibility
 * records for Configurator 8.0.1, whose getOutputCount() only counts flagged
 * entries; see outputMappingBuildExt2().  Legacy targets keep the fixed
 * TARGET_PWM_CHANNELS slot-index table.
 */
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
static uint8_t outputMappingCount(void)
{
    return (uint8_t)MSP_FC_OUTPUT_MAPPING_COUNT;
}

static uint8_t outputMappingPinLabel(int8_t pin)
{
    int8_t ledPin = outputModelActiveLedPin();

    return ledPin >= 0 && pin == ledPin ? 1u : 0u;
}

static const outputCandidateOutput_t *outputMappingActiveOutput(
    const outputCandidatePlan_t *plan, uint8_t sourceS)
{
    uint8_t count;

    if (plan == NULL) {
        return NULL;
    }
    count = plan->activeCount;
    if (count > OUTPUT_CANDIDATE_MAX_ACTIVE) {
        count = OUTPUT_CANDIDATE_MAX_ACTIVE;
    }
    for (uint8_t i = 0; i < count; ++i) {
        if (plan->outputs[i].sourceS == sourceS) {
            return &plan->outputs[i];
        }
    }
    return NULL;
}

static uint8_t outputMappingBuild(outputMappingEntry_t *entries)
{
    const outputCandidateTable_t *table = outputModelCandidateTable();
    const outputCandidatePlan_t *plan = outputModelPlan();
    uint8_t total = 0;

    if (entries == NULL) {
        return 0;
    }
    if (table != NULL && table->descriptors != NULL) {
        total = table->count;
        if (total > TARGET_OUTPUT_CANDIDATE_COUNT) {
            total = (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT;
        }
    }

    for (uint8_t sourceS = 0; sourceS < total; ++sourceS) {
        const outputCandidateDescriptor_t *descriptor =
            &table->descriptors[sourceS];
        const outputCandidateOutput_t *active =
            outputMappingActiveOutput(plan, sourceS);
        uint8_t claim;
        uint16_t allowed;

        entries[sourceS].timerId = descriptor->virtualTimer;
        entries[sourceS].pinLabel = outputMappingPinLabel(descriptor->pin);
        if (active != NULL) {
            entries[sourceS].usageFlags =
                active->domain == OUTPUT_CANDIDATE_DOMAIN_MOTOR
                    ? MSP_FC_TIM_USE_MOTOR
                    : MSP_FC_TIM_USE_SERVO;
            continue;
        }

        claim = outputModelCandidatePinClaim(descriptor->pin);
        allowed = outputModelCandidateAllowedUsage(sourceS);
        if (claim == OUTPUT_CANDIDATE_CLAIM_LED_STRIP ||
            (outputModelCandidateLedMode(sourceS) &&
             entries[sourceS].pinLabel != 0u)) {
            entries[sourceS].usageFlags = MSP_FC_TIM_USE_LED;
        } else if (claim == OUTPUT_CANDIDATE_CLAIM_FREE &&
                   (allowed & (OUTPUT_CANDIDATE_USE_MOTOR |
                               OUTPUT_CANDIDATE_USE_SERVO)) != 0u) {
            uint32_t flags = 0u;

            if ((allowed & OUTPUT_CANDIDATE_USE_MOTOR) != 0u) {
                flags |= MSP_FC_TIM_USE_MOTOR;
            }
            if ((allowed & OUTPUT_CANDIDATE_USE_SERVO) != 0u) {
                flags |= MSP_FC_TIM_USE_SERVO;
            }
            entries[sourceS].usageFlags = flags;
        } else {
            entries[sourceS].usageFlags = 0u;
        }
    }
    return total;
}
#else
static uint8_t outputMappingCount(void)
{
    return (uint8_t)MSP_FC_OUTPUT_MAPPING_COUNT;
}

static uint8_t outputMappingTimer(uint8_t index)
{
    return index;
}

static bool outputMappingIsMotor(uint8_t index)
{
    return outputSlotDomain(index) == OUTPUT_DOMAIN_MOTOR;
}

static uint8_t outputMappingBuild(outputMappingEntry_t *entries)
{
    uint8_t count = outputMappingCount();

    if (entries == NULL) {
        return 0;
    }
    for (uint8_t i = 0; i < count; ++i) {
        entries[i].timerId = outputMappingTimer(i);
        entries[i].usageFlags = outputMappingIsMotor(i) ? MSP_FC_TIM_USE_MOTOR
                                                       : MSP_FC_TIM_USE_SERVO;
        entries[i].pinLabel = 0u;
    }
    return count;
}
#endif

static uint8_t outputMappingFill(outputMappingEntry_t *entries)
{
    memset(entries, 0,
           sizeof(entries[0]) * (size_t)MSP_FC_OUTPUT_MAPPING_MAX_ENTRIES);
    (void)outputMappingBuild(entries);
    return outputMappingCount();
}

/*
 * Configurator 8.0.1 renders columns S1..getOutputCount() from data[i-1] and
 * skips only zero-flag entries in getTimerMap().  One trailing padding record
 * per zero-flag physical slot keeps getOutputCount() equal to the physical
 * slot count while the first N records stay the fixed sourceS list.
 */
static uint8_t outputMappingBuildExt2(outputMappingEntry_t *entries)
{
    uint8_t physical = outputMappingFill(entries);
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    uint8_t padding = 0u;

    for (uint8_t i = 0u; i < physical; ++i) {
        if (entries[i].usageFlags == 0u) {
            ++padding;
        }
    }
    for (uint8_t i = 0u; i < padding; ++i) {
        entries[physical + i].timerId = 0xFFu;
        entries[physical + i].usageFlags = MSP_FC_TIM_USE_MOTOR;
        entries[physical + i].pinLabel = 0u;
    }
    return (uint8_t)(physical + padding);
#else
    return physical;
#endif
}



/* servo_pwm_rate is created by E5; until then paramGet() fails and this
 * advanced-config default applies.  G5 rewrites the whole surface. */
#define MSP_FC_SERVO_PWM_RATE_DEFAULT 50

/* iNav rxSerialReceiverType_e (tools/reference/inav-7.1.0-rc1/src/main/rx/rx.h:70-83). */
#define MSP_FC_SERIALRX_SBUS      2
#define MSP_FC_SERIALRX_IBUS      4
#define MSP_FC_SERIALRX_JETIEXBUS 5
#define MSP_FC_SERIALRX_CRSF      6

/* iNav rxReceiverType_e (tools/reference/inav-7.1.0-rc1/src/main/rx/rx.h:58-63). */
#define MSP_FC_RX_TYPE_SERIAL 1
#define MSP_FC_RX_TYPE_SIM    3

/* iNav settings.yaml:675-687 min_check/max_check and :757-766
 * rx_min_usec/rx_max_usec defaults. */
#define MSP_FC_MIN_CHECK_DEFAULT    PARAM_MIN_CHECK_DEFAULT_US
#define MSP_FC_MAX_CHECK_DEFAULT    PARAM_MAX_CHECK_DEFAULT_US
#define MSP_FC_RX_MIN_USEC_DEFAULT  PARAM_RX_MIN_USEC_DEFAULT_US
#define MSP_FC_RX_MAX_USEC_DEFAULT  PARAM_RX_MAX_USEC_DEFAULT_US

/* iNav pulse limits (tools/reference/inav-7.1.0-rc1/src/main/rx/rx.h:34-35). */
#define MSP_FC_RX_PULSE_MIN_US 750
#define MSP_FC_RX_PULSE_MAX_US 2250

/* iNav pulse range (tools/reference/inav-7.1.0-rc1/src/main/rx/rx.h:30-31). */
#define MSP_FC_PULSE_RANGE_MIN_US 1000
#define MSP_FC_PULSE_RANGE_MAX_US 2000

/* iNav TIM_USE_SERVO (tools/reference/inav-7.1.0-rc1/src/main/drivers/timer.h:118). */
/* iNav 8.0 timer.h: TIM_USE_MOTOR (1<<2) | TIM_USE_SERVO (1<<3).  Every local
 * output is a PWM slot the mixer may drive either way, which is exactly what
 * TIM_USE_OUTPUT_AUTO means on an iNav target, so the mapping reports 0x0C
 * rather than pinning the slot to SERVO. */

/* iNav MAX_SAFE_HOMES (tools/reference/inav-7.1.0-rc1/src/main/navigation/navigation.h:47). */
#define MSP_FC_MAX_SAFE_HOMES 8
/* iNav MAX_FW_LAND_APPOACH_SETTINGS = MAX_SAFE_HOMES + 9 (navigation.h:74). */
#define MSP_FC_FW_APPROACH_COUNT (MSP_FC_MAX_SAFE_HOMES + 9)
_Static_assert(FW_AUTOLAND_APPROACH_COUNT == MSP_FC_FW_APPROACH_COUNT,
               "MSP approach slots must match the autoland array");
_Static_assert(FW_AUTOLAND_MISSION_APPROACH_BASE == MSP_FC_MAX_SAFE_HOMES,
               "mission approach base must match the safehome slots");
_Static_assert(MAX_SAFE_HOMES == MSP_FC_MAX_SAFE_HOMES,
               "safehome store width must match the MSP record width");

/* iNav battery enums (tools/reference/inav-7.1.0-rc1/src/main/sensors/battery_config_structs.h:35-45). */
#define MSP_FC_BAT_VOLTAGE_RAW     0
#define MSP_FC_BAT_VOLTAGE_SAG_COMP 1
#define MSP_FC_BAT_CAPACITY_MAH    0
#define MSP_FC_BAT_CAPACITY_MWH    1
/* iNav currentSensor_e max (HALL_ADC) accepted by MSP_CURRENT_METER_CONFIG. */
#define MSP_FC_CURRENT_METER_TYPE_MAX 5

/* iNav MAX_SUPPORTED_RC_CHANNEL_COUNT without USE_24CHANNELS (rx/rx.h:88). */
#define MSP_FC_MAX_RC_CHANNEL_COUNT 18

#define MSP_FC_SENSOR_IMU        0x0001
#define MSP_FC_ANALOG_MAX_VBAT   255
#define MSP_FC_RC_MIN_US         1000
#define MSP_FC_RC_MAX_US         2000
#define MSP_FC_MIXER_CUSTOM_AIRPLANE 24

#define MSP_FC_API_PROTOCOL  0
#define MSP_FC_API_MAJOR     2
#define MSP_FC_API_MINOR     5
#define MSP_FC_VERSION_MAJOR 8
#define MSP_FC_VERSION_MINOR 0
#define MSP_FC_VERSION_PATCH 0
#define MSP_FC_HW_REVISION   1

/*
 * Feature bits. Values come from iNav's feature flag enum
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/config.h:50,56,68); MSP_FEATURE itself reports a
 * single uint32 mask (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:974).  Bit 16
 * (FEATURE_LED_STRIP) is reported from the project feature_led_strip
 * parameter, which replaces iNav's featureConfig bit (config.h:68).
 */

/*
 * iNav setting type codes (tools/reference/inav-7.1.0-rc1/src/main/fc/settings.h:22-30). Section and
 * mode are separate bytes in MSP2_COMMON_SETTING_INFO
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:3437-3441).
 */
#define MSP_SETTING_TYPE_U8     0
#define MSP_SETTING_TYPE_U16    2
#define MSP_SETTING_TYPE_I16    3
#define MSP_SETTING_TYPE_U32    4
#define MSP_SETTING_TYPE_FLOAT  5 /* iNav VAR_FLOAT (8.0 fc/settings.h:22) */
#define MSP_SETTING_SECTION_MASTER 0
/* Section field values are iNav's SETTING_SECTION_OFFSET bits (8.0
 * fc/settings.h:27-35). */
#define MSP_SETTING_SECTION_BATTERY_CONFIG 24 /* 3 << 3 */
#define MSP_SETTING_SECTION_MIXER_CONFIG   32 /* 4 << 3 */
#define MSP_SETTING_MODE_DIRECT    0
#define MSP_SETTING_MODE_LOOKUP    0x40 /* iNav SETTING_MODE_OFFSET is 6 */

/*
 * The servo model is iNav's: MAX_SUPPORTED_SERVOS (16) logical servos, each
 * with min/max/middle/rate in servoParams[], driven by MAX_SERVO_RULES (32)
 * mix rules per profile.  MSP_SERVO_CONFIGURATIONS always reports all 16.
 */
#define MSP_FC_SERVO_CONFIG_SIZE  14
#define MSP_FC_SERVO_FORWARD_UNUSED 255
#define MSP_FC_SERVO_TRAVEL_MAX_US  2000
#define MSP_FC_MIXER_PLATFORM_AIRPLANE 1
#define MSP_FC_INAV_MIXER_SIZE 9
#define MSP_FC_EZ_TUNE_SIZE 11

/*
 * MSP2_INAV_SERVO_MIXER (0x2020) is iNav's two-profile dump
 * (fc_msp.c:517-543): active profile first, then nextMixerProfileIndex, each
 * MAX_SERVO_RULES * 6 bytes -> 384 bytes total.  MSP2_INAV_SET_SERVO_MIXER
 * (0x2021) carries one profile worth of rules, 32 * 6 = 192 bytes.
 */
#define MSP_FC_INAV_SERVO_MIXER_RULES          32
#define MSP_FC_INAV_SERVO_MIXER_RULE_SIZE      6
#define MSP_FC_INAV_SERVO_MIXER_PROFILE_COUNT  2
#define MSP_FC_INAV_SERVO_MIXER_READ_SIZE \
    (MSP_FC_INAV_SERVO_MIXER_RULES * MSP_FC_INAV_SERVO_MIXER_RULE_SIZE * \
     MSP_FC_INAV_SERVO_MIXER_PROFILE_COUNT)
#define MSP_FC_INAV_SERVO_MIXER_SET_MAX \
    (MSP_FC_INAV_SERVO_MIXER_RULES * MSP_FC_INAV_SERVO_MIXER_RULE_SIZE)
#define MSP_FC_INAV_SERVO_MIXER_SET_SIZE 7
#define MSP_FC_STATUS_EX_SIZE 16
#define MSP_FC_NAME_SIZE 0
#define MSP_FC_DATAFLASH_SUMMARY_SIZE 13

/*
 * iNav LED strip model (tools/reference/inav-7.1.0-rc1/src/main/io/ledstrip.h:24-30).  The counts and
 * wire sizes come from led/led_config.h so the MSP layout and the persisted
 * block cannot drift apart.
 */
#define MSP_FC_LED_MAX_STRIP_LENGTH     LED_CONFIG_MAX_STRIP_LENGTH
#define MSP_FC_LED_CONFIGURABLE_COLORS  LED_CONFIG_COLOR_COUNT
#define MSP_FC_LED_MODE_COUNT           LED_CONFIG_MODE_COUNT
#define MSP_FC_LED_DIRECTION_COUNT      LED_CONFIG_DIRECTION_COUNT
#define MSP_FC_LED_SPECIAL_COLOR_COUNT  LED_CONFIG_SPECIAL_COLOR_COUNT
#define MSP_FC_LED_SPECIAL_MODE         LED_CONFIG_SPECIAL_MODE

#define MSP_FC_LED_COLOR_SIZE  LED_CONFIG_COLOR_SIZE
#define MSP_FC_LED_CONFIG_SIZE LED_CONFIG_LEGACY_SIZE
#define MSP_FC_LED_CONFIG_EX_SIZE LED_CONFIG_EX_SIZE

#define MSP_FC_LED_COLORS_SIZE \
    (MSP_FC_LED_CONFIGURABLE_COLORS * MSP_FC_LED_COLOR_SIZE)
#define MSP_FC_LED_STRIP_CONFIG_SIZE \
    (MSP_FC_LED_MAX_STRIP_LENGTH * MSP_FC_LED_CONFIG_SIZE)
#define MSP_FC_LED_STRIP_CONFIG_EX_SIZE \
    (MSP_FC_LED_MAX_STRIP_LENGTH * MSP_FC_LED_CONFIG_EX_SIZE)
#define MSP_FC_LED_STRIP_MODECOLOR_SIZE \
    ((MSP_FC_LED_MODE_COUNT * MSP_FC_LED_DIRECTION_COUNT + \
      MSP_FC_LED_SPECIAL_COLOR_COUNT) * 3)

/* MSP_BOARD_INFO fields before the target name: identifier(4) +
 * hardwareRevision(2) + osdUsed(1) + commCapabilities(1) + nameLength(1).
 * The target name itself is TARGET_NAME without its NUL. */
#define MSP_FC_BOARD_INFO_BASE_SIZE 9

/* tools/reference/inav-7.1.0-rc1/src/main/build/version.h:28-34: BUILD_DATE_LENGTH 11 +
 * BUILD_TIME_LENGTH 8 + GIT_SHORT_REVISION_LENGTH 8. */
#define MSP_FC_BUILD_HASH_SIZE  8
#define MSP_FC_BUILD_INFO_SIZE  27

/* iNav MAX_NAME_LENGTH (iNav 7.1.0-RC1 src/main/fc/config.h:30). */
#define MSP_FC_MAX_NAME_LENGTH 16

#define MSP_FC_SIZE_DYNAMIC (-1)

/* iNav family identifier; Configurator keys on these four bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/build/version.h:21, FC_FIRMWARE_NAME). */
static const char s_fcVariant[4] = {'I', 'N', 'A', 'V'};
static const char s_boardName[4] = {'G', 'Y', '8', '7'};
static const char s_buildDate[12] = __DATE__;
static const char s_buildTime[9] = __TIME__;
static const char s_buildHash[MSP_FC_BUILD_HASH_SIZE] = "local000";

static int32_t s_lastRollCdeg;
static int32_t s_lastPitchCdeg;
static int32_t s_lastYawCdeg;

/*
 * MSP_SET_RESET_CURR_PID needs the live PID profile; the control service owns
 * it.  The weak default keeps host test binaries that link this file without
 * control.c linkable, the same contract as the other weak hooks below.
 */
__attribute__((weak)) void controlResetPidProfile(void)
{
}

__attribute__((weak)) bool mspFcSnapshotImu(imuSample_t *out)
{
    (void)out;
    return false;
}

__attribute__((weak)) bool mspFcSnapshotMag(magSample_t *out)
{
    (void)out;
    return false;
}

/*
 * The output service is not linked into every narrow test binary, so the
 * armed flag is a weak reference and reads as "not armed" when absent.
 */
extern bool rcOutputIsArmed(void) __attribute__((weak));
/* The HIL debug word reports state owned by modules that narrow test binaries
 * do not link.  Absent symbols read as MANUAL / not failsafing. */
extern outputMode_t controlGetMode(void) __attribute__((weak));
extern bool failsafeIsActive(void) __attribute__((weak));
extern void failsafeOnRxSuspend(void) __attribute__((weak));
extern void failsafeOnRxResume(void) __attribute__((weak));

/* Narrow test binaries link msp_fc.c without sensor_bus.c. */
extern bool sensorBusSetMagAlign(int32_t align) __attribute__((weak));
extern osdLayoutsConfig_t *osdLayouts(void) __attribute__((weak));
extern void osdSetLayout(uint8_t layout) __attribute__((weak));
extern void osdRender(void) __attribute__((weak));
extern uint16_t osdCharAt(uint8_t x, uint8_t y) __attribute__((weak));
extern osdConfig_t *osdConfigGet(void) __attribute__((weak));

__attribute__((weak)) bool mspFcSnapshotAttitude(int32_t *rollCdeg,
                                                 int32_t *pitchCdeg,
                                                 int32_t *yawCdeg,
                                                 bool *valid)
{
    (void)rollCdeg;
    (void)pitchCdeg;
    (void)yawCdeg;
    (void)valid;
    return false;
}

__attribute__((weak)) uint8_t mspFcSnapshotRc(uint16_t *us, uint8_t *rssi)
{
    (void)us;
    (void)rssi;
    return 0;
}

__attribute__((weak)) uint8_t mspFcSnapshotServo(uint16_t *pulseUs)
{
    (void)pulseUs;
    return 0;
}

__attribute__((weak)) uint32_t mspFcSnapshotStatusFlags(void)
{
    return 0;
}

__attribute__((weak)) bool mspFcSnapshotSensorHealth(mspFcSensorHealth_t *out)
{
    (void)out;
    return false;
}

__attribute__((weak)) uint16_t mspFcSnapshotCycleTimeUs(void)
{
    return 0;
}

__attribute__((weak)) uint32_t mspFcSnapshotActiveBoxes(void)
{
    return 0;
}

extern bool navigationIsBlockingArming(void) __attribute__((weak));

__attribute__((weak)) uint32_t mspFcSnapshotArmingFlags(void)
{
    uint32_t flags = 0;

    if (navigationIsBlockingArming != NULL && navigationIsBlockingArming()) {
        flags |= MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE;
    }
    return flags;
}

__attribute__((weak)) bool mspFcSnapshotAnalog(mspFcAnalog_t *out)
{
    (void)out;
    return false;
}

__attribute__((weak)) bool mspFcSnapshotUid(uint32_t uid[3])
{
    (void)uid;
    return false;
}

__attribute__((weak)) uint8_t mspFcSnapshotMotors(uint16_t *pulseUs)
{
    (void)pulseUs;
    return 0;
}

/* Persistence hook. The weak default is a safe no-op: targets or tests
 * without a storage backend ACK the command without writing anything.
 * The FC build overrides this with storageSave(). */
__attribute__((weak)) bool mspFcSaveConfig(void)
{
    return true;
}

static volatile bool s_rebootPending;

bool mspFcRebootPending(void)
{
    return s_rebootPending;
}

void mspFcRebootPendingClear(void)
{
    s_rebootPending = false;
}

static void putU16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFF);
    dst[1] = (uint8_t)((value >> 8) & 0xFF);
}

static void putU32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFF);
    dst[1] = (uint8_t)((value >> 8) & 0xFF);
    dst[2] = (uint8_t)((value >> 16) & 0xFF);
    dst[3] = (uint8_t)((value >> 24) & 0xFF);
}

static uint16_t readU16(const uint8_t *src)
{
    return (uint16_t)(src[0] | (src[1] << 8));
}

static int16_t readI16(const uint8_t *src)
{
    return (int16_t)readU16(src);
}

/*
 * Motor mixer unit chain: the PG block stores a fraction of full throttle in
 * Q16.16 (65536 == 1.0), the wire stores iNav's (value + 2.0) * 1000 with
 * constrainf(.., 0, 4) applied (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:584-598).
 */
static uint16_t motorMixerToWire(int32_t q16)
{
    int32_t wire = (int32_t)(((int64_t)q16 * 1000) / 65536) + 2000;

    if (wire < 0) {
        wire = 0;
    } else if (wire > 4000) {
        wire = 4000;
    }
    return (uint16_t)wire;
}

static int32_t motorMixerFromWire(uint16_t wire)
{
    return ((int32_t)wire - 2000) * 65536 / 1000;
}

static uint32_t readU32(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}

/*
 * Logical servo count, not the target's physical PWM count: iNav reports
 * MAX_SUPPORTED_SERVOS for both MSP2_INAV_MIXER and MSP_SERVO_CONFIGURATIONS
 * regardless of how many outputs the board wires.  mixerSetUsableOutputs()
 * therefore no longer influences this value.
 */
#define MSP_FC_SERVO_COUNT ((uint8_t)MAX_SUPPORTED_SERVOS)

uint8_t mspFcServoCount(void)
{
    return MSP_FC_SERVO_COUNT;
}

/*
 * Write one parameter and prove the value paramSet() applied is what paramGet()
 * then reports.  Battery frames are validated as a whole before the first call,
 * so a false here can only mean the table lost an entry.
 */
static void syncProjectedParams(const char *name)
{
    uint8_t index;

    if (strcmp(name, "pid_type") == 0) {
        pidProfilesSyncControllerTypeFromParam();
    }
    if (strncmp(name, "max_angle_inclination_", 22) == 0) {
        pidProfilesSyncLimitsFromParams();
    }
    pidProfilesSyncGainsFromParams();
    if (!controlRateProfileParamIsRate(name)) {
        return;
    }
    index = controlRateProfileIndex();
    controlRateProfileParamsStore(index);
    setControlRateProfile(index);
}

static bool setParameterValue(const char *name, int32_t value)
{
    int32_t applied = 0;
    int32_t stored = 0;

    if (!paramSet(name, value, &applied)) {
        return false;
    }
    if (!(paramGet(name, &stored) && stored == applied)) {
        return false;
    }
    syncProjectedParams(name);
    return true;
}

static void putI16(uint8_t *dst, int32_t value)
{
    if (value > INT16_MAX) {
        value = INT16_MAX;
    } else if (value < INT16_MIN) {
        value = INT16_MIN;
    }
    putU16(dst, (uint16_t)(int16_t)value);
}

static int boxNamesLength(void)
{
    int length = 0;

    for (uint8_t i = 0; i < rcModesActiveBoxCount(); i++) {
        boxId_e box;

        if (!rcModesActiveBoxAt(i, &box)) {
            continue;
        }
        length += (int)strlen(rcModesBoxName(box)) + 1;
    }
    return length;
}

static void writeApiVersion(uint8_t *reply)
{
    reply[0] = MSP_FC_API_PROTOCOL;
    reply[1] = MSP_FC_API_MAJOR;
    reply[2] = MSP_FC_API_MINOR;
}

static void writeVariant(uint8_t *reply)
{
    memcpy(reply, s_fcVariant, sizeof(s_fcVariant));
}

static void writeFcVersion(uint8_t *reply)
{
    reply[0] = MSP_FC_VERSION_MAJOR;
    reply[1] = MSP_FC_VERSION_MINOR;
    reply[2] = MSP_FC_VERSION_PATCH;
}

static int boardInfoLength(void)
{
    return MSP_FC_BOARD_INFO_BASE_SIZE + (int)(sizeof(TARGET_NAME) - 1);
}

static void writeBoardInfo(uint8_t *reply)
{
    /* tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:368 streams
     * boardIdentifier, hardwareRevision, osdUsed,
     * commCapabilities, targetNameLength and targetName. Configurator 8.0.1
     * reads the trailing fields for any firmware newer than 4.1.0, so a short
     * reply aborts its connect chain. */
    memcpy(reply, s_boardName, sizeof(s_boardName));
    putU16(&reply[4], MSP_FC_HW_REVISION);
    reply[6] = 0;    /* osdUsed: no OSD hardware on this board */
    reply[7] = 0x01; /* commCapabilities: VCP (USB Serial/JTAG), no softserial */
    reply[8] = (uint8_t)(sizeof(TARGET_NAME) - 1);
    memcpy(&reply[MSP_FC_BOARD_INFO_BASE_SIZE], TARGET_NAME,
           sizeof(TARGET_NAME) - 1);
}

static void writeBuildInfo(uint8_t *reply)
{
    memcpy(reply, s_buildDate, 11);
    memcpy(&reply[11], s_buildTime, 8);
    memcpy(&reply[19], s_buildHash, sizeof(s_buildHash));
}

static void writeDataflashSummary(uint8_t *reply)
{
    /* iNav 7.1.0-RC1 fc_msp.c:312-324 takes the !USE_FLASHFS branch on a
     * board without flash: flags 0 (not ready), then zero sectors,
     * totalSize and usedSize. */
    reply[0] = 0;
    putU32(&reply[1], 0);
    putU32(&reply[5], 0);
    putU32(&reply[9], 0);
}

static bool imuAvailable(void)
{
    imuSample_t sample;

    return mspFcSnapshotImu(&sample);
}

/* averageSystemLoadPercent comes from the scheduler's completed busy window
 * (sched/scheduler.c); a target without the scheduler has no measurement. */
static uint16_t averageSystemLoadPercent(void)
{
    uint32_t load = schedulerGetSystemLoadPercent != NULL
                        ? schedulerGetSystemLoadPercent()
                        : 0U;

#if defined(TARGET_ESP32S3)
    /* The S3 scheduler sums both shard cores into one single-core-equivalent
     * load. MSP reports the per-core average expected by the Configurator, so
     * halve that aggregate on S3. CLI status/tasks keep the raw aggregate. */
    load /= 2U;
#endif
    return (uint16_t)load;
}

static void writeStatus(uint8_t *reply)
{
    uint16_t sensorStatus = imuAvailable() ? MSP_FC_SENSOR_IMU : 0;

    putU16(&reply[0], mspFcSnapshotCycleTimeUs());
    putU16(&reply[2], 0);
    putU16(&reply[4], sensorStatus);
    putU32(&reply[6], mspFcSnapshotActiveBoxes());
    reply[10] = systemConfig.current_profile_index;
}

/*
 * MSP_STATUS_EX is MSP_STATUS plus load, arming flags and accelerometer
 * calibration bits (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:428-449). Offset 11 carries
 * averageSystemLoadPercent, which iNav publishes from its scheduler window
 * (iNav 8.0 fc_msp.c:452, scheduler.c:120-128); here it is the last completed
 * busy window from sched/scheduler.c, in percent.
 */
static void writeStatusEx(uint8_t *reply)
{
    uint16_t sensorStatus = imuAvailable() ? MSP_FC_SENSOR_IMU : 0;
    uint32_t flags = mspFcSnapshotStatusFlags();

    putU16(&reply[0], mspFcSnapshotCycleTimeUs());
    putU16(&reply[2], 0);
    putU16(&reply[4], sensorStatus);
    putU32(&reply[6], flags);
    reply[10] = systemConfig.current_profile_index;
    putU16(&reply[11], averageSystemLoadPercent());
    /* iNav fc_msp.c:435-444 writes the low 16 bits of armingFlags. */
    putU16(&reply[13], (uint16_t)mspFcSnapshotArmingFlags());
    reply[15] = calibAccelFaceMask();
}

/*
 * MSP_SENSOR_STATUS (151), 9 bytes
 * (iNav 8.0/src/main/fc/fc_msp.c:415-423): isHardwareHealthy, then the gyro,
 * accelerometer, compass, barometer, GPS, rangefinder, pitot and optical-flow
 * hardware status bytes. The Configurator renders 0 as absent, 1 as healthy
 * and anything else as an error icon (js/serial_backend.js
 * sensor_status_update_icon).
 *
 * The first eight bytes come from the sensor-bus probe results; GPS comes from
 * gnssSolutionHwStatus() and the rangefinder from getHwRangefinderStatus().
 * No pitot-status or optical-flow driver exists here, so those two report 0.
 * Hardware health is 1 only when the accgyro part is usable and no probed part
 * ACKed with an unknown id: an absent optional part (for example a board
 * without a compass) is not a hardware fault, while a part that answers but
 * cannot be identified is.
 */
static uint8_t gpsStatusCode(void)
{
    /* iNav 8.0 diagnostics.c:178-196 + gps.c:392-395,642-645. */
    if (gnssSolutionHwStatus == NULL) {
        return 0U;
    }
    return gnssSolutionHwStatus();
}

static bool sensorHardwareHealthy(const mspFcSensorHealth_t *health)
{
    /* iNav isHardwareHealthy() fails for UNAVAILABLE (2) as well as
     * UNHEALTHY, and a requested-but-missing part reports 2. */
    return health->imuHealthy && !health->wrongIdPresent &&
           health->acc != 2 && health->baro != 2 && health->mag != 2 &&
           health->pitot != 2;
}

static void writeSensorStatus(uint8_t *reply)
{
    mspFcSensorHealth_t health;

    memset(&health, 0, sizeof(health));
    (void)mspFcSnapshotSensorHealth(&health);

    reply[0] = sensorHardwareHealthy(&health) ? 1 : 0;
    reply[1] = health.gyro;
    reply[2] = health.acc;
    reply[3] = health.mag;
    reply[4] = health.baro;
    reply[5] = gpsStatusCode();
    reply[6] = getHwRangefinderStatus != NULL
                   ? (uint8_t)getHwRangefinderStatus()
                   : 0;
    reply[7] = health.pitot;
    reply[8] = 0;
}

/*
 * iNav packSensorStatus() bitmap (iNav 8.0/src/main/fc/fc_msp_box.c:479-499):
 * acc bit0, baro bit1, mag bit2, GPS bit3, rangefinder bit4, optical-flow
 * bit5, pitot bit6, temperature bit7 and hardware-failure bit15. Only the
 * sensors this firmware has a source for are set; optical flow and temperature
 * have no driver, so those bits stay clear. The rangefinder bit follows a
 * detected rangefinder (rangefinderIsDetected(), iNav sensors(SENSOR_RANGEFINDER)),
 * and the pitot bit follows the accepted MSP airspeed frame count, the local
 * equivalent of iNav's "configured and detected" sensors() test.
 */
static uint16_t packSensorStatus(const mspFcSensorHealth_t *health)
{
    uint16_t status = 0;

    if (health->acc == 1) {
        status |= 1u << 0;
    }
    if (health->baro == 1) {
        status |= 1u << 1;
    }
    if (health->mag == 1) {
        status |= 1u << 2;
    }
    if (gpsStatusCode() == 1) {
        status |= 1u << 3;
    }
    if (rangefinderIsDetected != NULL && rangefinderIsDetected()) {
        status |= 1u << 4;
    }
    if (health->pitot == 1) {
        status |= 1u << 6;
    }
    if (!sensorHardwareHealthy(health)) {
        status |= 1u << 15;
    }
    return status;
}

/*
 * MSP2_INAV_STATUS (0x2000), 18 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:452-470): cycleTime(u16), i2cErrorCounter
 * (u16), packSensorStatus()(u16), averageSystemLoad(u16), profile byte,
 * armingFlags(u32), boxModeFlags and mixerProfile. Configurator 8.0.1 reads
 * the first 13 bytes positionally and takes the last byte as the mixer
 * profile (js/msp/MSPHelper.js MSPV2_INAV_STATUS), so the box bitmap may be
 * any width below that. This firmware has 11 boxes, which fits one u32.
 *
 * i2cErrorCounter has no source: hw/hal_i2c.h exposes no error counter.
 * averageSystemLoad (offset 6) is the scheduler's completed busy window, as
 * iNav publishes averageSystemLoadPercent (fc_msp.c:452,472).
 * The Configurator takes the low nibble as a 0-based control-profile index and
 * the high nibble as a 0-based battery-profile index. This firmware has one of
 * each, so both nibbles are 0; the trailing mixer-profile byte is unchanged.
 */
static void writeInavStatus(uint8_t *reply)
{
    mspFcSensorHealth_t health;

    memset(&health, 0, sizeof(health));
    (void)mspFcSnapshotSensorHealth(&health);

    putU16(&reply[0], mspFcSnapshotCycleTimeUs());
    putU16(&reply[2], 0);
    putU16(&reply[4], packSensorStatus(&health));
    putU16(&reply[6], averageSystemLoadPercent());
    reply[8] = 0;
    putU32(&reply[9], mspFcSnapshotArmingFlags());
    putU32(&reply[13], mspFcSnapshotActiveBoxes());
    putU32(&reply[17], 0);
    reply[21] = 0;
}

/*
 * MSP_ACTIVEBOXES (113), one u32
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:420-426). iNav packs bit i for the box at
 * index i of the MSP_BOXIDS reply (fc_msp_box.c:371-444), and Configurator
 * 8.0.1 maps bit i back through its AUX_CONFIG list, which is built in the
 * same MSP_BOXIDS order (js/fc.js isModeBitSet). Both replies now walk the
 * runtime active list, so mspFcSnapshotActiveBoxes() carries those bit
 * positions.
 */
static void writeActiveBoxes(uint8_t *reply)
{
    putU32(reply, mspFcSnapshotActiveBoxes());
    putU32(&reply[4], 0);
}

/*
 * MSP_SERVO (103), always 32 bytes (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:491-493,
 * MAX_SUPPORTED_SERVOS 16).  Slots the mixer did not drive report
 * servoParams[i].middle, matching iNav flight/servos.c:357-416, instead of a
 * shorter frame the Configurator cannot index.
 */
static void writeServo(uint8_t *reply)
{
    uint16_t pulses[MSP_FC_MAX_SERVO_CHANNELS];
    uint8_t count;

    for (uint8_t i = 0; i < MSP_FC_MAX_SERVO_CHANNELS; i++) {
        pulses[i] = (uint16_t)servoParams[i].middle;
    }
    count = mspFcSnapshotServo(pulses);
    if (count > MSP_FC_MAX_SERVO_CHANNELS) {
        count = MSP_FC_MAX_SERVO_CHANNELS;
    }
    for (uint8_t i = 0; i < MSP_FC_MAX_SERVO_CHANNELS; i++) {
        uint16_t value = i < count ? pulses[i]
                                   : (uint16_t)servoParams[i].middle;

        putU16(&reply[i * 2], value);
    }
}

static void writeRc(uint8_t *reply)
{
    uint16_t us[MSP_FC_RC_CHANNELS];
    uint8_t rssi = 0;
    uint8_t count;

    memset(us, 0, sizeof(us));
    count = mspFcSnapshotRc(us, &rssi);
    (void)rssi;
    if (count > MSP_FC_RC_CHANNELS) {
        count = MSP_FC_RC_CHANNELS;
    }
    for (uint8_t i = 0; i < MSP_FC_RC_CHANNELS; i++) {
        /* Canonical rcChannels_t is already A, E, R, T (iNav
         * rx/rx.c:72, fc_msp.c:621-625): no wire conversion. */
        uint16_t value = i < count ? us[i] : 0;

        if (value != 0) {
            if (value < MSP_FC_RC_MIN_US) {
                value = MSP_FC_RC_MIN_US;
            } else if (value > MSP_FC_RC_MAX_US) {
                value = MSP_FC_RC_MAX_US;
            }
        }
        putU16(&reply[i * 2], value);
    }
}

static void writeAnalog(uint8_t *reply)
{
    mspFcAnalog_t analog;

    memset(&analog, 0, sizeof(analog));
    (void)mspFcSnapshotAnalog(&analog);
    reply[0] = analog.vbatDeciVolt > MSP_FC_ANALOG_MAX_VBAT
                   ? (uint8_t)MSP_FC_ANALOG_MAX_VBAT
                   : (uint8_t)analog.vbatDeciVolt;
    putU16(&reply[1], analog.mahDrawn);
    /* iNav writes RSSI as uint16 (fc_msp.c:655), so every later field moves. */
    putU16(&reply[3], analog.rssi);
    putU16(&reply[5], analog.ampsCentiAmp);
}

/*
 * The Configurator Sensors tab divides the MSP_RAW_IMU magnetometer fields by
 * 1090 (inav-configurator 8.0.1 js/msp/MSPHelper.js:151-153); iNav fc_msp.c
 * 488-490 publishes mag.magADC, which is in the same roughly 1090 LSB/G
 * domain.  The snapshot is the physical Q15 gauss view (32768 = 1 G), so
 * convert with 1090 / 32768, round half away from zero and saturate to int16.
 * This is an intentional deviation: iNav publishes normalized magADC.
 */
static int16_t mspMagFromQ15(int16_t value)
{
    const int32_t numerator = (int32_t)value * 1090;
    /* 1090/32768 scaled by 2^15; round half away from zero via shift. */
    int32_t scaled = fcDivRoundS32Pow2(numerator, 15);
    if (scaled > INT16_MAX) {
        return INT16_MAX;
    }
    if (scaled < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)scaled;
}

/*
 * iNav MSP_RAW_IMU scale and sign (fc_msp.c:480-495):
 *   accel is lrintf(accADCf * 512) with accADCf in g. The project samples
 *   2048 LSB/g, so counts / 4 is the same wire value.
 *   gyro is gyroRateDps(), an integer number of dps. The project samples
 *   16 LSB/dps, so counts / 16 is the same wire value.
 *   iNav transmits the internal accADCf / gyroADCf with no extra sign
 *   conversion; the snapshot already carries the calibrated, board-rotated
 *   body vector, so no axis is negated. Round half away from zero, matching
 *   mspMagFromQ15; shift 2 is /4 and shift 4 is /16.
 */
static int32_t mspRawImuScale(int16_t counts, uint8_t shift)
{
    return fcDivRoundS32Pow2((int32_t)counts, shift);
}

static void writeRawImu(uint8_t *reply)
{
    imuSample_t sample;
    magSample_t mag;

    memset(&sample, 0, sizeof(sample));
    if (mspFcSnapshotImu(&sample)) {
        putI16(&reply[0], mspRawImuScale(sample.ax, 2));
        putI16(&reply[2], mspRawImuScale(sample.ay, 2));
        putI16(&reply[4], mspRawImuScale(sample.az, 2));
        putI16(&reply[6], mspRawImuScale(sample.gx, 4));
        putI16(&reply[8], mspRawImuScale(sample.gy, 4));
        putI16(&reply[10], mspRawImuScale(sample.gz, 4));
    } else {
        memset(reply, 0, 12);
    }

    memset(&mag, 0, sizeof(mag));
    if (mspFcSnapshotMag(&mag)) {
        putI16(&reply[12], mspMagFromQ15(mag.mx));
        putI16(&reply[14], mspMagFromQ15(mag.my));
        putI16(&reply[16], mspMagFromQ15(mag.mz));
    } else {
        memset(&reply[12], 0, 6);
    }
}

static void writeAttitude(uint8_t *reply)
{
    int32_t roll = s_lastRollCdeg;
    int32_t pitch = s_lastPitchCdeg;
    int32_t yaw = s_lastYawCdeg;
    bool valid = false;

    if (mspFcSnapshotAttitude(&roll, &pitch, &yaw, &valid) && valid) {
        s_lastRollCdeg = roll;
        s_lastPitchCdeg = pitch;
        s_lastYawCdeg = yaw;
    } else {
        roll = s_lastRollCdeg;
        pitch = s_lastPitchCdeg;
        yaw = s_lastYawCdeg;
    }

    /* Exact constant-reciprocal divisions preserve C truncation. */
    putI16(&reply[0], fcDivS32By10(roll));
    putI16(&reply[2], fcDivS32By10(pitch));
    {
        /* C `%` semantics via exact /36000 quotient subtraction. */
        int32_t yawTurns = fcDivS32By36000(yaw);

        yaw -= yawTurns * 36000;
    }
    if (yaw < 0) {
        yaw += 36000;
    }
    putI16(&reply[4], fcDivS32By100(yaw));
}

static void writeUid(uint8_t *reply)
{
    uint32_t uid[3] = {0, 0, 0};

    (void)mspFcSnapshotUid(uid);
    for (size_t i = 0; i < sizeof(uid) / sizeof(uid[0]); i++) {
        putU32(&reply[i * 4], uid[i]);
    }
}

static void writeMotor(uint8_t *reply)
{
    uint16_t pulses[MSP_FC_MOTOR_COUNT];
    uint8_t count;

    memset(pulses, 0, sizeof(pulses));
    count = mspFcSnapshotMotors(pulses);
    if (count > MSP_FC_MOTOR_COUNT) {
        count = MSP_FC_MOTOR_COUNT;
    }
    for (uint8_t i = 0; i < MSP_FC_MOTOR_COUNT; i++) {
        putU16(&reply[i * 2], i < count ? pulses[i] : 0);
    }
}

/*
 * MSP_MIXER (42), one byte (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1005-1007): iNav
 * writes the constant 3 because mixerMode is no longer configurable.  The local
 * fixed-wing preset value is internal only and must not leak onto this wire.
 */
static void writeMixer(uint8_t *reply)
{
    reply[0] = 3;
}

static void writeCommonMotorMixer(uint8_t *reply)
{
    memset(reply, 0, MSP_FC_COMMON_MOTOR_MIXER_SIZE);
    for (uint8_t i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        const motorMixer_t *mixer = &motorProfile.mixer[i];
        uint8_t *entry = &reply[i * MSP_FC_COMMON_MOTOR_MIXER_ENTRY_SIZE];

        putU16(&entry[0], motorMixerToWire(mixer->throttle));
        putU16(&entry[2], motorMixerToWire(mixer->roll));
        putU16(&entry[4], motorMixerToWire(mixer->pitch));
        putU16(&entry[6], motorMixerToWire(mixer->yaw));
    }
    /*
     * The second segment describes the next mixer profile.  This firmware has
     * a single motor profile, so the segment must carry the neutral encoding
     * (wire 2000, value 0) rather than zero bytes: a zero wire value decodes
     * to -2.0 and is treated as a real rule by the Configurator.
     */
    for (uint8_t i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        uint8_t *entry = &reply[MSP_FC_COMMON_MOTOR_MIXER_SEGMENT_SIZE +
                                i * MSP_FC_COMMON_MOTOR_MIXER_ENTRY_SIZE];

        putU16(&entry[0], motorMixerToWire(0));
        putU16(&entry[2], motorMixerToWire(0));
        putU16(&entry[4], motorMixerToWire(0));
        putU16(&entry[6], motorMixerToWire(0));
    }
}

static void writeFeature(uint8_t *reply)
{
    putU32(reply, featureMask());
}

/*
 * MSP_SET_FEATURE (37), exactly 4 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:2741-2748): clear every feature, then set
 * the bits present in the mask.  featureApplyMask() owns the mapping so the
 * CLI `feature` command and this handler cannot drift apart.
 */
static int handleSetFeature(const mspPacket_t *request, uint8_t *reply,
                            int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != 4) {
        return -1;
    }
    if (!featureApplyMask(readU32(request->payload))) {
        return -1;
    }
    rcModesRebuildActiveBoxes();
    return 0;
}

/*
 * iNav's MSP2_INAV_MIXER payload (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1493-1501):
 * motorDirectionInverted, padding, motorstopOnLow, platformType, hasFlaps,
 * appliedMixerPreset(u16), MAX_SUPPORTED_MOTORS, MAX_SUPPORTED_SERVOS.
 * The two counts are rule-table capacities, not the number of wired outputs.
 */
void mspFcWriteInavMixer(uint8_t *reply)
{
    uint8_t index = systemConfig.current_mixer_profile_index;
    const mixerConfig_t *config;

    if (index >= MAX_MIXER_PROFILE_COUNT) {
        index = 0;
    }
    config = &mixerProfiles[index].mixer_config;

    reply[0] = (uint8_t)(config->motorDirectionInverted ? 1 : 0);
    reply[1] = 0;                       /* was yaw_jump_prevention_limit */
    reply[2] = config->motorstopOnLow;
    reply[3] = config->platformType;
    reply[4] = config->hasFlaps;
    putU16(&reply[5], config->appliedMixerPreset);
    reply[7] = MAX_SUPPORTED_MOTORS;
    reply[8] = MSP_FC_SERVO_COUNT;
}

static void writeInavMixer(uint8_t *reply)
{
    mspFcWriteInavMixer(reply);
}

static uint8_t mixerProfileIndex(uint8_t offset)
{
    uint8_t active = systemConfig.current_mixer_profile_index;

    if (active >= MAX_MIXER_PROFILE_COUNT) {
        active = 0;
    }
    return (uint8_t)((active + offset) % MAX_MIXER_PROFILE_COUNT);
}

/*
 * MSP2_INAV_SERVO_MIXER (0x2020), 2 * 32 * 6 = 384 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/flight/servos.h:107-115 and fc_msp.c:517-543): each
 * profile is emitted rule by rule with targetChannel, inputSource, the signed
 * rate -1000..1000, speed and conditionId; the active profile comes first,
 * then the next profile index, exactly like iNav's nextMixerProfileIndex.
 * Every one of the 32 rule slots is dumped, so the frame size never depends on
 * the effective rule count.
 */
static void writeInavServoMixer(uint8_t *reply)
{
    for (uint8_t segment = 0; segment < MSP_FC_INAV_SERVO_MIXER_PROFILE_COUNT;
         segment++) {
        uint8_t profile = mixerProfileIndex(segment);
        uint8_t base = (uint8_t)(segment * MSP_FC_INAV_SERVO_MIXER_RULES *
                                 MSP_FC_INAV_SERVO_MIXER_RULE_SIZE);

        for (uint8_t i = 0; i < MSP_FC_INAV_SERVO_MIXER_RULES; i++) {
            const servoMixer_t *rule = &mixerProfiles[profile].ServoMixers[i];
            uint8_t *entry =
                &reply[base + i * MSP_FC_INAV_SERVO_MIXER_RULE_SIZE];

            entry[0] = rule->targetChannel;
            entry[1] = rule->inputSource;
            putI16(&entry[2], rule->rate);
            entry[4] = rule->speed;
            /* The internal "always" sentinel is -1 and reads back as wire
             * 0xFF, matching iNav's signed conditionId round trip. */
            entry[5] = (uint8_t)(int8_t)rule->conditionId;
        }
    }
}

/*
 * MSP2_INAV_SET_SERVO_MIXER (0x2021): one 7-byte record, rule index first
 * (iNav 8.0 fc_msp.c:2262-2278).  Bytes 1..6 match the read layout.
 */
static int handleInavServoMixerSet(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    servoMixer_t rule;
    const uint8_t *entry = request->payload;
    uint8_t ruleIndex;
    int16_t wire;
    int8_t condition;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_INAV_SERVO_MIXER_SET_SIZE) {
        return -1;
    }
    ruleIndex = entry[0];
    wire = (int16_t)readU16(&entry[3]);
    condition = (int8_t)entry[6];

    if (ruleIndex >= MAX_SERVO_RULES ||
        entry[1] >= MAX_SUPPORTED_SERVOS ||
        entry[2] >= INPUT_SOURCE_COUNT ||
        condition < -1 || condition >= (int8_t)MAX_LOGIC_CONDITIONS ||
        wire < -MIXER_WIRE_RATE_MAX || wire > MIXER_WIRE_RATE_MAX) {
        return -1;
    }
    rule.targetChannel = entry[1];
    rule.inputSource = entry[2];
    rule.rate = wire;
    rule.speed = entry[5];
    rule.conditionId = condition;

    if (!servoMixerSet(ruleIndex, &rule)) {
        return -1;
    }
    return 0;
}

/*
 * MSP2_INAV_SELECT_MIXER_PROFILE (0x2080), one byte
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:3119-3125).
 * Switches the active mixer profile.  The index lives in the systemConfig PG
 * block, so no parameter is added.  An out-of-range index is clamped to 0,
 * matching iNav.  loadCustomServoMixer() reloads the rule copy and
 * mspFcSaveConfig() persists the block through the target's storage backend.
 */
static int handleSelectMixerProfile(const mspPacket_t *request, uint8_t *reply,
                                    int replySize)
{
    uint8_t index;
    const char *reason = NULL;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 1) {
        return -1;
    }
    if (!outputConfigRuntimeAllowed(true, outputConfigIsArmed(), &reason)) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MAX_MIXER_PROFILE_COUNT) {
        index = 0;
    }
    systemConfig.current_mixer_profile_index = index;
    return mspFcSaveConfig() ? 0 : -1;
}

/*
 * MSP2_INAV_SET_MIXER (0x2011), 9 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:3005-3019).  Six writable fields; the two
 * trailing counts are ignored.
 */
static int handleInavMixerConfigSet(const mspPacket_t *request, uint8_t *reply,
                                    int replySize)
{
    const uint8_t *payload = request->payload;
    uint8_t index = systemConfig.current_mixer_profile_index;
    mixerConfig_t *config;

    const char *reason = NULL;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_INAV_MIXER_SIZE) {
        return -1;
    }
    if (!outputConfigRuntimeAllowed(true, outputConfigIsArmed(), &reason)) {
        return -1;
    }
    if (index >= MAX_MIXER_PROFILE_COUNT) {
        index = 0;
    }
    config = &mixerProfiles[index].mixer_config;

    /*
     * iNav 8.0 fc_msp.c:3128-3142: six writable fields and two ignored counts.
     * platformType is written as sent; the caller owns the resulting mixer
     * mismatch.
     */
    config->motorstopOnLow = (uint8_t)(payload[2] != 0);
    config->motorDirectionInverted = (int8_t)(payload[0] != 0);
    config->platformType = payload[3];
    config->hasFlaps = payload[4];
    config->appliedMixerPreset = readU16(&payload[5]);
    (void)paramSet("motor_direction_inverted",
                   config->motorDirectionInverted ? 1 : 0, NULL);
    return 0;
}

/*
 * MSP2_COMMON_SET_MOTOR_MIXER (0x1006), exactly 9 bytes: one u8 motor index
 * followed by throttle/roll/pitch/yaw as u16 (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:
 * 2183-2192).  One motor per request; the read side is the 192-byte dump, so
 * the two directions deliberately differ.
 */
static int handleCommonMotorMixerSet(const mspPacket_t *request, uint8_t *reply,
                                     int replySize)
{
    uint8_t index;
    motorMixer_t mixer;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_COMMON_SET_MOTOR_MIXER_SIZE) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MAX_SUPPORTED_MOTORS) {
        return -1;
    }
    mixer.throttle = motorMixerFromWire(readU16(&request->payload[1]));
    mixer.roll = motorMixerFromWire(readU16(&request->payload[3]));
    mixer.pitch = motorMixerFromWire(readU16(&request->payload[5]));
    mixer.yaw = motorMixerFromWire(readU16(&request->payload[7]));
    return motorMixerSet(index, &mixer) ? 0 : -1;
}

static void writeBoxNames(uint8_t *reply)
{
    size_t offset = 0;

    for (uint8_t i = 0; i < rcModesActiveBoxCount(); i++) {
        boxId_e box;
        const char *name;
        size_t length;

        if (!rcModesActiveBoxAt(i, &box)) {
            continue;
        }
        name = rcModesBoxName(box);
        length = strlen(name);
        memcpy(&reply[offset], name, length);
        offset += length;
        reply[offset++] = ';';
    }
}

static void writeBoxIds(uint8_t *reply)
{
    for (uint8_t i = 0; i < rcModesActiveBoxCount(); i++) {
        boxId_e box;

        if (!rcModesActiveBoxAt(i, &box)) {
            continue;
        }
        reply[i] = rcModesBoxPermanentId(box);
    }
}

static void writeModeRanges(uint8_t *reply)
{
    size_t offset = 0;
    modeActivationCondition_t condition;

    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        if (!rcModesGetCondition(i, &condition)) {
            condition.modeId = BOXID_NONE;
            condition.auxChannelIndex = 0;
            condition.range.startStep = 0;
            condition.range.endStep = 0;
        }
        /*
         * iNav writes `box ? permanentId : 0` (fc_msp.c:738).  An empty slot
         * is therefore {0, 0, 0, 0}; BOXARM shares permanent id 0 and is told
         * apart from empty by IS_RANGE_USABLE (start < end).  A box that is
         * not in the active list is reported as empty, matching the set the
         * Configurator can see.
         */
        reply[offset++] =
            (unsigned)condition.modeId < RC_MODES_BOX_COUNT &&
                    rcModesBoxIsActive(condition.modeId)
                ? rcModesBoxPermanentId(condition.modeId)
                : 0;
        reply[offset++] = condition.auxChannelIndex;
        reply[offset++] = condition.range.startStep;
        reply[offset++] = condition.range.endStep;
    }
}

static bool applyModeRange(const mspPacket_t *request)
{
    modeActivationCondition_t condition;
    boxId_e box;
    uint8_t slot;

    if (request->dataSize != 5) {
        return false;
    }
    slot = request->payload[0];
    if (slot >= MAX_MODE_ACTIVATION_CONDITION_COUNT) {
        return false;
    }
    /*
     * Permanent id 0 with an unusable range is the wire form of an empty slot;
     * with a usable range it is BOXARM (iNav fc_msp.c:738).
     */
    if (request->payload[1] == 0 &&
        request->payload[3] >= request->payload[4]) {
        box = BOXID_NONE;
    } else if (!rcModesBoxFromPermanentId(request->payload[1], &box) ||
               !rcModesBoxIsActive(box)) {
        return false;
    }
    if (request->payload[2] >= RC_CHANNEL_COUNT - NON_AUX_CHANNEL_COUNT ||
        request->payload[3] > MAX_MODE_RANGE_STEP ||
        request->payload[4] > MAX_MODE_RANGE_STEP) {
        return false;
    }

    condition.modeId = box;
    condition.auxChannelIndex = request->payload[2];
    condition.range.startStep = request->payload[3];
    condition.range.endStep = request->payload[4];
    return rcModesSetCondition(slot, &condition);
}

static void writePidBank(uint8_t *reply)
{
    pidBank_t bank;
    size_t offset = 0;

    memset(&bank, 0, sizeof(bank));
    (void)mspFcSnapshotPidBank(&bank);
    for (int i = 0; i < PID_ITEM_COUNT; i++) {
        reply[offset++] = pidGainToWire(bank.pid[i].P);
        reply[offset++] = pidGainToWire(bank.pid[i].I);
        reply[offset++] = pidGainToWire(bank.pid[i].D);
        reply[offset++] = pidGainToWire(bank.pid[i].FF);
    }
}

/*
 * MSP2_SET_PID (0x2031): PID_ITEM_COUNT rows of { P, I, D, FF } as u8 in
 * pidIndex_e order (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1815-1827,
 * tools/reference/inav-7.1.0-rc1/src/main/msp/msp_protocol_v2_inav.h:74). The wire value becomes
 * Q16.16 through pidGainFromWire(), the O1 scale documented in
 * docs/fc/components/o1-pid.md section 3.1; no second scale is invented.
 *
 * A wrong payload length is rejected before anything is written, matching the
 * iNav handler's dataSize test. Only the active pidProfiles[] copy is written;
 * the legacy pid_<axis>_<term> parameters are frozen. MSP_EEPROM_WRITE stays
 * the only save command.
 */
static int handlePidWrite(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    pidBank_t bank;
    size_t offset = 0;

    (void)reply;
    (void)replySize;
    if ((int)request->dataSize != PID_ITEM_COUNT * MSP2_PID_TERM_COUNT) {
        return -1;
    }

    memset(&bank, 0, sizeof(bank));
    for (int i = 0; i < PID_ITEM_COUNT; i++) {
        bank.pid[i].P = pidGainFromWire(request->payload[offset++]);
        bank.pid[i].I = pidGainFromWire(request->payload[offset++]);
        bank.pid[i].D = pidGainFromWire(request->payload[offset++]);
        bank.pid[i].FF = pidGainFromWire(request->payload[offset++]);
    }

    return mspFcStorePidBank(&bank) ? 0 : -1;
}

/*
 * MSP_SERVO_CONFIGURATIONS, 16 entries x 14 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:494-505): min, max, middle, rate, two unused
 * bytes, the legacy forwardFromChannel byte (255) and a zero u32.  The source
 * is servoParams[], the same array the mixer scales through, so a read-back
 * always matches what the mixer uses.
 */
static void writeServoConfigurations(uint8_t *reply)
{
    for (uint8_t channel = 0; channel < MSP_FC_SERVO_COUNT; channel++) {
        uint8_t *entry = &reply[channel * MSP_FC_SERVO_CONFIG_SIZE];

        putU16(&entry[0], (uint16_t)servoParams[channel].min);
        putU16(&entry[2], (uint16_t)servoParams[channel].max);
        putU16(&entry[4], (uint16_t)servoParams[channel].middle);
        entry[6] = (uint8_t)servoParams[channel].rate;
        entry[7] = 0;
        entry[8] = 0;
        entry[9] = MSP_FC_SERVO_FORWARD_UNUSED;
        putU32(&entry[10], 0);
    }
}

static int handleModeRangeSet(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    (void)reply;
    (void)replySize;
    return applyModeRange(request) ? 0 : -1;
}

static int handleEepromWrite(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    (void)request;
    (void)reply;
    (void)replySize;
    if ((mspFcSnapshotArmingFlags() & MSP_FC_ARMING_FLAG_ARMED) != 0) {
        return -1;
    }
    if (failsafeOnRxSuspend != NULL) {
        failsafeOnRxSuspend();
    }
    if (!mspFcSaveConfig()) {
        if (failsafeOnRxResume != NULL) {
            failsafeOnRxResume();
        }
        return -1;
    }
    if (failsafeOnRxResume != NULL) {
        failsafeOnRxResume();
    }
    return 0;
}

static int handleSetName(const mspPacket_t *request, uint8_t *reply,
                         int replySize)
{
    int len;

    (void)reply;
    (void)replySize;
    if (request->dataSize > MSP_FC_MAX_NAME_LENGTH) {
        return -1;
    }
    /* iNav 8.0 fc_msp.c:3107-3115 stores the payload verbatim and NUL-pads the
     * rest of systemConfig()->craftName. */
    len = (int)request->dataSize;
    memcpy(systemConfig.craftName, request->payload, (size_t)len);
    memset(&systemConfig.craftName[len], 0,
           (size_t)(MAX_NAME_LENGTH + 1) - (size_t)len);
    return 0;
}

/*
 * iNav reads and ignores the one mixer byte (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:
 * 2786-2792, "sbufReadU8(src); // ignored").  Only the payload length matters,
 * because mixerMode is no longer configurable in either firmware.
 */
static int handleMixerSet(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == 1 ? 0 : -1;
}

/*
 * MSP_SET_SERVO_CONFIGURATION is 1 + 14 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:2101-2117): a slot index followed by the same
 * 14-byte entry the read emits.  The trailing bytes are legacy and ignored
 * there as well.  min/max/middle/rate are stored verbatim in servoParams[].
 */
static int handleServoConfigurationSet(const mspPacket_t *request, uint8_t *reply,
                                       int replySize)
{
    const uint8_t *payload = request->payload;
    uint8_t channel;
    int16_t min;
    int16_t max;
    int16_t middle;
    int8_t rate;
    int32_t travel;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 1 + MSP_FC_SERVO_CONFIG_SIZE) {
        return -1;
    }
    channel = payload[0];
    if (channel >= MSP_FC_SERVO_COUNT) {
        return -1;
    }
    min = (int16_t)readU16(&payload[1]);
    max = (int16_t)readU16(&payload[3]);
    middle = (int16_t)readU16(&payload[5]);
    rate = (int8_t)payload[7];
    if (middle < min || middle > max) {
        return -1;
    }
    travel = (int32_t)max - (int32_t)middle;
    if (travel <= 0 || travel > MSP_FC_SERVO_TRAVEL_MAX_US) {
        return -1;
    }
    servoParams[channel].min = min;
    servoParams[channel].max = max;
    servoParams[channel].middle = middle;
    servoParams[channel].rate = rate;
    return 0;
}

static int findParamIndex(const char *name)
{
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        if (def != NULL && strcmp(def->name, name) == 0) {
            return i;
        }
    }
    return -1;
}

static bool settingTypeIsMspUnavailable(const paramDef_t *def)
{
    return def != NULL && (def->type == PARAM_Q15 || def->type == PARAM_Q16);
}

/*
 * iNav exposes osd_horizon_offset and osd_crosshairs_style as osdConfig PG
 * fields surfaced by the settings table (fc/settings.yaml).  This firmware has
 * no OSD settings group, so the Configurator's OSD page drops them and its
 * preview loses the horizon/crosshairs origin.  Serve the two names with the
 * same index-addressed contract the rest of the settings use: INFO returns the
 * index, MSPV2_SETTING(0x1003) reads by that index, MSP2_COMMON_SET_SETTING
 * (0x1004) writes it.  The index space is firmware-local and unique, so the
 * persisted parameter row count (and its storage blob) is untouched.
 *
 * throttle_idle, throttle_scale and motorstop_on_low use the same virtual
 * contract because they live in the active battery/mixer profile PG blocks
 * rather than the C1 parameter table (iNav 8.0 fc/settings.yaml:1260-1273,
 * 1402-1408).  Their wire type is independent of paramType_t: float values
 * report VAR_FLOAT (5) and travel as four little-endian IEEE-754 bits.
 */
static int32_t s_osdHorizonOffset;

typedef uint32_t (*mspVirtualGetFn)(void);
typedef bool (*mspVirtualSetFn)(uint32_t value);

typedef struct {
    const char *name;
    uint16_t index;
    uint8_t type;
    uint8_t section;
    uint8_t mode;
    uint16_t pgId;
    int32_t min;
    int32_t max;
    const char *const *lookupNames;
    uint16_t lookupCount;
    uint8_t (*profileIndex)(void);
    uint8_t profileCount;
    mspVirtualGetFn get;
    mspVirtualSetFn set;
} mspVirtualSetting_t;

static uint8_t currentBatteryProfileIndex(void);
static uint8_t currentMixerProfileIndex(void);

static uint8_t currentMixerProfileIndex(void)
{
    uint8_t index = systemConfig.current_mixer_profile_index;

    return index < MAX_MIXER_PROFILE_COUNT ? index : 0u;
}

static uint32_t virtualOsdHorizonOffsetGet(void)
{
    return (uint32_t)s_osdHorizonOffset;
}

static bool virtualOsdHorizonOffsetSet(uint32_t value)
{
    s_osdHorizonOffset = (int32_t)(int16_t)value;
    return true;
}

static uint32_t virtualOsdCrosshairsStyleGet(void)
{
    osdConfig_t *cfg = osdConfigGet != NULL ? osdConfigGet() : NULL;

    return cfg != NULL ? (uint32_t)cfg->crosshairs_style : 0u;
}

static bool virtualOsdCrosshairsStyleSet(uint32_t value)
{
    osdConfig_t *cfg = osdConfigGet != NULL ? osdConfigGet() : NULL;

    if (cfg != NULL) {
        cfg->crosshairs_style = (uint8_t)value;
    }
    return true;
}

static uint32_t virtualThrottleIdleGet(void)
{
    uint32_t bits;

    memcpy(&bits,
           &batteryProfiles[currentBatteryProfileIndex()].motor.throttleIdle,
           sizeof(bits));
    return bits;
}

static bool virtualThrottleIdleSet(uint32_t bits)
{
    memcpy(&batteryProfiles[currentBatteryProfileIndex()].motor.throttleIdle,
           &bits, sizeof(bits));
    return true;
}

static uint32_t virtualThrottleScaleGet(void)
{
    uint32_t bits;

    memcpy(&bits,
           &batteryProfiles[currentBatteryProfileIndex()].motor.throttleScale,
           sizeof(bits));
    return bits;
}

static bool virtualThrottleScaleSet(uint32_t bits)
{
    memcpy(&batteryProfiles[currentBatteryProfileIndex()].motor.throttleScale,
           &bits, sizeof(bits));
    return true;
}

static uint32_t virtualMotorstopOnLowGet(void)
{
    return mixerProfiles[currentMixerProfileIndex()]
        .mixer_config.motorstopOnLow;
}

static bool virtualMotorstopOnLowSet(uint32_t value)
{
    const char *reason = NULL;

    if (!outputConfigRuntimeAllowed(true, outputConfigIsArmed(), &reason)) {
        return false;
    }
    mixerProfiles[currentMixerProfileIndex()].mixer_config.motorstopOnLow =
        (uint8_t)value;
    return true;
}

static const char *const s_motorstopLookupNames[] = { "OFF", "ON" };

#define MSP_VIRTUAL_SETTING_COUNT \
    (sizeof(s_virtualSettings) / sizeof(s_virtualSettings[0]))

static mspVirtualSetting_t s_virtualSettings[] = {
    { "osd_horizon_offset", 0xF000u, MSP_SETTING_TYPE_I16,
      MSP_SETTING_SECTION_MASTER, MSP_SETTING_MODE_DIRECT, 0u, -2, 2, NULL, 0,
      NULL, 0u, virtualOsdHorizonOffsetGet, virtualOsdHorizonOffsetSet },
    { "osd_crosshairs_style", 0xF001u, MSP_SETTING_TYPE_U8,
      MSP_SETTING_SECTION_MASTER, MSP_SETTING_MODE_DIRECT, 0u, 0, 7, NULL, 0,
      NULL, 0u, virtualOsdCrosshairsStyleGet, virtualOsdCrosshairsStyleSet },
    { "throttle_idle", 0xF002u, MSP_SETTING_TYPE_FLOAT,
      MSP_SETTING_SECTION_BATTERY_CONFIG, MSP_SETTING_MODE_DIRECT, 11u, 0, 30,
      NULL, 0, currentBatteryProfileIndex, MAX_BATTERY_PROFILE_COUNT,
      virtualThrottleIdleGet, virtualThrottleIdleSet },
    { "throttle_scale", 0xF003u, MSP_SETTING_TYPE_FLOAT,
      MSP_SETTING_SECTION_BATTERY_CONFIG, MSP_SETTING_MODE_DIRECT, 11u, 0, 1,
      NULL, 0, currentBatteryProfileIndex, MAX_BATTERY_PROFILE_COUNT,
      virtualThrottleScaleGet, virtualThrottleScaleSet },
    { "motorstop_on_low", 0xF004u, MSP_SETTING_TYPE_U8,
      MSP_SETTING_SECTION_MIXER_CONFIG, MSP_SETTING_MODE_LOOKUP, 20u, 0, 1,
      s_motorstopLookupNames, 2, currentMixerProfileIndex,
      MAX_MIXER_PROFILE_COUNT, virtualMotorstopOnLowGet,
      virtualMotorstopOnLowSet },
};

static int mspVirtualWireSize(uint8_t type)
{
    switch (type) {
    case MSP_SETTING_TYPE_U8:
        return 1;
    case MSP_SETTING_TYPE_U16:
    case MSP_SETTING_TYPE_I16:
        return 2;
    case MSP_SETTING_TYPE_U32:
    case MSP_SETTING_TYPE_FLOAT:
    default:
        return 4;
    }
}

static uint32_t virtualSettingValue(const mspVirtualSetting_t *def)
{
    return def->get != NULL ? def->get() : 0u;
}

static bool virtualSettingSet(mspVirtualSetting_t *def, uint32_t value)
{
    if (def->set != NULL) {
        return def->set(value);
    }
    return false;
}

/*
 * IEEE-754 binary32 bits for an exact non-negative integer.  The virtual float
 * settings have whole-number min/max in 0..30, so comparing a positive finite
 * bit pattern against the max bit pattern is an exact range check without
 * touching the FPU (iNav 8.0 fc_msp.c:3603-3645 reports these bounds as u32).
 */
static uint32_t nonNegativeIntToFloatBits(uint32_t value)
{
    uint32_t exponent = 0u;
    uint32_t mantissa;

    if (value == 0u) {
        return 0u;
    }
    while (exponent < 23u && (value >> (exponent + 1u)) != 0u) {
        exponent++;
    }
    mantissa = value << (23u - exponent);
    return ((exponent + 127u) << 23) | (mantissa & 0x7FFFFFu);
}

static bool virtualFloatInRange(uint32_t bits, int32_t min, int32_t max,
                                uint32_t *normalized)
{
    uint32_t maxBits;

    if (max < min || max < 0) {
        return false;
    }
    if (bits == 0x80000000u) { /* -0 normalizes to +0 */
        bits = 0u;
    }
    if (bits == 0u) {
        if (min > 0) {
            return false;
        }
        *normalized = 0u;
        return true;
    }
    if (((bits >> 23) & 0xFFu) == 0xFFu) {
        return false; /* NaN or infinity */
    }
    if ((bits & 0x80000000u) != 0u) {
        return false; /* negative non-zero */
    }
    if (min > 0 && bits < nonNegativeIntToFloatBits((uint32_t)min)) {
        return false;
    }
    maxBits = nonNegativeIntToFloatBits((uint32_t)max);
    if (bits > maxBits) {
        return false;
    }
    *normalized = bits;
    return true;
}

static mspVirtualSetting_t *virtualSettingRequest(const mspPacket_t *request,
                                                  size_t *headerLength)
{
    const uint8_t *payload = request->payload;
    size_t header;
    mspVirtualSetting_t *found = NULL;

    if (request->dataSize == 0) {
        return NULL;
    }
    if (payload[0] == 0) {
        uint16_t index;

        if (request->dataSize < 3) {
            return NULL;
        }
        header = 3;
        index = readU16(&payload[1]);
        for (size_t i = 0; i < MSP_VIRTUAL_SETTING_COUNT; ++i) {
            if (s_virtualSettings[i].index == index) {
                found = &s_virtualSettings[i];
                break;
            }
        }
    } else {
        header = 0;
        while (header < request->dataSize && payload[header] != '\0') {
            header++;
        }
        if (header >= request->dataSize) {
            return NULL;
        }
        header++;
        for (size_t i = 0; i < MSP_VIRTUAL_SETTING_COUNT; ++i) {
            if (strcmp(s_virtualSettings[i].name, (const char *)payload) == 0) {
                found = &s_virtualSettings[i];
                break;
            }
        }
    }
    if (found != NULL && headerLength != NULL) {
        *headerLength = header;
    }
    return found;
}

/*
 * MSP2_COMMON_SETTING request framing
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:3319-3330): either a NUL-terminated setting
 * name, or a zero byte followed by the absolute uint16 index. iNav resolves
 * names case-sensitively (settingFind), so exact strcmp is faithful.
 */
static bool settingRequest(const mspPacket_t *request, int *index,
                           size_t *headerLength)
{
    const uint8_t *payload = request->payload;
    size_t header = 0;
    const char *name = NULL;

    if (request->dataSize == 0) {
        return false;
    }
    if (payload[0] == 0) {
        uint16_t inavIndex;

        header = 3;
        if (request->dataSize < header) {
            return false;
        }
        inavIndex = readU16(&payload[1]);
        name = paramNameFromInavIndex(inavIndex);
    } else {
        while (header < request->dataSize && payload[header] != '\0') {
            header++;
        }
        if (header >= request->dataSize) {
            return false;
        }
        header++;
        name = (const char *)payload;
    }
    if (name == NULL) {
        return false;
    }
    *index = findParamIndex(name);
    if (*index < 0 || *index >= paramCount()) {
        return false;
    }
    if (headerLength != NULL) {
        *headerLength = header;
    }
    return true;
}

/* iNav setting types have no signed 32-bit variant: every 4-byte local value
 * is reported as VAR_UINT32 and read back as a raw 32-bit payload. */
static int paramWireSize(paramType_t type)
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

static uint8_t paramSettingType(paramType_t type)
{
    switch (type) {
    case PARAM_U8:
    case PARAM_BOOL:
        return MSP_SETTING_TYPE_U8;
    case PARAM_U16:
        return MSP_SETTING_TYPE_U16;
    case PARAM_I16:
        return MSP_SETTING_TYPE_I16;
    case PARAM_U32:
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    default:
        return MSP_SETTING_TYPE_U32;
    }
}

static void writeWireValue(uint8_t *dst, uint32_t value, int size)
{
    switch (size) {
    case 1:
        dst[0] = (uint8_t)value;
        break;
    case 2:
        putU16(dst, (uint16_t)value);
        break;
    default:
        putU32(dst, value);
        break;
    }
}

static int handleSettingRead(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    int index;
    const paramDef_t *def;
    int32_t value = 0;
    int size;
    mspVirtualSetting_t *virt = virtualSettingRequest(request, NULL);

    if (virt != NULL) {
        int virtSize = mspVirtualWireSize(virt->type);

        if (virtSize > replySize) {
            return -1;
        }
        writeWireValue(reply, virtualSettingValue(virt), virtSize);
        return virtSize;
    }

    if (!settingRequest(request, &index, NULL)) {
        return -1;
    }
    def = paramAt(index);
    if (def == NULL || settingTypeIsMspUnavailable(def)) {
        return -1;
    }
    size = paramWireSize(def->type);
    if (size > replySize || !paramGet(def->name, &value)) {
        return -1;
    }
    writeWireValue(reply, (uint32_t)value, size);
    return size;
}

/*
 * MSP2_COMMON_SETTING_INFO layout (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:3428-3500):
 * name, pgId(u16), type, section, mode, min(u32), max(u32), index(u16),
 * profile/count(u8,u8), then the raw value. MASTER_VALUE settings always send
 * two zero profile bytes, so the size is fixed per value type.
 *
 * A MODE_LOOKUP setting additionally sends every value name, each
 * NUL-terminated, between the profile bytes and the value
 * (fc_msp.c:3479-3484).  Its min is 0 and its max is valueCount-1 because iNav
 * derives both from the lookup table (settings.c:262-275).
 */
static int handleSettingInfo(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    int index;
    const paramDef_t *def;
    const char *reportName;
    const pgRegistryEntry_t *group;
    const paramEnum_t *enums;
    size_t nameLength;
    size_t offset;
    int32_t value = 0;
    int valueSize;
    int length;
    uint32_t minValue;
    uint32_t maxValue;
    uint8_t mode;
    mspVirtualSetting_t *virt = virtualSettingRequest(request, NULL);

    if (virt != NULL) {
        uint32_t virtValue = virtualSettingValue(virt);
        size_t virtNameLength = strlen(virt->name) + 1u;
        size_t lookupLength = 0u;

        valueSize = mspVirtualWireSize(virt->type);
        if (virt->mode == MSP_SETTING_MODE_LOOKUP) {
            for (uint16_t i = 0; i < virt->lookupCount; ++i) {
                const char *valueName =
                    virt->lookupNames != NULL ? virt->lookupNames[i] : NULL;

                lookupLength += (valueName != NULL)
                                    ? strlen(valueName) + 1u
                                    : 1u;
            }
        }
        length = (int)(virtNameLength + lookupLength) + 2 + 1 + 1 + 1 + 4 +
                 4 + 2 + 2 + valueSize;
        if (length > replySize) {
            return -1;
        }
        memcpy(reply, virt->name, virtNameLength);
        offset = virtNameLength;
        putU16(&reply[offset], virt->pgId);
        offset += 2u;
        reply[offset++] = virt->type;
        reply[offset++] = virt->section;
        reply[offset++] = virt->mode;
        putU32(&reply[offset], (uint32_t)virt->min);
        offset += 4u;
        putU32(&reply[offset], (uint32_t)virt->max);
        offset += 4u;
        putU16(&reply[offset], virt->index);
        offset += 2u;
        reply[offset++] = virt->profileIndex != NULL ? virt->profileIndex() : 0u;
        reply[offset++] = virt->profileCount;
        if (virt->mode == MSP_SETTING_MODE_LOOKUP) {
            for (uint16_t i = 0; i < virt->lookupCount; ++i) {
                const char *valueName =
                    virt->lookupNames != NULL ? virt->lookupNames[i] : NULL;
                size_t valueNameLength;

                if (valueName == NULL) {
                    valueName = "";
                }
                valueNameLength = strlen(valueName) + 1u;
                memcpy(&reply[offset], valueName, valueNameLength);
                offset += valueNameLength;
            }
        }
        writeWireValue(&reply[offset], virtValue, valueSize);
        offset += (size_t)valueSize;
        return (int)offset;
    }

    if (!settingRequest(request, &index, NULL)) {
        /* iNav's mspSettingInfoCommand returns error for an unknown setting. */
        return -1;
    }
    def = paramAt(index);
    if (def == NULL || settingTypeIsMspUnavailable(def)) {
        return -1;
    }
    reportName = def->name;
    group = pgRegistryFindByParam(def->name);
    if (group == NULL || reportName == NULL) {
        return -1;
    }
    enums = def->enumTable;
    if (enums != NULL && enums->count == 0) {
        enums = NULL;
    }
    nameLength = strlen(reportName) + 1;
    valueSize = paramWireSize(def->type);
    length = (int)nameLength + 2 + 1 + 1 + 1 + 4 + 4 + 2 + 2 + valueSize;
    if (enums != NULL) {
        for (uint16_t i = 0; i < enums->count; ++i) {
            const char *valueName = paramEnumValueName(enums, (int32_t)i);

            length += (valueName != NULL) ? (int)strlen(valueName) + 1 : 1;
        }
        minValue = 0;
        maxValue = (uint32_t)(enums->count - 1);
        mode = MSP_SETTING_MODE_LOOKUP;
    } else {
        minValue = (uint32_t)def->min;
        maxValue = (uint32_t)def->max;
        mode = MSP_SETTING_MODE_DIRECT;
    }
    if (length > replySize) {
        return -1;
    }

    memcpy(reply, reportName, nameLength);
    offset = nameLength;
    putU16(&reply[offset], group->id);
    offset += 2;
    reply[offset++] = paramSettingType(def->type);
    reply[offset++] = MSP_SETTING_SECTION_MASTER;
    reply[offset++] = mode;
    putU32(&reply[offset], minValue);
    offset += 4;
    putU32(&reply[offset], maxValue);
    offset += 4;
    {
        int reported = paramInavIndexForName(reportName);

        if (reported < 0) {
            /* No iNav index: report a sentinel the reader will not resolve. */
            reported = 0xFFFF;
        }
        putU16(&reply[offset], (uint16_t)reported);
    }
    offset += 2;
    reply[offset++] = 0;
    reply[offset++] = 0;
    if (enums != NULL) {
        for (uint16_t i = 0; i < enums->count; ++i) {
            const char *valueName = paramEnumValueName(enums, (int32_t)i);

            if (valueName == NULL) {
                valueName = "";
            }
            memcpy(&reply[offset], valueName, strlen(valueName) + 1);
            offset += strlen(valueName) + 1;
        }
    }
    (void)paramGet(def->name, &value);
    writeWireValue(&reply[offset], (uint32_t)value, valueSize);
    offset += (size_t)valueSize;
    return (int)offset;
}

/*
 * iNav routes writes through MSP2_COMMON_SET_SETTING and rejects an
 * out-of-range value with MSP_RESULT_ERROR without touching storage
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:3332-3425). paramSet() clamps instead, so the
 * bound check happens here first.
 */
static int handleSettingWrite(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    int index;
    const paramDef_t *def;
    size_t header = 0;
    int valueSize;
    int32_t value;
    int32_t applied;
    const char *reason = NULL;

    (void)reply;
    (void)replySize;
    {
        size_t virtHeader = 0;
        mspVirtualSetting_t *virt =
            virtualSettingRequest(request, &virtHeader);

        if (virt != NULL) {
            int virtSize = mspVirtualWireSize(virt->type);
            uint32_t rawValue;
            int64_t rangeValue;

            if ((int)request->dataSize != (int)virtHeader + virtSize) {
                return -1;
            }
            switch (virt->type) {
            case MSP_SETTING_TYPE_U8:
                rawValue = (uint32_t)request->payload[virtHeader];
                rangeValue = (int64_t)rawValue;
                break;
            case MSP_SETTING_TYPE_U16:
                rawValue = (uint32_t)readU16(&request->payload[virtHeader]);
                rangeValue = (int64_t)rawValue;
                break;
            case MSP_SETTING_TYPE_I16: {
                int16_t signedValue =
                    (int16_t)readU16(&request->payload[virtHeader]);

                rawValue = (uint32_t)(int32_t)signedValue;
                rangeValue = (int64_t)signedValue;
                break;
            }
            case MSP_SETTING_TYPE_U32:
                rawValue = readU32(&request->payload[virtHeader]);
                rangeValue = (int64_t)rawValue;
                break;
            case MSP_SETTING_TYPE_FLOAT:
                rawValue = readU32(&request->payload[virtHeader]);
                rangeValue = 0;
                break;
            default:
                return -1;
            }
            if (virt->type == MSP_SETTING_TYPE_FLOAT) {
                uint32_t normalized;

                if (!virtualFloatInRange(rawValue, virt->min, virt->max,
                                         &normalized)) {
                    return -1;
                }
                rawValue = normalized;
            } else if (rangeValue < virt->min || rangeValue > virt->max) {
                return -1;
            }
            if (virt->mode == MSP_SETTING_MODE_LOOKUP &&
                (virt->lookupCount == 0 || rawValue >= virt->lookupCount)) {
                return -1;
            }
            if (!virtualSettingSet(virt, rawValue)) {
                return -1;
            }
            return 0;
        }
    }
    if (!settingRequest(request, &index, &header)) {
        return -1;
    }
    def = paramAt(index);
    if (def == NULL || settingTypeIsMspUnavailable(def)) {
        return -1;
    }
    if (strncmp(def->name, "serial_port_", 12) == 0 ||
        strcmp(def->name, "ledstrip_length") == 0) {
        return -1;
    }
    valueSize = paramWireSize(def->type);
    if ((int)request->dataSize != (int)header + valueSize) {
        return -1;
    }
    switch (valueSize) {
    case 1:
        value = (int32_t)request->payload[header];
        break;
    case 2:
        value = (def->type == PARAM_I16)
                    ? (int32_t)(int16_t)readU16(&request->payload[header])
                    : (int32_t)readU16(&request->payload[header]);
        break;
    default:
        value = (int32_t)readU32(&request->payload[header]);
        break;
    }
    if (value < def->min || value > def->max) {
        return -1;
    }
    /*
     * iNav checks a lookup write against settingGetMax(), which is
     * valueCount-1 (fc_msp.c:3354-3372, settings.c:270-275), not against the
     * stored byte range.  The stored range stays 0..255 so an unknown persisted
     * value can still be diagnosed by portConfigResolve().
     */
    if (def->enumTable != NULL &&
        (value < 0 || value >= (int32_t)def->enumTable->count)) {
        return -1;
    }
    if (!paramSetChecked(def->name, value, &applied, &reason)) {
        return -1;
    }
    syncProjectedParams(def->name);
    return 0;
}

/*
 * MSP2_COMMON_PG_LIST reports (pgId, firstSettingIndex, lastSettingIndex)
 * triples (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:3502-3524). A request may carry one
 * uint16 id to select a single group; without a payload every registered
 * group that owns parameters is reported.
 */
static int handlePgList(const mspPacket_t *request, uint8_t *reply, int replySize)
{
    uint16_t first = 0;
    uint16_t last = 0;
    bool filtered = request->dataSize >= 2;
    int total = 0;
    size_t offset = 0;

    if (filtered) {
        first = readU16(request->payload);
        last = first;
    }
    for (int i = 0; i < pgRegistryCount(); i++) {
        const pgRegistryEntry_t *entry = pgRegistryAt(i);

        if (entry == NULL) {
            continue;
        }
        if (filtered && (entry->id < first || entry->id > last)) {
            continue;
        }
        if (pgRegistryParamRange(entry, NULL, NULL)) {
            total += 6;
        }
    }
    if (total > replySize) {
        return -1;
    }
    for (int i = 0; i < pgRegistryCount(); i++) {
        const pgRegistryEntry_t *entry = pgRegistryAt(i);
        uint16_t start = 0;
        uint16_t end = 0;

        if (entry == NULL) {
            continue;
        }
        if (filtered && (entry->id < first || entry->id > last)) {
            continue;
        }
        if (!pgRegistryParamRange(entry, &start, &end)) {
            continue;
        }
        putU16(&reply[offset], entry->id);
        putU16(&reply[offset + 2], start);
        putU16(&reply[offset + 4], end);
        offset += 6;
    }
    return total;
}

/*
 * MSP2_COMMON_SERIAL_CONFIG (0x1009) / MSP2_COMMON_SET_SERIAL_CONFIG (0x100A).
 *
 * tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1055-1066 writes one 9-byte record per port:
 * identifier u8, functionMask u32, then msp/gps/telemetry/peripheral baud
 * indices.  The write side is fc_msp.c:2857-2884.  This firmware owns the same
 * serialConfig_t table (main/config/port_config.h); rows are reported with the
 * iNav identifiers (VCP 20, USART1 0, USART2 1, USART3 2), not row indices.
 */
#define MSP_FC_SERIAL_PORT_ENTRY_SIZE 9
#define MSP_FC_SERIAL_CONFIG_SIZE \
    (SERIAL_CONFIG_ROW_COUNT * MSP_FC_SERIAL_PORT_ENTRY_SIZE)

static int handleSerialConfigRead(const mspPacket_t *request, uint8_t *reply,
                                  int replySize)
{
    serialConfig_t current;

    (void)request;
    if (replySize < MSP_FC_SERIAL_CONFIG_SIZE ||
        !portConfigGetSerialConfig(&current)) {
        return -1;
    }
    for (uint8_t row = 0; row < SERIAL_CONFIG_ROW_COUNT; ++row) {
        uint8_t *entry = &reply[row * MSP_FC_SERIAL_PORT_ENTRY_SIZE];
        const serialPortConfig_t *config = &current.portConfigs[row];

        entry[0] = serialRowIdentifier(row);
        putU32(&entry[1], config->functionMask);
        memcpy(&entry[5], config->baudIndex, SERIAL_BAUD_SLOT_COUNT);
    }
    return MSP_FC_SERIAL_CONFIG_SIZE;
}

static int handleSerialConfigWrite(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    serialConfig_t candidate;
    char err[96];
    size_t entries;

    (void)reply;
    (void)replySize;

    if ((request->dataSize % MSP_FC_SERIAL_PORT_ENTRY_SIZE) != 0) {
        return -1;
    }
    entries = request->dataSize / MSP_FC_SERIAL_PORT_ENTRY_SIZE;
    if (!portConfigGetSerialConfig(&candidate)) {
        return -1;
    }

    for (size_t e = 0; e < entries; ++e) {
        const uint8_t *entry =
            &request->payload[e * MSP_FC_SERIAL_PORT_ENTRY_SIZE];
        uint8_t identifier = entry[0];
        int row = serialRowFromIdentifier(identifier);

        if (row < 0) {
            return -1;
        }
        for (uint8_t b = 0; b < SERIAL_BAUD_SLOT_COUNT; ++b) {
            uint8_t baud = entry[5 + b];

            /*
             * Configurator 8.0.1's MSP baud select has no AUTO option and
             * serializes an unset value as -1/0xFF, so 0xFF means AUTO/default
             * here, not an arbitrary baud.  Any other out-of-range index is
             * still rejected.
             */
            if (baud == 0xFFu) {
                baud = SERIAL_BAUD_AUTO;
            }
            if (baud >= serialBaudCount()) {
                return -1;
            }
            candidate.portConfigs[row].baudIndex[b] = baud;
        }
        candidate.portConfigs[row].functionMask = readU32(&entry[1]);
    }

    if (!portConfigApplySerialConfig(&candidate, err, sizeof(err))) {
        return -1;
    }
    return 0;
}

static int handleSelectSetting(const mspPacket_t *request, uint8_t *reply,
                               int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize > 1) {
        return -1;
    }
    /* Single-profile firmware: accept every iNav control-profile index and map
     * it to the one live profile, so a Configurator that remembers profile 2
     * does not get an error and stall its connect sequence. */
    if (request->dataSize == 1 && request->payload[0] > 2) {
        return -1;
    }
    return 0;
}

/*
 * Configurator page commands.
 *
 * Every payload is copied from the iNav 7.1.0-RC1 handler named at the writer, and
 * every value names the firmware state behind it. A field with no source in
 * this firmware reports the protocol's neutral value plus a comment naming the
 * missing source; no value is guessed.
 */

static int32_t paramValue(const char *name, int32_t fallback)
{
    int32_t value = fallback;

    (void)paramGet(name, &value);
    return value;
}

/*
 * iNav getAirspeedEstimate() is Bernoulli-derived cm/s
 * (tools/reference/inav-7.1.0-rc1/src/main/sensors/pitotmeter.c:269) built from the calibrated
 * differential pressure.  The sensor store is integer mPa, so this uses the
 * same fixed-point helper as main/bridge/msp_to_crsf.c:53-65.
 */
static int32_t airspeedCms(void)
{
    int64_t dpMpa;

    if (!mspSensorIsValid() || !mspSensorIsCalibrated()) {
        return 0;
    }
    dpMpa = (int64_t)mspSensorGetDiffPressureMpa() -
            (int64_t)mspSensorGetPressureZeroMpa();
    if (dpMpa < 0) {
        dpMpa = -dpMpa;
    }
    if (dpMpa <= 0) {
        return 0;
    }
    if (dpMpa > INT32_MAX) {
        dpMpa = INT32_MAX;
    }
    return mspSensorAirspeedCmsFromDpMpa((int32_t)dpMpa);
}

/*
 * MSP2_INAV_ANALOG (0x2002), 24 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:659-670): flags(u8), vbat(u16, 0.01 V),
 * amperage(u16, 0.01 A), power(u32, 0.01 W), mAh drawn(u32), mWh drawn(u32),
 * remaining capacity(u32), percentage(u8), RSSI(u16).
 *
 * iNav keeps vbat in 0.01 V and derives power as amperage * vbat / 100
 * (battery.c:633); mspFcSnapshotAnalog carries 0.1 V and 0.01 A, so only the
 * voltage needs rescaling.  The flag byte follows iNav fc_msp.c:678: bit 0
 * full, bit 1 capacity thresholds, bits 2-3 state, bits 4-7 cell count.
 * mWh drawn needs the power meter and the percentage needs
 * calculateBatteryPercentage(), neither of which is ported; both stay zero.
 */
static void writeInavAnalog(uint8_t *reply)
{
    mspFcAnalog_t analog;
    int32_t vbatCentiVolt;
    int32_t power;
    uint8_t flags = 0;

    memset(&analog, 0, sizeof(analog));
    (void)mspFcSnapshotAnalog(&analog);

    if (batteryWasFullWhenPluggedIn != NULL &&
        batteryWasFullWhenPluggedIn()) {
        flags |= 1u << 0;
    }
    if (batteryUsesCapacityThresholds != NULL &&
        batteryUsesCapacityThresholds()) {
        flags |= 1u << 1;
    }
    if (getBatteryState != NULL) {
        flags |= (uint8_t)((uint32_t)getBatteryState() & 0x3u) << 2;
    }
    if (getBatteryCellCount != NULL) {
        flags |= (uint8_t)(getBatteryCellCount() & 0x0Fu) << 4;
    }

    vbatCentiVolt = (int32_t)analog.vbatDeciVolt * 10;
    if (vbatCentiVolt > (int32_t)UINT16_MAX) {
        vbatCentiVolt = (int32_t)UINT16_MAX;
    }
    /* Exact constant-reciprocal division preserves C truncation. */
    power = fcDivS32By100((int32_t)analog.ampsCentiAmp * vbatCentiVolt);

    reply[0] = flags;
    putU16(&reply[1], (uint16_t)vbatCentiVolt);
    putU16(&reply[3], analog.ampsCentiAmp);
    putU32(&reply[5], (uint32_t)power);
    putU32(&reply[9], analog.mahDrawn);
    /* mWhDrawn needs the power meter, which this firmware does not have. */
    putU32(&reply[13], 0);
    putU32(&reply[17], getBatteryRemainingCapacity != NULL
                           ? getBatteryRemainingCapacity()
                           : 0u);
    /* calculateBatteryPercentage() has no ported counterpart. */
    reply[21] = 0;
    putU16(&reply[22], analog.rssi);
}

/* MSP2_INAV_AIR_SPEED (0x2009), 4 bytes u32 cm/s
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1485-1489). */
static void writeAirSpeed(uint8_t *reply)
{
    putU32(reply, (uint32_t)airspeedCms());
}

/* Local port-enum provider projected onto iNav's serialrx enum, so the
 * Configurator's Receiver page names the right protocol. */
static uint8_t inavSerialRxProvider(void)
{
    int32_t provider = 0;

    if (!paramGet("serialrx_provider", &provider)) {
        return 0;
    }
    switch (provider) {
    case PORT_PROVIDER_CRSF:
        return MSP_FC_SERIALRX_CRSF;
    case PORT_PROVIDER_IBUS:
        return MSP_FC_SERIALRX_IBUS;
    case PORT_PROVIDER_SBUS:
        return MSP_FC_SERIALRX_SBUS;
    case PORT_PROVIDER_JETIEXBUS:
        return MSP_FC_SERIALRX_JETIEXBUS;
    default:
        return 0;
    }
}

/*
 * MSP_RX_CONFIG (44), 24 bytes.  iNav fills the frame from four separate
 * fields (fc/fc_msp.c:1009-1028):
 *   [1..2] maxcheck      -> max_check
 *   [5..6] mincheck      -> min_check
 *   [8..9] rx_min_usec   -> rx_min_usec
 *   [10..11] rx_max_usec -> rx_max_usec
 * spektrum_sat_bind, the Betaflight compatibility bytes and the camera angle
 * stay zero.
 */
static void writeRxConfig(uint8_t *reply)
{
    uint16_t mincheck =
        (uint16_t)paramValue("min_check", MSP_FC_MIN_CHECK_DEFAULT);
    uint16_t maxcheck =
        (uint16_t)paramValue("max_check", MSP_FC_MAX_CHECK_DEFAULT);
    uint16_t rxMin =
        (uint16_t)paramValue("rx_min_usec", MSP_FC_RX_MIN_USEC_DEFAULT);
    uint16_t rxMax =
        (uint16_t)paramValue("rx_max_usec", MSP_FC_RX_MAX_USEC_DEFAULT);

    if (rxConfigMincheck != NULL) {
        mincheck = rxConfigMincheck();
    }
    if (rxConfigMaxcheck != NULL) {
        maxcheck = rxConfigMaxcheck();
    }
    if (rxConfigMinUs != NULL) {
        rxMin = rxConfigMinUs();
    }
    if (rxConfigMaxUs != NULL) {
        rxMax = rxConfigMaxUs();
    }
    reply[0] = inavSerialRxProvider();
    putU16(&reply[1], maxcheck);
    putU16(&reply[3], RC_CHANNEL_CENTER_US);
    putU16(&reply[5], mincheck);
    reply[7] = 0;
    putU16(&reply[8], rxMin);
    putU16(&reply[10], rxMax);
    reply[12] = 0;
    reply[13] = 0;
    putU16(&reply[14], 0);
    reply[16] = 0;
    putU32(&reply[17], 0);
    reply[21] = 0;
    reply[22] = 0;
    reply[23] = (uint8_t)paramValue("receiver_type", PORT_CFG_DEFAULT_RX_TYPE);
}

/*
 * The battery fields shared by MSP2_INAV_MISC and MSP2_INAV_BATTERY_CONFIG:
 * voltage scale/source, cell count, the four cell thresholds and the capacity
 * profile (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:834-856,869-893).  The MISC frame
 * places them at offsets 16 and 28, the battery frame at 0 and 16.
 *
 * The voltage source and the capacity triple live in the PG blocks; the scale,
 * cell count, cell thresholds and ADC channel selection stay in the C1
 * parameter table.  The measurement path reads the selected ADC channels when
 * the C6 target has them; an unconfigured or unavailable source reports zero.
 */
static uint8_t currentBatteryProfileIndex(void)
{
    uint8_t index = systemConfig.current_battery_profile_index;

    return index < MAX_BATTERY_PROFILE_COUNT ? index : 0;
}

static void putBatteryVoltage(uint8_t *reply, size_t offset)
{
    putU16(&reply[offset], (uint16_t)paramValue("vbat_scale", 0));
    reply[offset + 2] = (uint8_t)paramValue("bat_voltage_src", 0);
    reply[offset + 3] = (uint8_t)paramValue("bat_cells", 0);
    putU16(&reply[offset + 4],
           (uint16_t)paramValue("vbat_cell_detect_voltage", 425));
    putU16(&reply[offset + 6],
           (uint16_t)paramValue("vbat_min_cell_voltage", 330));
    putU16(&reply[offset + 8],
           (uint16_t)paramValue("vbat_max_cell_voltage", 420));
    putU16(&reply[offset + 10],
           (uint16_t)paramValue("vbat_warning_cell_voltage", 350));
}

static void putBatteryCapacity(uint8_t *reply, size_t offset)
{
    const batteryProfile_t *profile =
        &batteryProfiles[currentBatteryProfileIndex()];

    putU32(&reply[offset], profile->capacity.value);
    putU32(&reply[offset + 4], profile->capacity.warning);
    putU32(&reply[offset + 8], profile->capacity.critical);
    reply[offset + 12] = profile->capacity.unit;
}

static bool setBatteryVoltage(const uint8_t *payload, size_t offset)
{
    if (!setParameterValue("vbat_scale", readU16(&payload[offset])) ||
        !setParameterValue("bat_cells", payload[offset + 3]) ||
        !setParameterValue("vbat_cell_detect_voltage",
                           readU16(&payload[offset + 4])) ||
        !setParameterValue("vbat_min_cell_voltage",
                           readU16(&payload[offset + 6])) ||
        !setParameterValue("vbat_max_cell_voltage",
                           readU16(&payload[offset + 8])) ||
        !setParameterValue("vbat_warning_cell_voltage",
                           readU16(&payload[offset + 10]))) {
        return false;
    }
    if (!setParameterValue("bat_voltage_src", payload[offset + 2])) {
        return false;
    }
    return true;
}

static bool setBatteryCapacity(const uint8_t *payload, size_t offset)
{
    batteryProfile_t *profile =
        &batteryProfiles[currentBatteryProfileIndex()];

    profile->capacity.value = readU32(&payload[offset]);
    profile->capacity.warning = readU32(&payload[offset + 4]);
    profile->capacity.critical = readU32(&payload[offset + 8]);
    profile->capacity.unit = payload[offset + 12];
    return true;
}

static bool batteryFieldsValid(uint8_t voltageSource, uint8_t unit)
{
    if (voltageSource != MSP_FC_BAT_VOLTAGE_RAW &&
        voltageSource != MSP_FC_BAT_VOLTAGE_SAG_COMP) {
        return false;
    }
    return unit == MSP_FC_BAT_CAPACITY_MAH ||
           unit == MSP_FC_BAT_CAPACITY_MWH;
}

/*
 * MSP2_INAV_MISC (0x2003), 41 bytes (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:808-856).
 * midrc is the fixed RC centre. maxthrottle/mincommand project the PWM output
 * range parameters (the throttle endpoints of this fixed-wing mixer).
 * failsafe_throttle comes from the active battery profile. rssi_channel is zero
 * because RSSI comes from the CRSF link quality, not an auxiliary channel.
 * The battery range at offsets 16..40 comes from the battery parameters and
 * the magnetometer declination has no source.
 */
static uint16_t currentBatteryProfileFailsafeThrottle(void)
{
    uint16_t value =
        batteryProfiles[currentBatteryProfileIndex()].failsafe_throttle;

    /* A zero profile value is not a valid PWM pulse; the profile default is
     * 1000 (iNav PWM_RANGE_MIN..MAX). */
    return value != 0u ? value : 1000u;
}

static bool setFailsafeThrottle(uint16_t value)
{
    batteryProfiles[currentBatteryProfileIndex()].failsafe_throttle = value;
    /* Keep the frozen legacy mirror coherent for older CLI/MSP readers. */
    return setParameterValue("failsafe_throttle", value);
}

static void writeInavMisc(uint8_t *reply)
{
    putU16(&reply[0], RC_CHANNEL_CENTER_US);
    putU16(&reply[2], 0);
    putU16(&reply[4], (uint16_t)paramValue("pwm_max_us",
                                           MSP_FC_PULSE_RANGE_MAX_US));
    putU16(&reply[6], (uint16_t)paramValue("pwm_min_us",
                                           MSP_FC_PULSE_RANGE_MIN_US));
    putU16(&reply[8], currentBatteryProfileFailsafeThrottle());
    reply[10] = (uint8_t)paramValue("gps_provider", 0);
    reply[11] = 0;
    reply[12] = (uint8_t)paramValue("gps_sbas_mode", 6);
    reply[13] = 0;
    putU16(&reply[14], 0);
    putBatteryVoltage(reply, 16);
    putBatteryCapacity(reply, 28);
}

/*
 * MSP2_INAV_MISC2 (0x203A), 10 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:858-866): on time(u32 s), flight time(u32 s),
 * throttle percentage(u8), auto-throttle flag(u8).
 * On time comes from the monotonic platform clock. There is no flight timer,
 * so flight time stays zero. The percentage is the throttle stick position
 * from the RC snapshot (canonical AERT throttle index 3); no motor telemetry
 * exists. Navigation
 * never owns the throttle here, so the auto flag is zero.
 */
static void writeInavMisc2(uint8_t *reply)
{
    uint16_t us[MSP_FC_RC_CHANNELS];
    uint8_t count;
    int32_t percent = 0;

    memset(us, 0, sizeof(us));
    count = mspFcSnapshotRc(us, NULL);
    if (count > RC_CHANNEL_THROTTLE && us[RC_CHANNEL_THROTTLE] != 0) {
        percent = ((int32_t)us[RC_CHANNEL_THROTTLE] - RC_CHANNEL_MIN_US) * 100 /
                  (RC_CHANNEL_MAX_US - RC_CHANNEL_MIN_US);
        if (percent < 0) {
            percent = 0;
        } else if (percent > 100) {
            percent = 100;
        }
    }

    putU32(&reply[0], platformMillis() / 1000u);
    putU32(&reply[4], 0);
    reply[8] = (uint8_t)percent;
    reply[9] = 0;
}

/*
 * MSP2_INAV_BATTERY_CONFIG (0x2005), 29 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:869-893).
 * Reads the active battery profile and the parameter table.  The voltage source
 * stays RAW/SAG_COMP; the voltage/current sensor type is not a wire field in
 * this message.
 */
static void writeInavBatteryConfig(uint8_t *reply)
{
    putBatteryVoltage(reply, 0);
    putU16(&reply[12], (uint16_t)paramValue("current_meter_offset", 0));
    putU16(&reply[14], (uint16_t)paramValue("current_meter_scale", 0));
    putBatteryCapacity(reply, 16);
}

/*
 * MSP_ARMING_CONFIG (61), 2 bytes (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:672-675).
 * The first byte is the legacy auto-disarm delay that iNav always sends as 0.
 * disarm_kill_switch has no parameter here, so the disabled value is reported.
 */
static void writeArmingConfig(uint8_t *reply)
{
    reply[0] = 0;
    reply[1] = 0;
}

/*
 * MSP_BOARD_ALIGNMENT (38), 6 bytes (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:978-982).
 * Returns align_board_roll/pitch/yaw as iNav's signed deci-degrees.  That
 * standard iNav board rotation is the only rotation layer; sensor_bus applies
 * no IMU axis permutation or sign map.
 */
static void writeBoardAlignment(uint8_t *reply)
{
    static const char *const names[3] = {
        "align_board_roll", "align_board_pitch", "align_board_yaw",
    };

    for (int axis = 0; axis < 3; ++axis) {
        int32_t value = 0;

        if (!paramGet(names[axis], &value)) {
            value = 0;
        }
        putU16(&reply[axis * 2], (uint16_t)(int16_t)value);
    }
}

/*
 * MSP_SENSOR_ALIGNMENT (126), 4 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1206-1219): gyro, acc, mag and opflow
 * alignment.  Only the magnetometer byte has a local source: align_mag, the
 * 90-degree step map applied in sensor_bus.c.  This tree has no gyro, accel
 * or opflow alignment surface, so those three bytes stay zero; that is a
 * documented capability gap in docs/archive/fc/requirements-msp.md, not a constant
 * standing in for a measured value.
 */
static void writeSensorAlignment(uint8_t *reply)
{
    int32_t alignMag = 0;

    memset(reply, 0, MSP_FC_SENSOR_ALIGNMENT_SIZE);
    if (paramGet("align_mag", &alignMag)) {
        reply[2] = (uint8_t)alignMag;
    }
}

static uint16_t mspFcU16Param(const char *name, uint16_t fallback)
{
    int32_t value = 0;

    if (!paramGet(name, &value) || value < 0 ||
        value > (int32_t)UINT16_MAX) {
        return fallback;
    }
    return (uint16_t)value;
}

/*
 * MSP_ADVANCED_CONFIG (90), 9 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1221-1229): gyroSyncDenominator(1),
 * pidProcessDenom(1), useUnsyncedPwm(1), motorPwmProtocol(1),
 * motorPwmRate(u16), servoPwmRate(u16), trailing(1).  The first three and the
 * last byte are iNav hard-coded constants.  The protocol and both rates are
 * the live motor_pwm_protocol / motor_pwm_rate / servo_pwm_rate parameters;
 * pwm_output.c applies the same values through pwmOutputResolveProtocol()
 * and pwmOutputResolveFrequency().
 */
static void writeAdvancedConfig(uint8_t *reply)
{
    int32_t protocol = 0;

    (void)paramGet("motor_pwm_protocol", &protocol);
    reply[0] = 1;
    reply[1] = 1;
    reply[2] = 1;
    reply[3] = (uint8_t)protocol;
    putU16(&reply[4], mspFcU16Param("motor_pwm_rate", 16000));
    putU16(&reply[6],
           mspFcU16Param("servo_pwm_rate", MSP_FC_SERVO_PWM_RATE_DEFAULT));
    reply[8] = 0;
}

static int handleAdvancedConfigSet(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    const uint8_t protocol = request->payload[3];
    const uint16_t motorRate = readU16(&request->payload[4]);
    const uint16_t servoRate = readU16(&request->payload[6]);
    const char *reason = NULL;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_ADVANCED_CONFIG_SIZE) {
        return -1;
    }
    /* Atomic preflight: any armed mapping-affecting field rejects the whole
     * packet before the first parameter write. */
    if (!outputParamRuntimeGuard("motor_pwm_protocol", protocol, &reason) ||
        !outputParamRuntimeGuard("motor_pwm_rate", motorRate, &reason) ||
        !outputParamRuntimeGuard("servo_pwm_rate", servoRate, &reason)) {
        return -1;
    }
    if (!setParameterValue("motor_pwm_protocol", protocol) ||
        !setParameterValue("motor_pwm_rate", motorRate) ||
        !setParameterValue("servo_pwm_rate", servoRate)) {
        return -1;
    }
    return 0;
}

static void writeAccTrim(uint8_t *reply)
{
    const mspLegacyConfig_t *c = mspLegacyConfigConst();

    putU16(&reply[0], (uint16_t)c->accTrimPitch);
    putU16(&reply[2], (uint16_t)c->accTrimRoll);
}

static int handleAccTrimSet(const mspPacket_t *request, uint8_t *reply,
                            int replySize)
{
    mspLegacyConfig_t *c = mspLegacyConfig();

    (void)reply;
    (void)replySize;
    if (request->dataSize != 4) {
        return -1;
    }
    c->accTrimPitch = (int16_t)readU16(&request->payload[0]);
    c->accTrimRoll = (int16_t)readU16(&request->payload[2]);
    return 0;
}

/*
 * MSP_SET_VTX_CONFIG (89): iNav only applies the fields when a VTX device is
 * present.  This board has none (MSP_VTX_CONFIG reports DEV_UNKNOWN), so a
 * syntactically valid request is an ACK and nothing is stored.
 */
static int handleVtxConfigSet(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize >= 2 ? 0 : -1;
}

/*
 * MSP_VTX_CONFIG (88), one byte
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1438-1467, !USE_VTX_CONTROL branch).
 * The Configurator reads device_type and stops at VTX.DEV_UNKNOWN
 * (js/msp/MSPHelper.js; js/vtx.js), which is 0xFF
 * (tools/reference/inav-7.1.0-rc1/src/main/drivers/vtx_common.h:63). This board has no VTX, so the
 * reply is exactly that one byte: extra fields would desynchronise the client.
 */
static void writeVtxConfig(uint8_t *reply)
{
    reply[0] = 0xFF;
}

/*
 * MSP_CURRENT_METER_CONFIG (40), 7 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:998-1003): scale(i16), offset(i16),
 * type(u8), capacity(i16).  The meter fields come from the parameter table,
 * which is the only writable owner; the capacity is the active profile's
 * 32-bit value narrowed to the 16-bit legacy slot by putI16's clamp.
 */
static void writeCurrentMeterConfig(uint8_t *reply)
{
    putI16(&reply[0], paramValue("current_meter_scale", 0));
    putI16(&reply[2], paramValue("current_meter_offset", 0));
    reply[4] = (uint8_t)paramValue("current_meter_type", 0);
    putI16(&reply[5],
           (int32_t)batteryProfiles[currentBatteryProfileIndex()]
               .capacity.value);
}

/*
 * MSP_SENSOR_CONFIG (96), 6 bytes (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1283-1308):
 * acc, baro, mag, pitot, rangefinder and optical-flow hardware ids. Every
 * field is the C1 parameter of the same class, so the Configurator's Sensors
 * page round-trips the persisted selection instead of a compile-time guess.
 */
static void writeSensorConfig(uint8_t *reply)
{
    reply[0] = (uint8_t)paramValue("acc_hardware", SENSOR_HARDWARE_AUTODETECT);
    reply[1] = (uint8_t)paramValue("baro_hardware", SENSOR_HARDWARE_AUTODETECT);
    reply[2] = (uint8_t)paramValue("mag_hardware", SENSOR_HARDWARE_AUTODETECT);
    reply[3] = (uint8_t)paramValue("pitot_hardware", SENSOR_PITOT_MSP);
    reply[4] = (uint8_t)paramValue("rangefinder_hardware", SENSOR_HARDWARE_NONE);
    reply[5] = (uint8_t)paramValue("opflow_hardware", SENSOR_HARDWARE_NONE);
}

static uint8_t mspClampU8(uint8_t value, uint8_t low, uint8_t high)
{
    return value < low ? low : (value > high ? high : value);
}

/*
 * MSP2_INAV_RATE_PROFILE (0x2007), 15 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:694-714).  dynPID_on_YAW and
 * fixedWingTauMs are not on the wire in iNav either: the Configurator edits
 * them through MSP2_COMMON_SETTING.
 */
static void writeRateProfile(uint8_t *reply)
{
    const controlRateConfig_t *profile = controlRateProfileActive();

    reply[0] = profile->throttle.rcMid8;
    reply[1] = profile->throttle.rcExpo8;
    reply[2] = profile->throttle.dynPID;
    putU16(&reply[3], profile->throttle.pa_breakpoint);
    reply[5] = profile->stabilized.rcExpo8;
    reply[6] = profile->stabilized.rcYawExpo8;
    reply[7] = profile->stabilized.rates[0];
    reply[8] = profile->stabilized.rates[1];
    reply[9] = profile->stabilized.rates[2];
    reply[10] = profile->manual.rcExpo8;
    reply[11] = profile->manual.rcYawExpo8;
    reply[12] = profile->manual.rates[0];
    reply[13] = profile->manual.rates[1];
    reply[14] = profile->manual.rates[2];
}

/*
 * MSP2_INAV_OUTPUT_MAPPING (0x200A): one usage-flags low byte per output
 * entry; N = TARGET_OUTPUT_CANDIDATE_COUNT.  Flags follow the Configurator
 * contract: 0x04 motor, 0x08 servo, 0x0C available auto slot, 0x00 LED/occupied
 * in the low byte (the full LED flag is carried by EXT2).
 */
static void writeOutputMapping(uint8_t *reply)
{
    outputMappingEntry_t entries[MSP_FC_OUTPUT_MAPPING_MAX_ENTRIES];
    uint8_t count = outputMappingFill(entries);

    for (uint8_t i = 0; i < count; i++) {
        reply[i] = (uint8_t)(entries[i].usageFlags & 0xFFu);
    }
}

static int sizeOutputMapping(const mspPacket_t *request)
{
    (void)request;
    return (int)outputMappingCount();
}

/*
 * MSP2_INAV_SAFEHOME (0x2038): one request byte (the home index) and a reply
 * of index, enabled, lat, lon (inav-8.0 fc_msp.c:1748-1760).  An index past
 * MAX_SAFE_HOMES - 1 is an error.
 */
static int handleSafeHome(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    const navSafeHome_t *home;
    uint8_t index;

    if (request->dataSize < 1 || replySize < MSP_FC_SAFEHOME_SIZE) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MAX_SAFE_HOMES || safeHomeConfigAt == NULL) {
        return -1;
    }
    home = safeHomeConfigAt(index);
    if (home == NULL) {
        return -1;
    }
    reply[0] = index;
    reply[1] = home->enabled;
    putU32(&reply[2], (uint32_t)home->lat);
    putU32(&reply[6], (uint32_t)home->lon);
    return MSP_FC_SAFEHOME_SIZE;
}

/*
 * MSP2_INAV_SET_SAFEHOME (0x2039), inav-8.0 fc_msp.c:3377-3391.  Exactly ten
 * bytes in the read field order; the matching FW autoland approach slot is
 * cleared, so a new safehome cannot keep stale approach geometry.
 */
static int handleSetSafeHome(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    const uint8_t *payload = request->payload;
    navSafeHome_t *home;
    uint8_t index;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_SAFEHOME_SIZE) {
        return -1;
    }
    index = payload[0];
    if (index >= MAX_SAFE_HOMES || safeHomeConfigMutable == NULL) {
        return -1;
    }
    home = safeHomeConfigMutable(index);
    if (home == NULL) {
        return -1;
    }
    home->enabled = payload[1];
    home->lat = (int32_t)readU32(&payload[2]);
    home->lon = (int32_t)readU32(&payload[6]);
    if (resetFwAutolandApproach != NULL) {
        resetFwAutolandApproach((int8_t)index);
    }
    return 0;
}

/*
 * MSP2_INAV_FW_APPROACH (0x204A), iNav 8.0 fc_msp.c:1766-1782.  One request
 * byte selects the slot; the 15-byte reply keeps iNav's field order and
 * widths.  Slots 0..7 are the safehome-indexed approaches and slots 8..16 are
 * the mission approaches; both live in nav/fw_autoland.c's 17-entry PG array.
 * MSP2_INAV_SET_SAFEHOME clears the matching slot.  The Configurator's load
 * chain requests every slot 0..16 before MSP_WP.
 */
static int handleFwApproach(const mspPacket_t *request, uint8_t *reply,
                            int replySize)
{
    const navFwAutolandApproach_t *approach;
    uint8_t index;

    if (request->dataSize < 1 || replySize < MSP_FC_FW_APPROACH_SIZE) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MSP_FC_FW_APPROACH_COUNT) {
        return -1;
    }

    approach = fwAutolandApproach != NULL ? fwAutolandApproach(index) : NULL;
    if (approach == NULL) {
        return -1;
    }
    memset(reply, 0, MSP_FC_FW_APPROACH_SIZE);
    reply[0] = index;
    putU32(&reply[1], (uint32_t)approach->approachAlt);
    putU32(&reply[5], (uint32_t)approach->landAlt);
    reply[9] = (uint8_t)approach->approachDirection;
    putU16(&reply[10], (uint16_t)approach->landApproachHeading1);
    putU16(&reply[12], (uint16_t)approach->landApproachHeading2);
    reply[14] = approach->isSeaLevelRef ? 1U : 0U;
    return MSP_FC_FW_APPROACH_SIZE;
}

/*
 * MSP2_INAV_SET_FW_APPROACH (0x204B), iNav 8.0 fc_msp.c:3314-3334.  Exactly
 * 15 bytes in the read field order; an index past 16 is an error.  Every slot
 * reaches fwAutolandSetApproach(); MSP2_INAV_SET_SAFEHOME owns clearing the
 * safehome-indexed slots 0..7.
 */
static int handleSetFwApproach(const mspPacket_t *request, uint8_t *reply,
                               int replySize)
{
    const uint8_t *payload = request->payload;
    navFwAutolandApproach_t approach;
    uint8_t index;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_FW_APPROACH_SIZE) {
        return -1;
    }
    index = payload[0];
    if (index >= MSP_FC_FW_APPROACH_COUNT) {
        return -1;
    }

    memset(&approach, 0, sizeof(approach));
    approach.approachAlt = (int32_t)readU32(&payload[1]);
    approach.landAlt = (int32_t)readU32(&payload[5]);
    approach.approachDirection =
        (fwAutolandApproachDirection_e)payload[9];
    approach.landApproachHeading1 = readI16(&payload[10]);
    approach.landApproachHeading2 = readI16(&payload[12]);
    approach.isSeaLevelRef = payload[14] != 0;

    if (fwAutolandSetApproach == NULL ||
        !fwAutolandSetApproach(index, &approach)) {
        return -1;
    }
    return 0;
}

/*
 * MSP2_INAV_TIMER_OUTPUT_MODE (0x200E), iNav 8.0 fc_msp.c:4118-4137:
 * empty request returns one {timerId, outputMode} pair per virtual timer;
 * a one-byte request returns one pair when the index is in range.
 */
static int handleTimerOutputMode(const mspPacket_t *request, uint8_t *reply,
                                 int replySize)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    uint8_t timerCount = outputModelVirtualTimerCount();

    if (request->dataSize > 1u) {
        return -1;
    }
    if (request->dataSize == 0u) {
        if (replySize < (int)(timerCount * 2u)) {
            return -1;
        }
        for (uint8_t i = 0u; i < timerCount; ++i) {
            reply[i * 2u] = i;
            reply[i * 2u + 1u] = timerOutputModeConfigGet(i);
        }
        return (int)(timerCount * 2u);
    } else {
        uint8_t index = request->payload[0];

        if (index >= timerCount || replySize < 2) {
            return -1;
        }
        reply[0] = index;
        reply[1] = timerOutputModeConfigGet(index);
        return 2;
    }
#else
    (void)reply;
    (void)replySize;
    return request->dataSize == 0 ? 0 : -1;
#endif
}

/*
 * MSP2_INAV_OUTPUT_MAPPING_EXT2 (0x210D), iNav 8.0 fc_msp.c:1608-1635.
 * TARGET_OUTPUT_CANDIDATE_COUNT six-byte physical-slot records in sourceS
 * order, followed by Configurator 8.0.1 compatibility padding records:
 * { timerId = grouped virtual timer u8, usage flags u32 LE, pinLabel u8 }.
 */
static int sizeOutputMappingExt2(const mspPacket_t *request)
{
    outputMappingEntry_t entries[MSP_FC_OUTPUT_MAPPING_MAX_ENTRIES];
    uint8_t count = outputMappingBuildExt2(entries);

    (void)request;
    return (int)count * MSP_FC_OUTPUT_MAPPING_EXT2_ENTRY_SIZE;
}

static void writeOutputMappingExt2(uint8_t *reply)
{
    outputMappingEntry_t entries[MSP_FC_OUTPUT_MAPPING_MAX_ENTRIES];
    uint8_t count = outputMappingBuildExt2(entries);

    for (uint8_t i = 0; i < count; i++) {
        uint8_t *entry =
            &reply[(size_t)i * MSP_FC_OUTPUT_MAPPING_EXT2_ENTRY_SIZE];

        entry[0] = entries[i].timerId;
        putU32(&entry[1], entries[i].usageFlags);
        entry[5] = entries[i].pinLabel;
    }
}

/*
 * MSP2_INAV_LOGIC_CONDITIONS_SINGLE (0x203B)
 * (iNav master fc_msp.c mspFcLogicConditionCommand). iNav reads a one-byte
 * index and replies with the 14-byte record of that logic condition from the
 * PG. This firmware has no execution engine, but the records are real
 * persisted configuration; an out-of-range index is an error.
 */
static int handleLogicConditionSingle(const mspPacket_t *request,
                                      uint8_t *reply, int replySize)
{
    logicCondition_t condition;

    if (request->dataSize != 1 ||
        replySize < (int)LOGIC_CONDITION_WIRE_SIZE) {
        return -1;
    }
    if (!logicConditionsGet(request->payload[0], &condition)) {
        return -1;
    }
    if (logicConditionSerialize(&condition, reply, (size_t)replySize) !=
        LOGIC_CONDITION_WIRE_SIZE) {
        return -1;
    }
    return (int)LOGIC_CONDITION_WIRE_SIZE;
}

/*
 * MSP2_INAV_SET_LOGIC_CONDITIONS (0x2023)
 * (iNav master fc_msp.c case MSP2_INAV_SET_LOGIC_CONDITIONS). The request is
 * `index u8` followed by the same 14-byte record; length and index are
 * validated before the PG is touched, and persistence waits for
 * MSP_EEPROM_WRITE as in iNav.
 */
static int handleLogicConditionSet(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    logicCondition_t condition;
    uint8_t index;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_LOGIC_CONDITION_SET_SIZE) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MAX_LOGIC_CONDITIONS) {
        return -1;
    }
    memset(&condition, 0, sizeof(condition));
    if (!logicConditionDeserialize(&condition, &request->payload[1],
                                   LOGIC_CONDITION_WIRE_SIZE)) {
        return -1;
    }
    return logicConditionsSet(index, &condition) ? 0 : -1;
}

/*
 * MSP2_INAV_LOGIC_CONDITIONS_STATUS (0x2026)
 * (iNav master fc_msp.c case MSP2_INAV_LOGIC_CONDITIONS_STATUS). iNav writes
 * logicConditionGetValue(i) for all 64 records; here that is the per-frame
 * cache filled by logicConditionUpdateTask(), so the length stays the standard
 * 64 * u32 = 256 bytes.
 */
static void writeLogicConditionsStatus(uint8_t *reply)
{
    for (uint8_t i = 0; i < logicConditionsCount(); i++) {
        putU32(&reply[i * 4u], (uint32_t)logicConditionGetValue(i));
    }
}

/*
 * MSP_ALTITUDE (109), 10 bytes (iNav fc_msp.c:633-639):
 * u32 estimated position Z (cm, positive up), u16 velocity Z (cm/s,
 * positive up), u32 barometer altitude (cm).
 * The estimated-position and velocity words are the fused Z estimator output
 * (navigation_pos_estimator.c 835-838 ->
 * posControl.actualState.abs.pos.z/vel.z).  The barometer-altitude word is
 * baroGetLatestAltitude() (sensors/barometer.c, fc_msp.c:638), the
 * ground-relative barometric altitude, not the absolute ISA altitude.
 */
static void writeAltitude(uint8_t *reply)
{
    const altEstimate_t *estimate =
        altEstimatorGet != NULL ? altEstimatorGet() : NULL;
    int32_t zCm = 0;
    int16_t velocityCmS = 0;
    int32_t baroCm = 0;

    if (estimate != NULL) {
        zCm = estimate->altitudeCm;
        /* Q16.16 -> integer with C truncation. */
        velocityCmS = (int16_t)fcQ16ToInt(estimate->climbCms);
    }
    if (baroGetLatestAltitude != NULL) {
        baroCm = baroGetLatestAltitude();
    }
    putU32(&reply[0], (uint32_t)zCm);
    putU16(&reply[4], (uint16_t)velocityCmS);
    putU32(&reply[6], (uint32_t)baroCm);
}

/*
 * MSP_RAW_GPS (106), 18 bytes (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:905-914).
 * The values come from the NMEA fix; with no fix (the bench case) or a stale
 * one the parser reports invalid and the neutral zero frame is sent rather
 * than a stale position. iNav packs gpsSol.llh.alt / 100 with alt in cm, which
 * is metres here (altMm / 1000) and keeps the same uint16 truncation.
 */
static void writeRawGps(uint8_t *reply)
{
    gnssFix_t fix;

    memset(reply, 0, MSP_FC_RAW_GPS_SIZE);
    if (gnssGetFix == NULL || !gnssGetFix(&fix)) {
        return;
    }
    reply[0] = fix.fixType;
    reply[1] = fix.satellites;
    putU32(&reply[2], (uint32_t)fix.latE7);
    putU32(&reply[6], (uint32_t)fix.lonE7);
    /* Constant-reciprocal divisions preserve signed truncation/uint16 cast. */
    putU16(&reply[10], (uint16_t)fcDivS32By1000(fix.altMm));
    putU16(&reply[12], (uint16_t)fix.speedCms);
    putU16(&reply[14], (uint16_t)fcDivS32By10(fix.courseCdeg));
    putU16(&reply[16], fix.hdop);
}

/* MSP_SET_RAW_GPS (201), iNav 8.0 fc_msp.c:2783-2810. */
static int handleSetRawGps(const mspPacket_t *request, uint8_t *reply,
                           int replySize)
{
    gnssFix_t fix;
    bool haveFix = false;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 14U) {
        return -1;
    }
    /*
     * iNav writes the published gpsSol and leaves hdop/groundCourse
     * untouched.  Start from the published solution; the driver solution
     * is only the fallback when nothing has been published.
     */
    memset(&fix, 0, sizeof(fix));
    if (gnssGetFix != NULL) {
        haveFix = gnssGetFix(&fix);
    }
    if (!haveFix && gnssSolutionGetDriver != NULL) {
        (void)gnssSolutionGetDriver(&fix);
    }
    fix.fixType = request->payload[0];
    fix.satellites = request->payload[1];
    fix.latE7 = (int32_t)readU32(&request->payload[2]);
    fix.lonE7 = (int32_t)readU32(&request->payload[6]);
    fix.altMm = (int32_t)(1000U * readU16(&request->payload[10]));
    fix.speedCms = (int32_t)readU16(&request->payload[12]);
    fix.velNE_cms[0] = 0;
    fix.velNE_cms[1] = 0;
    fix.velD_cms = 0;
    fix.ephCm = 100U;
    fix.epvCm = 100U;
    fix.validEPE = false;
    fix.validTime = false;
    fix.validVelNE = false;
    fix.validVelD = false;
    if (gnssSolutionWriteDriver != NULL) {
        gnssSolutionWriteDriver(&fix);
    }
    if (gnssSolutionPublish != NULL) {
        gnssSolutionPublish(false);
    }
    return 0;
}

/* MSP2_INAV_GPS_UBLOX_COMMAND (0x2050), iNav 8.0 fc_msp.c:3339-3347. */
static int handleGpsUbloxCommand(const mspPacket_t *request, uint8_t *reply,
                                 int replySize)
{
    int32_t provider = 0;

    (void)reply;
    (void)replySize;
    if (request->dataSize < 8U) {
        return -1;
    }
    (void)paramGet("gps_provider", &provider);
    if (provider != 0 || gnssUartIsReady == NULL || !gnssUartIsReady()) {
        return -1;
    }
    if (uartWriteGNSS == NULL ||
        uartWriteGNSS(request->payload, (int)request->dataSize) !=
            (int)request->dataSize) {
        return -1;
    }
    return 0;
}

/*
 * MSP_COMP_GPS (107), 5 bytes (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:916-920):
 * distance home (u16, metres), direction home (u16, whole degrees), heartbeat.
 * iNav stores GPS_directionToHome as int16 degrees derived from the
 * centidegree home direction (navigation/navigation.c:2886), so this field is
 * whole degrees, not centidegrees. Distance and bearing are derived from the
 * local position estimator relative to the home origin (main/nav/position.h);
 * iNav converts its centimetre home distance to metres the same way
 * (navigation/navigation.c:2873). There is no per-frame GPS heartbeat flag in
 * nmea.c, so the heartbeat byte reports 0.
 */
/* q15 ratio with round-half-away-from-zero, matching nav fixed-point code. */
static q15_t compGpsRatioToQ15(int64_t value, int64_t scale)
{
    int64_t scaled;

    if (scale <= 0) {
        return 0;
    }
    scaled = fcDivRoundS64U32(value * Q15_ONE, (uint32_t)scale);
    if (scaled > INT16_MAX) {
        return INT16_MAX;
    }
    if (scaled < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)scaled;
}

static int32_t compGpsDistanceCm(int64_t northCm, int64_t eastCm)
{
    int64_t northSq = northCm * northCm;
    int64_t eastSq = eastCm * eastCm;

    if (northSq > INT64_MAX - eastSq) {
        return INT32_MAX;
    }
    return sqrtI64(northSq + eastSq);
}

static void writeCompGps(uint8_t *reply)
{
    uint16_t distanceM = 0;
    uint16_t bearingDeg = 0;

    if (positionGet != NULL) {
        const position_t *position = positionGet();

        if (position != NULL && position->valid && position->originSet) {
            int64_t north = (int64_t)position->northCm;
            int64_t east = (int64_t)position->eastCm;
            int64_t scale = north < 0 ? -north : north;
            int32_t distanceCm;
            int32_t bearingCdeg;
            q15_t x;
            q15_t y;

            if ((east < 0 ? -east : east) > scale) {
                scale = east < 0 ? -east : east;
            }
            x = compGpsRatioToQ15(north, scale);
            y = compGpsRatioToQ15(east, scale);
            bearingCdeg = radToCdeg(radAtan2(y, x));
            if (bearingCdeg < 0) {
                bearingCdeg += 36000;
            }
            {
                /* C `%` semantics via exact /36000 quotient subtraction. */
                int32_t bearingTurns = fcDivS32By36000(bearingCdeg);

                bearingCdeg -= bearingTurns * 36000;
            }
            bearingDeg = (uint16_t)fcDivS32By100(bearingCdeg);

            distanceCm = compGpsDistanceCm(north, east);
            distanceCm = fcDivS32By100(distanceCm);
            if (distanceCm >= (int32_t)UINT16_MAX) {
                distanceM = UINT16_MAX;
            } else {
                distanceM = (uint16_t)distanceCm;
            }
        }
    }
    putU16(&reply[0], distanceM);
    putU16(&reply[2], bearingDeg);
    reply[4] = 0;
}

/*
 * MSP_SET_RX_CONFIG (45), 24 bytes (fc/fc_msp.c:2951-2974).  iNav validates
 * the length only.  The provider is projected back onto the port enum and an
 * unsupported provider is rejected instead of silently ignored.  Each of the
 * four threshold fields is persisted to its own parameter and applied to the
 * resolved receiver config.
 */
static int handleRxConfigSet(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    const uint8_t *payload = request->payload;
    int32_t provider;
    uint16_t mincheck;
    uint16_t maxcheck;
    uint16_t rxMin;
    uint16_t rxMax;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_RX_CONFIG_SIZE) {
        return -1;
    }
    switch (payload[0]) {
    case MSP_FC_SERIALRX_CRSF:
        provider = PORT_PROVIDER_CRSF;
        break;
    case MSP_FC_SERIALRX_IBUS:
        provider = PORT_PROVIDER_IBUS;
        break;
    case MSP_FC_SERIALRX_SBUS:
        provider = PORT_PROVIDER_SBUS;
        break;
    case MSP_FC_SERIALRX_JETIEXBUS:
        provider = PORT_PROVIDER_JETIEXBUS;
        break;
    default:
        return -1;
    }
    if (payload[23] > MSP_FC_RX_TYPE_SIM) {
        return -1;
    }
    maxcheck = readU16(&payload[1]);
    mincheck = readU16(&payload[5]);
    rxMin = readU16(&payload[8]);
    rxMax = readU16(&payload[10]);
    if (mincheck >= maxcheck || rxMin >= rxMax) {
        return -1;
    }
    if (rxMin < MSP_FC_RX_PULSE_MIN_US || rxMax > MSP_FC_RX_PULSE_MAX_US) {
        return -1;
    }
    if (!paramSet("serialrx_provider", provider, NULL) ||
        !paramSet("receiver_type", (int32_t)payload[23], NULL) ||
        !paramSet("max_check", (int32_t)maxcheck, NULL) ||
        !paramSet("min_check", (int32_t)mincheck, NULL) ||
        !paramSet("rx_min_usec", (int32_t)rxMin, NULL) ||
        !paramSet("rx_max_usec", (int32_t)rxMax, NULL)) {
        return -1;
    }
    if (rxConfigSetMincheck != NULL) {
        rxConfigSetMincheck(mincheck);
    }
    if (rxConfigSetMaxcheck != NULL) {
        rxConfigSetMaxcheck(maxcheck);
    }
    if (rxConfigSetMinUs != NULL) {
        rxConfigSetMinUs(rxMin);
    }
    if (rxConfigSetMaxUs != NULL) {
        rxConfigSetMaxUs(rxMax);
    }
    return 0;
}

/*
 * MSP_RSSI_CONFIG (50), one byte
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1047-1049): rxConfig()->rssi_channel.
 * 0 disables channel RSSI; the upper bound is
 * MAX_SUPPORTED_RC_CHANNEL_COUNT (rx/rx.h:88), i.e. 18 here.
 */
static void writeRssiConfig(uint8_t *reply)
{
    reply[0] = (uint8_t)paramValue("rssi_channel", 0);
}

static int handleRssiConfigSet(const mspPacket_t *request, uint8_t *reply,
                               int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != 1 ||
        request->payload[0] > MSP_FC_MAX_RC_CHANNEL_COUNT) {
        return -1;
    }
    return setParameterValue("rssi_channel", request->payload[0]) ? 0 : -1;
}

/*
 * MSP_RX_MAP (64), MAX_MAPPABLE_RX_INPUTS bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1052-1053, rx/rx.h:97).  iNav rcmap and
 * rxInputConfig.channelMap are both indexed A, E, R, T and store the raw
 * receiver slot for each function; iNav is 0-based, the persisted project map
 * is 1-based.  Only that bias is converted here: the order is direct, with no
 * AETR/AERT transposition.  MSP covers the four non-aux functions only.
 */
static void writeRxMap(uint8_t *reply)
{
    for (size_t i = 0; i < MSP_FC_RX_MAP_SIZE; ++i) {
        reply[i] = (uint8_t)(rxInputConfig.channelMap[i] - 1u);
    }
}

static int handleRxMapSet(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_RX_MAP_SIZE) {
        return -1;
    }
    for (size_t i = 0; i < MSP_FC_RX_MAP_SIZE; ++i) {
        if (request->payload[i] >= MSP_FC_NON_AUX_CHANNEL_COUNT) {
            return -1;
        }
    }
    for (size_t i = 0; i < MSP_FC_RX_MAP_SIZE; ++i) {
        rxInputConfig.channelMap[i] = (uint8_t)(request->payload[i] + 1u);
    }
    return 0;
}

/*
 * MSP_FAILSAFE_CONFIG (75), 20 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1031-1045).  The kill-switch byte at offset 4
 * has no meaning in iNav (it reads and discards it) and reads as 0 here.
 * Every other field maps onto the existing failsafe_* parameters;
 * failsafe_throttle is the active battery-profile value, not a second owner.
 *
 * The reply is byte-compatible: fw angles and yaw rate are signed 16-bit
 * values on the wire, the rest are unsigned.
 */
static void writeFailsafeConfig(uint8_t *reply)
{
    reply[0] = (uint8_t)paramValue("failsafe_delay", 5);
    reply[1] = (uint8_t)paramValue("failsafe_off_delay", 200);
    putU16(&reply[2], currentBatteryProfileFailsafeThrottle());
    reply[4] = 0;
    putU16(&reply[5],
           (uint16_t)paramValue("failsafe_throttle_low_delay", 0));
    reply[7] = (uint8_t)paramValue("failsafe_procedure", 0);
    reply[8] = (uint8_t)paramValue("failsafe_recovery_delay", 5);
    putI16(&reply[9], paramValue("failsafe_fw_roll_angle", -200));
    putI16(&reply[11], paramValue("failsafe_fw_pitch_angle", 100));
    putI16(&reply[13], paramValue("failsafe_fw_yaw_rate", -45));
    putU16(&reply[15], (uint16_t)paramValue("failsafe_stick_threshold", 50));
    putU16(&reply[17], (uint16_t)paramValue("failsafe_min_distance", 0));
    reply[19] = (uint8_t)paramValue("failsafe_min_distance_procedure", 1);
}

static bool valueInRange(int32_t value, int32_t min, int32_t max)
{
    return value >= min && value <= max;
}

/*
 * iNav's set handler validates the length only; this one also checks every
 * enum and range against the C1/failsafe_config bounds before the first
 * parameter write, so a rejected frame leaves all twelve failsafe parameters
 * unchanged.
 */
static bool failsafeConfigValid(const uint8_t *payload)
{
    return valueInRange(payload[0], 0, 200) &&
           valueInRange(payload[1], 0, 200) &&
           valueInRange(readU16(&payload[2]), MSP_FC_PULSE_RANGE_MIN_US,
                        MSP_FC_PULSE_RANGE_MAX_US) &&
           valueInRange(readU16(&payload[5]), 0, 300) &&
           valueInRange(payload[7], 0, MSP_FC_FAILSAFE_PROCEDURE_MAX) &&
           valueInRange(payload[8], 0, 200) &&
           valueInRange(readI16(&payload[9]), -800, 800) &&
           valueInRange(readI16(&payload[11]), -800, 800) &&
           valueInRange(readI16(&payload[13]), -1000, 1000) &&
           valueInRange(readU16(&payload[15]), 0, 500) &&
           valueInRange(readU16(&payload[17]), 0, 65000) &&
           valueInRange(payload[19], 0, MSP_FC_FAILSAFE_PROCEDURE_MAX);
}

static int handleFailsafeConfigSet(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    const uint8_t *payload = request->payload;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_FAILSAFE_CONFIG_SIZE ||
        !failsafeConfigValid(payload)) {
        return -1;
    }
    if (!setParameterValue("failsafe_delay", payload[0]) ||
        !setParameterValue("failsafe_off_delay", payload[1]) ||
        !setFailsafeThrottle(readU16(&payload[2])) ||
        !setParameterValue("failsafe_throttle_low_delay",
                           readU16(&payload[5])) ||
        !setParameterValue("failsafe_procedure", payload[7]) ||
        !setParameterValue("failsafe_recovery_delay", payload[8]) ||
        !setParameterValue("failsafe_fw_roll_angle", readI16(&payload[9])) ||
        !setParameterValue("failsafe_fw_pitch_angle", readI16(&payload[11])) ||
        !setParameterValue("failsafe_fw_yaw_rate", readI16(&payload[13])) ||
        !setParameterValue("failsafe_stick_threshold",
                           readU16(&payload[15])) ||
        !setParameterValue("failsafe_min_distance",
                           readU16(&payload[17])) ||
        !setParameterValue("failsafe_min_distance_procedure",
                           payload[19])) {
        return -1;
    }
    return 0;
}

/*
 * MSP2_INAV_SET_MISC (0x2004), 41 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1986-2048).
 * maxthrottle and mincommand map onto the PWM output range parameters, which
 * are the throttle endpoints of this fixed-wing mixer, and are rejected rather
 * than clamped when they would break the range the PWM HAL accepts
 * (500 <= min < max <= 2500, main/pwm/pwm_output.h). iNav rejects an unknown
 * rssi channel, voltage source or capacity unit after reading the frame; those
 * are rejected here too, before anything is written. The battery range at
 * offsets 16..40 is the same data MSP2_INAV_BATTERY_CONFIG carries; the
 * failsafe throttle at offset 8 and the magnetic declination are not written
 * here (MSP_SET_FAILSAFE_CONFIG owns the former).
 */
static int handleInavMiscSet(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    const uint8_t *payload = request->payload;
    int32_t maxThrottle;
    int32_t minCommand;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_INAV_MISC_SIZE) {
        return -1;
    }
    if (payload[13] > MSP_FC_MAX_RC_CHANNEL_COUNT) {
        return -1;
    }
    if (!batteryFieldsValid(payload[18], payload[40])) {
        return -1;
    }
    maxThrottle = readU16(&payload[4]);
    minCommand = readU16(&payload[6]);
    if (maxThrottle < MSP_FC_PULSE_RANGE_MIN_US ||
        maxThrottle > MSP_FC_PULSE_RANGE_MAX_US) {
        return -1;
    }
    if (minCommand < 500 || minCommand >= maxThrottle) {
        return -1;
    }
    if (!setParameterValue("pwm_max_us", maxThrottle)) {
        return -1;
    }
    if (!setParameterValue("pwm_min_us", minCommand)) {
        return -1;
    }
    if (!setBatteryVoltage(payload, 16)) {
        return -1;
    }
    return setBatteryCapacity(payload, 28) ? 0 : -1;
}

/*
 * MSP2_INAV_SET_BATTERY_CONFIG (0x2006), 29 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:2050-2086).
 * iNav rejects an unknown voltage source or capacity unit after assigning the
 * frame; this firmware validates both first, so a bad frame leaves every
 * parameter untouched.  The current fields are int16 on the wire even though
 * they are written as u16 (battery_config_structs.h:48-52).
 */
static int handleInavBatteryConfigSet(const mspPacket_t *request,
                                      uint8_t *reply, int replySize)
{
    const uint8_t *payload = request->payload;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_INAV_BATTERY_CONFIG_SIZE) {
        return -1;
    }
    if (!batteryFieldsValid(payload[2], payload[28])) {
        return -1;
    }
    if (!setBatteryVoltage(payload, 0)) {
        return -1;
    }
    if (!setParameterValue("current_meter_offset", readI16(&payload[12])) ||
        !setParameterValue("current_meter_scale", readI16(&payload[14]))) {
        return -1;
    }
    return setBatteryCapacity(payload, 16) ? 0 : -1;
}

/*
 * MSP2_INAV_SELECT_BATTERY_PROFILE (0x2018), one byte
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:3111-3116).  The selected index lives in the
 * systemConfig PG block and is persisted immediately; an out-of-range index or
 * a different length is rejected.
 */
static int handleSelectBatteryProfile(const mspPacket_t *request,
                                      uint8_t *reply, int replySize)
{
    uint8_t index;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 1) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MAX_BATTERY_PROFILE_COUNT) {
        return -1;
    }
    systemConfig.current_battery_profile_index = index;
    return mspFcSaveConfig() ? 0 : -1;
}

/*
 * MSP_SET_CURRENT_METER_CONFIG (41), 7 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:2776-2785).
 * scale/offset/type are written to the parameter table and projected into
 * batteryMetersConfig; the legacy 16-bit capacity slot maps onto the active
 * profile's 32-bit capacity value.
 */
static int handleCurrentMeterConfigSet(const mspPacket_t *request,
                                       uint8_t *reply, int replySize)
{
    const uint8_t *payload = request->payload;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_CURRENT_METER_CONFIG_SIZE) {
        return -1;
    }
    if (payload[4] > MSP_FC_CURRENT_METER_TYPE_MAX) {
        return -1;
    }
    if (!setParameterValue("current_meter_scale", readI16(&payload[0])) ||
        !setParameterValue("current_meter_offset", readI16(&payload[2])) ||
        !setParameterValue("current_meter_type", payload[4])) {
        return -1;
    }
    batteryProfiles[currentBatteryProfileIndex()].capacity.value =
        (uint32_t)(int32_t)readI16(&payload[5]);
    return 0;
}

/*
 * MSP_SET_ARMING_CONFIG (62), 2 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1800-1806): the legacy auto-disarm byte is
 * swallowed and disarm_kill_switch must be 0 or 1. No arming configuration is
 * stored here, so a validated frame is acknowledged without changing state.
 */
static int handleArmingConfigSet(const mspPacket_t *request, uint8_t *reply,
                                 int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_ARMING_CONFIG_SIZE) {
        return -1;
    }
    if (request->payload[1] > 1) {
        return -1;
    }
    return 0;
}

/*
 * MSP_SET_BOARD_ALIGNMENT (39), 6 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:2750-2758).  The three fields are plain
 * ranged parameters, written with paramSet() (not paramSetChecked(), whose
 * cross-field rules do not apply here); a wrong length is still an error.
 */
static int handleBoardAlignmentSet(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    const uint8_t *payload = request->payload;
    bool ok;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_BOARD_ALIGNMENT_SIZE) {
        return -1;
    }

    ok = paramSet("align_board_roll", (int32_t)readI16(&payload[0]), NULL);
    ok = paramSet("align_board_pitch", (int32_t)readI16(&payload[2]), NULL) &&
         ok;
    ok = paramSet("align_board_yaw", (int32_t)readI16(&payload[4]), NULL) &&
         ok;
    return ok ? 0 : -1;
}

/*
 * MSP2_SENSOR_RANGEFINDER request (iNav fc_msp.c:4310-4313): the packed
 * { u8 quality; i32 distanceMm; } payload is forwarded unchanged to the
 * driver, which stores distanceMm / 10 centimetres.
 */
static int handleRangefinderSensor(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    (void)reply;
    (void)replySize;
    if (mspRangefinderReceiveNewData == NULL ||
        request->dataSize != sizeof(mspSensorRangefinderDataMessage_t)) {
        return -1;
    }
    mspRangefinderReceiveNewData((uint8_t *)request->payload);
    return 0;
}

static bool sensorConfigHardwareSupported(const uint8_t *payload)
{
    return sensorHardwareAccSupported(payload[0]) &&
           sensorHardwareBaroSupported(payload[1]) &&
           sensorHardwareMagSupported(payload[2]) &&
           sensorHardwarePitotSupported(payload[3]) &&
           sensorHardwareRangeSupported(payload[4]) &&
           sensorHardwareOpflowSupported(payload[5]);
}

/*
 * MSP_SET_SENSOR_CONFIG (97), 6 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:2330-2358). The whole frame is validated
 * before the first write, so an unsupported id leaves all six parameters
 * unchanged. Persistence is the C1 table; MSP_EEPROM_WRITE commits it.
 */

/*
 * MSP_SIMULATOR (0x201F), iNav fc_msp.c:3941-4060 HITL path.
 *
 * Request: [version u8][flags u8], then when flags carries HITL_ENABLE and
 * the packet is long enough: GPS block (24 B, injected when FEATURE_GPS and
 * HITL_HAS_NEW_GPS_DATA), attitude (6 B, skipped when HITL_USE_IMU is set),
 * acceleration (3 x int16, 1G = 1000), angular rate (3 x int16, 1 DPS = 16),
 * barometric pressure (uint32 Pa) and magnetometer (3 x int16).  The reply
 * echoes version and flags.
 */
static uint16_t readLeU16(const uint8_t *src)
{
    return (uint16_t)(src[0] | ((uint16_t)src[1] << 8));
}

static uint32_t readLeU32(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}

/*
 * The simulator sends thousandths of a g.  This firmware samples the IMU at
 * +-16 g, so one g is 32768 / ACCEL_FS_G = 2048 counts (math/units.h:40,
 * sensors/calibration.h:9-12), not the 16384 of a +-2 g range.
 */
static int16_t hitlAccToLsb(uint16_t value)
{
#if ACCEL_FS_G == 16L
    /* Fixed target scaling: 1000 * ACCEL_FS_G == 16000. */
    int32_t scaled = fcDivS32By16000((int32_t)(int16_t)value * 32768L);
#else
    int32_t scaled =
        ((int32_t)(int16_t)value * 32768L) / (1000L * ACCEL_FS_G);
#endif

    if (scaled > INT16_MAX) {
        scaled = INT16_MAX;
    } else if (scaled < INT16_MIN) {
        scaled = INT16_MIN;
    }
    return (int16_t)scaled;
}

/*
 * The simulator sends sixteenths of a degree per second.  This firmware
 * samples the gyro at +-2000 dps, so one dps is 32768 / GYRO_FS_DPS = 16.384
 * counts (math/units.h:37), not the 65.5 of a +-500 dps range.
 */
static int16_t hitlGyroToLsb(uint16_t value)
{
#if GYRO_FS_DPS == 2000L
    /* Fixed target scaling: 16 * GYRO_FS_DPS == 32000. */
    int32_t scaled = fcDivS32By32000((int32_t)(int16_t)value * 32768L);
#else
    int32_t scaled =
        ((int32_t)(int16_t)value * 32768L) / (16L * GYRO_FS_DPS);
#endif

    if (scaled > INT16_MAX) {
        scaled = INT16_MAX;
    } else if (scaled < INT16_MIN) {
        scaled = INT16_MIN;
    }
    return (int16_t)scaled;
}

/*
 * MSP_SIMULATOR (0x201F).
 *
 * Request  = TMSPSimulatorToINAV, 58 bytes packed (inav fc_msp.c:3941-4085).
 * Response = TMSPSimulatorFromINAV, variable length: 19 bytes of state plus
 * the OSD run (fc_msp.c:4089-4112 and mspWriteSimulatorOSD at 3697), min 21,
 * bounded by MSP_FC_SIMULATOR_REPLY_SIZE (424).  iNav sends the encoded
 * length, not a fixed padded frame.
 */
/*
 * OSD stream for the HITL reply, iNav fc_msp.c mspWriteSimulatorOSD.  The
 * plugin consumes one frame per request, so the cursor is static and each
 * call emits at most 80 payload bytes before the terminator.
 */
static int writeSimulatorOsd(uint8_t *dst, int room)
{
    static uint8_t posX;
    static uint8_t posY;
    static uint8_t processedRows;
    /* iNav mspWriteSimulatorOSD keeps the bank state local: the plug-in
     * resets it for every reply, so carrying it across replies desynchronises
     * the two sides and turns high-bank glyphs into garbage. */
    bool highBank = false;
    int n = 0;
    int bytesCount = 0;

    if (room < 8) {
        return 0;
    }
    if (osdCharAt == NULL || osdLayouts == NULL) {
        dst[n++] = 255;
        dst[n++] = 0;
        return n;
    }
    if (processedRows == 0) {
        osdRender();
        posX = 0;
        posY = 0;
        processedRows = OSD_ROWS;
    }
    dst[n++] = 255;
    dst[n++] = OSD_ROWS;
    dst[n++] = OSD_COLS;
    dst[n++] = posY;
    dst[n++] = posX;

    while (bytesCount < 80 && n + 4 < room && processedRows > 0) {
        uint16_t lastChar = osdCharAt(posX, posY);
        int count = 0;

        if (lastChar == 0) {
            lastChar = 32;
        }
        for (;;) {
            uint16_t c = osdCharAt(posX, posY);

            if (c == 0) {
                c = 32;
            }
            if (count == 0) {
                lastChar = c;
            } else if (c != lastChar || count == 63) {
                break;
            }
            count++;
            posX++;
            if (posX == OSD_COLS) {
                posX = 0;
                posY++;
                processedRows--;
                if (posY == OSD_ROWS) {
                    posY = 0;
                }
            }
            if (processedRows == 0) {
                break;
            }
        }

        {
            uint8_t cmd = 0;
            uint8_t low = (uint8_t)(lastChar & 0xFFu);
            bool nextHighBank = lastChar > 255u;

            if (nextHighBank != highBank) {
                cmd |= 64;
                highBank = nextHighBank;
            }
            if (count == 1 && cmd == 64) {
                dst[n++] = 255;
                dst[n++] = low;
                bytesCount += 2;
            } else if (count > 2 || cmd != 0 || lastChar == 255u ||
                       lastChar == 0x100u || lastChar == 0x1FFu) {
                cmd |= (uint8_t)count;
                dst[n++] = 0;
                dst[n++] = cmd;
                dst[n++] = low;
                bytesCount += 3;
            } else if (count == 2) {
                dst[n++] = low;
                dst[n++] = low;
                bytesCount += 2;
            } else {
                dst[n++] = low;
                bytesCount++;
            }
        }
    }
    dst[n++] = 0;
    dst[n++] = 0;
    return n;
}

static int16_t simulatorInput(uint8_t source)
{
    int16_t value = 0;

    if (inputTableGet == NULL || !inputTableGet(source, &value)) {
        return 0;
    }
    return value;
}

/* iNav fc_msp.c:4067-4085: the tail after the mag block is conditional on
 * HITL_EXT_BATTERY_VOLTAGE, HITL_AIRSPEED and HITL_EXTENDED_FLAGS. */
static uint16_t simulatorPayloadSize(uint8_t flags)
{
    uint16_t size = MSP_FC_SIMULATOR_BASE_SIZE;

    if ((flags & HIL_FLAG_EXT_BATTERY_VOLTAGE) != 0) {
        size += 1;
    }
    if ((flags & HIL_FLAG_AIRSPEED) != 0) {
        size += 2;
    } else if ((flags & HIL_FLAG_EXTENDED_FLAGS) != 0) {
        size += 2;
    }
    if ((flags & HIL_FLAG_EXTENDED_FLAGS) != 0) {
        size += 1;
    }
    return size;
}

/*
 * X-Plane HITL GPS block (INAV-X-Plane-HITL src/msp.h):
 * fix u8, numSat u8, lat i32, lon i32, altCm i32, speedCms i16,
 * courseDdeg i16, velNED[3] i16.  iNav fc_msp.c:3996-4030 uses the same
 * layout for TMSPSimulatorToINAV, so the mapping stays field-for-field.
 */
static void hitlInjectGpsBlock(const uint8_t *block)
{
    gnssFix_t fix;
    uint8_t fixType = block[0];

    /*
     * HIL owns the GNSS source for the session (project source-ownership
     * rule), so it must never seed from the real driver.  iNav fc_msp.c:
     * 4015-4026 only advances the buffer, but that would let a HIL no-fix
     * inherit the real position; here the zeroed fix is a complete no-fix.
     */
    memset(&fix, 0, sizeof(fix));
    fix.fixType = fixType;
    fix.hdop = (fixType == 0U) ? 9999U : 100U;

    if (fixType != 0U) {
        int32_t altCm = (int32_t)readLeU32(&block[10]);
        int64_t altMm = (int64_t)altCm * 10;
        int32_t courseCdeg = (int32_t)(int16_t)readLeU16(&block[16]) * 10;

        courseCdeg %= 36000;
        if (courseCdeg < 0) {
            courseCdeg += 36000;
        }
        fix.satellites = block[1];
        fix.latE7 = (int32_t)readLeU32(&block[2]);
        fix.lonE7 = (int32_t)readLeU32(&block[6]);
        if (altMm > INT32_MAX) {
            altMm = INT32_MAX;
        } else if (altMm < INT32_MIN) {
            altMm = INT32_MIN;
        }
        fix.altMm = (int32_t)altMm;
        fix.speedCms = (int16_t)readLeU16(&block[14]);
        fix.courseCdeg = courseCdeg;
        fix.velNE_cms[0] = (int16_t)readLeU16(&block[18]);
        fix.velNE_cms[1] = (int16_t)readLeU16(&block[20]);
        fix.velD_cms = (int16_t)readLeU16(&block[22]);
        fix.ephCm = 100U;
        fix.epvCm = 100U;
        fix.validTime = false;
        fix.validVelNE = true;
        fix.validVelD = true;
        fix.validEPE = true;
    }

    if (gnssSolutionWriteHil != NULL) {
        gnssSolutionWriteHil(&fix);
    }
    if (gnssSolutionPublishHil != NULL) {
        gnssSolutionPublishHil(false);
    }
}

/* iNav fc_msp.c:4097-4108 rotates simulatorData.debugIndex over the eight
 * debug[] words, one per reply.  The X-Plane plugin stores each word in
 * g_stats.debug[index & 7] and graphs it as "debug[8]". */
static uint8_t s_simDebugIndex;

extern uint32_t autotuneUpdateCount(uint8_t axis) __attribute__((weak));

static int handleSimulator(const mspPacket_t *request, uint8_t *reply,
                           int replySize)
{
    const uint8_t *p = request->payload;
    uint16_t size = request->dataSize;
    uint8_t flags;
    uint16_t offset;
    bool active;
    int32_t rollCdeg = 0, pitchCdeg = 0, yawCdeg = 0;
    bool attValid = false;
    int16_t roll = 0, pitch = 0, yaw = 0;
    uint8_t status;
    uint32_t debugWord = 0;

    if (size < 2 || replySize < MSP_FC_SIMULATOR_REPLY_SIZE) {
        return -1;
    }
    if (p[0] == MSP_FC_SIMULATOR_DISCONNECT_VERSION && p[1] == 0) {
        /*
         * The plugin signals a clean disconnect with simulator version 1 and
         * flags 0.  Exit here instead of rejecting the frame before
         * hilSetActive(): a rejected disconnect would leave the session
         * active until the timeout and keep publishing stale physics.
         */
        (void)hilSetActive(false);
        return -1;
    }
    if (p[0] != MSP_FC_SIMULATOR_VERSION) {
        return -1;
    }
    flags = p[1];
    if (size != simulatorPayloadSize(flags)) {
        return -1;
    }
    active = (flags & HIL_FLAG_ENABLE) != 0;
    (void)hilSetActive(active);

    if (active) {
        /*
         * iNav fc_msp.c:4031-4037 consumes the attitude triple in both
         * branches: it either assigns the truth or advances over it.  The
         * acceleration therefore always starts 6 bytes later.
         */
        hilSetSimulatorFlags(flags);
        if ((flags & HIL_FLAG_HAS_NEW_GPS_DATA) != 0 &&
            feature(FEATURE_GPS) && (uint32_t)2u + 24u <= size) {
            hitlInjectGpsBlock(&p[2]);
        }
        offset = 2 + 24;
        if ((flags & HIL_FLAG_USE_IMU) == 0 &&
            (uint32_t)offset + 6u <= size) {
            int16_t truthRoll = (int16_t)readLeU16(&p[offset]);
            int16_t truthPitch = (int16_t)readLeU16(&p[offset + 2]);
            int16_t truthYaw = (int16_t)readLeU16(&p[offset + 4]);

            /*
             * The simulator's attitude truth is already iNav-shaped: roll
             * left-wing-down negative, pitch nose-up negative, yaw clockwise
             * positive (INAV-X-Plane-HITL simData.cpp:318-323). The project
             * snapshot publishes iNav pitch directly (fc_msp.c:4031-4037), so
             * the pitch needs no boundary conversion.
             */
            hilInjectAttitudeTruth((int32_t)truthRoll * 10,
                                   (int32_t)truthPitch * 10,
                                   (int32_t)truthYaw * 10);
        }
        offset += 6;
        if ((uint32_t)offset + 16u <= size) {
            imuSample_t imu;
            baroSample_t baro;
            magNormalizedSample_t mag;

            imu.ax = hitlAccToLsb(readLeU16(&p[offset]));
            imu.ay = hitlAccToLsb(readLeU16(&p[offset + 2]));
            imu.az = hitlAccToLsb(readLeU16(&p[offset + 4]));
            /*
             * iNav fc_msp.c:4040-4050 writes the wire accel and gyro straight
             * into acc.accADCf / gyro.gyroADCf with no sign conversion.  The
             * simulator already speaks the same iNav body axes, so only the
             * unit conversion remains here.
             */
            imu.gx = hitlGyroToLsb(readLeU16(&p[offset + 6]));
            imu.gy = hitlGyroToLsb(readLeU16(&p[offset + 8]));
            imu.gz = hitlGyroToLsb(readLeU16(&p[offset + 10]));
            imu.tempCentiC = 2500;
            imu.timestampMs = 0;
            hilInjectImu(&imu);

            baro.pressurePa = (int32_t)readLeU32(&p[offset + 12]);
            baro.temperatureCentiC = 2500;
            baro.timestampMs = 0;
            hilInjectBaro(&baro);

            if ((uint32_t)offset + 22u <= size) {
                /* The wire triple is iNav's ~1090 LSB/G domain.  HIL carries
                 * normalized body-frame MAG, so divide by 20 (integer
                 * truncation toward zero); no calibration or mount is applied. */
                /* Signed /20: exact constant-reciprocal, C truncation. */
                mag.x = (int16_t)fcDivS32By20(
                    (int32_t)(int16_t)readLeU16(&p[offset + 16]));
                mag.y = (int16_t)fcDivS32By20(
                    (int32_t)(int16_t)readLeU16(&p[offset + 18]));
                mag.z = (int16_t)fcDivS32By20(
                    (int32_t)(int16_t)readLeU16(&p[offset + 20]));
                mag.timestampMs = 0;
                hilInjectMag(&mag);
            }
        }

        offset = MSP_FC_SIMULATOR_BASE_SIZE;
        if ((flags & HIL_FLAG_EXT_BATTERY_VOLTAGE) != 0) {
            hilInjectVbat(p[offset++]);
        } else {
            hilInjectVbat(MSP_FC_SIMULATOR_FULL_BATTERY);
        }

        if ((flags & HIL_FLAG_AIRSPEED) != 0) {
            uint16_t airspeed = readLeU16(&p[offset]);

            offset += 2;
            hilInjectAirspeed(airspeed);
            mspSensorInjectAirspeedCms(airspeed);
        } else if ((flags & HIL_FLAG_EXTENDED_FLAGS) != 0) {
            offset += 2;
        }

        if ((flags & HIL_FLAG_EXTENDED_FLAGS) != 0) {
            uint16_t simulatorFlags = (uint16_t)flags |
                                      ((uint16_t)p[offset] << 8);

            hilSetSimulatorFlags(simulatorFlags);
        } else {
            hilSetSimulatorFlags(flags);
        }
    }

    (void)mspFcSnapshotAttitude(&rollCdeg, &pitchCdeg, &yawCdeg, &attValid);
    if (attValid) {
        roll = (int16_t)fcDivS32By10(rollCdeg);
        pitch = (int16_t)fcDivS32By10(pitchCdeg);
        yaw = (int16_t)fcDivS32By10(yawCdeg);
    }
    /* bit7 must report an airplane: INAV-X-Plane-HITL disconnects with
     * "unsupported aircraft type" when it is clear (main.cpp:77-84). */
    status = (uint8_t)(0x80u /* airplane */ |
                      ((rcOutputIsArmed != NULL && rcOutputIsArmed()) ? 0x40u : 0u) |
                      ((feature(FEATURE_OSD) && osdLayouts != NULL) ? 0u : 0x20u) |
                      ((osdCharAt == NULL) ? 0x10u : 0u));

    /* iNav fc_msp.c:3906-3909 sends the stabilized mixer inputs, not the
     * attitude; the X-Plane plugin feeds them to its virtual receiver. */
    putU16(&reply[0], (uint16_t)simulatorInput(INPUT_STABILIZED_ROLL));
    /*
     * INPUT_STABILIZED_PITCH is already iNav positive-nose-down, exactly the
     * domain iNav sends at fc_msp.c:4085-4089; write it directly with no
     * inversion. The servo mixer and servoParams[].rate are not on this path.
     */
    putU16(&reply[2], (uint16_t)simulatorInput(INPUT_STABILIZED_PITCH));
    putU16(&reply[4], (uint16_t)simulatorInput(INPUT_STABILIZED_YAW));
    /*
     * iNav fc_msp.c:4083-4086 sends simulatorData.input[INPUT_STABILIZED_*],
     * i.e. the same -500..+500 stabilized mixer domain this tree uses, and
     * -500 when disarmed.  Do not map the throttle to 1000..2000 here.
     */
    putU16(&reply[6], (uint16_t)((rcOutputIsArmed != NULL && rcOutputIsArmed())
                                 ? simulatorInput(INPUT_STABILIZED_THROTTLE)
                                 : -500));
    /*
     * CUSTOM diagnostics over iNav's debug[8] transport.  Slot 7 keeps the
     * previous (outputMode << 8) | status word; 0..6 expose the Auto Tune
     * state, its accepted sample counts and the PIFF FF wire values so a HIL
     * session can be checked from the X-Plane "debug[8]" graph without CLI.
     */
    {
        uint32_t dbg[8] = { 0 };
        pidBank_t bank;

        dbg[0] = FLIGHT_MODE(AUTO_TUNE) ? 1u : 0u;
        if (autotuneUpdateCount != NULL) {
            dbg[1] = autotuneUpdateCount(0);
            dbg[2] = autotuneUpdateCount(1);
            dbg[3] = autotuneUpdateCount(2);
        }
        if (mspFcSnapshotPidBank(&bank)) {
            dbg[4] = pidGainToWire(bank.pid[PID_ROLL].FF);
            dbg[5] = pidGainToWire(bank.pid[PID_PITCH].FF);
            dbg[6] = pidGainToWire(bank.pid[PID_YAW].FF);
        }
        if (attValid) {
            debugWord |= 0x01u;
        }
        if (hilImuFresh()) {
            debugWord |= 0x02u;
        }
        if (failsafeIsActive != NULL && failsafeIsActive()) {
            debugWord |= 0x04u;
        }
        if (controlGetMode != NULL) {
            debugWord |= (uint32_t)controlGetMode() << 8;
        }
        dbg[7] = debugWord;
        s_simDebugIndex = (uint8_t)((s_simDebugIndex + 1u) & 7u);
        reply[8] = (uint8_t)(status | s_simDebugIndex);
        putU32(&reply[9], dbg[s_simDebugIndex]);
    }
    putU16(&reply[13], (uint16_t)roll);
    putU16(&reply[15], (uint16_t)pitch);
    putU16(&reply[17], (uint16_t)yaw);
    {
        int osdLen = writeSimulatorOsd(
            &reply[19], (int)(MSP_FC_SIMULATOR_REPLY_SIZE - 19));

        return 19 + osdLen;
    }
}

/* iNav fc_msp.c:689-691 writes gyroConfig()->looptime. */
static void writeLoopTime(uint8_t *reply)
{
    int32_t looptime = 0;

    (void)paramGet("looptime", &looptime);
    putU16(reply, (uint16_t)looptime);
}

static int handleSetLoopTime(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    int32_t applied;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 2) {
        return -1;
    }
    return paramSet("looptime", readLeU16(request->payload), &applied) ? 0 : -1;
}

/* iNav fc_msp.c:1465-1477 reports zero when no RTC answered rtcGet(). */
static void writeRtc(uint8_t *reply)
{
    putU32(&reply[0], 0u);
    putU16(&reply[4], 0u);
}

static int handleSetRtc(const mspPacket_t *request, uint8_t *reply,
                        int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == 6 ? 0 : -1;
}

/* iNav fc_msp.c:991-998 emits four raw debug words; none are wired here. */
static void writeDebugWords(uint8_t *reply)
{
    for (int i = 0; i < 4; ++i) {
        putU16(&reply[i * 2], 0u);
    }
}

/* iNav fc_msp.c:1521-1524: tz_offset (i16) then tz_automatic_dst (u8). */
static void writeTimeZone(uint8_t *reply)
{
    int32_t offset = 0;
    int32_t dst = 0;

    (void)paramGet("tz_offset", &offset);
    (void)paramGet("tz_automatic_dst", &dst);
    putU16(&reply[0], (uint16_t)(int16_t)offset);
    reply[2] = (uint8_t)dst;
}

static int handleSetTimeZone(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    int32_t applied;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 2 && request->dataSize != 3) {
        return -1;
    }
    if (!paramSet("tz_offset", (int16_t)readLeU16(request->payload), &applied)) {
        return -1;
    }
    if (request->dataSize == 3 &&
        !paramSet("tz_automatic_dst", request->payload[2], &applied)) {
        return -1;
    }
    return 0;
}

/*
 * iNav fc_msp.c:2580-2589 refuses while armed, otherwise resetEEPROM() +
 * writeEEPROM() + readEEPROM().  The reset order matches cmdDefaults() in
 * main/cli/console.c so PG blocks do not keep stale values.
 */
static int handleResetConf(const mspPacket_t *request, uint8_t *reply,
                           int replySize)
{
    (void)request;
    (void)reply;
    (void)replySize;
    if (rcOutputIsArmed != NULL && rcOutputIsArmed()) {
        return -1;
    }
    if (failsafeOnRxSuspend != NULL) {
        failsafeOnRxSuspend();
    }
    (void)paramDefaults();
    logicConditionsInit();
    ledConfigInit();
    mspLegacyConfigInit();
    portConfigInit();
    pgResetAll();
    {
        bool saved = storageSaveForce();

        if (failsafeOnRxResume != NULL) {
            failsafeOnRxResume();
        }
        return saved ? 0 : -1;
    }
}

/* iNav fc_msp.c:1856-1861: heading hold target; no navigation here. */
static int handleSetHead(const mspPacket_t *request, uint8_t *reply,
                         int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == 2 ? 0 : -1;
}

/*
 * MSP_SERVO_MIX_RULES (0xF1), iNav fc_msp.c:521-531: targetChannel,
 * inputSource, rate (u16), speed, then the two legacy bytes 0/100 and the
 * unused box byte.  The active profile is dumped; all 32 slots are emitted.
 */
static void writeServoMixRules(uint8_t *reply)
{
    uint8_t profile = mixerProfileIndex(0);

    for (uint8_t i = 0; i < MSP_FC_INAV_SERVO_MIXER_RULES; i++) {
        const servoMixer_t *rule = &mixerProfiles[profile].ServoMixers[i];
        uint8_t *entry = &reply[i * MSP_FC_SERVO_MIX_RULE_WIRE_SIZE];

        entry[0] = rule->targetChannel;
        entry[1] = rule->inputSource;
        putU16(&entry[2], (uint16_t)rule->rate);
        entry[4] = rule->speed;
        entry[5] = 0;
        entry[6] = 100;
        entry[7] = 0;
    }
}

/*
 * MSP_SET_SERVO_MIX_RULE (0xF2), iNav fc_msp.c:2229-2241: index, rule fields,
 * a u16 min/max pair and a box byte that iNav reads and ignores.
 */
static int handleSetServoMixRule(const mspPacket_t *request, uint8_t *reply,
                                 int replySize)
{
    servoMixer_t rule;
    const uint8_t *p = request->payload;
    uint8_t index;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 9) {
        return -1;
    }
    index = p[0];
    if (index >= MSP_FC_INAV_SERVO_MIXER_RULES) {
        return -1;
    }
    rule.targetChannel = p[1];
    rule.inputSource = p[2];
    rule.rate = (int16_t)readU16(&p[3]);
    rule.speed = p[5];
    rule.conditionId = -1;
    if (rule.targetChannel >= MAX_SUPPORTED_SERVOS ||
        rule.inputSource >= INPUT_SOURCE_COUNT ||
        rule.rate < -MIXER_WIRE_RATE_MAX || rule.rate > MIXER_WIRE_RATE_MAX) {
        return -1;
    }
    if (!servoMixerSet(index, &rule)) {
        return -1;
    }
    return 0;
}

/*
 * MSP_VOLTAGE_METER_CONFIG (0x38), iNav fc_msp.c:1022-1034.  iNav divides the
 * internal 0.01 V values by ten for the wire; the local parameters already use
 * 0.01 V units, so the same division produces the 0.1 V wire value.
 */
static void writeVoltageMeterConfig(uint8_t *reply)
{
    int32_t scale = 0;
    int32_t cellMin = 0;
    int32_t cellMax = 0;
    int32_t cellWarn = 0;

    (void)paramGet("vbat_scale", &scale);
    (void)paramGet("vbat_min_cell_voltage", &cellMin);
    (void)paramGet("vbat_max_cell_voltage", &cellMax);
    (void)paramGet("vbat_warning_cell_voltage", &cellWarn);
    reply[0] = (uint8_t)fcDivS32By10(scale);
    reply[1] = (uint8_t)fcDivS32By10(cellMin);
    reply[2] = (uint8_t)fcDivS32By10(cellMax);
    reply[3] = (uint8_t)fcDivS32By10(cellWarn);
}

/*
 * The next group has no counterpart subsystem in this firmware.  INAV answers
 * them unconditionally (only QSPI_BOOT_LOADER removes the case), so each one
 * keeps its wire size and reports zeros, which is the "not supported" value
 * the INAV protocol already uses for these blocks.
 */
static void writeSdCardSummary(uint8_t *reply)
{
    memset(reply, 0, 11);
}

static void writeBlackboxConfig(uint8_t *reply)
{
    memset(reply, 0, 4);
}

static void writeInavBlackboxConfig(uint8_t *reply)
{
    memset(reply, 0, 10);
}

static int sizeOsdConfig(const mspPacket_t *request)
{
    (void)request;
    return osdLayouts != NULL && osdLayouts() != NULL ? MSP_FC_OSD_CONFIG_SIZE
                                                      : 1;
}

static void writeOsdConfig(uint8_t *reply)
{
    osdLayoutsConfig_t *layouts;
    int n = 0;

    if (osdLayouts == NULL || (layouts = osdLayouts()) == NULL) {
        reply[0] = 0; /* OSD_DRIVER_NONE */
        return;
    }
    reply[n++] = 1; /* OSD_DRIVER_MAX7456 */
    reply[n++] = 0; /* video_system AUTO */
    reply[n++] = 0; /* units METRIC */
    reply[n++] = 0; /* rssi_alarm */
    for (int i = 0; i < 5; ++i) {
        putU16(&reply[n], 0u); /* capacity warning, time, alt, dist, neg alt */
        n += 2;
    }
    for (uint8_t item = 0; item < OSD_ITEM_COUNT; ++item) {
        putU16(&reply[n], layouts->item_pos[0][item]);
        n += 2;
    }
}

static int handleSetOsdConfig(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    osdLayoutsConfig_t *layouts;
    const uint8_t *p = request->payload;
    const int offset = 4 + 10;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_OSD_CONFIG_SIZE || osdLayouts == NULL ||
        (layouts = osdLayouts()) == NULL) {
        return -1;
    }
    for (uint8_t item = 0; item < OSD_ITEM_COUNT; ++item) {
        layouts->item_pos[0][item] = readU16(&p[offset + item * 2]);
    }
    return 0;
}

static int sizeOsdAlarms(const mspPacket_t *request)
{
    (void)request;
    return osdConfigGet != NULL ? MSP_FC_OSD_ALARMS_SIZE : -1;
}

static void writeOsdAlarms(uint8_t *reply)
{
    osdConfig_t *cfg = osdConfigGet();
    int n = 0;

    reply[n++] = cfg->rssi_alarm;
    putU16(&reply[n], cfg->time_alarm); n += 2;
    putU16(&reply[n], cfg->alt_alarm); n += 2;
    putU16(&reply[n], cfg->dist_alarm); n += 2;
    putU16(&reply[n], cfg->neg_alt_alarm); n += 2;
    putU16(&reply[n], (uint16_t)cfg->gforce_alarm_milli); n += 2;
    putU16(&reply[n], (uint16_t)cfg->gforce_axis_alarm_min_milli); n += 2;
    putU16(&reply[n], (uint16_t)cfg->gforce_axis_alarm_max_milli); n += 2;
    reply[n++] = cfg->current_alarm;
    putU16(&reply[n], (uint16_t)cfg->imu_temp_alarm_min); n += 2;
    putU16(&reply[n], (uint16_t)cfg->imu_temp_alarm_max); n += 2;
    putU16(&reply[n], (uint16_t)cfg->baro_temp_alarm_min); n += 2;
    putU16(&reply[n], (uint16_t)cfg->baro_temp_alarm_max); n += 2;
    putU16(&reply[n], cfg->adsb_distance_warning); n += 2;
    putU16(&reply[n], cfg->adsb_distance_alert); n += 2;
}

static int handleSetOsdAlarms(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    osdConfig_t *cfg;
    const uint8_t *p = request->payload;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_SET_OSD_ALARMS_SIZE ||
        osdConfigGet == NULL || (cfg = osdConfigGet()) == NULL) {
        return -1;
    }
    cfg->rssi_alarm = p[0];
    cfg->time_alarm = readU16(&p[1]);
    cfg->alt_alarm = readU16(&p[3]);
    cfg->dist_alarm = readU16(&p[5]);
    cfg->neg_alt_alarm = readU16(&p[7]);
    cfg->gforce_alarm_milli = (int16_t)readU16(&p[9]);
    cfg->gforce_axis_alarm_min_milli = (int16_t)readU16(&p[11]);
    cfg->gforce_axis_alarm_max_milli = (int16_t)readU16(&p[13]);
    cfg->current_alarm = p[15];
    cfg->imu_temp_alarm_min = (int16_t)readU16(&p[16]);
    cfg->imu_temp_alarm_max = (int16_t)readU16(&p[18]);
    cfg->baro_temp_alarm_min = (int16_t)readU16(&p[20]);
    cfg->baro_temp_alarm_max = (int16_t)readU16(&p[22]);
    return 0;
}

static int sizeOsdPreferences(const mspPacket_t *request)
{
    (void)request;
    return osdConfigGet != NULL ? MSP_FC_OSD_PREFERENCES_SIZE : -1;
}

static void writeOsdPreferences(uint8_t *reply)
{
    osdConfig_t *cfg = osdConfigGet();

    reply[0] = cfg->video_system;
    reply[1] = cfg->main_voltage_decimals;
    reply[2] = cfg->ahi_reverse_roll;
    reply[3] = cfg->crosshairs_style;
    reply[4] = cfg->left_sidebar_scroll;
    reply[5] = cfg->right_sidebar_scroll;
    reply[6] = cfg->sidebar_scroll_arrows;
    reply[7] = cfg->units;
    reply[8] = cfg->stats_energy_unit;
}

static int handleSetOsdPreferences(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    osdConfig_t *cfg;
    const uint8_t *p = request->payload;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_OSD_PREFERENCES_SIZE ||
        osdConfigGet == NULL || (cfg = osdConfigGet()) == NULL) {
        return -1;
    }
    cfg->video_system = p[0];
    cfg->main_voltage_decimals = p[1];
    cfg->ahi_reverse_roll = p[2];
    cfg->crosshairs_style = p[3];
    cfg->left_sidebar_scroll = p[4];
    cfg->right_sidebar_scroll = p[5];
    cfg->sidebar_scroll_arrows = p[6];
    cfg->units = p[7];
    cfg->stats_energy_unit = p[8];
    return 0;
}

static int handleOsdLayouts(const mspPacket_t *request, uint8_t *reply,
                            int replySize)
{
    osdLayoutsConfig_t *layouts;

    if (osdLayouts == NULL || (layouts = osdLayouts()) == NULL) {
        return -1;
    }
    if (request->dataSize == 0) {
        /* iNav fc_msp.c:3731-3735: an empty request returns the counts, not
         * the layouts; the client then asks per layout. */
        if (replySize < 2) {
            return -1;
        }
        reply[0] = OSD_LAYOUT_COUNT;
        reply[1] = OSD_ITEM_COUNT;
        return 2;
    }
    if (request->dataSize >= 3) {
        uint8_t layout = request->payload[0];
        uint16_t item = readU16(&request->payload[1]);

        if (layout >= OSD_LAYOUT_COUNT || item >= OSD_ITEM_COUNT ||
            replySize < 2) {
            return -1;
        }
        putU16(reply, layouts->item_pos[layout][item]);
        return 2;
    }
    if (request->dataSize >= 1) {
        uint8_t layout = request->payload[0];

        if (layout >= OSD_LAYOUT_COUNT ||
            replySize < OSD_ITEM_COUNT * 2) {
            return -1;
        }
        for (uint8_t item = 0; item < OSD_ITEM_COUNT; ++item) {
            putU16(&reply[item * 2], layouts->item_pos[layout][item]);
        }
        return OSD_ITEM_COUNT * 2;
    }
    return -1;
}

static int handleOsdSetLayoutItem(const mspPacket_t *request, uint8_t *reply,
                                  int replySize)
{
    osdLayoutsConfig_t *layouts;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 4 || osdLayouts == NULL ||
        (layouts = osdLayouts()) == NULL) {
        return -1;
    }
    if (request->payload[0] >= OSD_LAYOUT_COUNT ||
        request->payload[1] >= OSD_ITEM_COUNT) {
        return -1;
    }
    layouts->item_pos[request->payload[0]][request->payload[1]] =
        readU16(&request->payload[2]);
    /* iNav fc_msp.c:3153-3162 selects the layout the user just edited. */
    if (osdSetLayout != NULL) {
        osdSetLayout(request->payload[0]);
    }
    return 0;
}

static void writeNavPoshold(uint8_t *reply)
{
    memset(reply, 0, 13);
}

static void writeRthAndLandConfig(uint8_t *reply)
{
    memset(reply, 0, 21);
}

static void writeFwConfig(uint8_t *reply)
{
    memset(reply, 0, 12);
}

/* USE_GPS is off, so INAV emits no bytes for this command at all. */
static void writeNothing(uint8_t *reply)
{
    (void)reply;
}

/*
 * The SET counterparts below carry navigation configuration that this
 * firmware does not have.  INAV validates the payload length before touching
 * navConfig, so the same length check is kept and a valid request is ACKed
 * without storing anything.
 */
static int handleSetNavPoshold(const mspPacket_t *request, uint8_t *reply,
                               int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == 13 ? 0 : -1;
}

static int handleSetRthAndLandConfig(const mspPacket_t *request,
                                     uint8_t *reply, int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == 21 ? 0 : -1;
}

static int handleSetFwConfig(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == 12 ? 0 : -1;
}

/* USE_GPS is off: INAV wraps the whole body, so any length is accepted. */
static int handleSetPositionEstimation(const mspPacket_t *request,
                                       uint8_t *reply, int replySize)
{
    (void)request;
    (void)reply;
    (void)replySize;
    return 0;
}

/*
 * iNav calls resetFwAutolandApproach() from the MSP_SET_WP path
 * (fc_msp.c:2826-2837).  This firmware keeps the existing no-op side effect
 * for that call site (nav/fw_autoland.h now also declares the real function,
 * so the stand-in needs a distinct name).
 */
#ifndef USE_FW_AUTOLAND
static void mspResetFwAutolandApproach(int8_t approachIndex)
{
    (void)approachIndex;
}
#else
static void mspResetFwAutolandApproach(int8_t approachIndex)
{
    resetFwAutolandApproach(approachIndex);
}
#endif

/*
 * MSP_SET_WP (209), iNav fc_msp.c:2814-2845: the 21-byte payload is parsed in
 * order and handed to setWaypoint().  iNav rejects a normal mission write only
 * while the WP flight mode owns the list; an armed aircraft still uploads
 * (fc_msp.c:2814), so there is deliberately no armed guard here.  Numbers 0
 * and 255 are the GCS-assisted special cases (navigation/navigation.c:3679-
 * 3700) that waypointSet() rejects because this model has no GCS assist.
 */
static int handleSetWp(const mspPacket_t *request, uint8_t *reply,
                       int replySize)
{
    const uint8_t *payload = request->payload;
    waypoint_t wp;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 21 || waypointSet == NULL) {
        return -1;
    }

    wp.action = payload[1];
    wp.lat = (int32_t)readU32(&payload[2]);
    wp.lon = (int32_t)readU32(&payload[6]);
    wp.alt = (int32_t)readU32(&payload[10]);
    wp.p1 = readI16(&payload[14]);
    wp.p2 = readI16(&payload[16]);
    wp.p3 = readI16(&payload[18]);
    wp.flag = payload[20];
    if (!waypointSet(payload[0], &wp)) {
        return -1;
    }

#ifdef USE_FW_AUTOLAND
    {
        static uint8_t mmIdx;
        const uint8_t fwApproachStartIdx = 8;

        if (payload[0] == 0U) {
            mmIdx = 0;
        } else if (wp.flag == NAV_WP_FLAG_LAST) {
            mmIdx++;
        }
        mspResetFwAutolandApproach((int8_t)(fwApproachStartIdx + mmIdx));
    }
#else
    mspResetFwAutolandApproach(-1);
#endif
    return 0;
}

/*
 * MSP_WP_MISSION_LOAD (18) and MSP_WP_MISSION_SAVE (19), iNav fc_msp.c:3068-
 * 3080.  The payload is exactly one byte, the reserved mission id: it is read
 * (and ignored) and every other length is an error.  A false list result maps
 * to MSP_RESULT_ERROR.
 */
static int handleMissionLoad(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != 1 || loadNonVolatileWaypointList == NULL) {
        return -1;
    }
    return loadNonVolatileWaypointList(false) ? 0 : -1;
}

static int handleMissionSave(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != 1 || saveNonVolatileWaypointList == NULL) {
        return -1;
    }
    return saveNonVolatileWaypointList() ? 0 : -1;
}

static int handleSetRadarPos(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == 19 ? 0 : -1;
}

/* iNav fc_msp.c:3217-3231 returns ERROR when MR braking is compiled out. */
static int handleSetMcBraking(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    (void)request;
    (void)reply;
    (void)replySize;
    return -1;
}

/* iNav fc_msp.c:3419-3423 refuses the bind when the receiver is not serial. */
static int handleBetaflightBind(const mspPacket_t *request, uint8_t *reply,
                                int replySize)
{
    (void)request;
    (void)reply;
    (void)replySize;
    return -1;
}

/*
 * MSP_SET_SENSOR_ALIGNMENT (iNav fc_msp.c:2325-2341): the first two bytes
 * (gyro and accelerometer alignment) are read and ignored, the third is the
 * magnetometer alignment, the fourth is the optical-flow alignment.
 */
static int handleSetSensorAlignment(const mspPacket_t *request, uint8_t *reply,
                                    int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != 4 || sensorBusSetMagAlign == NULL) {
        return -1;
    }
    return sensorBusSetMagAlign(request->payload[2]) ? 0 : -1;
}

/* MSP_WP_GETINFO (20), iNav fc_msp.c:1447-1452. */
static void writeWpGetInfo(uint8_t *reply)
{
    reply[0] = 0;
    reply[1] = NAV_MAX_WAYPOINTS;
    reply[2] = (waypointListValid != NULL && waypointListValid()) ? 1U : 0U;
    reply[3] = waypointCount != NULL ? (uint8_t)waypointCount() : 0U;
}

static void writeTxInfo(uint8_t *reply)
{
    reply[0] = 0; /* no RSSI source configured */
    reply[1] = 0; /* no RTC date/time */
}

static int handleSetTxInfo(const mspPacket_t *request, uint8_t *reply,
                           int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize >= 1 ? 0 : -1;
}

static void writeOpticalFlow(uint8_t *reply)
{
    memset(reply, 0, 9);
}

static void writeAdsbVehicleList(uint8_t *reply)
{
    memset(reply, 0, 10);
}

/*
 * MSP2_INAV_SET_TIMER_OUTPUT_MODE (0x200F), iNav 8.0 fc_msp.c:4138-4147:
 * two payload bytes {timerId, outputMode} update the persisted config view;
 * disarmed mapping guard applies and the boot output plan changes on reboot.
 */
static int handleSetTimerOutputMode(const mspPacket_t *request, uint8_t *reply,
                                    int replySize)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    uint8_t timer;
    uint8_t mode;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 2u) {
        return -1;
    }
    timer = request->payload[0];
    mode = request->payload[1];
    if (timer >= outputModelVirtualTimerCount() ||
        !timerOutputModeIsValid((int32_t)mode)) {
        return -1;
    }
    return outputTimerModeSetConfig(timer, mode) ? 0 : -1;
#else
    (void)request;
    (void)reply;
    (void)replySize;
    return -1;
#endif
}

/* iNav fc_msp.c:1596-1607: timer id then the low byte of the usage flags. */
static int sizeOutputMappingExt(const mspPacket_t *request)
{
    (void)request;
    return (int)outputMappingCount() * 2;
}

static void writeOutputMappingExt(uint8_t *reply)
{
    outputMappingEntry_t entries[MSP_FC_OUTPUT_MAPPING_MAX_ENTRIES];
    uint8_t count = outputMappingFill(entries);

    for (uint8_t i = 0; i < count; i++) {
        uint8_t *entry = &reply[(size_t)i * 2];

        entry[0] = entries[i].timerId;
        entry[1] = (uint8_t)(entries[i].usageFlags & 0xFFu);
    }
}

/*
 * MSP_WP (118), iNav fc_msp.c:1802-1817 with the record source at
 * navigation/navigation.c:3614-3666.  The default record is action RTH and
 * flag LAST; waypoint 0 fills only lat/lon/alt (from the captured origin, in
 * centimetres), a mission point replaces the whole record, and every other
 * number keeps the default record.
 */
static int handleWaypoint(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    waypoint_t wp;
    uint8_t wpNo;
    int32_t latE7;
    int32_t lonE7;
    int32_t altMm;

    (void)replySize;
    if (request->dataSize < 1) {
        return -1;
    }

    wpNo = request->payload[0];
    memset(&wp, 0, sizeof(wp));
    wp.action = NAV_WP_ACTION_RTH;
    wp.flag = NAV_WP_FLAG_LAST;

    if (wpNo == 0U) {
        if (positionGetOrigin != NULL && positionGetOriginAlt != NULL &&
            positionGetOrigin(&latE7, &lonE7) &&
            positionGetOriginAlt(&altMm)) {
            wp.lat = latE7;
            wp.lon = lonE7;
            wp.alt = fcDivS32By10(altMm);
        }
    } else if (wpNo <= NAV_MAX_WAYPOINTS && waypointGet != NULL) {
        (void)waypointGet(wpNo, &wp);
    }

    reply[0] = wpNo;
    reply[1] = wp.action;
    putU32(&reply[2], (uint32_t)wp.lat);
    putU32(&reply[6], (uint32_t)wp.lon);
    putU32(&reply[10], (uint32_t)wp.alt);
    putU16(&reply[14], (uint16_t)wp.p1);
    putU16(&reply[16], (uint16_t)wp.p2);
    putU16(&reply[18], (uint16_t)wp.p3);
    reply[20] = wp.flag;
    return 21;
}

static int handleSetVoltageMeterConfig(const mspPacket_t *request,
                                       uint8_t *reply, int replySize)
{
    int32_t applied;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 4) {
        return -1;
    }
    if (!paramSet("vbat_scale", (int32_t)request->payload[0] * 10, &applied) ||
        !paramSet("vbat_min_cell_voltage",
                  (int32_t)request->payload[1] * 10, &applied) ||
        !paramSet("vbat_max_cell_voltage",
                  (int32_t)request->payload[2] * 10, &applied) ||
        !paramSet("vbat_warning_cell_voltage",
                  (int32_t)request->payload[3] * 10, &applied)) {
        return -1;
    }
    return 0;
}

static int handleSetRawRc(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    uint16_t frame[HIL_RC_CHANNELS];
    /* uint16 byte length / 2 is an exact right shift. */
    uint8_t count = (uint8_t)(request->dataSize >> 1);

    (void)reply;
    (void)replySize;
    if (count == 0 || count > HIL_RC_CHANNELS ||
        (request->dataSize & 1u) != 0) {
        return -1;
    }
    for (uint8_t i = 0; i < count; ++i) {
        frame[i] = readLeU16(&request->payload[i * 2]);
    }
    hilInjectRc(frame, count, platformMillis());
    return 0;
}

static int handleSensorConfigSet(const mspPacket_t *request, uint8_t *reply,
                                 int replySize)
{
    const uint8_t *payload = request->payload;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_SENSOR_CONFIG_SIZE ||
        !sensorConfigHardwareSupported(payload)) {
        return -1;
    }
    if (!setParameterValue("acc_hardware", payload[0]) ||
        !setParameterValue("baro_hardware", payload[1]) ||
        !setParameterValue("mag_hardware", payload[2]) ||
        !setParameterValue("pitot_hardware", payload[3]) ||
        !setParameterValue("rangefinder_hardware", payload[4]) ||
        !setParameterValue("opflow_hardware", payload[5])) {
        return -1;
    }
    return 0;
}

/*
 * MSP_CALIBRATION_DATA (14), 27 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1350-1388):
 *   u8 axis flags, 3 x i16 accel zero, 3 x u16 accel gain,
 *   3 x u16 mag zero, u16 opflow scale, 3 x u16 mag gain.
 *
 * Unit conversion: the wire accel zero is the raw MPU6050 count at the
 * configured +-16 g full scale, which is 2048 LSB/g.  calibResult_t stores the
 * same value as q15 normalised g (one LSB is 16/32768 g = 1/2048 g), so the
 * conversion is the identity.  The wire gain has unity 4096 and the project
 * gain has unity 32767, so the mapping is scale = round(wire * 32767 / 4096).
 *
 * The magnetometer zero and gain are raw sensor counts with iNav's 1024 gain
 * unity (fc_msp.c:1411-1416, compass.c:76); the accelerometer gain stays at
 * 4096.  The optical-flow scale has no source in this firmware and reads as
 * zero.
 */
static q15_t accelScaleFromWire(uint16_t wire)
{
    /* Round half away from zero via shift 12 (divisor 4096). */
    return (q15_t)fcDivRoundS32Pow2((int32_t)wire * CALIB_ACCEL_SCALE_UNITY,
                                    12);
}

_Static_assert(CALIB_ACCEL_SCALE_UNITY == 32767,
               "accelScaleToWire expects the 32767 q15 unity");
static uint16_t accelScaleToWire(q15_t scale)
{
    return (uint16_t)fcDivS32By32767(
        (int32_t)scale * MSP_FC_ACCEL_GAIN_UNITY +
        CALIB_ACCEL_SCALE_UNITY / 2);
}

static void writeCalibrationData(uint8_t *reply)
{
    const calibResult_t *result = calibGetResult();

    reply[0] = calibAccelFaceMask();
    for (int axis = 0; axis < 3; ++axis) {
        putU16(&reply[1 + axis * 2], (uint16_t)result->accelOffset[axis]);
    }
    for (int axis = 0; axis < 3; ++axis) {
        putU16(&reply[7 + axis * 2],
               accelScaleToWire(result->accelScale[axis]));
    }
    for (int axis = 0; axis < 3; ++axis) {
        /* Raw chip counts, exactly as persisted (uint16 cast of int16). */
        putU16(&reply[13 + axis * 2], (uint16_t)result->magZero[axis]);
    }
    putU16(&reply[19], 0);
    for (int axis = 0; axis < 3; ++axis) {
        /* Raw gain with iNav's 1024 unity (compass.c:76). */
        putU16(&reply[21 + axis * 2], (uint16_t)result->magGain[axis]);
    }
}

/*
 * MSP_SET_CALIBRATION_DATA (15), >= 18 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:2528-2560).  The request starts with the six
 * accel fields and carries no axis-flag byte.  From 18 bytes the magZero and
 * opflow regions are present; the Configurator save path sends 27 bytes and
 * adds the three iNav magGain fields at 20..25.  The Configurator save payload
 * is 26 bytes (the reply has an extra leading flags byte).  Lengths 18/20/22/24
 * update mag zero while preserving the persisted gain; 26/27 update both;
 * every other length is rejected.  The whole frame is validated before either
 * setter so a rejected request changes nothing and never saves.
 */
static int handleCalibrationDataSet(const mspPacket_t *request, uint8_t *reply,
                                    int replySize)
{
    static const char *const k_gainNames[3] = {
        "maggain_x", "maggain_y", "maggain_z",
    };
    const uint8_t *payload = request->payload;
    calibAccelCalibration_t trim;
    calibMagCalibration_t mag;
    uint16_t dataSize = request->dataSize;
    bool haveGain = (dataSize == 26 || dataSize == 27);

    (void)reply;
    (void)replySize;

    /*
     * iNav fc_msp.c:2525-2563 lengths: 18..24 carry accel + mag zero and may
     * carry the ignored opflow field; 26/27 also carry mag gain.  Every field
     * is validated before either setter so a rejected frame changes nothing.
     */
    if (dataSize < 18) {
        return -1;
    }
    if (dataSize > 18 && dataSize < 20) {
        return -1;
    }
    if (dataSize > 20 && dataSize < 22) {
        return -1;
    }
    if (dataSize > 22 && dataSize < 24) {
        return -1;
    }
    if (dataSize == 25 || dataSize > 27) {
        return -1;
    }

    for (int axis = 0; axis < 3; ++axis) {
        int32_t zero = readI16(&payload[axis * 2]);

        if (zero < -CALIB_ACCEL_OFFSET_LIMIT_Q15 ||
            zero > CALIB_ACCEL_OFFSET_LIMIT_Q15) {
            return -1;
        }
        trim.offset[axis] = (q15_t)zero;
    }

    for (int axis = 0; axis < 3; ++axis) {
        uint16_t wire = readU16(&payload[6 + axis * 2]);

        if (wire < 1 || wire > MSP_FC_ACCEL_GAIN_UNITY) {
            return -1;
        }
        trim.scale[axis] = accelScaleFromWire(wire);
    }

    for (int axis = 0; axis < 3; ++axis) {
        mag.zero[axis] = readI16(&payload[12 + axis * 2]);
    }
    if (haveGain) {
        for (int axis = 0; axis < 3; ++axis) {
            mag.gain[axis] = readI16(&payload[20 + axis * 2]);
            if (mag.gain[axis] < 1) {
                return -1;
            }
        }
    } else {
        /* Short forms never reset gain; read the persisted values back so the
         * whole-struct write preserves them. */
        for (int axis = 0; axis < 3; ++axis) {
            int32_t persisted = 0;

            if (!paramGet(k_gainNames[axis], &persisted)) {
                return -1;
            }
            if (persisted < 1 || persisted > INT16_MAX) {
                return -1;
            }
            mag.gain[axis] = (int16_t)persisted;
        }
    }

    if (!calibSetAccelCalibration(&trim)) {
        return -1;
    }
    if (!calibSetMagCalibration(&mag)) {
        return -1;
    }
    return 0;
}

/*
 * MSP_ACC_CALIBRATION (205)
 * (iNav fc_msp.c:2591-2596): armed -> MSP_RESULT_ERROR, otherwise call the
 * accel start path and ACK.  iNav never reads the payload and has no length
 * gate, so a request with any payload length still ACKs.  accStartCalibration()
 * returns void, so a start the state machine ignores (face undetectable, or a
 * completed calibration and a non-top-up pose) still ACKs; the Configurator
 * keeps polling MSP_CALIBRATION_DATA for the face bitmap.
 */
static int handleAccCalibration(const mspPacket_t *request, uint8_t *reply,
                                int replySize)
{
    (void)request;
    (void)reply;
    (void)replySize;
    if ((mspFcSnapshotArmingFlags() & MSP_FC_ARMING_FLAG_ARMED) != 0) {
        return -1;
    }
    (void)calibStart(CALIB_ACCEL);
    return 0;
}

/*
 * MSP_MAG_CALIBRATION (206)
 * (iNav fc_msp.c:2598-2602): armed -> MSP_RESULT_ERROR, otherwise set the
 * calibration flag and ACK.  The payload is never read and there is no length
 * gate, so the Configurator's one-byte timeout request and a two-byte request
 * both ACK.  A repeated request while a mag run is active re-arms the 30 s
 * window (compass.c:383-409).
 */
static int handleMagCalibration(const mspPacket_t *request, uint8_t *reply,
                                int replySize)
{
    (void)request;
    (void)reply;
    (void)replySize;
    if ((mspFcSnapshotArmingFlags() & MSP_FC_ARMING_FLAG_ARMED) != 0) {
        return -1;
    }
    (void)calibStart(CALIB_MAG);
    return 0;
}

/*
 * MSP_SET_REBOOT (68)
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1400-1406).  iNav asks the transport for a
 * reboot after the reply.  The handler only requests it: the empty ACK is
 * written first and the delayed reset service in fc_main.c performs the
 * actual reboot afterwards.
 */
static int handleReboot(const mspPacket_t *request, uint8_t *reply,
                        int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize > 1) {
        return -1;
    }
    s_rebootPending = true;
    return 0;
}

/*
 * MSP2_INAV_SET_RATE_PROFILE (0x2008), 15 bytes
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1899-1938).  Writes the active profile and
 * reloads the control-law copy, the role iNav gives its
 * currentControlRateProfile pointer.
 */
static int handleRateProfileSet(const mspPacket_t *request, uint8_t *reply,
                                int replySize)
{
    uint8_t index = systemConfig.current_profile_index;
    controlRateConfig_t *profile;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_RATE_PROFILE_SIZE ||
        index >= MAX_CONTROL_RATE_PROFILE_COUNT) {
        return -1;
    }
    profile = &controlRateProfiles[index];

    profile->throttle.rcMid8 = request->payload[0];
    profile->throttle.rcExpo8 = request->payload[1];
    profile->throttle.dynPID = request->payload[2];
    profile->throttle.pa_breakpoint = readU16(&request->payload[3]);
    profile->stabilized.rcExpo8 = request->payload[5];
    profile->stabilized.rcYawExpo8 = request->payload[6];
    for (uint8_t axis = 0; axis < 3; axis++) {
        uint8_t rate = request->payload[7 + axis];

        profile->stabilized.rates[axis] =
            (axis == 2)
                ? (uint8_t)mspClampU8(rate, MSP_FC_RATE_YAW_MIN,
                                      MSP_FC_RATE_YAW_MAX)
                : (uint8_t)mspClampU8(rate, MSP_FC_RATE_ROLL_PITCH_MIN,
                                      MSP_FC_RATE_ROLL_PITCH_MAX);
    }
    profile->manual.rcExpo8 = request->payload[10];
    profile->manual.rcYawExpo8 = request->payload[11];
    for (uint8_t axis = 0; axis < 3; axis++) {
        uint8_t rate = request->payload[12 + axis];

        profile->manual.rates[axis] =
            (axis == 2)
                ? (uint8_t)mspClampU8(rate, MSP_FC_RATE_YAW_MIN,
                                      MSP_FC_RATE_YAW_MAX)
                : (uint8_t)mspClampU8(rate, MSP_FC_RATE_ROLL_PITCH_MIN,
                                      MSP_FC_RATE_ROLL_PITCH_MAX);
    }

    setControlRateProfile(index);
    controlRateProfileParamsLoad(index);
    return 0;
}

/*
 * MSP2_INAV_EZ_TUNE (0x2070) / SET (0x2071), 11 bytes.
 * iNav 7.1.0-RC1 sends ten bytes (flight/ez_tune.h:29-39); current Configurator also
 * reads an eleventh "snappiness" byte, so the reply always carries the longer
 * form. No EZ-tune runtime engine exists here; the bytes are kept only for a
 * Configurator round-trip and are not applied to PID or filter state.
 */
static uint8_t s_ezTune[MSP_FC_EZ_TUNE_SIZE];

static void writeEzTune(uint8_t *reply)
{
    memcpy(reply, s_ezTune, MSP_FC_EZ_TUNE_SIZE);
}

static int handleEzTuneSet(const mspPacket_t *request, uint8_t *reply,
                           int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_EZ_TUNE_SIZE) {
        return -1;
    }
    memcpy(s_ezTune, request->payload, MSP_FC_EZ_TUNE_SIZE);
    return 0;
}

/*
 * LED page read commands.  The layouts are iNav's
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1070-1125): colours are 16 hsvColor_t,
 * MSP_LED_STRIP_CONFIG is the legacy uint32 view of all 128 slots,
 * MSP2_INAV_LED_STRIP_CONFIG_EX is the packed 5-byte ledConfig_t view, and
 * mode colours are 6 x 6 triples followed by 9 special triples.
 */
static void writeLedColors(uint8_t *reply)
{
    for (uint8_t i = 0; i < MSP_FC_LED_CONFIGURABLE_COLORS; i++) {
        const ledHsv_t *color = ledConfigColor(i);
        uint8_t *p = &reply[i * MSP_FC_LED_COLOR_SIZE];

        putU16(p, color != NULL ? color->h : 0);
        p[2] = color != NULL ? color->s : 0;
        p[3] = color != NULL ? color->v : 0;
    }
}

static void writeLedStripConfig(uint8_t *reply)
{
    for (uint16_t i = 0; i < MSP_FC_LED_MAX_STRIP_LENGTH; i++) {
        const ledConfig_t *config = ledConfigGet(i);

        putU32(&reply[i * MSP_FC_LED_CONFIG_SIZE],
               ledConfigEncodeLegacy(config));
    }
}

static void writeLedStripConfigEx(uint8_t *reply)
{
    for (uint16_t i = 0; i < MSP_FC_LED_MAX_STRIP_LENGTH; i++) {
        ledConfigEncodeEx(ledConfigGet(i),
                          &reply[i * MSP_FC_LED_CONFIG_EX_SIZE]);
    }
}

static void writeLedStripModeColor(uint8_t *reply)
{
    size_t offset = 0;

    for (uint8_t mode = 0; mode < MSP_FC_LED_MODE_COUNT; mode++) {
        for (uint8_t dir = 0; dir < MSP_FC_LED_DIRECTION_COUNT; dir++) {
            reply[offset++] = mode;
            reply[offset++] = dir;
            reply[offset++] = ledConfigModeColor(mode, dir);
        }
    }
    for (uint8_t i = 0; i < MSP_FC_LED_SPECIAL_COLOR_COUNT; i++) {
        reply[offset++] = MSP_FC_LED_SPECIAL_MODE;
        reply[offset++] = i;
        reply[offset++] = ledConfigSpecialColor(i);
    }
}

/*
 * MSP_SET_LED_COLORS (47): LED_CONFIGURABLE_COLOR_COUNT x 4 bytes
 * (fc_msp.c:2886-2896).  Any other length is an error.
 */
static int handleLedColorsSet(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_LED_COLORS_SIZE) {
        return -1;
    }

    for (uint8_t i = 0; i < MSP_FC_LED_CONFIGURABLE_COLORS; i++) {
        const uint8_t *p = &request->payload[i * MSP_FC_LED_COLOR_SIZE];
        ledHsv_t color;

        color.h = readU16(p);
        color.s = p[2];
        color.v = p[3];
        if (!ledConfigSetColor(i, &color)) {
            return -1;
        }
    }
    return 0;
}

/*
 * MSP_SET_LED_STRIP_CONFIG (49): one slot index plus the legacy uint32 config,
 * so 1 + 4 bytes (fc_msp.c:2898-2919).  iNav rejects an index at or above
 * LED_MAX_STRIP_LENGTH.
 */
static int handleLedStripConfigSet(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != 1 + MSP_FC_LED_CONFIG_SIZE ||
        request->payload[0] >= MSP_FC_LED_MAX_STRIP_LENGTH) {
        return -1;
    }

    ledConfig_t config;
    ledConfigDecodeLegacy(&config,
                          readU32(&request->payload[1]));
    return ledConfigSet(request->payload[0], &config) ? 0 : -1;
}

/*
 * MSP_SET_LED_STRIP_MODECOLOR (221): one {mode, direction, color} triple
 * (fc_msp.c:2933-2942).  ledConfigSetModeColor() applies the same bounds as
 * iNav setModeColor() (io/ledstrip.c:1042-1059).
 */
static int handleLedStripModeColorSet(const mspPacket_t *request,
                                      uint8_t *reply, int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != 3) {
        return -1;
    }
    return ledConfigSetModeColor(request->payload[0], request->payload[1],
                                 request->payload[2])
               ? 0
               : -1;
}

/*
 * MSP2_INAV_SET_LED_STRIP_CONFIG_EX (0x2049): one slot index plus iNav's packed
 * ledConfig_t, so 1 + 5 bytes (fc_msp.c:2920-2931).
 */
static int handleLedStripConfigExSet(const mspPacket_t *request, uint8_t *reply,
                                     int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != 1 + MSP_FC_LED_CONFIG_EX_SIZE ||
        request->payload[0] >= MSP_FC_LED_MAX_STRIP_LENGTH) {
        return -1;
    }

    ledConfig_t config;
    if (!ledConfigDecodeEx(&config, &request->payload[1])) {
        return -1;
    }
    return ledConfigSet(request->payload[0], &config) ? 0 : -1;
}


/*
 * Legacy v1 configuration views.  Every value comes from the persisted
 * mspLegacyConfig_t block; none of these handlers invent a constant.
 */
static const char s_pidNames[] =
    "ROLL;PITCH;YAW;ALT;Pos;PosR;NavR;LEVEL;MAG;VEL;";

static int sizePidNames(const mspPacket_t *request)
{
    (void)request;
    return (int)(sizeof(s_pidNames) - 1u);
}

static void writePidNames(uint8_t *reply)
{
    memcpy(reply, s_pidNames, sizeof(s_pidNames) - 1u);
}

static void writeMisc(uint8_t *reply)
{
    const mspLegacyConfig_t *c = mspLegacyConfigConst();
    int32_t maxThrottle = c->maxthrottle;
    int32_t minCommand = c->mincommand;

    (void)paramGet("max_throttle", &maxThrottle);
    (void)paramGet("min_command", &minCommand);

    putU16(&reply[0], c->midrc);
    putU16(&reply[2], c->minthrottle);
    putU16(&reply[4], (uint16_t)maxThrottle);
    putU16(&reply[6], (uint16_t)minCommand);
    putU16(&reply[8], c->failsafeThrottle);
    reply[10] = c->gpsType;
    reply[11] = c->gpsBaudrate;
    reply[12] = (uint8_t)c->gpsSbas;
    reply[13] = c->multiwiiCurrentOutput;
    reply[14] = c->rssiChannel;
    reply[15] = c->placeholder2;
    putU16(&reply[16], (uint16_t)c->magDeclination);
    reply[18] = c->vbatScale;
    reply[19] = c->vbatMinCellVoltage;
    reply[20] = c->vbatMaxCellVoltage;
    reply[21] = c->vbatWarningCellVoltage;
}

static int handleMiscSet(const mspPacket_t *request, uint8_t *reply,
                         int replySize)
{
    mspLegacyConfig_t *c = mspLegacyConfig();
    int32_t appliedMax = 0;
    int32_t appliedMin = 0;
    const char *reason = NULL;
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_MISC_SIZE) {
        return -1;
    }
    if (readU16(&request->payload[6]) >= readU16(&request->payload[4])) {
        return -1;
    }
    if (!paramSetChecked("max_throttle", (int32_t)readU16(&request->payload[4]),
                         &appliedMax, &reason) ||
        !paramSetChecked("min_command", (int32_t)readU16(&request->payload[6]),
                         &appliedMin, &reason)) {
        return -1;
    }
    c->midrc = readU16(&request->payload[0]);
    c->minthrottle = readU16(&request->payload[2]);
    c->maxthrottle = (uint16_t)appliedMax;
    c->mincommand = (uint16_t)appliedMin;
    c->failsafeThrottle = readU16(&request->payload[8]);
    c->gpsType = request->payload[10];
    c->gpsBaudrate = request->payload[11];
    c->gpsSbas = (int8_t)request->payload[12];
    c->multiwiiCurrentOutput = request->payload[13];
    c->rssiChannel = request->payload[14];
    c->placeholder2 = request->payload[15];
    c->magDeclination = (int16_t)readU16(&request->payload[16]);
    c->vbatScale = request->payload[18];
    c->vbatMinCellVoltage = request->payload[19];
    c->vbatMaxCellVoltage = request->payload[20];
    c->vbatWarningCellVoltage = request->payload[21];
    return 0;
}

static void write3d(uint8_t *reply)
{
    putU16(&reply[0], reversibleMotorsConfig.deadband_low);
    putU16(&reply[2], reversibleMotorsConfig.deadband_high);
    putU16(&reply[4], reversibleMotorsConfig.neutral);
}

static int handle3dSet(const mspPacket_t *request, uint8_t *reply,
                       int replySize)
{
    mspLegacyConfig_t *c = mspLegacyConfig();
    int32_t low;
    int32_t high;
    int32_t neutral;
    int32_t appliedLow;
    int32_t appliedHigh;
    int32_t appliedNeutral;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_3D_SIZE) {
        return -1;
    }
    low = (int32_t)readU16(&request->payload[0]);
    high = (int32_t)readU16(&request->payload[2]);
    neutral = (int32_t)readU16(&request->payload[4]);
    appliedLow = low;
    appliedHigh = high;
    appliedNeutral = neutral;
    if (!paramSet("3d_deadband_low", low, &appliedLow) ||
        !paramSet("3d_deadband_high", high, &appliedHigh) ||
        !paramSet("3d_neutral", neutral, &appliedNeutral)) {
        return -1;
    }
    c->deadbandLow = (uint16_t)appliedLow;
    c->deadbandHigh = (uint16_t)appliedHigh;
    c->neutral = (uint16_t)appliedNeutral;
    return 0;
}

static void writeRcDeadband(uint8_t *reply)
{
    const mspLegacyConfig_t *c = mspLegacyConfigConst();

    reply[0] = c->rcDeadband;
    reply[1] = c->yawDeadband;
    reply[2] = c->altHoldDeadband;
    putU16(&reply[3], rcControlsConfig.mid_throttle_deadband);
}

static int handleRcDeadbandSet(const mspPacket_t *request, uint8_t *reply,
                               int replySize)
{
    mspLegacyConfig_t *c = mspLegacyConfig();
    int32_t midThrottle;
    int32_t appliedMid;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_RC_DEADBAND_SIZE) {
        return -1;
    }
    midThrottle = (int32_t)readU16(&request->payload[3]);
    appliedMid = midThrottle;
    if (!paramSet("3d_deadband_throttle", midThrottle, &appliedMid)) {
        return -1;
    }
    c->rcDeadband = request->payload[0];
    c->yawDeadband = request->payload[1];
    c->altHoldDeadband = request->payload[2];
    c->midThrottleDeadband = (uint16_t)appliedMid;
    return 0;
}

static void writeInavPid(uint8_t *reply)
{
    const mspLegacyConfig_t *c = mspLegacyConfigConst();
    reply[0] = c->asynchronousMode;
    putU16(&reply[1], c->accelerometerTaskFrequency);
    putU16(&reply[3], c->attitudeTaskFrequency);
    reply[5] = c->magHoldRateLimit;
    reply[6] = c->magHoldErrorLpfFrequency;
    putU16(&reply[7], c->yawJumpPreventionLimit);
    reply[9] = c->gyroscopeLpf;
    reply[10] = c->accSoftLpfHz;
    memset(&reply[11], 0, 4);
}

static int handleInavPidSet(const mspPacket_t *request, uint8_t *reply,
                            int replySize)
{
    mspLegacyConfig_t *c = mspLegacyConfig();
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_INAV_PID_SIZE) {
        return -1;
    }
    c->asynchronousMode = request->payload[0];
    c->accelerometerTaskFrequency = readU16(&request->payload[1]);
    c->attitudeTaskFrequency = readU16(&request->payload[3]);
    c->magHoldRateLimit = request->payload[5];
    c->magHoldErrorLpfFrequency = request->payload[6];
    c->yawJumpPreventionLimit = readU16(&request->payload[7]);
    c->gyroscopeLpf = request->payload[9];
    c->accSoftLpfHz = request->payload[10];
    return 0;
}

static void writePidAdvanced(uint8_t *reply)
{
    const mspLegacyConfig_t *c = mspLegacyConfigConst();
    putU16(&reply[0], c->rollPitchItermIgnoreRate);
    putU16(&reply[2], c->yawItermIgnoreRate);
    putU16(&reply[4], c->yawPLimit);
    reply[6] = c->deltaMethod;
    reply[7] = c->vbatPidCompensation;
    reply[8] = c->setpointRelaxRatio;
    reply[9] = c->dtermSetpointWeight;
    putU16(&reply[10], c->pidSumLimit);
    reply[12] = c->itermThrottleGain;
    putU16(&reply[13], c->axisAccelerationLimitRollPitch);
    putU16(&reply[15], c->axisAccelerationLimitYaw);
}

static int handlePidAdvancedSet(const mspPacket_t *request, uint8_t *reply,
                                int replySize)
{
    mspLegacyConfig_t *c = mspLegacyConfig();
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_PID_ADVANCED_SIZE) {
        return -1;
    }
    c->rollPitchItermIgnoreRate = readU16(&request->payload[0]);
    c->yawItermIgnoreRate = readU16(&request->payload[2]);
    c->yawPLimit = readU16(&request->payload[4]);
    c->deltaMethod = request->payload[6];
    c->vbatPidCompensation = request->payload[7];
    c->setpointRelaxRatio = request->payload[8];
    c->dtermSetpointWeight = request->payload[9];
    c->pidSumLimit = readU16(&request->payload[10]);
    c->itermThrottleGain = request->payload[12];
    c->axisAccelerationLimitRollPitch = readU16(&request->payload[13]);
    c->axisAccelerationLimitYaw = readU16(&request->payload[15]);
    return 0;
}

static void writeFilterConfig(uint8_t *reply)
{
    const mspLegacyConfig_t *c = mspLegacyConfigConst();
    reply[0] = c->gyroSoftLpfHz;
    putU16(&reply[1], c->dtermLpfHz);
    putU16(&reply[3], c->yawLpfHz);
    putU16(&reply[5], c->gyroNotchHz1);
    putU16(&reply[7], c->gyroNotchCutoff1);
    putU16(&reply[9], c->dtermNotchHz);
    putU16(&reply[11], c->dtermNotchCutoff);
    putU16(&reply[13], c->gyroNotchHz2);
    putU16(&reply[15], c->gyroNotchCutoff2);
    putU16(&reply[17], c->accNotchHz);
    putU16(&reply[19], c->accNotchCutoff);
    putU16(&reply[21], c->gyroStage2LowpassHz);
}

static int handleFilterConfigSet(const mspPacket_t *request, uint8_t *reply,
                                 int replySize)
{
    mspLegacyConfig_t *c = mspLegacyConfig();
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_FILTER_CONFIG_SIZE) {
        return -1;
    }
    c->gyroSoftLpfHz = request->payload[0];
    c->dtermLpfHz = readU16(&request->payload[1]);
    c->yawLpfHz = readU16(&request->payload[3]);
    c->gyroNotchHz1 = readU16(&request->payload[5]);
    c->gyroNotchCutoff1 = readU16(&request->payload[7]);
    c->dtermNotchHz = readU16(&request->payload[9]);
    c->dtermNotchCutoff = readU16(&request->payload[11]);
    c->gyroNotchHz2 = readU16(&request->payload[13]);
    c->gyroNotchCutoff2 = readU16(&request->payload[15]);
    c->accNotchHz = readU16(&request->payload[17]);
    c->accNotchCutoff = readU16(&request->payload[19]);
    c->gyroStage2LowpassHz = readU16(&request->payload[21]);
    return 0;
}

/*
 * MSP_RC_TUNING (111), 11 bytes (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:681-692).
 * Byte 0 is iNav's retired rcRate8 and always reads 100; the rest projects the
 * active control-rate profile.
 */
static void writeRcTuning(uint8_t *reply)
{
    const controlRateConfig_t *profile = controlRateProfileActive();

    reply[0] = 100;
    reply[1] = profile->stabilized.rcExpo8;
    reply[2] = profile->stabilized.rates[0];
    reply[3] = profile->stabilized.rates[1];
    reply[4] = profile->stabilized.rates[2];
    reply[5] = profile->throttle.dynPID;
    reply[6] = profile->throttle.rcMid8;
    reply[7] = profile->throttle.rcExpo8;
    putU16(&reply[8], profile->throttle.pa_breakpoint);
    reply[10] = profile->stabilized.rcYawExpo8;
}

static int handleRcTuningSet(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    uint8_t index = systemConfig.current_profile_index;
    controlRateConfig_t *profile;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_RC_TUNING_SIZE ||
        index >= MAX_CONTROL_RATE_PROFILE_COUNT) {
        return -1;
    }
    profile = &controlRateProfiles[index];

    /* request->payload[0] is rcRate8: retired in iNav 7.1.0-RC1, ignored by design. */
    profile->stabilized.rcExpo8 = request->payload[1];
    for (uint8_t axis = 0; axis < 3; axis++) {
        uint8_t rate = request->payload[2 + axis];

        profile->stabilized.rates[axis] =
            (axis == 2)
                ? (uint8_t)mspClampU8(rate, MSP_FC_RATE_YAW_MIN,
                                      MSP_FC_RATE_YAW_MAX)
                : (uint8_t)mspClampU8(rate, MSP_FC_RATE_ROLL_PITCH_MIN,
                                      MSP_FC_RATE_ROLL_PITCH_MAX);
    }
    profile->throttle.dynPID = request->payload[5];
    profile->throttle.rcMid8 = request->payload[6];
    profile->throttle.rcExpo8 = request->payload[7];
    profile->throttle.pa_breakpoint = readU16(&request->payload[8]);
    profile->stabilized.rcYawExpo8 = request->payload[10];

    setControlRateProfile(index);
    controlRateProfileParamsLoad(index);
    return 0;
}

static void writeAdjustmentRanges(uint8_t *reply)
{
    for (uint8_t i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
        uint8_t *p = &reply[i * 6u];
        p[0] = adjustmentRanges[i].adjustmentConfigIndex;
        p[1] = adjustmentRanges[i].auxChannelIndex;
        p[2] = adjustmentRanges[i].range_startStep;
        p[3] = adjustmentRanges[i].range_endStep;
        p[4] = adjustmentRanges[i].adjustmentFunction;
        p[5] = adjustmentRanges[i].auxSwitchChannelIndex;
    }
}

static int handleAdjustmentRangeSet(const mspPacket_t *request, uint8_t *reply,
                                    int replySize)
{
    uint8_t index;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 7) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MAX_ADJUSTMENT_RANGE_COUNT) {
        return -1;
    }
    adjustmentRanges[index].adjustmentConfigIndex = request->payload[1];
    adjustmentRanges[index].auxChannelIndex = request->payload[2];
    adjustmentRanges[index].range_startStep = request->payload[3];
    adjustmentRanges[index].range_endStep = request->payload[4];
    adjustmentRanges[index].adjustmentFunction = request->payload[5];
    adjustmentRanges[index].auxSwitchChannelIndex = request->payload[6];
    return 0;
}

static void writeGvarStatus(uint8_t *reply)
{
    const mspLegacyConfig_t *c = mspLegacyConfigConst();
    for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; i++) {
        putU32(&reply[i * 4u], (uint32_t)c->globalVariables[i]);
    }
}

static void writeProgrammingPid(uint8_t *reply)
{
    const mspLegacyConfig_t *c = mspLegacyConfigConst();
    for (uint8_t i = 0; i < MSP_LEGACY_PROGRAMMING_PID_COUNT; i++) {
        const mspLegacyProgrammingPid_t *p = &c->programmingPids[i];
        uint8_t *o = &reply[i * MSP_LEGACY_PROGRAMMING_PID_SIZE];
        o[0] = (uint8_t)p->enabled;
        o[1] = (uint8_t)p->setpointType;
        putU32(&o[2], (uint32_t)p->setpointValue);
        o[6] = (uint8_t)p->measurementType;
        putU32(&o[7], (uint32_t)p->measurementValue);
        putU16(&o[11], (uint16_t)p->gainP);
        putU16(&o[13], (uint16_t)p->gainI);
        putU16(&o[15], (uint16_t)p->gainD);
        putU16(&o[17], (uint16_t)p->gainFF);
    }
}

static int handleProgrammingPidSet(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    mspLegacyConfig_t *c = mspLegacyConfig();
    mspLegacyProgrammingPid_t *p;
    uint8_t index;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 1 + MSP_LEGACY_PROGRAMMING_PID_SIZE) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MSP_LEGACY_PROGRAMMING_PID_COUNT) {
        return -1;
    }
    p = &c->programmingPids[index];
    p->enabled = (int8_t)request->payload[1];
    p->setpointType = (int8_t)request->payload[2];
    p->setpointValue = (int32_t)readU32(&request->payload[3]);
    p->measurementType = (int8_t)request->payload[7];
    p->measurementValue = (int32_t)readU32(&request->payload[8]);
    p->gainP = (int16_t)readU16(&request->payload[12]);
    p->gainI = (int16_t)readU16(&request->payload[14]);
    p->gainD = (int16_t)readU16(&request->payload[16]);
    p->gainFF = (int16_t)readU16(&request->payload[18]);
    return 0;
}

static void writeProgrammingPidStatus(uint8_t *reply)
{
    memset(reply, 0, MSP_FC_PROGRAMMING_PID_STATUS_SIZE);
}

static void writeSonar(uint8_t *reply)
{
    putU32(reply, 0);
}

static void writeTemperatures(uint8_t *reply)
{
    memset(reply, 0, MSP_FC_TEMPERATURES_SIZE);
}

static int sizeLogicConditions(const mspPacket_t *request)
{
    (void)request;
    return (int)logicConditionsCount() * (int)LOGIC_CONDITION_WIRE_SIZE;
}

static void writeLogicConditions(uint8_t *reply)
{
    for (uint8_t i = 0; i < logicConditionsCount(); i++) {
        logicCondition_t condition;

        if (logicConditionsGet(i, &condition)) {
            (void)logicConditionSerialize(
                &condition, &reply[i * LOGIC_CONDITION_WIRE_SIZE],
                LOGIC_CONDITION_WIRE_SIZE);
        }
    }
}

/*
 * MSP2_INAV_SERVO_CONFIG (0x2200), iNav 8.0 fc_msp.c:513-520: seven bytes per
 * logical servo (min, max, middle as u16, rate as u8).  servoParams[] is the
 * same array the mixer scales through, so a read-back matches what the mixer
 * uses.  MSP2_INAV_SET_SERVO_CONFIG (0x2201) prefixes those seven bytes with
 * the servo index and rejects an out-of-range index exactly as iNav does.
 */
static int sizeInavServoConfig(const mspPacket_t *request)
{
    (void)request;
    return (int)MSP_FC_SERVO_COUNT * MSP_FC_INAV_SERVO_CONFIG_SIZE;
}

static void writeInavServoConfig(uint8_t *reply)
{
    for (uint8_t i = 0; i < MSP_FC_SERVO_COUNT; i++) {
        uint8_t *entry = &reply[(size_t)i * MSP_FC_INAV_SERVO_CONFIG_SIZE];

        putU16(&entry[0], (uint16_t)servoParams[i].min);
        putU16(&entry[2], (uint16_t)servoParams[i].max);
        putU16(&entry[4], (uint16_t)servoParams[i].middle);
        entry[6] = (uint8_t)servoParams[i].rate;
    }
}

static int handleInavServoConfigSet(const mspPacket_t *request, uint8_t *reply,
                                    int replySize)
{
    uint8_t index;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 1u + MSP_FC_INAV_SERVO_CONFIG_SIZE) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MSP_FC_SERVO_COUNT) {
        return -1;
    }
    servoParams[index].min = (int16_t)readU16(&request->payload[1]);
    servoParams[index].max = (int16_t)readU16(&request->payload[3]);
    servoParams[index].middle = (int16_t)readU16(&request->payload[5]);
    servoParams[index].rate = (int8_t)request->payload[7];
    return 0;
}

/*
 * MSP2_INAV_RATE_DYNAMICS (0x2060) / MSP2_INAV_SET_RATE_DYNAMICS (0x2061),
 * iNav 8.0 fc_msp.c:1718-1738: six u8 bytes off the control-rate profile.
 * controlRateDynamicsStore() clamps to the iNav ranges, updates the PG 12 copy,
 * refreshes the live control law and mirrors the new values into the CLI
 * parameters, so set/get/dump and MSP read the same numbers.
 */
static void writeInavRateDynamics(uint8_t *reply)
{
    uint8_t values[MSP_FC_RATE_DYNAMICS_SIZE];

    controlRateDynamicsLoad(values);
    memcpy(reply, values, sizeof(values));
}

static int handleInavRateDynamicsSet(const mspPacket_t *request, uint8_t *reply,
                                     int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_RATE_DYNAMICS_SIZE) {
        return -1;
    }
    controlRateDynamicsStore(request->payload);
    return 0;
}

/*
 * MSP_GPSSTATISTICS (166), iNav 8.0 fc_msp.c:943-951: lastMessageDt u16,
 * errors u32, timeouts u32, packetCount u32, hdop/eph/epv u16.  Counters come
 * from the GNSS solution; targets that do not link it report zeros.
 */
static int handleNameRead(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    int len = 0;

    (void)request;
    /* iNav 8.0 fc_msp.c:1512-1518 streams craftName bytes up to the NUL. */
    while (len < MAX_NAME_LENGTH && systemConfig.craftName[len] != '\0') {
        ++len;
    }
    if (len > replySize) {
        len = replySize;
    }
    memcpy(reply, systemConfig.craftName, (size_t)len);
    return len;
}

static void writeGpsStatistics(uint8_t *reply)
{
    gnssStats_t stats;
    gnssFix_t fix;
    bool haveFix = gnssGetFix != NULL && gnssGetFix(&fix);

    if (gnssStatsSnapshot != NULL) {
        stats = gnssStatsSnapshot();
    } else {
        memset(&stats, 0, sizeof(stats));
    }
    memset(reply, 0, MSP_FC_GPS_STATISTICS_SIZE);
    putU16(&reply[0], stats.lastMessageDt);
    putU32(&reply[2], stats.errors);
    putU32(&reply[6], stats.timeouts);
    putU32(&reply[10], stats.packetCount);
    if (haveFix) {
        putU16(&reply[14], fix.hdop);
        putU16(&reply[16], fix.ephCm);
        putU16(&reply[18], fix.epvCm);
    }
}

/* MSP_GPSSVINFO (164), iNav 8.0 fc_msp.c:939-941: one stub channel. */
static void writeGpsSvinfo(uint8_t *reply)
{
    gnssFix_t fix;
    uint8_t hdop = 0U;

    memset(reply, 0, MSP_FC_GPSSVINFO_SIZE);
    reply[0] = 1U;
    if (gnssGetFix != NULL && gnssGetFix(&fix)) {
        hdop = (uint8_t)fcDivS32By100((int32_t)fix.hdop);
    }
    reply[3] = hdop;
    reply[4] = hdop;
}

/*
 * MSP_SET_MOTOR (214), iNav 8.0 fc_msp.c:2089-2099: eight u16 values written to
 * motor_disarmed[].  This target exposes motor slots through the same array the
 * disarmed override uses, so a test value reaches the output layer.
 */
static int handleSetMotor(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_SET_MOTOR_COUNT * 2u) {
        return -1;
    }
    for (uint8_t i = 0; i < MSP_FC_SET_MOTOR_COUNT; i++) {
        int32_t *slot = motorDisarmedMutable(i);

        if (slot != NULL) {
            *slot = (int32_t)(int16_t)readU16(&request->payload[i * 2u]);
        }
    }
    return 0;
}

/*
 * MSP_SET_RESET_CURR_PID (219), iNav 8.0 fc_msp.c:2213: reset the active PID
 * profile to the compiled defaults, leaving the other profiles untouched.
 */
static int handleResetCurrPid(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    (void)request;
    (void)reply;
    (void)replySize;
    controlResetPidProfile();
    return 0;
}

/*
 * MSP2_INAV_DEBUG (0x2019), iNav 8.0 fc_msp.c:1000-1005: eight u32 debug
 * slots.  No subsystem in this tree publishes debug values, so the slots stay
 * zero while the length stays compatible with the 8.0 sensors graph.
 */
static void writeDebug(uint8_t *reply)
{
    memset(reply, 0, MSP_FC_DEBUG_SIZE);
}

typedef int (*mspFcSizeFn)(const mspPacket_t *request);
typedef int (*mspFcRequestFn)(const mspPacket_t *request, uint8_t *reply,
                              int replySize);
typedef void (*mspFcFillFn)(uint8_t *reply);

typedef struct {
    uint16_t cmd;
    const char *name;
    int16_t fixedSize;          /* payload length, or MSP_FC_SIZE_DYNAMIC */
    mspFcSizeFn sizeFn;         /* used when fixedSize is dynamic */
    mspFcFillFn fillFn;         /* request-independent payload writer */
    mspFcRequestFn requestFn;   /* request-aware writer, owns its size check */
} mspFcCommand_t;

static int sizeModeRanges(const mspPacket_t *request)
{
    (void)request;
    return MAX_MODE_ACTIVATION_CONDITION_COUNT * 4;
}

static int sizeServo(const mspPacket_t *request)
{
    (void)request;
    return (int)MSP_FC_MAX_SERVO_CHANNELS * 2;
}

static int sizeServoConfigurations(const mspPacket_t *request)
{
    (void)request;
    return (int)mspFcServoCount() * MSP_FC_SERVO_CONFIG_SIZE;
}

static int sizeBoxNames(const mspPacket_t *request)
{
    (void)request;
    return boxNamesLength();
}

static int sizeBoxIds(const mspPacket_t *request)
{
    (void)request;
    return rcModesActiveBoxCount();
}

static int sizeBoardInfo(const mspPacket_t *request)
{
    (void)request;
    return boardInfoLength();
}

static int sizePidBank(const mspPacket_t *request)
{
    (void)request;
    return (int)PID_ITEM_COUNT * MSP2_PID_TERM_COUNT;
}

/* One row per command: ids, human-readable name, length and payload writer. */
static const mspFcCommand_t s_commands[] = {
    {MSP_FC_API_VERSION, "MSP_API_VERSION", 3, NULL, writeApiVersion, NULL},
    {MSP_FC_VARIANT, "MSP_FC_VARIANT", 4, NULL, writeVariant, NULL},
    {MSP_FC_VERSION, "MSP_FC_VERSION", 3, NULL, writeFcVersion, NULL},
    {MSP_FC_BOARD_INFO, "MSP_BOARD_INFO", MSP_FC_SIZE_DYNAMIC, sizeBoardInfo,
     writeBoardInfo, NULL},
    {MSP_FC_BUILD_INFO, "MSP_BUILD_INFO", MSP_FC_BUILD_INFO_SIZE, NULL,
     writeBuildInfo, NULL},
    {MSP_FC_NAME, "MSP_NAME", 0, NULL, NULL, handleNameRead},
    {MSP_FC_SET_NAME, "MSP_SET_NAME", 0, NULL, NULL, handleSetName},
    {MSP_FC_DATAFLASH_SUMMARY, "MSP_DATAFLASH_SUMMARY",
     MSP_FC_DATAFLASH_SUMMARY_SIZE, NULL, writeDataflashSummary, NULL},
    {MSP_FC_MODE_RANGES, "MSP_MODE_RANGES", MSP_FC_SIZE_DYNAMIC,
     sizeModeRanges, writeModeRanges, NULL},
    {MSP_FC_SET_MODE_RANGE, "MSP_SET_MODE_RANGE", 0, NULL, NULL,
     handleModeRangeSet},
    {MSP_FC_FEATURE, "MSP_FEATURE", 4, NULL, writeFeature, NULL},
    {MSP_FC_SET_FEATURE, "MSP_SET_FEATURE", 0, NULL, NULL, handleSetFeature},
    {MSP_FC_BOARD_ALIGNMENT, "MSP_BOARD_ALIGNMENT", MSP_FC_BOARD_ALIGNMENT_SIZE,
     NULL, writeBoardAlignment, NULL},
    {MSP_FC_SET_BOARD_ALIGNMENT, "MSP_SET_BOARD_ALIGNMENT", 0, NULL, NULL,
     handleBoardAlignmentSet},
    {MSP_FC_VTX_CONFIG, "MSP_VTX_CONFIG", MSP_FC_VTX_CONFIG_SIZE, NULL,
     writeVtxConfig, NULL},
    {MSP_FC_LED_COLORS, "MSP_LED_COLORS", MSP_FC_LED_COLORS_SIZE, NULL,
     writeLedColors, NULL},
    {MSP_FC_SET_LED_COLORS, "MSP_SET_LED_COLORS", 0, NULL, NULL,
     handleLedColorsSet},
    {MSP_FC_LED_STRIP_CONFIG, "MSP_LED_STRIP_CONFIG", MSP_FC_LED_STRIP_CONFIG_SIZE,
     NULL, writeLedStripConfig, NULL},
    {MSP_FC_SET_LED_STRIP_CONFIG, "MSP_SET_LED_STRIP_CONFIG", 0, NULL, NULL,
     handleLedStripConfigSet},
    {MSP_FC_LED_STRIP_MODECOLOR, "MSP_LED_STRIP_MODECOLOR",
     MSP_FC_LED_STRIP_MODECOLOR_SIZE, NULL, writeLedStripModeColor, NULL},
    {MSP_FC_SET_LED_STRIP_MODECOLOR, "MSP_SET_LED_STRIP_MODECOLOR", 0, NULL,
     NULL, handleLedStripModeColorSet},
    {MSP2_INAV_LED_STRIP_CONFIG_EX, "MSP2_INAV_LED_STRIP_CONFIG_EX",
     MSP_FC_LED_STRIP_CONFIG_EX_SIZE, NULL, writeLedStripConfigEx, NULL},
    {MSP2_INAV_SET_LED_STRIP_CONFIG_EX, "MSP2_INAV_SET_LED_STRIP_CONFIG_EX", 0,
     NULL, NULL, handleLedStripConfigExSet},
    {MSP_FC_ADVANCED_CONFIG, "MSP_ADVANCED_CONFIG", MSP_FC_ADVANCED_CONFIG_SIZE,
     NULL, writeAdvancedConfig, NULL},
    {MSP_FC_SET_ADVANCED_CONFIG, "MSP_SET_ADVANCED_CONFIG", 0, NULL, NULL,
     handleAdvancedConfigSet},
    {MSP_FC_SET_VTX_CONFIG, "MSP_SET_VTX_CONFIG", 0, NULL, NULL,
     handleVtxConfigSet},
    {MSP_FC_ACC_TRIM, "MSP_ACC_TRIM", 4, NULL, writeAccTrim, NULL},
    {MSP_FC_SET_ACC_TRIM, "MSP_SET_ACC_TRIM", 0, NULL, NULL,
     handleAccTrimSet},
    {MSP_FC_SENSOR_ALIGNMENT, "MSP_SENSOR_ALIGNMENT",
     MSP_FC_SENSOR_ALIGNMENT_SIZE, NULL, writeSensorAlignment, NULL},
    {MSP_FC_MIXER, "MSP_MIXER", 1, NULL, writeMixer, NULL},
    {MSP_FC_SET_MIXER, "MSP_SET_MIXER", 0, NULL, NULL, handleMixerSet},
    {MSP_FC_RX_CONFIG, "MSP_RX_CONFIG", MSP_FC_RX_CONFIG_SIZE, NULL,
     writeRxConfig, NULL},
    {MSP_FC_SET_RX_CONFIG, "MSP_SET_RX_CONFIG", 0, NULL, NULL,
     handleRxConfigSet},
    {MSP_FC_RSSI_CONFIG, "MSP_RSSI_CONFIG", MSP_FC_RSSI_CONFIG_SIZE, NULL,
     writeRssiConfig, NULL},
    {MSP_FC_SET_RSSI_CONFIG, "MSP_SET_RSSI_CONFIG", 0, NULL, NULL,
     handleRssiConfigSet},
    {MSP_FC_RX_MAP, "MSP_RX_MAP", MSP_FC_RX_MAP_SIZE, NULL, writeRxMap, NULL},
    {MSP_FC_SET_RX_MAP, "MSP_SET_RX_MAP", 0, NULL, NULL, handleRxMapSet},
    {MSP_FC_FAILSAFE_CONFIG, "MSP_FAILSAFE_CONFIG",
     MSP_FC_FAILSAFE_CONFIG_SIZE, NULL, writeFailsafeConfig, NULL},
    {MSP_FC_SET_FAILSAFE_CONFIG, "MSP_SET_FAILSAFE_CONFIG", 0, NULL, NULL,
     handleFailsafeConfigSet},
    {MSP_FC_ARMING_CONFIG, "MSP_ARMING_CONFIG", MSP_FC_ARMING_CONFIG_SIZE, NULL,
     writeArmingConfig, NULL},
    {MSP_FC_SET_ARMING_CONFIG, "MSP_SET_ARMING_CONFIG", 0, NULL, NULL,
     handleArmingConfigSet},
    {MSP_FC_SENSOR_CONFIG, "MSP_SENSOR_CONFIG", MSP_FC_SENSOR_CONFIG_SIZE, NULL,
     writeSensorConfig, NULL},
    {MSP_FC_SET_SENSOR_CONFIG, "MSP_SET_SENSOR_CONFIG", 0, NULL, NULL,
     handleSensorConfigSet},
    {MSP_FC_STATUS, "MSP_STATUS", 11, NULL, writeStatus, NULL},
    {MSP_FC_ACTIVEBOXES, "MSP_ACTIVEBOXES", MSP_FC_ACTIVEBOXES_SIZE, NULL,
     writeActiveBoxes, NULL},
    {MSP_FC_SENSOR_STATUS, "MSP_SENSOR_STATUS", MSP_FC_SENSOR_STATUS_SIZE, NULL,
     writeSensorStatus, NULL},
    {MSP_FC_RAW_IMU, "MSP_RAW_IMU", 18, NULL, writeRawImu, NULL},
    {MSP_FC_SIMULATOR, "MSP_SIMULATOR", MSP_FC_SIZE_DYNAMIC, NULL, NULL,
     handleSimulator},
    {MSP_FC_SET_RAW_RC, "MSP_SET_RAW_RC", 0, NULL, NULL, handleSetRawRc},
    {MSP_FC_SERVO, "MSP_SERVO", MSP_FC_SIZE_DYNAMIC, sizeServo, writeServo,
     NULL},
    {MSP_FC_MOTOR, "MSP_MOTOR", MSP_FC_MOTOR_COUNT * 2, NULL, writeMotor,
     NULL},
    {MSP_FC_SET_MOTOR, "MSP_SET_MOTOR", 0, NULL, NULL, handleSetMotor},
    {MSP_FC_RC, "MSP_RC", MSP_FC_RC_CHANNELS * 2, NULL, writeRc, NULL},
    {MSP_FC_RAW_GPS, "MSP_RAW_GPS", MSP_FC_RAW_GPS_SIZE, NULL, writeRawGps,
     NULL},
    {MSP_FC_SET_RAW_GPS, "MSP_SET_RAW_GPS", 0, NULL, NULL, handleSetRawGps},
    {MSP_FC_GPS_UBLOX_COMMAND, "MSP2_INAV_GPS_UBLOX_COMMAND", 0, NULL, NULL,
     handleGpsUbloxCommand},
    {MSP_FC_COMP_GPS, "MSP_COMP_GPS", MSP_FC_COMP_GPS_SIZE, NULL, writeCompGps,
     NULL},
    {MSP_FC_ATTITUDE, "MSP_ATTITUDE", 6, NULL, writeAttitude, NULL},
    {MSP_FC_ALTITUDE, "MSP_ALTITUDE", MSP_FC_ALTITUDE_SIZE, NULL,
     writeAltitude, NULL},
    {MSP_FC_ANALOG, "MSP_ANALOG", MSP_FC_ANALOG_SIZE, NULL, writeAnalog, NULL},
    {MSP_FC_BOXNAMES, "MSP_BOXNAMES", MSP_FC_SIZE_DYNAMIC, sizeBoxNames,
     writeBoxNames, NULL},
    {MSP_FC_BOXIDS, "MSP_BOXIDS", MSP_FC_SIZE_DYNAMIC, sizeBoxIds, writeBoxIds,
     NULL},
    {MSP_FC_SERVO_CONFIGURATIONS, "MSP_SERVO_CONFIGURATIONS",
     MSP_FC_SIZE_DYNAMIC, sizeServoConfigurations, writeServoConfigurations,
     NULL},
    {MSP_FC_STATUS_EX, "MSP_STATUS_EX", MSP_FC_STATUS_EX_SIZE, NULL,
     writeStatusEx, NULL},
    {MSP_FC_UID, "MSP_UID", 12, NULL, writeUid, NULL},
    {MSP_FC_SET_SERVO_CONFIGURATION, "MSP_SET_SERVO_CONFIGURATION", 0, NULL,
     NULL, handleServoConfigurationSet},
    {MSP_FC_CALIBRATION_DATA, "MSP_CALIBRATION_DATA",
     MSP_FC_CALIBRATION_DATA_SIZE, NULL, writeCalibrationData, NULL},
    {MSP_FC_SET_CALIBRATION_DATA, "MSP_SET_CALIBRATION_DATA", 0, NULL, NULL,
     handleCalibrationDataSet},
    {MSP_FC_ACC_CALIBRATION, "MSP_ACC_CALIBRATION", 0, NULL, NULL,
     handleAccCalibration},
    {MSP_FC_MAG_CALIBRATION, "MSP_MAG_CALIBRATION", 0, NULL, NULL,
     handleMagCalibration},
    {MSP_FC_SET_REBOOT, "MSP_SET_REBOOT", 0, NULL, NULL, handleReboot},
    {MSP_FC_EEPROM_WRITE, "MSP_EEPROM_WRITE", 0, NULL, NULL,
     handleEepromWrite},
    {MSP2_COMMON_SETTING, "MSP2_COMMON_SETTING", 0, NULL, NULL,
     handleSettingRead},
    {MSP2_COMMON_SET_SETTING, "MSP2_COMMON_SET_SETTING", 0, NULL, NULL,
     handleSettingWrite},
    {MSP2_COMMON_SETTING_INFO, "MSP2_COMMON_SETTING_INFO", 0, NULL, NULL,
     handleSettingInfo},
    {MSP2_COMMON_PG_LIST, "MSP2_COMMON_PG_LIST", 0, NULL, NULL, handlePgList},
    {MSP2_COMMON_SERIAL_CONFIG, "MSP2_COMMON_SERIAL_CONFIG", 0, NULL, NULL,
     handleSerialConfigRead},
    {MSP2_COMMON_SET_SERIAL_CONFIG, "MSP2_COMMON_SET_SERIAL_CONFIG", 0, NULL,
     NULL, handleSerialConfigWrite},
    {MSP_FC_SELECT_SETTING, "MSP_SELECT_SETTING", 0, NULL, NULL,
     handleSelectSetting},
    {MSP2_INAV_ANALOG, "MSP2_INAV_ANALOG", MSP_FC_INAV_ANALOG_SIZE, NULL,
     writeInavAnalog, NULL},
    {MSP2_INAV_STATUS, "MSP2_INAV_STATUS", MSP_FC_INAV_STATUS_SIZE, NULL,
     writeInavStatus, NULL},
    {MSP2_INAV_MISC, "MSP2_INAV_MISC", MSP_FC_INAV_MISC_SIZE, NULL,
     writeInavMisc, NULL},
    {MSP2_INAV_SET_MISC, "MSP2_INAV_SET_MISC", 0, NULL, NULL,
     handleInavMiscSet},
    {MSP2_INAV_BATTERY_CONFIG, "MSP2_INAV_BATTERY_CONFIG",
     MSP_FC_INAV_BATTERY_CONFIG_SIZE, NULL, writeInavBatteryConfig, NULL},
    {MSP2_INAV_SET_BATTERY_CONFIG, "MSP2_INAV_SET_BATTERY_CONFIG", 0, NULL,
     NULL, handleInavBatteryConfigSet},
    {MSP2_INAV_SELECT_BATTERY_PROFILE, "MSP2_INAV_SELECT_BATTERY_PROFILE", 0,
     NULL, NULL, handleSelectBatteryProfile},
    {MSP_FC_CURRENT_METER_CONFIG, "MSP_CURRENT_METER_CONFIG",
     MSP_FC_CURRENT_METER_CONFIG_SIZE, NULL, writeCurrentMeterConfig, NULL},
    {MSP_FC_SET_CURRENT_METER_CONFIG, "MSP_SET_CURRENT_METER_CONFIG", 0, NULL,
     NULL, handleCurrentMeterConfigSet},
    {MSP2_INAV_RATE_PROFILE, "MSP2_INAV_RATE_PROFILE", MSP_FC_RATE_PROFILE_SIZE,
     NULL, writeRateProfile, NULL},
    {MSP2_INAV_RATE_DYNAMICS, "MSP2_INAV_RATE_DYNAMICS",
     MSP_FC_RATE_DYNAMICS_SIZE, NULL, writeInavRateDynamics, NULL},
    {MSP2_INAV_SET_RATE_DYNAMICS, "MSP2_INAV_SET_RATE_DYNAMICS", 0, NULL, NULL,
     handleInavRateDynamicsSet},
    {MSP2_INAV_SERVO_CONFIG, "MSP2_INAV_SERVO_CONFIG", MSP_FC_SIZE_DYNAMIC,
     sizeInavServoConfig, writeInavServoConfig, NULL},
    {MSP2_INAV_SET_SERVO_CONFIG, "MSP2_INAV_SET_SERVO_CONFIG", 0, NULL, NULL,
     handleInavServoConfigSet},
    {MSP2_INAV_SET_RATE_PROFILE, "MSP2_INAV_SET_RATE_PROFILE", 0, NULL, NULL,
     handleRateProfileSet},
    {MSP2_INAV_AIR_SPEED, "MSP2_INAV_AIR_SPEED", MSP_FC_AIR_SPEED_SIZE, NULL,
     writeAirSpeed, NULL},
    {MSP2_INAV_OUTPUT_MAPPING, "MSP2_INAV_OUTPUT_MAPPING",
     MSP_FC_SIZE_DYNAMIC, sizeOutputMapping, writeOutputMapping, NULL},
    {MSP2_INAV_OUTPUT_MAPPING_EXT2, "MSP2_INAV_OUTPUT_MAPPING_EXT2",
     MSP_FC_SIZE_DYNAMIC, sizeOutputMappingExt2, writeOutputMappingExt2, NULL},
    {MSP2_INAV_TIMER_OUTPUT_MODE, "MSP2_INAV_TIMER_OUTPUT_MODE", 0, NULL, NULL,
     handleTimerOutputMode},
    {MSP2_INAV_SET_TIMER_OUTPUT_MODE, "MSP2_INAV_SET_TIMER_OUTPUT_MODE", 0,
     NULL, NULL, handleSetTimerOutputMode},
    {MSP2_INAV_MIXER, "MSP2_INAV_MIXER", MSP_FC_INAV_MIXER_SIZE, NULL,
     writeInavMixer, NULL},
    {MSP2_INAV_SET_MIXER, "MSP2_INAV_SET_MIXER", 0, NULL, NULL,
     handleInavMixerConfigSet},
    {MSP2_INAV_SERVO_MIXER, "MSP2_INAV_SERVO_MIXER",
     MSP_FC_INAV_SERVO_MIXER_READ_SIZE, NULL, writeInavServoMixer, NULL},
    {MSP2_INAV_SET_SERVO_MIXER, "MSP2_INAV_SET_SERVO_MIXER", 0, NULL, NULL,
     handleInavServoMixerSet},
    {MSP2_INAV_SELECT_MIXER_PROFILE, "MSP2_INAV_SELECT_MIXER_PROFILE", 0, NULL,
     NULL, handleSelectMixerProfile},
    {MSP2_COMMON_MOTOR_MIXER, "MSP2_COMMON_MOTOR_MIXER",
     MSP_FC_COMMON_MOTOR_MIXER_SIZE, NULL, writeCommonMotorMixer, NULL},
    {MSP2_COMMON_SET_MOTOR_MIXER, "MSP2_COMMON_SET_MOTOR_MIXER", 0, NULL, NULL,
     handleCommonMotorMixerSet},
    {MSP2_PID, "MSP2_PID", MSP_FC_SIZE_DYNAMIC, sizePidBank, writePidBank,
     NULL},
    {MSP_FC_GPSSTATISTICS, "MSP_GPSSTATISTICS", MSP_FC_GPS_STATISTICS_SIZE, NULL,
     writeGpsStatistics, NULL},
    {MSP_FC_GPSSVINFO, "MSP_GPSSVINFO", MSP_FC_GPSSVINFO_SIZE, NULL,
     writeGpsSvinfo, NULL},
    {MSP_FC_SET_RESET_CURR_PID, "MSP_SET_RESET_CURR_PID", 0, NULL, NULL,
     handleResetCurrPid},
    {MSP2_INAV_DEBUG, "MSP2_INAV_DEBUG", MSP_FC_DEBUG_SIZE, NULL, writeDebug,
     NULL},
    {MSP2_SET_PID, "MSP2_SET_PID", 0, NULL, NULL, handlePidWrite},
    {MSP2_INAV_SAFEHOME, "MSP2_INAV_SAFEHOME", 0, NULL, NULL, handleSafeHome},
    {MSP2_INAV_SET_SAFEHOME, "MSP2_INAV_SET_SAFEHOME", 0, NULL, NULL,
     handleSetSafeHome},
    {MSP2_INAV_FW_APPROACH, "MSP2_INAV_FW_APPROACH", 0, NULL, NULL,
     handleFwApproach},
    {MSP2_INAV_SET_FW_APPROACH, "MSP2_INAV_SET_FW_APPROACH", 0, NULL, NULL,
     handleSetFwApproach},
    {MSP2_INAV_LOGIC_CONDITIONS_SINGLE, "MSP2_INAV_LOGIC_CONDITIONS_SINGLE", 0,
     NULL, NULL, handleLogicConditionSingle},
    {MSP2_INAV_SET_LOGIC_CONDITIONS, "MSP2_INAV_SET_LOGIC_CONDITIONS", 0, NULL,
     NULL, handleLogicConditionSet},
    {MSP2_INAV_LOGIC_CONDITIONS_STATUS, "MSP2_INAV_LOGIC_CONDITIONS_STATUS",
     MSP_FC_LOGIC_CONDITIONS_STATUS_SIZE, NULL, writeLogicConditionsStatus,
     NULL},
    {MSP2_INAV_MISC2, "MSP2_INAV_MISC2", MSP_FC_INAV_MISC2_SIZE, NULL,
     writeInavMisc2, NULL},
    {MSP_FC_PIDNAMES, "MSP_PIDNAMES", MSP_FC_SIZE_DYNAMIC, sizePidNames,
     writePidNames, NULL},
    {MSP_FC_MISC, "MSP_MISC", MSP_FC_MISC_SIZE, NULL, writeMisc, NULL},
    {MSP_FC_SET_MISC, "MSP_SET_MISC", 0, NULL, NULL, handleMiscSet},
    {MSP_FC_3D, "MSP_3D", MSP_FC_3D_SIZE, NULL, write3d, NULL},
    {MSP_FC_SET_3D, "MSP_SET_3D", 0, NULL, NULL, handle3dSet},
    {MSP_FC_RC_DEADBAND, "MSP_RC_DEADBAND", MSP_FC_RC_DEADBAND_SIZE, NULL,
     writeRcDeadband, NULL},
    {MSP_FC_SET_RC_DEADBAND, "MSP_SET_RC_DEADBAND", 0, NULL, NULL,
     handleRcDeadbandSet},
    {MSP_FC_INAV_PID, "MSP_INAV_PID", MSP_FC_INAV_PID_SIZE, NULL,
     writeInavPid, NULL},
    {MSP_FC_SET_INAV_PID, "MSP_SET_INAV_PID", 0, NULL, NULL,
     handleInavPidSet},
    {MSP_FC_PID_ADVANCED, "MSP_PID_ADVANCED", MSP_FC_PID_ADVANCED_SIZE, NULL,
     writePidAdvanced, NULL},
    {MSP_FC_SET_PID_ADVANCED, "MSP_SET_PID_ADVANCED", 0, NULL, NULL,
     handlePidAdvancedSet},
    {MSP_FC_FILTER_CONFIG, "MSP_FILTER_CONFIG", MSP_FC_FILTER_CONFIG_SIZE,
     NULL, writeFilterConfig, NULL},
    {MSP_FC_SET_FILTER_CONFIG, "MSP_SET_FILTER_CONFIG", 0, NULL, NULL,
     handleFilterConfigSet},
    {MSP_FC_RC_TUNING, "MSP_RC_TUNING", MSP_FC_RC_TUNING_SIZE, NULL,
     writeRcTuning, NULL},
    {MSP_FC_SET_RC_TUNING, "MSP_SET_RC_TUNING", 0, NULL, NULL,
     handleRcTuningSet},
    {MSP_FC_ADJUSTMENT_RANGES, "MSP_ADJUSTMENT_RANGES", MSP_FC_ADJUSTMENT_SIZE,
     NULL, writeAdjustmentRanges, NULL},
    {MSP_FC_SET_ADJUSTMENT_RANGE, "MSP_SET_ADJUSTMENT_RANGE", 0, NULL, NULL,
     handleAdjustmentRangeSet},
    {MSP2_INAV_LOGIC_CONDITIONS, "MSP2_INAV_LOGIC_CONDITIONS",
     MSP_FC_SIZE_DYNAMIC, sizeLogicConditions, writeLogicConditions, NULL},
    {MSP2_INAV_GVAR_STATUS, "MSP2_INAV_GVAR_STATUS", MSP_FC_GVAR_SIZE, NULL,
     writeGvarStatus, NULL},
    {MSP2_INAV_PROGRAMMING_PID, "MSP2_INAV_PROGRAMMING_PID",
     MSP_FC_PROGRAMMING_PID_SIZE, NULL, writeProgrammingPid, NULL},
    {MSP2_INAV_SET_PROGRAMMING_PID, "MSP2_INAV_SET_PROGRAMMING_PID", 0, NULL,
     NULL, handleProgrammingPidSet},
    {MSP2_INAV_PROGRAMMING_PID_STATUS, "MSP2_INAV_PROGRAMMING_PID_STATUS",
     MSP_FC_PROGRAMMING_PID_STATUS_SIZE, NULL, writeProgrammingPidStatus, NULL},
    {MSP_FC_SONAR, "MSP_SONAR", MSP_FC_SONAR_SIZE, NULL, writeSonar, NULL},
    {MSP2_INAV_TEMPERATURES, "MSP2_INAV_TEMPERATURES",
     MSP_FC_TEMPERATURES_SIZE, NULL, writeTemperatures, NULL},
    {MSP2_INAV_EZ_TUNE, "MSP2_INAV_EZ_TUNE", MSP_FC_EZ_TUNE_SIZE, NULL,
     writeEzTune, NULL},
    {MSP2_INAV_EZ_TUNE_SET, "MSP2_INAV_EZ_TUNE_SET", 0, NULL, NULL,
     handleEzTuneSet},
    {MSP_FC_LOOP_TIME, "MSP_LOOP_TIME", 2, NULL, writeLoopTime, NULL},
    {MSP_FC_SET_LOOP_TIME, "MSP_SET_LOOP_TIME", 0, NULL, NULL,
     handleSetLoopTime},
    {MSP_FC_RTC, "MSP_RTC", 6, NULL, writeRtc, NULL},
    {MSP_FC_SET_RTC, "MSP_SET_RTC", 0, NULL, NULL, handleSetRtc},
    {MSP_FC_DEBUG, "MSP_DEBUG", 8, NULL, writeDebugWords, NULL},
    {MSP2_COMMON_TZ, "MSP2_COMMON_TZ", 3, NULL, writeTimeZone, NULL},
    {MSP2_COMMON_SET_TZ, "MSP2_COMMON_SET_TZ", 0, NULL, NULL,
     handleSetTimeZone},
    {MSP_FC_RESET_CONF, "MSP_RESET_CONF", 0, NULL, NULL, handleResetConf},
    {MSP_FC_SET_HEAD, "MSP_SET_HEAD", 0, NULL, NULL, handleSetHead},
    {MSP_FC_SERVO_MIX_RULES, "MSP_SERVO_MIX_RULES",
     (int16_t)(MSP_FC_INAV_SERVO_MIXER_RULES * MSP_FC_SERVO_MIX_RULE_WIRE_SIZE),
     NULL, writeServoMixRules, NULL},
    {MSP_FC_SET_SERVO_MIX_RULE, "MSP_SET_SERVO_MIX_RULE", 0, NULL, NULL,
     handleSetServoMixRule},
    {MSP_FC_VOLTAGE_METER_CONFIG, "MSP_VOLTAGE_METER_CONFIG", 4, NULL,
     writeVoltageMeterConfig, NULL},
    {MSP_FC_SET_VOLTAGE_METER_CONFIG, "MSP_SET_VOLTAGE_METER_CONFIG", 0, NULL,
     NULL, handleSetVoltageMeterConfig},
    {MSP_FC_SDCARD_SUMMARY, "MSP_SDCARD_SUMMARY", 11, NULL, writeSdCardSummary,
     NULL},
    {MSP_FC_BLACKBOX_CONFIG, "MSP_BLACKBOX_CONFIG", 4, NULL,
     writeBlackboxConfig, NULL},
    {MSP2_BLACKBOX_CONFIG, "MSP2_BLACKBOX_CONFIG", 10, NULL,
     writeInavBlackboxConfig, NULL},
    {MSP_FC_OSD_CONFIG, "MSP_OSD_CONFIG", MSP_FC_SIZE_DYNAMIC, sizeOsdConfig,
     writeOsdConfig, NULL},
    {MSP_FC_SET_OSD_CONFIG, "MSP_SET_OSD_CONFIG", 0, NULL, NULL,
     handleSetOsdConfig},
    {MSP2_INAV_OSD_LAYOUTS, "MSP2_INAV_OSD_LAYOUTS", 0, NULL, NULL,
     handleOsdLayouts},
    {MSP2_INAV_OSD_SET_LAYOUT_ITEM, "MSP2_INAV_OSD_SET_LAYOUT_ITEM", 0, NULL,
     NULL, handleOsdSetLayoutItem},
    {MSP2_INAV_OSD_ALARMS, "MSP2_INAV_OSD_ALARMS", MSP_FC_SIZE_DYNAMIC,
     sizeOsdAlarms, writeOsdAlarms, NULL},
    {MSP2_INAV_OSD_SET_ALARMS, "MSP2_INAV_OSD_SET_ALARMS", 0, NULL, NULL,
     handleSetOsdAlarms},
    {MSP2_INAV_OSD_PREFERENCES, "MSP2_INAV_OSD_PREFERENCES", MSP_FC_SIZE_DYNAMIC,
     sizeOsdPreferences, writeOsdPreferences, NULL},
    {MSP2_INAV_OSD_SET_PREFERENCES, "MSP2_INAV_OSD_SET_PREFERENCES", 0, NULL,
     NULL, handleSetOsdPreferences},
    {MSP_FC_NAV_POSHOLD, "MSP_NAV_POSHOLD", 13, NULL, writeNavPoshold, NULL},
    {MSP_FC_RTH_AND_LAND_CONFIG, "MSP_RTH_AND_LAND_CONFIG", 21, NULL,
     writeRthAndLandConfig, NULL},
    {MSP_FC_FW_CONFIG, "MSP_FW_CONFIG", 12, NULL, writeFwConfig, NULL},
    {MSP_FC_POSITION_ESTIMATION_CONFIG, "MSP_POSITION_ESTIMATION_CONFIG", 0,
     NULL, writeNothing, NULL},
    {MSP_FC_WP, "MSP_WP", 0, NULL, NULL, handleWaypoint},
    {MSP_FC_SET_NAV_POSHOLD, "MSP_SET_NAV_POSHOLD", 0, NULL, NULL,
     handleSetNavPoshold},
    {MSP_FC_SET_RTH_AND_LAND_CONFIG, "MSP_SET_RTH_AND_LAND_CONFIG", 0, NULL,
     NULL, handleSetRthAndLandConfig},
    {MSP_FC_SET_FW_CONFIG, "MSP_SET_FW_CONFIG", 0, NULL, NULL,
     handleSetFwConfig},
    {MSP_FC_SET_POSITION_ESTIMATION_CONFIG,
     "MSP_SET_POSITION_ESTIMATION_CONFIG", 0, NULL, NULL,
     handleSetPositionEstimation},
    {MSP_FC_SET_WP, "MSP_SET_WP", 0, NULL, NULL, handleSetWp},
    {MSP_FC_WP_MISSION_LOAD, "MSP_WP_MISSION_LOAD", 0, NULL, NULL,
     handleMissionLoad},
    {MSP_FC_WP_MISSION_SAVE, "MSP_WP_MISSION_SAVE", 0, NULL, NULL,
     handleMissionSave},
    {MSP2_COMMON_SET_RADAR_POS, "MSP2_COMMON_SET_RADAR_POS", 0, NULL, NULL,
     handleSetRadarPos},
    {MSP2_INAV_SET_MC_BRAKING, "MSP2_INAV_SET_MC_BRAKING", 0, NULL, NULL,
     handleSetMcBraking},
    {MSP2_BETAFLIGHT_BIND, "MSP2_BETAFLIGHT_BIND", 0, NULL, NULL,
     handleBetaflightBind},
    {MSP_FC_WP_GETINFO, "MSP_WP_GETINFO", 4, NULL, writeWpGetInfo, NULL},
    {MSP_FC_TX_INFO, "MSP_TX_INFO", 2, NULL, writeTxInfo, NULL},
    {MSP_FC_SET_TX_INFO, "MSP_SET_TX_INFO", 0, NULL, NULL, handleSetTxInfo},
    {MSP2_INAV_OPTICAL_FLOW, "MSP2_INAV_OPTICAL_FLOW", 9, NULL,
     writeOpticalFlow, NULL},
    {MSP2_SENSOR_RANGEFINDER, "MSP2_SENSOR_RANGEFINDER", 0, NULL, NULL,
     handleRangefinderSensor},
    {MSP2_INAV_MC_BRAKING, "MSP2_INAV_MC_BRAKING", 0, NULL, writeNothing, NULL},
    {MSP2_ADSB_VEHICLE_LIST, "MSP2_ADSB_VEHICLE_LIST", 10, NULL,
     writeAdsbVehicleList, NULL},
    {MSP2_INAV_OUTPUT_MAPPING_EXT, "MSP2_INAV_OUTPUT_MAPPING_EXT",
     MSP_FC_SIZE_DYNAMIC, sizeOutputMappingExt, writeOutputMappingExt, NULL},
    {MSP_FC_SET_SENSOR_ALIGNMENT, "MSP_SET_SENSOR_ALIGNMENT", 0, NULL, NULL,
     handleSetSensorAlignment},
};

static const mspFcCommand_t *findCommand(uint16_t cmd)
{
    for (size_t i = 0; i < sizeof(s_commands) / sizeof(s_commands[0]); i++) {
        if (s_commands[i].cmd == cmd) {
            return &s_commands[i];
        }
    }
    return NULL;
}

const char *mspFcCommandName(uint16_t cmd)
{
    const mspFcCommand_t *entry = findCommand(cmd);

    return entry != NULL ? entry->name : NULL;
}

uint16_t mspFcCommandCount(void)
{
    return (uint16_t)(sizeof(s_commands) / sizeof(s_commands[0]));
}

uint16_t mspFcCommandIdAt(uint16_t index)
{
    if (index >= mspFcCommandCount()) {
        return MSP_FC_COMMAND_NONE;
    }
    return s_commands[index].cmd;
}

bool mspFcHandle(const mspPacket_t *request, uint8_t *reply, int replySize,
                 int *replyLen)
{
    const mspFcCommand_t *entry;
    int size;

    if (replyLen == NULL) {
        return false;
    }
    *replyLen = 0;
    if (request == NULL || reply == NULL || replySize <= 0) {
        return false;
    }

    entry = findCommand(request->cmd);
    if (entry == NULL) {
        return false;
    }

    if (entry->requestFn != NULL) {
        int written = entry->requestFn(request, reply, replySize);

        if (written < 0) {
            return false;
        }
        *replyLen = written;
        return true;
    }

    size = entry->fixedSize >= 0 ? entry->fixedSize
                                 : (entry->sizeFn != NULL
                                        ? entry->sizeFn(request)
                                        : -1);
    if (size < 0 || size > replySize) {
        return false;
    }
    entry->fillFn(reply);
    *replyLen = size;
    return true;
}

__attribute__((weak)) bool mspFcSnapshotPidBank(pidBank_t *out)
{
    (void)out;
    return false;
}

__attribute__((weak)) bool mspFcStorePidBank(const pidBank_t *bank)
{
    (void)bank;
    return true;
}
