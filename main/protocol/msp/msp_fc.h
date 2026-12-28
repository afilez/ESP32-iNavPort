/*
 * MSP Flight Controller Command Handler
 *
 * Maps MSP command IDs to payloads for the iNav Configurator.
 * The handler only fills payload bytes; framing and CRC are done by
 * msp_protocol.c (mspEncodePacket is MSPv2-only, so P1 never frames).
 *
 * Contract: docs/fc/components/p1-msp-fc.md
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "control/pid.h"
#include "fc/runtime_config.h"
#include "msp_protocol.h"
#include "sensors/mag.h"
#include "sensors/mpu6050.h"

/* Handle one MSP request. Writes the payload (no framing) into reply.
 * Returns true on success, false for unknown commands or a reply buffer
 * that is too small. On failure *replyLen is 0 and reply is untouched. */
bool mspFcHandle(const mspPacket_t *request, uint8_t *reply, int replySize,
                 int *replyLen);

/* MSP_SIMULATOR (HIL) request/reply.  Shared so the transport can select the
 * non-blocking HIL reply write instead of the blocking console path. */
#define MSP_FC_SIMULATOR          0x201F

#define MSP_FC_RC_CHANNELS        16
#define MSP_FC_MAX_SERVO_CHANNELS 16
#define MSP_FC_MOTOR_COUNT        8

/*
 * Logical servo count, always MAX_SUPPORTED_SERVOS (16).  This is iNav's
 * MAX_SUPPORTED_SERVOS, not the board's physical PWM count, so
 * MSP2_INAV_MIXER (0x2010) and MSP_SERVO_CONFIGURATIONS (120) keep a fixed
 * shape on every target.
 */
uint8_t mspFcServoCount(void);

/*
 * Fill the 9-byte MSP2_INAV_MIXER payload
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:1493-1501):
 * zero motors, platformType airplane, preset 24 and MAX_SUPPORTED_SERVOS (16).
 */
void mspFcWriteInavMixer(uint8_t *reply);

/* Connect-sequence commands (iNav 7.1.0-RC1 msp_protocol.h definitions). */
#define MSP_FC_NAME                 10  /* iNav msp_protocol.h:104 */
#define MSP_FC_SET_NAME             11  /* iNav msp_protocol.h:105 */
#define MSP_FC_DATAFLASH_SUMMARY    70  /* iNav msp_protocol.h:174 */

/* Commands added for the Configurator pages that read the board config. */
#define MSP_FC_FEATURE                   36  /* iNav msp_protocol.h:130 */
#define MSP_FC_SET_FEATURE               37  /* iNav msp_protocol.h:131 */
#define MSP_FC_SET_MIXER                 43  /* iNav msp_protocol.h:140 */
#define MSP_FC_SERVO_CONFIGURATIONS     120  /* iNav msp_protocol.h:256 */
#define MSP_FC_SET_MOTOR                214  /* iNav msp_protocol.h:272 */
#define MSP_FC_GPSSVINFO                164
#define MSP_FC_GPSSTATISTICS            166  /* iNav msp_protocol.h:295 */
#define MSP_FC_SET_RESET_CURR_PID       219  /* iNav msp_protocol.h:276 */
#define MSP_FC_STATUS_EX                150  /* iNav msp_protocol.h:296 */
#define MSP_FC_SET_SERVO_CONFIGURATION  212  /* iNav msp_protocol.h:276 */
#define MSP2_COMMON_SETTING         0x1003   /* iNav msp_protocol_v2_common.h:20 */
#define MSP2_COMMON_SET_SETTING     0x1004   /* iNav msp_protocol_v2_common.h:21 */
#define MSP2_COMMON_SETTING_INFO    0x1007   /* iNav msp_protocol_v2_common.h:26 */
#define MSP2_COMMON_PG_LIST         0x1008   /* iNav msp_protocol_v2_common.h:27 */
#define MSP2_COMMON_SERIAL_CONFIG       0x1009 /* iNav msp_protocol_v2_common.h:29 */
#define MSP2_COMMON_SET_SERIAL_CONFIG   0x100A /* iNav msp_protocol_v2_common.h:30 */
#define MSP_FC_SELECT_SETTING      210   /* iNav msp_protocol.h:274 */
#define MSP2_INAV_MIXER             0x2010   /* iNav msp_protocol_v2_inav.h:38 */
#define MSP2_INAV_SET_MIXER         0x2011   /* iNav msp_protocol_v2_inav.h:39 */
#define MSP2_INAV_SERVO_MIXER       0x2020   /* iNav msp_protocol_v2_inav.h:61 */
#define MSP2_INAV_SET_SERVO_MIXER   0x2021   /* iNav msp_protocol_v2_inav.h:62 */
#define MSP2_INAV_SELECT_MIXER_PROFILE 0x2080 /* iNav msp_protocol_v2_inav.h:104 */
#define MSP2_COMMON_MOTOR_MIXER     0x1005   /* iNav msp_protocol_v2_common.h:23 */
#define MSP2_COMMON_SET_MOTOR_MIXER 0x1006   /* iNav msp_protocol_v2_common.h:24 */

/* Calibration and reboot.  iNav names 68 MSP_REBOOT (msp_protocol.h:178). */
#define MSP_FC_CALIBRATION_DATA     14  /* iNav msp_protocol.h:110 */
#define MSP_FC_SET_CALIBRATION_DATA 15  /* iNav msp_protocol.h:111 */
#define MSP_FC_ACC_CALIBRATION     205  /* iNav msp_protocol.h:296 */
#define MSP_FC_MAG_CALIBRATION     206  /* iNav msp_protocol.h:297 */
#define MSP_FC_SET_REBOOT           68  /* iNav msp_protocol.h:178 */

/*
 * Configurator page commands (iNav MSP v1 ids unless the name carries MSP2).
 * Each id cites the iNav 7.1.0-RC1 definition; the payload layout and the firmware
 * data source are documented at the writer in msp_fc.c.
 */
#define MSP_FC_BOARD_ALIGNMENT      38  /* iNav msp_protocol.h:133 */
#define MSP_FC_SET_BOARD_ALIGNMENT  39  /* iNav msp_protocol.h:134 */
#define MSP_FC_CURRENT_METER_CONFIG 40  /* iNav msp_protocol.h:136 */
#define MSP_FC_SET_CURRENT_METER_CONFIG 41 /* iNav msp_protocol.h:137 */
#define MSP_FC_RX_CONFIG            44  /* iNav msp_protocol.h:142 */
#define MSP_FC_SET_RX_CONFIG        45  /* iNav msp_protocol.h:143 */
#define MSP_FC_RSSI_CONFIG          50  /* iNav msp_protocol.h:148 */
#define MSP_FC_SET_RSSI_CONFIG      51  /* iNav msp_protocol.h:149 */
#define MSP_FC_RX_MAP               64  /* iNav msp_protocol.h:169 */
#define MSP_FC_SET_RX_MAP           65  /* iNav msp_protocol.h:170 */
#define MSP_FC_FAILSAFE_CONFIG      75  /* iNav msp_protocol.h:181 */
#define MSP_FC_SET_FAILSAFE_CONFIG  76  /* iNav msp_protocol.h:182 */
#define MSP_FC_ARMING_CONFIG        61  /* iNav msp_protocol.h:166 */
#define MSP_FC_SET_ARMING_CONFIG    62  /* iNav msp_protocol.h:167 */
/*
 * LED page.  The board has one onboard status WS2812 whose DOUT is not routed
 * (docs/fc/components/h6-ws2812-status-led.md), so there is no user strip and
 * the page answers with iNav's empty configuration.  Ids from
 * tools/reference/inav-7.1.0-rc1/src/main/msp/msp_protocol.h and msp_protocol_v2_inav.h.
 */
#define MSP_FC_LED_COLORS               46  /* iNav msp_protocol.h:145 */
#define MSP_FC_SET_LED_COLORS           47  /* iNav msp_protocol.h:146 */
#define MSP_FC_LED_STRIP_CONFIG         48  /* iNav msp_protocol.h:148 */
#define MSP_FC_SET_LED_STRIP_CONFIG     49  /* iNav msp_protocol.h:149 */
#define MSP_FC_LED_STRIP_MODECOLOR     127  /* iNav msp_protocol.h:262 */
#define MSP_FC_SET_LED_STRIP_MODECOLOR 221  /* iNav msp_protocol.h:283 */
#define MSP2_INAV_LED_STRIP_CONFIG_EX      0x2048 /* msp_protocol_v2_inav.h:92 */
#define MSP2_INAV_SET_LED_STRIP_CONFIG_EX  0x2049 /* msp_protocol_v2_inav.h:93 */

#define MSP_FC_MISC                114  /* iNav msp_protocol.h:250 */
#define MSP_FC_SET_MISC            207  /* iNav msp_protocol.h:271 */
#define MSP_FC_VTX_CONFIG           88  /* iNav msp_protocol.h:201 */
#define MSP_FC_ADVANCED_CONFIG      90  /* iNav msp_protocol.h:205 */
#define MSP_FC_SENSOR_CONFIG        96  /* iNav msp_protocol.h:214 */
#define MSP_FC_SET_SENSOR_CONFIG    97  /* iNav msp_protocol.h:215 */
#define MSP_FC_SENSOR_ALIGNMENT    126  /* iNav msp_protocol.h:261 */
#define MSP_FC_RAW_GPS             106  /* iNav msp_protocol.h:243 */
#define MSP_FC_SET_RAW_GPS         201
#define MSP_FC_GPS_UBLOX_COMMAND   0x2050
#define MSP_FC_COMP_GPS            107  /* iNav msp_protocol.h:244 */
#define MSP_FC_ALTITUDE            109  /* iNav msp_protocol.h:246 */
#define MSP_FC_ACTIVEBOXES         113  /* iNav msp_protocol.h:249 */
#define MSP_FC_SENSOR_STATUS       151  /* iNav msp_protocol.h:297 */

/*
 * MultiWii legacy battery ids 32/33 are deliberately NOT registered.  iNav 7.1.0-RC1
 * removed both (msp_protocol.h defines neither and fc_msp.c has no case), so
 * answering them with an empty ACK only made the Configurator parse a reply
 * that carries no fields.  With r51 an unregistered id gets the transport's
 * '!' error frame instead, which the client treats as "unsupported".
 */

#define MSP2_INAV_ANALOG            0x2002  /* iNav msp_protocol_v2_inav.h:23 */
#define MSP2_INAV_STATUS            0x2000  /* iNav msp_protocol_v2_inav.h:21 */
#define MSP2_INAV_MISC              0x2003  /* iNav msp_protocol_v2_inav.h:24 */
#define MSP2_INAV_SET_MISC          0x2004  /* iNav msp_protocol_v2_inav.h:25 */
#define MSP2_INAV_BATTERY_CONFIG    0x2005  /* iNav msp_protocol_v2_inav.h:26 */
#define MSP2_INAV_SET_BATTERY_CONFIG 0x2006 /* iNav msp_protocol_v2_inav.h:27 */
#define MSP2_INAV_RATE_PROFILE      0x2007  /* iNav msp_protocol_v2_inav.h:28 */
#define MSP2_INAV_SET_RATE_PROFILE  0x2008  /* iNav msp_protocol_v2_inav.h:29 */
#define MSP2_INAV_AIR_SPEED         0x2009  /* iNav msp_protocol_v2_inav.h:30 */
#define MSP2_INAV_OUTPUT_MAPPING    0x200A  /* iNav msp_protocol_v2_inav.h:31 */
#define MSP2_INAV_OUTPUT_MAPPING_EXT2 0x210D /* iNav 8.x; absent from the legacy tree */
#define MSP2_INAV_TIMER_OUTPUT_MODE 0x200E  /* iNav msp_protocol_v2_inav.h:35 */
#define MSP2_INAV_SELECT_BATTERY_PROFILE 0x2018 /* iNav msp_protocol_v2_inav.h:48 */
#define MSP2_INAV_DEBUG             0x2019  /* iNav msp_protocol_v2_inav.h:49 */
#define MSP2_INAV_RATE_DYNAMICS     0x2060  /* iNav msp_protocol_v2_inav.h:102 */
#define MSP2_INAV_SET_RATE_DYNAMICS 0x2061  /* iNav msp_protocol_v2_inav.h:103 */
#define MSP2_INAV_SERVO_CONFIG      0x2200  /* iNav msp_protocol_v2_inav.h:116 */
#define MSP2_INAV_SET_SERVO_CONFIG  0x2201  /* iNav msp_protocol_v2_inav.h:117 */
#define MSP2_INAV_SET_TIMER_OUTPUT_MODE 0x200F /* iNav msp_protocol_v2_inav.h:36 */
#define MSP2_INAV_SAFEHOME          0x2038  /* iNav msp_protocol_v2_inav.h:85 */
#define MSP2_INAV_SET_SAFEHOME      0x2039  /* iNav msp_protocol_v2_inav.h:86 */
#define MSP2_INAV_FW_APPROACH       0x204A  /* iNav msp_protocol_v2_inav.h:97 */
#define MSP2_INAV_SET_FW_APPROACH   0x204B  /* iNav msp_protocol_v2_inav.h:98 */
#define MSP_FC_FW_APPROACH_SIZE     15
#define MSP2_INAV_MISC2             0x203A  /* iNav msp_protocol_v2_inav.h:87 */
#define MSP2_INAV_LOGIC_CONDITIONS_SINGLE 0x203B /* iNav msp_protocol_v2_inav.h:88 */
/* iNav master msp_protocol_v2_inav.h:65 and :68.  0x2022 is deprecated
 * upstream (logic_condition.h's comment in fc_msp.c) and is not registered. */
#define MSP2_INAV_SET_LOGIC_CONDITIONS     0x2023
#define MSP2_INAV_LOGIC_CONDITIONS_STATUS  0x2026

/* iNav command name for a registered id, NULL when this handler does not
 * answer it. INVENTED helper, used by tests and diagnostics. */
const char *mspFcCommandName(uint16_t cmd);

/* Command-table enumeration. INVENTED helpers (same spirit as
 * mspFcCommandName): the table is file-scoped, so tests and diagnostics need
 * these two accessors to check id uniqueness and coverage. */
#define MSP_FC_COMMAND_NONE 0xFFFFu
uint16_t mspFcCommandCount(void);
uint16_t mspFcCommandIdAt(uint16_t index);

/* MSP_STATUS flightModeFlags bits (MultiWii/iNav legacy assignment). */
#define MSP_FC_FLAG_ARM     0x00000001u
#define MSP_FC_FLAG_ANGLE   0x00000002u
#define MSP_FC_FLAG_NAV_RTH 0x00004000u

/*
 * iNav armingFlags bits, now shared with the flag owner in
 * fc/runtime_config.h (iNav 8.0.0 runtime_config.h:21-40).  The MSP names are
 * kept because the wire surfaces and host tests already use them.
 */
#define MSP_FC_ARMING_FLAG_ARMED                 ((uint32_t)ARMED)
#define MSP_FC_ARMING_DISABLED_FAILSAFE_SYSTEM   ((uint32_t)ARMING_DISABLED_FAILSAFE_SYSTEM)
#define MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE ((uint32_t)ARMING_DISABLED_NAVIGATION_UNSAFE)
#define MSP_FC_ARMING_DISABLED_BOXFAILSAFE       ((uint32_t)ARMING_DISABLED_BOXFAILSAFE)
#define MSP_FC_ARMING_DISABLED_RC_LINK           ((uint32_t)ARMING_DISABLED_RC_LINK)
/* iNav runtime_config.h:39 ARMING_DISABLED_THROTTLE = (1 << 19). */
#define MSP_FC_ARMING_DISABLED_THROTTLE          ((uint32_t)ARMING_DISABLED_THROTTLE)

/*
 * Single arming-mask composition used by mspFcSnapshotArmingFlags().  iNav
 * fc_core.c:264-269 owns the navigation blocker.  Kept here so host targets
 * that do not link fc_main.c can pin the exact precedence.
 */
static inline uint32_t mspFcComposeArmingFlags(bool armed, bool boxFailsafe,
                                               bool failsafeSystem,
                                               bool rcLink,
                                               bool navigationUnsafe,
                                               bool throttle)
{
    uint32_t flags = 0;

    if (armed) {
        flags |= MSP_FC_ARMING_FLAG_ARMED;
    }
    if (boxFailsafe) {
        flags |= MSP_FC_ARMING_DISABLED_BOXFAILSAFE;
    }
    if (failsafeSystem) {
        flags |= MSP_FC_ARMING_DISABLED_FAILSAFE_SYSTEM;
    }
    if (rcLink) {
        flags |= MSP_FC_ARMING_DISABLED_RC_LINK;
    }
    if (navigationUnsafe) {
        flags |= MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE;
    }
    /* iNav fc_core.c:228-236: the throttle blocks arming only when
     * fixed_wing_auto_arm is clear. */
    if (throttle) {
        flags |= MSP_FC_ARMING_DISABLED_THROTTLE;
    }
    return flags;
}

/*
 * Per-sensor health as MSP_SENSOR_STATUS reports it. 0 = absent, 1 = healthy,
 * 2 = error (ACKed with an unknown id, or detected but init failed). The
 * Configurator treats every value other than 0 and 1 as an error icon
 * (js/serial_backend.js sensor_status_update_icon).
 */
typedef struct {
    uint8_t gyro;
    uint8_t acc;
    uint8_t mag;
    uint8_t baro;
    uint8_t pitot;
    bool imuHealthy;     /* accgyro part probed, initialised and usable */
    bool wrongIdPresent; /* any probed part ACKed but no driver claimed it */
} mspFcSensorHealth_t;

typedef struct {
    uint16_t vbatDeciVolt;  /* 0.1 V */
    uint16_t mahDrawn;      /* mAh */
    uint8_t rssi;           /* 0..100 */
    uint16_t ampsCentiAmp;  /* 0.01 A */
} mspFcAnalog_t;

/* Weak snapshot hooks. The production build overrides these from the
 * sensor, attitude, bridge and output services; the weak defaults in
 * msp_fc.c report no data, so every missing source becomes zero (or a
 * neutral status) instead of stale values. */
bool mspFcSnapshotImu(imuSample_t *out);
/* MSP_RAW_IMU magnetometer source. Fills the calibrated and aligned q15
 * sample (32768 = 1 G); the writer converts it to the Configurator's
 * 1090 LSB/G domain. */
bool mspFcSnapshotMag(magSample_t *out);
bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                           int32_t *yawCdeg, bool *valid);

/* MSP_RC source. Fills up to MSP_FC_RC_CHANNELS microseconds values (1000..
 * 2000 us) and returns the number of channels present; 0 means no frame.
 * rssi is written when non-NULL (0..100). */
uint8_t mspFcSnapshotRc(uint16_t *us, uint8_t *rssi);

/* MSP_SERVO source. Fills up to MSP_FC_MAX_SERVO_CHANNELS pulse widths and
 * returns the count; 0 means no outputs. */
uint8_t mspFcSnapshotServo(uint16_t *pulseUs);

/* MSP_STATUS / MSP_STATUS_EX source. Returns the box bitmap in the same
 * active-list index space as MSP_ACTIVEBOXES (iNav packBoxModeFlags). */
uint32_t mspFcSnapshotStatusFlags(void);

/* MSP_SENSOR_STATUS (151) source. False means every sensor is reported as
 * absent and the hardware-healthy byte as 0. The strong implementation maps
 * main/sensors/sensor_bus.c probe results onto the 0/1/2 codes above. */
bool mspFcSnapshotSensorHealth(mspFcSensorHealth_t *out);

/* MSP2_INAV_STATUS (0x2000) cycle time, microseconds. The strong
 * implementation returns the main loop period, falling back to the sensor
 * task period; 0 means no scheduler is linked. */
uint16_t mspFcSnapshotCycleTimeUs(void);

/* MSP_ACTIVEBOXES (113) and the MSP2_INAV_STATUS box bitmap. Bit i is the
 * box at index i of the MSP_BOXIDS reply (iNav packBoxModeFlags,
 * tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp_box.c:371-444). The console and the MSP writers
 * walk the runtime active list, so the strong implementation returns
 * rcModesPackBoxModeFlags(). */
uint32_t mspFcSnapshotActiveBoxes(void);

/* MSP2_INAV_STATUS and MSP_STATUS_EX armingFlags. The strong implementation
 * reports ARMED plus the output layer's disable mask
 * (rcOutputArmingDisableFlags(), iNav fc/fc_core.c:208-300).  MSP_STATUS_EX
 * keeps its 16-bit field and therefore drops bits 16 and above, as iNav
 * fc_msp.c:451-455 does. */
uint32_t mspFcSnapshotArmingFlags(void);

/* MSP_ANALOG source. False means every field is reported as zero. */
bool mspFcSnapshotAnalog(mspFcAnalog_t *out);

/* MSP_UID source. Fills three 32-bit words (little endian on the wire).
 * False means the reply is reported as twelve zero bytes. */
bool mspFcSnapshotUid(uint32_t uid[3]);

/* MSP_MOTOR source. Fills up to MSP_FC_MOTOR_COUNT microsecond values and
 * returns the count; 0 means no motors and every slot is reported as zero. */
uint8_t mspFcSnapshotMotors(uint16_t *pulseUs);

/* MSP2_PID (0x2030) source. Fills the gain bank; the weak default reports an
 * all-zero bank so a target without a control service still answers 44 bytes.
 * Only PID_ROLL, PID_PITCH and PID_YAW are expected to be populated. */
bool mspFcSnapshotPidBank(pidBank_t *out);

/* MSP2_SET_PID (0x2031) sink. Applies every pidIndex_e row of the parsed bank
 * to the live PID configuration. The weak default is a no-op that returns true,
 * so a target without a control service still ACKs the write; a strong
 * implementation must update all PID_ITEM_COUNT rows. */
bool mspFcStorePidBank(const pidBank_t *bank);

/* MSP_EEPROM_WRITE (250) persistence hook. Called once per request with no
 * payload. Returns true when the parameters were persisted. The FC build uses
 * the forced save, so a second request inside the storage debounce window still
 * reaches the backend. The weak default is a no-op that returns true, so
 * targets without a storage backend stay safe. */
bool mspFcSaveConfig(void);

/* True after a successful MSP_EEPROM_WRITE. The handler only requests the
 * reboot: the caller must write the empty ACK first and reboot afterwards,
 * otherwise the reply is cut off and the Configurator reports a failed save.
 * Cleared by mspFcRebootPendingClear() once the reboot is performed. */
bool mspFcRebootPending(void);
void mspFcRebootPendingClear(void);
