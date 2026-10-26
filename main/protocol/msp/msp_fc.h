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
#include "msp_protocol.h"
#include "sensors/mpu6050.h"

/* Handle one MSP request. Writes the payload (no framing) into reply.
 * Returns true on success, false for unknown commands or a reply buffer
 * that is too small. On failure *replyLen is 0 and reply is untouched. */
bool mspFcHandle(const mspPacket_t *request, uint8_t *reply, int replySize,
                 int *replyLen);

#define MSP_FC_RC_CHANNELS        16
#define MSP_FC_MAX_SERVO_CHANNELS 12
#define MSP_FC_MOTOR_COUNT        8

/* Connect-sequence commands (iNav 7.1.0-RC1 msp_protocol.h definitions). */
#define MSP_FC_NAME                 10  /* iNav msp_protocol.h:104 */
#define MSP_FC_SET_NAME             11  /* iNav msp_protocol.h:105 */
#define MSP_FC_DATAFLASH_SUMMARY    70  /* iNav msp_protocol.h:174 */

/* Commands added for the Configurator pages that read the board config. */
#define MSP_FC_FEATURE                   36  /* iNav msp_protocol.h:130 */
#define MSP_FC_SET_MIXER                 43  /* iNav msp_protocol.h:140 */
#define MSP_FC_SERVO_CONFIGURATIONS     120  /* iNav msp_protocol.h:256 */
#define MSP_FC_STATUS_EX                150  /* iNav msp_protocol.h:296 */
#define MSP_FC_SET_SERVO_CONFIGURATION  212  /* iNav msp_protocol.h:276 */
#define MSP2_COMMON_SETTING         0x1003   /* iNav msp_protocol_v2_common.h:20 */
#define MSP2_COMMON_SET_SETTING     0x1004   /* iNav msp_protocol_v2_common.h:21 */
#define MSP2_COMMON_SETTING_INFO    0x1007   /* iNav msp_protocol_v2_common.h:26 */
#define MSP2_COMMON_PG_LIST         0x1008   /* iNav msp_protocol_v2_common.h:27 */
#define MSP2_INAV_MIXER             0x2010   /* iNav msp_protocol_v2_inav.h:38 */

/*
 * Configurator page commands (iNav MSP v1 ids unless the name carries MSP2).
 * Each id cites the iNav 6.0 definition; the payload layout and the firmware
 * data source are documented at the writer in msp_fc.c.
 */
#define MSP_FC_BOARD_ALIGNMENT      38  /* iNav msp_protocol.h:133 */
#define MSP_FC_SET_BOARD_ALIGNMENT  39  /* iNav msp_protocol.h:134 */
#define MSP_FC_CURRENT_METER_CONFIG 40  /* iNav msp_protocol.h:136 */
#define MSP_FC_RX_CONFIG            44  /* iNav msp_protocol.h:142 */
#define MSP_FC_SET_RX_CONFIG        45  /* iNav msp_protocol.h:143 */
#define MSP_FC_ARMING_CONFIG        61  /* iNav msp_protocol.h:166 */
#define MSP_FC_SET_ARMING_CONFIG    62  /* iNav msp_protocol.h:167 */
#define MSP_FC_VTX_CONFIG           88  /* iNav msp_protocol.h:201 */
#define MSP_FC_ADVANCED_CONFIG      90  /* iNav msp_protocol.h:205 */
#define MSP_FC_SENSOR_CONFIG        96  /* iNav msp_protocol.h:214 */
#define MSP_FC_SET_SENSOR_CONFIG    97  /* iNav msp_protocol.h:215 */
#define MSP_FC_SENSOR_ALIGNMENT    126  /* iNav msp_protocol.h:261 */
#define MSP_FC_RAW_GPS             106  /* iNav msp_protocol.h:243 */
#define MSP_FC_COMP_GPS            107  /* iNav msp_protocol.h:244 */
#define MSP_FC_ALTITUDE            109  /* iNav msp_protocol.h:246 */
#define MSP_FC_ACTIVEBOXES         113  /* iNav msp_protocol.h:249 */
#define MSP_FC_SENSOR_STATUS       151  /* iNav msp_protocol.h:297 */

/*
 * MultiWii legacy battery ids.  iNav 6.0 REMOVED both: msp_protocol.h defines
 * no MSP_BATTERY_CONFIG/MSP_SET_BATTERY_CONFIG and fc_msp.c has no handler
 * (only MSP2_INAV_BATTERY_CONFIG 0x2005 / 0x2006 exist).  They stay registered
 * with an empty payload because a Configurator may still probe the ids; the
 * layout is unconfirmed, see the TODO in msp_fc.c.
 */
#define MSP_FC_BATTERY_CONFIG       32
#define MSP_FC_SET_BATTERY_CONFIG   33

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
#define MSP2_INAV_SAFEHOME          0x2038  /* iNav msp_protocol_v2_inav.h:84 */
#define MSP2_INAV_MISC2             0x203A  /* iNav msp_protocol_v2_inav.h:87 */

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

/* iNav armingFlags bits (iNav/6.0/src/main/fc/runtime_config.h:22-32). */
#define MSP_FC_ARMING_FLAG_ARMED                 0x00000004u
#define MSP_FC_ARMING_DISABLED_BOXFAILSAFE       0x00010000u
#define MSP_FC_ARMING_DISABLED_BOXKILLSWITCH     0x00020000u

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
bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                           int32_t *yawCdeg, bool *valid);

/* MSP_RC source. Fills up to MSP_FC_RC_CHANNELS microseconds values (1000..
 * 2000 us) and returns the number of channels present; 0 means no frame.
 * rssi is written when non-NULL (0..100). */
uint8_t mspFcSnapshotRc(uint16_t *us, uint8_t *rssi);

/* MSP_SERVO source. Fills up to MSP_FC_MAX_SERVO_CHANNELS pulse widths and
 * returns the count; 0 means no outputs. */
uint8_t mspFcSnapshotServo(uint16_t *pulseUs);

/* MSP_STATUS source. Returns the legacy flightModeFlags word. */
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
 * iNav/6.0/src/main/fc/fc_msp_box.c:371-444). This firmware replies BOXIDS in
 * boxId_e order, so the internal rcModesGetBoxMask() is already in that
 * order. */
uint32_t mspFcSnapshotActiveBoxes(void);

/* MSP2_INAV_STATUS armingFlags. The strong implementation reports ARMED plus
 * the box-driven arming block reasons; 0 means disarmed with no block. */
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

/* MSP_EEPROM_WRITE (250) persistence hook. Called once per request with no
 * payload. Returns true when the parameters were persisted. The weak default
 * is a no-op that returns true, so targets without a storage backend stay
 * safe. The handler never reboots; the Configurator may reboot after the
 * empty ACK. */
bool mspFcSaveConfig(void);
