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

/* MSP_STATUS flightModeFlags bits (MultiWii/iNav legacy assignment). */
#define MSP_FC_FLAG_ARM     0x00000001u
#define MSP_FC_FLAG_ANGLE   0x00000002u
#define MSP_FC_FLAG_NAV_RTH 0x00004000u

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
