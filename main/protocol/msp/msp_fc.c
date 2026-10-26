/*
 * MSP Flight Controller Command Handler
 *
 * Fills response payloads for the iNav Configurator command set.
 * Framing and CRC are the caller's job (msp_protocol.c).
 *
 * Contract: docs/fc/components/p1-msp-fc.md
 */

#include "msp_fc.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "fc/rc_modes.h"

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
#define MSP_FC_SERVO         103
#define MSP_FC_MOTOR         104
#define MSP_FC_RC            105
#define MSP_FC_ATTITUDE      108
#define MSP_FC_ANALOG        110
#define MSP_FC_BOXNAMES      117
#define MSP_FC_BOXIDS        119
#define MSP_FC_UID           160
#define MSP_FC_EEPROM_WRITE  250
#define MSP2_PID             0x2030
#define MSP2_PID_TERM_COUNT  4

#define MSP_FC_STATUS_CYCLE_TIME 2000
#define MSP_FC_SENSOR_IMU        0x0001
#define MSP_FC_STATUS_PROFILE    0
#define MSP_FC_ANALOG_MAX_VBAT   255
#define MSP_FC_RC_MIN_US         1000
#define MSP_FC_RC_MAX_US         2000
#define MSP_FC_MIXER_CUSTOM_AIRPLANE 24

#define MSP_FC_API_PROTOCOL  0
#define MSP_FC_API_MAJOR     2
#define MSP_FC_API_MINOR     5
#define MSP_FC_VERSION_MAJOR 0
#define MSP_FC_VERSION_MINOR 1
#define MSP_FC_VERSION_PATCH 0
#define MSP_FC_HW_REVISION   1

static const char s_fcVariant[4] = {'S', 'I', 'N', 'V'};
static const char s_boardName[4] = {'G', 'Y', '8', '7'};
static const char s_buildDate[11] = "Oct 22 2026";
static const char s_buildTime[8] = "15:00:00";
static const char s_buildHash[7] = "local01";

static int32_t s_lastRollCdeg;
static int32_t s_lastPitchCdeg;
static int32_t s_lastYawCdeg;

__attribute__((weak)) bool mspFcSnapshotImu(imuSample_t *out)
{
    (void)out;
    return false;
}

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

static void putI16(uint8_t *dst, int32_t value)
{
    if (value > INT16_MAX) {
        value = INT16_MAX;
    } else if (value < INT16_MIN) {
        value = INT16_MIN;
    }
    putU16(dst, (uint16_t)(int16_t)value);
}

static uint8_t servoCount(void)
{
    uint16_t pulses[MSP_FC_MAX_SERVO_CHANNELS];
    uint8_t count = mspFcSnapshotServo(pulses);

    return count > MSP_FC_MAX_SERVO_CHANNELS ? MSP_FC_MAX_SERVO_CHANNELS
                                             : count;
}

static int boxNamesLength(void)
{
    int length = 0;

    for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {
        length += (int)strlen(rcModesBoxName((boxId_e)i)) + 1;
    }
    return length;
}

/* Returns the payload length, or -1 for an unsupported command. */
static int payloadSize(uint16_t cmd)
{
    switch (cmd) {
    case MSP_FC_API_VERSION:
        return 3;
    case MSP_FC_VARIANT:
        return 4;
    case MSP_FC_VERSION:
        return 3;
    case MSP_FC_BOARD_INFO:
        return 6;
    case MSP_FC_BUILD_INFO:
        return 26;
    case MSP_FC_MODE_RANGES:
        return (int)rcModesUsedConditionCount() * 4;
    case MSP_FC_SET_MODE_RANGE:
        return 0;
    case MSP_FC_MIXER:
        return 1;
    case MSP_FC_STATUS:
        return 11;
    case MSP_FC_RAW_IMU:
        return 18;
    case MSP_FC_SERVO:
        return (int)servoCount() * 2;
    case MSP_FC_MOTOR:
        return MSP_FC_MOTOR_COUNT * 2;
    case MSP_FC_RC:
        return MSP_FC_RC_CHANNELS * 2 + 1;
    case MSP_FC_ATTITUDE:
        return 6;
    case MSP_FC_ANALOG:
        return 6;
    case MSP_FC_BOXNAMES:
        return boxNamesLength();
    case MSP_FC_BOXIDS:
        return RC_MODES_BOX_COUNT;
    case MSP_FC_UID:
        return 12;
    case MSP_FC_EEPROM_WRITE:
        return 0;
    case MSP2_PID:
        return (int)PID_ITEM_COUNT * MSP2_PID_TERM_COUNT;
    default:
        return -1;
    }
}

static void writeApiVersion(uint8_t *reply)
{
    reply[0] = MSP_FC_API_PROTOCOL;
    reply[1] = MSP_FC_API_MAJOR;
    reply[2] = MSP_FC_API_MINOR;
}

static void writeFcVersion(uint8_t *reply)
{
    reply[0] = MSP_FC_VERSION_MAJOR;
    reply[1] = MSP_FC_VERSION_MINOR;
    reply[2] = MSP_FC_VERSION_PATCH;
}

static void writeBoardInfo(uint8_t *reply)
{
    memcpy(reply, s_boardName, sizeof(s_boardName));
    putU16(&reply[4], MSP_FC_HW_REVISION);
}

static void writeBuildInfo(uint8_t *reply)
{
    memcpy(reply, s_buildDate, sizeof(s_buildDate));
    memcpy(&reply[11], s_buildTime, sizeof(s_buildTime));
    memcpy(&reply[19], s_buildHash, sizeof(s_buildHash));
}

static bool imuAvailable(void)
{
    imuSample_t sample;

    return mspFcSnapshotImu(&sample);
}

static void writeStatus(uint8_t *reply)
{
    uint16_t sensorStatus = imuAvailable() ? MSP_FC_SENSOR_IMU : 0;

    putU16(&reply[0], MSP_FC_STATUS_CYCLE_TIME);
    putU16(&reply[2], 0);
    putU16(&reply[4], sensorStatus);
    putU32(&reply[6], mspFcSnapshotStatusFlags());
    reply[10] = MSP_FC_STATUS_PROFILE;
}

static void writeServo(uint8_t *reply)
{
    uint16_t pulses[MSP_FC_MAX_SERVO_CHANNELS];
    uint8_t count = servoCount();

    memset(pulses, 0, sizeof(pulses));
    if (count > 0) {
        (void)mspFcSnapshotServo(pulses);
    }
    for (uint8_t i = 0; i < count; i++) {
        putU16(&reply[i * 2], pulses[i]);
    }
}

static void writeRc(uint8_t *reply)
{
    uint16_t us[MSP_FC_RC_CHANNELS];
    uint8_t rssi = 0;
    uint8_t count;

    memset(us, 0, sizeof(us));
    count = mspFcSnapshotRc(us, &rssi);
    if (count > MSP_FC_RC_CHANNELS) {
        count = MSP_FC_RC_CHANNELS;
    }
    for (uint8_t i = 0; i < MSP_FC_RC_CHANNELS; i++) {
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
    reply[MSP_FC_RC_CHANNELS * 2] = rssi;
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
    reply[3] = analog.rssi;
    putU16(&reply[4], analog.ampsCentiAmp);
}

static void writeRawImu(uint8_t *reply)
{
    imuSample_t sample;

    memset(&sample, 0, sizeof(sample));
    if (mspFcSnapshotImu(&sample)) {
        putI16(&reply[0], sample.ax);
        putI16(&reply[2], sample.ay);
        putI16(&reply[4], sample.az);
        putI16(&reply[6], sample.gx);
        putI16(&reply[8], sample.gy);
        putI16(&reply[10], sample.gz);
    } else {
        memset(reply, 0, 12);
    }
    /* imuSample_t carries no magnetometer; mx/my/mz stay zero. */
    memset(&reply[12], 0, 6);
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

    putI16(&reply[0], roll / 10);
    putI16(&reply[2], pitch / 10);
    putI16(&reply[4], yaw / 10);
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

static void writeMixer(uint8_t *reply)
{
    reply[0] = MSP_FC_MIXER_CUSTOM_AIRPLANE;
}

static void writeBoxNames(uint8_t *reply)
{
    size_t offset = 0;

    for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {
        const char *name = rcModesBoxName((boxId_e)i);
        size_t length = strlen(name);

        memcpy(&reply[offset], name, length);
        offset += length;
        reply[offset++] = ';';
    }
}

static void writeBoxIds(uint8_t *reply)
{
    for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {
        reply[i] = rcModesBoxPermanentId((boxId_e)i);
    }
}

static void writeModeRanges(uint8_t *reply)
{
    size_t offset = 0;
    modeActivationCondition_t condition;

    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        if (!rcModesGetCondition(i, &condition)) {
            continue;
        }
        if ((unsigned)condition.modeId >= RC_MODES_BOX_COUNT) {
            continue;
        }
        reply[offset++] = rcModesBoxPermanentId(condition.modeId);
        reply[offset++] = condition.auxChannelIndex;
        reply[offset++] = condition.range.startStep;
        reply[offset++] = condition.range.endStep;
    }
}

static bool applyModeRange(const mspPacket_t *request)
{
    modeActivationCondition_t condition;
    boxId_e box;
    int slot = -1;

    if (request->dataSize != 4) {
        return false;
    }
    if (!rcModesBoxFromPermanentId(request->payload[0], &box)) {
        return false;
    }
    if (request->payload[1] >= MAX_MODE_ACTIVATION_CONDITION_COUNT ||
        request->payload[2] > MAX_MODE_RANGE_STEP ||
        request->payload[3] > MAX_MODE_RANGE_STEP) {
        return false;
    }

    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        modeActivationCondition_t current;

        if (rcModesGetCondition(i, &current) && current.modeId == box) {
            slot = (int)i;
            break;
        }
    }
    if (slot < 0) {
        for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
            modeActivationCondition_t current;

            if (rcModesGetCondition(i, &current) &&
                current.modeId == BOXID_NONE) {
                slot = (int)i;
                break;
            }
        }
    }
    if (slot < 0) {
        return false;
    }

    condition.modeId = box;
    condition.auxChannelIndex = request->payload[1];
    condition.range.startStep = request->payload[2];
    condition.range.endStep = request->payload[3];
    return rcModesSetCondition((uint8_t)slot, &condition);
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

bool mspFcHandle(const mspPacket_t *request, uint8_t *reply, int replySize,
                 int *replyLen)
{
    int size;

    if (replyLen == NULL) {
        return false;
    }
    *replyLen = 0;
    if (request == NULL || reply == NULL || replySize <= 0) {
        return false;
    }

    size = payloadSize(request->cmd);
    if (size < 0 || size > replySize) {
        return false;
    }

    switch (request->cmd) {
    case MSP_FC_API_VERSION:
        writeApiVersion(reply);
        break;
    case MSP_FC_VARIANT:
        memcpy(reply, s_fcVariant, sizeof(s_fcVariant));
        break;
    case MSP_FC_VERSION:
        writeFcVersion(reply);
        break;
    case MSP_FC_BOARD_INFO:
        writeBoardInfo(reply);
        break;
    case MSP_FC_BUILD_INFO:
        writeBuildInfo(reply);
        break;
    case MSP_FC_MODE_RANGES:
        writeModeRanges(reply);
        break;
    case MSP_FC_SET_MODE_RANGE:
        *replyLen = 0;
        return applyModeRange(request);
    case MSP_FC_MIXER:
        writeMixer(reply);
        break;
    case MSP_FC_STATUS:
        writeStatus(reply);
        break;
    case MSP_FC_RAW_IMU:
        writeRawImu(reply);
        break;
    case MSP_FC_SERVO:
        writeServo(reply);
        break;
    case MSP_FC_MOTOR:
        writeMotor(reply);
        break;
    case MSP_FC_RC:
        writeRc(reply);
        break;
    case MSP_FC_ATTITUDE:
        writeAttitude(reply);
        break;
    case MSP_FC_ANALOG:
        writeAnalog(reply);
        break;
    case MSP_FC_BOXNAMES:
        writeBoxNames(reply);
        break;
    case MSP_FC_BOXIDS:
        writeBoxIds(reply);
        break;
    case MSP_FC_UID:
        writeUid(reply);
        break;
    case MSP_FC_EEPROM_WRITE:
        /* Empty request and empty reply. Persistence is delegated to the
         * hook; the handler never reboots, the client may reboot after the
         * ACK. A false result means nothing was saved and no reply is sent. */
        *replyLen = 0;
        return mspFcSaveConfig();
    case MSP2_PID:
        writePidBank(reply);
        break;
    default:
        return false;
    }

    *replyLen = size;
    return true;
}

__attribute__((weak)) bool mspFcSnapshotPidBank(pidBank_t *out)
{
    (void)out;
    return false;
}
