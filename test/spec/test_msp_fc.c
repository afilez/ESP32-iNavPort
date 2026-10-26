#include "unity.h"
#include "msp_fc.h"
#include "msp_sensor.h"
#include "target_config.h"

#include "config/param.h"
#include "config/pg_registry.h"
#include "fc/rc_modes.h"
#include "nav/nmea.h"
#include "nav/position.h"

#include <stdint.h>
#include <string.h>

static bool s_imuAvailable;
static imuSample_t s_imuSample;
static bool s_attitudeHookEnabled;
static bool s_attitudeValid;
static int32_t s_rollCdeg;
static int32_t s_pitchCdeg;
static int32_t s_yawCdeg;
static uint8_t s_rcCount;
static uint16_t s_rcUs[MSP_FC_RC_CHANNELS];
static uint8_t s_rcRssi;
static uint8_t s_servoCount;
static uint16_t s_servoUs[MSP_FC_MAX_SERVO_CHANNELS];
static uint32_t s_statusFlags;
static bool s_analogValid;
static mspFcAnalog_t s_analog;
static bool s_uidValid;
static uint32_t s_uid[3];
static uint8_t s_motorCount;
static uint16_t s_motorUs[MSP_FC_MOTOR_COUNT];
static int s_saveCallCount;
static bool s_saveResult;
static pidBank_t s_pidBank;
static uint32_t s_nowMs;
static bool s_hasFix;
static gnssFix_t s_fix;
static bool s_hasPosition;
static position_t s_position;
static bool s_sensorHealthValid;
static mspFcSensorHealth_t s_sensorHealth;
static uint16_t s_cycleTimeUs;
static uint32_t s_activeBoxes;
static uint32_t s_armingFlags;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

bool gnssGetFix(gnssFix_t *out)
{
    if (!s_hasFix) {
        return false;
    }
    if (out != NULL) {
        *out = s_fix;
    }
    return true;
}

const position_t *positionGet(void)
{
    return s_hasPosition ? &s_position : NULL;
}

bool mspFcSnapshotImu(imuSample_t *out)
{
    if (!s_imuAvailable) {
        return false;
    }
    *out = s_imuSample;
    return true;
}

bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                           int32_t *yawCdeg, bool *valid)
{
    if (!s_attitudeHookEnabled) {
        return false;
    }
    *rollCdeg = s_rollCdeg;
    *pitchCdeg = s_pitchCdeg;
    *yawCdeg = s_yawCdeg;
    *valid = s_attitudeValid;
    return true;
}

uint8_t mspFcSnapshotRc(uint16_t *us, uint8_t *rssi)
{
    uint8_t count = s_rcCount > MSP_FC_RC_CHANNELS ? MSP_FC_RC_CHANNELS
                                                   : s_rcCount;

    if (us != NULL) {
        memcpy(us, s_rcUs, (size_t)count * sizeof(uint16_t));
    }
    if (rssi != NULL) {
        *rssi = s_rcRssi;
    }
    return s_rcCount;
}

uint8_t mspFcSnapshotServo(uint16_t *pulseUs)
{
    uint8_t count = s_servoCount > MSP_FC_MAX_SERVO_CHANNELS
                        ? MSP_FC_MAX_SERVO_CHANNELS
                        : s_servoCount;

    if (pulseUs != NULL) {
        memcpy(pulseUs, s_servoUs, (size_t)count * sizeof(uint16_t));
    }
    return s_servoCount;
}

uint32_t mspFcSnapshotStatusFlags(void)
{
    return s_statusFlags;
}

bool mspFcSnapshotAnalog(mspFcAnalog_t *out)
{
    if (!s_analogValid) {
        return false;
    }
    *out = s_analog;
    return true;
}

bool mspFcSnapshotUid(uint32_t uid[3])
{
    if (!s_uidValid) {
        return false;
    }
    memcpy(uid, s_uid, sizeof(s_uid));
    return true;
}

uint8_t mspFcSnapshotMotors(uint16_t *pulseUs)
{
    uint8_t count = s_motorCount > MSP_FC_MOTOR_COUNT ? MSP_FC_MOTOR_COUNT
                                                     : s_motorCount;

    if (pulseUs != NULL) {
        memcpy(pulseUs, s_motorUs, (size_t)count * sizeof(uint16_t));
    }
    return s_motorCount;
}

bool mspFcSaveConfig(void)
{
    s_saveCallCount++;
    return s_saveResult;
}

bool mspFcSnapshotPidBank(pidBank_t *out)
{
    if (out == NULL) {
        return false;
    }
    *out = s_pidBank;
    return true;
}

bool mspFcSnapshotSensorHealth(mspFcSensorHealth_t *out)
{
    if (!s_sensorHealthValid) {
        return false;
    }
    *out = s_sensorHealth;
    return true;
}

uint16_t mspFcSnapshotCycleTimeUs(void)
{
    return s_cycleTimeUs;
}

uint32_t mspFcSnapshotActiveBoxes(void)
{
    return s_activeBoxes;
}

uint32_t mspFcSnapshotArmingFlags(void)
{
    return s_armingFlags;
}

void setUp(void)
{
    s_imuAvailable = false;
    memset(&s_imuSample, 0, sizeof(s_imuSample));
    s_attitudeHookEnabled = false;
    s_attitudeValid = false;
    s_rollCdeg = 0;
    s_pitchCdeg = 0;
    s_yawCdeg = 0;
    s_rcCount = 0;
    memset(s_rcUs, 0, sizeof(s_rcUs));
    s_rcRssi = 0;
    s_servoCount = 0;
    memset(s_servoUs, 0, sizeof(s_servoUs));
    s_statusFlags = 0;
    s_analogValid = false;
    memset(&s_analog, 0, sizeof(s_analog));
    s_uidValid = false;
    memset(s_uid, 0, sizeof(s_uid));
    s_motorCount = 0;
    memset(s_motorUs, 0, sizeof(s_motorUs));
    s_saveCallCount = 0;
    s_saveResult = true;
    memset(&s_pidBank, 0, sizeof(s_pidBank));
    s_nowMs = 0;
    s_hasFix = false;
    memset(&s_fix, 0, sizeof(s_fix));
    s_hasPosition = false;
    memset(&s_position, 0, sizeof(s_position));
    s_sensorHealthValid = false;
    memset(&s_sensorHealth, 0, sizeof(s_sensorHealth));
    s_cycleTimeUs = 0;
    s_activeBoxes = 0;
    s_armingFlags = 0;
    mspPacketReset();
    mspSensorInit();
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(rcModesInit());
}

void tearDown(void)
{
}

static void expectReply(uint16_t cmd, const uint8_t *expected, int expectedLen)
{
    mspPacket_t request;
    uint8_t reply[256];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = cmd;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(expectedLen, replyLen);
    if (expectedLen > 0) {
        TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, (size_t)expectedLen);
    }
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[expectedLen]);
}

static void test_api_version(void)
{
    const uint8_t expected[] = {0, 2, 5};
    expectReply(1, expected, 3);
}

static void test_fc_variant(void)
{
    /* iNav Configurator keys on this exact 4-byte family identifier
     * (iNav/6.0/src/main/build/version.h:21). */
    const uint8_t expected[] = {'I', 'N', 'A', 'V'};

    expectReply(2, expected, 4);
    TEST_ASSERT_EQUAL_INT(0, memcmp(expected, "INAV", 4));
}

static void test_fc_version(void)
{
    const uint8_t expected[] = {8, 0, 0};
    expectReply(3, expected, 3);
}

static void test_board_info(void)
{
    /* iNav/7.1/src/main/fc/fc_msp.c:368 (checked out in iNav/6.0) writes
     * identifier(4) + hardwareRevision(u16) + osdUsed(u8) +
     * commCapabilities(u8) + targetNameLength(u8) + targetName. Configurator
     * 8.0.1 reads those trailing fields for any firmware newer than 4.1.0,
     * so the short 6-byte reply used to abort the connect chain. */
    const uint8_t expected[] = {
        'G', 'Y', '8', '7',
        0x01, 0x00,                          /* hardware revision 1 */
        0x00,                                /* osdUsed: no OSD hardware */
        0x01,                                /* commCapabilities: VCP only */
        0x07,                                /* target name length */
        'F', 'C', '_', 'G', 'Y', '8', '7',   /* TARGET_NAME */
    };

    expectReply(4, expected, 16);
}

static void test_build_info(void)
{
    /* iNav/7.1/src/main/build/version.h:28-34 sizes the parts as 11 + 8 + 8
     * (BUILD_DATE_LENGTH, BUILD_TIME_LENGTH, GIT_SHORT_REVISION_LENGTH). */
    const uint8_t expected[] = "Oct 22 2026" "15:00:00" "local000";
    expectReply(5, expected, 27);
}

static void test_status_with_imu(void)
{
    const uint8_t expected[] = {0xD0, 0x07, 0x00, 0x00, 0x01, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0x00};

    s_imuAvailable = true;
    expectReply(101, expected, 11);
}

static void test_status_without_imu(void)
{
    const uint8_t expected[] = {0xD0, 0x07, 0x00, 0x00, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0x00};

    expectReply(101, expected, 11);
}

static void test_raw_imu_with_snapshot(void)
{
    const uint8_t expected[] = {0x01, 0x00, 0xFE, 0xFF, 0x03, 0x00,
                                0xFC, 0xFF, 0x05, 0x00, 0xFA, 0xFF,
                                0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    s_imuAvailable = true;
    s_imuSample.ax = 1;
    s_imuSample.ay = -2;
    s_imuSample.az = 3;
    s_imuSample.gx = -4;
    s_imuSample.gy = 5;
    s_imuSample.gz = -6;
    expectReply(102, expected, 18);
}

static void test_raw_imu_without_snapshot(void)
{
    const uint8_t expected[18] = {0};

    expectReply(102, expected, 18);
}

static void test_attitude_zero_when_never_valid(void)
{
    const uint8_t expected[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    expectReply(108, expected, 6);
}

static void test_attitude_conversion(void)
{
    const uint8_t expected[] = {0x9C, 0xFF, 0x84, 0x03, 0x0C, 0x00};

    s_attitudeHookEnabled = true;
    s_attitudeValid = true;
    s_rollCdeg = -1000;
    s_pitchCdeg = 9000;
    s_yawCdeg = 1234;
    expectReply(108, expected, 6);
}

static void test_attitude_yaw_is_whole_degrees(void)
{
    const uint8_t positive[] = {0, 0, 0, 0, 43, 0};
    const uint8_t negative[] = {0, 0, 0, 0, 0x5E, 0x01};

    s_attitudeHookEnabled = true;
    s_attitudeValid = true;
    s_rollCdeg = 0;
    s_pitchCdeg = 0;

    s_yawCdeg = 4370;
    expectReply(108, positive, 6);

    s_yawCdeg = -1000;
    expectReply(108, negative, 6);
}

static void test_attitude_keeps_last_when_invalid(void)
{
    const uint8_t expected[] = {0x9C, 0xFF, 0x84, 0x03, 0x0C, 0x00};

    s_attitudeHookEnabled = true;
    s_attitudeValid = true;
    s_rollCdeg = -1000;
    s_pitchCdeg = 9000;
    s_yawCdeg = 1234;
    expectReply(108, expected, 6);

    s_attitudeValid = false;
    s_rollCdeg = 5000;
    s_pitchCdeg = 5000;
    s_yawCdeg = 5000;
    expectReply(108, expected, 6);
}

static void test_status_flags(void)
{
    const uint8_t expected[] = {0xD0, 0x07, 0x00, 0x00, 0x01, 0x00,
                                0x01, 0x40, 0x00, 0x00, 0x00};

    s_imuAvailable = true;
    s_statusFlags = 0x00004001u;
    expectReply(101, expected, 11);
}

static void test_servo_five_channels(void)
{
    const uint8_t expected[] = {0xE8, 0x03, 0xDC, 0x05, 0xD0, 0x07,
                                0xD2, 0x04, 0xF1, 0x06};

    s_servoCount = 5;
    s_servoUs[0] = 1000;
    s_servoUs[1] = 1500;
    s_servoUs[2] = 2000;
    s_servoUs[3] = 1234;
    s_servoUs[4] = 1777;
    expectReply(103, expected, 10);
}

static void test_servo_absent_is_empty(void)
{
    const uint8_t expected[] = {0xAA};

    expectReply(103, expected, 0);
}

static void test_servo_count_clamped(void)
{
    const uint8_t expected[] = {0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
                                0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
                                0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
                                0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03};

    for (uint8_t i = 0; i < MSP_FC_MAX_SERVO_CHANNELS; i++) {
        s_servoUs[i] = 1000;
    }
    s_servoCount = 200;
    expectReply(103, expected, 24);
}

static void test_servo_reply_too_small(void)
{
    mspPacket_t request;
    uint8_t reply[4] = {0xAA, 0xAA, 0xAA, 0xAA};
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 103;
    s_servoCount = 5;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, 4, &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    for (size_t i = 0; i < sizeof(reply); i++) {
        TEST_ASSERT_EQUAL_HEX8(0xAA, reply[i]);
    }
}

static void test_rc_sixteen_channels(void)
{
    const uint8_t expected[] = {
        0xE8, 0x03, 0xF2, 0x03, 0xFC, 0x03, 0x06, 0x04,
        0x10, 0x04, 0x1A, 0x04, 0x24, 0x04, 0x2E, 0x04,
        0x38, 0x04, 0x42, 0x04, 0x4C, 0x04, 0x56, 0x04,
        0x60, 0x04, 0x6A, 0x04, 0x74, 0x04, 0x7E, 0x04,
        0x58};

    s_rcCount = MSP_FC_RC_CHANNELS;
    for (uint8_t i = 0; i < MSP_FC_RC_CHANNELS; i++) {
        s_rcUs[i] = (uint16_t)(1000 + i * 10);
    }
    s_rcRssi = 88;
    expectReply(105, expected, 33);
}

static void test_rc_absent_is_zero(void)
{
    const uint8_t expected[33] = {0};

    expectReply(105, expected, 33);
}

static void test_rc_clamps_and_keeps_absent_zero(void)
{
    const uint8_t expected[33] = {0xE8, 0x03, 0xD0, 0x07, [32] = 0x05};

    s_rcCount = 3;
    s_rcUs[0] = 900;
    s_rcUs[1] = 2500;
    s_rcUs[2] = 0;
    s_rcRssi = 5;
    expectReply(105, expected, 33);
}

static void test_analog_values(void)
{
    const uint8_t expected[] = {0x7B, 0xD7, 0x11, 0x58, 0xD2, 0x04};

    s_analogValid = true;
    s_analog.vbatDeciVolt = 123;
    s_analog.mahDrawn = 4567;
    s_analog.rssi = 88;
    s_analog.ampsCentiAmp = 1234;
    expectReply(110, expected, 6);
}

static void test_analog_absent_is_zero(void)
{
    const uint8_t expected[6] = {0};

    expectReply(110, expected, 6);
}

static void test_analog_vbat_clamped(void)
{
    const uint8_t expected[] = {0xFF, 0x00, 0x00, 0x00, 0x00, 0x00};

    s_analogValid = true;
    s_analog.vbatDeciVolt = 300;
    expectReply(110, expected, 6);
}

static void test_uid_default_zero(void)
{
    const uint8_t expected[12] = {0};

    expectReply(160, expected, 12);
}

static void test_uid_values_little_endian(void)
{
    const uint8_t expected[] = {0x44, 0x33, 0x22, 0x11, 0xDD, 0xCC,
                                0xBB, 0xAA, 0x04, 0x03, 0x02, 0x01};

    s_uidValid = true;
    s_uid[0] = 0x11223344u;
    s_uid[1] = 0xAABBCCDDu;
    s_uid[2] = 0x01020304u;
    expectReply(160, expected, 12);
}

static void test_motor_absent_is_zero(void)
{
    const uint8_t expected[MSP_FC_MOTOR_COUNT * 2] = {0};

    expectReply(104, expected, MSP_FC_MOTOR_COUNT * 2);
}

static void test_motor_outputs_padded_to_eight(void)
{
    const uint8_t expected[MSP_FC_MOTOR_COUNT * 2] = {0xE8, 0x03, 0xDC, 0x05,
                                                      0xD0, 0x07};

    s_motorCount = 3;
    s_motorUs[0] = 1000;
    s_motorUs[1] = 1500;
    s_motorUs[2] = 2000;
    expectReply(104, expected, MSP_FC_MOTOR_COUNT * 2);
}

static void test_motor_count_clamped(void)
{
    const uint8_t expected[MSP_FC_MOTOR_COUNT * 2] = {
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03};

    for (uint8_t i = 0; i < MSP_FC_MOTOR_COUNT; i++) {
        s_motorUs[i] = 1000;
    }
    s_motorCount = 200;
    expectReply(104, expected, MSP_FC_MOTOR_COUNT * 2);
}

static void test_mixer_custom_airplane(void)
{
    const uint8_t expected[] = {24};

    expectReply(42, expected, 1);
}

static void test_box_names(void)
{
    const uint8_t expected[] =
        "ARM;ANGLE;HORIZON;NAV ALTHOLD;NAV RTH;NAV POSHOLD;MANUAL;"
        "FAILSAFE;NAV WP;AIR MODE;KILLSWITCH;";

    expectReply(116, expected, (int)sizeof(expected) - 1);
}

static void test_box_ids_match_names_order(void)
{
    const uint8_t expected[] = {0, 1, 2, 3, 10, 11, 12, 27, 28, 29, 38};

    expectReply(119, expected, (int)sizeof(expected));
}

static void test_box_names_include_supported_boxes(void)
{
    mspPacket_t request;
    char names[160];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(names, 0, sizeof(names));
    request.cmd = 116;

    TEST_ASSERT_TRUE(mspFcHandle(&request, (uint8_t *)names, (int)sizeof(names),
                                 &replyLen));
    names[replyLen] = '\0';
    TEST_ASSERT_NOT_NULL(strstr(names, "HORIZON"));
    TEST_ASSERT_NOT_NULL(strstr(names, "NAV POSHOLD"));
    TEST_ASSERT_NOT_NULL(strstr(names, "KILLSWITCH"));
    TEST_ASSERT_NULL(strstr(names, "USER"));
}

static void test_box_names_and_ids_consistent(void)
{
    mspPacket_t request;
    char names[160];
    uint8_t ids[16];
    int namesLen = -1;
    int idsLen = -1;
    int nameCount = 0;

    memset(&request, 0, sizeof(request));
    memset(names, 0, sizeof(names));
    request.cmd = 116;
    TEST_ASSERT_TRUE(mspFcHandle(&request, (uint8_t *)names, (int)sizeof(names),
                                 &namesLen));
    request.cmd = 119;
    TEST_ASSERT_TRUE(mspFcHandle(&request, ids, (int)sizeof(ids), &idsLen));

    for (int i = 0; i < namesLen; i++) {
        if (names[i] == ';') {
            nameCount++;
        }
    }
    TEST_ASSERT_EQUAL_INT(nameCount, idsLen);
    TEST_ASSERT_EQUAL_HEX8(';', names[namesLen - 1]);
}

static void test_mode_ranges_default_payload(void)
{
    const uint8_t expected[] = {
        0, 0, 24, 48,
    };

    expectReply(34, expected, (int)sizeof(expected));
}

static void test_set_mode_range_writes_slot(void)
{
    mspPacket_t request;
    uint8_t reply[16];
    int replyLen = -1;
    const uint8_t expected[] = {
        0, 0, 24, 48,
        12, 3, 10, 20,
    };

    memset(&request, 0, sizeof(request));
    request.cmd = 35;
    request.dataSize = 4;
    request.payload[0] = 12;
    request.payload[1] = 3;
    request.payload[2] = 10;
    request.payload[3] = 20;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    expectReply(34, expected, (int)sizeof(expected));
}

static void test_set_mode_range_rejects_bounds(void)
{
    mspPacket_t request;
    uint8_t reply[16];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 35;
    request.dataSize = 4;

    request.payload[0] = 0;
    request.payload[1] = 0;
    request.payload[2] = 49;
    request.payload[3] = 48;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[2] = 0;
    request.payload[3] = 49;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[1] = 12;
    request.payload[3] = 48;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[1] = 0;
    request.payload[0] = 99;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[0] = 0;
    request.dataSize = 3;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
}

static void test_msp2_pid_payload_is_44_bytes(void)
{
    mspPacket_t request;
    uint8_t reply[64];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2030;
    s_pidBank.pid[PID_ROLL].P = 3277;
    s_pidBank.pid[PID_ROLL].I = 6554;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(44, replyLen);
    TEST_ASSERT_EQUAL_HEX8(50, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(100, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[2]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[3]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[4]);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[44]);
}

static void test_msp2_pid_item_order(void)
{
    mspPacket_t request;
    uint8_t reply[64];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2030;
    s_pidBank.pid[PID_ROLL].P = pidGainFromWire(11);
    s_pidBank.pid[PID_POS_HEADING].FF = pidGainFromWire(99);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(44, replyLen);
    /* roll P is the first byte, pos_heading FF the last. */
    TEST_ASSERT_EQUAL_HEX8(11, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(99, reply[43]);
    for (int i = 1; i < 43; i++) {
        TEST_ASSERT_EQUAL_HEX8(0, reply[i]);
    }
}

static void test_msp2_pid_clamps_gain_above_255(void)
{
    mspPacket_t request;
    uint8_t reply[64];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2030;
    s_pidBank.pid[PID_ROLL].P = (q16_t)(1L << 16);
    s_pidBank.pid[PID_ROLL].I = 19661;
    s_pidBank.pid[PID_YAW].P = 19661;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(44, replyLen);
    TEST_ASSERT_EQUAL_HEX8(255, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(255, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(255, reply[8]);
}

static void test_msp2_pid_reply_too_small(void)
{
    mspPacket_t request;
    uint8_t reply[43];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2030;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void test_unknown_command_writes_nothing(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 152;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    for (size_t i = 0; i < sizeof(reply); i++) {
        TEST_ASSERT_EQUAL_HEX8(0xAA, reply[i]);
    }
}

static void test_reply_size_zero(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 1;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, 0, &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    for (size_t i = 0; i < sizeof(reply); i++) {
        TEST_ASSERT_EQUAL_HEX8(0xAA, reply[i]);
    }
}

static void test_attitude_reply_size_two(void)
{
    mspPacket_t request;
    uint8_t reply[2] = {0xAA, 0xAA};
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 108;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, 2, &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[1]);
}

static void test_eeprom_write_calls_hook_once(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 250;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void test_eeprom_write_failure_returns_false(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 250;
    s_saveResult = false;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void test_eeprom_write_ignores_payload(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 250;
    request.dataSize = 4;
    memset(request.payload, 0xFF, request.dataSize);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void putU32Test(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFF);
    dst[1] = (uint8_t)((value >> 8) & 0xFF);
    dst[2] = (uint8_t)((value >> 16) & 0xFF);
    dst[3] = (uint8_t)((value >> 24) & 0xFF);
}

static int findParamIndexByName(const char *name)
{
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        if (def != NULL && strcmp(def->name, name) == 0) {
            return i;
        }
    }
    return -1;
}

/* Send a request with a payload and compare the whole reply. */
static void expectReplyWithPayload(uint16_t cmd, const uint8_t *payload,
                                   uint16_t payloadLen, const uint8_t *expected,
                                   int expectedLen)
{
    mspPacket_t request;
    uint8_t reply[256];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = cmd;
    if (payloadLen > 0) {
        memcpy(request.payload, payload, payloadLen);
    }
    request.dataSize = payloadLen;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(expectedLen, replyLen);
    if (expectedLen > 0) {
        TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, (size_t)expectedLen);
    }
    if (expectedLen < (int)sizeof(reply)) {
        TEST_ASSERT_EQUAL_HEX8(0xAA, reply[expectedLen]);
    }
}

/* Run a request and return the reply length, or -1 when it is rejected. */
static int runRequest(uint16_t cmd, const uint8_t *payload, uint16_t payloadLen,
                      uint8_t *reply, int replySize)
{
    mspPacket_t request;
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = cmd;
    if (payloadLen > 0) {
        memcpy(request.payload, payload, payloadLen);
    }
    request.dataSize = payloadLen;
    if (!mspFcHandle(&request, reply, replySize, &replyLen)) {
        return -1;
    }
    return replyLen;
}

static void test_command_table_names(void)
{
    TEST_ASSERT_EQUAL_STRING("MSP_API_VERSION", mspFcCommandName(1));
    TEST_ASSERT_EQUAL_STRING("MSP_SERVO_CONFIGURATIONS",
                             mspFcCommandName(MSP_FC_SERVO_CONFIGURATIONS));
    TEST_ASSERT_EQUAL_STRING("MSP2_COMMON_SETTING_INFO",
                             mspFcCommandName(MSP2_COMMON_SETTING_INFO));
    TEST_ASSERT_EQUAL_STRING("MSP2_INAV_MIXER",
                             mspFcCommandName(MSP2_INAV_MIXER));
    TEST_ASSERT_NULL(mspFcCommandName(999));
}

static void test_feature_config_mask(void)
{
    /* iNav MSP_FEATURE (36), fc_msp.c:974 writes one uint32 feature mask. */
    const uint8_t expected[] = {0x00, 0x04, 0x01, 0x10};

    expectReply(MSP_FC_FEATURE, expected, (int)sizeof(expected));
}

static void test_status_ex_payload(void)
{
    /* 2 + 2 + 2 + 4 + 1 + 2 + 2 + 1 = 16 bytes, fc_msp.c:428-449. */
    const uint8_t expected[] = {
        0xD0, 0x07,             /* cycle time 2000 */
        0x00, 0x00,             /* I2C error count */
        0x01, 0x00,             /* sensor status: accelerometer */
        0x01, 0x00, 0x00, 0x00, /* box mode flags: ARM */
        0x00,                   /* config profile */
        0x00, 0x00,             /* average system load */
        0x04, 0x00,             /* arming flags: ARMED (1 << 2) */
        0x00                    /* accelerometer calibration axis flags */
    };

    s_imuAvailable = true;
    s_statusFlags = MSP_FC_FLAG_ARM;
    expectReply(MSP_FC_STATUS_EX, expected, (int)sizeof(expected));
}

static void test_status_ex_disarmed(void)
{
    const uint8_t expected[] = {
        0xD0, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };

    expectReply(MSP_FC_STATUS_EX, expected, (int)sizeof(expected));
}

static void test_servo_configurations_payload(void)
{
    mspPacket_t request;
    uint8_t reply[256];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = MSP_FC_SERVO_CONFIGURATIONS;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    /* 9 mixer channels * 14 bytes; still inside the MSPv1 length byte. */
    TEST_ASSERT_EQUAL_INT(9 * 14, replyLen);

    /* Channel 0: neutral 1500, rate 500 us -> 1000..2000, rate +100. */
    const uint8_t channel0[] = {
        0xE8, 0x03, 0xD0, 0x07, 0xDC, 0x05, 0x64, 0x00,
        0x00, 0xFF, 0x00, 0x00, 0x00, 0x00
    };

    TEST_ASSERT_EQUAL_HEX8_ARRAY(channel0, reply, sizeof(channel0));

    /* Channel 2 is throttle: neutral 1000, rate 1000 us -> 0..2000. */
    const uint8_t channel2[] = {
        0x00, 0x00, 0xD0, 0x07, 0xE8, 0x03, 0x64, 0x00,
        0x00, 0xFF, 0x00, 0x00, 0x00, 0x00
    };

    TEST_ASSERT_EQUAL_HEX8_ARRAY(channel2, &reply[2 * 14], sizeof(channel2));
    /* Channel 3 is yaw: neutral 1500, rate 500 us -> 1000..2000. */
    TEST_ASSERT_EQUAL_HEX8_ARRAY(channel0, &reply[3 * 14], 6);
}

static void test_set_servo_configuration_writes_mix_params(void)
{
    uint8_t request[15] = {0};
    uint8_t reply[192];
    int32_t value = 0;

    request[0] = 0;                 /* servo index */
    request[1] = 0x4C;              /* min 1100 */
    request[2] = 0x04;
    request[3] = 0x6C;              /* max 1900 */
    request[4] = 0x07;
    request[5] = 0xDC;              /* middle 1500 */
    request[6] = 0x05;
    request[7] = 0xFF;              /* rate -1 -> reverse */
    request[8] = 0;
    request[9] = 0;
    request[10] = 255;
    request[11] = 0;                /* ignored u32 */
    request[12] = 0;
    request[13] = 0;
    request[14] = 0;

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                        sizeof(request), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("mix_0_neutral", &value));
    TEST_ASSERT_EQUAL_INT(1500, value);
    TEST_ASSERT_TRUE(paramGet("mix_0_rate", &value));
    TEST_ASSERT_EQUAL_INT(400 << 16, value);
    TEST_ASSERT_TRUE(paramGet("mix_0_reverse", &value));
    TEST_ASSERT_EQUAL_INT(1, value);

    /* Reading the same slot back must round-trip through the same mapping. */
    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(9 * 14, runRequest(MSP_FC_SERVO_CONFIGURATIONS, NULL, 0,
                                             reply, sizeof(reply)));
    const uint8_t channel0[] = {
        0x4C, 0x04, 0x6C, 0x07, 0xDC, 0x05, 0x9C, 0x00,
        0x00, 0xFF, 0x00, 0x00, 0x00, 0x00
    };

    TEST_ASSERT_EQUAL_HEX8_ARRAY(channel0, reply, sizeof(channel0));
}

static void test_set_servo_configuration_rejects_bad_frames(void)
{
    uint8_t request[15] = {0};
    uint8_t reply[192];
    int32_t value = 0;

    /* min 0, max 2000, middle 1500: a valid frame used as the baseline. */
    request[1] = 0x00;
    request[3] = 0xD0;
    request[4] = 0x07;
    request[5] = 0xDC;
    request[6] = 0x05;
    request[7] = 100;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                        sizeof(request), reply, sizeof(reply)));

    /* Wrong length. */
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request) - 1, reply,
                                         sizeof(reply)));

    /* Servo index outside the 9 mixer channels. */
    request[0] = 9;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request), reply, sizeof(reply)));

    /* Empty travel: max == middle. */
    request[0] = 0;
    request[3] = 0xDC;
    request[4] = 0x05;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request), reply, sizeof(reply)));

    /* Travel wider than the PWM range can express in Q16 microseconds. */
    request[3] = 0xFF;
    request[4] = 0xFF;
    request[5] = 0x00;
    request[6] = 0x00;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request), reply, sizeof(reply)));

    /* The rejected writes must not have changed the first slot. */
    TEST_ASSERT_TRUE(paramGet("mix_0_neutral", &value));
    TEST_ASSERT_EQUAL_INT(1500, value);
    TEST_ASSERT_TRUE(paramGet("mix_0_rate", &value));
    TEST_ASSERT_EQUAL_INT(500 << 16, value);
}

static void test_set_mixer_accepts_fixed_wing_index(void)
{
    uint8_t request = 24; /* MIXER_CUSTOM_AIRPLANE, fixed wing */
    uint8_t reply[8];

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_MIXER, &request, 1, reply,
                                        sizeof(reply)));
}

static void test_set_mixer_rejects_unknown_index(void)
{
    uint8_t request = 3; /* QuadX: no fixed-wing table entry in this firmware */
    uint8_t reply[8];

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_MIXER, &request, 1, reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_MIXER, &request, 0, reply,
                                         sizeof(reply)));
}

static void test_msp2_inav_mixer_payload(void)
{
    /* fc_msp.c:1493: u8,u8,u8,u8,u8,u16,u8,u8 = 9 bytes. */
    const uint8_t expected[] = {
        0x00, /* motorDirectionInverted */
        0x00,
        0x00, /* motorstopOnLow */
        0x01, /* PLATFORM_AIRPLANE, flight/mixer.h:39 */
        0x00, /* hasFlaps */
        0x18, 0x00, /* appliedMixerPreset 24 (fixed wing) */
        0x00, /* MAX_SUPPORTED_MOTORS: the bridge drives servos only */
        0x09  /* MAX_SUPPORTED_SERVOS: 9 mixer channels */
    };

    expectReply(MSP2_INAV_MIXER, expected, (int)sizeof(expected));
}

static void test_setting_info_att_kp(void)
{
    /* fc_msp.c:3428: name, pgid, type, section, mode, min, max, index,
     * profile, profileCount, value. */
    const uint8_t payload[] = "att_kp";
    const uint8_t expected[] = {
        'a', 't', 't', '_', 'k', 'p', 0x00,
        0xD1, 0x07,             /* PG 2001 (attitude tuning, INVENTED) */
        0x04,                   /* VAR_UINT32 */
        0x00,                   /* MASTER_VALUE */
        0x00,                   /* MODE_DIRECT */
        0x00, 0x00, 0x00, 0x80, /* INT32_MIN */
        0xFF, 0xFF, 0xFF, 0x7F, /* INT32_MAX */
        0x00, 0x00,             /* setting index 0 */
        0x00, 0x00,             /* profile 0, count 0 */
        0x00, 0x80, 0x00, 0x00  /* value 32768 */
    };

    TEST_ASSERT_EQUAL_INT(0, findParamIndexByName("att_kp"));
    expectReplyWithPayload(MSP2_COMMON_SETTING_INFO, payload,
                           (uint16_t)sizeof(payload), expected,
                           (int)sizeof(expected));
}

static void test_setting_info_pwm_min_us(void)
{
    const uint8_t payload[] = "pwm_min_us";
    uint8_t reply[64];
    int replyLen;
    int index = findParamIndexByName("pwm_min_us");

    TEST_ASSERT_TRUE(index >= 0);
    replyLen = runRequest(MSP2_COMMON_SETTING_INFO, payload,
                          (uint16_t)sizeof(payload), reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(32, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY("pwm_min_us", reply, 11);
    TEST_ASSERT_EQUAL_HEX8(0xD2, reply[11]); /* PG 2002 (pwm, INVENTED) */
    TEST_ASSERT_EQUAL_HEX8(0x07, reply[12]);
    TEST_ASSERT_EQUAL_HEX8(0x04, reply[13]); /* VAR_UINT32 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[14]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[15]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[16]); /* min 0 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[17]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[18]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[19]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[20]); /* max 65535 */
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[21]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[22]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[23]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(index & 0xFF), reply[24]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)((index >> 8) & 0xFF), reply[25]);
    TEST_ASSERT_EQUAL_HEX8(0xE8, reply[28]); /* value 1000 */
    TEST_ASSERT_EQUAL_HEX8(0x03, reply[29]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[30]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[31]);
}

static void test_setting_info_u8_value_size(void)
{
    const uint8_t payload[] = "led_enable";
    uint8_t reply[64];
    int replyLen = runRequest(MSP2_COMMON_SETTING_INFO, payload,
                              (uint16_t)sizeof(payload), reply, sizeof(reply));

    TEST_ASSERT_EQUAL_INT(29, replyLen);
    TEST_ASSERT_EQUAL_HEX8(27, reply[11]); /* PG 27 = led */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[12]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[13]); /* VAR_UINT8 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[16]); /* min 0 */
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[20]); /* max 1 */
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[28]); /* value 1 */
}

static void test_setting_read_u8(void)
{
    const uint8_t payload[] = "led_enable";
    const uint8_t expected[] = {0x01};

    expectReplyWithPayload(MSP2_COMMON_SETTING, payload,
                           (uint16_t)sizeof(payload), expected,
                           (int)sizeof(expected));
}

static void test_setting_info_rejects_unknown_name(void)
{
    const uint8_t payload[] = "no_such_param";
    uint8_t reply[64];

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING_INFO, payload,
                                         (uint16_t)sizeof(payload), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING_INFO, NULL, 0,
                                         reply, sizeof(reply)));
}

static void test_setting_read_by_name(void)
{
    const uint8_t payload[] = "pwm_min_us";
    const uint8_t expected[] = {0xE8, 0x03, 0x00, 0x00}; /* 1000 */

    expectReplyWithPayload(MSP2_COMMON_SETTING, payload,
                           (uint16_t)sizeof(payload), expected,
                           (int)sizeof(expected));
}

static void test_setting_read_by_index(void)
{
    /* The index form starts with a zero byte and then a uint16 index. */
    const uint8_t payload[] = {0x00, 0x00, 0x00};
    const uint8_t expected[] = {0x00, 0x80, 0x00, 0x00}; /* att_kp 32768 */

    expectReplyWithPayload(MSP2_COMMON_SETTING, payload,
                           (uint16_t)sizeof(payload), expected,
                           (int)sizeof(expected));
}

static void test_setting_read_rejects_bad_request(void)
{
    const uint8_t unknown[] = "no_such_param";
    const uint8_t badIndex[] = {0x00, 0xFE, 0xFF};
    uint8_t reply[16];

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING, unknown,
                                         (uint16_t)sizeof(unknown), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING, badIndex,
                                         (uint16_t)sizeof(badIndex), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING, NULL, 0, reply,
                                         sizeof(reply)));
}

static void test_setting_write(void)
{
    uint8_t payload[sizeof("pwm_min_us") + 4];
    uint8_t reply[8];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "pwm_min_us", sizeof("pwm_min_us"));
    putU32Test(&payload[sizeof("pwm_min_us")], 1200);

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("pwm_min_us", &value));
    TEST_ASSERT_EQUAL_INT(1200, value);
}

static void test_setting_write_rejects_out_of_range(void)
{
    uint8_t payload[sizeof("pwm_min_us") + 4];
    uint8_t reply[8];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "pwm_min_us", sizeof("pwm_min_us"));
    putU32Test(&payload[sizeof("pwm_min_us")], 70000u);

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                         sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("pwm_min_us", &value));
    TEST_ASSERT_EQUAL_INT(1000, value);

    /* Truncated value. */
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                         sizeof(payload) - 1, reply,
                                         sizeof(reply)));
}

static void test_pg_list_all_groups(void)
{
    uint8_t reply[128];
    int replyLen;
    int index = findParamIndexByName("mix_0_src");
    int end = findParamIndexByName("mix_8_neutral");
    int found = -1;

    TEST_ASSERT_TRUE(index >= 0);
    TEST_ASSERT_TRUE(end >= 0);
    replyLen = runRequest(MSP2_COMMON_PG_LIST, NULL, 0, reply, sizeof(reply));
    /* 15 of the 17 registered groups own parameters; the feature and servo
     * groups own none, so PG_LIST is 15 * 6 bytes. */
    TEST_ASSERT_EQUAL_INT(15 * 6, replyLen);

    for (int off = 0; off + 6 <= replyLen; off += 6) {
        uint16_t id = (uint16_t)(reply[off] | (reply[off + 1] << 8));

        if (id == 20) {
            found = off;
        }
    }
    TEST_ASSERT_TRUE(found >= 0);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(index & 0xFF), reply[found + 2]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)((index >> 8) & 0xFF), reply[found + 3]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(end & 0xFF), reply[found + 4]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)((end >> 8) & 0xFF), reply[found + 5]);
}

static void test_pg_list_single_group(void)
{
    uint8_t payload[] = {20, 0};
    uint8_t reply[32];

    TEST_ASSERT_EQUAL_INT(6, runRequest(MSP2_COMMON_PG_LIST, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(20, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[1]);

    /* Group 19 has no parameters, so nothing is reported for it. */
    payload[0] = 19;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_PG_LIST, payload,
                                        sizeof(payload), reply, sizeof(reply)));
}

static void test_pg_list_ranges_are_self_contained(void)
{
    uint8_t reply[128];
    int replyLen = runRequest(MSP2_COMMON_PG_LIST, NULL, 0, reply,
                              sizeof(reply));
    int covered = 0;

    TEST_ASSERT_TRUE(replyLen > 0);
    for (int off = 0; off + 6 <= replyLen; off += 6) {
        uint16_t id = (uint16_t)(reply[off] | (reply[off + 1] << 8));
        uint16_t start = (uint16_t)(reply[off + 2] | (reply[off + 3] << 8));
        uint16_t end = (uint16_t)(reply[off + 4] | (reply[off + 5] << 8));
        const pgRegistryEntry_t *group = pgRegistryFind(id);

        TEST_ASSERT_NOT_NULL(group);
        TEST_ASSERT_TRUE(start <= end);
        for (int index = start; index <= end; index++) {
            const paramDef_t *def = paramAt(index);

            TEST_ASSERT_NOT_NULL(def);
            TEST_ASSERT_EQUAL_PTR(group, pgRegistryFindByParam(def->name));
            covered++;
        }
    }
    TEST_ASSERT_EQUAL_INT(paramCount(), covered);
}

static void test_pg_registry_covers_every_parameter(void)
{
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        TEST_ASSERT_NOT_NULL(def);
        TEST_ASSERT_NOT_NULL(pgRegistryFindByParam(def->name));
    }
}

static void test_pg_registry_enumerates_groups(void)
{
    uint16_t lastId = 0;
    int mixerIndex = -1;

    /* 17 registered groups: 15 own parameters, features and servo own none. */
    TEST_ASSERT_EQUAL_INT(17, pgRegistryCount());
    for (int i = 0; i < pgRegistryCount(); i++) {
        const pgRegistryEntry_t *entry = pgRegistryAt(i);

        TEST_ASSERT_NOT_NULL(entry);
        TEST_ASSERT_TRUE(entry->id > lastId); /* ascending, no duplicates */
        lastId = entry->id;
        TEST_ASSERT_TRUE(entry->version >= 1);
        TEST_ASSERT_NOT_NULL(entry->name);
        if (entry->id == 20) {
            mixerIndex = i;
        }
    }
    TEST_ASSERT_TRUE(mixerIndex >= 0);

    uint16_t id = 0;
    uint16_t size = 0;
    uint16_t version = 0;
    const char *name = NULL;

    TEST_ASSERT_TRUE(pgRegistryDescribe(mixerIndex, &id, &name, &size, &version));
    TEST_ASSERT_EQUAL_INT(20, id);
    TEST_ASSERT_EQUAL_STRING("mixer", name);
    TEST_ASSERT_EQUAL_INT(9 * 5 * 4, size); /* 45 int32 slots */
    TEST_ASSERT_TRUE(version >= 1);
}

static bool runCommand(uint16_t cmd, const uint8_t *payload, int payloadLen,
                       uint8_t *reply, int replySize, int *replyLen)
{
    mspPacket_t request;

    memset(&request, 0, sizeof(request));
    request.cmd = cmd;
    request.dataSize = (uint16_t)payloadLen;
    if (payloadLen > 0 && payload != NULL) {
        memcpy(request.payload, payload, (size_t)payloadLen);
    }
    return mspFcHandle(&request, reply, replySize, replyLen);
}

static bool runAccepted(uint16_t cmd, const uint8_t *payload, int payloadLen)
{
    uint8_t reply[256];
    int replyLen = -1;
    bool accepted = runCommand(cmd, payload, payloadLen, reply,
                               (int)sizeof(reply), &replyLen);

    if (accepted) {
        TEST_ASSERT_EQUAL_INT(0, replyLen);
    }
    return accepted;
}

#define TEST_PITOT_CALIBRATION_MS 4000u

/*
 * Feed one MSPv2 native airspeed frame through the shared parser, matching the
 * sensor wire format (main/protocol/msp/AGENTS.md), then let the sensor layer
 * consume it.
 */
static void feedPitot(float diffPressurePa)
{
    mspSensorAirspeedMessage_t message;
    uint8_t header[5] = {
        0x00,
        (uint8_t)(MSP2_SENSOR_AIRSPEED & 0xFF),
        (uint8_t)(MSP2_SENSOR_AIRSPEED >> 8),
        (uint8_t)sizeof(message),
        0x00,
    };
    uint8_t crc;

    memset(&message, 0, sizeof(message));
    message.diffPressurePa = diffPressurePa;
    message.temperature = 3135;

    crc = mspCrc8DvbS2(0, header, (int)sizeof(header));
    crc = mspCrc8DvbS2(crc, (const uint8_t *)&message, (int)sizeof(message));

    mspProcessByte('$');
    mspProcessByte('X');
    mspProcessByte('<');
    for (size_t i = 0; i < sizeof(header); i++) {
        mspProcessByte(header[i]);
    }
    for (size_t i = 0; i < sizeof(message); i++) {
        mspProcessByte(((const uint8_t *)&message)[i]);
    }
    mspProcessByte(crc);
    mspSensorProcess();
}

static void calibratePitot(void)
{
    s_nowMs = 0;
    feedPitot(0.0f);
    s_nowMs = TEST_PITOT_CALIBRATION_MS + 100u;
    feedPitot(0.0f);
}

static void test_box_names_use_inav_id(void)
{
    TEST_ASSERT_EQUAL_STRING("MSP_BOXNAMES", mspFcCommandName(116));
    TEST_ASSERT_NULL(mspFcCommandName(117));
}

static void test_command_ids_are_unique(void)
{
    uint16_t count = mspFcCommandCount();

    TEST_ASSERT_TRUE(count > 0);
    for (uint16_t i = 0; i < count; i++) {
        uint16_t id = mspFcCommandIdAt(i);

        TEST_ASSERT_NOT_EQUAL(MSP_FC_COMMAND_NONE, id);
        for (uint16_t j = (uint16_t)(i + 1); j < count; j++) {
            TEST_ASSERT_NOT_EQUAL(id, mspFcCommandIdAt(j));
        }
    }
    TEST_ASSERT_EQUAL_HEX16(MSP_FC_COMMAND_NONE, mspFcCommandIdAt(count));
}

static void test_inav_analog_payload(void)
{
    const uint8_t expected[] = {
        0x00,
        0xEC, 0x04,
        0xFA, 0x00,
        0x4E, 0x0C, 0x00, 0x00,
        0x2A, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00,
        0x4D, 0x00,
    };

    s_analogValid = true;
    s_analog.vbatDeciVolt = 126;
    s_analog.ampsCentiAmp = 250;
    s_analog.mahDrawn = 42;
    s_analog.rssi = 77;
    expectReply(0x2002, expected, (int)sizeof(expected));
}

static void test_inav_analog_absent_is_zero(void)
{
    const uint8_t expected[24] = {0};

    expectReply(0x2002, expected, (int)sizeof(expected));
}

static void test_inav_air_speed_without_sensor_is_zero(void)
{
    const uint8_t expected[4] = {0};

    expectReply(0x2009, expected, (int)sizeof(expected));
}

static void test_inav_air_speed_after_calibration(void)
{
    const uint8_t expected[] = {0xC8, 0x00, 0x00, 0x00};

    calibratePitot();
    s_nowMs = TEST_PITOT_CALIBRATION_MS + 200u;
    feedPitot(2.45f);
    expectReply(0x2009, expected, (int)sizeof(expected));
}

static void test_inav_air_speed_stale_is_zero(void)
{
    const uint8_t expected[4] = {0};

    calibratePitot();
    s_nowMs = TEST_PITOT_CALIBRATION_MS + 200u;
    feedPitot(2.45f);
    s_nowMs += 600u;
    expectReply(0x2009, expected, (int)sizeof(expected));
}

static void test_rx_config_payload(void)
{
    uint8_t expected[24];

    memset(expected, 0, sizeof(expected));
    expected[0] = 0x06;
    expected[1] = 0x6C;
    expected[2] = 0x07;
    expected[3] = 0xDC;
    expected[4] = 0x05;
    expected[5] = 0x4C;
    expected[6] = 0x04;
    expected[8] = 0xE8;
    expected[9] = 0x03;
    expected[10] = 0xD0;
    expected[11] = 0x07;
    expected[23] = 0x01;

    expectReply(44, expected, (int)sizeof(expected));
}

static void buildRxConfigPayload(uint8_t *payload)
{
    memset(payload, 0, 24);
    payload[0] = 4;
    payload[1] = 0x6C;
    payload[2] = 0x07;
    payload[3] = 0xDC;
    payload[4] = 0x05;
    payload[5] = 0x4C;
    payload[6] = 0x04;
    payload[8] = 0xE8;
    payload[9] = 0x03;
    payload[10] = 0xD0;
    payload[11] = 0x07;
    payload[23] = 1;
}

static void test_set_rx_config_writes_provider(void)
{
    uint8_t payload[24];
    int32_t provider = -1;

    buildRxConfigPayload(payload);
    TEST_ASSERT_TRUE(runAccepted(45, payload, (int)sizeof(payload)));
    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &provider));
    TEST_ASSERT_EQUAL_INT(1, provider);
}

static void test_set_rx_config_rejects_invalid_frames(void)
{
    uint8_t payload[24];

    buildRxConfigPayload(payload);
    TEST_ASSERT_FALSE(runAccepted(45, payload, 23));

    payload[0] = 0;
    TEST_ASSERT_FALSE(runAccepted(45, payload, (int)sizeof(payload)));

    buildRxConfigPayload(payload);
    payload[8] = 0xBC;
    payload[9] = 0x02;
    TEST_ASSERT_FALSE(runAccepted(45, payload, (int)sizeof(payload)));
}

static void test_battery_config_legacy_is_empty(void)
{
    TEST_ASSERT_EQUAL_STRING("MSP_BATTERY_CONFIG", mspFcCommandName(32));
    TEST_ASSERT_EQUAL_STRING("MSP_SET_BATTERY_CONFIG", mspFcCommandName(33));
    expectReply(32, NULL, 0);
    TEST_ASSERT_TRUE(runAccepted(33, NULL, 0));
    TEST_ASSERT_FALSE(runAccepted(33, (const uint8_t *)"\x01", 1));
}

static void test_inav_misc_payload(void)
{
    uint8_t expected[41];

    memset(expected, 0, sizeof(expected));
    expected[0] = 0xDC;
    expected[1] = 0x05;
    expected[4] = 0xD0;
    expected[5] = 0x07;
    expected[6] = 0xE8;
    expected[7] = 0x03;
    expected[8] = 0xDC;
    expected[9] = 0x05;
    expected[10] = 0x04;

    expectReply(0x2003, expected, (int)sizeof(expected));
}

static void buildInavMiscPayload(uint8_t *payload)
{
    memset(payload, 0, 41);
    payload[4] = 0x3A;
    payload[5] = 0x07;
    payload[6] = 0x4C;
    payload[7] = 0x04;
}

static void test_set_inav_misc_persists_throttle_range(void)
{
    uint8_t payload[41];
    int32_t value = 0;

    buildInavMiscPayload(payload);
    TEST_ASSERT_TRUE(runAccepted(0x2004, payload, (int)sizeof(payload)));
    TEST_ASSERT_TRUE(paramGet("pwm_max_us", &value));
    TEST_ASSERT_EQUAL_INT(1850, value);
    TEST_ASSERT_TRUE(paramGet("pwm_min_us", &value));
    TEST_ASSERT_EQUAL_INT(1100, value);
}

static void test_set_inav_misc_rejects_invalid_frames(void)
{
    uint8_t payload[41];

    buildInavMiscPayload(payload);
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 40));

    payload[4] = 0x34;
    payload[5] = 0x08;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));

    buildInavMiscPayload(payload);
    payload[6] = 0x00;
    payload[7] = 0x00;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));

    buildInavMiscPayload(payload);
    payload[18] = 2;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));

    buildInavMiscPayload(payload);
    payload[40] = 2;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));

    buildInavMiscPayload(payload);
    payload[13] = 19;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));
}

static void test_inav_misc2_payload(void)
{
    uint8_t expected[10];

    memset(expected, 0, sizeof(expected));
    expected[0] = 12;
    expected[8] = 50;

    s_nowMs = 12345;
    s_rcCount = 4;
    s_rcUs[2] = 1500;
    expectReply(0x203A, expected, (int)sizeof(expected));
}

static void test_inav_battery_config_payload(void)
{
    const uint8_t expected[29] = {0};

    expectReply(0x2005, expected, (int)sizeof(expected));
}

static void test_set_inav_battery_config_validates(void)
{
    uint8_t payload[29];

    memset(payload, 0, sizeof(payload));
    TEST_ASSERT_TRUE(runAccepted(0x2006, payload, (int)sizeof(payload)));
    TEST_ASSERT_FALSE(runAccepted(0x2006, payload, 28));

    payload[2] = 2;
    TEST_ASSERT_FALSE(runAccepted(0x2006, payload, (int)sizeof(payload)));

    payload[2] = 1;
    payload[28] = 2;
    TEST_ASSERT_FALSE(runAccepted(0x2006, payload, (int)sizeof(payload)));
}

static void test_arming_config_payload(void)
{
    const uint8_t expected[2] = {0, 0};

    expectReply(61, expected, (int)sizeof(expected));
}

static void test_set_arming_config_validates(void)
{
    const uint8_t accepted[2] = {0, 1};
    const uint8_t rejected[2] = {0, 2};

    TEST_ASSERT_TRUE(runAccepted(62, accepted, (int)sizeof(accepted)));
    TEST_ASSERT_FALSE(runAccepted(62, rejected, (int)sizeof(rejected)));
    TEST_ASSERT_FALSE(runAccepted(62, accepted, 1));
}

static void test_board_alignment_payload(void)
{
    const uint8_t expected[6] = {0};

    expectReply(38, expected, (int)sizeof(expected));
}

static void test_set_board_alignment_validates(void)
{
    const uint8_t payload[6] = {0};

    TEST_ASSERT_TRUE(runAccepted(39, payload, (int)sizeof(payload)));
    TEST_ASSERT_FALSE(runAccepted(39, payload, 5));
}

static void test_sensor_alignment_payload(void)
{
    const uint8_t expected[4] = {0};

    expectReply(MSP_FC_SENSOR_ALIGNMENT, expected, (int)sizeof(expected));
}

static void test_advanced_config_payload(void)
{
    const uint8_t expected[] = {1, 1, 1, 0, 0, 0, 50, 0, 0};

    expectReply(MSP_FC_ADVANCED_CONFIG, expected, (int)sizeof(expected));
}

static void test_vtx_config_payload(void)
{
    const uint8_t expected[] = {0xFF};

    expectReply(MSP_FC_VTX_CONFIG, expected, (int)sizeof(expected));
}

static void test_current_meter_config_payload(void)
{
    const uint8_t expected[7] = {0};

    expectReply(MSP_FC_CURRENT_METER_CONFIG, expected, (int)sizeof(expected));
}

static void test_sensor_config_payload(void)
{
    const uint8_t expected[] = {1, 1, 1, 6, 0, 0};

    expectReply(96, expected, (int)sizeof(expected));
}

static void test_set_sensor_config_validates(void)
{
    const uint8_t payload[6] = {1, 1, 1, 6, 0, 0};

    TEST_ASSERT_TRUE(runAccepted(97, payload, (int)sizeof(payload)));
    TEST_ASSERT_FALSE(runAccepted(97, payload, 5));
}

static void test_rate_profile_payload(void)
{
    const uint8_t expected[15] = {0};

    expectReply(0x2007, expected, (int)sizeof(expected));
}

static void test_set_rate_profile_validates(void)
{
    const uint8_t payload[15] = {0};

    TEST_ASSERT_TRUE(runAccepted(0x2008, payload, (int)sizeof(payload)));
    TEST_ASSERT_FALSE(runAccepted(0x2008, payload, 14));
}

static void test_output_mapping_payload(void)
{
    uint8_t expected[TARGET_PWM_CHANNELS];

    memset(expected, 0x08, sizeof(expected));
    expectReply(0x200A, expected, (int)sizeof(expected));
}

static void test_safehome_payload(void)
{
    const uint8_t inRange[1] = {2};
    const uint8_t outOfRange[1] = {8};
    uint8_t reply[16];
    int replyLen = -1;

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x2038, inRange, 1, reply, (int)sizeof(reply),
                                &replyLen));
    TEST_ASSERT_EQUAL_INT(10, replyLen);
    TEST_ASSERT_EQUAL_HEX8(2, reply[0]);
    for (int i = 1; i < replyLen; i++) {
        TEST_ASSERT_EQUAL_HEX8(0, reply[i]);
    }

    TEST_ASSERT_FALSE(runCommand(0x2038, NULL, 0, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_FALSE(runCommand(0x2038, outOfRange, 1, reply,
                                 (int)sizeof(reply), &replyLen));
}

static void test_altitude_payload(void)
{
    uint8_t expected[10];

    memset(expected, 0, sizeof(expected));
    expected[0] = 0x2E;
    expected[1] = 0xFB;
    expected[2] = 0xFF;
    expected[3] = 0xFF;
    expected[4] = 0x64;

    s_hasPosition = true;
    s_position.valid = true;
    s_position.altMm = 12340;
    s_position.vDown = 65536;
    expectReply(109, expected, (int)sizeof(expected));
}

static void test_altitude_without_position_is_zero(void)
{
    const uint8_t expected[10] = {0};

    expectReply(109, expected, (int)sizeof(expected));
}

static void test_raw_gps_payload(void)
{
    uint8_t expected[18];

    memset(expected, 0, sizeof(expected));
    expected[0] = 3;
    expected[1] = 9;
    expected[2] = 0x00;
    expected[3] = 0x38;
    expected[4] = 0x9C;
    expected[5] = 0x1C;
    expected[6] = 0x80;
    expected[7] = 0x77;
    expected[8] = 0x8E;
    expected[9] = 0x06;
    expected[10] = 0x7B;
    expected[12] = 0xDC;
    expected[13] = 0x05;
    expected[14] = 0x28;
    expected[15] = 0x23;
    expected[16] = 0x55;

    s_hasFix = true;
    s_fix.valid = true;
    s_fix.fixType = 3;
    s_fix.satellites = 9;
    s_fix.latE7 = 480000000;
    s_fix.lonE7 = 110000000;
    s_fix.altMm = 123000;
    s_fix.speedCms = 1500;
    s_fix.courseCdeg = 9000;
    s_fix.hdop = 85;
    expectReply(106, expected, (int)sizeof(expected));
}

static void test_raw_gps_without_fix_is_zero(void)
{
    const uint8_t expected[18] = {0};

    s_hasFix = true;
    s_fix.valid = false;
    expectReply(106, expected, (int)sizeof(expected));
}

static void test_comp_gps_payload(void)
{
    uint8_t expected[5];

    memset(expected, 0, sizeof(expected));
    expected[0] = 0xF4;
    expected[1] = 0x01;
    expected[2] = 0xC1;
    expected[3] = 0x14;

    s_hasPosition = true;
    s_position.valid = true;
    s_position.originSet = true;
    s_position.northCm = 30000;
    s_position.eastCm = 40000;
    expectReply(107, expected, (int)sizeof(expected));
}

static void test_comp_gps_without_position_is_zero(void)
{
    const uint8_t expected[5] = {0};

    expectReply(107, expected, (int)sizeof(expected));
}

static void test_name_payload(void)
{
    /* iNav 7.1.0-RC1 fc_msp.c:1512-1520 streams the craft name. This firmware
     * has no craft-name parameter, so it reports an empty NUL-terminated name. */
    const uint8_t expected[] = {0x00};

    expectReply(MSP_FC_NAME, expected, (int)sizeof(expected));
}

static void test_set_name_accepts_valid_payload(void)
{
    uint8_t name[16];

    memset(name, 'A', sizeof(name));

    /* iNav 7.1.0-RC1 fc_msp.c:3107-3114 accepts dataSize <= MAX_NAME_LENGTH
     * (16, fc/config.h:30). The value is not persisted here; there is no
     * craft-name parameter. */
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_NAME, name, (int)sizeof(name)));
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_NAME, NULL, 0));
}

static void test_set_name_rejects_overlong_payload(void)
{
    uint8_t name[17];
    uint8_t reply[8];
    int replyLen = -1;

    memset(name, 'A', sizeof(name));
    memset(reply, 0xAA, sizeof(reply));

    TEST_ASSERT_FALSE(runCommand(MSP_FC_SET_NAME, name, (int)sizeof(name),
                                 reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void test_dataflash_summary_payload(void)
{
    /* iNav 7.1.0-RC1 fc_msp.c:312-324, !USE_FLASHFS branch: one flags byte
     * (0 = not ready) followed by zero sectors, totalSize and usedSize. */
    const uint8_t expected[13] = {0};

    expectReply(MSP_FC_DATAFLASH_SUMMARY, expected, (int)sizeof(expected));
}

static void feedConnectRequest(uint16_t cmd)
{
    uint8_t header[5] = {
        0,
        (uint8_t)(cmd & 0xFF),
        (uint8_t)(cmd >> 8),
        0,
        0,
    };

    mspPacketReset();
    mspProcessByte('$');
    mspProcessByte('X');
    mspProcessByte('<');
    for (size_t i = 0; i < sizeof(header); i++) {
        mspProcessByte(header[i]);
    }
    mspProcessByte(mspCrc8DvbS2(0, header, (int)sizeof(header)));
    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
}

static int assertConnectReply(uint16_t cmd)
{
    uint8_t reply[MSP_PORT_OUTBUF_SIZE];
    uint8_t frame[MSP_PORT_OUTBUF_SIZE];
    mspPacket_t out;
    int replyLen = -1;
    int frameLen;

    feedConnectRequest(cmd);

    TEST_ASSERT_TRUE(mspFcHandle(mspGetPacket(), reply, (int)sizeof(reply),
                                 &replyLen));
    memset(&out, 0, sizeof(out));
    out.cmd = cmd;
    out.dataSize = (uint16_t)replyLen;
    memcpy(out.payload, reply, (size_t)replyLen);

    frameLen = mspEncodePacket(&out, frame, (int)sizeof(frame));
    TEST_ASSERT_GREATER_THAN(0, frameLen);
    TEST_ASSERT_EQUAL_CHAR('$', frame[0]);
    TEST_ASSERT_EQUAL_CHAR('X', frame[1]);
    TEST_ASSERT_EQUAL_CHAR('>', frame[2]);
    mspPacketReset();
    return replyLen;
}

static void test_configurator_connect_sequence_answers(void)
{
    /* iNav Configurator 8.0.1 serial_backend.js sends MSP_NAME and only runs
     * onValidFirmware() from its callback; that callback then issues the rest
     * of this list. Every request must produce a "$X>" reply. */
    const uint16_t sequence[] = {
        1,    /* MSP_API_VERSION */
        2,    /* MSP_FC_VARIANT */
        3,    /* MSP_FC_VERSION */
        MSP_FC_NAME,
        5,    /* MSP_BUILD_INFO */
        4,    /* MSP_BOARD_INFO */
        160,  /* MSP_UID */
        119,  /* MSP_BOXIDS */
        MSP_FC_DATAFLASH_SUMMARY,
    };

    for (size_t i = 0; i < sizeof(sequence) / sizeof(sequence[0]); i++) {
        int replyLen = assertConnectReply(sequence[i]);

        /* Configurator 8.0.1 reads past byte 6 for firmware > 4.1.0. */
        if (sequence[i] == 4) {
            TEST_ASSERT_EQUAL_INT(16, replyLen);
        }
    }
}

static void test_configuration_page_chain_answers(void)
{
    /* tabs/configuration.js sends this as a serial chain: each reply must
     * arrive before the next request, and load_html runs only after the last.
     */
    const uint16_t sequence[] = {
        MSP_FC_FEATURE,
        MSP_FC_SENSOR_ALIGNMENT,
        MSP_FC_ADVANCED_CONFIG,
        MSP_FC_VTX_CONFIG,
        MSP_FC_BOARD_ALIGNMENT,
        MSP_FC_CURRENT_METER_CONFIG,
        MSP2_INAV_MISC,
    };
    const int lengths[] = {4, 4, 9, 1, 6, 7, 41};

    for (size_t i = 0; i < sizeof(sequence) / sizeof(sequence[0]); i++) {
        TEST_ASSERT_EQUAL_INT(lengths[i], assertConnectReply(sequence[i]));
    }
}

static void test_sensor_status_payload(void)
{
    /* 1 + 8 bytes, iNav fc_msp.c:408-418. IMU ok, baro ok, mag absent, and a
     * valid GNSS solution; rangefinder, airspeed status and optical flow have
     * no source and stay 0. */
    const uint8_t expected[] = {1, 1, 1, 0, 1, 1, 0, 0, 0};

    s_sensorHealthValid = true;
    s_sensorHealth.gyro = 1;
    s_sensorHealth.acc = 1;
    s_sensorHealth.mag = 0;
    s_sensorHealth.baro = 1;
    s_sensorHealth.imuHealthy = true;
    s_sensorHealth.wrongIdPresent = false;
    s_hasFix = true;
    memset(&s_fix, 0, sizeof(s_fix));
    s_fix.valid = true;

    expectReply(MSP_FC_SENSOR_STATUS, expected, (int)sizeof(expected));
}

static void test_sensor_status_wrong_id_is_error(void)
{
    /* A part that ACKs with an unknown id reports 2 and clears hardware
     * health even though the IMU itself is usable. */
    const uint8_t expected[] = {0, 1, 1, 2, 1, 0, 0, 0, 0};

    s_sensorHealthValid = true;
    s_sensorHealth.gyro = 1;
    s_sensorHealth.acc = 1;
    s_sensorHealth.mag = 2;
    s_sensorHealth.baro = 1;
    s_sensorHealth.imuHealthy = true;
    s_sensorHealth.wrongIdPresent = true;

    expectReply(MSP_FC_SENSOR_STATUS, expected, (int)sizeof(expected));
}

static void test_sensor_status_absent_imu(void)
{
    const uint8_t expected[] = {0, 0, 0, 0, 0, 0, 0, 0, 0};

    expectReply(MSP_FC_SENSOR_STATUS, expected, (int)sizeof(expected));
}

static void test_inav_status_payload(void)
{
    /* 2 + 2 + 2 + 2 + 1 + 4 + 4 + 1 = 18 bytes, iNav fc_msp.c:452-470. */
    const uint8_t expected[] = {
        0xA0, 0x0F,                         /* cycle time 4000 us */
        0x00, 0x00,                         /* no I2C error counter */
        0x0F, 0x00,                         /* acc, baro, mag, GPS */
        0x00, 0x00,                         /* no CPU-load estimate */
        0x11,                               /* battery profile 1, profile 1 */
        0x04, 0x00, 0x00, 0x00,             /* ARMED */
        0x05, 0x00, 0x00, 0x00,             /* ARM and HORIZON boxes */
        0x01                                /* mixer profile 1 */
    };

    s_sensorHealthValid = true;
    s_sensorHealth.gyro = 1;
    s_sensorHealth.acc = 1;
    s_sensorHealth.mag = 1;
    s_sensorHealth.baro = 1;
    s_sensorHealth.imuHealthy = true;
    s_sensorHealth.wrongIdPresent = false;
    s_hasFix = true;
    memset(&s_fix, 0, sizeof(s_fix));
    s_fix.valid = true;
    s_cycleTimeUs = 4000;
    s_activeBoxes = 0x05;
    s_armingFlags = MSP_FC_ARMING_FLAG_ARMED;

    expectReply(MSP2_INAV_STATUS, expected, (int)sizeof(expected));
}

static void test_activeboxes_payload(void)
{
    const uint8_t expected[] = {0x05, 0x00, 0x00, 0x00};

    s_activeBoxes = 0x05;
    expectReply(MSP_FC_ACTIVEBOXES, expected, (int)sizeof(expected));
}

static void test_activeboxes_follow_active_set(void)
{
    const uint8_t none[] = {0x00, 0x00, 0x00, 0x00};
    const uint8_t navRth[] = {0x10, 0x00, 0x00, 0x00};

    s_activeBoxes = 0;
    expectReply(MSP_FC_ACTIVEBOXES, none, (int)sizeof(none));

    /* NAV RTH is box index 4 in the MSP_BOXIDS reply. */
    s_activeBoxes = 1u << 4;
    expectReply(MSP_FC_ACTIVEBOXES, navRth, (int)sizeof(navRth));
}

static void test_periodic_status_poll_answers(void)
{
    /* iNav Configurator 8.0.1 js/periodicStatusUpdater.js polls these four
     * every cycle. */
    const uint16_t sequence[] = {
        MSP_FC_SENSOR_STATUS,
        MSP2_INAV_STATUS,
        MSP_FC_ACTIVEBOXES,
        MSP2_INAV_ANALOG,
    };
    const int lengths[] = {9, 18, 4, 24};

    for (size_t i = 0; i < sizeof(sequence) / sizeof(sequence[0]); i++) {
        TEST_ASSERT_EQUAL_INT(lengths[i], assertConnectReply(sequence[i]));
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_api_version);
    RUN_TEST(test_fc_variant);
    RUN_TEST(test_fc_version);
    RUN_TEST(test_board_info);
    RUN_TEST(test_build_info);
    RUN_TEST(test_name_payload);
    RUN_TEST(test_set_name_accepts_valid_payload);
    RUN_TEST(test_set_name_rejects_overlong_payload);
    RUN_TEST(test_dataflash_summary_payload);
    RUN_TEST(test_configurator_connect_sequence_answers);
    RUN_TEST(test_configuration_page_chain_answers);
    RUN_TEST(test_sensor_status_payload);
    RUN_TEST(test_sensor_status_wrong_id_is_error);
    RUN_TEST(test_sensor_status_absent_imu);
    RUN_TEST(test_inav_status_payload);
    RUN_TEST(test_activeboxes_payload);
    RUN_TEST(test_activeboxes_follow_active_set);
    RUN_TEST(test_periodic_status_poll_answers);
    RUN_TEST(test_status_with_imu);
    RUN_TEST(test_status_without_imu);
    RUN_TEST(test_status_flags);
    RUN_TEST(test_raw_imu_with_snapshot);
    RUN_TEST(test_raw_imu_without_snapshot);
    RUN_TEST(test_servo_five_channels);
    RUN_TEST(test_servo_absent_is_empty);
    RUN_TEST(test_servo_count_clamped);
    RUN_TEST(test_servo_reply_too_small);
    RUN_TEST(test_rc_sixteen_channels);
    RUN_TEST(test_rc_absent_is_zero);
    RUN_TEST(test_rc_clamps_and_keeps_absent_zero);
    RUN_TEST(test_analog_values);
    RUN_TEST(test_analog_absent_is_zero);
    RUN_TEST(test_analog_vbat_clamped);
    RUN_TEST(test_attitude_zero_when_never_valid);
    RUN_TEST(test_attitude_conversion);
    RUN_TEST(test_attitude_yaw_is_whole_degrees);
    RUN_TEST(test_attitude_keeps_last_when_invalid);
    RUN_TEST(test_uid_default_zero);
    RUN_TEST(test_uid_values_little_endian);
    RUN_TEST(test_motor_absent_is_zero);
    RUN_TEST(test_motor_outputs_padded_to_eight);
    RUN_TEST(test_motor_count_clamped);
    RUN_TEST(test_mixer_custom_airplane);
    RUN_TEST(test_box_names);
    RUN_TEST(test_box_ids_match_names_order);
    RUN_TEST(test_box_names_include_supported_boxes);
    RUN_TEST(test_box_names_and_ids_consistent);
    RUN_TEST(test_mode_ranges_default_payload);
    RUN_TEST(test_set_mode_range_writes_slot);
    RUN_TEST(test_set_mode_range_rejects_bounds);
    RUN_TEST(test_msp2_pid_payload_is_44_bytes);
    RUN_TEST(test_msp2_pid_item_order);
    RUN_TEST(test_msp2_pid_clamps_gain_above_255);
    RUN_TEST(test_msp2_pid_reply_too_small);
    RUN_TEST(test_unknown_command_writes_nothing);
    RUN_TEST(test_reply_size_zero);
    RUN_TEST(test_attitude_reply_size_two);
    RUN_TEST(test_eeprom_write_calls_hook_once);
    RUN_TEST(test_eeprom_write_failure_returns_false);
    RUN_TEST(test_eeprom_write_ignores_payload);
    RUN_TEST(test_command_table_names);
    RUN_TEST(test_feature_config_mask);
    RUN_TEST(test_status_ex_payload);
    RUN_TEST(test_status_ex_disarmed);
    RUN_TEST(test_servo_configurations_payload);
    RUN_TEST(test_set_servo_configuration_writes_mix_params);
    RUN_TEST(test_set_servo_configuration_rejects_bad_frames);
    RUN_TEST(test_set_mixer_accepts_fixed_wing_index);
    RUN_TEST(test_set_mixer_rejects_unknown_index);
    RUN_TEST(test_msp2_inav_mixer_payload);
    RUN_TEST(test_setting_info_att_kp);
    RUN_TEST(test_setting_info_pwm_min_us);
    RUN_TEST(test_setting_info_u8_value_size);
    RUN_TEST(test_setting_info_rejects_unknown_name);
    RUN_TEST(test_setting_read_by_name);
    RUN_TEST(test_setting_read_u8);
    RUN_TEST(test_setting_read_by_index);
    RUN_TEST(test_setting_read_rejects_bad_request);
    RUN_TEST(test_setting_write);
    RUN_TEST(test_setting_write_rejects_out_of_range);
    RUN_TEST(test_pg_list_all_groups);
    RUN_TEST(test_pg_list_single_group);
    RUN_TEST(test_pg_list_ranges_are_self_contained);
    RUN_TEST(test_pg_registry_covers_every_parameter);
    RUN_TEST(test_pg_registry_enumerates_groups);
    RUN_TEST(test_box_names_use_inav_id);
    RUN_TEST(test_command_ids_are_unique);
    RUN_TEST(test_inav_analog_payload);
    RUN_TEST(test_inav_analog_absent_is_zero);
    RUN_TEST(test_inav_air_speed_without_sensor_is_zero);
    RUN_TEST(test_inav_air_speed_after_calibration);
    RUN_TEST(test_inav_air_speed_stale_is_zero);
    RUN_TEST(test_rx_config_payload);
    RUN_TEST(test_set_rx_config_writes_provider);
    RUN_TEST(test_set_rx_config_rejects_invalid_frames);
    RUN_TEST(test_battery_config_legacy_is_empty);
    RUN_TEST(test_inav_misc_payload);
    RUN_TEST(test_set_inav_misc_persists_throttle_range);
    RUN_TEST(test_set_inav_misc_rejects_invalid_frames);
    RUN_TEST(test_inav_misc2_payload);
    RUN_TEST(test_inav_battery_config_payload);
    RUN_TEST(test_set_inav_battery_config_validates);
    RUN_TEST(test_arming_config_payload);
    RUN_TEST(test_set_arming_config_validates);
    RUN_TEST(test_board_alignment_payload);
    RUN_TEST(test_sensor_alignment_payload);
    RUN_TEST(test_advanced_config_payload);
    RUN_TEST(test_vtx_config_payload);
    RUN_TEST(test_current_meter_config_payload);
    RUN_TEST(test_set_board_alignment_validates);
    RUN_TEST(test_sensor_config_payload);
    RUN_TEST(test_set_sensor_config_validates);
    RUN_TEST(test_rate_profile_payload);
    RUN_TEST(test_set_rate_profile_validates);
    RUN_TEST(test_output_mapping_payload);
    RUN_TEST(test_safehome_payload);
    RUN_TEST(test_altitude_payload);
    RUN_TEST(test_altitude_without_position_is_zero);
    RUN_TEST(test_raw_gps_payload);
    RUN_TEST(test_raw_gps_without_fix_is_zero);
    RUN_TEST(test_comp_gps_payload);
    RUN_TEST(test_comp_gps_without_position_is_zero);
    return UNITY_END();
}
