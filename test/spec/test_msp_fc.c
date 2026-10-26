#include "unity.h"
#include "msp_fc.h"

#include "config/param.h"
#include "fc/rc_modes.h"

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
    const uint8_t expected[] = {'S', 'I', 'N', 'V'};
    expectReply(2, expected, 4);
}

static void test_fc_version(void)
{
    const uint8_t expected[] = {0, 1, 0};
    expectReply(3, expected, 3);
}

static void test_board_info(void)
{
    const uint8_t expected[] = {'G', 'Y', '8', '7', 0x01, 0x00};
    expectReply(4, expected, 6);
}

static void test_build_info(void)
{
    const uint8_t expected[] = "Oct 22 2026" "15:00:00" "local01";
    expectReply(5, expected, 26);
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
    const uint8_t expected[] = {0x9C, 0xFF, 0x84, 0x03, 0x7B, 0x00};

    s_attitudeHookEnabled = true;
    s_attitudeValid = true;
    s_rollCdeg = -1000;
    s_pitchCdeg = 9000;
    s_yawCdeg = 1234;
    expectReply(108, expected, 6);
}

static void test_attitude_keeps_last_when_invalid(void)
{
    const uint8_t expected[] = {0x9C, 0xFF, 0x84, 0x03, 0x7B, 0x00};

    s_attitudeHookEnabled = true;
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

    expectReply(117, expected, (int)sizeof(expected) - 1);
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
    request.cmd = 117;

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
    request.cmd = 117;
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
        1, 2, 16, 32,
        10, 2, 32, 48,
        28, 2, 32, 48,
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
        1, 2, 16, 32,
        10, 2, 32, 48,
        28, 2, 32, 48,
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
    request.cmd = 109;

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

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_api_version);
    RUN_TEST(test_fc_variant);
    RUN_TEST(test_fc_version);
    RUN_TEST(test_board_info);
    RUN_TEST(test_build_info);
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
    return UNITY_END();
}
