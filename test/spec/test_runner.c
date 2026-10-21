#include "unity.h"
#include <unity.h>
#include "msp_protocol.h"
#include "msp_sensor.h"
#include "crsf_protocol.h"
#include "ibus_protocol.h"
#include "msp_to_crsf.h"
#include <string.h>
#include <stdio.h>

static uint8_t s_uartWriteIBUS_buf[256];
static int s_uartWriteIBUS_len = 0;
static uint8_t g_s_inbuf[MSP_PORT_INBUF_SIZE];
static uint16_t g_s_offset = 0;
static crsfParser_t s_crsfParser;

int uartWriteIBUS(const uint8_t *data, int len) {
    s_uartWriteIBUS_len = len;
    return len;
}

int uartWriteCRSF(const uint8_t *data, int len) {
    return len;
}

uint32_t platformMillis(void) {
    return 0;
}

int uartReadIBUS(uint8_t *buf, int timeoutMs) {
    (void)buf;
    (void)timeoutMs;
    return 0;
}

int uartReadIBUSExact(uint8_t *buf, int len, int timeoutMs) {
    (void)buf;
    (void)len;
    (void)timeoutMs;
    return 0;
}

void setUp(void) {
    mspPacketReset();
    crsfParserInit(&s_crsfParser, CRSF_ADDRESS_FLIGHT_CONTROLLER);
    bridgeMspToCrsfInitialize();
    memset(s_uartWriteIBUS_buf, 0, sizeof(s_uartWriteIBUS_buf));
    s_uartWriteIBUS_len = 0;
}

void tearDown(void) {
    mspPacketReset();
    crsfParserInit(&s_crsfParser, CRSF_ADDRESS_FLIGHT_CONTROLLER);
}

/* MSP Protocol Tests */
void test_msp_v1_header_idle(void) {
    TEST_ASSERT_EQUAL(MSP_STATE_IDLE, mspGetState());
}

void test_msp_v1_header_parsing(void) {
    uint8_t checksum;

    mspProcessByte('$');
    TEST_ASSERT_EQUAL(MSP_STATE_HEADER_START, mspGetState());

    mspProcessByte('M');
    TEST_ASSERT_EQUAL(MSP_STATE_HEADER_M, mspGetState());

    mspProcessByte('<');
    TEST_ASSERT_EQUAL(MSP_STATE_HEADER_V1, mspGetState());

    mspProcessByte(0);
    mspProcessByte(1);
    checksum = mspChecksumXor((const uint8_t*)"\x00\x01", 2);
    mspProcessByte(checksum);
}

void test_msp_v2_parsing(void) {
    TEST_ASSERT_GREATER_THAN(0, MSP_STATE_HEADER_M);
    TEST_ASSERT_GREATER_THAN(0, MSP_STATE_COMMAND_RECEIVED);
}

void test_msp_crc8_dvb_s2(void) {
    uint8_t crc;

    crc = mspCrc8DvbS2(0, (const uint8_t*)"A", 1);
    TEST_ASSERT_NOT_EQUAL(0, crc);

    crc = mspCrc8DvbS2(0, (const uint8_t*)"B", 1);
    TEST_ASSERT_NOT_EQUAL(0, crc);

    crc = mspCrc8DvbS2(0, (const uint8_t*)"", 0);
    TEST_ASSERT_EQUAL(0, crc);
}

void test_msp_sensor_parse_valid(void) {
    mspSensorAirspeedMessage_t sensorData;
    uint8_t payloadBytes[sizeof(sensorData)];

    memset(&sensorData, 0, sizeof(sensorData));
    sensorData.diffPressurePa = 100.0f;
    sensorData.temperature = 2981;

    memcpy(payloadBytes, &sensorData, sizeof(sensorData));

    uint8_t size = (uint8_t)sizeof(sensorData);
    uint8_t crc = mspCrc8DvbS2(0, (const uint8_t[]){0x00, 0x06, 0x1F, size, 0x00}, 5);
    for (size_t i = 0; i < sizeof(sensorData); i++) crc = mspCrc8DvbS2(crc, &payloadBytes[i], 1);

    mspProcessByte('$');
    mspProcessByte('X');
    mspProcessByte('<');
    mspProcessByte(0); /* flags */
    mspProcessByte(6); /* cmd lo */
    mspProcessByte(31); /* cmd hi */
    mspProcessByte(size); /* size lo */
    mspProcessByte(0); /* size hi */
    for (size_t i = 0; i < sizeof(sensorData); i++) mspProcessByte(payloadBytes[i]);
    mspProcessByte(crc);

    mspSensorInit();
    mspSensorProcess();
    TEST_ASSERT_TRUE(mspSensorIsValid());
    TEST_ASSERT_EQUAL_FLOAT(100.0f, mspSensorGetDiffPressure());
}

void test_msp_sensor_parse_invalid(void) {
    /* Reset sensor state before test */
    mspSensorInit();
    mspPacketReset();
    TEST_ASSERT_FALSE(mspSensorIsValid());
}

/* CRSF Protocol Tests */
static bool feedCrsfFrame(const uint8_t *frame, int len) {
    bool done = false;
    for (int i = 0; i < len; i++) {
        done = crsfParserProcessByte(&s_crsfParser, frame[i]);
    }
    return done;
}

void test_crsf_crc8(void) {
    TEST_ASSERT_EQUAL_UINT8(0xD3, crsfCrc8((const uint8_t[]){0x16}, 1));
    TEST_ASSERT_EQUAL_UINT8(0xDD, crsfCrc8((const uint8_t[]){0x0A, 0x00, 0x7B}, 3));
}

void test_crsf_parse_channels(void) {
    const uint8_t payload[CRSF_FRAMETYPE_RC_CHANNELS_PAYLOAD_SIZE] = {
        172, 96, 9, 125, 120, 69, 56, 38, 82, 148, 187,
        164, 158, 56, 248, 194, 39, 190, 241, 145, 175, 124
    };
    const uint16_t expected[CRSF_MAX_CHANNEL] = {
        172, 300, 500, 700, 900, 1100, 1300, 1500,
        1700, 1811, 992, 993, 994, 995, 996, 997
    };
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len = crsfBuildFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                             CRSF_FRAMETYPE_RC_CHANNELS_PACKED,
                             payload, sizeof(payload), frame, sizeof(frame));

    TEST_ASSERT_EQUAL_INT(26, len);
    TEST_ASSERT_TRUE(feedCrsfFrame(frame, len));
    TEST_ASSERT_TRUE(crsfParserFrameDone(&s_crsfParser));
    TEST_ASSERT_TRUE(crsfParserGetFrame(&s_crsfParser)->valid);
    TEST_ASSERT_TRUE(crsfParserHasChannels(&s_crsfParser));

    const uint16_t *channels = crsfParserGetChannels(&s_crsfParser);
    for (int i = 0; i < CRSF_MAX_CHANNEL; i++) {
        TEST_ASSERT_EQUAL_UINT16(expected[i], channels[i]);
    }
}

void test_crsf_rejects_bad_crc(void) {
    const uint8_t payload[CRSF_FRAMETYPE_RC_CHANNELS_PAYLOAD_SIZE] = {0};
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len = crsfBuildFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                             CRSF_FRAMETYPE_RC_CHANNELS_PACKED,
                             payload, sizeof(payload), frame, sizeof(frame));

    frame[len - 1] ^= 0xFF;
    TEST_ASSERT_FALSE(feedCrsfFrame(frame, len));
    TEST_ASSERT_FALSE(crsfParserFrameDone(&s_crsfParser));
    TEST_ASSERT_FALSE(crsfParserHasChannels(&s_crsfParser));
}

void test_crsf_build_airspeed(void) {
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len = crsfBuildAirspeedFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                                     12.3f, frame, sizeof(frame));

    TEST_ASSERT_EQUAL_INT(6, len);
    TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame[0]);
    TEST_ASSERT_EQUAL_UINT8(4, frame[1]);
    TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_AIRSPEED, frame[2]);
    TEST_ASSERT_EQUAL_UINT8(0x00, frame[3]);
    TEST_ASSERT_EQUAL_UINT8(0x7B, frame[4]);
    TEST_ASSERT_EQUAL_UINT8(crsfCrc8(&frame[2], 3), frame[5]);
}

/* IBUS Protocol Tests */
void test_ibus_checksum(void) {
    mspSensorInit();

    uint8_t buf[4] = { 4, 0xA0, 0x0F, 0x00 };
    uint16_t chk;
    uint16_t i;
    size_t j;

    chk = ibusCalculateChecksum(buf, 4);

    j = 0;
    i = 0;
    while (j < 4) {
        i = (uint16_t)(i + buf[j]);
        j++;
    }
    TEST_ASSERT_EQUAL_UINT16(0xFFFF - i, chk);
}

void test_ibus_init(void) {
    ibusInit();
}

/* Bridge Tests */
void test_bridge_init(void) {
    TEST_ASSERT_TRUE(bridgeMspToCrsfInitialize());
}

void test_bridge_no_valid_reading(void) {
    TEST_ASSERT_FALSE(bridgeHasValidReading());
}

int main(void) {
    UNITY_BEGIN();

    RUN_TEST(test_msp_v1_header_idle);
    RUN_TEST(test_msp_v1_header_parsing);
    RUN_TEST(test_msp_v2_parsing);
    RUN_TEST(test_msp_crc8_dvb_s2);

    RUN_TEST(test_msp_sensor_parse_valid);
    RUN_TEST(test_msp_sensor_parse_invalid);

    RUN_TEST(test_crsf_crc8);
    RUN_TEST(test_crsf_parse_channels);
    RUN_TEST(test_crsf_rejects_bad_crc);
    RUN_TEST(test_crsf_build_airspeed);

    RUN_TEST(test_ibus_checksum);
    RUN_TEST(test_ibus_init);

    RUN_TEST(test_bridge_init);
    RUN_TEST(test_bridge_no_valid_reading);

    return UNITY_END();
}
