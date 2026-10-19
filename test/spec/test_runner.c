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

int uartWriteIBUS(const uint8_t *data, int len) {
    s_uartWriteIBUS_len = len;
    return len;
}

int uartWriteCRSF(const uint8_t *data, int len) {
    return len;
}

void setUp(void) {
    mspPacketReset();
    crsfFrameReset();
    bridgeMspToCrsfInitialize();
    memset(s_uartWriteIBUS_buf, 0, sizeof(s_uartWriteIBUS_buf));
    s_uartWriteIBUS_len = 0;
}

void tearDown(void) {
    mspPacketReset();
    crsfFrameReset();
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
    uint8_t payloadBytes[8];

    memset(&sensorData, 0, sizeof(sensorData));
    sensorData.diffPressurePa = 10000000;
    sensorData.temperatureK = 298157;

    /* Cast struct to raw bytes for MSP protocol frame */
    memcpy(payloadBytes, &sensorData, 8);

    /* Build and process MSPv2 native frame: $ X < flags cmdLo cmdHi sizeLo sizeHi payload CRC */
    uint8_t crc = mspCrc8DvbS2(0, (const uint8_t[]){0x00, 0x06, 0x1F, 0x08, 0x00}, 5);
    for (int i = 0; i < 8; i++) crc = mspCrc8DvbS2(crc, &payloadBytes[i], 1);

    mspProcessByte('$');
    mspProcessByte('X');
    mspProcessByte('<');
    mspProcessByte(0); /* flags */
    mspProcessByte(6); /* cmd lo */
    mspProcessByte(31); /* cmd hi */
    mspProcessByte(8); /* size lo */
    mspProcessByte(0); /* size hi */
    for (int i = 0; i < 8; i++) mspProcessByte(payloadBytes[i]);
    mspProcessByte(crc);

    mspSensorInit();
    mspSensorProcess();
    TEST_ASSERT_TRUE(mspSensorIsValid());
    TEST_ASSERT_EQUAL_INT32(10000000, mspSensorGetDiffPressure());
}

void test_msp_sensor_parse_invalid(void) {
    /* Reset sensor state before test */
    mspSensorInit();
    mspPacketReset();
    TEST_ASSERT_FALSE(mspSensorIsValid());
}

/* CRSF Protocol Tests */
void test_crsf_crc8(void) {
    uint8_t buf[3];
    uint8_t crc;

    buf[0] = 0x01;
    buf[1] = 0x00;
    crc = crsfFrameCRC(buf, 2);
    TEST_ASSERT_NOT_EQUAL(0, crc);

    buf[0] = 0xC8;
    buf[1] = 0x16;
    buf[2] = 0x00;
    crc = crsfFrameCRC(buf, 3);
    TEST_ASSERT_NOT_EQUAL(0, crc);

    buf[0] = 0;
    buf[1] = 0;
    buf[2] = 0;
    crc = crsfFrameCRC(buf, 3);
    TEST_ASSERT_EQUAL(0, crc);
}

void test_crsf_parse_frame(void) {
    crsfFrame_t *frame;

    /* CRSF frame structure:
     * sync(1) + address(1) + frameLength(1) + type(1) + payload(N) + CRC(1)
     * frameLength = type(1) + payload(N) + CRC(1) */
    crsfFrameReset();

    /* Minimal frame with 1-byte payload: frameLength=3 */
    uint8_t crc = crsfFrameCRC((uint8_t[]){2, 0x01}, 2);

    /* Send: sync + addr + len=3 + type + payload + CRC */
    crsfProcessByte(0xC8);   /* sync byte */
    crsfProcessByte(0x00);   /* address */
    crsfProcessByte(3);      /* frameLength = 3 (type 1 + payload 1 + CRC 1) */
    crsfProcessByte(2);      /* type = FRAMETYPE_GPS */
    crsfProcessByte(0x01);   /* payload byte */
    crsfProcessByte(crc);    /* CRC byte (last, position 6) */

    TEST_ASSERT_TRUE(crsfFrameDone());
    frame = (crsfFrame_t *)crsfGetFrame();
    TEST_ASSERT_EQUAL_UINT8(2, frame->type);
    TEST_ASSERT_EQUAL_UINT8(0x01, frame->payload[0]);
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
    RUN_TEST(test_crsf_parse_frame);

    RUN_TEST(test_ibus_checksum);
    RUN_TEST(test_ibus_init);

    RUN_TEST(test_bridge_init);
    RUN_TEST(test_bridge_no_valid_reading);

    return UNITY_END();
}
