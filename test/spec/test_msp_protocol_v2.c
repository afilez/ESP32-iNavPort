/*
 * MSPv2 native framing tests, end to end through mspProcessByte().
 *
 * Wire format (tools/reference/inav-7.1.0-rc1/src/main/msp/msp_serial.c:145-215):
 *   '$' 'X' '<' flags cmd_lo cmd_hi size_lo size_hi payload... crc8
 * where crc8 is CRC8-DVB-S2 over flags+cmd+size+payload and the direction
 * byte ('<' request, '>' reply) is not covered by the CRC.
 *
 * The encoder side follows mspSerialEncode() in the same file
 * (tools/reference/inav-7.1.0-rc1/src/main/msp/msp_serial.c:300-380): a reply always carries '>'.
 */

#include "unity.h"
#include "msp_protocol.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static uint8_t s_frame[MSP_PORT_OUTBUF_SIZE];

static void feedBytes(const uint8_t *data, int len)
{
    for (int i = 0; i < len; i++) {
        mspProcessByte(data[i]);
    }
}

static size_t buildV2Frame(uint8_t *out, uint8_t direction, uint16_t cmd,
                           const uint8_t *payload, uint16_t size,
                           bool corruptCrc)
{
    const uint8_t header[5] = {
        0x00,
        (uint8_t)(cmd & 0xFF),
        (uint8_t)(cmd >> 8),
        (uint8_t)(size & 0xFF),
        (uint8_t)(size >> 8),
    };
    uint8_t crc = mspCrc8DvbS2(0, header, (int)sizeof(header));

    crc = mspCrc8DvbS2(crc, payload, (int)size);
    if (corruptCrc) {
        crc ^= 0xFF;
    }

    size_t pos = 0;
    out[pos++] = '$';
    out[pos++] = 'X';
    out[pos++] = direction;
    memcpy(&out[pos], header, sizeof(header));
    pos += sizeof(header);
    if (size > 0) {
        memcpy(&out[pos], payload, size);
        pos += size;
    }
    out[pos++] = crc;
    return pos;
}

static void feedV2Frame(uint16_t cmd, const uint8_t *payload, uint16_t size,
                        bool corruptCrc)
{
    size_t len = buildV2Frame(s_frame, '<', cmd, payload, size, corruptCrc);

    feedBytes(s_frame, (int)len);
}

static void feedV1Frame(uint8_t cmd, const uint8_t *payload, uint8_t size)
{
    size_t pos = 0;

    s_frame[pos++] = '$';
    s_frame[pos++] = 'M';
    s_frame[pos++] = '<';
    s_frame[pos++] = size;
    s_frame[pos++] = cmd;
    for (uint8_t i = 0; i < size; i++) {
        s_frame[pos++] = payload[i];
    }
    s_frame[pos] = mspChecksumXor(&s_frame[3], (int)(pos - 3));
    pos++;
    feedBytes(s_frame, (int)pos);
}

void setUp(void)
{
    mspPacketReset();
    mspProtocolStatsReset();
    memset(s_frame, 0, sizeof(s_frame));
}

void tearDown(void)
{
}

/* A zero-length v2 request such as MSP2_INAV_ANALOG (0x2002) must complete and
 * expose version 2 with the full 16-bit command. */
void test_v2_zero_payload_request_is_received(void)
{
    feedV2Frame(0x2002, NULL, 0, false);

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT8(2, mspGetPacket()->version);
    TEST_ASSERT_EQUAL_UINT16(0x2002, mspGetPacket()->cmd);
    TEST_ASSERT_EQUAL_UINT16(0, mspGetPacket()->dataSize);
    TEST_ASSERT_EQUAL_UINT8(0, mspGetPacket()->flags);
    TEST_ASSERT_EQUAL_UINT32(1, mspGetFrameCount());
    TEST_ASSERT_EQUAL_UINT32(0, mspGetChecksumErrorCount());
}

/* MSP2_INAV_SAFEHOME (0x2038) carries one request byte (main/protocol/msp/
 * msp_fc.c handleSafeHome). */
void test_v2_single_byte_payload_request_is_received(void)
{
    const uint8_t payload[1] = {2};

    feedV2Frame(0x2038, payload, 1, false);

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT16(0x2038, mspGetPacket()->cmd);
    TEST_ASSERT_EQUAL_UINT16(1, mspGetPacket()->dataSize);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, mspGetPacket()->payload, 1);
}

/* MSP2_COMMON_SETTING (0x1003) carries the setting name as its payload. */
void test_v2_four_byte_payload_is_copied_verbatim(void)
{
    const uint8_t payload[4] = {'a', 't', 't', 'k'};

    feedV2Frame(0x1003, payload, 4, false);

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT16(0x1003, mspGetPacket()->cmd);
    TEST_ASSERT_EQUAL_UINT16(4, mspGetPacket()->dataSize);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, mspGetPacket()->payload, 4);
}

/* A wrong CRC must be dropped, must not report a frame, and must not stop the
 * following valid frame from being accepted.
 * (tools/reference/inav-7.1.0-rc1/src/main/msp/msp_serial.c:245-255 returns to MSP_IDLE on bad CRC.) */
void test_v2_bad_crc_is_dropped_and_next_frame_accepted(void)
{
    const uint8_t payload[1] = {5};

    feedV2Frame(0x2038, payload, 1, true);

    TEST_ASSERT_EQUAL(MSP_STATE_IDLE, mspGetState());
    TEST_ASSERT_EQUAL_UINT32(0, mspGetFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, mspGetChecksumErrorCount());

    feedV2Frame(0x2002, NULL, 0, false);

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT16(0x2002, mspGetPacket()->cmd);
    TEST_ASSERT_EQUAL_UINT32(1, mspGetFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, mspGetChecksumErrorCount());
}

/* The rejected CRC byte is followed immediately by '$': the parser must not
 * latch onto the previous frame and swallow the new start byte. */
void test_v2_bad_crc_does_not_swallow_next_start_byte(void)
{
    size_t badLen = buildV2Frame(s_frame, '<', 0x2002, NULL, 0, true);
    size_t goodLen = buildV2Frame(&s_frame[badLen], '<', 0x2009, NULL, 0,
                                  false);

    feedBytes(s_frame, (int)(badLen + goodLen));

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT16(0x2009, mspGetPacket()->cmd);
    TEST_ASSERT_EQUAL_UINT32(1, mspGetFrameCount());
}

/* Size field larger than the RX buffer must be rejected before any payload
 * byte is written (tools/reference/inav-7.1.0-rc1/src/main/msp/msp_serial.c:197-206). */
void test_v2_oversized_payload_is_rejected(void)
{
    uint8_t header[5] = {
        0x00, 0x02, 0x20,
        (uint8_t)((MSP_PORT_INBUF_SIZE + 1) & 0xFF),
        (uint8_t)((MSP_PORT_INBUF_SIZE + 1) >> 8),
    };
    uint8_t crc = mspCrc8DvbS2(0, header, (int)sizeof(header));

    mspProcessByte('$');
    mspProcessByte('X');
    mspProcessByte('<');
    feedBytes(header, (int)sizeof(header));
    mspProcessByte(crc);

    TEST_ASSERT_EQUAL(MSP_STATE_IDLE, mspGetState());
    TEST_ASSERT_EQUAL_UINT32(0, mspGetFrameCount());

    feedV2Frame(0x2002, NULL, 0, false);

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT16(0x2002, mspGetPacket()->cmd);
}

/* MSPv1 must keep the previous semantics: raw command byte, XOR checksum over
 * header and payload, version 0. */
void test_v1_frame_still_completes(void)
{
    const uint8_t payload[2] = {0x11, 0x22};

    feedV1Frame(105, payload, 2);

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT8(0, mspGetPacket()->version);
    TEST_ASSERT_EQUAL_UINT16(105, mspGetPacket()->cmd);
    TEST_ASSERT_EQUAL_UINT16(2, mspGetPacket()->dataSize);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, mspGetPacket()->payload, 2);
}

/* Replies travel from the controller to the host, so the direction byte is '>'
 * (tools/reference/inav-7.1.0-rc1/src/main/msp/msp_serial.c:304, MSP_DIRECTION_REPLY). */
void test_encode_reply_uses_reply_direction(void)
{
    const uint8_t payload[3] = {0x10, 0x20, 0x30};
    mspPacket_t packet;
    uint8_t crc = 0;
    int len;

    memset(&packet, 0, sizeof(packet));
    packet.cmd = 0x2002;
    packet.dataSize = sizeof(payload);
    memcpy(packet.payload, payload, sizeof(payload));

    len = mspEncodePacket(&packet, s_frame, (int)sizeof(s_frame));

    TEST_ASSERT_EQUAL_INT(3 + 5 + (int)sizeof(payload) + 1, len);
    TEST_ASSERT_EQUAL_CHAR('$', (char)s_frame[0]);
    TEST_ASSERT_EQUAL_CHAR('X', (char)s_frame[1]);
    TEST_ASSERT_EQUAL_CHAR('>', (char)s_frame[2]);
    TEST_ASSERT_EQUAL_HEX8(0x00, s_frame[3]);
    TEST_ASSERT_EQUAL_HEX8(0x02, s_frame[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, s_frame[5]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)sizeof(payload), s_frame[6]);
    TEST_ASSERT_EQUAL_HEX8(0x00, s_frame[7]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, &s_frame[8], sizeof(payload));

    crc = mspCrc8DvbS2(crc, &s_frame[3], 5);
    crc = mspCrc8DvbS2(crc, payload, (int)sizeof(payload));
    TEST_ASSERT_EQUAL_HEX8(crc, s_frame[len - 1]);
}

void test_encode_zero_payload_reply_length(void)
{
    mspPacket_t packet;
    int len;

    memset(&packet, 0, sizeof(packet));
    packet.cmd = 0x2002;

    len = mspEncodePacket(&packet, s_frame, (int)sizeof(s_frame));

    TEST_ASSERT_EQUAL_INT(9, len);
    TEST_ASSERT_EQUAL_CHAR('>', (char)s_frame[2]);
    TEST_ASSERT_EQUAL_HEX8(mspCrc8DvbS2(0, &s_frame[3], 5), s_frame[8]);
}

/* The encoder must refuse a buffer that cannot hold the whole frame. */
void test_encode_refuses_short_buffer(void)
{
    mspPacket_t packet;

    memset(&packet, 0, sizeof(packet));
    packet.cmd = 0x2002;
    packet.dataSize = 3;

    TEST_ASSERT_EQUAL_INT(0, mspEncodePacket(&packet, s_frame, 8));
}

/* The encoder's own bytes must parse back into the same packet, which proves
 * the CRC coverage and field order match the receiver. */
void test_encode_round_trip_through_parser(void)
{
    const uint8_t payload[3] = {0xAA, 0xBB, 0xCC};
    mspPacket_t packet;
    int len;

    memset(&packet, 0, sizeof(packet));
    packet.cmd = 0x2010;
    packet.dataSize = sizeof(payload);
    memcpy(packet.payload, payload, sizeof(payload));

    len = mspEncodePacket(&packet, s_frame, (int)sizeof(s_frame));
    TEST_ASSERT_GREATER_THAN(0, len);

    feedBytes(s_frame, len);

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT8(2, mspGetPacket()->version);
    TEST_ASSERT_EQUAL_UINT16(0x2010, mspGetPacket()->cmd);
    TEST_ASSERT_EQUAL_UINT16(3, mspGetPacket()->dataSize);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, mspGetPacket()->payload, 3);
}

/* Two mspPort_t parsers must keep independent framing state: a partial frame
 * on one port cannot be completed or corrupted by a frame on the other. */
void test_two_port_parsers_are_independent(void)
{
    mspPort_t portA;
    mspPort_t portB;
    uint8_t frameA[MSP_PORT_OUTBUF_SIZE];
    uint8_t frameB[MSP_PORT_OUTBUF_SIZE];
    size_t lenA;
    size_t lenB;

    mspPortInit(&portA, -1, MSP_TRANSPORT_NONE, NULL);
    mspPortInit(&portB, -1, MSP_TRANSPORT_NONE, NULL);

    lenA = buildV2Frame(frameA, '<', 0x2002, NULL, 0, false);
    lenB = buildV2Frame(frameB, '<', 0x2009, NULL, 0, false);

    for (size_t i = 0; i < 5; i++) {
        mspPortProcessByte(&portA, frameA[i]);
    }
    for (size_t i = 0; i < lenB; i++) {
        mspPortProcessByte(&portB, frameB[i]);
    }

    TEST_ASSERT_EQUAL(MSP_STATE_HEADER_V2_NATIVE, portA.c_state);
    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, portB.c_state);
    TEST_ASSERT_EQUAL_UINT16(0x2009, portB.packet.cmd);

    for (size_t i = 5; i < lenA; i++) {
        mspPortProcessByte(&portA, frameA[i]);
    }
    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, portA.c_state);
    TEST_ASSERT_EQUAL_UINT16(0x2002, portA.packet.cmd);
    TEST_ASSERT_EQUAL_UINT16(0x2009, portB.packet.cmd);
}

/* v1 replies use the '$M>' framing moved out of console.c. */
void test_encode_v1_reply_bytes(void)
{
    const uint8_t payload[3] = {0x10, 0x20, 0x30};
    int len = mspEncodePacketV1(105, payload, (int)sizeof(payload), s_frame,
                                (int)sizeof(s_frame));

    TEST_ASSERT_EQUAL_INT(3 + 2 + (int)sizeof(payload) + 1, len);
    TEST_ASSERT_EQUAL_HEX8('$', s_frame[0]);
    TEST_ASSERT_EQUAL_HEX8('M', s_frame[1]);
    TEST_ASSERT_EQUAL_HEX8('>', s_frame[2]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)sizeof(payload), s_frame[3]);
    TEST_ASSERT_EQUAL_HEX8(105, s_frame[4]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, &s_frame[5], sizeof(payload));
    TEST_ASSERT_EQUAL_HEX8(mspChecksumXor(&s_frame[3], 2 + 3), s_frame[len - 1]);
    TEST_ASSERT_EQUAL_INT(0, mspEncodePacketV1(105, payload, 256, s_frame,
                                               (int)sizeof(s_frame)));
    TEST_ASSERT_EQUAL_INT(0, mspEncodePacketV1(105, payload, 3, s_frame, 5));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_two_port_parsers_are_independent);
    RUN_TEST(test_encode_v1_reply_bytes);
    RUN_TEST(test_v2_zero_payload_request_is_received);
    RUN_TEST(test_v2_single_byte_payload_request_is_received);
    RUN_TEST(test_v2_four_byte_payload_is_copied_verbatim);
    RUN_TEST(test_v2_bad_crc_is_dropped_and_next_frame_accepted);
    RUN_TEST(test_v2_bad_crc_does_not_swallow_next_start_byte);
    RUN_TEST(test_v2_oversized_payload_is_rejected);
    RUN_TEST(test_v1_frame_still_completes);
    RUN_TEST(test_encode_reply_uses_reply_direction);
    RUN_TEST(test_encode_zero_payload_reply_length);
    RUN_TEST(test_encode_refuses_short_buffer);
    RUN_TEST(test_encode_round_trip_through_parser);
    return UNITY_END();
}
