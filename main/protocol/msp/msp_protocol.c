/*
 * MSP Protocol Implementation
 *
 * Implements MSPv1 and MSPv2 (native and over v1) parsers.
 * Based on iNav source: src/main/msp/msp_serial.c
 */

#include "msp_protocol.h"
#include "string.h"
#include <stdio.h>

static mspState_t s_state = MSP_STATE_IDLE;
static mspPacket_t s_packet;
static uint16_t s_offset;
static uint8_t s_checksum1;
static uint8_t s_checksum2;
static uint8_t s_inbuf[MSP_PORT_INBUF_SIZE];

uint8_t mspCrc8DvbS2(uint8_t crc, const uint8_t *data, int len) {
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0xD5;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

uint8_t mspChecksumXor(const uint8_t *data, int len) {
    uint8_t checksum = 0;
    for (int i = 0; i < len; i++) {
        checksum ^= data[i];
    }
    return checksum;
}

int mspEncodePacket(mspPacket_t *packet, uint8_t *buf, int bufSize) {
    if (bufSize < 6) {
        return 0;
    }

    /* MSPv2 header */
    uint8_t magic = 'M';
    uint8_t direction = '>' ;
    uint16_t size = packet->dataSize;
    uint16_t cmd = packet->cmd;
    uint8_t flags = packet->flags;

    /* Calculate checksums */
    uint8_t crc = 0;
    crc = mspCrc8DvbS2(crc, &flags, 1);
    crc = mspCrc8DvbS2(crc, (uint8_t*)&cmd, 2);
    crc = mspCrc8DvbS2(crc, (uint8_t*)&size, 2);
    for (int i = 0; i < packet->dataSize; i++) {
        crc = mspCrc8DvbS2(crc, &packet->payload[i], 1);
    }

    /* Build MSPv2 native frame */
    int pos = 0;
    buf[pos++] = '$';  /* magic */
    buf[pos++] = 'X';  /* v2 native */
    buf[pos++] = '<';  /* direction */
    buf[pos++] = flags;
    buf[pos++] = cmd & 0xFF;
    buf[pos++] = (cmd >> 8) & 0xFF;
    buf[pos++] = size & 0xFF;
    buf[pos++] = (size >> 8) & 0xFF;
    for (int i = 0; i < packet->dataSize; i++) {
        buf[pos++] = packet->payload[i];
    }
    buf[pos++] = crc;

    return pos;
}

void mspProcessByte(uint8_t byte) {
    switch (s_state) {
    case MSP_STATE_IDLE:
        if (byte == '$') {
            s_state = MSP_STATE_HEADER_START;
            s_packet.version = 0;
        }
        break;

    case MSP_STATE_HEADER_START:
        if (byte == 'M') {
            s_state = MSP_STATE_HEADER_M;
        } else if (byte == 'X') {
            s_state = MSP_STATE_HEADER_X;
        } else {
            s_state = MSP_STATE_IDLE;
        }
        break;

    case MSP_STATE_HEADER_M:
        if (byte == '<') {
            s_offset = 0;
            s_checksum1 = 0;
            s_state = MSP_STATE_HEADER_V1;
        } else {
            s_state = MSP_STATE_IDLE;
        }
        break;

    case MSP_STATE_HEADER_X:
        if (byte == '<' || byte == '>') {
            s_offset = 0;
            s_checksum2 = 0;
            s_packet.version = 2;
            s_state = MSP_STATE_HEADER_V2_NATIVE;
        } else {
            s_state = MSP_STATE_IDLE;
        }
        break;

    case MSP_STATE_HEADER_V1:
        s_inbuf[s_offset++] = byte;
        s_checksum1 ^= byte;
        if (s_offset >= 2) {
            uint8_t size = s_inbuf[0];
            uint16_t cmd = s_inbuf[1] | (s_inbuf[0] << 8);

            if (cmd == MSP_V2_FRAME_ID && size > 0) {
                /* MSPv2 over v1 - size already consumed as first byte of v2 header */
                s_state = MSP_STATE_HEADER_V2_OVER_V1;

            } else {
                /* MSPv1 */
                s_packet.cmd = cmd;
                s_packet.flags = 0;
                s_packet.dataSize = size;
                if (size > 0) {
                    s_offset = 0;
                    s_state = MSP_STATE_PAYLOAD_V1;

                } else {
                    s_state = MSP_STATE_CHECKSUM_V1;
                }
            }
        }
        break;

    case MSP_STATE_PAYLOAD_V1:
        s_inbuf[s_offset++] = byte;
        s_checksum1 ^= byte;
        if (s_offset >= s_packet.dataSize) {
            s_state = MSP_STATE_CHECKSUM_V1;
        }
        break;

    case MSP_STATE_CHECKSUM_V1: {
        uint8_t expected = mspChecksumXor(s_inbuf, s_offset + 1);
        if (byte == expected) {
            s_packet.cmd = s_inbuf[1] | (s_inbuf[0] << 8);
            s_packet.dataSize = s_inbuf[0];
            s_packet.flags = 0;
            s_packet.version = 0;
            memcpy(s_packet.payload, s_inbuf + 2, s_packet.dataSize);
            s_state = MSP_STATE_COMMAND_RECEIVED;
            break;
        } else {
            s_state = MSP_STATE_IDLE;
        }
        break;
    }

    case MSP_STATE_HEADER_V2_NATIVE:
        s_inbuf[s_offset++] = byte;
        s_checksum2 = mspCrc8DvbS2(s_checksum2, &byte, 1);
        if (s_offset >= MSP_HEADER_V2_SIZE) {
            s_packet.flags = s_inbuf[0];
            s_packet.cmd = s_inbuf[1] | (s_inbuf[2] << 8);
            s_packet.dataSize = s_inbuf[3] | (s_inbuf[4] << 8);

            if (s_packet.dataSize > MSP_PORT_INBUF_SIZE) {
                s_state = MSP_STATE_IDLE;
            } else if (s_packet.dataSize > 0) {
                s_offset = 0;
                s_state = MSP_STATE_PAYLOAD_V2_NATIVE;
            } else {
                s_state = MSP_STATE_CHECKSUM_V2_NATIVE;
            }
        }
        break;

    case MSP_STATE_PAYLOAD_V2_NATIVE:
        s_checksum2 = mspCrc8DvbS2(s_checksum2, &byte, 1);
        if (s_offset < MSP_PORT_INBUF_SIZE) {
            s_inbuf[s_offset++] = byte;
        }
        if (s_offset >= s_packet.dataSize) {
            s_state = MSP_STATE_CHECKSUM_V2_NATIVE;
        }
        break;

    case MSP_STATE_CHECKSUM_V2_NATIVE:
        if (byte == s_checksum2) {
            memcpy(s_packet.payload, s_inbuf, s_packet.dataSize);
            s_state = MSP_STATE_COMMAND_RECEIVED;
        } else {
            s_state = MSP_STATE_IDLE;
        }
        break;

    case MSP_STATE_COMMAND_RECEIVED:
        s_state = MSP_STATE_IDLE;
        break;

    default:
        s_state = MSP_STATE_IDLE;
        break;
    }
}

mspState_t mspGetState(void) {
    return s_state;
}

const mspPacket_t* mspGetPacket(void) {
    return &s_packet;
}

void mspPacketReset(void) {
    s_state = MSP_STATE_IDLE;
    memset(&s_packet, 0, sizeof(s_packet));
    memset(s_inbuf, 0, sizeof(s_inbuf));
    s_offset = 0;
    s_checksum1 = 0;
    s_checksum2 = 0;
}
