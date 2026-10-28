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

/* Cumulative link statistics.  Deliberately outside mspPacketReset(): that
 * function runs once per received frame, so statistics must survive it. */
static uint32_t s_frameCount;
static uint32_t s_checksumErrorCount;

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

/* Re-enter the parser with the current byte.  Used where a byte cannot belong
 * to the frame being parsed (a checksum byte, or a state that already failed)
 * so that a '$' is not silently swallowed.  iNav only re-arms on '$' from
 * MSP_IDLE (msp_serial.c:86-94); re-examining a rejected checksum byte is a
 * strict superset that cannot alter payload data. */
static void mspRestartFromIdle(uint8_t byte) {
    s_state = MSP_STATE_IDLE;
    s_offset = 0;
    if (byte == '$') {
        s_state = MSP_STATE_HEADER_START;
        s_packet.version = 0;
    }
}

int mspEncodePacket(mspPacket_t *packet, uint8_t *buf, int bufSize) {
    /* '$' + 'X' + direction + flags + cmd (2) + size (2) + payload + crc */
    const int frameSize = 3 + MSP_HEADER_V2_SIZE + (int)packet->dataSize + 1;

    if (bufSize < frameSize) {
        return 0;
    }

    /* MSPv2 header */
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

    /* Build MSPv2 native frame.  The direction byte is '>' for a reply: iNav
     * writes '>' unless the result is an error, and MSP_DIRECTION_REPLY is
     * what a host filters on (iNav/6.0/src/main/msp/msp_serial.c:304). */
    int pos = 0;
    buf[pos++] = '$';  /* magic */
    buf[pos++] = 'X';  /* v2 native */
    buf[pos++] = '>';  /* direction: controller -> host */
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

int mspEncodeErrorPacket(uint16_t cmd, uint8_t version, uint8_t *buf,
                         int bufSize) {
    int pos = 0;

    if (buf == NULL) {
        return 0;
    }

    if (version == 2) {
        /* '$' 'X' '!' flags(0) cmd(2 LE) size(0) CRC over flags..size */
        uint8_t header[MSP_HEADER_V2_SIZE];
        const int frameSize = 3 + MSP_HEADER_V2_SIZE + 1;

        if (bufSize < frameSize) {
            return 0;
        }
        header[0] = 0;
        header[1] = (uint8_t)(cmd & 0xFFu);
        header[2] = (uint8_t)(cmd >> 8);
        header[3] = 0;
        header[4] = 0;

        buf[pos++] = '$';
        buf[pos++] = 'X';
        buf[pos++] = '!';
        memcpy(&buf[pos], header, sizeof(header));
        pos += (int)sizeof(header);
        buf[pos++] = mspCrc8DvbS2(0, header, (int)sizeof(header));
        return pos;
    }

    /* '$' 'M' '!' size(0) cmd, XOR checksum over size + cmd only, i.e. the
     * same byte range iNav starts at V1_CHECKSUM_STARTPOS
     * (msp_serial.c:304-320). */
    {
        const int frameSize = 3 + MSP_HEADER_V1_SIZE + 1;

        if (bufSize < frameSize) {
            return 0;
        }
        buf[pos++] = '$';
        buf[pos++] = 'M';
        buf[pos++] = '!';
        buf[pos++] = 0;
        buf[pos++] = (uint8_t)(cmd & 0xFFu);
        buf[pos++] = mspChecksumXor(&buf[3], MSP_HEADER_V1_SIZE);
        return pos;
    }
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
        } else if (byte != '$') {
            s_state = MSP_STATE_IDLE;
        }
        break;

    case MSP_STATE_HEADER_M:
        if (byte == '<') {
            s_offset = 0;
            s_checksum1 = 0;
            s_state = MSP_STATE_HEADER_V1;
        } else if (byte == '$') {
            s_state = MSP_STATE_HEADER_START;
            s_packet.version = 0;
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
        } else if (byte == '$') {
            s_state = MSP_STATE_HEADER_START;
            s_packet.version = 0;
        } else {
            s_state = MSP_STATE_IDLE;
        }
        break;

    case MSP_STATE_HEADER_V1:
        s_inbuf[s_offset++] = byte;
        s_checksum1 ^= byte;
        if (s_offset >= MSP_HEADER_V1_SIZE) {
            uint8_t size = s_inbuf[0];
            uint8_t cmd = s_inbuf[1];

            /* A v1 length byte is at most 255 and MSP_PORT_INBUF_SIZE is 512,
             * so the payload always fits; the old runtime guard became a
             * constant-true comparison when the buffer grew. */
            _Static_assert(MSP_PORT_INBUF_SIZE > 255,
                           "MSPv1 length byte must always fit the payload");
            if (cmd == MSP_V2_FRAME_ID &&
                size >= (MSP_HEADER_V2_SIZE + 1)) {
                /* MSPv2 over v1 is not implemented; drop it cleanly instead
                 * of misparsing it as an 8-bit v1 command. */
                s_state = MSP_STATE_IDLE;
            } else {
                s_packet.cmd = cmd;
                s_packet.flags = 0;
                s_packet.dataSize = size;
                s_packet.version = 0;
                s_offset = 0;
                s_state = size > 0 ? MSP_STATE_PAYLOAD_V1
                                   : MSP_STATE_CHECKSUM_V1;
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

    case MSP_STATE_CHECKSUM_V1:
        /* iNav XORs the whole v1 header and payload in place and compares the
         * running checksum (msp_serial.c:134-177); it never recomputes it from
         * the payload buffer after the header was overwritten. */
        if (byte == s_checksum1) {
            memcpy(s_packet.payload, s_inbuf, s_packet.dataSize);
            s_frameCount++;
            s_state = MSP_STATE_COMMAND_RECEIVED;
        } else {
            s_checksumErrorCount++;
            mspRestartFromIdle(byte);
        }
        break;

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
        /* iNav covers flags + cmd + size + payload with CRC8-DVB-S2, header
         * included (msp_serial.c:219-255, crc.c:58-69). */
        if (byte == s_checksum2) {
            memcpy(s_packet.payload, s_inbuf, s_packet.dataSize);
            s_frameCount++;
            s_state = MSP_STATE_COMMAND_RECEIVED;
        } else {
            s_checksumErrorCount++;
            mspRestartFromIdle(byte);
        }
        break;

    case MSP_STATE_COMMAND_RECEIVED:
        mspRestartFromIdle(byte);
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

uint32_t mspGetFrameCount(void) {
    return s_frameCount;
}

uint32_t mspGetChecksumErrorCount(void) {
    return s_checksumErrorCount;
}

void mspProtocolStatsReset(void) {
    s_frameCount = 0;
    s_checksumErrorCount = 0;
}
