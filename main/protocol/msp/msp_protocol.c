/*
 * MSP Protocol Implementation
 *
 * Implements MSPv1 and MSPv2 (native and over v1) parsers.
 * Based on iNav source: src/main/msp/msp_serial.c
 */

#include "msp_protocol.h"
#include "string.h"

/* Legacy test/WS6-removal parser.  The runtime uses mspPorts[] from
 * msp_serial.c; this context only backs the old public wrappers. */
static mspPort_t s_defaultPort;

/* Cumulative link statistics.  They span every port and deliberately survive
 * mspPacketReset(), which runs once per received frame. */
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

void mspPortInit(mspPort_t *port, int identifier, mspTransport_t transport,
                 mspWriteFn write) {
    if (port == NULL) {
        return;
    }
    memset(port, 0, sizeof(*port));
    port->identifier = identifier;
    port->transport = transport;
    port->write = write;
    port->allocated = transport != MSP_TRANSPORT_NONE;
    mspPortReset(port);
}

void mspPortReset(mspPort_t *port) {
    if (port == NULL) {
        return;
    }
    port->c_state = MSP_STATE_IDLE;
    port->offset = 0;
    port->dataSize = 0;
    port->mspVersion = 0;
    port->cmdFlags = 0;
    port->cmdMSP = 0;
    port->checksum1 = 0;
    port->checksum2 = 0;
    memset(port->inBuf, 0, sizeof(port->inBuf));
    memset(&port->packet, 0, sizeof(port->packet));
}

/* Re-enter the parser with the current byte.  Used where a byte cannot belong
 * to the frame being parsed (a checksum byte, or a state that already failed)
 * so that a '$' is not silently swallowed.  iNav only re-arms on '$' from
 * MSP_IDLE (msp_serial.c:86-94); re-examining a rejected checksum byte is a
 * strict superset that cannot alter payload data. */
static void mspRestartFromIdle(mspPort_t *port, uint8_t byte) {
    port->c_state = MSP_STATE_IDLE;
    port->offset = 0;
    if (byte == '$') {
        port->c_state = MSP_STATE_HEADER_START;
        port->mspVersion = 0;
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
     * what a host filters on (tools/reference/inav-7.1.0-rc1/src/main/msp/msp_serial.c:304). */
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

int mspEncodePacketV1(uint16_t cmd, const uint8_t *payload, int len,
                      uint8_t *buf, int bufSize) {
    int pos = 0;
    uint8_t checksum;

    if (buf == NULL || len < 0 || len > 255) {
        return 0;
    }
    if (bufSize < 3 + MSP_HEADER_V1_SIZE + len + 1) {
        return 0;
    }

    buf[pos++] = '$';
    buf[pos++] = 'M';
    buf[pos++] = '>';
    buf[pos++] = (uint8_t)len;
    buf[pos++] = (uint8_t)cmd;
    checksum = (uint8_t)len ^ (uint8_t)cmd;
    for (int i = 0; i < len; i++) {
        buf[pos++] = payload[i];
        checksum ^= payload[i];
    }
    buf[pos++] = checksum;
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

void mspPortProcessByte(mspPort_t *port, uint8_t byte) {
    if (port == NULL) {
        return;
    }

    switch (port->c_state) {
    case MSP_STATE_IDLE:
        if (byte == '$') {
            port->c_state = MSP_STATE_HEADER_START;
            port->mspVersion = 0;
        }
        break;

    case MSP_STATE_HEADER_START:
        if (byte == 'M') {
            port->c_state = MSP_STATE_HEADER_M;
        } else if (byte == 'X') {
            port->c_state = MSP_STATE_HEADER_X;
        } else if (byte != '$') {
            port->c_state = MSP_STATE_IDLE;
        }
        break;

    case MSP_STATE_HEADER_M:
        if (byte == '<') {
            port->offset = 0;
            port->checksum1 = 0;
            port->mspVersion = 0;
            port->c_state = MSP_STATE_HEADER_V1;
        } else if (byte == '$') {
            port->c_state = MSP_STATE_HEADER_START;
            port->mspVersion = 0;
        } else {
            port->c_state = MSP_STATE_IDLE;
        }
        break;

    case MSP_STATE_HEADER_X:
        if (byte == '<' || byte == '>') {
            port->offset = 0;
            port->checksum2 = 0;
            port->mspVersion = 2;
            port->c_state = MSP_STATE_HEADER_V2_NATIVE;
        } else if (byte == '$') {
            port->c_state = MSP_STATE_HEADER_START;
            port->mspVersion = 0;
        } else {
            port->c_state = MSP_STATE_IDLE;
        }
        break;

    case MSP_STATE_HEADER_V1:
        port->inBuf[port->offset++] = byte;
        port->checksum1 ^= byte;
        if (port->offset >= MSP_HEADER_V1_SIZE) {
            uint8_t size = port->inBuf[0];
            uint8_t cmd = port->inBuf[1];

            /* A v1 length byte is at most 255 and MSP_PORT_INBUF_SIZE is 512,
             * so the payload always fits; the old runtime guard became a
             * constant-true comparison when the buffer grew. */
            _Static_assert(MSP_PORT_INBUF_SIZE > 255,
                           "MSPv1 length byte must always fit the payload");
            if (cmd == MSP_V2_FRAME_ID &&
                size >= (MSP_HEADER_V2_SIZE + 1)) {
                /* MSPv2 over v1 is not implemented; drop it cleanly instead
                 * of misparsing it as an 8-bit v1 command. */
                port->c_state = MSP_STATE_IDLE;
            } else {
                port->cmdMSP = cmd;
                port->cmdFlags = 0;
                port->dataSize = size;
                port->offset = 0;
                port->c_state = size > 0 ? MSP_STATE_PAYLOAD_V1
                                         : MSP_STATE_CHECKSUM_V1;
            }
        }
        break;

    case MSP_STATE_PAYLOAD_V1:
        port->inBuf[port->offset++] = byte;
        port->checksum1 ^= byte;
        if (port->offset >= port->dataSize) {
            port->c_state = MSP_STATE_CHECKSUM_V1;
        }
        break;

    case MSP_STATE_CHECKSUM_V1:
        /* iNav XORs the whole v1 header and payload in place and compares the
         * running checksum (msp_serial.c:134-177); it never recomputes it from
         * the payload buffer after the header was overwritten. */
        if (byte == port->checksum1) {
            port->packet.version = port->mspVersion;
            port->packet.flags = port->cmdFlags;
            port->packet.cmd = port->cmdMSP;
            port->packet.dataSize = port->dataSize;
            memcpy(port->packet.payload, port->inBuf, port->dataSize);
            s_frameCount++;
            port->c_state = MSP_STATE_COMMAND_RECEIVED;
        } else {
            s_checksumErrorCount++;
            mspRestartFromIdle(port, byte);
        }
        break;

    case MSP_STATE_HEADER_V2_NATIVE:
        port->inBuf[port->offset++] = byte;
        port->checksum2 = mspCrc8DvbS2(port->checksum2, &byte, 1);
        if (port->offset >= MSP_HEADER_V2_SIZE) {
            port->cmdFlags = port->inBuf[0];
            port->cmdMSP = port->inBuf[1] | (port->inBuf[2] << 8);
            port->dataSize = port->inBuf[3] | (port->inBuf[4] << 8);

            if (port->dataSize > MSP_PORT_INBUF_SIZE) {
                port->c_state = MSP_STATE_IDLE;
            } else if (port->dataSize > 0) {
                port->offset = 0;
                port->c_state = MSP_STATE_PAYLOAD_V2_NATIVE;
            } else {
                port->c_state = MSP_STATE_CHECKSUM_V2_NATIVE;
            }
        }
        break;

    case MSP_STATE_PAYLOAD_V2_NATIVE:
        port->checksum2 = mspCrc8DvbS2(port->checksum2, &byte, 1);
        if (port->offset < MSP_PORT_INBUF_SIZE) {
            port->inBuf[port->offset++] = byte;
        }
        if (port->offset >= port->dataSize) {
            port->c_state = MSP_STATE_CHECKSUM_V2_NATIVE;
        }
        break;

    case MSP_STATE_CHECKSUM_V2_NATIVE:
        /* iNav covers flags + cmd + size + payload with CRC8-DVB-S2, header
         * included (msp_serial.c:219-255, crc.c:58-69). */
        if (byte == port->checksum2) {
            port->packet.version = port->mspVersion;
            port->packet.flags = port->cmdFlags;
            port->packet.cmd = port->cmdMSP;
            port->packet.dataSize = port->dataSize;
            memcpy(port->packet.payload, port->inBuf, port->dataSize);
            s_frameCount++;
            port->c_state = MSP_STATE_COMMAND_RECEIVED;
        } else {
            s_checksumErrorCount++;
            mspRestartFromIdle(port, byte);
        }
        break;

    case MSP_STATE_COMMAND_RECEIVED:
        mspRestartFromIdle(port, byte);
        break;

    default:
        port->c_state = MSP_STATE_IDLE;
        break;
    }
}

void mspProcessByte(uint8_t byte) {
    mspPortProcessByte(&s_defaultPort, byte);
}

mspState_t mspGetState(void) {
    return s_defaultPort.c_state;
}

const mspPacket_t* mspGetPacket(void) {
    return &s_defaultPort.packet;
}

void mspPacketReset(void) {
    mspPortReset(&s_defaultPort);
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
