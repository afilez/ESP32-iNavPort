#include "crsf_protocol.h"

static crsfRcChannelsPacked_t s_packedChannels;
static crsfFrame_t s_frame;
static uint16_t s_channelData[CRSF_MAX_CHANNEL];
static bool s_frameDone;
static uint8_t s_framePosition;
static uint32_t s_payloadPosition;

uint8_t crsfFrameCRC(uint8_t *buf, int len) {
    uint8_t crc = buf[0];
    for (int i = 1; i < len - 1; i++) {
        crc ^= buf[i];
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

void crsfProcessByte(uint8_t byte) {
    if (s_framePosition == 0) {
        if (byte == CRSF_SYNC_BYTE) {
            s_framePosition = 1;
        }
        return;
    }

    const int fullFrameLength = s_framePosition < 3 ? 5 : s_frame.length + CRSF_FRAME_LENGTH_NON_PAYLOAD;

    crsfFrame_t *frame = &s_frame;

    if (s_framePosition < fullFrameLength) {
        switch (s_framePosition) {
        case 1:
            frame->length = byte;
            break;
        case 2:
            frame->type = byte;
            if (frame->length < CRSF_FRAME_LENGTH_TYPE_CRC) {
                goto reset;
            }
            break;
        default:
            if (s_framePosition <= frame->length + 1) {
                frame->payload[s_payloadPosition++] = byte;
            }
            break;
        }

        s_framePosition++;

        if (s_framePosition == fullFrameLength) {
            uint8_t receivedCRC = byte;
            s_frame.length = frame->length;
            s_frame.address = frame->address;
            s_frameDone = true;
            s_framePosition = 0;
            return;
        }
    }

reset:
    s_framePosition = 0;
    s_frameDone = false;
    memset(&s_frame, 0, sizeof(s_frame));
    s_payloadPosition = 0;
}

const crsfFrame_t *crsfGetFrame(void) {
    return &s_frame;
}

void crsfFrameReset(void) {
    s_framePosition = 0;
    s_frameDone = false;
    memset(&s_frame, 0, sizeof(s_frame));
    s_payloadPosition = 0;
}

uint16_t crsfReadChannel(uint8_t chan) {
    if (chan >= CRSF_MAX_CHANNEL) {
        return 1500;
    }
    return s_channelData[chan];
}

bool crsfFrameDone(void) {
    return s_frameDone;
}
