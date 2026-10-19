#include "crsf_protocol.h"
#include <string.h>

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
    crsfFrame_t *frame = &s_frame;
    
    if (s_framePosition == 0) {
        if (byte == CRSF_SYNC_BYTE) {
            s_framePosition = 1;
        }
        return;
    }

    if (s_framePosition == 1) {
        /* Received address */
        frame->address = byte;
        s_framePosition++;
        return;
    }

    if (s_framePosition == 2) {
        /* Received frameLength */
        frame->length = byte;
        s_framePosition++;
        if (frame->length < CRSF_FRAME_LENGTH_TYPE_CRC) {
            goto reset;
        }
        return;
    }

    /* s_framePosition >= 3: type, payload, CRC */
    if (s_framePosition <= s_frame.length + 2) {
        if (s_framePosition == 3) { /* type field */
            frame->type = byte;
        } else { /* payload and CRC fields */
            int payloadByteIndex = s_framePosition - 3 - 1;
            if (payloadByteIndex < frame->length - 2) {
                frame->payload[s_payloadPosition++] = byte;
            }
        }
        s_framePosition++;
        if (s_framePosition > s_frame.length + 2) {
            s_frameDone = true;
            s_framePosition = 0;
        }
        return;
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
