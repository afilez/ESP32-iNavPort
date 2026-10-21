#include "crsf_protocol.h"

#include <string.h>

static uint8_t crc8Update(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (int i = 0; i < 8; i++) {
        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
    return crc;
}

uint8_t crsfCrc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc = crc8Update(crc, data[i]);
    }
    return crc;
}

static void resetFrame(crsfParser_t *parser)
{
    parser->framePosition = 0;
    parser->payloadPosition = 0;
    parser->frameDone = false;
}

static void unpackChannels(crsfParser_t *parser)
{
    uint32_t acc = 0;
    int bits = 0;
    int channel = 0;

    for (int i = 0; i < CRSF_FRAMETYPE_RC_CHANNELS_PAYLOAD_SIZE && channel < CRSF_MAX_CHANNEL; i++) {
        acc |= (uint32_t)parser->frame.payload[i] << bits;
        bits += 8;
        while (bits >= 11 && channel < CRSF_MAX_CHANNEL) {
            parser->channels[channel++] = (uint16_t)(acc & 0x7FF);
            acc >>= 11;
            bits -= 11;
        }
    }
    parser->haveChannels = true;
}

static void decodeLinkStatistics(crsfParser_t *parser)
{
    if (parser->frame.payloadLength < 3) {
        return;
    }
    parser->rssi = parser->frame.payload[0];
    parser->linkQuality = parser->frame.payload[1];
    parser->snr = (int8_t)parser->frame.payload[2];
}

void crsfParserInit(crsfParser_t *parser, uint8_t expectedAddress)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    parser->expectedAddress = expectedAddress;
}

bool crsfParserProcessByte(crsfParser_t *parser, uint8_t byte)
{
    if (parser == NULL) {
        return false;
    }

    if (parser->framePosition == 0) {
        if (parser->expectedAddress != 0 && byte != parser->expectedAddress) {
            return false;
        }
        memset(&parser->frame, 0, sizeof(parser->frame));
        parser->frame.address = byte;
        parser->framePosition = 1;
        parser->frameDone = false;
        return false;
    }

    if (parser->framePosition == 1) {
        if (byte < CRSF_FRAME_LENGTH_TYPE_CRC || byte > CRSF_FRAME_SIZE_MAX - 2) {
            resetFrame(parser);
            return false;
        }
        parser->frame.length = byte;
        parser->frame.payloadLength = (uint8_t)(byte - CRSF_FRAME_LENGTH_TYPE_CRC);
        if (parser->frame.payloadLength > CRSF_PAYLOAD_SIZE_MAX) {
            resetFrame(parser);
            return false;
        }
        parser->framePosition = 2;
        return false;
    }

    if (parser->framePosition == 2) {
        parser->frame.type = byte;
        parser->framePosition = 3;
        parser->payloadPosition = 0;
        return false;
    }

    if (parser->payloadPosition < parser->frame.payloadLength) {
        parser->frame.payload[parser->payloadPosition++] = byte;
        return false;
    }

    uint8_t crc = crc8Update(0, parser->frame.type);
    for (uint8_t i = 0; i < parser->frame.payloadLength; i++) {
        crc = crc8Update(crc, parser->frame.payload[i]);
    }
    parser->frame.crc = byte;
    parser->frame.valid = (crc == byte);
    parser->framePosition = 0;
    parser->payloadPosition = 0;

    if (!parser->frame.valid) {
        parser->frameDone = false;
        return false;
    }

    if (parser->frame.type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED &&
        parser->frame.payloadLength >= CRSF_FRAMETYPE_RC_CHANNELS_PAYLOAD_SIZE) {
        unpackChannels(parser);
    } else if (parser->frame.type == CRSF_FRAMETYPE_LINK_STATISTICS) {
        decodeLinkStatistics(parser);
    }

    parser->frameDone = true;
    return true;
}

bool crsfParserFrameDone(const crsfParser_t *parser)
{
    return parser != NULL && parser->frameDone;
}

const crsfFrame_t *crsfParserGetFrame(const crsfParser_t *parser)
{
    return parser != NULL ? &parser->frame : NULL;
}

const uint16_t *crsfParserGetChannels(const crsfParser_t *parser)
{
    return parser != NULL ? parser->channels : NULL;
}

bool crsfParserHasChannels(const crsfParser_t *parser)
{
    return parser != NULL && parser->haveChannels;
}

uint8_t crsfParserGetLinkQuality(const crsfParser_t *parser)
{
    return parser != NULL ? parser->linkQuality : 0;
}

void crsfParserClearFrame(crsfParser_t *parser)
{
    if (parser != NULL) {
        parser->frameDone = false;
    }
}

int crsfBuildFrame(uint8_t address, uint8_t type, const uint8_t *payload,
                   uint8_t payloadLength, uint8_t *out, size_t outSize)
{
    if (out == NULL || payloadLength > CRSF_PAYLOAD_SIZE_MAX ||
        (payloadLength > 0 && payload == NULL)) {
        return 0;
    }

    size_t total = (size_t)payloadLength + CRSF_FRAME_LENGTH_NON_PAYLOAD;
    if (outSize < total) {
        return 0;
    }

    out[0] = address;
    out[1] = (uint8_t)(payloadLength + CRSF_FRAME_LENGTH_TYPE_CRC);
    out[2] = type;
    if (payloadLength > 0) {
        memcpy(&out[3], payload, payloadLength);
    }

    uint8_t crc = crsfCrc8(&out[2], (size_t)payloadLength + 1);
    out[3 + payloadLength] = crc;
    return (int)total;
}

int crsfBuildAirspeedFrame(uint8_t address, float airspeedKmh,
                           uint8_t *out, size_t outSize)
{
    uint32_t scaled = 0;
    if (airspeedKmh > 0.0f) {
        scaled = (uint32_t)(airspeedKmh * 10.0f + 0.5f);
        if (scaled > 0xFFFF) {
            scaled = 0xFFFF;
        }
    }

    uint8_t payload[2] = {
        (uint8_t)(scaled >> 8),
        (uint8_t)(scaled & 0xFF),
    };
    return crsfBuildFrame(address, CRSF_FRAMETYPE_AIRSPEED, payload,
                          sizeof(payload), out, outSize);
}
