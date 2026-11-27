/*
 * CRSF Protocol Definition Header
 *
 * Based on iNav 7.1.0-RC1 sources:
 *   src/main/rx/crsf.h
 *   src/main/telemetry/crsf.c
 *
 * The parser is per-port: each CRSF link owns one crsfParser_t.  Frames are
 * validated with CRC8/DVB-S2 over Type + Payload before they are exposed.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CRSF_BAUDRATE           420000
#define CRSF_SYNC_BYTE          0xC8
#define CRSF_FRAME_SIZE_MAX     64
#define CRSF_PAYLOAD_SIZE_MAX   (CRSF_FRAME_SIZE_MAX - 4)
#define CRSF_MAX_CHANNEL        16

/* CRSF Address definitions */
typedef enum {
    CRSF_ADDRESS_BROADCAST = 0x00,
    CRSF_ADDRESS_USB = 0x10,
    CRSF_ADDRESS_TBS_CORE_PNP_PRO = 0x80,
    CRSF_ADDRESS_CURRENT_SENSOR = 0xC0,
    CRSF_ADDRESS_GPS = 0xC2,
    CRSF_ADDRESS_FLIGHT_CONTROLLER = 0xC8,
    CRSF_ADDRESS_RADIO_TRANSMITTER = 0xEA,
    CRSF_ADDRESS_CRSF_RECEIVER = 0xEC,
    CRSF_ADDRESS_CRSF_TRANSMITTER = 0xEE
} crsfAddress_t;

/* CRSF Frame types */
typedef enum {
    CRSF_FRAMETYPE_GPS = 0x02,
    CRSF_FRAMETYPE_VARIO_SENSOR = 0x07,
    CRSF_FRAMETYPE_BATTERY_SENSOR = 0x08,
    CRSF_FRAMETYPE_BAROVARIO_SENSOR = 0x09,
    CRSF_FRAMETYPE_AIRSPEED = 0x0A,
    CRSF_FRAMETYPE_RPM = 0x0C,
    CRSF_FRAMETYPE_TEMPERATURE = 0x0D,
    CRSF_FRAMETYPE_LINK_STATISTICS = 0x14,
    CRSF_FRAMETYPE_RC_CHANNELS_PACKED = 0x16,
    CRSF_FRAMETYPE_ATTITUDE = 0x1E,
    CRSF_FRAMETYPE_FLIGHT_MODE = 0x21,
    CRSF_FRAMETYPE_DEVICE_PING = 0x28,
    CRSF_FRAMETYPE_DEVICE_INFO = 0x29,
    CRSF_FRAMETYPE_MSP_REQ = 0x7A,
    CRSF_FRAMETYPE_MSP_RESP = 0x7B,
    CRSF_FRAMETYPE_MSP_WRITE = 0x7C
} crsfFrameType_t;

#define CRSF_FRAMETYPE_RC_CHANNELS_PAYLOAD_SIZE 22
#define CRSF_FRAME_LENGTH_ADDRESS 1
#define CRSF_FRAME_LENGTH_FRAMELENGTH 1
#define CRSF_FRAME_LENGTH_TYPE 1
#define CRSF_FRAME_LENGTH_CRC 1
#define CRSF_FRAME_LENGTH_TYPE_CRC 2
#define CRSF_FRAME_LENGTH_EXT_TYPE_CRC 4
#define CRSF_FRAME_LENGTH_NON_PAYLOAD 4

typedef struct {
    uint8_t address;
    uint8_t length;
    uint8_t type;
    uint8_t payload[CRSF_PAYLOAD_SIZE_MAX];
    uint8_t payloadLength;
    uint8_t crc;
    bool valid;
} crsfFrame_t;

typedef struct {
    crsfFrame_t frame;
    uint16_t channels[CRSF_MAX_CHANNEL];
    uint8_t framePosition;
    uint8_t payloadPosition;
    bool frameDone;
    bool haveChannels;
    uint8_t linkQuality;
    uint8_t rssi;
    int8_t snr;
    uint8_t expectedAddress;
} crsfParser_t;

void crsfParserInit(crsfParser_t *parser, uint8_t expectedAddress);
bool crsfParserProcessByte(crsfParser_t *parser, uint8_t byte);
bool crsfParserFrameDone(const crsfParser_t *parser);
const crsfFrame_t *crsfParserGetFrame(const crsfParser_t *parser);
const uint16_t *crsfParserGetChannels(const crsfParser_t *parser);
bool crsfParserHasChannels(const crsfParser_t *parser);
uint8_t crsfParserGetLinkQuality(const crsfParser_t *parser);
void crsfParserClearFrame(crsfParser_t *parser);

uint8_t crsfCrc8(const uint8_t *data, size_t len);
int crsfBuildFrame(uint8_t address, uint8_t type, const uint8_t *payload,
                   uint8_t payloadLength, uint8_t *out, size_t outSize);
int crsfBuildAirspeedFrame(uint8_t address, float airspeedKmh,
                           uint8_t *out, size_t outSize);
int crsfBuildAirspeedFrameX10(uint8_t address, uint16_t airspeedKmhX10,
                              uint8_t *out, size_t outSize);
