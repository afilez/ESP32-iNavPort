/*
 * CRSF Protocol Definition Header
 *
 * Based on iNav 6.0 sources:
 *   src/main/rx/crsf.h
 *   src/main/telemetry/crsf.h
 *
 * CRSF (Crossfire Protocol) is used for communication with
 * ELRS receivers. Supports both RX (receiving RC channels)
 * and telemetry TX (sending data back to transmitter).
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#define CRSF_BAUDRATE           420000
#define CRSF_SYNC_BYTE          0xC8
#define CRSF_FRAME_SIZE_MAX     64
#define CRSF_PAYLOAD_SIZE_MAX   (CRSF_FRAME_SIZE_MAX - 6)
#define CRSF_MAX_CHANNEL        17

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

/* Frame payload sizes */
#define CRSF_FRAMETYPE_RC_CHANNELS_PAYLOAD_SIZE 22
#define CRSF_FRAME_LENGTH_ADDRESS 1
#define CRSF_FRAME_LENGTH_FRAMELENGTH 1
#define CRSF_FRAME_LENGTH_TYPE 1
#define CRSF_FRAME_LENGTH_CRC 1
#define CRSF_FRAME_LENGTH_TYPE_CRC 2
#define CRSF_FRAME_LENGTH_EXT_TYPE_CRC 4
#define CRSF_FRAME_LENGTH_NON_PAYLOAD 4

/* RC Channel packed payload structure (22 bytes) */
/* 16 channels x 11 bits = 22 bytes (LSB first) */
typedef struct __attribute__((packed)) {
    uint16_t chan0   : 11;
    uint16_t chan1   : 11;
    uint16_t chan2   : 11;
    uint16_t chan3   : 11;
    uint16_t chan4   : 11;
    uint16_t chan5   : 11;
    uint16_t chan6   : 11;
    uint16_t chan7   : 11;
    uint16_t chan8   : 11;
    uint16_t chan9   : 11;
    uint16_t chan10  : 11;
    uint16_t chan11  : 11;
    uint16_t chan12  : 11;
    uint16_t chan13  : 11;
    uint16_t chan14  : 11;
    uint16_t chan15  : 11;
    uint8_t rc_crc;  /* CRC of payload */
} crsfRcChannelsPacked_t;

#define CRSF_RC_CHANNELS_PAYLOAD_WITH_CRC_SIZE 23

/* CRSF frame buffer structure */
typedef struct {
    uint8_t address;
    uint8_t length;
    uint8_t type;
    uint8_t payload[CRSF_PAYLOAD_SIZE_MAX];
    uint8_t crc;
    bool valid;
} crsfFrame_t;

/* Process a received CRSF byte (state machine) */
void crsfProcessByte(uint8_t byte);

/* Get the latest parsed CRSF frame */
const crsfFrame_t* crsfGetFrame(void);

/* Reset internal state */
void crsfFrameReset(void);

/* Read raw RC channel value (0-16) */
uint16_t crsfReadChannel(uint8_t chan);

/* Check if frame done and valid */
bool crsfFrameDone(void);

/* Get CRC8 for CRSF frame */
uint8_t crsfFrameCRC(uint8_t *buf, int len);
