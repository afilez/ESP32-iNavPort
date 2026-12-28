/*
 * Jeti EX Bus wire protocol constants and CRC helpers.
 *
 * Constants, header offsets, state enum values and both CRC algorithms follow
 * iNav 8.0 src/main/rx/jetiexbus.h:20-43, src/main/rx/jetiexbus.c:63-114 and
 * src/main/telemetry/jetiexbus.c:195-203.  The CRC8 helper lives here so the
 * JETIEXBUS receiver and the Ex Telemetry responder share one implementation.
 */

#pragma once

#include <stdint.h>

#define JETIEXBUS_CHANNEL_COUNT         16
#define JETIEXBUS_BAUDRATE              125000
#define EXBUS_HEADER_LEN                6
#define EXBUS_CRC_LEN                   2
#define EXBUS_OVERHEAD                  (EXBUS_HEADER_LEN + EXBUS_CRC_LEN)
#define EXBUS_MAX_CHANNEL_FRAME_SIZE    (EXBUS_HEADER_LEN + JETIEXBUS_CHANNEL_COUNT * 2 + EXBUS_CRC_LEN)
#define EXBUS_MAX_REQUEST_FRAME_SIZE    9
#define EXBUS_MIN_FRAME_GAP_US          1000
#define EXBUS_EX_REQUEST                0x3A
#define EXBUS_START_CHANNEL_FRAME       (0x3E)
#define EXBUS_START_REQUEST_FRAME       (0x3D)
#define EXBUS_JETIBOX_REQUEST           (0x3B)
#define EXBUS_CHANNELDATA               (0x3E03)
#define EXBUS_CHANNELDATA_DATA_REQUEST  (0x3E01)
#define EXBUS_TELEMETRY_REQUEST         (0x3D01)

enum exBusHeader_e {
    EXBUS_HEADER_SYNC = 0,
    EXBUS_HEADER_REQ,
    EXBUS_HEADER_MSG_LEN,
    EXBUS_HEADER_PACKET_ID,
    EXBUS_HEADER_DATA_ID,
    EXBUS_HEADER_SUBLEN,
    EXBUS_HEADER_DATA
};

enum {
    EXBUS_STATE_ZERO = 0,
    EXBUS_STATE_IN_PROGRESS,
    EXBUS_STATE_RECEIVED,
    EXBUS_STATE_PROCESSED
};

/* iNav rx/jetiexbus.c:101-114: a valid frame over its full MSG_LEN yields 0. */
uint16_t jetiExBusCalcCRC16(uint8_t *pt, uint8_t msgLen);

/* iNav telemetry/jetiexbus.c:195-203: Ex Telemetry payload CRC8. */
uint8_t calcCRC8(uint8_t *pt, uint8_t msgLen);
