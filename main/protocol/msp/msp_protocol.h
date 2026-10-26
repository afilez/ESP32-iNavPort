/*
 * MSP Protocol Definition Header
 *
 * Based on iNav 6.0 sources:
 *   src/main/msp/msp.h
 *   src/main/msp/msp_serial.h
 *   src/main/msp/msp_protocol.h
 *   src/main/msp/msp_protocol_v2_sensor.h
 *
 * MSP (MultiWii Serial Protocol) is used for communication with
 * the airspeed sensor. This implementation supports both MSPv1
 * and MSPv2 (native and over v1).
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

/* MSP frame magic bytes */
#define MSP_V1_MAGIC        '$'
#define MSP_V2_NATIVE_MAGIC 'X'

/* MSP direction: 0=read from FC, 1=write to FC */
#define MSP_DIR_READ        0
#define MSP_DIR_WRITE       1

/* MSP flags */
#define MSP_FLAG_DONT_REPLY (1 << 0)

/* MSPv2 frame command identifier (when embedded in MSPv1) */
#define MSP_V2_FRAME_ID     255

/* MSPv2 sensor message range */
#define MSP2_IS_SENSOR_MSG(cmd) ((cmd) >= 0x1F00 && (cmd) <= 0x1FFF)

/* MSPv2 sensor commands */
#define MSP2_SENSOR_AIRSPEED    0x1F06

/* MSP message sizes */
#define MSP_HEADER_V1_SIZE      2   /* size + cmd */
#define MSP_HEADER_V2_SIZE      5   /* flags + cmd(2B) + size(2B) */
#define MSP_JUMBO_HEADER_SIZE   2   /* additional header for payload >= 255 */
#define MSP_V2_EXTRA_SIZE       3   /* v2 fields in v1 packet */

#define MSP_PORT_INBUF_SIZE    192
#define MSP_PORT_OUTBUF_SIZE   512

/* State machine states */
typedef enum {
    MSP_STATE_IDLE,
    MSP_STATE_HEADER_START,     /* Waiting for '$' or 'X' */
    MSP_STATE_HEADER_M,         /* Waiting for '<' after '$' */
    MSP_STATE_HEADER_X,         /* Waiting for '<' after 'X' */
    MSP_STATE_HEADER_V1,        /* Receiving MSPv1 header (size+cmd) */
    MSP_STATE_HEADER_V2_NATIVE, /* Receiving MSPv2 header */
    MSP_STATE_HEADER_V2_OVER_V1,/* Receiving v2 header embedded in v1 payload */
    MSP_STATE_PAYLOAD_V1,       /* Receiving MSPv1 payload */
    MSP_STATE_PAYLOAD_V2_NATIVE,/* Receiving MSPv2 payload */
    MSP_STATE_PAYLOAD_V2_OVER_V1,/* Receiving v2 payload over v1 */
    MSP_STATE_CHECKSUM_V1,      /* Verifying MSPv1 checksum */
    MSP_STATE_CHECKSUM_V2_NATIVE,/* Verifying MSPv2 CRC */
    MSP_STATE_CHECKSUM_V2_OVER_V1,/* Verifying both checksums */
    MSP_STATE_COMMAND_RECEIVED  /* Packet valid, ready to process */
} mspState_t;

/* MSP packet structure */
typedef struct {
    uint8_t    flags;       /* MSP flags (direction, don't reply, etc) */
    uint16_t   cmd;         /* Command code */
    uint16_t   dataSize;    /* Payload size */
    uint8_t    payload[MSP_PORT_INBUF_SIZE]; /* Payload buffer */
    uint8_t    version;     /* 0=MSPv1, 1=MSPv2 over v1, 2=MSPv2 native */
} mspPacket_t;

/* MSP response types */
typedef enum {
    MSP_RESULT_ACK = 1,
    MSP_RESULT_ERROR = -1,
    MSP_RESULT_NO_REPLY = 0
} mspResult_t;

/* Process incoming MSP byte (called for each received byte) */
void mspProcessByte(uint8_t byte);

/* Get parsed MSP packet (call after COMMAND_RECEIVED state) */
const mspPacket_t* mspGetPacket(void);

/* Clear internal state after processing packet */
void mspPacketReset(void);

/* Encode MSP packet into bytes (for sending response) */
int mspEncodePacket(mspPacket_t *packet, uint8_t *buf, int bufSize);

/* CRC8 DVB-S2 implementation */
uint8_t mspCrc8DvbS2(uint8_t crc, const uint8_t *data, int len);

/* XOR checksum for MSPv1 */
uint8_t mspChecksumXor(const uint8_t *data, int len);

/* Internal state access for testing */
mspState_t mspGetState(void);

/* Link statistics for diagnosis; they outlive mspPacketReset(). */
uint32_t mspGetFrameCount(void);
uint32_t mspGetChecksumErrorCount(void);
void mspProtocolStatsReset(void);
