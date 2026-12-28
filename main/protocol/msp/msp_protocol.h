/*
 * MSP Protocol Definition Header
 *
 * Based on iNav 7.1.0-RC1 sources:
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

/* MSPv2 sensor commands (iNav msp/msp_protocol_v2_sensor.h:20-21). */
#define MSP2_SENSOR_RANGEFINDER 0x1F01
#define MSP2_SENSOR_GPS         0x1F03
#define MSP2_SENSOR_AIRSPEED    0x1F06

/* iNav msp/msp_protocol_v2_sensor_msg.h:33-36. */
typedef struct __attribute__((packed)) {
    uint8_t quality;    /* [0;255] */
    int32_t distanceMm; /* Negative value for out of range */
} mspSensorRangefinderDataMessage_t;

/* MSP message sizes */
#define MSP_HEADER_V1_SIZE      2   /* size + cmd */
#define MSP_HEADER_V2_SIZE      5   /* flags + cmd(2B) + size(2B) */
#define MSP_JUMBO_HEADER_SIZE   2   /* additional header for payload >= 255 */
#define MSP_V2_EXTRA_SIZE       3   /* v2 fields in v1 packet */

/*
 * Input buffer: 512 bytes.  MSP2_INAV_SET_SERVO_MIXER (0x2021) carries up to
 * MAX_SERVO_RULES * 6 = 192 bytes of payload plus the 8-byte header, and a
 * v2 frame is rejected above this limit by the parser.
 *
 * Output buffer: 1024 bytes.  mspPacket_t.payload is the outbound relay
 * buffer as well as the inbound payload store: console.c handleMsp() copies
 * the handler reply into a stack mspPacket_t and encodes it from there.  It
 * must therefore hold the largest reply the handler can produce, not the
 * largest request.  That is MSP2_INAV_LOGIC_CONDITIONS (0x2022, 64 x 14 =
 * 896 bytes), followed by MSP2_INAV_LED_STRIP_CONFIG_EX (0x2048, 128 x 5 =
 * 640 bytes) and MSP_LED_STRIP_CONFIG (0x0030, 128 x 4 = 512 bytes).  Sizing
 * this array by MSP_PORT_INBUF_SIZE truncated the relay: the frame header
 * written into the overlapping frame[] scratch buffer replaced the payload
 * tail, so the transmitted CRC no longer matched and the Configurator
 * dropped the 640/896-byte replies.
 */
#define MSP_PORT_INBUF_SIZE    512
#define MSP_PORT_OUTBUF_SIZE   1024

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
    uint8_t    payload[MSP_PORT_OUTBUF_SIZE]; /* Inbound payload + outbound relay */
    uint8_t    version;     /* 0=MSPv1, 1=MSPv2 over v1, 2=MSPv2 native */
} mspPacket_t;

_Static_assert(sizeof(((mspPacket_t *)0)->payload) >= MSP_PORT_OUTBUF_SIZE,
               "mspPacket_t.payload must hold any accepted outbound reply");

/* MSP response types */
typedef enum {
    MSP_RESULT_ACK = 1,
    MSP_RESULT_ERROR = -1,
    MSP_RESULT_NO_REPLY = 0
} mspResult_t;

/* iNav MAX_MSP_PORT_COUNT (msp_serial.h:25).  The USB console is an
 * additional instance outside this array, so the runtime never caps at one. */
#define MAX_MSP_PORT_COUNT 6
#define MSP_PORT_IDENTIFIER_NONE (-1)

typedef enum {
    MSP_TRANSPORT_NONE = 0,
    MSP_TRANSPORT_UART,
    MSP_TRANSPORT_CONSOLE
} mspTransport_t;

struct mspPort_s;

/* A transport write callback owns the framing destination: the console
 * supplies consoleWrite, a UART port leaves it NULL and uses serialWrite. */
typedef int (*mspWriteFn)(const uint8_t *buf, int len);

/* Optional all-or-nothing write used for MSP_SIMULATOR (HIL) replies.  A
 * transport that cannot promise the whole frame must return 0.  NULL keeps the
 * blocking write path. */
typedef int (*mspTryWriteFn)(const uint8_t *buf, int len);

/* One MSP parser context, modelled on iNav mspPort_t (msp_serial.h:86-99). */
typedef struct mspPort_s {
    int              identifier;
    mspTransport_t   transport;
    mspWriteFn       write;
    mspTryWriteFn    tryWrite;
    bool             allocated;
    bool             cliPending;
    uint32_t         lastActivityMs;
    mspState_t       c_state;
    uint8_t          inBuf[MSP_PORT_INBUF_SIZE];
    uint16_t         offset;
    uint16_t         dataSize;
    uint8_t          mspVersion;
    uint8_t          cmdFlags;
    uint16_t         cmdMSP;
    uint8_t          checksum1;
    uint8_t          checksum2;
    mspPacket_t      packet;
} mspPort_t;

/* Full initialisation of a port context. */
void mspPortInit(mspPort_t *port, int identifier, mspTransport_t transport,
                 mspWriteFn write);

/* Clear the parser/packet state, preserving identifier, transport and write. */
void mspPortReset(mspPort_t *port);

/* Per-port parser: consume one byte.  A complete frame leaves c_state at
 * MSP_STATE_COMMAND_RECEIVED and the packet in port->packet. */
void mspPortProcessByte(mspPort_t *port, uint8_t byte);

/* Process incoming MSP byte (called for each received byte) */
/* Legacy single-port accessors over one default mspPort_t.  The runtime uses
 * mspPorts[] + msp_serial; WS6 removes these wrappers. */
void mspProcessByte(uint8_t byte);


/* Get parsed MSP packet (call after COMMAND_RECEIVED state) */
const mspPacket_t* mspGetPacket(void);

/* Clear internal state after processing packet */
void mspPacketReset(void);

/* Encode MSP packet into bytes (for sending response) */
int mspEncodePacket(mspPacket_t *packet, uint8_t *buf, int bufSize);

/* Encode an MSPv1 reply.  console.c used to carry this privately. */
int mspEncodePacketV1(uint16_t cmd, const uint8_t *payload, int len,
                      uint8_t *buf, int bufSize);

/* Encode an MSP error reply for a rejected request.  iNav answers a failed
 * command with the same header version as the request, the direction byte
 * '!' instead of '>' and an empty payload
 * (tools/reference/inav-7.1.0-rc1/src/main/msp/msp_serial.c:300-340).  version is the request
 * packet version (0 = MSPv1, 2 = MSPv2 native); any other value is treated as
 * v1.  Returns the number of bytes written, or 0 when bufSize is too small.
 * Never allocates; the caller owns buf. */
int mspEncodeErrorPacket(uint16_t cmd, uint8_t version, uint8_t *buf,
                         int bufSize);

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
