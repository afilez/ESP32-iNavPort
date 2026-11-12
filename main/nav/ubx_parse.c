/*
 * UBX frame parser core.
 *
 * Reference: iNav 8.0 src/main/io/gps_ublox.c:803-880.
 */

#include "nav/ubx_parse.h"

#include "nav/gnss_solution.h"

#include <stddef.h>

#define UBX_SYNC_1 0xB5U
#define UBX_SYNC_2 0x62U

#define UBX_CLASS_ACK 0x05U
#define UBX_ID_ACK    0x01U
#define UBX_ID_NAK    0x00U

typedef enum {
    UBX_STATE_SYNC1 = 0,
    UBX_STATE_SYNC2,
    UBX_STATE_CLASS,
    UBX_STATE_ID,
    UBX_STATE_LEN_LO,
    UBX_STATE_LEN_HI,
    UBX_STATE_PAYLOAD,
    UBX_STATE_CK_A,
    UBX_STATE_CK_B,
} ubxState_t;

static ubxState_t s_state = UBX_STATE_SYNC1;
static uint8_t s_payload[UBX_MAX_PAYLOAD_SIZE];
static uint16_t s_payloadLen;
static uint16_t s_index;
static uint8_t s_class;
static uint8_t s_id;
static uint8_t s_calcA;
static uint8_t s_calcB;
static uint8_t s_ckA;

static uint8_t s_lastClass;
static uint8_t s_lastId;
static uint16_t s_lastLen;

static bool s_ackPending;
static uint8_t s_ackClass;
static uint8_t s_ackId;
static bool s_ackIsNak;

static void checksumAccumulate(uint8_t byte)
{
    s_calcA = (uint8_t)(s_calcA + byte);
    s_calcB = (uint8_t)(s_calcB + s_calcA);
}

void ubxParseReset(void)
{
    s_state = UBX_STATE_SYNC1;
    s_payloadLen = 0U;
    s_index = 0U;
    s_calcA = 0U;
    s_calcB = 0U;
    s_ckA = 0U;
}

static void frameStart(void)
{
    s_state = UBX_STATE_CLASS;
    s_calcA = 0U;
    s_calcB = 0U;
    s_index = 0U;
    s_payloadLen = 0U;
}

static void frameComplete(void)
{
    s_lastClass = s_class;
    s_lastId = s_id;
    s_lastLen = s_payloadLen;
    gnssStatsPacket();

    if (s_class == UBX_CLASS_ACK &&
        (s_id == UBX_ID_ACK || s_id == UBX_ID_NAK) && s_payloadLen >= 2U) {
        s_ackClass = s_payload[0];
        s_ackId = s_payload[1];
        s_ackIsNak = s_id == UBX_ID_NAK;
        s_ackPending = true;
    }
    s_state = UBX_STATE_SYNC1;
}

static void frameError(void)
{
    gnssStatsError();
    s_state = UBX_STATE_SYNC1;
}

static void feedByte(uint8_t byte)
{
    switch (s_state) {
    case UBX_STATE_SYNC1:
        if (byte == UBX_SYNC_1) {
            s_state = UBX_STATE_SYNC2;
        }
        break;

    case UBX_STATE_SYNC2:
        if (byte == UBX_SYNC_2) {
            frameStart();
        } else if (byte != UBX_SYNC_1) {
            s_state = UBX_STATE_SYNC1;
        }
        break;

    case UBX_STATE_CLASS:
        s_class = byte;
        checksumAccumulate(byte);
        s_state = UBX_STATE_ID;
        break;

    case UBX_STATE_ID:
        s_id = byte;
        checksumAccumulate(byte);
        s_state = UBX_STATE_LEN_LO;
        break;

    case UBX_STATE_LEN_LO:
        s_payloadLen = byte;
        checksumAccumulate(byte);
        s_state = UBX_STATE_LEN_HI;
        break;

    case UBX_STATE_LEN_HI:
        s_payloadLen |= (uint16_t)((uint16_t)byte << 8);
        checksumAccumulate(byte);
        if (s_payloadLen > UBX_MAX_PAYLOAD_SIZE) {
            frameError();
        } else if (s_payloadLen == 0U) {
            s_state = UBX_STATE_CK_A;
        } else {
            s_index = 0U;
            s_state = UBX_STATE_PAYLOAD;
        }
        break;

    case UBX_STATE_PAYLOAD:
        s_payload[s_index] = byte;
        checksumAccumulate(byte);
        s_index++;
        if (s_index >= s_payloadLen) {
            s_state = UBX_STATE_CK_A;
        }
        break;

    case UBX_STATE_CK_A:
        s_ckA = byte;
        s_state = UBX_STATE_CK_B;
        break;

    case UBX_STATE_CK_B:
        if (byte == s_calcB && s_ckA == s_calcA) {
            frameComplete();
        } else {
            frameError();
        }
        break;

    default:
        s_state = UBX_STATE_SYNC1;
        break;
    }
}

uint16_t ubxParseFeed(const uint8_t *data, uint16_t len)
{
    if (data == NULL) {
        return 0U;
    }
    for (uint16_t i = 0U; i < len; i++) {
        feedByte(data[i]);
    }
    return len;
}

bool ubxParseTakeAck(uint8_t *cls, uint8_t *id, bool *isNak)
{
    if (!s_ackPending) {
        return false;
    }
    if (cls != NULL) {
        *cls = s_ackClass;
    }
    if (id != NULL) {
        *id = s_ackId;
    }
    if (isNak != NULL) {
        *isNak = s_ackIsNak;
    }
    s_ackPending = false;
    return true;
}

const uint8_t *ubxParseLastPayload(uint16_t *len)
{
    if (len != NULL) {
        *len = s_lastLen;
    }
    return s_payload;
}

uint8_t ubxParseLastClass(void)
{
    return s_lastClass;
}

uint8_t ubxParseLastId(void)
{
    return s_lastId;
}
