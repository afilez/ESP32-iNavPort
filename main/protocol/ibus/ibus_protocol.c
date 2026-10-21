/*
 * FlySky iBUS telemetry sensor implementation: answer receiver requests.
 *
 * The receiver drives the bus: discover (0x8X) -> echo the request,
 * sensor type (0x9X) -> type/size frame, measurement (0xA0|addr) -> value.
 * All frames are little endian; checksum = 0xFFFF - sum(bytes before checksum).
 */

#include "ibus_protocol.h"
#include "bridge/msp_to_crsf.h"
#include "uart/uart_manager.h"
#include "uart/uart_config.h"

#include <string.h>

#define IBUS_REQUEST_LEN  4
#define IBUS_RESPONSE_LEN 6

/* Time to wait for the local echo of a just-sent frame. */
#define IBUS_ECHO_TIMEOUT_MS 1

static uint8_t s_rxBuf[IBUS_REQUEST_LEN];
static uint8_t s_rxLen;

/* Bytes read while filtering a local echo that are not part of it.  They are
 * parsed on the next ibusProcess() call, outside this call stack. */
static uint8_t s_pending[UART_BUF_IBUS_SIZE];
static int s_pendingLen;

static void ibusRxByte(uint8_t byte);

static uint16_t ibusChecksum(const uint8_t *buf, size_t len)
{
    uint16_t chk = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        chk -= buf[i];
    }
    return chk;
}

static void sendFrame(const uint8_t *frame, size_t len)
{
    uartWriteIBUS(frame, (int)len);

    /* A single-wire bus loops the frame back into RX.  Read exactly the bytes
     * just sent: a matching prefix is the echo and is dropped.  Anything else
     * is real traffic (e.g. the next poll) and is queued for the parser, so a
     * full-duplex build does not lose the request that follows the response. */
    uint8_t echo[IBUS_RESPONSE_LEN];
    int n = uartReadIBUSExact(echo, (int)len, IBUS_ECHO_TIMEOUT_MS);
    if (n == (int)len && memcmp(echo, frame, len) == 0) {
        return;
    }
    if (n > 0) {
        if (n > (int)sizeof(s_pending) - s_pendingLen) {
            n = (int)sizeof(s_pending) - s_pendingLen;
        }
        memcpy(s_pending + s_pendingLen, echo, (size_t)n);
        s_pendingLen += n;
    }
}

static void sendTypeResponse(void)
{
    uint8_t frame[IBUS_RESPONSE_LEN] = {
        IBUS_RESPONSE_LEN,
        (uint8_t)(IBUS_SENSOR_TYPE | IBUS_SENSOR_ADDRESS),
        IBUS_TYPE_SPE,
        2,
        0,
        0,
    };
    uint16_t chk = ibusChecksum(frame, 4);
    frame[4] = (uint8_t)(chk & 0xFF);
    frame[5] = (uint8_t)(chk >> 8);
    sendFrame(frame, sizeof(frame));
}

static uint16_t airspeedKmh(void)
{
    if (!bridgeHasValidReading()) {
        return 0;
    }

    float kmh = bridgeGetAirspeedKmh();
    if (kmh <= 0.0f) {
        return 0;
    }
    if (kmh >= 65535.0f) {
        return 65535;
    }
    return (uint16_t)(kmh + 0.5f);
}

static void sendMeasurementResponse(void)
{
    uint16_t value = airspeedKmh();
    uint8_t frame[IBUS_RESPONSE_LEN] = {
        IBUS_RESPONSE_LEN,
        (uint8_t)(IBUS_MEASUREMENT | IBUS_SENSOR_ADDRESS),
        (uint8_t)(value & 0xFF),
        (uint8_t)(value >> 8),
        0,
        0,
    };
    uint16_t chk = ibusChecksum(frame, 4);
    frame[4] = (uint8_t)(chk & 0xFF);
    frame[5] = (uint8_t)(chk >> 8);
    sendFrame(frame, sizeof(frame));
}

static bool requestValid(const uint8_t *req)
{
    if (req[0] != IBUS_REQUEST_LEN) {
        return false;
    }
    uint16_t rx = (uint16_t)(req[2] | (req[3] << 8));
    return rx == ibusChecksum(req, 2);
}

static void handleRequest(const uint8_t *req)
{
    if ((req[1] & 0x0F) != IBUS_SENSOR_ADDRESS) {
        return;
    }

    switch (req[1] & 0xF0) {
    case IBUS_DISCOVER_SENSOR:
        sendFrame(req, IBUS_REQUEST_LEN);
        break;
    case IBUS_SENSOR_TYPE:
        sendTypeResponse();
        break;
    case IBUS_MEASUREMENT:
        sendMeasurementResponse();
        break;
    default:
        break;
    }
}

static void ibusRxByte(uint8_t byte)
{
    if (s_rxLen < IBUS_REQUEST_LEN) {
        s_rxBuf[s_rxLen++] = byte;
    }
    if (s_rxLen < IBUS_REQUEST_LEN) {
        return;
    }

    if (requestValid(s_rxBuf)) {
        handleRequest(s_rxBuf);
        s_rxLen = 0;
    } else {
        memmove(s_rxBuf, s_rxBuf + 1, IBUS_REQUEST_LEN - 1);
        s_rxLen = IBUS_REQUEST_LEN - 1;
    }
}

bool ibusInit(void)
{
    s_rxLen = 0;
    s_pendingLen = 0;
    memset(s_rxBuf, 0, sizeof(s_rxBuf));
    memset(s_pending, 0, sizeof(s_pending));
    return true;
}

void ibusProcess(void)
{
    uint8_t buf[UART_BUF_IBUS_SIZE];
    int len;

    if (s_pendingLen > 0) {
        uint8_t pending[UART_BUF_IBUS_SIZE];
        int n = s_pendingLen;
        memcpy(pending, s_pending, (size_t)n);
        s_pendingLen = 0;
        for (int i = 0; i < n; i++) {
            ibusRxByte(pending[i]);
        }
    }

    while ((len = uartReadIBUS(buf, 0)) > 0) {
        for (int i = 0; i < len; i++) {
            ibusRxByte(buf[i]);
        }
    }
}

bool ibusHasValidReading(void)
{
    return bridgeHasValidReading();
}

float ibusGetAirspeedKmh(void)
{
    return bridgeGetAirspeedKmh();
}

uint16_t ibusCalculateChecksum(const uint8_t *buf, size_t len)
{
    return ibusChecksum(buf, len);
}
