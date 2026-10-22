/*
 * FlySky iBUS receiver-side slave.
 *
 * The receiver drives the bus and the device answers.  Two frame types share
 * the slave RX line:
 *   - 32-byte IA6B servo frame: 0x20 0x40, 14 uint16 LE channels, checksum LE.
 *     The upper nibbles of the first six channel high bytes carry channels
 *     15/16 (iNav 6.0 src/main/rx/ibus.c:171-178).  Channels 17/18 are not
 *     parsed because the shared rcChannels_t has only 16 slots.
 *   - 4-byte telemetry request: 0x04, cmd|addr, checksum LE.  Discovery is
 *     echoed, sensor type returns the type and size, measurement returns the
 *     stored value.  Only the configured voltage and airspeed addresses are
 *     served.
 * Responses are written immediately and non-blocking, with no fixed
 * turnaround delay.
 */

#include "ibus_slave.h"

#if !defined(TEST_MODE)
#include "target_config.h"
#endif

#if defined(TEST_MODE) || (defined(TARGET_RC_SOURCE_IBUS) && TARGET_RC_SOURCE_IBUS)

#include "ibus_protocol.h"
#include "platform.h"
#include "uart/uart_manager.h"

#include <stddef.h>
#include <string.h>

#if defined(TEST_MODE)
#ifndef TARGET_IBUS_SLAVE_PORT
#define TARGET_IBUS_SLAVE_PORT 0
#endif
#ifndef TARGET_IBUS_SLAVE_VOLTAGE_ADDR
#define TARGET_IBUS_SLAVE_VOLTAGE_ADDR 1
#endif
#ifndef TARGET_IBUS_SLAVE_AIRSPEED_ADDR
#define TARGET_IBUS_SLAVE_AIRSPEED_ADDR 2
#endif
#endif

#define IBUS_SLAVE_SERVO_LEN      32
#define IBUS_SLAVE_REQUEST_LEN    4
#define IBUS_SLAVE_RESPONSE_LEN   6
#define IBUS_SLAVE_ECHO_MAX       IBUS_SLAVE_RESPONSE_LEN
#define IBUS_SLAVE_RX_BUF_LEN     (IBUS_SLAVE_SERVO_LEN * 2)
#define IBUS_SLAVE_SERVO_HEADER   0x40
#define IBUS_SLAVE_DIRECT_CHANNELS 14
#define IBUS_SLAVE_TYPE_VOLTAGE   0x03
#define IBUS_SLAVE_TYPE_AIRSPEED  IBUS_TYPE_SPE
#define IBUS_SLAVE_VOLTAGE_INVALID 0x8000
#define IBUS_SLAVE_AIRSPEED_INVALID 0

static ibusSlaveChannels_t s_channels;
static uint16_t s_voltage01V;
static bool s_voltageValid;
static uint16_t s_airspeedKmh;
static bool s_airspeedValid;

static uint8_t s_rxBuf[IBUS_SLAVE_RX_BUF_LEN];
static uint8_t s_rxLen;

static uint8_t s_echoBuf[IBUS_SLAVE_ECHO_MAX];
static uint8_t s_echoLen;
static uint8_t s_echoIndex;

volatile uint32_t ibusSlaveByteCount;
volatile uint32_t ibusSlaveServoCount;
volatile uint32_t ibusSlaveRequestCount;

static uint16_t ibusChecksum(const uint8_t *buf, uint8_t len)
{
    uint16_t chk = 0xFFFF;
    for (uint8_t i = 0; i < len; i++) {
        chk = (uint16_t)(chk - buf[i]);
    }
    return chk;
}

static bool frameValid(const uint8_t *buf, uint8_t len)
{
    if (len < IBUS_SLAVE_REQUEST_LEN) {
        return false;
    }
    uint16_t expected = ibusChecksum(buf, (uint8_t)(len - 2));
    uint16_t received = (uint16_t)(buf[len - 2] | (buf[len - 1] << 8));
    return expected == received;
}

static void sendFrame(const uint8_t *frame, uint8_t len)
{
    uartWriteIBUSPort(TARGET_IBUS_SLAVE_PORT, frame, (int)len);
    memcpy(s_echoBuf, frame, len);
    s_echoLen = len;
    s_echoIndex = 0;
}

static void storeServoFrame(const uint8_t *buf)
{
    for (uint8_t i = 0; i < IBUS_SLAVE_DIRECT_CHANNELS; i++) {
        s_channels.raw[i] = (uint16_t)(buf[2 + 2 * i] |
                                       ((buf[3 + 2 * i] & 0x0F) << 8));
    }
    for (uint8_t i = IBUS_SLAVE_DIRECT_CHANNELS;
         i < IBUS_SLAVE_CHANNEL_COUNT; i++) {
        uint8_t offset = (uint8_t)(3 + 6 * (i - IBUS_SLAVE_DIRECT_CHANNELS));
        s_channels.raw[i] = (uint16_t)(((buf[offset] & 0xF0) >> 4) |
                                       (buf[offset + 2] & 0xF0) |
                                       ((buf[offset + 4] & 0xF0) << 4));
    }
    s_channels.count = IBUS_SLAVE_CHANNEL_COUNT;
    s_channels.valid = true;
    s_channels.lastUpdateMs = platformMillis();
    ibusSlaveServoCount++;
}

static void sendTypeResponse(uint8_t addr, uint8_t type)
{
    uint8_t frame[IBUS_SLAVE_RESPONSE_LEN] = {
        IBUS_SLAVE_RESPONSE_LEN,
        (uint8_t)(IBUS_SENSOR_TYPE | addr),
        type,
        2,
        0,
        0,
    };
    uint16_t chk = ibusChecksum(frame, 4);
    frame[4] = (uint8_t)(chk & 0xFF);
    frame[5] = (uint8_t)(chk >> 8);
    sendFrame(frame, (uint8_t)sizeof(frame));
}

static void sendMeasurementResponse(uint8_t addr, uint16_t value)
{
    uint8_t frame[IBUS_SLAVE_RESPONSE_LEN] = {
        IBUS_SLAVE_RESPONSE_LEN,
        (uint8_t)(IBUS_MEASUREMENT | addr),
        (uint8_t)(value & 0xFF),
        (uint8_t)(value >> 8),
        0,
        0,
    };
    uint16_t chk = ibusChecksum(frame, 4);
    frame[4] = (uint8_t)(chk & 0xFF);
    frame[5] = (uint8_t)(chk >> 8);
    sendFrame(frame, (uint8_t)sizeof(frame));
}

static void handleRequest(const uint8_t *req)
{
    uint8_t command = req[1] & 0xF0;
    uint8_t addr = req[1] & 0x0F;
    ibusSlaveRequestCount++;
    bool voltage = (addr == TARGET_IBUS_SLAVE_VOLTAGE_ADDR);
    bool airspeed = (addr == TARGET_IBUS_SLAVE_AIRSPEED_ADDR);

    if (!voltage && !airspeed) {
        return;
    }

    if (command == IBUS_DISCOVER_SENSOR) {
        sendFrame(req, IBUS_SLAVE_REQUEST_LEN);
        return;
    }

    if (command == IBUS_SENSOR_TYPE) {
        sendTypeResponse(addr, voltage ? IBUS_SLAVE_TYPE_VOLTAGE
                                       : IBUS_SLAVE_TYPE_AIRSPEED);
        return;
    }

    if (command == IBUS_MEASUREMENT) {
        uint16_t value;
        if (voltage) {
            value = s_voltageValid ? s_voltage01V : IBUS_SLAVE_VOLTAGE_INVALID;
        } else {
            value = s_airspeedValid ? s_airspeedKmh : IBUS_SLAVE_AIRSPEED_INVALID;
        }
        sendMeasurementResponse(addr, value);
    }
}

static void consumeFrame(uint8_t len)
{
    memmove(s_rxBuf, s_rxBuf + len, (size_t)(s_rxLen - len));
    s_rxLen = (uint8_t)(s_rxLen - len);
}

static void parserByte(uint8_t byte)
{
    if (s_rxLen >= IBUS_SLAVE_RX_BUF_LEN) {
        memmove(s_rxBuf, s_rxBuf + 1, (size_t)(IBUS_SLAVE_RX_BUF_LEN - 1));
        s_rxLen--;
    }
    s_rxBuf[s_rxLen++] = byte;

    for (;;) {
        if (s_rxLen == 0) {
            return;
        }

        uint8_t frameLen = s_rxBuf[0];

        if (frameLen == IBUS_SLAVE_SERVO_LEN) {
            if (s_rxLen >= 2 && s_rxBuf[1] != IBUS_SLAVE_SERVO_HEADER) {
                consumeFrame(1);
                continue;
            }
            if (s_rxLen < IBUS_SLAVE_SERVO_LEN) {
                return;
            }
            if (!frameValid(s_rxBuf, IBUS_SLAVE_SERVO_LEN)) {
                consumeFrame(1);
                continue;
            }
            storeServoFrame(s_rxBuf);
            consumeFrame(IBUS_SLAVE_SERVO_LEN);
            continue;
        }

        if (frameLen == IBUS_SLAVE_REQUEST_LEN) {
            if (s_rxLen < IBUS_SLAVE_REQUEST_LEN) {
                return;
            }
            if (!frameValid(s_rxBuf, IBUS_SLAVE_REQUEST_LEN)) {
                consumeFrame(1);
                continue;
            }
            handleRequest(s_rxBuf);
            consumeFrame(IBUS_SLAVE_REQUEST_LEN);
            continue;
        }

        consumeFrame(1);
    }
}

static void rxByte(uint8_t byte)
{
    if (s_echoIndex < s_echoLen) {
        if (byte == s_echoBuf[s_echoIndex]) {
            s_echoIndex++;
            return;
        }

        /* A full-duplex bus does not loop the response back.  The already
         * matched prefix is real traffic and must reach the parser, so copy it
         * out before parsing, because a response may overwrite the echo. */
        uint8_t prefix[IBUS_SLAVE_ECHO_MAX];
        uint8_t matched = s_echoIndex;
        memcpy(prefix, s_echoBuf, matched);
        s_echoLen = 0;
        s_echoIndex = 0;
        for (uint8_t i = 0; i < matched; i++) {
            parserByte(prefix[i]);
        }
        parserByte(byte);
        return;
    }

    parserByte(byte);
}

bool ibusSlaveInit(void)
{
    memset(&s_channels, 0, sizeof(s_channels));
    s_voltage01V = IBUS_SLAVE_VOLTAGE_INVALID;
    s_voltageValid = false;
    s_airspeedKmh = IBUS_SLAVE_AIRSPEED_INVALID;
    s_airspeedValid = false;
    memset(s_rxBuf, 0, sizeof(s_rxBuf));
    s_rxLen = 0;
    memset(s_echoBuf, 0, sizeof(s_echoBuf));
    s_echoLen = 0;
    s_echoIndex = 0;
    ibusSlaveByteCount = 0;
    ibusSlaveServoCount = 0;
    ibusSlaveRequestCount = 0;
    return true;
}

void ibusSlaveProcess(void)
{
    uint8_t buf[IBUS_SLAVE_SERVO_LEN];
    int len;

    while ((len = uartReadIBUSPort(TARGET_IBUS_SLAVE_PORT, buf,
                                   (int)sizeof(buf), 0)) > 0) {
        ibusSlaveByteCount += (uint32_t)len;
        for (int i = 0; i < len; i++) {
            rxByte(buf[i]);
        }
    }
}

const ibusSlaveChannels_t *ibusSlaveGetChannels(void)
{
    return &s_channels;
}

void ibusSlaveSetMeasurements(uint16_t voltage01V, bool voltageValid,
                              uint16_t airspeedKmh, bool airspeedValid)
{
    s_voltage01V = voltage01V;
    s_voltageValid = voltageValid;
    s_airspeedKmh = airspeedKmh;
    s_airspeedValid = airspeedValid;
}

#else

bool ibusSlaveInit(void) { return true; }
void ibusSlaveProcess(void) {}
const ibusSlaveChannels_t *ibusSlaveGetChannels(void) { static ibusSlaveChannels_t s; return &s; }
void ibusSlaveSetMeasurements(uint16_t v, bool vv, uint16_t a, bool av) { (void)v; (void)vv; (void)a; (void)av; }

#endif
