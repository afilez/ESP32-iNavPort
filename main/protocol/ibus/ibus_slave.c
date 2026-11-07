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
 *
 * Parser state is per instance.  The contextless entry points at the end are a
 * WS5 compatibility shim over one default context.
 */

#include "ibus_slave.h"

#if !defined(TEST_MODE)
#include "target_config.h"
#endif

#include "ibus_protocol.h"
#include "platform.h"
#include "uart/serial_port.h"

#include <stddef.h>
#include <string.h>

#ifndef TARGET_IBUS_SLAVE_PORT
#define TARGET_IBUS_SLAVE_PORT 0
#endif
#ifndef TARGET_IBUS_SLAVE_VOLTAGE_ADDR
#define TARGET_IBUS_SLAVE_VOLTAGE_ADDR 1
#endif
#ifndef TARGET_IBUS_SLAVE_AIRSPEED_ADDR
#define TARGET_IBUS_SLAVE_AIRSPEED_ADDR 2
#endif

#define IBUS_SLAVE_SERVO_HEADER   0x40
#define IBUS_SLAVE_DIRECT_CHANNELS 14
#define IBUS_SLAVE_TYPE_VOLTAGE   0x03
#define IBUS_SLAVE_TYPE_AIRSPEED  IBUS_TYPE_SPE
#define IBUS_SLAVE_VOLTAGE_INVALID 0x8000
#define IBUS_SLAVE_AIRSPEED_INVALID 0

volatile uint32_t ibusSlaveByteCount;
volatile uint32_t ibusSlaveServoCount;
volatile uint32_t ibusSlaveRequestCount;
volatile uint8_t ibusSlaveLastLen;

static ibusSlaveState_t s_defaultState;
static ibusSlaveState_t *s_default = &s_defaultState;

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

static void sendFrame(ibusSlaveState_t *state, const uint8_t *frame,
                      uint8_t len)
{
    serialWrite(state->identifier, frame, (int)len);
    memcpy(state->echoBuf, frame, len);
    state->echoLen = len;
    state->echoIndex = 0;
}

static void storeServoFrame(ibusSlaveState_t *state, const uint8_t *buf)
{
    for (uint8_t i = 0; i < IBUS_SLAVE_DIRECT_CHANNELS; i++) {
        state->channels.raw[i] = (uint16_t)(buf[2 + 2 * i] |
                                            ((buf[3 + 2 * i] & 0x0F) << 8));
    }
    for (uint8_t i = IBUS_SLAVE_DIRECT_CHANNELS;
         i < IBUS_SLAVE_CHANNEL_COUNT; i++) {
        uint8_t offset = (uint8_t)(3 + 6 * (i - IBUS_SLAVE_DIRECT_CHANNELS));
        state->channels.raw[i] = (uint16_t)(((buf[offset] & 0xF0) >> 4) |
                                            (buf[offset + 2] & 0xF0) |
                                            ((buf[offset + 4] & 0xF0) << 4));
    }
    state->channels.count = IBUS_SLAVE_CHANNEL_COUNT;
    state->channels.valid = true;
    state->channels.lastUpdateMs = platformMillis();
    state->servoCount++;
    ibusSlaveServoCount++;
}

static void sendTypeResponse(ibusSlaveState_t *state, uint8_t addr,
                             uint8_t type)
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
    sendFrame(state, frame, (uint8_t)sizeof(frame));
}

static void sendMeasurementResponse(ibusSlaveState_t *state, uint8_t addr,
                                    uint16_t value)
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
    sendFrame(state, frame, (uint8_t)sizeof(frame));
}

static void handleRequest(ibusSlaveState_t *state, const uint8_t *req)
{
    uint8_t command = req[1] & 0xF0;
    uint8_t addr = req[1] & 0x0F;
    state->requestCount++;
    ibusSlaveRequestCount++;
    bool voltage = (addr == TARGET_IBUS_SLAVE_VOLTAGE_ADDR);
    bool airspeed = (addr == TARGET_IBUS_SLAVE_AIRSPEED_ADDR);

    if (!voltage && !airspeed) {
        return;
    }

    if (command == IBUS_DISCOVER_SENSOR) {
        sendFrame(state, req, IBUS_SLAVE_REQUEST_LEN);
        return;
    }

    if (command == IBUS_SENSOR_TYPE) {
        sendTypeResponse(state, addr, voltage ? IBUS_SLAVE_TYPE_VOLTAGE
                                              : IBUS_SLAVE_TYPE_AIRSPEED);
        return;
    }

    if (command == IBUS_MEASUREMENT) {
        uint16_t value;
        if (voltage) {
            value = state->voltageValid ? state->voltage01V
                                        : IBUS_SLAVE_VOLTAGE_INVALID;
        } else {
            value = state->airspeedValid ? state->airspeedKmh
                                         : IBUS_SLAVE_AIRSPEED_INVALID;
        }
        sendMeasurementResponse(state, addr, value);
    }
}

static void consumeFrame(ibusSlaveState_t *state, uint8_t len)
{
    memmove(state->rxBuf, state->rxBuf + len,
            (size_t)(state->rxLen - len));
    state->rxLen = (uint8_t)(state->rxLen - len);
}

static void parserByte(ibusSlaveState_t *state, uint8_t byte)
{
    if (state->rxLen >= IBUS_SLAVE_RX_BUF_LEN) {
        memmove(state->rxBuf, state->rxBuf + 1,
                (size_t)(IBUS_SLAVE_RX_BUF_LEN - 1));
        state->rxLen--;
    }
    state->rxBuf[state->rxLen++] = byte;

    for (;;) {
        if (state->rxLen == 0) {
            return;
        }

        uint8_t frameLen = state->rxBuf[0];

        state->lastLen = frameLen;
        ibusSlaveLastLen = frameLen;

        if (frameLen == IBUS_SLAVE_SERVO_LEN) {
            if (state->rxLen >= 2 &&
                state->rxBuf[1] != IBUS_SLAVE_SERVO_HEADER) {
                consumeFrame(state, 1);
                continue;
            }
            if (state->rxLen < IBUS_SLAVE_SERVO_LEN) {
                return;
            }
            if (!frameValid(state->rxBuf, IBUS_SLAVE_SERVO_LEN)) {
                consumeFrame(state, 1);
                continue;
            }
            storeServoFrame(state, state->rxBuf);
            consumeFrame(state, IBUS_SLAVE_SERVO_LEN);
            continue;
        }

        if (frameLen == IBUS_SLAVE_REQUEST_LEN) {
            if (state->rxLen < IBUS_SLAVE_REQUEST_LEN) {
                return;
            }
            if (!frameValid(state->rxBuf, IBUS_SLAVE_REQUEST_LEN)) {
                consumeFrame(state, 1);
                continue;
            }
            handleRequest(state, state->rxBuf);
            consumeFrame(state, IBUS_SLAVE_REQUEST_LEN);
            continue;
        }

        consumeFrame(state, 1);
    }
}

static void rxByte(ibusSlaveState_t *state, uint8_t byte)
{
    if (state->echoIndex < state->echoLen) {
        if (byte == state->echoBuf[state->echoIndex]) {
            state->echoIndex++;
            return;
        }

        /* A full-duplex bus does not loop the response back.  The already
         * matched prefix is real traffic and must reach the parser, so copy it
         * out before parsing, because a response may overwrite the echo. */
        uint8_t prefix[IBUS_SLAVE_ECHO_MAX];
        uint8_t matched = state->echoIndex;
        memcpy(prefix, state->echoBuf, matched);
        state->echoLen = 0;
        state->echoIndex = 0;
        for (uint8_t i = 0; i < matched; i++) {
            parserByte(state, prefix[i]);
        }
        parserByte(state, byte);
        return;
    }

    parserByte(state, byte);
}

bool ibusSlaveInitState(ibusSlaveState_t *state, uint8_t identifier)
{
    if (state == NULL) {
        return false;
    }
    memset(state, 0, sizeof(*state));
    state->identifier = identifier;
    state->voltage01V = IBUS_SLAVE_VOLTAGE_INVALID;
    state->voltageValid = false;
    state->airspeedKmh = IBUS_SLAVE_AIRSPEED_INVALID;
    state->airspeedValid = false;
    return true;
}

void ibusSlaveProcessState(ibusSlaveState_t *state)
{
    uint8_t buf[IBUS_SLAVE_SERVO_LEN];
    int len;

    if (state == NULL) {
        return;
    }

    while ((len = serialRead(state->identifier, buf, (int)sizeof(buf), 0)) >
           0) {
        state->byteCount += (uint32_t)len;
        ibusSlaveByteCount += (uint32_t)len;
        for (int i = 0; i < len; i++) {
            rxByte(state, buf[i]);
        }
    }
}

const ibusSlaveChannels_t *ibusSlaveGetChannelsState(
    const ibusSlaveState_t *state)
{
    return state != NULL ? &state->channels : NULL;
}

void ibusSlaveSetMeasurementsState(ibusSlaveState_t *state,
                                   uint16_t voltage01V, bool voltageValid,
                                   uint16_t airspeedKmh, bool airspeedValid)
{
    if (state == NULL) {
        return;
    }
    state->voltage01V = voltage01V;
    state->voltageValid = voltageValid;
    state->airspeedKmh = airspeedKmh;
    state->airspeedValid = airspeedValid;
}

ibusSlaveState_t *ibusSlaveDefaultState(void)
{
    return s_default;
}

void ibusSlaveBindDefault(ibusSlaveState_t *state)
{
    s_default = state != NULL ? state : &s_defaultState;
}

/* WS5 compatibility shims: the bridge and legacy host tests only. */
bool ibusSlaveInit(void)
{
    ibusSlaveByteCount = 0;
    ibusSlaveServoCount = 0;
    ibusSlaveRequestCount = 0;
    ibusSlaveLastLen = 0;
    return ibusSlaveInitState(ibusSlaveDefaultState(),
                              (uint8_t)TARGET_IBUS_SLAVE_PORT);
}

void ibusSlaveProcess(void)
{
    ibusSlaveProcessState(ibusSlaveDefaultState());
}

const ibusSlaveChannels_t *ibusSlaveGetChannels(void)
{
    return ibusSlaveGetChannelsState(ibusSlaveDefaultState());
}

void ibusSlaveSetMeasurements(uint16_t voltage01V, bool voltageValid,
                              uint16_t airspeedKmh, bool airspeedValid)
{
    ibusSlaveSetMeasurementsState(ibusSlaveDefaultState(), voltage01V,
                                  voltageValid, airspeedKmh, airspeedValid);
}
