/*
 * FlySky iBUS receiver-side slave.
 *
 * The receiver drives the bus and the device answers.  Two frame types share
 * the slave RX line:
 *   - 32-byte IA6B servo frame: 0x20 0x40, 14 uint16 LE channels, checksum LE.
 *     The upper nibbles of the first six channel high bytes carry channels
 *     15/16 (iNav 7.1.0-RC1 src/main/rx/ibus.c:171-178).  Channels 17/18 are not
 *     parsed because the shared rcChannels_t has only 16 slots.
 *   - 4-byte telemetry request: 0x04, cmd|addr, checksum LE.  Discovery is
 *     echoed, sensor type returns the type and size, measurement returns the
 *     stored value.  Addresses 0..15 are served from the iNav 8.0 default
 *     table (src/main/telemetry/ibus_shared.c:74-91); every row can carry a
 *     2- or 4-byte measurement.
 * Responses are written through serialWrite(), which only enqueues them.
 * Telemetry is best-effort on the shared bus: the SERVO/RX traffic has
 * priority, so a response may be preempted or lost, and the receiver simply
 * polls again.  The firmware never retries and never predicts an echo:
 * hardware half-duplex UARTs do not necessarily loop their own TX back into
 * RX, so no received byte may be dropped merely because the slave transmitted
 * a response.  Every received byte goes through the parser.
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

#define IBUS_SLAVE_SERVO_HEADER    0x40
#define IBUS_SLAVE_DIRECT_CHANNELS 14
/* iNav src/main/rx/ibus.c:56,79: a gap greater than 500 us restarts the
 * in-progress frame position.  iNav uses the strict '>', not '>='. */
#define IBUS_SLAVE_FRAME_GAP_US    500u
/* Safety bound for re-enabling RX if a TX-done poll never succeeds. */
#define IBUS_SLAVE_TX_TIMEOUT_MS   20u

/*
 * iNav 8.0 src/main/telemetry/ibus_shared.c:74-91 default type rows.  Address
 * 0 is the receiver's internal voltage, address 1 external voltage, address 2
 * temperature, address 15 GPS speed; the rest keep iNav's exact assignment.
 */
static const uint8_t kDefaultTypes[IBUS_SLAVE_ADDRESS_COUNT] = {
    IBUS_SLAVE_TYPE_INTERNAL_VOLTAGE, /* 0 */
    IBUS_SLAVE_TYPE_EXTERNAL_VOLTAGE, /* 1 */
    IBUS_SLAVE_TYPE_TEMPERATURE,      /* 2 */
    IBUS_SLAVE_TYPE_RPM,              /* 3 */
    IBUS_SLAVE_TYPE_RPM,              /* 4 */
    IBUS_SLAVE_TYPE_EXTERNAL_VOLTAGE, /* 5 */
    IBUS_SLAVE_TYPE_EXTERNAL_VOLTAGE, /* 6 */
    IBUS_SLAVE_TYPE_RPM,              /* 7 */
    IBUS_SLAVE_TYPE_RPM,              /* 8 */
    IBUS_SLAVE_TYPE_RPM,              /* 9 */
    IBUS_SLAVE_TYPE_RPM,              /* 10 */
    IBUS_SLAVE_TYPE_RPM,              /* 11 */
    IBUS_SLAVE_TYPE_RPM,              /* 12 */
    IBUS_SLAVE_TYPE_EXTERNAL_VOLTAGE, /* 13 */
    IBUS_SLAVE_TYPE_EXTERNAL_VOLTAGE, /* 14 */
    IBUS_SLAVE_TYPE_RPM,              /* 15 */
};

volatile uint32_t ibusSlaveByteCount;
volatile uint32_t ibusSlaveServoCount;
volatile uint32_t ibusSlaveRequestCount;
volatile uint8_t ibusSlaveLastLen;

uint32_t ibusSlaveRequestCountGet(void)
{
    return ibusSlaveRequestCount;
}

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
    int written;

    serialRxPause(state->identifier);
    written = serialWrite(state->identifier, frame, (int)len);
    if (written > 0) {
        state->rxPaused = true;
        state->txPauseMs = platformMillis();
    } else {
        serialRxResume(state->identifier);
        state->rxPaused = false;
    }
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

static void sendTypeResponse(ibusSlaveState_t *state, uint8_t addr)
{
    uint8_t frame[IBUS_SLAVE_RESPONSE_LEN] = {
        IBUS_SLAVE_RESPONSE_LEN,
        (uint8_t)(IBUS_SENSOR_TYPE | addr),
        state->types[addr],
        state->sizes[addr],
        0,
        0,
    };
    uint16_t chk = ibusChecksum(frame, 4);
    frame[4] = (uint8_t)(chk & 0xFF);
    frame[5] = (uint8_t)(chk >> 8);
    sendFrame(state, frame, (uint8_t)sizeof(frame));
}

static void sendMeasurementResponse(ibusSlaveState_t *state, uint8_t addr)
{
    uint32_t value = state->measurements[addr];

    if (state->sizes[addr] == 4) {
        uint8_t frame[IBUS_SLAVE_RESPONSE4_LEN] = {
            IBUS_SLAVE_RESPONSE4_LEN,
            (uint8_t)(IBUS_MEASUREMENT | addr),
            (uint8_t)(value & 0xFF),
            (uint8_t)((value >> 8) & 0xFF),
            (uint8_t)((value >> 16) & 0xFF),
            (uint8_t)((value >> 24) & 0xFF),
            0,
            0,
        };
        uint16_t chk = ibusChecksum(frame, 6);
        frame[6] = (uint8_t)(chk & 0xFF);
        frame[7] = (uint8_t)(chk >> 8);
        sendFrame(state, frame, (uint8_t)sizeof(frame));
        return;
    }

    uint8_t frame[IBUS_SLAVE_RESPONSE_LEN] = {
        IBUS_SLAVE_RESPONSE_LEN,
        (uint8_t)(IBUS_MEASUREMENT | addr),
        (uint8_t)(value & 0xFF),
        (uint8_t)((value >> 8) & 0xFF),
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

    if (!state->telemetryEnabled) {
        return;
    }
    state->requestCount++;
    ibusSlaveRequestCount++;

    if (addr >= IBUS_SLAVE_ADDRESS_COUNT) {
        return;
    }

    if (command == IBUS_DISCOVER_SENSOR) {
        sendFrame(state, req, IBUS_SLAVE_REQUEST_LEN);
        return;
    }

    if (command == IBUS_SENSOR_TYPE) {
        sendTypeResponse(state, addr);
        return;
    }

    if (command == IBUS_MEASUREMENT) {
        sendMeasurementResponse(state, addr);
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

bool ibusSlaveInitState(ibusSlaveState_t *state, uint8_t identifier)
{
    if (state == NULL) {
        return false;
    }
    memset(state, 0, sizeof(*state));
    state->identifier = identifier;
    state->telemetryEnabled = true;
    for (uint8_t addr = 0; addr < IBUS_SLAVE_ADDRESS_COUNT; addr++) {
        state->types[addr] = kDefaultTypes[addr];
        state->sizes[addr] = 2;
    }
    return true;
}

void ibusSlaveSetTelemetryEnabled(ibusSlaveState_t *state, bool enabled)
{
    if (state != NULL) {
        state->telemetryEnabled = enabled;
    }
}

void ibusSlaveProcessState(ibusSlaveState_t *state)
{
    uint8_t buf[IBUS_SLAVE_RX_BUF_LEN];
    int len;
    bool readAny = false;

    if (state == NULL) {
        return;
    }

    if (state->rxPaused) {
        /*
         * TX is in flight and RX FIFO interrupts are masked.  Wait without
         * blocking; once TX is idle (or the safety window expires), clear the
         * echo accumulated in the driver ring and hardware RX FIFO, then
         * re-enable RX interrupts.
         */
        if (serialWaitTxDone(state->identifier, 0) ||
            (uint32_t)(platformMillis() - state->txPauseMs) >=
                IBUS_SLAVE_TX_TIMEOUT_MS) {
            serialRxResume(state->identifier);
            state->rxPaused = false;
            state->rxLen = 0;
            state->idleReads = 0;
            state->gapPending = false;
        }
        return;
    }

    while ((len = serialRead(state->identifier, buf, (int)sizeof(buf), 0)) > 0) {
        if (state->gapPending) {
            state->rxLen = 0;
            state->gapPending = false;
        }
        readAny = true;
        state->idleReads = 0;
        for (int i = 0; i < len; i++) {
            state->byteCount++;
            ibusSlaveByteCount++;
            parserByte(state, buf[i]);
        }
    }

    /*
     * The polled service cannot observe the 500 us wire gap directly.  Two
     * consecutive 1 kHz reads with no data mean at least one idle tick since
     * the last byte (the iNav IBUS_FRAME_GAP threshold); clear the partial
     * frame on the next read instead of comparing processing timestamps, which
     * would discard frames that span two service ticks.
     */
    if (!readAny && state->rxLen > 0u) {
        if (state->idleReads < UINT8_MAX) {
            state->idleReads++;
        }
        if (state->idleReads >= 2u) {
            state->gapPending = true;
        }
    }
}

const ibusSlaveChannels_t *ibusSlaveGetChannelsState(
    const ibusSlaveState_t *state)
{
    return state != NULL ? &state->channels : NULL;
}

void ibusSlaveSetMeasurementState(ibusSlaveState_t *state, uint8_t address,
                                  uint32_t value)
{
    if (state == NULL || address >= IBUS_SLAVE_ADDRESS_COUNT) {
        return;
    }
    state->measurements[address] = value;
}

void ibusSlaveSetAddressTypeState(ibusSlaveState_t *state, uint8_t address,
                                  uint8_t type, uint8_t size)
{
    if (state == NULL || address >= IBUS_SLAVE_ADDRESS_COUNT) {
        return;
    }
    if (size != 2 && size != 4) {
        return;
    }
    state->types[address] = type;
    state->sizes[address] = size;
}

void ibusSlaveSetMeasurementsState(ibusSlaveState_t *state,
                                   uint16_t voltage01V, bool voltageValid,
                                   uint16_t airspeedKmh, bool airspeedValid)
{
    (void)airspeedKmh;
    (void)airspeedValid;
    ibusSlaveSetMeasurementState(state, 1,
                                 voltageValid ? (uint32_t)voltage01V : 0u);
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

void ibusSlaveSetMeasurement(uint8_t address, uint32_t value)
{
    ibusSlaveSetMeasurementState(ibusSlaveDefaultState(), address, value);
}

void ibusSlaveSetAddressType(uint8_t address, uint8_t type, uint8_t size)
{
    ibusSlaveSetAddressTypeState(ibusSlaveDefaultState(), address, type, size);
}

void ibusSlaveSetMeasurements(uint16_t voltage01V, bool voltageValid,
                              uint16_t airspeedKmh, bool airspeedValid)
{
    ibusSlaveSetMeasurementsState(ibusSlaveDefaultState(), voltage01V,
                                  voltageValid, airspeedKmh, airspeedValid);
}
