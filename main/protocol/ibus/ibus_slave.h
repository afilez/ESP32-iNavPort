/*
 * FlySky iBUS receiver-side slave.
 *
 * Exposes the raw IA6B servo channels received from the receiver and the
 * telemetry values that the receiver polls.  Each receiver instance owns one
 * ibusSlaveState_t; the parser and channel data live in that context, never in
 * file-scope state (iNav feature/rx-runtime-data-unified ibus.c:60-68,205).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define IBUS_SLAVE_CHANNEL_COUNT 16
#define IBUS_SLAVE_SERVO_LEN     32
#define IBUS_SLAVE_REQUEST_LEN   4
#define IBUS_SLAVE_RESPONSE_LEN  6
#define IBUS_SLAVE_ECHO_MAX      IBUS_SLAVE_RESPONSE_LEN
#define IBUS_SLAVE_RX_BUF_LEN    (IBUS_SLAVE_SERVO_LEN * 2)

/*
 * Diagnostic counters.  They mirror the default context for the CLI status
 * page; WS5 removes the globals together with the contextless wrappers.
 */
extern volatile uint32_t ibusSlaveByteCount;
extern volatile uint32_t ibusSlaveServoCount;
extern volatile uint32_t ibusSlaveRequestCount;
extern volatile uint8_t ibusSlaveLastLen;

typedef struct {
    uint16_t raw[IBUS_SLAVE_CHANNEL_COUNT];
    uint8_t count;
    bool valid;
    uint32_t lastUpdateMs;
} ibusSlaveChannels_t;

typedef struct ibusSlaveState_s {
    uint8_t identifier;

    ibusSlaveChannels_t channels;
    uint16_t voltage01V;
    bool voltageValid;
    uint16_t airspeedKmh;
    bool airspeedValid;

    uint8_t rxBuf[IBUS_SLAVE_RX_BUF_LEN];
    uint8_t rxLen;

    uint8_t echoBuf[IBUS_SLAVE_ECHO_MAX];
    uint8_t echoLen;
    uint8_t echoIndex;

    uint32_t byteCount;
    uint32_t servoCount;
    uint32_t requestCount;
    uint8_t lastLen;
} ibusSlaveState_t;

/* Per-instance API: the context owns the parser, channels and diagnostics. */
bool ibusSlaveInitState(ibusSlaveState_t *state, uint8_t identifier);
void ibusSlaveProcessState(ibusSlaveState_t *state);
const ibusSlaveChannels_t *ibusSlaveGetChannelsState(
    const ibusSlaveState_t *state);
void ibusSlaveSetMeasurementsState(ibusSlaveState_t *state,
                                   uint16_t voltage01V, bool voltageValid,
                                   uint16_t airspeedKmh, bool airspeedValid);

/*
 * WS5 compatibility only.  main/main.c and the legacy host tests still call
 * the contextless API; it operates on one static default context, which the
 * first RX instance may bind to so the bridge parser and the receiver parser
 * stay the same machine.  Remove with the WS5 bridge migration.
 */
ibusSlaveState_t *ibusSlaveDefaultState(void);
void ibusSlaveBindDefault(ibusSlaveState_t *state);
bool ibusSlaveInit(void);
void ibusSlaveProcess(void);
const ibusSlaveChannels_t *ibusSlaveGetChannels(void);
void ibusSlaveSetMeasurements(uint16_t voltage01V, bool voltageValid,
                              uint16_t airspeedKmh, bool airspeedValid);
