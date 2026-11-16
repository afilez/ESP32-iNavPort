/*
 * FlySky iBUS receiver-side slave.
 *
 * Exposes the raw IA6B servo channels received from the receiver and the
 * telemetry values that the receiver polls.  Each receiver instance owns one
 * ibusSlaveState_t; the parser and channel data live in that context, never in
 * file-scope state (iNav feature/rx-runtime-data-unified ibus.c:60-68,205).
 *
 * The telemetry side mirrors iNav 8.0 src/main/telemetry/ibus_shared.c:74-91:
 * a 16-entry address table (address 0..15), each row carrying a sensor type
 * and a value width.  Address 0 is the receiver's internal voltage and is not
 * usable, but it is still answered like iNav does.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define IBUS_SLAVE_CHANNEL_COUNT 16
#define IBUS_SLAVE_SERVO_LEN     32
#define IBUS_SLAVE_REQUEST_LEN   4
#define IBUS_SLAVE_RESPONSE_LEN  6
#define IBUS_SLAVE_RESPONSE4_LEN 8
#define IBUS_SLAVE_RX_BUF_LEN    (IBUS_SLAVE_SERVO_LEN * 2)

/* iNav 8.0 ibus_shared.c:74-91: addresses 0..15. */
#define IBUS_SLAVE_ADDRESS_COUNT 16

/* iNav 8.0 ibus_shared.h ibusSensorType_e. */
#define IBUS_SLAVE_TYPE_INTERNAL_VOLTAGE 0x00
#define IBUS_SLAVE_TYPE_TEMPERATURE      0x01
#define IBUS_SLAVE_TYPE_RPM              0x02
#define IBUS_SLAVE_TYPE_EXTERNAL_VOLTAGE 0x03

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

    /* Per-address telemetry table; defaults match iNav ibus_shared.c:74-91. */
    uint32_t measurements[IBUS_SLAVE_ADDRESS_COUNT];
    uint8_t types[IBUS_SLAVE_ADDRESS_COUNT];
    uint8_t sizes[IBUS_SLAVE_ADDRESS_COUNT];

    uint8_t rxBuf[IBUS_SLAVE_RX_BUF_LEN];
    uint8_t rxLen;

    /*
     * Locally looped-back response bytes still waiting to be dropped.
     * iNav's count model: outboundBytesToIgnoreOnRxCount (telemetry) and
     * rxBytesToIgnore (rx) are set to the reply length
     * (src/main/telemetry/ibus.c:283, src/main/rx/ibus.c:191).  The external
     * half-duplex circuit owns direction and bus turnaround.
     */
    uint16_t ignoreRxBytes;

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

/*
 * Per-address measurement value.  The value width is taken from the address
 * table size; values outside address 0..15 are ignored.
 */
void ibusSlaveSetMeasurementState(ibusSlaveState_t *state, uint8_t address,
                                  uint32_t value);

/*
 * Per-address type/size override for configuration and tests.  Only the
 * response widths this slave can encode (2 and 4 bytes) are accepted; other
 * sizes leave the table untouched.
 */
void ibusSlaveSetAddressTypeState(ibusSlaveState_t *state, uint8_t address,
                                  uint8_t type, uint8_t size);

/*
 * Compatibility setter.  Voltage maps to address 1 (iNav EXTV row).  Airspeed
 * has no row in the iNav default table; address 15 is GNSS ground speed, so
 * the airspeed arguments are ignored rather than mislabelled.
 */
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
void ibusSlaveSetMeasurement(uint8_t address, uint32_t value);
void ibusSlaveSetAddressType(uint8_t address, uint8_t type, uint8_t size);
void ibusSlaveSetMeasurements(uint16_t voltage01V, bool voltageValid,
                              uint16_t airspeedKmh, bool airspeedValid);
