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

/*
 * iNav 8.0.0 telemetry/ibus_shared.h:115-163 sensor type, type1 and value
 * enums.  The names are kept identical so the address table can be compared
 * line by line with the reference.
 */
typedef enum {
    IBUS_MEAS_TYPE_INTERNAL_VOLTAGE = 0x00,
    IBUS_MEAS_TYPE_TEMPERATURE      = 0x01,
    IBUS_MEAS_TYPE_RPM              = 0x02,
    IBUS_MEAS_TYPE_EXTERNAL_VOLTAGE = 0x03,
    IBUS_MEAS_TYPE_HEADING          = 0x04,
    IBUS_MEAS_TYPE_CURRENT          = 0x05,
    IBUS_MEAS_TYPE_CLIMB            = 0x06,
    IBUS_MEAS_TYPE_ACC_Z            = 0x07,
    IBUS_MEAS_TYPE_ACC_Y            = 0x08,
    IBUS_MEAS_TYPE_ACC_X            = 0x09,
    IBUS_MEAS_TYPE_VSPEED           = 0x0a,
    IBUS_MEAS_TYPE_SPEED            = 0x0b,
    IBUS_MEAS_TYPE_DIST             = 0x0c,
    IBUS_MEAS_TYPE_ARMED            = 0x0d,
    IBUS_MEAS_TYPE_MODE             = 0x0e,
    IBUS_MEAS_TYPE_PRES             = 0x41,
    IBUS_MEAS_TYPE_SPE              = 0x7e,
    IBUS_MEAS_TYPE_COG              = 0x80,
    IBUS_MEAS_TYPE_GPS_STATUS       = 0x81,
    IBUS_MEAS_TYPE_GPS_LON          = 0x82,
    IBUS_MEAS_TYPE_GPS_LAT          = 0x83,
    IBUS_MEAS_TYPE_ALT              = 0x84,
    IBUS_MEAS_TYPE_S85              = 0x85,
    IBUS_MEAS_TYPE_S86              = 0x86,
    IBUS_MEAS_TYPE_S87              = 0x87,
    IBUS_MEAS_TYPE_S88              = 0x88,
    IBUS_MEAS_TYPE_S89              = 0x89,
    IBUS_MEAS_TYPE_S8A              = 0x8a,
    IBUS_MEAS_TYPE_GALT             = 0xf9,
    IBUS_MEAS_TYPE_GPS              = 0xfd
} ibusSensorType_e;

typedef enum {
    IBUS_MEAS_TYPE1_INTV           = 0x00,
    IBUS_MEAS_TYPE1_TEM            = 0x01,
    IBUS_MEAS_TYPE1_MOT            = 0x02,
    IBUS_MEAS_TYPE1_EXTV           = 0x03,
    IBUS_MEAS_TYPE1_CELL           = 0x04,
    IBUS_MEAS_TYPE1_BAT_CURR       = 0x05,
    IBUS_MEAS_TYPE1_FUEL           = 0x06,
    IBUS_MEAS_TYPE1_RPM            = 0x07,
    IBUS_MEAS_TYPE1_CMP_HEAD       = 0x08,
    IBUS_MEAS_TYPE1_CLIMB_RATE     = 0x09,
    IBUS_MEAS_TYPE1_COG            = 0x0a,
    IBUS_MEAS_TYPE1_GPS_STATUS     = 0x0b,
    IBUS_MEAS_TYPE1_ACC_X          = 0x0c,
    IBUS_MEAS_TYPE1_ACC_Y          = 0x0d,
    IBUS_MEAS_TYPE1_ACC_Z          = 0x0e,
    IBUS_MEAS_TYPE1_ROLL           = 0x0f,
    IBUS_MEAS_TYPE1_PITCH          = 0x10,
    IBUS_MEAS_TYPE1_YAW            = 0x11,
    IBUS_MEAS_TYPE1_VERTICAL_SPEED = 0x12,
    IBUS_MEAS_TYPE1_GROUND_SPEED   = 0x13,
    IBUS_MEAS_TYPE1_GPS_DIST       = 0x14,
    IBUS_MEAS_TYPE1_ARMED          = 0x15,
    IBUS_MEAS_TYPE1_FLIGHT_MODE    = 0x16,
    IBUS_MEAS_TYPE1_PRES           = 0x41,
    IBUS_MEAS_TYPE1_SPE            = 0x7e,
    IBUS_MEAS_TYPE1_GPS_LAT        = 0x80,
    IBUS_MEAS_TYPE1_GPS_LON        = 0x81,
    IBUS_MEAS_TYPE1_GPS_ALT        = 0x82,
    IBUS_MEAS_TYPE1_ALT            = 0x83,
    IBUS_MEAS_TYPE1_S84            = 0x84,
    IBUS_MEAS_TYPE1_S85            = 0x85,
    IBUS_MEAS_TYPE1_S86            = 0x86,
    IBUS_MEAS_TYPE1_S87            = 0x87,
    IBUS_MEAS_TYPE1_S88            = 0x88,
    IBUS_MEAS_TYPE1_S89            = 0x89,
    IBUS_MEAS_TYPE1_S8a            = 0x8a
} ibusSensorType1_e;

typedef enum {
    IBUS_MEAS_VALUE_NONE             = 0x00,
    IBUS_MEAS_VALUE_TEMPERATURE      = 0x01,
    IBUS_MEAS_VALUE_MOT              = 0x02,
    IBUS_MEAS_VALUE_EXTERNAL_VOLTAGE = 0x03,
    IBUS_MEAS_VALUE_CELL             = 0x04,
    IBUS_MEAS_VALUE_CURRENT          = 0x05,
    IBUS_MEAS_VALUE_FUEL             = 0x06,
    IBUS_MEAS_VALUE_RPM              = 0x07,
    IBUS_MEAS_VALUE_HEADING          = 0x08,
    IBUS_MEAS_VALUE_CLIMB            = 0x09,
    IBUS_MEAS_VALUE_COG              = 0x0a,
    IBUS_MEAS_VALUE_GPS_STATUS       = 0x0b,
    IBUS_MEAS_VALUE_ACC_X            = 0x0c,
    IBUS_MEAS_VALUE_ACC_Y            = 0x0d,
    IBUS_MEAS_VALUE_ACC_Z            = 0x0e,
    IBUS_MEAS_VALUE_ROLL             = 0x0f,
    IBUS_MEAS_VALUE_PITCH            = 0x10,
    IBUS_MEAS_VALUE_YAW              = 0x11,
    IBUS_MEAS_VALUE_VSPEED           = 0x12,
    IBUS_MEAS_VALUE_SPEED            = 0x13,
    IBUS_MEAS_VALUE_DIST             = 0x14,
    IBUS_MEAS_VALUE_ARMED            = 0x15,
    IBUS_MEAS_VALUE_MODE             = 0x16,
    IBUS_MEAS_VALUE_PRES             = 0x41,
    IBUS_MEAS_VALUE_SPE              = 0x7e,
    IBUS_MEAS_VALUE_GPS_LAT          = 0x80,
    IBUS_MEAS_VALUE_GPS_LON          = 0x81,
    IBUS_MEAS_VALUE_GALT4            = 0x82,
    IBUS_MEAS_VALUE_ALT4             = 0x83,
    IBUS_MEAS_VALUE_GALT             = 0x84,
    IBUS_MEAS_VALUE_ALT              = 0x85,
    IBUS_MEAS_VALUE_STATUS           = 0x87,
    IBUS_MEAS_VALUE_GPS_LAT1         = 0x88,
    IBUS_MEAS_VALUE_GPS_LON1         = 0x89,
    IBUS_MEAS_VALUE_GPS_LAT2         = 0x90,
    IBUS_MEAS_VALUE_GPS_LON2         = 0x91,
    IBUS_MEAS_VALUE_GPS              = 0xfd
} ibusSensorValue_e;

/* Legacy slave aliases, kept for the existing call sites and tests. */
#define IBUS_SLAVE_TYPE_INTERNAL_VOLTAGE IBUS_MEAS_TYPE_INTERNAL_VOLTAGE
#define IBUS_SLAVE_TYPE_TEMPERATURE      IBUS_MEAS_TYPE_TEMPERATURE
#define IBUS_SLAVE_TYPE_RPM              IBUS_MEAS_TYPE_RPM
#define IBUS_SLAVE_TYPE_EXTERNAL_VOLTAGE IBUS_MEAS_TYPE_EXTERNAL_VOLTAGE

/*
 * Diagnostic counters.  They mirror the default context for the CLI status
 * page; WS5 removes the globals together with the contextless wrappers.
 */
extern volatile uint32_t ibusSlaveByteCount;
extern volatile uint32_t ibusSlaveServoCount;
extern volatile uint32_t ibusSlaveRequestCount;
extern volatile uint8_t ibusSlaveLastLen;

uint32_t ibusSlaveRequestCountGet(void);

typedef struct {
    uint16_t raw[IBUS_SLAVE_CHANNEL_COUNT];
    uint8_t count;
    bool valid;
    uint32_t lastUpdateMs;
} ibusSlaveChannels_t;

struct ibusSlaveState_s;
typedef void (*ibusSlaveMeasurementRefreshFn)(struct ibusSlaveState_s *state);

typedef struct ibusSlaveState_s {
    uint8_t identifier;
    bool telemetryEnabled;

    ibusSlaveChannels_t channels;

    /* Per-address telemetry table; defaults match iNav ibus_shared.c:74-91. */
    uint32_t measurements[IBUS_SLAVE_ADDRESS_COUNT];
    uint8_t types[IBUS_SLAVE_ADDRESS_COUNT];
    uint8_t sizes[IBUS_SLAVE_ADDRESS_COUNT];

    uint8_t rxBuf[IBUS_SLAVE_RX_BUF_LEN];
    uint8_t rxLen;
    /* Microsecond timestamp of the last received byte; frames separated by
     * more than IBUS_FRAME_GAP are restarted (rx/ibus.c:56,79). */
    uint32_t lastByteUs;

    /*
     * Optional owner callback invoked when a measurement request is about to
     * be answered, before the response frame is built.  Lets the owner refresh
     * measurements[]/types/sizes so the response carries the fresh value.
     * NULL in RX-only or host contexts.
     */
    ibusSlaveMeasurementRefreshFn onMeasurementRefresh;

    uint32_t byteCount;
    uint32_t servoCount;
    uint32_t requestCount;
    uint8_t lastLen;
} ibusSlaveState_t;

/* Per-instance API: the context owns the parser, channels and diagnostics. */
bool ibusSlaveInitState(ibusSlaveState_t *state, uint8_t identifier);
void ibusSlaveProcessState(ibusSlaveState_t *state);
void ibusSlaveSetTelemetryEnabled(ibusSlaveState_t *state, bool enabled);
void ibusSlaveSetMeasurementRefreshState(
    ibusSlaveState_t *state, ibusSlaveMeasurementRefreshFn refreshFn);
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
