/*
 * Runtime serial-port configuration (iNav-shaped serialConfig owner).
 *
 * The serialConfig_t row order follows iNav with USE_VCP:
 *   row 0 = USB VCP (identifier 20, fixed/non-physical, default MSP)
 *   row 1 = virtual port 0 (identifier 0) -> runtime port 0 (target UART0)
 *   row 2 = virtual port 1 (identifier 1) -> runtime port 1 (target UART1)
 *   row 3 = virtual port 2 (identifier 2) -> runtime port 2 (target third UART:
 *           LP UART on C6, third HP UART on S3)
 *
 * The three runtime ports are addressed by virtual identifiers 0, 1, 2, the
 * same numbers the Configurator and MSP use.  Use serialRowToPort() /
 * serialPortToRow() instead of assuming a row number is a runtime port.
 *
 * The persisted form is the iNav 7.1.0-RC1 serialConfig_t
 * (tools/reference/inav-7.1.0-rc1/src/main/io/serial.h:123-135): one function bitmask plus four
 * baud-rate indices (msp, gps, telemetry, peripheral) per port.  Validation
 * and commit are atomic: a caller mutates a copy and the whole table is
 * re-validated before it replaces the live configuration.
 *
 * The legacy C1 parameters serial_port_N_function / serial_port_N_baud stay
 * in the parameter table as read-only mirrors so `get`, `dump` and the
 * Configurator settings list report the live values.  _0, _1 and _2 mirror
 * runtime ports 0, 1 and 2; serial_port_3_* remains a deprecated alias of the
 * third port.  They are rejected on every write path.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Runtime virtual UART ports (0..2); the third UART is target-defined. */
#define PORT_CONFIG_PORT_COUNT          3
#define PORT_CONFIG_RUNTIME_PORT_COUNT  3

/* serialConfig_t rows: VCP plus the three virtual UART identifiers. */
#define SERIAL_CONFIG_ROW_COUNT         4
#define SERIAL_ROW_USB_VCP              0u
#define SERIAL_ROW_UART0                1u
#define SERIAL_ROW_UART1                2u
#define SERIAL_ROW_LP_UART              3u

/* iNav serialPortIdentifier_e values (src/main/io/serial.h:95-110). */
#define SERIAL_IDENTIFIER_USART1        0u
#define SERIAL_IDENTIFIER_USART2        1u
#define SERIAL_IDENTIFIER_USART3        2u
#define SERIAL_IDENTIFIER_USB_VCP       20u

/*
 * SerialConfig row <-> runtime port mapping.  Row 0 is the non-physical USB
 * VCP (virtual identifier 20).  Rows 1..3 map to runtime ports 0..2.
 */
static inline bool serialRowIsVcp(uint8_t row)
{
    return row == SERIAL_ROW_USB_VCP;
}

static inline int serialRowToPort(uint8_t row)
{
    switch (row) {
    case SERIAL_ROW_UART0:
        return 0;
    case SERIAL_ROW_UART1:
        return 1;
    case SERIAL_ROW_LP_UART:
        return 2;
    default:
        return -1;
    }
}

static inline int serialPortToRow(uint8_t port)
{
    switch (port) {
    case 0:
        return (int)SERIAL_ROW_UART0;
    case 1:
        return (int)SERIAL_ROW_UART1;
    case 2:
        return (int)SERIAL_ROW_LP_UART;
    default:
        return -1;
    }
}

static inline uint8_t serialRowIdentifier(uint8_t row)
{
    switch (row) {
    case SERIAL_ROW_USB_VCP:
        return SERIAL_IDENTIFIER_USB_VCP;
    case SERIAL_ROW_UART0:
        return SERIAL_IDENTIFIER_USART1;
    case SERIAL_ROW_UART1:
        return SERIAL_IDENTIFIER_USART2;
    case SERIAL_ROW_LP_UART:
        return SERIAL_IDENTIFIER_USART3;
    default:
        return 0xFFu;
    }
}

static inline int serialRowFromIdentifier(uint8_t identifier)
{
    switch (identifier) {
    case SERIAL_IDENTIFIER_USB_VCP:
        return (int)SERIAL_ROW_USB_VCP;
    case SERIAL_IDENTIFIER_USART1:
        return (int)SERIAL_ROW_UART0;
    case SERIAL_IDENTIFIER_USART2:
        return (int)SERIAL_ROW_UART1;
    case SERIAL_IDENTIFIER_USART3:
        return (int)SERIAL_ROW_LP_UART;
    default:
        return -1;
    }
}

/*
 * Full iNav serialPortFunction_e wire bits (tools/reference/inav/src/main/io/serial.h:33-56).
 *
 * This is the complete set a Configurator may store.  It is deliberately
 * separate from the local consumer functions (portFunction_t): a wire mask
 * that uses a function this firmware does not implement is still valid and is
 * persisted unchanged, it just has no consumer and stays inert.
 */
#define SERIAL_FUNCTION_MSP                        (1u << 0)
#define SERIAL_FUNCTION_GPS                        (1u << 1)
#define SERIAL_FUNCTION_TELEMETRY_FRSKY            (1u << 2)  /* iNav UNUSED_3 */
#define SERIAL_FUNCTION_TELEMETRY_HOTT             (1u << 3)
#define SERIAL_FUNCTION_TELEMETRY_LTM              (1u << 4)
#define SERIAL_FUNCTION_TELEMETRY_SMARTPORT        (1u << 5)
#define SERIAL_FUNCTION_RX_SERIAL                  (1u << 6)
#define SERIAL_FUNCTION_BLACKBOX                   (1u << 7)
#define SERIAL_FUNCTION_TELEMETRY_MAVLINK          (1u << 8)
#define SERIAL_FUNCTION_TELEMETRY_IBUS             (1u << 9)
#define SERIAL_FUNCTION_RCDEVICE                   (1u << 10)
#define SERIAL_FUNCTION_VTX_SMARTAUDIO             (1u << 11)
#define SERIAL_FUNCTION_VTX_TRAMP                  (1u << 12)
/*
 * Project extension: bit 13 is iNav SERIAL_FUNCTION_UNUSED_1, the former
 * UAV_INTERCONNECT (tools/reference/inav/src/main/io/serial.h:47).  This
 * firmware reuses that already-reserved wire bit for the IBUS accessory
 * master.  The persisted functionMask keeps the iNav value; nothing above bit
 * 27 is invented.  The Configurator has no entry for id 13, so this usage is
 * CLI-only (see docs/fc/uart-port-decoupling.md).
 */
#define SERIAL_FUNCTION_UNUSED_1                   (1u << 13)
#define SERIAL_FUNCTION_OPTICAL_FLOW               (1u << 14)
#define SERIAL_FUNCTION_LOG                        (1u << 15)
#define SERIAL_FUNCTION_RANGEFINDER                (1u << 16)
#define SERIAL_FUNCTION_VTX_FFPV                   (1u << 17)
#define SERIAL_FUNCTION_ESCSERIAL                  (1u << 18)
#define SERIAL_FUNCTION_TELEMETRY_SIM              (1u << 19)
#define SERIAL_FUNCTION_FRSKY_OSD                  (1u << 20)
#define SERIAL_FUNCTION_DJI_HD_OSD                 (1u << 21)
#define SERIAL_FUNCTION_SERVO_SERIAL               (1u << 22)
#define SERIAL_FUNCTION_TELEMETRY_SMARTPORT_MASTER (1u << 23)
#define SERIAL_FUNCTION_UNUSED_2                   (1u << 24)
#define SERIAL_FUNCTION_MSP_OSD                    (1u << 25)
#define SERIAL_FUNCTION_GIMBAL                     (1u << 26)
#define SERIAL_FUNCTION_GIMBAL_HEADTRACKER         (1u << 27)

/* Bits 0..27 are the iNav serial function space; nothing else is valid. */
#define SERIAL_FUNCTION_WIRE_MASK                  0x0FFFFFFFu

/*
 * Functions this firmware has a real consumer for.  The IBUS accessory master
 * is a port-owning primary on iNav's reserved bit 13 (project extension).
 * TELEMETRY_IBUS is auxiliary with RX_SERIAL or MSP (the primary function
 * wins); alone it is the standalone iBus telemetry port consumer, matching
 * iNav FUNCTION_TELEMETRY_IBUS.
 */
#define SERIAL_FUNCTION_LOCAL_PRIMARY_MASK                                    \
    (SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_GPS |                              \
     SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_ESCSERIAL |                   \
     SERIAL_FUNCTION_UNUSED_1)
#define SERIAL_FUNCTION_LOCAL_MASK                                            \
    (SERIAL_FUNCTION_LOCAL_PRIMARY_MASK | SERIAL_FUNCTION_TELEMETRY_IBUS |    \
     SERIAL_FUNCTION_SERVO_SERIAL)

/*
 * Project extension: SERVO_SERIAL is a local auxiliary function.  The mask
 * itself remains the iNav wire value (bit 22); the local function enum only
 * adds a consumer for it.  RX_SERIAL | SERVO_SERIAL is a project extension for
 * a full-duplex port that receives SBUS and transmits SBUS servo frames; it is
 * accepted only when serialrx_provider is SBUS so both directions share
 * 100000 8E2.  Other providers (CRSF 420000, IBUS 115200) are rejected.  The
 * raw mask is always persisted unchanged.
 */
#define SERIAL_FUNCTION_SBUS_OUTPUT SERIAL_FUNCTION_SERVO_SERIAL

/*
 * iNav isSerialConfigValid() sharing sets
 * (src/main/io/serial.c:291-292, src/main/telemetry/telemetry.h:89).
 */
#define SERIAL_FUNCTION_TELEMETRY_SHAREABLE_MASK                              \
    (SERIAL_FUNCTION_TELEMETRY_LTM | SERIAL_FUNCTION_TELEMETRY_IBUS)
#define SERIAL_FUNCTION_SHARABLE_WITH_MSP_MASK                                \
    (SERIAL_FUNCTION_BLACKBOX | SERIAL_FUNCTION_TELEMETRY_HOTT |              \
     SERIAL_FUNCTION_TELEMETRY_SMARTPORT | SERIAL_FUNCTION_TELEMETRY_LTM |    \
     SERIAL_FUNCTION_TELEMETRY_MAVLINK | SERIAL_FUNCTION_TELEMETRY_IBUS |     \
     SERIAL_FUNCTION_LOG)

/* iNav MAX_MSP_PORT_COUNT (src/main/protocol/msp/msp_serial.h). */
#define SERIAL_MAX_MSP_PORT_COUNT 6u

/* Slot order used on the wire by MSP2_COMMON_SERIAL_CONFIG. */
#define SERIAL_BAUD_SLOT_MSP        0u
#define SERIAL_BAUD_SLOT_GPS        1u
#define SERIAL_BAUD_SLOT_TELEMETRY  2u
#define SERIAL_BAUD_SLOT_PERIPHERAL 3u
#define SERIAL_BAUD_SLOT_COUNT      4u
#define SERIAL_BAUD_AUTO            0u

#define PORT_CONFIG_BAUD_AUTO  0u

typedef enum {
    PORT_FUNCTION_NONE = 0,
    PORT_FUNCTION_MSP,
    PORT_FUNCTION_SERIAL_RX,
    /* Same value as the former IBUS_ESC; runtime enum, nothing stored. */
    PORT_FUNCTION_IBUS_MASTER,
    PORT_FUNCTION_GNSS,
    /* Appended so the stored values of the existing functions do not move. */
    PORT_FUNCTION_ESC_SENSOR,
    /* Appended; maps to iNav SERIAL_FUNCTION_SERVO_SERIAL (bit 22). */
    PORT_FUNCTION_SBUS_OUTPUT,
    /* Appended; maps to iNav SERIAL_FUNCTION_TELEMETRY_IBUS (bit 9). */
    PORT_FUNCTION_TELEMETRY_IBUS,
    PORT_FUNCTION_COUNT
} portFunction_t;

typedef enum {
    PORT_PROVIDER_CRSF = 0,
    PORT_PROVIDER_IBUS,
    PORT_PROVIDER_SBUS,
    /* Appended; keeps the stored values of the existing providers. */
    PORT_PROVIDER_JETIEXBUS,
    PORT_PROVIDER_COUNT
} portProvider_t;

/*
 * Runtime communication mode.  This is a protocol/consumer property, not a
 * physical-layer claim: HALF_DUPLEX may run on a normal full-duplex UART with
 * protocol-level echo/turnaround and no native RS485 controller mode.
 */
typedef enum {
    SERIAL_COMM_FULL_DUPLEX = 0,
    SERIAL_COMM_HALF_DUPLEX,
    SERIAL_COMM_SIMPLEX_TX,
    SERIAL_COMM_SIMPLEX_RX,
} serialCommMode_t;

typedef struct {
    uint32_t functionMask;
    uint8_t  baudIndex[SERIAL_BAUD_SLOT_COUNT];
} serialPortConfig_t;

typedef struct {
    serialPortConfig_t portConfigs[SERIAL_CONFIG_ROW_COUNT];
    /* Cached serialrx_provider, kept in sync when a table is installed.  It is
     * not part of the persisted 32-byte serial block; the parameter remains
     * the source of truth. */
    portProvider_t     serialRxProvider;
} serialConfig_t;

/* Live config-view table, mirroring iNav's PG serialConfig. */
extern serialConfig_t serialConfig;


typedef struct {
    portFunction_t   function;
    portProvider_t   provider;
    serialCommMode_t commMode;
    uint32_t         baud;
    bool             rxInvert;
    bool             txInvert;
    bool             invertSupported;
    uint32_t         functionMask;
} portConfigPort_t;

typedef struct {
    portConfigPort_t ports[PORT_CONFIG_PORT_COUNT];
    portProvider_t   serialRxProvider;
    uint8_t          serialRxUart;
    bool             serialRxInvert;
} portConfig_t;

/* Active boot snapshot accessors (fallback to config view before capture). */
const serialConfig_t *serialConfigActive(void);
const portConfig_t *portConfigActive(void);

/* Boot/test hook: copy serialConfig and the resolved port view into the
 * immutable active snapshot.  NULL resolved resolves the current config view. */
void portConfigBootSnapshotCapture(const portConfig_t *resolved);

/* True when candidate changes the UART TX/RX candidate claim mask relative to
 * the active boot serial snapshot. */
bool serialConfigAffectsOutputMapping(const serialConfig_t *candidate);

/* Load TARGET defaults into serialConfig.  Idempotent per boot. */
void portConfigInit(void);

/*
 * Local consumer map.  Returns true for every mask inside
 * SERIAL_FUNCTION_WIRE_MASK; PORT_FUNCTION_NONE means "wire-valid but this
 * firmware has no consumer".  Returns false only for unknown bits or a mask
 * that names more than one local primary function.
 */
bool portFunctionFromMask(uint32_t mask, portFunction_t *out);
uint32_t portFunctionMask(portFunction_t fn);

/* Baud slot owned by a function, or SERIAL_BAUD_SLOT_COUNT when the function
 * has no user-selectable rate (RX pins the provider rate). */

/*
 * Provider implied by a port mask: RX_SERIAL uses serialRxProvider,
 * SERVO_SERIAL alone is SBUS, the IBUS master bit (UNUSED_1) is IBUS, and the
 * remaining local functions keep the legacy CRSF default.  TELEMETRY_IBUS is
 * not a provider selector; it is auxiliary to an IBUS RX port.
 */
portProvider_t portConfigMaskProvider(uint32_t functionMask,
                                      portProvider_t serialRxProvider);

/*
 * Derive the communication mode from a wire mask and its resolved provider.
 * Returns false for an invalid mask or for RX_SERIAL | SERVO_SERIAL unless the
 * provider is SBUS (the only case where RX and SBUS servo TX share 100000).
 */
bool portConfigCommMode(uint32_t functionMask, portProvider_t provider,
                        serialCommMode_t *out, char *err, size_t errLen);

/* True when the live serial table requests the auxiliary SBUS output. */
bool portConfigPortHasSbusOutput(uint8_t port);

/* iNav isSerialConfigValid() per-port mask rules: bits 0..27, at most two
 * functions, and only the MSP/telemetry/blackbox/log or RX/telemetry shares.
 * The project SBUS RX+output share additionally requires serialrx_provider
 * SBUS. */
bool portConfigMaskAllowed(uint32_t mask, char *err, size_t errLen,
                           uint8_t port);

/* iNav 7.1.0-RC1 baudRates[] (tools/reference/inav-7.1.0-rc1/src/main/io/serial.c:104-105). */
uint8_t serialBaudCount(void);
uint32_t serialBaudRate(uint8_t index);
uint8_t serialBaudIndex(uint32_t baud);

void portConfigDefaults(portConfig_t *out);
bool portConfigResolve(portConfig_t *out, char *err, size_t errLen);

/*
 * Copy -> validate -> commit.  NULL baudIndex keeps the current indices.
 * portConfigApplyPort() takes a physical UART id (0, 1 or 3); the USB VCP row
 * is not addressable through it.  portConfigApplySerialConfig() takes the full
 * row table and rejects any change to the fixed VCP row 0.
 */
bool portConfigApplyPort(uint8_t port, uint32_t functionMask,
                         const uint8_t baudIndex[SERIAL_BAUD_SLOT_COUNT],
                         char *err, size_t errLen);
bool portConfigApplySerialConfig(const serialConfig_t *next,
                                 char *err, size_t errLen);

/*
 * Runtime apply hook.  A committed table invokes the callback exactly once
 * with the new live serialConfig.  The hook is where the integration layer
 * closes/reopens affected serial usage records without a reboot; passing NULL
 * removes it.  Boot-time portConfigStorageLoad() does not invoke the hook
 * because the caller brings the ports up afterwards.
 */
void portConfigSetRuntimeApply(void (*apply)(const serialConfig_t *config));

/* Legacy helper kept for the port-config API: applies a single function to a
 * runtime port, keeping the current baud indices. */
bool portConfigSetFunction(uint8_t port, portFunction_t fn,
                           char *err, size_t errLen);

/* "<row> <mask> <msp> <gps> <telemetry> <peripheral>" with rates. */
bool portConfigDescribe(const portConfig_t *cfg, uint8_t row,
                        char *out, size_t outLen);

bool portConfigGetSerialConfig(serialConfig_t *out);

/* Appended storage block, 4 ports * (4-byte mask + 4 index bytes) = 32. */
size_t portConfigStorageSize(void);
size_t portConfigStorageBlob(uint8_t *out, size_t capacity);
/* Validates exact length.  On failure only serialConfig is reset. */
bool portConfigStorageLoad(const uint8_t *in, size_t length);

/* Rebuild serialConfig from the six legacy parameters (v12 migration). */
void portConfigLoadFromLegacyParams(void);

const char *portFunctionName(portFunction_t fn);
const char *portProviderName(portProvider_t provider);
bool portFunctionFromName(const char *text, portFunction_t *out);
bool portProviderFromName(const char *text, portProvider_t *out);

/*
 * Target pin-resource ownership and the computed PWM pool.
 *
 * iNav 7.1.0-RC1 records the peripheral that owns a pin in drivers/io.c (IOInit()
 * with resourceOwner_e / resourceType_e) and marks the PWM-capable pins with
 * TIM_USE_PWM / TIM_USE_SERVO in drivers/timer.h.  On ESP32-C6 there is no
 * pin-to-timer mapping: a pin is only a GPIO route and the PWM channel selects
 * the timer.  This project
 * has no per-pin IO registry, so the same idea is expressed as a small const
 * table per target: each entry names a pin, the resource that owns it and
 * whether the pin returns to the PWM pool when that resource is inactive.
 * targetPinResource_t, pinResourceOwner_t and the helpers below are a
 * project-shaped adapter of that model, not an iNav public type.
 *
 * Targets without a table keep the build-time target output slot list
 * (main/pwm/output_slot.c) as their pool; the table only exists for a target
 * whose pin map depends on runtime resource binding.
 *
 * Occupancy rules (iNav-style, evaluated at boot and after a committed serial
 * configuration, never while armed):
 *   UART   - the port owns its pins while serialConfig functionMask != 0;
 *   I2C    - owned while the I2C bus is initialised (halI2cIsReady());
 *   WS2812 - owned while feature_led_strip is enabled;
 *   status LED - owned while feature_status_led is enabled (r70); the r65b
 *            WS2812 pixel-0 path is a separate WS2812 resource;
 *   beeper - owns its configured pin while feature_beeper is enabled (r70);
 *            the current board has no beeper, so beeper_pin defaults to 255
 *            (unbound) and nothing is claimed;
 *   BOOT / USB / LP UART MSP - target features, never reclaimed here.
 */

/* Matches HAL_PWM_MAX_CHANNELS on this platform; static-asserted by the
 * output layer.  The table itself may describe more reclaimable pins than the
 * PWM peripheral can drive, so the caller passes its own capacity. */
#define PIN_RESOURCE_MAX_OUTPUTS 12u

typedef enum {
    PIN_RESOURCE_PWM = 0,
    PIN_RESOURCE_UART_TX,
    PIN_RESOURCE_UART_RX,
    PIN_RESOURCE_I2C_SDA,
    PIN_RESOURCE_I2C_SCL,
    PIN_RESOURCE_WS2812,
    PIN_RESOURCE_STATUS_LED,
    PIN_RESOURCE_BEEPER,
    PIN_RESOURCE_BOOT,
    PIN_RESOURCE_USB,
} pinResourceOwner_t;

typedef struct {
    int8_t             pin;
    pinResourceOwner_t owner;
    uint8_t            index;          /* logical UART port or I2C bus number */
    bool               reclaimablePwm;
} targetPinResource_t;

typedef struct {
    uint32_t uartFunctionMask[PORT_CONFIG_PORT_COUNT];
    bool     i2cBound;
    bool     ledStripEnabled;
    bool     statusLedEnabled;
    bool     beeperEnabled;
    int16_t  beeperPin;          /* 255 = unbound */
} pinResourceUsage_t;

/* Copy of the active target table; returns NULL and 0 when the target has
 * none and the build-time PWM list is the whole pool. */
const targetPinResource_t *targetPinResources(size_t *count);

/* Snapshot the live runtime state (serialConfig, feature_led_strip, I2C). */
void pinResourceCaptureUsage(pinResourceUsage_t *usage);

/*
 * Fill pins[] with the PWM pool for usage, baseline first and then the
 * reclaimable pins in table order, up to maxPins.  Returns the written count.
 * usage may be NULL, which means "every reclaimable resource is inactive".
 */
uint8_t pinResourcePwmPins(const pinResourceUsage_t *usage, int8_t *pins,
                           uint8_t maxPins);

/* True when pin can host a non-PWM resource: no active UART, I2C, WS2812,
 * status LED, BOOT or USB entry claims it.  The beeper's own claim is ignored,
 * so this validates a beeper_pin candidate against the other resources. */
bool pinResourcePinAvailable(const pinResourceUsage_t *usage, int16_t pin);
