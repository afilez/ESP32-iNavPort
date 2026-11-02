/*
 * Runtime serial-port configuration (iNav-shaped serialConfig owner).
 *
 * Ports are logical UART resources 0..3:
 *   0 = HP UART0, 1 = HP UART1, 2 = HP UART2, 3 = LP UART.
 *
 * The persisted form is the iNav 6.0 serialConfig_t
 * (iNav/6.0/src/main/io/serial.h:123-135): one function bitmask plus four
 * baud-rate indices (msp, gps, telemetry, peripheral) per port.  Validation
 * and commit are atomic: a caller mutates a copy and the whole table is
 * re-validated before it replaces the live configuration.
 *
 * The legacy C1 parameters serial_port_N_function / serial_port_N_baud stay
 * in the parameter table as read-only mirrors so `get`, `dump` and the
 * Configurator settings list report the live values.  They are written by
 * portConfigApplyPort()/portConfigApplySerialConfig() and rejected on every
 * write path.
 *
 * Port 3 is fixed by the TARGET (the LP UART MSP byte path in every current
 * target): it is readable, never writable, and does not take part in the
 * duplicate-function rule.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PORT_CONFIG_PORT_COUNT          4
#define PORT_CONFIG_RUNTIME_PORT_COUNT  3

/* iNav serialPortFunction_e (iNav/6.0/src/main/io/serial.h:33-56). */
#define SERIAL_FUNCTION_MSP             (1u << 0)
#define SERIAL_FUNCTION_GPS             (1u << 1)
#define SERIAL_FUNCTION_RX_SERIAL       (1u << 6)
#define SERIAL_FUNCTION_TELEMETRY_IBUS  (1u << 9)
#define SERIAL_FUNCTION_ESCSERIAL       (1u << 18)
#define SERIAL_FUNCTION_KNOWN_MASK                                            \
    (SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_GPS | SERIAL_FUNCTION_RX_SERIAL |  \
     SERIAL_FUNCTION_TELEMETRY_IBUS | SERIAL_FUNCTION_ESCSERIAL)
/* Functions that own the port; TELEMETRY_IBUS is a sharing bit. */
#define SERIAL_FUNCTION_PRIMARY_MASK                                          \
    (SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_GPS |                              \
     SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_ESCSERIAL)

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
    PORT_FUNCTION_IBUS_ESC,
    PORT_FUNCTION_GNSS,
    PORT_FUNCTION_COUNT
} portFunction_t;

typedef enum {
    PORT_PROVIDER_CRSF = 0,
    PORT_PROVIDER_IBUS,
    PORT_PROVIDER_SBUS,
    PORT_PROVIDER_COUNT
} portProvider_t;

typedef struct {
    uint32_t functionMask;
    uint8_t  baudIndex[SERIAL_BAUD_SLOT_COUNT];
} serialPortConfig_t;

typedef struct {
    serialPortConfig_t portConfigs[PORT_CONFIG_PORT_COUNT];
} serialConfig_t;

/* Live table, mirroring iNav's PG serialConfig. */
extern serialConfig_t serialConfig;

typedef struct {
    portFunction_t function;
    portProvider_t provider;
    uint32_t       baud;
    bool           rxInvert;
    bool           txInvert;
    bool           invertSupported;
    uint32_t       functionMask;
} portConfigPort_t;

typedef struct {
    portConfigPort_t ports[PORT_CONFIG_PORT_COUNT];
    portProvider_t   serialRxProvider;
    uint8_t          serialRxUart;
    bool             serialRxInvert;
} portConfig_t;

/* Load TARGET defaults into serialConfig.  Idempotent per boot. */
void portConfigInit(void);

/* Mask <-> function map.  Returns false for unknown bits / multi-primary. */
bool portFunctionFromMask(uint32_t mask, portFunction_t *out);
uint32_t portFunctionMask(portFunction_t fn);

/* iNav 6.0 baudRates[] (iNav/6.0/src/main/io/serial.c:104-105). */
uint8_t serialBaudCount(void);
uint32_t serialBaudRate(uint8_t index);
uint8_t serialBaudIndex(uint32_t baud);

void portConfigDefaults(portConfig_t *out);
bool portConfigResolve(portConfig_t *out, char *err, size_t errLen);

/* Copy -> validate -> commit.  NULL baudIndex keeps the current indices. */
bool portConfigApplyPort(uint8_t port, uint32_t functionMask,
                         const uint8_t baudIndex[SERIAL_BAUD_SLOT_COUNT],
                         char *err, size_t errLen);
bool portConfigApplySerialConfig(const serialConfig_t *next,
                                 char *err, size_t errLen);

/* Legacy helper kept for the port-config API: applies a single function to a
 * runtime port, keeping the current baud indices. */
bool portConfigSetFunction(uint8_t port, portFunction_t fn,
                           char *err, size_t errLen);

/* "<port> <mask> <msp> <gps> <telemetry> <peripheral>" with rates. */
bool portConfigDescribe(const portConfig_t *cfg, uint8_t port,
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
 * iNav 6.0 records the peripheral that owns a pin in drivers/io.c (IOInit()
 * with resourceOwner_e / resourceType_e) and marks the timer pins that may
 * carry PWM with TIM_USE_PWM / TIM_USE_SERVO in drivers/timer.h.  This project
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
