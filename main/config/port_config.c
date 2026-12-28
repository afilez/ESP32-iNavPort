/*
 * Runtime serial-port configuration implementation.
 *
 * The persisted shape follows iNav 7.1.0-RC1 serialConfig_t
 * (tools/reference/inav-7.1.0-rc1/src/main/io/serial.h:123-135).  Validation is whole-table: a
 * caller builds a candidate, this module validates it and only then replaces
 * the live serialConfig and the read-only legacy parameter mirrors.
 */
#include "port_config.h"

#include "config/output_config_guard.h"
#include "param.h"
#include "port_config_defaults.h"
#include "pwm/output_candidate.h"
#include "pwm/output_slot.h"
#include "target_config.h"

#ifndef TARGET_FEATURE_LED_STRIP_DEFAULT
#define TARGET_FEATURE_LED_STRIP_DEFAULT 1
#endif
#ifndef TARGET_FEATURE_STATUS_LED_DEFAULT
#define TARGET_FEATURE_STATUS_LED_DEFAULT 1
#endif

/*
 * Weak hooks: the I2C readiness probe only exists on platforms with an I2C
 * driver, and the PWM pool owner is absent from host fixtures that link this
 * module without the output layer.  Both degrade to "not bound".
 */
extern bool halI2cIsReady(void) __attribute__((weak));
/* Stage D allocator.  Host fixtures that link this module without pin_plan.c
 * keep their old behaviour through the absent weak symbol. */
extern bool pinPlanRefresh(const serialConfig_t *config)
    __attribute__((weak));
extern const char *pinPlanLastError(void) __attribute__((weak));
extern bool ledConfigFeatureEnabled(void) __attribute__((weak));

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

serialConfig_t serialConfig;

static serialConfig_t s_bootSerialConfig;
static portConfig_t s_bootPortCfg;
static bool s_bootSerialCaptured;
static bool s_bootPortCaptured;

/* iNav 7.1.0-RC1 baudRates[] (tools/reference/inav-7.1.0-rc1/src/main/io/serial.c:104-105). */
static const uint32_t s_baudRates[] = {
    0u,     1200u,   2400u,   4800u,   9600u,   19200u,  38400u,
    57600u, 115200u, 230400u, 250000u, 460800u, 921600u, 1000000u,
    1500000u, 2000000u, 2470000u,
};

#define SERIAL_BAUD_COUNT                                                     \
    ((uint8_t)(sizeof(s_baudRates) / sizeof(s_baudRates[0])))

#define SERIAL_PROVIDER_CRSF_BAUD 420000u
#define SERIAL_PROVIDER_SBUS_BAUD 100000u
#define SERIAL_PROVIDER_IBUS_BAUD 115200u
#define SERIAL_PROVIDER_JETIEXBUS_BAUD 125000u

/*
 * Read-only legacy mirrors follow the virtual runtime ports: _0, _1 and _2
 * cover runtime ports 0, 1 and 2.  serial_port_3_* remains a deprecated alias
 * of the third port.
 */
typedef struct {
    uint8_t     port;
    const char *function;
    const char *baud;
} legacyMirror_t;

static const legacyMirror_t s_legacyMirrors[] = {
    { 0u, "serial_port_0_function", "serial_port_0_baud" },
    { 1u, "serial_port_1_function", "serial_port_1_baud" },
    { 2u, "serial_port_2_function", "serial_port_2_baud" },
};

#define LEGACY_MIRROR_COUNT                                                   \
    ((uint8_t)(sizeof(s_legacyMirrors) / sizeof(s_legacyMirrors[0])))

static const char *const s_lpAliasFunctionParam = "serial_port_3_function";
static const char *const s_lpAliasBaudParam = "serial_port_3_baud";

#define SERIAL_VCP_FIXED_BAUD 115200u

static const char *const s_functionNames[PORT_FUNCTION_COUNT] = {
    "NONE",
    "MSP",
    "SERIAL_RX",
    "IBUS_MASTER",
    "GNSS",
    "ESC_SENSOR",
    "SBUS_OUTPUT",
    "TELEMETRY_IBUS",
};

static const char *const s_providerNames[PORT_PROVIDER_COUNT] = {
    "CRSF",
    "IBUS",
    "SBUS",
    "JETIEXBUS",
};

static bool s_initialized;
static void (*s_runtimeApply)(const serialConfig_t *config);

void portConfigSetRuntimeApply(void (*apply)(const serialConfig_t *config))
{
    s_runtimeApply = apply;
}

const serialConfig_t *serialConfigActive(void)
{
    return s_bootSerialCaptured ? &s_bootSerialConfig : &serialConfig;
}

const portConfig_t *portConfigActive(void)
{
    return s_bootPortCaptured ? &s_bootPortCfg : NULL;
}

void portConfigBootSnapshotCapture(const portConfig_t *resolved)
{
    s_bootSerialConfig = serialConfig;
    s_bootSerialCaptured = true;
    if (resolved != NULL) {
        s_bootPortCfg = *resolved;
        s_bootPortCaptured = true;
    } else {
        portConfig_t view;

        if (portConfigResolve(&view, NULL, 0)) {
            s_bootPortCfg = view;
            s_bootPortCaptured = true;
        }
    }
}

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
static const outputCandidateDescriptor_t
    s_serialClaimCandidates[] = TARGET_OUTPUT_CANDIDATES;

typedef struct {
    uint8_t tx[OUTPUT_CANDIDATE_CAPACITY];
    uint8_t rx[OUTPUT_CANDIDATE_CAPACITY];
} serialClaimMask_t;

static int8_t serialCandidateIndexForPin(int pin)
{
    for (uint8_t i = 0; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        if (s_serialClaimCandidates[i].pin == pin) {
            return (int8_t)i;
        }
    }
    return (int8_t)-1;
}

static void serialClaimMark(serialClaimMask_t *mask, int pin, bool tx)
{
    int8_t index;

    if (pin < 0) {
        return;
    }
    index = serialCandidateIndexForPin(pin);
    if (index < 0 || (uint8_t)index >= OUTPUT_CANDIDATE_CAPACITY) {
        return;
    }
    if (tx) {
        mask->tx[(uint8_t)index] = 1u;
    } else {
        mask->rx[(uint8_t)index] = 1u;
    }
}

static void serialPortPins(uint8_t port, int *rxPin, int *txPin)
{
    *rxPin = -1;
    *txPin = -1;
    switch (port) {
    case 0u:
#if defined(TARGET_PORT0_RX)
        *rxPin = TARGET_PORT0_RX;
#endif
#if defined(TARGET_PORT0_TX)
        *txPin = TARGET_PORT0_TX;
#endif
        break;
    case 1u:
#if defined(TARGET_PORT1_RX)
        *rxPin = TARGET_PORT1_RX;
#endif
#if defined(TARGET_PORT1_TX)
        *txPin = TARGET_PORT1_TX;
#endif
        break;
    case 2u:
#if defined(TARGET_LP_UART) && TARGET_LP_UART
#if defined(TARGET_LP_UART_RX)
        *rxPin = TARGET_LP_UART_RX;
#endif
#if defined(TARGET_LP_UART_TX) && defined(TARGET_LP_UART_TX_ENABLE) && \
    TARGET_LP_UART_TX_ENABLE
        *txPin = TARGET_LP_UART_TX;
#endif
#elif defined(TARGET_PORT2_ENABLE) && TARGET_PORT2_ENABLE
#if defined(TARGET_PORT2_RX)
        *rxPin = TARGET_PORT2_RX;
#endif
#if defined(TARGET_PORT2_TX)
        *txPin = TARGET_PORT2_TX;
#endif
#endif
        break;
    default:
        break;
    }
}

static void buildSerialClaimMask(const serialConfig_t *cfg,
                                 serialClaimMask_t *mask)
{
    memset(mask, 0, sizeof(*mask));
    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);
        uint32_t functionMask;
        portFunction_t fn;
        portProvider_t provider;
        serialCommMode_t mode;
        int rxPin;
        int txPin;

        if (row < 0) {
            continue;
        }
        functionMask = cfg->portConfigs[row].functionMask;
        if (!portFunctionFromMask(functionMask, &fn) ||
            fn == PORT_FUNCTION_NONE) {
            continue;
        }
        provider = portConfigMaskProvider(functionMask, cfg->serialRxProvider);
        if (!portConfigCommMode(functionMask, provider, &mode, NULL, 0)) {
            continue;
        }
        serialPortPins(port, &rxPin, &txPin);
        if (mode != SERIAL_COMM_SIMPLEX_TX) {
            serialClaimMark(mask, rxPin, false);
        }
        if (mode != SERIAL_COMM_SIMPLEX_RX) {
            serialClaimMark(mask, txPin, true);
        }
    }
}

bool serialConfigAffectsOutputMapping(const serialConfig_t *candidate)
{
    serialClaimMask_t candidateMask;
    serialClaimMask_t activeMask;

    if (candidate == NULL) {
        return true;
    }
    buildSerialClaimMask(candidate, &candidateMask);
    buildSerialClaimMask(serialConfigActive(), &activeMask);
    return memcmp(&candidateMask, &activeMask, sizeof(candidateMask)) != 0;
}
#else
bool serialConfigAffectsOutputMapping(const serialConfig_t *candidate)
{
    (void)candidate;
    return false;
}
#endif

static bool refreshPinPlan(const serialConfig_t *config, char *err,
                           size_t errLen)
{
    if (pinPlanRefresh == NULL) {
        return true;
    }
    if (pinPlanRefresh(config)) {
        return true;
    }
    if (err != NULL && errLen > 0) {
        const char *reason =
            pinPlanLastError != NULL ? pinPlanLastError() : NULL;

        if (reason != NULL && reason[0] != '\0') {
            (void)snprintf(err, errLen, "Pin plan: %s", reason);
        } else {
            (void)snprintf(err, errLen,
                           "Pin plan rejected the serial configuration");
        }
    }
    return false;
}

static char lowerAscii(char c)
{
    if (c >= 'A' && c <= 'Z') {
        return (char)(c - 'A' + 'a');
    }
    return c;
}

static bool textEquals(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (lowerAscii(*a) != lowerAscii(*b)) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

static int32_t readParam(const char *name, int32_t fallback)
{
    int32_t value = fallback;

    (void)paramGet(name, &value);
    return value;
}

static portProvider_t configuredProvider(void)
{
    return (portProvider_t)readParam("serialrx_provider",
                                     PORT_CFG_SERIALRX_PROVIDER);
}

static bool fail(char *err, size_t errLen, const char *fmt, ...)
{
    if (err != NULL && errLen > 0) {
        va_list args;

        va_start(args, fmt);
        (void)vsnprintf(err, errLen, fmt, args);
        va_end(args);
    }
    return false;
}

bool portFunctionFromMask(uint32_t mask, portFunction_t *out)
{
    uint32_t primary;

    if (out == NULL) {
        return false;
    }
    if ((mask & ~SERIAL_FUNCTION_WIRE_MASK) != 0u) {
        return false;
    }

    primary = mask & SERIAL_FUNCTION_LOCAL_PRIMARY_MASK;
    if ((primary & (primary - 1u)) != 0u) {
        /* More than one locally implemented port-owning function: ambiguous. */
        return false;
    }

    if ((mask & SERIAL_FUNCTION_SERVO_SERIAL) != 0u) {
        /*
         * SERVO_SERIAL is an auxiliary function, not a port-owning primary.
         * Alone it is the local SBUS output consumer.  Combined with
         * RX_SERIAL it is the project full-duplex extension, so SERIAL_RX
         * stays the primary and the raw mask carries the output request.
         */
        if (primary == SERIAL_FUNCTION_RX_SERIAL) {
            *out = PORT_FUNCTION_SERIAL_RX;
            return true;
        }
        if (primary == 0u) {
            *out = PORT_FUNCTION_SBUS_OUTPUT;
            return true;
        }
        return false;
    }

    switch (primary) {
    case SERIAL_FUNCTION_MSP:
        *out = PORT_FUNCTION_MSP;
        return true;
    case SERIAL_FUNCTION_GPS:
        *out = PORT_FUNCTION_GNSS;
        return true;
    case SERIAL_FUNCTION_RX_SERIAL:
        *out = PORT_FUNCTION_SERIAL_RX;
        return true;
    case SERIAL_FUNCTION_ESCSERIAL:
        *out = PORT_FUNCTION_ESC_SENSOR;
        return true;
    case SERIAL_FUNCTION_UNUSED_1:
        *out = PORT_FUNCTION_IBUS_MASTER;
        return true;
    default:
        break;
    }

    /*
     * A wire-valid combination without a local primary is stored but has no
     * consumer.  Standalone TELEMETRY_IBUS is the iNav FUNCTION_TELEMETRY_IBUS
     * port consumer; with RX_SERIAL or MSP the primary case above already won.
     */
    if (primary == 0u &&
        (mask & SERIAL_FUNCTION_TELEMETRY_IBUS) != 0u) {
        *out = PORT_FUNCTION_TELEMETRY_IBUS;
        return true;
    }
    *out = PORT_FUNCTION_NONE;
    return true;
}

uint32_t portFunctionMask(portFunction_t fn)
{
    switch (fn) {
    case PORT_FUNCTION_MSP:
        return SERIAL_FUNCTION_MSP;
    case PORT_FUNCTION_SERIAL_RX:
        return SERIAL_FUNCTION_RX_SERIAL;
    case PORT_FUNCTION_IBUS_MASTER:
        return SERIAL_FUNCTION_UNUSED_1;
    case PORT_FUNCTION_ESC_SENSOR:
        return SERIAL_FUNCTION_ESCSERIAL;
    case PORT_FUNCTION_SBUS_OUTPUT:
        return SERIAL_FUNCTION_SERVO_SERIAL;
    case PORT_FUNCTION_GNSS:
        return SERIAL_FUNCTION_GPS;
    case PORT_FUNCTION_TELEMETRY_IBUS:
        return SERIAL_FUNCTION_TELEMETRY_IBUS;
    case PORT_FUNCTION_NONE:
    default:
        return 0u;
    }
}

uint8_t serialBaudCount(void)
{
    return SERIAL_BAUD_COUNT;
}

uint32_t serialBaudRate(uint8_t index)
{
    if (index >= SERIAL_BAUD_COUNT) {
        return 0u;
    }
    return s_baudRates[index];
}

uint8_t serialBaudIndex(uint32_t baud)
{
    for (uint8_t i = 0; i < SERIAL_BAUD_COUNT; ++i) {
        if (s_baudRates[i] == baud) {
            return i;
        }
    }
    return SERIAL_BAUD_AUTO;
}

static uint32_t providerBaud(portProvider_t provider)
{
    switch (provider) {
    case PORT_PROVIDER_CRSF:
        return SERIAL_PROVIDER_CRSF_BAUD;
    case PORT_PROVIDER_SBUS:
        return SERIAL_PROVIDER_SBUS_BAUD;
    case PORT_PROVIDER_JETIEXBUS:
        return SERIAL_PROVIDER_JETIEXBUS_BAUD;
    case PORT_PROVIDER_IBUS:
    default:
        return SERIAL_PROVIDER_IBUS_BAUD;
    }
}

portProvider_t portConfigMaskProvider(uint32_t functionMask,
                                      portProvider_t serialRxProvider)
{
    if ((functionMask & SERIAL_FUNCTION_RX_SERIAL) != 0u) {
        return serialRxProvider;
    }
    if ((functionMask & SERIAL_FUNCTION_SERVO_SERIAL) != 0u) {
        return PORT_PROVIDER_SBUS;
    }
    if ((functionMask & SERIAL_FUNCTION_UNUSED_1) != 0u) {
        return PORT_PROVIDER_IBUS;
    }
    if ((functionMask & SERIAL_FUNCTION_TELEMETRY_IBUS) != 0u) {
        return PORT_PROVIDER_IBUS;
    }
    return PORT_PROVIDER_CRSF;
}

bool portConfigCommMode(uint32_t functionMask, portProvider_t provider,
                        serialCommMode_t *out, char *err, size_t errLen)
{
    portFunction_t fn;
    bool rxSerial;
    bool sbusOutput;

    if (out == NULL) {
        return fail(err, errLen, "Invalid communication-mode buffer");
    }
    if (!portFunctionFromMask(functionMask, &fn)) {
        return fail(err, errLen, "Invalid/unknown mask 0x%lx",
                    (unsigned long)functionMask);
    }

    rxSerial = (functionMask & SERIAL_FUNCTION_RX_SERIAL) != 0u;
    sbusOutput = (functionMask & SERIAL_FUNCTION_SERVO_SERIAL) != 0u;

    if (rxSerial && sbusOutput) {
        if (provider != PORT_PROVIDER_SBUS) {
            return fail(err, errLen,
                        "RX_SERIAL + SERVO_SERIAL requires SBUS provider");
        }
        *out = SERIAL_COMM_FULL_DUPLEX;
        return true;
    }
    if (sbusOutput) {
        *out = SERIAL_COMM_SIMPLEX_TX;
        return true;
    }

    switch (fn) {
    case PORT_FUNCTION_ESC_SENSOR:
        *out = SERIAL_COMM_SIMPLEX_RX;
        return true;
    case PORT_FUNCTION_SERIAL_RX:
        if (provider == PORT_PROVIDER_IBUS) {
            *out = (functionMask & SERIAL_FUNCTION_TELEMETRY_IBUS) != 0u
                       ? SERIAL_COMM_HALF_DUPLEX
                       : SERIAL_COMM_SIMPLEX_RX;
        } else if (provider == PORT_PROVIDER_SBUS) {
            *out = SERIAL_COMM_SIMPLEX_RX;
        } else if (provider == PORT_PROVIDER_JETIEXBUS) {
            *out = SERIAL_COMM_HALF_DUPLEX;
        } else {
            *out = SERIAL_COMM_FULL_DUPLEX;
        }
        return true;
    case PORT_FUNCTION_TELEMETRY_IBUS:
    case PORT_FUNCTION_IBUS_MASTER:
        *out = SERIAL_COMM_HALF_DUPLEX;
        return true;
    case PORT_FUNCTION_NONE:
    case PORT_FUNCTION_MSP:
    case PORT_FUNCTION_GNSS:
    case PORT_FUNCTION_SBUS_OUTPUT:
    default:
        *out = SERIAL_COMM_FULL_DUPLEX;
        return true;
    }
}

bool portConfigPortHasSbusOutput(uint8_t port)
{
    int row = serialPortToRow(port);

    return row >= 0 &&
           (serialConfigActive()->portConfigs[row].functionMask &
            SERIAL_FUNCTION_SERVO_SERIAL) != 0u;
}

static uint8_t functionSlot(portFunction_t fn)
{
    switch (fn) {
    case PORT_FUNCTION_MSP:
        return SERIAL_BAUD_SLOT_MSP;
    case PORT_FUNCTION_GNSS:
        return SERIAL_BAUD_SLOT_GPS;
    case PORT_FUNCTION_IBUS_MASTER:
    case PORT_FUNCTION_ESC_SENSOR:
        return SERIAL_BAUD_SLOT_PERIPHERAL;
    case PORT_FUNCTION_SERIAL_RX:
    case PORT_FUNCTION_NONE:
    default:
        return SERIAL_BAUD_SLOT_COUNT;
    }
}

static uint32_t functionFallbackBaud(portFunction_t fn)
{
    switch (fn) {
    case PORT_FUNCTION_MSP:
        return 115200u;
    case PORT_FUNCTION_GNSS:
        return 115200u;
    case PORT_FUNCTION_IBUS_MASTER:
        return SERIAL_PROVIDER_IBUS_BAUD;
    case PORT_FUNCTION_ESC_SENSOR:
        return 115200u;
    case PORT_FUNCTION_TELEMETRY_IBUS:
        return SERIAL_PROVIDER_IBUS_BAUD;
    case PORT_FUNCTION_SERIAL_RX:
    case PORT_FUNCTION_NONE:
    default:
        return 0u;
    }
}

static void slotForBaud(serialPortConfig_t *row, portFunction_t fn,
                        uint32_t baud)
{
    uint8_t slot = functionSlot(fn);

    if (slot < SERIAL_BAUD_SLOT_COUNT) {
        row->baudIndex[slot] = serialBaudIndex(baud);
    }
}

static void setVcpRowDefault(serialPortConfig_t *row)
{
    memset(row, 0, sizeof(*row));
    row->functionMask = SERIAL_FUNCTION_MSP;
    slotForBaud(row, PORT_FUNCTION_MSP, SERIAL_VCP_FIXED_BAUD);
}

static bool vcpRowIsFixed(const serialPortConfig_t *row)
{
    return row->functionMask == SERIAL_FUNCTION_MSP &&
           row->baudIndex[SERIAL_BAUD_SLOT_MSP] ==
               serialBaudIndex(SERIAL_VCP_FIXED_BAUD) &&
           row->baudIndex[SERIAL_BAUD_SLOT_GPS] == SERIAL_BAUD_AUTO &&
           row->baudIndex[SERIAL_BAUD_SLOT_TELEMETRY] == SERIAL_BAUD_AUTO &&
           row->baudIndex[SERIAL_BAUD_SLOT_PERIPHERAL] == SERIAL_BAUD_AUTO;
}

void portConfigInit(void)
{
    s_bootSerialCaptured = false;
    s_bootPortCaptured = false;
    static const portFunction_t defaults[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_FUNCTION,
        PORT_CFG_PORT1_FUNCTION,
        PORT_CFG_PORT2_FUNCTION,
    };
    static const uint32_t defaultBauds[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_BAUD,
        PORT_CFG_PORT1_BAUD,
        PORT_CFG_PORT2_BAUD,
    };

    memset(&serialConfig, 0, sizeof(serialConfig));
    serialConfig.serialRxProvider = configuredProvider();
    setVcpRowDefault(&serialConfig.portConfigs[SERIAL_ROW_USB_VCP]);

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);

        if (row < 0) {
            continue;
        }
        serialConfig.portConfigs[row].functionMask =
            portFunctionMask(defaults[port]);
        slotForBaud(&serialConfig.portConfigs[row], defaults[port],
                    defaultBauds[port]);
    }
    s_initialized = true;
    (void)refreshPinPlan(&serialConfig, NULL, 0);
}

static void ensureInitialized(void)
{
    if (!s_initialized) {
        portConfigInit();
    }
}

static portProvider_t providerForFunction(portFunction_t fn,
                                          portProvider_t receiverProvider)
{
    if (fn == PORT_FUNCTION_SERIAL_RX) {
        return receiverProvider;
    }
    if (fn == PORT_FUNCTION_IBUS_MASTER) {
        return PORT_PROVIDER_IBUS;
    }
    if (fn == PORT_FUNCTION_SBUS_OUTPUT) {
        return PORT_PROVIDER_SBUS;
    }
    if (fn == PORT_FUNCTION_TELEMETRY_IBUS) {
        return PORT_PROVIDER_IBUS;
    }
    return PORT_PROVIDER_CRSF;
}

static uint32_t effectiveBaud(uint8_t port, portFunction_t fn,
                              portProvider_t provider)
{
    int row = serialPortToRow(port);
    uint8_t slot = functionSlot(fn);
    uint8_t index;
    uint32_t rate;

    if (row < 0) {
        return 0u;
    }
    if (fn == PORT_FUNCTION_SERIAL_RX) {
        return providerBaud(provider);
    }
    if (fn == PORT_FUNCTION_ESC_SENSOR) {
        /* iNav escSensorInitialize() always opens FUNCTION_ESCSERIAL at
         * 115200; the slot is not user-selectable. */
        return 115200u;
    }
    if (fn == PORT_FUNCTION_SBUS_OUTPUT) {
        return SERIAL_PROVIDER_SBUS_BAUD;
    }
    if (fn == PORT_FUNCTION_TELEMETRY_IBUS) {
        return SERIAL_PROVIDER_IBUS_BAUD;
    }
    if (slot >= SERIAL_BAUD_SLOT_COUNT) {
        return 0u;
    }
    index = serialConfig.portConfigs[row].baudIndex[slot];
    rate = serialBaudRate(index);
    if (rate == 0u) {
        return functionFallbackBaud(fn);
    }
    return rate;
}

/*
 * iNav 8.0 isSerialConfigValid() (src/main/io/serial.c:294) limits the number
 * of MSP ports and the bits per mask; it does not reject duplicate RX ports.
 * This firmware additionally resolves two RX instances and several MSP
 * endpoints, so those two functions may repeat.  GNSS and the ESC telemetry
 * link still own a single port.
 */
static bool duplicateIsAllowed(uint8_t a, uint8_t b, portFunction_t fn)
{
    (void)a;
    (void)b;
    return fn == PORT_FUNCTION_NONE || fn == PORT_FUNCTION_MSP ||
           fn == PORT_FUNCTION_SERIAL_RX;
}

static uint8_t functionBitCount(uint32_t mask)
{
    uint8_t count = 0;

    while (mask != 0u) {
        count = (uint8_t)(count + (mask & 1u));
        mask >>= 1;
    }
    return count;
}

/*
 * iNav 8.0 isSerialConfigValid() (src/main/io/serial.c:294-336) validates the
 * wire mask only: at most two bits, and sharing is limited to MSP with a
 * telemetry/blackbox/log function or RX_SERIAL with LTM/IBUS telemetry.  A
 * function this firmware does not implement is not a reason to reject it.
 */
static bool maskAllowedForProvider(uint32_t mask, portProvider_t provider,
                                   char *err, size_t errLen, uint8_t port)
{
    uint8_t bits;

    if ((mask & ~SERIAL_FUNCTION_WIRE_MASK) != 0u) {
        return fail(err, errLen, "Invalid/unknown mask 0x%lx on port %u",
                    (unsigned long)mask, (unsigned)port);
    }

    bits = functionBitCount(mask);
    if (bits > 2u) {
        return fail(err, errLen,
                    "Invalid mask 0x%lx on port %u: more than two functions",
                    (unsigned long)mask, (unsigned)port);
    }
    if (bits > 1u) {
        bool mspShare = (mask & SERIAL_FUNCTION_MSP) != 0u &&
                        (mask & SERIAL_FUNCTION_SHARABLE_WITH_MSP_MASK) != 0u;
        bool rxShare =
            (mask & SERIAL_FUNCTION_RX_SERIAL) != 0u &&
            (mask & SERIAL_FUNCTION_TELEMETRY_SHAREABLE_MASK) != 0u;
        /* Project extension, not an iNav sharing rule: a full-duplex receiver
         * port may also carry the SBUS servo output, but only when both
         * directions use the same 100000-baud SBUS provider. */
        bool sbusOutputShare =
            (mask & SERIAL_FUNCTION_RX_SERIAL) != 0u &&
            (mask & SERIAL_FUNCTION_SERVO_SERIAL) != 0u;

        if (sbusOutputShare && provider != PORT_PROVIDER_SBUS) {
            return fail(err, errLen,
                        "Invalid mask 0x%lx on port %u: RX_SERIAL + "
                        "SERVO_SERIAL requires SBUS provider",
                        (unsigned long)mask, (unsigned)port);
        }
        if (!mspShare && !rxShare && !sbusOutputShare) {
            return fail(err, errLen,
                        "Invalid mask 0x%lx on port %u: disallowed sharing",
                        (unsigned long)mask, (unsigned)port);
        }
    }
    return true;
}

bool portConfigMaskAllowed(uint32_t mask, char *err, size_t errLen,
                           uint8_t port)
{
    return maskAllowedForProvider(mask, configuredProvider(), err, errLen,
                                  port);
}

static bool validateSerialConfig(const serialConfig_t *candidate, char *err,
                                 size_t errLen)
{
    portFunction_t functions[PORT_CONFIG_PORT_COUNT];

    memset(functions, 0, sizeof(functions));

    for (uint8_t row = 0; row < SERIAL_CONFIG_ROW_COUNT; ++row) {
        const serialPortConfig_t *config = &candidate->portConfigs[row];

        for (uint8_t slot = 0; slot < SERIAL_BAUD_SLOT_COUNT; ++slot) {
            if (config->baudIndex[slot] >= SERIAL_BAUD_COUNT) {
                return fail(err, errLen, "Invalid baud index %u on port %u",
                            (unsigned)config->baudIndex[slot], (unsigned)row);
            }
        }
    }

    if (!vcpRowIsFixed(&candidate->portConfigs[SERIAL_ROW_USB_VCP])) {
        return fail(err, errLen, "USB VCP row 0 is fixed (MSP, 115200)");
    }

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);
        const serialPortConfig_t *config;
        portFunction_t fn;

        if (row < 0) {
            functions[port] = PORT_FUNCTION_NONE;
            continue;
        }
        config = &candidate->portConfigs[row];
        if (!portConfigMaskAllowed(config->functionMask, err, errLen, port)) {
            return false;
        }
        if (!portFunctionFromMask(config->functionMask, &fn)) {
            return fail(err, errLen, "Invalid/unknown mask 0x%lx on port %u",
                        (unsigned long)config->functionMask, (unsigned)port);
        }
        functions[port] = fn;
    }

    uint8_t mspPortCount = 0;

    for (uint8_t row = 0; row < SERIAL_CONFIG_ROW_COUNT; ++row) {
        if ((candidate->portConfigs[row].functionMask &
             SERIAL_FUNCTION_MSP) != 0u) {
            ++mspPortCount;
        }
    }
    if (mspPortCount == 0u || mspPortCount > SERIAL_MAX_MSP_PORT_COUNT) {
        return fail(err, errLen,
                    "Serial configuration needs 1..%u MSP ports, found %u",
                    (unsigned)SERIAL_MAX_MSP_PORT_COUNT,
                    (unsigned)mspPortCount);
    }

    int32_t provider = (int32_t)PORT_CFG_SERIALRX_PROVIDER;
    (void)paramGet("serialrx_provider", &provider);
    if (provider < 0 || provider >= (int32_t)PORT_PROVIDER_COUNT) {
        return fail(err, errLen, "Invalid provider %ld", (long)provider);
    }

    if ((portProvider_t)provider == PORT_PROVIDER_SBUS &&
        !(PORT_CFG_INVERT_SUPPORTED != 0)) {
        return fail(err, errLen, "SBUS requires RX inversion, unsupported");
    }

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);
        uint32_t mask;
        portProvider_t resolvedProvider;
        serialCommMode_t commMode;

        if (row < 0) {
            continue;
        }
        mask = candidate->portConfigs[row].functionMask;
        resolvedProvider =
            portConfigMaskProvider(mask, (portProvider_t)provider);
        if (!portConfigCommMode(mask, resolvedProvider, &commMode, err,
                                errLen)) {
            return false;
        }
    }

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        if (serialPortToRow(port) < 0) {
            continue;
        }
        for (uint8_t other = (uint8_t)(port + 1u);
             other < PORT_CONFIG_PORT_COUNT; ++other) {
            if (serialPortToRow(other) < 0 ||
                functions[port] != functions[other]) {
                continue;
            }
            if (duplicateIsAllowed(port, other, functions[port])) {
                continue;
            }
            if (functions[port] == PORT_FUNCTION_NONE) {
                continue;
            }
            return fail(err, errLen, "Duplicate %s on ports %u and %u",
                        portFunctionName(functions[port]), (unsigned)port,
                        (unsigned)other);
        }
    }

    return true;
}

static void syncLegacyMirrors(void)
{
    for (uint8_t i = 0; i < LEGACY_MIRROR_COUNT; ++i) {
        const legacyMirror_t *mirror = &s_legacyMirrors[i];
        int row = serialPortToRow(mirror->port);
        portFunction_t fn;
        portProvider_t provider;
        int32_t baud;

        if (row < 0) {
            continue;
        }
        (void)portFunctionFromMask(serialConfig.portConfigs[row].functionMask,
                                   &fn);
        provider = providerForFunction(
            fn, (portProvider_t)readParam("serialrx_provider",
                                          PORT_CFG_SERIALRX_PROVIDER));
        baud = (int32_t)effectiveBaud(mirror->port, fn, provider);
        (void)paramSet(mirror->function, (int32_t)fn, NULL);
        (void)paramSet(mirror->baud, baud, NULL);
        if (mirror->port == 2u) {
            (void)paramSet(s_lpAliasFunctionParam, (int32_t)fn, NULL);
            (void)paramSet(s_lpAliasBaudParam, baud, NULL);
        }
    }
}

static bool commit(const serialConfig_t *candidate, char *err, size_t errLen)
{
    serialConfig_t next;
    bool affectsMapping;
    bool liveApply;
    const char *reason = NULL;

    if (!validateSerialConfig(candidate, err, errLen)) {
        return false;
    }
    next = *candidate;
    next.serialRxProvider = configuredProvider();
    affectsMapping = serialConfigAffectsOutputMapping(&next);
    if (!outputConfigRuntimeAllowed(affectsMapping, outputConfigIsArmed(),
                                    &reason)) {
        return fail(err, errLen, "%s",
                    reason != NULL ? reason
                                   : "Output mapping change rejected");
    }
    if (!refreshPinPlan(&next, err, errLen)) {
        return false;
    }
    serialConfig = next;
    s_initialized = true;
    syncLegacyMirrors();
    liveApply = !affectsMapping || !outputConfigIsBootFrozen();
    if (liveApply) {
        if (s_bootSerialCaptured) {
            s_bootSerialConfig = serialConfig;
        }
        if (s_bootPortCaptured) {
            portConfig_t view;

            if (portConfigResolve(&view, NULL, 0)) {
                s_bootPortCfg = view;
            }
        }
        /* Runtime rebind: the integration callback closes/reopens only the
         * ports whose function or baud changed.  Boot-time storage load
         * bypasses this; the caller opens the ports after loading. */
        if (s_runtimeApply != NULL) {
            s_runtimeApply(&serialConfig);
        }
    }
    return true;
}

bool portConfigApplyPort(uint8_t port, uint32_t functionMask,
                         const uint8_t baudIndex[SERIAL_BAUD_SLOT_COUNT],
                         char *err, size_t errLen)
{
    serialConfig_t candidate;
    int row;

    ensureInitialized();
    row = port < PORT_CONFIG_PORT_COUNT ? serialPortToRow(port) : -1;
    if (row < 0) {
        return fail(err, errLen, "Invalid port ID %u", (unsigned)port);
    }
    if (!portConfigMaskAllowed(functionMask, err, errLen, port)) {
        return false;
    }

    candidate = serialConfig;
    candidate.portConfigs[row].functionMask = functionMask;
    if (baudIndex != NULL) {
        memcpy(candidate.portConfigs[row].baudIndex, baudIndex,
               SERIAL_BAUD_SLOT_COUNT);
    }
    return commit(&candidate, err, errLen);
}

bool portConfigApplySerialConfig(const serialConfig_t *next, char *err,
                                 size_t errLen)
{
    if (next == NULL) {
        return fail(err, errLen, "Invalid configuration buffer");
    }
    ensureInitialized();
    return commit(next, err, errLen);
}

bool portConfigSetFunction(uint8_t port, portFunction_t fn,
                           char *err, size_t errLen)
{
    if ((uint32_t)fn >= (uint32_t)PORT_FUNCTION_COUNT) {
        return fail(err, errLen, "Invalid function %d", (int)fn);
    }
    return portConfigApplyPort(port, portFunctionMask(fn), NULL, err, errLen);
}

bool portConfigGetSerialConfig(serialConfig_t *out)
{
    if (out == NULL) {
        return false;
    }
    ensureInitialized();
    *out = serialConfig;
    return true;
}

void portConfigLoadFromLegacyParams(void)
{
    serialConfig_t candidate;

    memset(&candidate, 0, sizeof(candidate));
    candidate.serialRxProvider = configuredProvider();
    setVcpRowDefault(&candidate.portConfigs[SERIAL_ROW_USB_VCP]);

    for (uint8_t i = 0; i < LEGACY_MIRROR_COUNT; ++i) {
        const legacyMirror_t *mirror = &s_legacyMirrors[i];
        int row = serialPortToRow(mirror->port);
        portFunction_t fn;
        int32_t baud;

        if (row < 0) {
            continue;
        }
        if (mirror->port == 2u) {
            fn = (portFunction_t)readParam(mirror->function,
                                           PORT_CFG_PORT2_FUNCTION);
            baud = readParam(mirror->baud, PORT_CFG_PORT2_BAUD);
        } else {
            fn = (portFunction_t)readParam(mirror->function,
                                           PORT_FUNCTION_NONE);
            baud = readParam(mirror->baud, 0);
        }
        if ((uint32_t)fn >= (uint32_t)PORT_FUNCTION_COUNT) {
            fn = PORT_FUNCTION_NONE;
        }
        candidate.portConfigs[row].functionMask = portFunctionMask(fn);
        /* A provider-fixed baud (CRSF/SBUS) is not in the iNav table; the
         * provider rate is restored by portConfigResolve(). */
        slotForBaud(&candidate.portConfigs[row], fn, (uint32_t)baud);
    }

    serialConfig = candidate;
    s_initialized = true;
    syncLegacyMirrors();
    (void)refreshPinPlan(&serialConfig, NULL, 0);
}

void portConfigDefaults(portConfig_t *out)
{
    static const portFunction_t functions[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_FUNCTION,
        PORT_CFG_PORT1_FUNCTION,
        PORT_CFG_PORT2_FUNCTION,
    };
    static const portProvider_t providers[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_PROVIDER,
        PORT_CFG_PORT1_PROVIDER,
        PORT_CFG_PORT2_PROVIDER,
    };
    static const uint32_t bauds[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_BAUD,
        PORT_CFG_PORT1_BAUD,
        PORT_CFG_PORT2_BAUD,
    };

    if (out == NULL) {
        return;
    }

    memset(out, 0, sizeof(*out));
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        out->ports[i].function = functions[i];
        out->ports[i].provider = providers[i];
        out->ports[i].functionMask = portFunctionMask(functions[i]);
        out->ports[i].baud = bauds[i];
        out->ports[i].rxInvert =
            functions[i] == PORT_FUNCTION_SERIAL_RX &&
            providers[i] == PORT_PROVIDER_SBUS;
        out->ports[i].txInvert =
            (out->ports[i].functionMask & SERIAL_FUNCTION_SERVO_SERIAL) != 0u;
        out->ports[i].invertSupported = PORT_CFG_INVERT_SUPPORTED != 0;
        (void)portConfigCommMode(out->ports[i].functionMask, providers[i],
                                 &out->ports[i].commMode, NULL, 0);
    }
    out->serialRxProvider = PORT_CFG_SERIALRX_PROVIDER;
    out->serialRxUart = PORT_CFG_SERIALRX_UART;
    out->serialRxInvert =
        out->ports[out->serialRxUart].rxInvert &&
        out->ports[out->serialRxUart].invertSupported;
}

bool portConfigResolve(portConfig_t *out, char *err, size_t errLen)
{
    portConfig_t cfg;
    int rxPort = -1;

    if (out == NULL) {
        return fail(err, errLen, "Invalid configuration buffer");
    }
    ensureInitialized();
    if (!validateSerialConfig(&serialConfig, err, errLen)) {
        return false;
    }

    memset(&cfg, 0, sizeof(cfg));
    cfg.serialRxProvider = (portProvider_t)readParam(
        "serialrx_provider", PORT_CFG_SERIALRX_PROVIDER);

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);
        portFunction_t fn = PORT_FUNCTION_NONE;
        portProvider_t provider;
        uint32_t functionMask = 0;

        if (row >= 0) {
            functionMask = serialConfig.portConfigs[row].functionMask;
            (void)portFunctionFromMask(functionMask, &fn);
        }
        provider = portConfigMaskProvider(functionMask, cfg.serialRxProvider);
        cfg.ports[port].function = fn;
        cfg.ports[port].functionMask = functionMask;
        cfg.ports[port].provider = provider;
        cfg.ports[port].baud = effectiveBaud(port, fn, provider);
        cfg.ports[port].invertSupported = PORT_CFG_INVERT_SUPPORTED != 0;
        cfg.ports[port].rxInvert =
            fn == PORT_FUNCTION_SERIAL_RX && provider == PORT_PROVIDER_SBUS;
        cfg.ports[port].txInvert =
            (functionMask & SERIAL_FUNCTION_SERVO_SERIAL) != 0u;
        if (!portConfigCommMode(functionMask, provider,
                                &cfg.ports[port].commMode, err, errLen)) {
            return false;
        }
        if (fn == PORT_FUNCTION_SERIAL_RX && rxPort < 0) {
            rxPort = (int)port;
        }
    }

    if (rxPort < 0) {
        /* iNav 8.0 accepts a serial table without an RX port; the receiver is
         * simply unavailable until a port is assigned.  Rx init is skipped. */
        cfg.serialRxUart = (uint8_t)PORT_CONFIG_PORT_COUNT;
        cfg.serialRxInvert = false;
    } else {
        cfg.serialRxUart = (uint8_t)rxPort;
        cfg.serialRxInvert =
            cfg.ports[rxPort].rxInvert && cfg.ports[rxPort].invertSupported;
    }

    *out = cfg;
    return true;
}

bool portConfigDescribe(const portConfig_t *cfg, uint8_t row, char *out,
                        size_t outLen)
{
    int n;

    if (cfg == NULL || out == NULL || outLen == 0 ||
        row >= SERIAL_CONFIG_ROW_COUNT) {
        return false;
    }

    ensureInitialized();
    const serialPortConfig_t *config = &serialConfig.portConfigs[row];

    n = snprintf(out, outLen, "%u 0x%lx %lu %lu %lu %lu",
                 (unsigned)serialRowIdentifier(row),
                 (unsigned long)config->functionMask,
                 (unsigned long)serialBaudRate(
                     config->baudIndex[SERIAL_BAUD_SLOT_MSP]),
                 (unsigned long)serialBaudRate(
                     config->baudIndex[SERIAL_BAUD_SLOT_GPS]),
                 (unsigned long)serialBaudRate(
                     config->baudIndex[SERIAL_BAUD_SLOT_TELEMETRY]),
                 (unsigned long)serialBaudRate(
                     config->baudIndex[SERIAL_BAUD_SLOT_PERIPHERAL]));
    return n > 0 && (size_t)n < outLen;
}

size_t portConfigStorageSize(void)
{
    return (size_t)SERIAL_CONFIG_ROW_COUNT * 8u;
}

/*
 * The 32-byte persisted block keeps its historical slot order: slot 0 = first
 * runtime UART, slot 1 = second runtime UART, slot 2 = reserved, slot 3 =
 * third runtime UART.  The USB VCP row is not persisted because it is fixed.
 */
static uint8_t storageSlotForPort(uint8_t port)
{
    return port == 2u ? 3u : port;
}

size_t portConfigStorageBlob(uint8_t *out, size_t capacity)
{
    size_t needed = portConfigStorageSize();

    if (out == NULL || capacity < needed) {
        return 0;
    }
    ensureInitialized();
    memset(out, 0, needed);
    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        uint8_t *p = &out[(size_t)storageSlotForPort(port) * 8u];
        int row = serialPortToRow(port);
        const serialPortConfig_t *config;

        if (row < 0) {
            continue;
        }
        config = &serialConfig.portConfigs[row];
        p[0] = (uint8_t)(config->functionMask & 0xFFu);
        p[1] = (uint8_t)((config->functionMask >> 8) & 0xFFu);
        p[2] = (uint8_t)((config->functionMask >> 16) & 0xFFu);
        p[3] = (uint8_t)((config->functionMask >> 24) & 0xFFu);
        memcpy(&p[4], config->baudIndex, SERIAL_BAUD_SLOT_COUNT);
    }
    return needed;
}

bool portConfigStorageLoad(const uint8_t *in, size_t length)
{
    serialConfig_t candidate;
    char err[96] = "";

    if (in == NULL || length != portConfigStorageSize()) {
        portConfigLoadFromLegacyParams();
        return false;
    }

    memset(&candidate, 0, sizeof(candidate));
    candidate.serialRxProvider = configuredProvider();
    setVcpRowDefault(&candidate.portConfigs[SERIAL_ROW_USB_VCP]);
    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        const uint8_t *p = &in[(size_t)storageSlotForPort(port) * 8u];
        int row = serialPortToRow(port);

        if (row < 0) {
            continue;
        }
        candidate.portConfigs[row].functionMask =
            (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
            ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        memcpy(candidate.portConfigs[row].baudIndex, &p[4],
               SERIAL_BAUD_SLOT_COUNT);
    }

    if (!validateSerialConfig(&candidate, err, sizeof(err))) {
        portConfigLoadFromLegacyParams();
        return false;
    }

    serialConfig = candidate;
    s_initialized = true;
    syncLegacyMirrors();
    (void)refreshPinPlan(&serialConfig, NULL, 0);
    return true;
}

const char *portFunctionName(portFunction_t fn)
{
    if ((uint32_t)fn >= (uint32_t)PORT_FUNCTION_COUNT) {
        return "UNKNOWN";
    }
    return s_functionNames[fn];
}

const char *portProviderName(portProvider_t provider)
{
    if ((uint32_t)provider >= (uint32_t)PORT_PROVIDER_COUNT) {
        return "UNKNOWN";
    }
    return s_providerNames[provider];
}

static bool parseIndex(const char *text, uint32_t limit, uint32_t *out)
{
    uint32_t value = 0;

    if (text == NULL || text[0] == '\0') {
        return false;
    }
    for (size_t i = 0; text[i] != '\0'; ++i) {
        if (text[i] < '0' || text[i] > '9') {
            return false;
        }
        value = value * 10u + (uint32_t)(text[i] - '0');
        if (value >= limit) {
            return false;
        }
    }
    *out = value;
    return true;
}

bool portFunctionFromName(const char *text, portFunction_t *out)
{
    uint32_t index = 0;

    if (text == NULL || out == NULL) {
        return false;
    }
    if (parseIndex(text, (uint32_t)PORT_FUNCTION_COUNT, &index)) {
        *out = (portFunction_t)index;
        return true;
    }
    for (uint32_t i = 0; i < (uint32_t)PORT_FUNCTION_COUNT; ++i) {
        if (textEquals(text, s_functionNames[i])) {
            *out = (portFunction_t)i;
            return true;
        }
    }
    return false;
}

bool portProviderFromName(const char *text, portProvider_t *out)
{
    uint32_t index = 0;

    if (text == NULL || out == NULL) {
        return false;
    }
    if (parseIndex(text, (uint32_t)PORT_PROVIDER_COUNT, &index)) {
        *out = (portProvider_t)index;
        return true;
    }
    for (uint32_t i = 0; i < (uint32_t)PORT_PROVIDER_COUNT; ++i) {
        if (textEquals(text, s_providerNames[i])) {
            *out = (portProvider_t)i;
            return true;
        }
    }
    return false;
}

/*
 * Target pin-resource ownership.  The multi-UART target is the only map whose
 * PWM pool depends on runtime binding; every other target keeps the build-time
 * target output slot list (main/pwm/output_slot.c) through
 * pinResourcePwmPins().
 *
 * Entry order is the reclaim priority after the baseline PWM pins: WS2812,
 * I2C, UART1, third UART, UART0.  The pin-resource table can describe more
 * reclaimable pins than the C6 PWM peripheral can drive, so the caller's
 * maxPins is the hard ceiling and the lowest-priority pins stay unassigned.
 */

#define PIN_RESOURCE_TABLE_AVAILABLE 0
static const targetPinResource_t s_pinResources[1] = {
    { -1, PIN_RESOURCE_PWM, 0u, false },
};


const targetPinResource_t *targetPinResources(size_t *count)
{
    size_t tableCount = 0;

#if PIN_RESOURCE_TABLE_AVAILABLE
    tableCount = sizeof(s_pinResources) / sizeof(s_pinResources[0]);
#endif
    if (count != NULL) {
        *count = tableCount;
    }
    return tableCount != 0 ? s_pinResources : NULL;
}

static bool ownerActive(const targetPinResource_t *entry,
                        const pinResourceUsage_t *usage)
{
    switch (entry->owner) {
    case PIN_RESOURCE_UART_TX:
    case PIN_RESOURCE_UART_RX:
        return usage != NULL && entry->index < PORT_CONFIG_PORT_COUNT &&
               usage->uartFunctionMask[entry->index] != 0u;
    case PIN_RESOURCE_I2C_SDA:
    case PIN_RESOURCE_I2C_SCL:
        return usage != NULL && usage->i2cBound;
    case PIN_RESOURCE_WS2812:
        return usage != NULL && usage->ledStripEnabled;
    case PIN_RESOURCE_STATUS_LED:
        return usage != NULL && usage->statusLedEnabled;
    case PIN_RESOURCE_BEEPER:
        return usage != NULL && usage->beeperEnabled &&
               usage->beeperPin == entry->pin;
    case PIN_RESOURCE_USB:
        return true;
    case PIN_RESOURCE_BOOT:
        /* Strapping only matters before the application starts. */
        return false;
    case PIN_RESOURCE_PWM:
    default:
        return false;
    }
}

static bool poolContains(const int8_t *pins, uint8_t count, int8_t pin)
{
    for (uint8_t i = 0; i < count; ++i) {
        if (pins[i] == pin) {
            return true;
        }
    }
    return false;
}

static bool beeperOwnsPin(const pinResourceUsage_t *usage, int8_t pin)
{
    return usage != NULL && usage->beeperEnabled &&
           usage->beeperPin == (int16_t)pin;
}

static bool pinOwnedByActiveResource(int8_t pin,
                                     const pinResourceUsage_t *usage)
{
    size_t tableCount = 0;
    const targetPinResource_t *table = targetPinResources(&tableCount);

    if (beeperOwnsPin(usage, pin)) {
        return true;
    }
    for (size_t i = 0; i < tableCount; ++i) {
        if (table[i].pin != pin || table[i].owner == PIN_RESOURCE_PWM) {
            continue;
        }
        if (ownerActive(&table[i], usage)) {
            return true;
        }
    }
    return false;
}

bool pinResourcePinAvailable(const pinResourceUsage_t *usage, int16_t pin)
{
    size_t tableCount = 0;
    const targetPinResource_t *table = targetPinResources(&tableCount);

    if (pin < 0 || pin > 254) {
        return false;
    }
    for (size_t i = 0; i < tableCount; ++i) {
        if ((int16_t)table[i].pin != pin ||
            table[i].owner == PIN_RESOURCE_PWM ||
            table[i].owner == PIN_RESOURCE_BEEPER) {
            continue;
        }
        if (ownerActive(&table[i], usage)) {
            return false;
        }
    }
    return true;
}

static bool paramBoolOr(const char *name, bool fallback)
{
    int32_t value = 0;

    if (!paramGet(name, &value)) {
        return fallback;
    }
    return value != 0;
}

void pinResourceCaptureUsage(pinResourceUsage_t *usage)
{
    const serialConfig_t *serial = serialConfigActive();
    int32_t beeperPin = 255;

    if (usage == NULL) {
        return;
    }
    memset(usage, 0, sizeof(*usage));
    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);

        if (row >= 0 && serial != NULL) {
            usage->uartFunctionMask[port] =
                serial->portConfigs[row].functionMask;
        }
    }
    if (ledConfigFeatureEnabled != NULL) {
        usage->ledStripEnabled = ledConfigFeatureEnabled();
    } else {
        usage->ledStripEnabled =
            paramBoolOr("feature_led_strip",
                        TARGET_FEATURE_LED_STRIP_DEFAULT != 0);
    }
    usage->statusLedEnabled = paramBoolOr("feature_status_led",
                                          TARGET_FEATURE_STATUS_LED_DEFAULT != 0);
    usage->beeperEnabled = paramBoolOr("feature_beeper", false);
    if (!paramGet("beeper_pin", &beeperPin)) {
        beeperPin = 255;
    }
    if (beeperPin < 0 || beeperPin > 254) {
        beeperPin = 255;
    }
    usage->beeperPin = (int16_t)beeperPin;
    usage->i2cBound = halI2cIsReady != NULL && halI2cIsReady();
}

uint8_t pinResourcePwmPins(const pinResourceUsage_t *usage, int8_t *pins,
                           uint8_t maxPins)
{
    uint8_t count = 0;
    size_t tableCount = 0;
    const targetPinResource_t *table = targetPinResources(&tableCount);

    if (pins == NULL || maxPins == 0) {
        return 0;
    }

#if defined(TARGET_PWM_CHANNELS)
    {
        uint8_t slotCount = outputSlotCount();

        for (uint8_t i = 0; i < slotCount && count < maxPins; ++i) {
            int8_t slotPin = outputSlotPin(i);

            if (slotPin < 0) {
                continue;
            }
            if (pinOwnedByActiveResource(slotPin, usage)) {
                continue;
            }
            if (!poolContains(pins, count, slotPin)) {
                pins[count++] = slotPin;
            }
        }
    }
#endif

    for (size_t i = 0; i < tableCount && count < maxPins; ++i) {
        if (!table[i].reclaimablePwm) {
            continue;
        }
        if (ownerActive(&table[i], usage) ||
            beeperOwnsPin(usage, table[i].pin)) {
            continue;
        }
        if (!poolContains(pins, count, table[i].pin)) {
            pins[count++] = table[i].pin;
        }
    }
    return count;
}
