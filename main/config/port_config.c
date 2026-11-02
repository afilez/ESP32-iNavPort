/*
 * Runtime serial-port configuration implementation.
 *
 * The persisted shape follows iNav 6.0 serialConfig_t
 * (iNav/6.0/src/main/io/serial.h:123-135).  Validation is whole-table: a
 * caller builds a candidate, this module validates it and only then replaces
 * the live serialConfig and the read-only legacy parameter mirrors.
 */
#include "port_config.h"

#include "param.h"
#include "port_config_defaults.h"
#include "pwm/output_slot.h"

/*
 * Weak hooks: the I2C readiness probe only exists on platforms with an I2C
 * driver, and the PWM pool owner is absent from host fixtures that link this
 * module without the output layer.  Both degrade to "not bound".
 */
extern bool halI2cIsReady(void) __attribute__((weak));
extern bool rcOutputReconfigurePwm(void) __attribute__((weak));

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

serialConfig_t serialConfig;

/* iNav 6.0 baudRates[] (iNav/6.0/src/main/io/serial.c:104-105). */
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

static const char *const s_functionParams[PORT_CONFIG_RUNTIME_PORT_COUNT] = {
    "serial_port_0_function",
    "serial_port_1_function",
    "serial_port_2_function",
};

static const char *const s_baudParams[PORT_CONFIG_RUNTIME_PORT_COUNT] = {
    "serial_port_0_baud",
    "serial_port_1_baud",
    "serial_port_2_baud",
};

static const char *const s_functionNames[PORT_FUNCTION_COUNT] = {
    "NONE",
    "MSP",
    "SERIAL_RX",
    "IBUS_ESC",
    "GNSS",
};

static const char *const s_providerNames[PORT_PROVIDER_COUNT] = {
    "CRSF",
    "IBUS",
    "SBUS",
};

static bool s_initialized;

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
    if ((mask & ~SERIAL_FUNCTION_KNOWN_MASK) != 0u) {
        return false;
    }

    primary = mask & SERIAL_FUNCTION_PRIMARY_MASK;
    if (primary == 0u) {
        /*
         * TELEMETRY_IBUS alone is the iNav telemetry-only binding; this
         * firmware's IBUS_ESC function owns the same ESC telemetry link.
         */
        if ((mask & SERIAL_FUNCTION_TELEMETRY_IBUS) != 0u) {
            *out = PORT_FUNCTION_IBUS_ESC;
            return true;
        }
        *out = PORT_FUNCTION_NONE;
        return true;
    }
    if ((primary & (primary - 1u)) != 0u) {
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
        *out = PORT_FUNCTION_IBUS_ESC;
        return true;
    default:
        return false;
    }
}

uint32_t portFunctionMask(portFunction_t fn)
{
    switch (fn) {
    case PORT_FUNCTION_MSP:
        return SERIAL_FUNCTION_MSP;
    case PORT_FUNCTION_SERIAL_RX:
        return SERIAL_FUNCTION_RX_SERIAL;
    case PORT_FUNCTION_IBUS_ESC:
        return SERIAL_FUNCTION_ESCSERIAL;
    case PORT_FUNCTION_GNSS:
        return SERIAL_FUNCTION_GPS;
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
    case PORT_PROVIDER_IBUS:
    default:
        return SERIAL_PROVIDER_IBUS_BAUD;
    }
}

static uint8_t functionSlot(portFunction_t fn)
{
    switch (fn) {
    case PORT_FUNCTION_MSP:
        return SERIAL_BAUD_SLOT_MSP;
    case PORT_FUNCTION_GNSS:
        return SERIAL_BAUD_SLOT_GPS;
    case PORT_FUNCTION_IBUS_ESC:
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
    case PORT_FUNCTION_IBUS_ESC:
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

void portConfigInit(void)
{
    static const portFunction_t defaults[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_FUNCTION,
        PORT_CFG_PORT1_FUNCTION,
        PORT_CFG_PORT2_FUNCTION,
        PORT_CFG_PORT3_FUNCTION,
    };
    static const uint32_t defaultBauds[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_BAUD,
        PORT_CFG_PORT1_BAUD,
        PORT_CFG_PORT2_BAUD,
        PORT_CFG_PORT3_BAUD,
    };

    memset(&serialConfig, 0, sizeof(serialConfig));
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        serialConfig.portConfigs[i].functionMask =
            portFunctionMask(defaults[i]);
        slotForBaud(&serialConfig.portConfigs[i], defaults[i],
                    defaultBauds[i]);
    }
    s_initialized = true;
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
    if (fn == PORT_FUNCTION_IBUS_ESC) {
        return PORT_PROVIDER_IBUS;
    }
    return PORT_PROVIDER_CRSF;
}

static uint32_t effectiveBaud(uint8_t port, portFunction_t fn,
                              portProvider_t provider)
{
    uint8_t slot = functionSlot(fn);
    uint8_t index;
    uint32_t rate;

    if (fn == PORT_FUNCTION_SERIAL_RX) {
        return providerBaud(provider);
    }
    if (slot >= SERIAL_BAUD_SLOT_COUNT) {
        return 0u;
    }
    index = serialConfig.portConfigs[port].baudIndex[slot];
    rate = serialBaudRate(index);
    if (rate == 0u) {
        return functionFallbackBaud(fn);
    }
    return rate;
}

static bool duplicateIsAllowed(uint8_t a, uint8_t b, portFunction_t fn)
{
    if (fn == PORT_FUNCTION_NONE) {
        return true;
    }
#if defined(TARGET_CRSF_ESC_PORT) && (TARGET_CRSF_ESC_PORT >= 0)
    if (fn == PORT_FUNCTION_SERIAL_RX) {
        uint8_t esc = (uint8_t)TARGET_CRSF_ESC_PORT;

        if ((a == esc) != (b == esc)) {
            return true;
        }
    }
#endif
    (void)a;
    (void)b;
    return false;
}

static bool maskAllowed(uint32_t mask, char *err, size_t errLen, uint8_t port)
{
    if ((mask & ~SERIAL_FUNCTION_KNOWN_MASK) != 0u) {
        return fail(err, errLen, "Invalid/unknown mask 0x%lx on port %u",
                    (unsigned long)mask, (unsigned)port);
    }

    uint32_t primary = mask & SERIAL_FUNCTION_PRIMARY_MASK;
    if ((primary & (primary - 1u)) != 0u) {
        return fail(err, errLen, "Invalid mask 0x%lx on port %u: more than "
                    "one primary function", (unsigned long)mask,
                    (unsigned)port);
    }

    if ((mask & SERIAL_FUNCTION_TELEMETRY_IBUS) != 0u &&
        primary != 0u && primary != SERIAL_FUNCTION_MSP) {
        return fail(err, errLen, "Incompatible share 0x%lx on port %u",
                    (unsigned long)mask, (unsigned)port);
    }
    return true;
}

static bool validateSerialConfig(const serialConfig_t *candidate, char *err,
                                 size_t errLen)
{
    portFunction_t functions[PORT_CONFIG_PORT_COUNT];

    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        const serialPortConfig_t *row = &candidate->portConfigs[i];
        portFunction_t fn;

        if (!maskAllowed(row->functionMask, err, errLen, i)) {
            return false;
        }
        if (!portFunctionFromMask(row->functionMask, &fn)) {
            return fail(err, errLen, "Invalid/unknown mask 0x%lx on port %u",
                        (unsigned long)row->functionMask, (unsigned)i);
        }
        functions[i] = fn;

        for (uint8_t slot = 0; slot < SERIAL_BAUD_SLOT_COUNT; ++slot) {
            if (row->baudIndex[slot] >= SERIAL_BAUD_COUNT) {
                return fail(err, errLen, "Invalid baud index %u on port %u",
                            (unsigned)row->baudIndex[slot], (unsigned)i);
            }
        }
    }

#if PORT_CFG_LP_MSP
    if (functions[3] != PORT_FUNCTION_MSP ||
        (candidate->portConfigs[3].functionMask & ~SERIAL_FUNCTION_MSP) != 0u) {
        return fail(err, errLen, "Port 3 is fixed by the TARGET");
    }
#endif

    int32_t provider = (int32_t)PORT_CFG_SERIALRX_PROVIDER;
    (void)paramGet("serialrx_provider", &provider);
    if (provider < 0 || provider >= (int32_t)PORT_PROVIDER_COUNT) {
        return fail(err, errLen, "Invalid provider %ld", (long)provider);
    }

    int rxPort = -1;
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        if (functions[i] == PORT_FUNCTION_SERIAL_RX) {
            if (rxPort < 0) {
                rxPort = (int)i;
            }
        }
    }
    (void)rxPort;

    if ((portProvider_t)provider == PORT_PROVIDER_SBUS &&
        !(PORT_CFG_INVERT_SUPPORTED != 0)) {
        return fail(err, errLen, "SBUS requires RX inversion, unsupported");
    }

    for (uint8_t i = 0; i < PORT_CONFIG_RUNTIME_PORT_COUNT; ++i) {
        for (uint8_t j = (uint8_t)(i + 1u);
             j < PORT_CONFIG_RUNTIME_PORT_COUNT; ++j) {
            if (functions[i] != functions[j]) {
                continue;
            }
            if (duplicateIsAllowed(i, j, functions[i])) {
                continue;
            }
            if (functions[i] == PORT_FUNCTION_NONE) {
                continue;
            }
            return fail(err, errLen, "Duplicate %s on ports %u and %u",
                        portFunctionName(functions[i]), (unsigned)i,
                        (unsigned)j);
        }
    }

    return true;
}

static void syncLegacyMirrors(void)
{
    for (uint8_t i = 0; i < PORT_CONFIG_RUNTIME_PORT_COUNT; ++i) {
        portFunction_t fn;
        portProvider_t provider;

        (void)portFunctionFromMask(serialConfig.portConfigs[i].functionMask,
                                   &fn);
        provider = providerForFunction(
            fn, (portProvider_t)readParam("serialrx_provider",
                                          PORT_CFG_SERIALRX_PROVIDER));
        (void)paramSet(s_functionParams[i], (int32_t)fn, NULL);
        (void)paramSet(s_baudParams[i],
                       (int32_t)effectiveBaud(i, fn, provider), NULL);
    }
}

static bool commit(const serialConfig_t *candidate, char *err, size_t errLen)
{
    if (!validateSerialConfig(candidate, err, errLen)) {
        return false;
    }
    serialConfig = *candidate;
    s_initialized = true;
    syncLegacyMirrors();
    /* A committed serial configuration may hand pins back to PWM (or take
     * them away).  The output layer refuses the remap while armed. */
    if (rcOutputReconfigurePwm != NULL) {
        (void)rcOutputReconfigurePwm();
    }
    return true;
}

bool portConfigApplyPort(uint8_t port, uint32_t functionMask,
                         const uint8_t baudIndex[SERIAL_BAUD_SLOT_COUNT],
                         char *err, size_t errLen)
{
    serialConfig_t candidate;

    ensureInitialized();
    if (port >= PORT_CONFIG_PORT_COUNT) {
        return fail(err, errLen, "Invalid port ID %u", (unsigned)port);
    }
    if (port >= PORT_CONFIG_RUNTIME_PORT_COUNT) {
        return fail(err, errLen, "Port %u is fixed by the TARGET",
                    (unsigned)port);
    }
    if ((functionMask & ~SERIAL_FUNCTION_KNOWN_MASK) != 0u) {
        return fail(err, errLen, "Invalid/unknown mask 0x%lx on port %u",
                    (unsigned long)functionMask, (unsigned)port);
    }

    candidate = serialConfig;
    candidate.portConfigs[port].functionMask = functionMask;
    if (baudIndex != NULL) {
        memcpy(candidate.portConfigs[port].baudIndex, baudIndex,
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
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        portFunction_t fn = PORT_FUNCTION_NONE;
        int32_t baud = 0;

        if (i < PORT_CONFIG_RUNTIME_PORT_COUNT) {
            fn = (portFunction_t)readParam(s_functionParams[i],
                                           PORT_FUNCTION_NONE);
            baud = readParam(s_baudParams[i], 0);
        } else {
            fn = PORT_CFG_PORT3_FUNCTION;
            baud = (int32_t)PORT_CFG_PORT3_BAUD;
        }
        if ((uint32_t)fn >= (uint32_t)PORT_FUNCTION_COUNT) {
            fn = PORT_FUNCTION_NONE;
        }
        candidate.portConfigs[i].functionMask = portFunctionMask(fn);
        /* A provider-fixed baud (CRSF/SBUS) is not in the iNav table; the
         * provider rate is restored by portConfigResolve(). */
        slotForBaud(&candidate.portConfigs[i], fn, (uint32_t)baud);
    }

#if PORT_CFG_LP_MSP
    candidate.portConfigs[3].functionMask = SERIAL_FUNCTION_MSP;
#endif
    serialConfig = candidate;
    s_initialized = true;
    syncLegacyMirrors();
}

void portConfigDefaults(portConfig_t *out)
{
    static const portFunction_t functions[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_FUNCTION,
        PORT_CFG_PORT1_FUNCTION,
        PORT_CFG_PORT2_FUNCTION,
        PORT_CFG_PORT3_FUNCTION,
    };
    static const portProvider_t providers[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_PROVIDER,
        PORT_CFG_PORT1_PROVIDER,
        PORT_CFG_PORT2_PROVIDER,
        PORT_CFG_PORT3_PROVIDER,
    };
    static const uint32_t bauds[PORT_CONFIG_PORT_COUNT] = {
        PORT_CFG_PORT0_BAUD,
        PORT_CFG_PORT1_BAUD,
        PORT_CFG_PORT2_BAUD,
        PORT_CFG_PORT3_BAUD,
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
        out->ports[i].invertSupported = PORT_CFG_INVERT_SUPPORTED != 0;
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

    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        portFunction_t fn = PORT_FUNCTION_NONE;
        portProvider_t provider;

        (void)portFunctionFromMask(serialConfig.portConfigs[i].functionMask,
                                   &fn);
        provider = providerForFunction(fn, cfg.serialRxProvider);
        cfg.ports[i].function = fn;
        cfg.ports[i].functionMask = serialConfig.portConfigs[i].functionMask;
        cfg.ports[i].provider = provider;
        cfg.ports[i].baud = effectiveBaud(i, fn, provider);
        cfg.ports[i].invertSupported = PORT_CFG_INVERT_SUPPORTED != 0;
        cfg.ports[i].rxInvert =
            fn == PORT_FUNCTION_SERIAL_RX && provider == PORT_PROVIDER_SBUS;
        cfg.ports[i].txInvert = false;
        if (fn == PORT_FUNCTION_SERIAL_RX && rxPort < 0) {
            rxPort = (int)i;
        }
    }

    if (rxPort < 0) {
        return fail(err, errLen, "No port is bound to SERIAL_RX");
    }
    cfg.serialRxUart = (uint8_t)rxPort;
    cfg.serialRxInvert =
        cfg.ports[rxPort].rxInvert && cfg.ports[rxPort].invertSupported;

    *out = cfg;
    return true;
}

bool portConfigDescribe(const portConfig_t *cfg, uint8_t port, char *out,
                        size_t outLen)
{
    int n;

    if (cfg == NULL || out == NULL || outLen == 0 ||
        port >= PORT_CONFIG_PORT_COUNT) {
        return false;
    }

    ensureInitialized();
    const serialPortConfig_t *row = &serialConfig.portConfigs[port];

    n = snprintf(out, outLen, "%u 0x%lx %lu %lu %lu %lu", (unsigned)port,
                 (unsigned long)row->functionMask,
                 (unsigned long)serialBaudRate(
                     row->baudIndex[SERIAL_BAUD_SLOT_MSP]),
                 (unsigned long)serialBaudRate(
                     row->baudIndex[SERIAL_BAUD_SLOT_GPS]),
                 (unsigned long)serialBaudRate(
                     row->baudIndex[SERIAL_BAUD_SLOT_TELEMETRY]),
                 (unsigned long)serialBaudRate(
                     row->baudIndex[SERIAL_BAUD_SLOT_PERIPHERAL]));
    return n > 0 && (size_t)n < outLen;
}

size_t portConfigStorageSize(void)
{
    return (size_t)PORT_CONFIG_PORT_COUNT * 8u;
}

size_t portConfigStorageBlob(uint8_t *out, size_t capacity)
{
    size_t needed = portConfigStorageSize();

    if (out == NULL || capacity < needed) {
        return 0;
    }
    ensureInitialized();
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        const serialPortConfig_t *row = &serialConfig.portConfigs[i];
        uint8_t *p = &out[(size_t)i * 8u];

        p[0] = (uint8_t)(row->functionMask & 0xFFu);
        p[1] = (uint8_t)((row->functionMask >> 8) & 0xFFu);
        p[2] = (uint8_t)((row->functionMask >> 16) & 0xFFu);
        p[3] = (uint8_t)((row->functionMask >> 24) & 0xFFu);
        memcpy(&p[4], row->baudIndex, SERIAL_BAUD_SLOT_COUNT);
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
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        const uint8_t *p = &in[(size_t)i * 8u];

        candidate.portConfigs[i].functionMask =
            (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
            ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        memcpy(candidate.portConfigs[i].baudIndex, &p[4],
               SERIAL_BAUD_SLOT_COUNT);
    }

    if (!validateSerialConfig(&candidate, err, sizeof(err))) {
        portConfigLoadFromLegacyParams();
        return false;
    }

    serialConfig = candidate;
    s_initialized = true;
    syncLegacyMirrors();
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
 * Target pin-resource ownership.  The 4-UART target is the only map whose PWM
 * pool depends on runtime binding; every other target keeps the build-time
 * target output slot list (main/pwm/output_slot.c) through
 * pinResourcePwmPins().
 *
 * Entry order is the reclaim priority after the baseline PWM pins: WS2812,
 * I2C, UART1, UART2, UART0.  The pin-resource table can describe more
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
    int32_t beeperPin = 255;

    if (usage == NULL) {
        return;
    }
    memset(usage, 0, sizeof(*usage));
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        usage->uartFunctionMask[i] = serialConfig.portConfigs[i].functionMask;
    }
    usage->ledStripEnabled = paramBoolOr("feature_led_strip", true);
    usage->statusLedEnabled = paramBoolOr("feature_status_led", true);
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
