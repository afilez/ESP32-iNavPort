/*
 * Runtime serial-port configuration implementation.
 *
 * The persisted values are read through C1; a missing parameter falls back to
 * the compiled TARGET default instead of failing.  Validation happens after
 * the auto-baud substitution so callers see one resolved view.
 */
#include "port_config.h"

#include "param.h"
#include "port_config_defaults.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static const char *const s_functionParams[PORT_CONFIG_PORT_COUNT] = {
    "serial_port_0_function",
    "serial_port_1_function",
    "serial_port_2_function",
};

static const char *const s_baudParams[PORT_CONFIG_PORT_COUNT] = {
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

static portProvider_t providerForFunction(portFunction_t fn,
                                          portProvider_t receiverProvider,
                                          portProvider_t fallback)
{
    if (fn == PORT_FUNCTION_SERIAL_RX) {
        return receiverProvider;
    }
    if (fn == PORT_FUNCTION_IBUS_ESC) {
        return PORT_PROVIDER_IBUS;
    }
    return fallback;
}

static void loadRaw(portConfig_t *cfg)
{
    portConfig_t def;

    portConfigDefaults(&def);

    cfg->serialRxProvider =
        (portProvider_t)readParam("serialrx_provider", def.serialRxProvider);
    cfg->serialRxUart =
        (uint8_t)readParam("serialrx_uart", (int32_t)def.serialRxUart);
    cfg->serialRxInvert = def.serialRxInvert;

    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        portFunction_t fn =
            (portFunction_t)readParam(s_functionParams[i],
                                      def.ports[i].function);
        int32_t baud = readParam(s_baudParams[i], (int32_t)def.ports[i].baud);

        if (baud == (int32_t)PORT_CONFIG_BAUD_AUTO) {
            baud = (int32_t)def.ports[i].baud;
        }

        cfg->ports[i].function = fn;
        cfg->ports[i].baud = (uint32_t)baud;
        cfg->ports[i].provider =
            providerForFunction(fn, cfg->serialRxProvider,
                                def.ports[i].provider);
    }
}

static bool duplicateIsAllowed(uint8_t a, uint8_t b, portFunction_t fn)
{
    /*
     * NONE may repeat: several ports may be unused.  SERIAL_RX may repeat only
     * for a target that binds a second receiver-class CRSF link on the ESC
     * port (CRSF2); every other non-NONE function has one owner.
     */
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
    return false;
}

static bool validate(const portConfig_t *cfg, char *err, size_t errLen)
{
    if ((uint32_t)cfg->serialRxProvider >= (uint32_t)PORT_PROVIDER_COUNT) {
        return fail(err, errLen, "Invalid serialrx_provider %d",
                    (int)cfg->serialRxProvider);
    }

    if (cfg->serialRxUart >= PORT_CONFIG_PORT_COUNT) {
        return fail(err, errLen, "Invalid serialrx_uart %u",
                    (unsigned)cfg->serialRxUart);
    }

    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        portFunction_t fn = cfg->ports[i].function;
        uint32_t baud = cfg->ports[i].baud;

        if ((uint32_t)fn >= (uint32_t)PORT_FUNCTION_COUNT) {
            return fail(err, errLen, "Invalid function %d on port %u",
                        (int)fn, (unsigned)i);
        }
        if ((uint32_t)cfg->ports[i].provider >= (uint32_t)PORT_PROVIDER_COUNT) {
            return fail(err, errLen, "Invalid provider %d on port %u",
                        (int)cfg->ports[i].provider, (unsigned)i);
        }
        if (baud != PORT_CONFIG_BAUD_AUTO &&
            (baud < PORT_CONFIG_BAUD_MIN || baud > PORT_CONFIG_BAUD_MAX)) {
            return fail(err, errLen, "Invalid baud %lu on port %u",
                        (unsigned long)baud, (unsigned)i);
        }
    }

    portFunction_t rxFn = cfg->ports[cfg->serialRxUart].function;
    if (rxFn != PORT_FUNCTION_SERIAL_RX) {
        if (rxFn == PORT_FUNCTION_IBUS_ESC &&
            cfg->serialRxProvider != PORT_PROVIDER_IBUS) {
            return fail(err, errLen,
                        "serialrx_provider %s does not match IBUS_ESC on port %u",
                        portProviderName(cfg->serialRxProvider),
                        (unsigned)cfg->serialRxUart);
        }
        return fail(err, errLen, "serialrx_uart %u is %s, expected SERIAL_RX",
                    (unsigned)cfg->serialRxUart, portFunctionName(rxFn));
    }

    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        for (uint8_t j = (uint8_t)(i + 1u); j < PORT_CONFIG_PORT_COUNT; ++j) {
            if (cfg->ports[i].function != cfg->ports[j].function) {
                continue;
            }
            if (duplicateIsAllowed(i, j, cfg->ports[i].function)) {
                continue;
            }
            return fail(err, errLen, "Duplicate %s on ports %u and %u",
                        portFunctionName(cfg->ports[i].function),
                        (unsigned)i, (unsigned)j);
        }
    }

    return true;
}

void portConfigDefaults(portConfig_t *out)
{
    if (out == NULL) {
        return;
    }

    out->ports[0].function = PORT_CFG_PORT0_FUNCTION;
    out->ports[0].provider = PORT_CFG_PORT0_PROVIDER;
    out->ports[0].baud = PORT_CFG_PORT0_BAUD;
    out->ports[1].function = PORT_CFG_PORT1_FUNCTION;
    out->ports[1].provider = PORT_CFG_PORT1_PROVIDER;
    out->ports[1].baud = PORT_CFG_PORT1_BAUD;
    out->ports[2].function = PORT_CFG_PORT2_FUNCTION;
    out->ports[2].provider = PORT_CFG_PORT2_PROVIDER;
    out->ports[2].baud = PORT_CFG_PORT2_BAUD;
    out->serialRxProvider = PORT_CFG_SERIALRX_PROVIDER;
    out->serialRxUart = PORT_CFG_SERIALRX_UART;
    out->serialRxInvert = false;
}

bool portConfigResolve(portConfig_t *out, char *err, size_t errLen)
{
    if (out == NULL) {
        return fail(err, errLen, "Invalid configuration buffer");
    }

    loadRaw(out);
    return validate(out, err, errLen);
}

bool portConfigSetFunction(uint8_t port, portFunction_t fn,
                           char *err, size_t errLen)
{
    portConfig_t cfg;
    uint8_t oldRxUart;
    portProvider_t fallback;

    if (port >= PORT_CONFIG_PORT_COUNT) {
        return fail(err, errLen, "Invalid port ID %u", (unsigned)port);
    }
    if ((uint32_t)fn >= (uint32_t)PORT_FUNCTION_COUNT) {
        return fail(err, errLen, "Invalid function %d", (int)fn);
    }

    loadRaw(&cfg);
    oldRxUart = cfg.serialRxUart;

    fallback = cfg.ports[port].provider;
    cfg.ports[port].function = fn;
    cfg.ports[port].provider =
        providerForFunction(fn, cfg.serialRxProvider, fallback);

    if (fn == PORT_FUNCTION_SERIAL_RX) {
        if (cfg.ports[cfg.serialRxUart].function != PORT_FUNCTION_SERIAL_RX) {
            cfg.serialRxUart = port;
        }
    } else if (cfg.serialRxUart == port) {
        for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
            if (i != port && cfg.ports[i].function == PORT_FUNCTION_SERIAL_RX) {
                cfg.serialRxUart = i;
                break;
            }
        }
    }

    if (!validate(&cfg, err, errLen)) {
        return false;
    }

    if (!paramSet(s_functionParams[port], (int32_t)fn, NULL)) {
        return fail(err, errLen, "Parameter %s unavailable",
                    s_functionParams[port]);
    }
    if (cfg.serialRxUart != oldRxUart &&
        !paramSet("serialrx_uart", (int32_t)cfg.serialRxUart, NULL)) {
        return fail(err, errLen, "Parameter serialrx_uart unavailable");
    }

    return true;
}

bool portConfigDescribe(const portConfig_t *cfg, uint8_t port,
                        char *out, size_t outLen)
{
    int n;

    if (cfg == NULL || out == NULL || outLen == 0 ||
        port >= PORT_CONFIG_PORT_COUNT) {
        return false;
    }

    n = snprintf(out, outLen, "%u %s %lu", (unsigned)port,
                 portFunctionName(cfg->ports[port].function),
                 (unsigned long)cfg->ports[port].baud);
    return n > 0 && (size_t)n < outLen;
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
