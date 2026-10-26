/*
 * Receiver provider dispatch.
 *
 * The driver table is static and every provider is linked: selection is a
 * runtime decision driven by rxConfig_t, never a compile-time capability.
 * A rejected configuration restores the compiled TARGET binding so a bad
 * parameter blob cannot leave the vehicle without a receiver.
 */

#include "rx/rx.h"

#include "config/port_config_defaults.h"
#include "fc_log.h"

#include <string.h>

extern const rxDriver_t rxCrsfDriver;
extern const rxDriver_t rxIbusDriver;
extern const rxDriver_t rxSbusDriver;

#define RX_UART_PORT_MAX 1u

static rcChannels_t s_channels;
static rxRuntimeState_t s_state;
static rxConfig_t s_config;
static const rxDriver_t *s_driver;
static bool s_configured;

static const rxDriver_t *driverFor(rxProvider_e provider)
{
    switch (provider) {
    case RX_PROVIDER_CRSF:
        return &rxCrsfDriver;
    case RX_PROVIDER_IBUS:
        return &rxIbusDriver;
    case RX_PROVIDER_SBUS:
        return &rxSbusDriver;
    case RX_PROVIDER_NONE:
    default:
        return NULL;
    }
}

static bool providerFromPort(portProvider_t provider, rxProvider_e *out)
{
    switch (provider) {
    case PORT_PROVIDER_CRSF:
        *out = RX_PROVIDER_CRSF;
        return true;
    case PORT_PROVIDER_IBUS:
        *out = RX_PROVIDER_IBUS;
        return true;
    case PORT_PROVIDER_SBUS:
        *out = RX_PROVIDER_SBUS;
        return true;
    default:
        return false;
    }
}

static uint32_t compiledBaud(uint8_t uartPort)
{
    switch (uartPort) {
    case 0:
        return PORT_CFG_PORT0_BAUD;
    case 1:
        return PORT_CFG_PORT1_BAUD;
    default:
        return 0u;
    }
}

static void compiledDefaults(rxConfig_t *out)
{
    (void)providerFromPort(PORT_CFG_SERIALRX_PROVIDER, &out->provider);
    out->uartPort = (uint8_t)PORT_CFG_SERIALRX_UART;
    out->baud = compiledBaud(out->uartPort);
    out->invertRx = false;
}

static bool validateConfig(const rxConfig_t *cfg, const char **reason)
{
    if (cfg->provider != RX_PROVIDER_CRSF && cfg->provider != RX_PROVIDER_IBUS &&
        cfg->provider != RX_PROVIDER_SBUS) {
        *reason = "unknown receiver provider";
        return false;
    }
    if (cfg->uartPort > RX_UART_PORT_MAX) {
        *reason = "receiver UART above port 1 (port 2 is the LP UART)";
        return false;
    }
    if (cfg->provider == RX_PROVIDER_SBUS && cfg->invertRx) {
        *reason = "SBUS inversion is not supported by the HAL; "
                  "an external inverter is required";
        return false;
    }
    return true;
}

static bool configFromPort(const portConfig_t *cfg, rxConfig_t *out,
                           const char **reason)
{
    if (!providerFromPort(cfg->serialRxProvider, &out->provider)) {
        *reason = "serialrx_provider is not a receiver protocol";
        return false;
    }
    out->uartPort = cfg->serialRxUart;
    out->invertRx = cfg->serialRxInvert;
    out->baud = 0u;
    if (!validateConfig(out, reason)) {
        return false;
    }
    out->baud = cfg->ports[out->uartPort].baud;
    return true;
}

static void clearChannels(void)
{
    memset(&s_channels, 0, sizeof(s_channels));
    s_channels.count = 0;
}

static void syncState(void)
{
    s_state.provider = s_config.provider;
    s_state.uartPort = s_config.uartPort;
    s_state.baud = s_config.baud;
    s_state.channelCount = s_channels.count;
    s_state.valid = s_channels.valid;
    s_state.lastUpdateMs = s_channels.lastUpdateMs;
    s_state.linkQuality = s_channels.linkQuality;
}

static void selectProvider(void)
{
    const rxDriver_t *driver;

    s_driver = NULL;
    clearChannels();

    driver = driverFor(s_config.provider);
    if (driver == NULL || driver->init == NULL || !driver->init(&s_config)) {
        syncState();
        return;
    }

    s_driver = driver;
    s_channels.count = RC_CHANNEL_COUNT;
    if (driver->read != NULL) {
        driver->read(&s_channels);
    }
    syncState();
}

bool rxApplyConfig(const portConfig_t *cfg)
{
    rxConfig_t next;
    const char *reason = NULL;
    bool accepted;

    if (cfg == NULL) {
        compiledDefaults(&next);
        accepted = true;
    } else if (configFromPort(cfg, &next, &reason)) {
        accepted = true;
    } else {
        FC_LOG_ERROR("RX config rejected: %s; keeping TARGET default\n",
                     reason);
        compiledDefaults(&next);
        accepted = false;
    }

    s_config = next;
    s_configured = true;
    if (s_driver != NULL || accepted) {
        selectProvider();
    }
    return accepted;
}

bool rxInit(void)
{
    if (!s_configured) {
        compiledDefaults(&s_config);
        s_configured = true;
    }
    selectProvider();
    return s_driver != NULL;
}

void rxProcess(void)
{
    if (s_driver == NULL) {
        return;
    }
    if (s_driver->process != NULL) {
        s_driver->process();
    }
    if (s_driver->read != NULL) {
        s_driver->read(&s_channels);
    }
    syncState();
}

const rcChannels_t *rxGetChannels(void)
{
    return &s_channels;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    uint16_t value;

    if (channel >= s_channels.count) {
        return 0;
    }
    value = s_channels.us[channel];
    if (value < RC_CHANNEL_MIN_US) {
        return RC_CHANNEL_MIN_US;
    }
    if (value > RC_CHANNEL_MAX_US) {
        return RC_CHANNEL_MAX_US;
    }
    return value;
}

const rxRuntimeState_t *rxGetRuntimeState(void)
{
    return &s_state;
}
