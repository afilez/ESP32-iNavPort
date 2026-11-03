#include "fc_bridge.h"

#include <string.h>

#if !defined(TEST_MODE)
#include "target_config.h"
#endif

#if !defined(TEST_MODE) && defined(CONFIG_TARGET_FC_C6_GY87)

#include "bridge/crsf_bridge.h"
#include "bridge/msp_to_crsf.h"
#include "protocol/msp/msp_protocol.h"
#include "protocol/msp/msp_sensor.h"
#include "rx/rx.h"
#include "uart/uart_manager.h"

#define FC_BRIDGE_SENSOR_PORT 0u
#define FC_BRIDGE_RC_PORT     ((uint8_t)TARGET_CRSF_PORT)

static void fcBridgeSensorProcess(void)
{
    uint8_t buffer[UART_BUF_MSP_SIZE];
    int len;

    while ((len = uartReadMSP(buffer, 0)) > 0) {
        for (int i = 0; i < len; i++) {
            mspProcessByte(buffer[i]);
            if (mspGetState() == MSP_STATE_COMMAND_RECEIVED) {
                mspSensorProcess();
            }
        }
    }
    bridgeMspToCrsfProcess();
}

static void fcBridgeRcProcess(void)
{
    rxProcess();
}

static bool fcBridgeRcRead(rcChannels_t *out)
{
    const rcChannels_t *channels = rxGetChannels();

    if (out == NULL || channels == NULL) {
        return false;
    }
    *out = *channels;
    return channels->valid;
}

static void fcBridgeTelemetryProcess(void)
{
    crsfBridgeProcess();
}

static const fcBridgeEndpoint_t s_defaultEndpoints[] = {
    {
        .role = FC_BRIDGE_ROLE_SENSOR,
        .port = FC_BRIDGE_SENSOR_PORT,
        .readChannels = NULL,
        .process = fcBridgeSensorProcess,
    },
    {
        .role = FC_BRIDGE_ROLE_CHANNELS,
        .port = FC_BRIDGE_RC_PORT,
        .readChannels = fcBridgeRcRead,
        .process = fcBridgeRcProcess,
    },
    {
        .role = FC_BRIDGE_ROLE_TELEMETRY,
        .port = FC_BRIDGE_RC_PORT,
        .readChannels = NULL,
        .process = fcBridgeTelemetryProcess,
    },
};

#endif

static fcBridgeEndpoint_t s_endpoints[FC_BRIDGE_MAX_ENDPOINTS];
static uint8_t s_endpointCount;
static rcChannels_t s_channels;
static portConfig_t s_portConfig;
static bool s_havePortConfig;

void fcBridgeSetPortConfig(const portConfig_t *cfg)
{
    if (cfg == NULL) {
        s_havePortConfig = false;
        return;
    }
    s_portConfig = *cfg;
    s_havePortConfig = true;
}

static void clearChannels(void)
{
    memset(&s_channels, 0, sizeof(s_channels));
    s_channels.count = RC_CHANNEL_COUNT;
}

static bool endpointIsValid(const fcBridgeEndpoint_t *endpoint)
{
    if (endpoint->role >= FC_BRIDGE_ROLE_COUNT) {
        return false;
    }
    if (endpoint->role == FC_BRIDGE_ROLE_CHANNELS) {
        return endpoint->readChannels != NULL;
    }
    return endpoint->process != NULL;
}

bool fcBridgeConfigure(const fcBridgeEndpoint_t *endpoints, uint8_t count)
{
    if (count > FC_BRIDGE_MAX_ENDPOINTS ||
        (count > 0u && endpoints == NULL)) {
        return false;
    }

    for (uint8_t i = 0; i < count; i++) {
        if (!endpointIsValid(&endpoints[i])) {
            return false;
        }
    }

    s_endpointCount = 0u;
    if (count > 0u) {
        memcpy(s_endpoints, endpoints,
               sizeof(s_endpoints[0]) * (size_t)count);
        s_endpointCount = count;
    }
    clearChannels();
    return true;
}

static bool timestampIsNewer(uint32_t candidate, uint32_t reference)
{
    return (int32_t)(candidate - reference) > 0;
}

void fcBridgeProcess(void)
{
    rcChannels_t candidate;
    rcChannels_t best;
    bool haveBest = false;
    uint8_t bestPort = 0u;

    for (uint8_t i = 0; i < s_endpointCount; i++) {
        const fcBridgeEndpoint_t *endpoint = &s_endpoints[i];

        if (endpoint->process != NULL) {
            endpoint->process();
        }
        if (endpoint->role != FC_BRIDGE_ROLE_CHANNELS ||
            !endpoint->readChannels(&candidate) ||
            !candidate.valid) {
            continue;
        }
        if (!haveBest ||
            timestampIsNewer(candidate.lastUpdateMs, best.lastUpdateMs) ||
            (candidate.lastUpdateMs == best.lastUpdateMs &&
             endpoint->port < bestPort)) {
            best = candidate;
            bestPort = endpoint->port;
            haveBest = true;
        }
    }

    if (haveBest) {
        s_channels = best;
    } else {
        clearChannels();
    }
}

const rcChannels_t *fcBridgeGetChannels(void)
{
    return &s_channels;
}

bool fcBridgeInit(void)
{
#if !defined(TEST_MODE) && defined(CONFIG_TARGET_FC_C6_GY87)
    bool ok = true;
    fcBridgeEndpoint_t endpoints[3];
    uint8_t count = 0u;
    uint8_t port;

    ok = mspSensorInit() && ok;
    ok = bridgeMspToCrsfInitialize() && ok;
    ok = rxInit() && ok;
    ok = crsfBridgeInit() && ok;
    if (!ok) {
        return false;
    }

    if (!s_havePortConfig) {
        return fcBridgeConfigure(
            s_defaultEndpoints,
            (uint8_t)(sizeof(s_defaultEndpoints) /
                      sizeof(s_defaultEndpoints[0])));
    }

    /*
     * The MSP sensor role is intentionally not registered: on this target the
     * LP UART bytes are consumed by controlSlot(), which feeds the dedicated
     * MSPv2 sensor parser and calls bridgeMspToCrsfProcess().  Registering the
     * endpoint as well made two readers race for the same ring buffer, so a
     * frame could be split between them.
     */
    if (fcBridgeFindRolePort(&s_portConfig, FC_BRIDGE_ROLE_CHANNELS, &port)) {
        endpoints[count].role = FC_BRIDGE_ROLE_CHANNELS;
        endpoints[count].port = port;
        endpoints[count].readChannels = fcBridgeRcRead;
        endpoints[count].process = fcBridgeRcProcess;
        ++count;
    }
    if (fcBridgeFindRolePort(&s_portConfig, FC_BRIDGE_ROLE_TELEMETRY, &port)) {
        endpoints[count].role = FC_BRIDGE_ROLE_TELEMETRY;
        endpoints[count].port = port;
        endpoints[count].readChannels = NULL;
        endpoints[count].process = fcBridgeTelemetryProcess;
        ++count;
    }

    return fcBridgeConfigure(endpoints, count);
#else
    return fcBridgeConfigure(NULL, 0u);
#endif
}
