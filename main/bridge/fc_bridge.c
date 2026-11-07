#include "fc_bridge.h"

#include <string.h>

#include "uart/serial_port.h"

#if !defined(TEST_MODE)
#include "target_config.h"
#endif

#if !defined(TEST_MODE) && defined(CONFIG_TARGET_FC_C6_GY87)

#include "bridge/crsf_bridge.h"
#include "bridge/msp_to_crsf.h"
#include "protocol/msp/msp_protocol.h"
#include "protocol/msp/msp_sensor.h"
#include "rx/rx.h"

static uint8_t s_sensorPort;
static bool s_sensorEnabled;

static void fcBridgeSensorProcess(void)
{
    if (!s_sensorEnabled) {
        return;
    }

    /* mspSerialProcess() owns the MSP bytes; this endpoint only refreshes the
     * airspeed cache so the port has exactly one reader. */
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

#endif

static fcBridgeEndpoint_t s_endpoints[FC_BRIDGE_MAX_ENDPOINTS];
static uint8_t s_endpointCount;
static rcChannels_t s_channels;

void fcBridgeSetPortConfig(const portConfig_t *cfg)
{
    (void)cfg;
}

bool fcBridgeFindRuntimePort(fcBridgeRole_t role, uint8_t *outPort)
{
    portFunction_t wanted;
    serialPortUsage_t *usage;

    if (outPort == NULL) {
        return false;
    }
    if (role == FC_BRIDGE_ROLE_SENSOR) {
        wanted = PORT_FUNCTION_MSP;
    } else if (role == FC_BRIDGE_ROLE_CHANNELS ||
               role == FC_BRIDGE_ROLE_TELEMETRY) {
        wanted = PORT_FUNCTION_SERIAL_RX;
    } else {
        return false;
    }

    usage = serialFindFirstByFunction(wanted);
    if (usage == NULL || usage->handle == SERIAL_PORT_NONE) {
        return false;
    }
    *outPort = usage->identifier;
    return true;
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

    /*
     * Keep the last successfully copied frame when no source is valid right
     * now.  O4 owns the age/timeout decision, so a transient invalid source
     * must not zero the channels under it.
     */
    if (haveBest) {
        s_channels = best;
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

    /*
     * Endpoint ports come from the live serial usage table, never from a
     * compile-time target binding.  A missing function disables its endpoint;
     * it is not remapped onto a target default.
     */
    s_sensorEnabled = fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_SENSOR,
                                              &s_sensorPort);
    if (s_sensorEnabled) {
        endpoints[count].role = FC_BRIDGE_ROLE_SENSOR;
        endpoints[count].port = s_sensorPort;
        endpoints[count].readChannels = NULL;
        endpoints[count].process = fcBridgeSensorProcess;
        ++count;
    }
    if (fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_CHANNELS, &port)) {
        endpoints[count].role = FC_BRIDGE_ROLE_CHANNELS;
        endpoints[count].port = port;
        endpoints[count].readChannels = fcBridgeRcRead;
        endpoints[count].process = fcBridgeRcProcess;
        ++count;
    }
    if (fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_TELEMETRY, &port)) {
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
