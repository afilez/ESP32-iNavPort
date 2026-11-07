/*
 * P3 - FC bridge base.
 *
 * Protocol-agnostic routing between channel sources, sensor inputs and
 * telemetry outputs. Channel sources are identified by role and port only;
 * the routing layer never names a wire protocol.
 *
 * Contract: docs/fc/components/p3-bridge-base.md sections 3, 4 and 5.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config/port_config.h"
#include "rc/rc_channels.h"

#define FC_BRIDGE_MAX_ENDPOINTS 8u

typedef enum {
    FC_BRIDGE_ROLE_CHANNELS = 0,
    FC_BRIDGE_ROLE_SENSOR,
    FC_BRIDGE_ROLE_TELEMETRY,
    FC_BRIDGE_ROLE_COUNT
} fcBridgeRole_t;

typedef bool (*fcBridgeChannelReadFn)(rcChannels_t *out);
typedef void (*fcBridgeProcessFn)(void);

typedef struct {
    fcBridgeRole_t role;
    uint8_t port;
    fcBridgeChannelReadFn readChannels;
    fcBridgeProcessFn process;
} fcBridgeEndpoint_t;

/* Build the endpoint table from the live serial usage table. */
bool fcBridgeInit(void);

/* Legacy entry point kept for the integration layer; endpoint selection now
 * comes from the live serial usage table, not from this view. */
void fcBridgeSetPortConfig(const portConfig_t *cfg);

/* Port currently serving a bridge role in the live serial usage table.
 * Returns false when the function is not open, which disables the endpoint. */
bool fcBridgeFindRuntimePort(fcBridgeRole_t role, uint8_t *outPort);

/* Port that serves a role in the resolved view; false when it is disabled. */
static inline bool fcBridgeFindRolePort(const portConfig_t *cfg,
                                        fcBridgeRole_t role, uint8_t *outPort)
{
    portFunction_t wanted;
    uint8_t i;

    if (cfg == NULL || outPort == NULL) {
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

    if (wanted == PORT_FUNCTION_SERIAL_RX &&
        cfg->serialRxUart < PORT_CONFIG_PORT_COUNT &&
        cfg->ports[cfg->serialRxUart].function == PORT_FUNCTION_SERIAL_RX) {
        *outPort = cfg->serialRxUart;
        return true;
    }

    for (i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        if (cfg->ports[i].function == wanted) {
            *outPort = i;
            return true;
        }
    }
    return false;
}

/* Install an explicit endpoint table (host tests and alternate wiring). */
bool fcBridgeConfigure(const fcBridgeEndpoint_t *endpoints, uint8_t count);

void fcBridgeProcess(void);
const rcChannels_t *fcBridgeGetChannels(void);
