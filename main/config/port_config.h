/*
 * Runtime serial-port configuration.
 *
 * Ports are logical resources 0..2.  The build-time TARGET supplies the
 * defaults; this layer reads persisted C1 parameters, validates them and
 * exposes a resolved view.  Wiring the resolved view into uart_manager,
 * the receiver abstraction and the bridge is a separate step.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PORT_CONFIG_PORT_COUNT 3

#define PORT_CONFIG_BAUD_AUTO  0u
#define PORT_CONFIG_BAUD_MIN   1200u
#define PORT_CONFIG_BAUD_MAX   5000000u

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
    portFunction_t function;
    portProvider_t provider;
    uint32_t       baud;
} portConfigPort_t;

typedef struct {
    portConfigPort_t ports[PORT_CONFIG_PORT_COUNT];
    portProvider_t   serialRxProvider;
    uint8_t          serialRxUart;
    bool             serialRxInvert;
} portConfig_t;

void portConfigDefaults(portConfig_t *out);
bool portConfigResolve(portConfig_t *out, char *err, size_t errLen);
bool portConfigSetFunction(uint8_t port, portFunction_t fn,
                           char *err, size_t errLen);
bool portConfigDescribe(const portConfig_t *cfg, uint8_t port,
                        char *out, size_t outLen);

const char *portFunctionName(portFunction_t fn);
const char *portProviderName(portProvider_t provider);
bool portFunctionFromName(const char *text, portFunction_t *out);
bool portProviderFromName(const char *text, portProvider_t *out);
