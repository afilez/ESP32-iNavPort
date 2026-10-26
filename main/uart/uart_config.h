/*
 * UART buffers, legacy baud constants and the resolved per-port view.
 *
 * Port numbers, pins and protocol bindings live in target_config.h.
 * Protocol drivers use the uart_manager accessors, which map to the
 * port bound by the selected TARGET.
 *
 * The runtime view below is a pure, allocation-free projection of
 * portConfig_t onto the three logical UARTs.  uart_manager applies it at
 * init time; helpers are inline so host tests can exercise the exact
 * decision logic without a platform UART.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config/port_config.h"

/* MSP frame working buffer, also used as the RX buffer of port 0. */
#define UART_BUF_MSP_SIZE  256
/* CRSF maximum frame is 64 bytes; keep a generous RX buffer for port 1. */
#define UART_BUF_CRSF_SIZE 2048
/* iBUS requests are 4 bytes; keep room for a short burst. */
#define UART_BUF_IBUS_SIZE 64
/* GNSS: NMEA sentences are up to 82 bytes; UBX frames can be longer. */
#define UART_BUF_GNSS_SIZE 256

/* Logical UARTs: 0 = UART0, 1 = UART1, 2 = LP UART. */
#define UART_PORT_COUNT PORT_CONFIG_PORT_COUNT
#define UART_PORT_NONE  0xFFu

typedef struct {
    bool     enabled;
    uint32_t baud;
} uartPortState_t;

/* Zero-initialised means "no resolved view": use the compiled TARGET. */
typedef struct {
    bool            configured;
    portProvider_t  serialRxProvider;
    uint8_t         serialRxPort;
    uartPortState_t port[UART_PORT_COUNT];
} uartRuntimeConfig_t;

static inline void uartRuntimeConfigReset(uartRuntimeConfig_t *view)
{
    uint8_t i;

    if (view == NULL) {
        return;
    }
    view->configured = false;
    view->serialRxProvider = PORT_PROVIDER_CRSF;
    view->serialRxPort = UART_PORT_NONE;
    for (i = 0; i < UART_PORT_COUNT; ++i) {
        view->port[i].enabled = false;
        view->port[i].baud = 0;
    }
}

/* Project a validated portConfig_t.  NULL clears the view. */
static inline bool uartRuntimeConfigFromPorts(uartRuntimeConfig_t *view,
                                              const portConfig_t *ports)
{
    uint8_t i;

    if (view == NULL) {
        return false;
    }
    uartRuntimeConfigReset(view);
    if (ports == NULL) {
        return true;
    }

    for (i = 0; i < UART_PORT_COUNT; ++i) {
        view->port[i].enabled =
            ports->ports[i].function != PORT_FUNCTION_NONE;
        view->port[i].baud = ports->ports[i].baud;
    }
    view->serialRxProvider = ports->serialRxProvider;
    view->serialRxPort = ports->serialRxUart;
    view->configured = true;
    return true;
}

/* Resolved enable, falling back to the compiled binding when unresolved. */
static inline bool uartRuntimePortEnabled(const uartRuntimeConfig_t *view,
                                          uint8_t port, bool fallback)
{
    if (view == NULL || !view->configured || port >= UART_PORT_COUNT) {
        return fallback;
    }
    return view->port[port].enabled;
}

/* Resolved baud; 0 means auto and keeps the compiled rate. */
static inline uint32_t uartRuntimePortBaud(const uartRuntimeConfig_t *view,
                                           uint8_t port, uint32_t fallback)
{
    if (view == NULL || !view->configured || port >= UART_PORT_COUNT) {
        return fallback;
    }
    return view->port[port].baud != 0u ? view->port[port].baud : fallback;
}

/* Receiver link port; UART_PORT_NONE keeps the compiled TARGET_*_PORT. */
static inline uint8_t uartRuntimeSerialRxPort(const uartRuntimeConfig_t *view)
{
    if (view == NULL || !view->configured) {
        return UART_PORT_NONE;
    }
    return view->serialRxPort;
}

static inline bool uartRuntimeSerialRxIsCrsf(const uartRuntimeConfig_t *view)
{
    return view != NULL && view->configured &&
           view->serialRxProvider == PORT_PROVIDER_CRSF;
}
