/*
 * UART buffers, legacy baud constants and the resolved per-port view.
 *
 * Port numbers, pins and protocol bindings live in target_config.h.
 * Protocol drivers use the uart_manager accessors, which map to the
 * port bound by the selected TARGET.
 *
 * The runtime view below is a pure, allocation-free projection of
 * portConfig_t onto the four logical UARTs.  uart_manager applies it at
 * init time; helpers are inline so host tests can exercise the exact
 * decision logic without a platform UART.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config/port_config.h"
#include "hal_uart.h"

/* MSP frame working buffer, also used as the RX buffer of port 0. */
#define UART_BUF_MSP_SIZE  256
/* CRSF maximum frame is 64 bytes; keep a generous RX buffer for port 1. */
#define UART_BUF_CRSF_SIZE 2048
/* iBUS requests are 4 bytes; keep room for a short burst. */
#define UART_BUF_IBUS_SIZE 64
/* GNSS: NMEA sentences are up to 82 bytes; UBX frames can be longer. */
#define UART_BUF_GNSS_SIZE 256
/* SBUS frame is 25 bytes; keep a generous RX buffer for the receiver port. */
#define UART_BUF_SBUS_SIZE 256

/*
 * Virtual UART ports: 0 = first UART, 1 = second UART, 2 = target third UART
 * (LP UART on C6, third HP UART on S3).
 */
#define UART_PORT_COUNT PORT_CONFIG_PORT_COUNT
#define UART_PORT_LP    2u
#define UART_PORT_NONE  0xFFu

typedef struct {
    uint8_t dataBits;
    uint8_t parity;
    uint8_t stopBits;
} uartFrameFormat_t;

/*
 * SBUS is the only supported wire format that is not 8N1.  The HAL maps the
 * parity/stop values onto the platform UART configuration.
 */
static inline uartFrameFormat_t uartFrameFormatForProvider(
    portProvider_t provider)
{
    uartFrameFormat_t format = {
        (uint8_t)HAL_UART_DATA_BITS_8,
        (uint8_t)HAL_UART_PARITY_NONE,
        (uint8_t)HAL_UART_STOP_BITS_1,
    };

    if (provider == PORT_PROVIDER_SBUS) {
        format.parity = (uint8_t)HAL_UART_PARITY_EVEN;
        format.stopBits = (uint8_t)HAL_UART_STOP_BITS_2;
    }
    return format;
}

/*
 * iBUS and JETI EX Bus use the same shared single-wire bus model: a normal
 * duplex UART with external diode combining, so TX must be open-drain.
 */
static inline bool uartProviderUsesSharedBus(portProvider_t provider)
{
    return provider == PORT_PROVIDER_IBUS ||
           provider == PORT_PROVIDER_JETIEXBUS;
}

typedef struct {
    bool             enabled;
    portFunction_t   function;
    serialCommMode_t commMode;
    uint32_t         baud;
    bool             rxInvert;
    bool             txInvert;
    bool             invertSupported;
    uartFrameFormat_t frame;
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
        view->port[i].function = PORT_FUNCTION_NONE;
        view->port[i].commMode = SERIAL_COMM_FULL_DUPLEX;
        view->port[i].baud = 0;
        view->port[i].rxInvert = false;
        view->port[i].txInvert = false;
        view->port[i].invertSupported = false;
        view->port[i].frame = uartFrameFormatForProvider(PORT_PROVIDER_CRSF);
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
        view->port[i].function = ports->ports[i].function;
        view->port[i].commMode = ports->ports[i].commMode;
        view->port[i].baud = ports->ports[i].baud;
        view->port[i].rxInvert = ports->ports[i].rxInvert;
        view->port[i].txInvert = ports->ports[i].txInvert;
        view->port[i].invertSupported = ports->ports[i].invertSupported;
        view->port[i].frame =
            uartFrameFormatForProvider(ports->ports[i].provider);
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
static inline portFunction_t uartRuntimePortFunction(
    const uartRuntimeConfig_t *view, uint8_t port)
{
    if (view == NULL || !view->configured || port >= UART_PORT_COUNT) {
        return PORT_FUNCTION_NONE;
    }
    return view->port[port].function;
}

static inline serialCommMode_t uartRuntimePortCommMode(
    const uartRuntimeConfig_t *view, uint8_t port)
{
    if (view == NULL || !view->configured || port >= UART_PORT_COUNT) {
        return SERIAL_COMM_FULL_DUPLEX;
    }
    return view->port[port].commMode;
}

static inline uint32_t uartRuntimePortBaud(const uartRuntimeConfig_t *view,
                                           uint8_t port, uint32_t fallback)
{
    if (view == NULL || !view->configured || port >= UART_PORT_COUNT) {
        return fallback;
    }
    return view->port[port].baud != 0u ? view->port[port].baud : fallback;
}

static inline bool uartRuntimePortRxInvert(const uartRuntimeConfig_t *view,
                                           uint8_t port, bool fallback)
{
    if (view == NULL || !view->configured || port >= UART_PORT_COUNT) {
        return fallback;
    }
    return view->port[port].rxInvert;
}

static inline bool uartRuntimePortTxInvert(const uartRuntimeConfig_t *view,
                                           uint8_t port, bool fallback)
{
    if (view == NULL || !view->configured || port >= UART_PORT_COUNT) {
        return fallback;
    }
    return view->port[port].txInvert;
}

static inline uartFrameFormat_t uartRuntimePortFrameFormat(
    const uartRuntimeConfig_t *view, uint8_t port, uartFrameFormat_t fallback)
{
    if (view == NULL || !view->configured || port >= UART_PORT_COUNT) {
        return fallback;
    }
    return view->port[port].frame;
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
