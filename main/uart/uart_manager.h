/*
 * UART Manager public API.
 *
 * uartSetPortConfig() installs the resolved C5 port view.  Until it is
 * called the manager keeps the compile-time TARGET binding, so a failed
 * parameter load cannot disable a link.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config/port_config.h"

bool uartInit(void);
void uartDeinit(void);

/* Install the resolved view; NULL clears it back to the compiled TARGET. */
void uartSetPortConfig(const portConfig_t *cfg);

/*
 * IBUS accessors below are the remaining target-bound compatibility path used
 * by the bridge application (ibus_protocol/ibus_master) and the legacy tests.
 * The FC application consumes serialRead()/serialWrite() on the runtime usage
 * table; do not add new callers outside the bridge.
 */
int  uartWriteIBUS(const uint8_t *data, int len);
int  uartWriteIBUSPort(int port, const uint8_t *data, int len);
int  uartReadIBUS(uint8_t *buf, int timeoutMs);
int  uartReadIBUSExact(uint8_t *buf, int len, int timeoutMs);
int  uartReadIBUSPort(int port, uint8_t *buf, int maxLen, int timeoutMs);

/*
 * Port-addressed compatibility wrappers.  New drivers must use serialRead()/
 * serialWrite() on the serial_port usage table.  The remaining callers are
 * rx_crsf/rx_sbus (uartReadPort); they address the runtime port explicitly and
 * are not target bindings.
 */
static inline int uartReadPort(int port, uint8_t *buf, int maxLen,
                               int timeoutMs)
{
    return uartReadIBUSPort(port, buf, maxLen, timeoutMs);
}

static inline int uartWritePort(int port, const uint8_t *data, int len)
{
    return uartWriteIBUSPort(port, data, len);
}

/* Cumulative RX bytes the LP producer read from the FIFO on the given port;
 * 0 for ports without an LP RX path or when port is out of range. */
uint32_t uartPortRxBytes(uint8_t port);

/* Cumulative RX bytes the LP producer dropped on the given port; 0 for ports
 * without an LP RX path or when port is out of range. */
uint32_t uartPortRxDropped(uint8_t port);
