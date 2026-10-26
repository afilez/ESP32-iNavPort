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

int  uartWriteMSP(const uint8_t *data, int len);
int  uartWriteCRSF(const uint8_t *data, int len);
int  uartWriteCRSFReceiver(const uint8_t *data, int len);
int  uartWriteCRSFEsc(const uint8_t *data, int len);
int  uartWriteIBUS(const uint8_t *data, int len);
int  uartWriteIBUSPort(int port, const uint8_t *data, int len);
int  uartReadMSP(uint8_t *buf, int timeoutMs);
int  uartReadCRSF(uint8_t *buf, int timeoutMs);
int  uartReadCRSFReceiver(uint8_t *buf, int maxLen, int timeoutMs);
int  uartReadCRSFEsc(uint8_t *buf, int maxLen, int timeoutMs);
int  uartReadIBUS(uint8_t *buf, int timeoutMs);
int  uartReadIBUSExact(uint8_t *buf, int len, int timeoutMs);
int  uartReadIBUSPort(int port, uint8_t *buf, int maxLen, int timeoutMs);
int  uartGetMSP(void);
int  uartGetCRSF(void);
int  uartGetCRSFEsc(void);
int  uartGetIBUS(void);

/*
 * Port-addressed access for runtime-bound sources.  These are the same
 * driver calls the IBUS adapter uses, exposed by port instead of protocol.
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
