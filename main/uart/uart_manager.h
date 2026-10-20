/*
 * UART Manager public API.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

bool uartInit(void);
void uartDeinit(void);
int  uartWriteMSP(const uint8_t *data, int len);
int  uartWriteCRSF(const uint8_t *data, int len);
int  uartWriteIBUS(const uint8_t *data, int len);
int  uartReadMSP(uint8_t *buf, int timeoutMs);
int  uartReadCRSF(uint8_t *buf, int timeoutMs);
int  uartReadIBUS(uint8_t *buf, int timeoutMs);
int  uartGetMSP(void);
int  uartGetCRSF(void);
int  uartGetIBUS(void);
