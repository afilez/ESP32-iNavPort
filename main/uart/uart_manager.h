/*
 * UART Manager public API.
 */

#pragma once

#include "uart_config.h"

bool uartInit(void);
void uartDeinit(void);
int  uartWriteMSP(const uint8_t *data, int len);
int  uartWriteCRSF(const uint8_t *data, int len);
int  uartWriteIBUS(const uint8_t *data, int len);
int  uartReadMSP(uint8_t *buf, int timeoutMs);
int  uartReadCRSF(uint8_t *buf, int timeoutMs);
int  uartReadIBUS(uint8_t *buf, int timeoutMs);
uart_port_t uartGetMSP(void);
uart_port_t uartGetCRSF(void);
uart_port_t uartGetIBUS(void);
