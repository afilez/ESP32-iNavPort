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
