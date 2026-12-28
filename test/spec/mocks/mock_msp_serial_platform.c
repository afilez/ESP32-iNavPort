#include "mock_msp_serial_platform.h"

#include "uart/serial_port.h"

#include <string.h>

/* The console fixtures link their USB transport as halConsole*; msp-only
 * fixtures do not, so the USB branch degrades to no transport there. */
extern int halConsoleRead(uint8_t *buf, int maxLen) __attribute__((weak));
extern int halConsoleWrite(const uint8_t *buf, int len) __attribute__((weak));
extern int halConsoleTryWrite(const uint8_t *buf, int len) __attribute__((weak));

#define MOCK_MSP_QUEUE_SIZE 512
#define MOCK_MSP_WRITE_SIZE 2048

static bool s_open[SERIAL_PORT_COUNT];
static uint8_t s_rx[SERIAL_PORT_COUNT][MOCK_MSP_QUEUE_SIZE];
static int s_rxLen[SERIAL_PORT_COUNT];
static int s_rxPos[SERIAL_PORT_COUNT];
static uint8_t s_tx[SERIAL_PORT_COUNT][MOCK_MSP_WRITE_SIZE];
static int s_txLen[SERIAL_PORT_COUNT];
static uint32_t s_tryWriteCount[SERIAL_PORT_COUNT];
static uint32_t s_writeCount[SERIAL_PORT_COUNT];
static bool s_failTryWrite;

void mockMspSerialReset(void)
{
    memset(s_open, 0, sizeof(s_open));
    memset(s_rxLen, 0, sizeof(s_rxLen));
    memset(s_rxPos, 0, sizeof(s_rxPos));
    memset(s_txLen, 0, sizeof(s_txLen));
    memset(s_tryWriteCount, 0, sizeof(s_tryWriteCount));
    memset(s_writeCount, 0, sizeof(s_writeCount));
    s_failTryWrite = false;
}

void mockMspSerialFeed(uint8_t identifier, const uint8_t *data, int len)
{
    if (identifier >= SERIAL_PORT_COUNT || data == NULL || len <= 0) {
        return;
    }
    for (int i = 0; i < len; ++i) {
        if (s_rxLen[identifier] >= MOCK_MSP_QUEUE_SIZE) {
            break;
        }
        s_rx[identifier][s_rxLen[identifier]++] = data[i];
    }
}

const uint8_t *mockMspSerialWritten(uint8_t identifier, int *len)
{
    if (identifier >= SERIAL_PORT_COUNT) {
        if (len != NULL) {
            *len = 0;
        }
        return NULL;
    }
    if (len != NULL) {
        *len = s_txLen[identifier];
    }
    return s_tx[identifier];
}

void mockMspSerialClearWritten(uint8_t identifier)
{
    if (identifier < SERIAL_PORT_COUNT) {
        s_txLen[identifier] = 0;
    }
}

uint32_t mockMspSerialTryWriteCount(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT ? s_tryWriteCount[identifier]
                                               : 0u;
}

uint32_t mockMspSerialWriteCount(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT ? s_writeCount[identifier] : 0u;
}

void mockMspSerialSetTryWriteFailure(bool fail)
{
    s_failTryWrite = fail;
}

bool mockMspSerialIsOpen(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT && s_open[identifier];
}

uint32_t halBleConnectionGeneration(void)
{
    return 0u;
}

bool serialPlatformOpen(uint8_t identifier, uint32_t baud,
                        const uartFrameFormat_t *frame, bool rxInvert,
                        bool txInvert, serialCommMode_t commMode, int *handle)
{
    (void)baud;
    (void)frame;
    (void)rxInvert;
    (void)txInvert;
    (void)commMode;
    if (handle == NULL) {
        return false;
    }
    if (identifier == SERIAL_PORT_USB) {
        *handle = (int)identifier;
        return true;
    }
    if (identifier >= SERIAL_PORT_COUNT) {
        return false;
    }
    s_open[identifier] = true;
    *handle = (int)identifier;
    return true;
}

void serialPlatformClose(uint8_t identifier, int handle)
{
    (void)handle;
    if (identifier == SERIAL_PORT_USB) {
        return;
    }
    if (identifier < SERIAL_PORT_COUNT) {
        s_open[identifier] = false;
    }
}

int serialPlatformRead(uint8_t identifier, int handle, uint8_t *buf,
                       int maxLen, int timeoutMs)
{
    (void)handle;
    (void)timeoutMs;
    if (identifier == SERIAL_PORT_USB) {
        return halConsoleRead != NULL ? halConsoleRead(buf, maxLen) : 0;
    }
    if (identifier >= SERIAL_PORT_COUNT || buf == NULL || maxLen <= 0 ||
        !s_open[identifier]) {
        return 0;
    }
    int available = s_rxLen[identifier] - s_rxPos[identifier];
    int count = available < maxLen ? available : maxLen;
    if (count <= 0) {
        return 0;
    }
    memcpy(buf, &s_rx[identifier][s_rxPos[identifier]], (size_t)count);
    s_rxPos[identifier] += count;
    if (s_rxPos[identifier] == s_rxLen[identifier]) {
        s_rxPos[identifier] = 0;
        s_rxLen[identifier] = 0;
    }
    return count;
}

int serialPlatformWrite(uint8_t identifier, int handle, const uint8_t *data,
                        int len)
{
    (void)handle;
    if (identifier == SERIAL_PORT_USB) {
        return halConsoleWrite != NULL ? halConsoleWrite(data, len) : 0;
    }
    if (identifier >= SERIAL_PORT_COUNT) {
        return 0;
    }
    s_writeCount[identifier]++;
    if (data == NULL || len <= 0 || !s_open[identifier]) {
        return 0;
    }
    if (s_txLen[identifier] + len > MOCK_MSP_WRITE_SIZE) {
        len = MOCK_MSP_WRITE_SIZE - s_txLen[identifier];
    }
    memcpy(&s_tx[identifier][s_txLen[identifier]], data, (size_t)len);
    s_txLen[identifier] += len;
    return len;
}

int serialPlatformTryWrite(uint8_t identifier, int handle, const uint8_t *data,
                           int len)
{
    (void)handle;
    if (identifier == SERIAL_PORT_USB) {
        return halConsoleTryWrite != NULL ? halConsoleTryWrite(data, len) : 0;
    }
    if (identifier >= SERIAL_PORT_COUNT) {
        return 0;
    }
    s_tryWriteCount[identifier]++;
    if (s_failTryWrite || data == NULL || len <= 0 || !s_open[identifier] ||
        s_txLen[identifier] + len > MOCK_MSP_WRITE_SIZE) {
        return 0;
    }
    memcpy(&s_tx[identifier][s_txLen[identifier]], data, (size_t)len);
    s_txLen[identifier] += len;
    return len;
}

uint32_t serialPlatformRxPending(uint8_t identifier, int handle)
{
    (void)handle;
    if (identifier == SERIAL_PORT_USB || identifier == SERIAL_PORT_BLE) {
        return 0u;
    }
    if (identifier >= SERIAL_PORT_COUNT || !s_open[identifier]) {
        return 0u;
    }
    int remaining = s_rxLen[identifier] - s_rxPos[identifier];
    return remaining > 0 ? (uint32_t)remaining : 0u;
}

bool serialPlatformTxIdle(uint8_t identifier, int handle)
{
    (void)handle;
    if (identifier == SERIAL_PORT_USB || identifier == SERIAL_PORT_BLE) {
        return true;
    }
    if (identifier >= SERIAL_PORT_COUNT || !s_open[identifier]) {
        return false;
    }
    return true;
}

bool serialPlatformSetBaudRate(uint8_t identifier, int handle, uint32_t baud)
{
    (void)handle;
    if (identifier == SERIAL_PORT_USB) {
        return baud != 0u;
    }
    if (identifier >= SERIAL_PORT_COUNT || !s_open[identifier] ||
        baud == 0u) {
        return false;
    }
    return true;
}
