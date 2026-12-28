#include "uart/serial_port.h"

#include <string.h>

static bool s_open[SERIAL_PORT_COUNT];
static uint32_t s_baud[SERIAL_PORT_COUNT];
static bool s_rxInvert[SERIAL_PORT_COUNT];
static serialCommMode_t s_commMode[SERIAL_PORT_COUNT];
static uartFrameFormat_t s_frame[SERIAL_PORT_COUNT];
static bool s_failOpen;
static uint32_t s_openCount[SERIAL_PORT_COUNT];
static uint32_t s_closeCount[SERIAL_PORT_COUNT];
static uint32_t s_openTotal;
static uint32_t s_closeTotal;
static uint32_t s_setBaudCount[SERIAL_PORT_COUNT];
static bool s_failSetBaud[SERIAL_PORT_COUNT];
static bool s_txIdle[SERIAL_PORT_COUNT];
static bool s_failTryWrite[SERIAL_PORT_COUNT];

#define MOCK_SERIAL_DATA_SIZE 1024

typedef struct {
    uint8_t rx[MOCK_SERIAL_DATA_SIZE];
    int rxHead;
    int rxTail;
    uint8_t tx[MOCK_SERIAL_DATA_SIZE];
    int txHead;
    int txTail;
} mockSerialData_t;

static mockSerialData_t s_data[SERIAL_PORT_COUNT];

static int queueCount(int head, int tail)
{
    return (tail + MOCK_SERIAL_DATA_SIZE - head) % MOCK_SERIAL_DATA_SIZE;
}

void mockSerialPlatformReset(void)
{
    memset(s_open, 0, sizeof(s_open));
    memset(s_baud, 0, sizeof(s_baud));
    memset(s_rxInvert, 0, sizeof(s_rxInvert));
    memset(s_commMode, 0, sizeof(s_commMode));
    memset(s_frame, 0, sizeof(s_frame));
    memset(s_data, 0, sizeof(s_data));
    s_failOpen = false;
    memset(s_openCount, 0, sizeof(s_openCount));
    memset(s_closeCount, 0, sizeof(s_closeCount));
    s_openTotal = 0u;
    s_closeTotal = 0u;
    memset(s_setBaudCount, 0, sizeof(s_setBaudCount));
    memset(s_failSetBaud, 0, sizeof(s_failSetBaud));
    for (uint8_t i = 0; i < SERIAL_PORT_COUNT; ++i) {
        s_txIdle[i] = true;
    }
    memset(s_failTryWrite, 0, sizeof(s_failTryWrite));
}

void mockSerialPlatformQueueRx(uint8_t identifier, const uint8_t *data,
                               int len)
{
    mockSerialData_t *port;

    if (identifier >= SERIAL_PORT_COUNT || data == NULL || len <= 0) {
        return;
    }
    port = &s_data[identifier];
    if (MOCK_SERIAL_DATA_SIZE - 1 - queueCount(port->rxHead, port->rxTail) <
        len) {
        return;
    }
    for (int i = 0; i < len; ++i) {
        port->rx[port->rxTail] = data[i];
        port->rxTail = (port->rxTail + 1) % MOCK_SERIAL_DATA_SIZE;
    }
}

int mockSerialPlatformTakeTx(uint8_t identifier, uint8_t *buf, int maxLen)
{
    mockSerialData_t *port;
    int available;
    int count;

    if (identifier >= SERIAL_PORT_COUNT || buf == NULL || maxLen <= 0) {
        return 0;
    }
    port = &s_data[identifier];
    available = queueCount(port->txHead, port->txTail);
    count = available < maxLen ? available : maxLen;
    for (int i = 0; i < count; ++i) {
        buf[i] = port->tx[port->txHead];
        port->txHead = (port->txHead + 1) % MOCK_SERIAL_DATA_SIZE;
    }
    return count;
}

int mockSerialPlatformTxPending(uint8_t identifier)
{
    if (identifier >= SERIAL_PORT_COUNT) {
        return 0;
    }
    return queueCount(s_data[identifier].txHead, s_data[identifier].txTail);
}

void mockSerialPlatformSetOpenFailure(bool fail)
{
    s_failOpen = fail;
}

bool mockSerialPlatformIsOpen(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT && s_open[identifier];
}

uint32_t mockSerialPlatformBaud(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT ? s_baud[identifier] : 0u;
}

bool mockSerialPlatformRxInvert(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT && s_rxInvert[identifier];
}

serialCommMode_t mockSerialPlatformCommMode(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT ? s_commMode[identifier]
                                               : SERIAL_COMM_FULL_DUPLEX;
}

uartFrameFormat_t mockSerialPlatformFrame(uint8_t identifier)
{
    uartFrameFormat_t empty = { 0, 0, 0 };

    return identifier < SERIAL_PORT_COUNT ? s_frame[identifier] : empty;
}

uint32_t mockSerialPlatformOpenCount(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT ? s_openCount[identifier] : 0u;
}

uint32_t mockSerialPlatformCloseCount(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT ? s_closeCount[identifier] : 0u;
}

uint32_t mockSerialPlatformOpenTotal(void)
{
    return s_openTotal;
}

uint32_t mockSerialPlatformCloseTotal(void)
{
    return s_closeTotal;
}

bool serialPlatformOpen(uint8_t identifier, uint32_t baud,
                        const uartFrameFormat_t *frame, bool rxInvert,
                        bool txInvert, serialCommMode_t commMode, int *handle)
{
    (void)txInvert;
    if (s_failOpen || identifier >= SERIAL_PORT_COUNT || handle == NULL ||
        frame == NULL) {
        return false;
    }
    s_open[identifier] = true;
    ++s_openCount[identifier];
    ++s_openTotal;
    s_baud[identifier] = baud;
    s_rxInvert[identifier] = rxInvert;
    s_commMode[identifier] = commMode;
    s_frame[identifier] = *frame;
    *handle = (int)identifier;
    return true;
}

void serialPlatformClose(uint8_t identifier, int handle)
{
    (void)handle;
    if (identifier < SERIAL_PORT_COUNT) {
        s_open[identifier] = false;
        ++s_closeCount[identifier];
        ++s_closeTotal;
    }
}


void mockSerialPlatformSetBaudFailure(uint8_t identifier, bool fail)
{
    if (identifier < SERIAL_PORT_COUNT) {
        s_failSetBaud[identifier] = fail;
    }
}

uint32_t mockSerialPlatformSetBaudCount(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT ? s_setBaudCount[identifier] : 0u;
}

void mockSerialPlatformSetTxIdle(uint8_t identifier, bool idle)
{
    if (identifier < SERIAL_PORT_COUNT) {
        s_txIdle[identifier] = idle;
    }
}

bool mockSerialPlatformIsTxIdle(uint8_t identifier)
{
    return identifier < SERIAL_PORT_COUNT && s_txIdle[identifier];
}

void mockSerialPlatformSetTryWriteFailure(uint8_t identifier, bool fail)
{
    if (identifier < SERIAL_PORT_COUNT) {
        s_failTryWrite[identifier] = fail;
    }
}

bool serialPlatformSetBaudRate(uint8_t identifier, int handle, uint32_t baud)
{
    (void)handle;
    if (identifier >= SERIAL_PORT_COUNT || !s_open[identifier] ||
        s_failSetBaud[identifier] || baud == 0u) {
        return false;
    }
    s_baud[identifier] = baud;
    ++s_setBaudCount[identifier];
    return true;
}

uint32_t serialPlatformRxPending(uint8_t identifier, int handle)
{
    (void)handle;
    if (identifier >= SERIAL_PORT_COUNT || !s_open[identifier]) {
        return 0u;
    }
    if (identifier == SERIAL_PORT_USB || identifier == SERIAL_PORT_BLE) {
        return 0u;
    }
    return (uint32_t)queueCount(s_data[identifier].rxHead,
                                s_data[identifier].rxTail);
}

bool serialPlatformTxIdle(uint8_t identifier, int handle)
{
    (void)handle;
    if (identifier >= SERIAL_PORT_COUNT || !s_open[identifier]) {
        return false;
    }
    if (identifier == SERIAL_PORT_USB || identifier == SERIAL_PORT_BLE) {
        return true;
    }
    return s_txIdle[identifier];
}

int serialPlatformRead(uint8_t identifier, int handle, uint8_t *buf,
                       int maxLen, int timeoutMs)
{
    mockSerialData_t *port;
    int available;
    int count;

    (void)handle;
    (void)timeoutMs;
    if (identifier >= SERIAL_PORT_COUNT || !s_open[identifier] ||
        buf == NULL || maxLen <= 0) {
        return 0;
    }
    port = &s_data[identifier];
    available = queueCount(port->rxHead, port->rxTail);
    count = available < maxLen ? available : maxLen;
    for (int i = 0; i < count; ++i) {
        buf[i] = port->rx[port->rxHead];
        port->rxHead = (port->rxHead + 1) % MOCK_SERIAL_DATA_SIZE;
    }
    return count;
}

int serialPlatformWrite(uint8_t identifier, int handle, const uint8_t *data,
                        int len)
{
    mockSerialData_t *port;

    (void)handle;
    if (identifier >= SERIAL_PORT_COUNT || !s_open[identifier] ||
        data == NULL || len <= 0) {
        return 0;
    }
    port = &s_data[identifier];
    if (MOCK_SERIAL_DATA_SIZE - 1 - queueCount(port->txHead, port->txTail) <
        len) {
        return 0;
    }
    for (int i = 0; i < len; ++i) {
        port->tx[port->txTail] = data[i];
        port->txTail = (port->txTail + 1) % MOCK_SERIAL_DATA_SIZE;
    }
    return len;
}

int serialPlatformTryWrite(uint8_t identifier, int handle, const uint8_t *data,
                           int len)
{
    mockSerialData_t *port;

    (void)handle;
    if (identifier >= SERIAL_PORT_COUNT || !s_open[identifier] ||
        data == NULL || len <= 0 || s_failTryWrite[identifier]) {
        return 0;
    }
    port = &s_data[identifier];
    if (MOCK_SERIAL_DATA_SIZE - 1 - queueCount(port->txHead, port->txTail) <
        len) {
        return 0;
    }
    for (int i = 0; i < len; ++i) {
        port->tx[port->txTail] = data[i];
        port->txTail = (port->txTail + 1) % MOCK_SERIAL_DATA_SIZE;
    }
    return len;
}
