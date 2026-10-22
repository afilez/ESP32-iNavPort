/*
 * Deterministic fake UART and clock.
 *
 * Allocation-free: both directions use fixed-size ring buffers per port.
 * A write copies the whole frame or nothing, so tests never observe a
 * partial frame on the TX side.
 */

#include "fake_uart.h"

#include "platform.h"
#include "uart/uart_manager.h"

#include <string.h>

#define FAKE_UART_BUF_SIZE 1024

typedef struct {
    uint8_t rx[FAKE_UART_BUF_SIZE];
    int rxHead;
    int rxTail;
    uint8_t tx[FAKE_UART_BUF_SIZE];
    int txHead;
    int txTail;
} fakePort_t;

static fakePort_t s_ports[FAKE_UART_PORT_COUNT];

static uint32_t s_nowMs;
static uint32_t s_nowUs;

static int queueCount(int head, int tail)
{
    return (tail + FAKE_UART_BUF_SIZE - head) % FAKE_UART_BUF_SIZE;
}

static int queueFree(int head, int tail)
{
    return FAKE_UART_BUF_SIZE - 1 - queueCount(head, tail);
}

static void queueClear(int *head, int *tail)
{
    *head = 0;
    *tail = 0;
}

void fakeUartReset(void)
{
    for (int port = 0; port < FAKE_UART_PORT_COUNT; port++) {
        fakePort_t *p = &s_ports[port];
        queueClear(&p->rxHead, &p->rxTail);
        queueClear(&p->txHead, &p->txTail);
    }
    s_nowMs = 0;
    s_nowUs = 0;
}

void fakeUartQueueRx(int port, const uint8_t *data, int len)
{
    if (port < 0 || port >= FAKE_UART_PORT_COUNT || data == NULL || len <= 0) {
        return;
    }

    fakePort_t *p = &s_ports[port];
    if (queueFree(p->rxHead, p->rxTail) < len) {
        return;
    }

    for (int i = 0; i < len; i++) {
        p->rx[p->rxTail] = data[i];
        p->rxTail = (p->rxTail + 1) % FAKE_UART_BUF_SIZE;
    }
}

int fakeUartTakeTx(int port, uint8_t *buf, int maxLen)
{
    if (port < 0 || port >= FAKE_UART_PORT_COUNT || buf == NULL || maxLen <= 0) {
        return 0;
    }

    fakePort_t *p = &s_ports[port];
    int available = queueCount(p->txHead, p->txTail);
    int count = available < maxLen ? available : maxLen;

    for (int i = 0; i < count; i++) {
        buf[i] = p->tx[p->txHead];
        p->txHead = (p->txHead + 1) % FAKE_UART_BUF_SIZE;
    }
    return count;
}

int fakeUartTxPending(int port)
{
    if (port < 0 || port >= FAKE_UART_PORT_COUNT) {
        return 0;
    }
    return queueCount(s_ports[port].txHead, s_ports[port].txTail);
}

void fakeClockSetMs(uint32_t ms)
{
    s_nowMs = ms;
}

void fakeClockSetUs(uint32_t us)
{
    s_nowUs = us;
}

uint32_t fakeClockGetMs(void)
{
    return s_nowMs;
}

uint32_t fakeClockGetUs(void)
{
    return s_nowUs;
}

uint32_t platformMillis(void)
{
    return s_nowMs;
}

uint32_t platformMicros(void)
{
    return s_nowUs;
}

int uartWriteIBUSPort(int port, const uint8_t *data, int len)
{
    if (port < 0 || port >= FAKE_UART_PORT_COUNT || data == NULL || len <= 0) {
        return 0;
    }

    fakePort_t *p = &s_ports[port];
    if (queueFree(p->txHead, p->txTail) < len) {
        return 0;
    }

    for (int i = 0; i < len; i++) {
        p->tx[p->txTail] = data[i];
        p->txTail = (p->txTail + 1) % FAKE_UART_BUF_SIZE;
    }
    return len;
}

int uartReadIBUSPort(int port, uint8_t *buf, int maxLen, int timeoutMs)
{
    (void)timeoutMs;

    if (port < 0 || port >= FAKE_UART_PORT_COUNT || buf == NULL || maxLen <= 0) {
        return 0;
    }

    fakePort_t *p = &s_ports[port];
    int available = queueCount(p->rxHead, p->rxTail);
    int count = available < maxLen ? available : maxLen;

    for (int i = 0; i < count; i++) {
        buf[i] = p->rx[p->rxHead];
        p->rxHead = (p->rxHead + 1) % FAKE_UART_BUF_SIZE;
    }
    return count;
}
