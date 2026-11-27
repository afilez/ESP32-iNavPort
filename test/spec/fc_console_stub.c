#include "fc_console_stub.h"

#include "hal_console.h"
#include "platform.h"
#include "uart/uart_manager.h"

#include <string.h>

#define STUB_INPUT_MAX 131072
#define STUB_CAPTURE_MAX 131072
#define STUB_CYCLES_PER_US 160U

static uint8_t s_input[STUB_INPUT_MAX];
static int s_inputLen;
static int s_inputPos;
static uint8_t s_capture[STUB_CAPTURE_MAX];
static int s_captureLen;
static int s_writeLimit = -1;
static uint32_t s_resetReason;
static uint32_t s_millis;
static uint32_t s_rebootCount;

void fcConsoleStubReset(void)
{
    memset(s_input, 0, sizeof(s_input));
    s_inputLen = 0;
    s_inputPos = 0;
    memset(s_capture, 0, sizeof(s_capture));
    s_captureLen = 0;
    s_writeLimit = -1;
    s_resetReason = 0;
    s_millis = 0;
    s_rebootCount = 0;
}

uint32_t fcConsoleStubRebootCount(void)
{
    return s_rebootCount;
}

void fcConsoleStubFeed(const void *data, int len)
{
    if (data == NULL || len <= 0) {
        return;
    }
    if (len > STUB_INPUT_MAX - s_inputLen) {
        len = STUB_INPUT_MAX - s_inputLen;
    }
    memcpy(&s_input[s_inputLen], data, (size_t)len);
    s_inputLen += len;
}

const uint8_t *fcConsoleStubCapture(void)
{
    return s_capture;
}

int fcConsoleStubCaptureLen(void)
{
    return s_captureLen;
}

int fcConsoleStubPending(void)
{
    return s_inputLen - s_inputPos;
}

void fcConsoleStubSetWriteLimit(int limit)
{
    s_writeLimit = limit;
}

void fcConsoleStubClearCapture(void)
{
    memset(s_capture, 0, sizeof(s_capture));
    s_captureLen = 0;
}

void fcConsoleStubSetMillis(uint32_t ms)
{
    s_millis = ms;
}

void fcConsoleStubAdvanceMillis(uint32_t ms)
{
    s_millis += ms;
}

uint32_t platformMillis(void)
{
    return s_millis;
}

static uint32_t s_micros;
static uint32_t s_cycles;

void fcConsoleStubAdvanceMicros(uint32_t us)
{
    s_micros += us;
    s_cycles += us * STUB_CYCLES_PER_US;
}

uint32_t platformMicros(void)
{
    return s_micros;
}

uint32_t platformCpuCycles(void)
{
    return s_cycles;
}

uint32_t platformCpuCyclesPerUs(void)
{
    return STUB_CYCLES_PER_US;
}

bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg)
{
    (void)hz;
    (void)fn;
    (void)arg;
    return true;
}

bool platformPeriodicStop(void)
{
    return true;
}

bool platformPeriodicTaskInfo(uint32_t *stackFreeBytes, uint32_t *priority)
{
    (void)stackFreeBytes;
    (void)priority;
    return false;
}

void platformDelayMs(uint32_t ms)
{
    (void)ms;
}

void platformReboot(void)
{
    s_rebootCount++;
}

bool halConsoleInit(void)
{
    return true;
}

uint32_t halConsoleResetReason(void)
{
    return s_resetReason;
}

int halConsoleRead(uint8_t *buf, int maxLen)
{
    int available;
    int n;

    if (buf == NULL || maxLen <= 0) {
        return -1;
    }
    available = s_inputLen - s_inputPos;
    if (available <= 0) {
        return 0;
    }
    n = (available < maxLen) ? available : maxLen;
    memcpy(buf, &s_input[s_inputPos], (size_t)n);
    s_inputPos += n;
    return n;
}

int halConsoleWrite(const uint8_t *buf, int len)
{
    int space;

    if (buf == NULL || len <= 0) {
        return 0;
    }
    if (s_writeLimit >= 0 && len > s_writeLimit) {
        len = s_writeLimit;
    }
    space = STUB_CAPTURE_MAX - s_captureLen;
    if (len > space) {
        len = space;
    }
    if (len <= 0) {
        return 0;
    }
    memcpy(&s_capture[s_captureLen], buf, (size_t)len);
    s_captureLen += len;
    return len;
}

int halConsoleTryWrite(const uint8_t *buf, int len)
{
    int space;

    if (buf == NULL || len <= 0) {
        return 0;
    }
    /* Model the ring-buffer send: a frame that does not fit is not queued at
     * all, so the simulator reply is either complete or absent. */
    if (s_writeLimit >= 0 && len > s_writeLimit) {
        return 0;
    }
    space = STUB_CAPTURE_MAX - s_captureLen;
    if (len > space) {
        return 0;
    }
    memcpy(&s_capture[s_captureLen], buf, (size_t)len);
    s_captureLen += len;
    return len;
}

/* The console target links no platform UART manager, so the LP RX accessors
 * are satisfied here; no console fixture drives an LP RX ring. */
uint32_t uartPortRxBytes(uint8_t port)
{
    (void)port;
    return 0;
}

uint32_t uartPortRxDropped(uint8_t port)
{
    (void)port;
    return 0;
}
