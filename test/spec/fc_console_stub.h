#pragma once

#include <stdint.h>

void fcConsoleStubReset(void);
void fcConsoleStubFeed(const void *data, int len);
const uint8_t *fcConsoleStubCapture(void);
int fcConsoleStubCaptureLen(void);
int fcConsoleStubPending(void);
void fcConsoleStubSetWriteLimit(int limit);
void fcConsoleStubClearCapture(void);
void fcConsoleStubSetMillis(uint32_t ms);
void fcConsoleStubAdvanceMillis(uint32_t ms);

/* Number of platformReboot() calls since fcConsoleStubReset(). The host
 * backend records the request instead of exiting. */
uint32_t fcConsoleStubRebootCount(void);
