#pragma once

#include <stdbool.h>
#include <stdint.h>

bool halConsoleInit(void);
int halConsoleRead(uint8_t *buf, int maxLen);
int halConsoleWrite(const uint8_t *buf, int len);
/*
 * All-or-nothing non-blocking write.  Returns len when the whole frame was
 * queued, 0 when it was not (TX ring full); it never returns a partial count
 * and never waits.  HIL replies use this path so a full USB ring cannot stall
 * the control slot.
 */
int halConsoleTryWrite(const uint8_t *buf, int len);
uint32_t halConsoleResetReason(void);
