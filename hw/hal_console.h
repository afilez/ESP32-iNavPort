#pragma once

#include <stdbool.h>
#include <stdint.h>

bool halConsoleInit(void);
int halConsoleRead(uint8_t *buf, int maxLen);
int halConsoleWrite(const uint8_t *buf, int len);
uint32_t halConsoleResetReason(void);
