#pragma once

#include <stdbool.h>
#include <stdint.h>

bool lpMspInit(void);
void lpMspDeinit(void);
int  lpMspRead(uint8_t *buf, int maxLen, int timeoutMs);
