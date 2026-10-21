#pragma once

#include <stdbool.h>
#include <stdint.h>

bool pwmOutputInit(void);
void pwmOutputSetAllUs(uint16_t pulseUs);
void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs);
void pwmOutputDeinit(void);
