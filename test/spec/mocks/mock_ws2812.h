#pragma once

#include <stdbool.h>
#include <stdint.h>

void mockWs2812Reset(void);
void mockWs2812SetInitResult(bool result);
void mockWs2812SetWriteResult(bool result);

int mockWs2812InitCalls(void);
int mockWs2812WriteCalls(void);
int mockWs2812DeinitCalls(void);
uint8_t mockWs2812InitGpio(void);
void mockWs2812LastGrb(uint8_t grb[3]);
