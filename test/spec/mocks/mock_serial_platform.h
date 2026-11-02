#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "uart/serial_port.h"

void mockSerialPlatformReset(void);
void mockSerialPlatformSetOpenFailure(bool fail);
bool mockSerialPlatformIsOpen(uint8_t identifier);
uint32_t mockSerialPlatformBaud(uint8_t identifier);
bool mockSerialPlatformRxInvert(uint8_t identifier);
uartFrameFormat_t mockSerialPlatformFrame(uint8_t identifier);
