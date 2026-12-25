#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Records what hw/hal_gpio_led.h received: the init pin/result and the last
 * level the platform accepted. A write can be marked as dropped so the
 * "failed backend operation is retried" path is testable. */

#define MOCK_GPIO_LED_PIN_NONE (-1000)

void mockGpioLedReset(void);
void mockGpioLedSetInitResult(bool result);
void mockGpioLedSetWritesAccepted(bool accepted);

int mockGpioLedInitCalls(void);
int mockGpioLedInitPin(void);
int mockGpioLedDeinitCalls(void);
int mockGpioLedWriteCalls(void);
bool mockGpioLedLevel(void);
