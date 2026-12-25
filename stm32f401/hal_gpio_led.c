/*
 * STM32F401 plain GPIO LED placeholder.
 *
 * Not compiled: stm32f401/CMakeLists.txt lists its sources explicitly in
 * ALL_SRCS, and neither main/led/status_led.c nor this file is in that list.
 * It exists only so the shared hw/hal_gpio_led.h interface has a defined
 * backend if the STM32 build ever starts using the discrete status LED.
 */

#include "hal_gpio_led.h"

bool halGpioLedInit(int8_t pin)
{
    (void)pin;
    return false;
}

void halGpioLedWrite(bool on)
{
    (void)on;
}

void halGpioLedDeinit(void)
{
}
