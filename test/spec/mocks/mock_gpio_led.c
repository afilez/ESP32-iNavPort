#include "mock_gpio_led.h"

#include "hal_gpio_led.h"

static bool s_initResult;
static bool s_writesAccepted;
static int s_initCalls;
static int s_initPin;
static int s_deinitCalls;
static int s_writeCalls;
static bool s_level;

void mockGpioLedReset(void)
{
    s_initResult = true;
    s_writesAccepted = true;
    s_initCalls = 0;
    s_initPin = MOCK_GPIO_LED_PIN_NONE;
    s_deinitCalls = 0;
    s_writeCalls = 0;
    s_level = false;
}

void mockGpioLedSetInitResult(bool result)
{
    s_initResult = result;
}

void mockGpioLedSetWritesAccepted(bool accepted)
{
    s_writesAccepted = accepted;
}

int mockGpioLedInitCalls(void)
{
    return s_initCalls;
}

int mockGpioLedInitPin(void)
{
    return s_initPin;
}

int mockGpioLedDeinitCalls(void)
{
    return s_deinitCalls;
}

int mockGpioLedWriteCalls(void)
{
    return s_writeCalls;
}

bool mockGpioLedLevel(void)
{
    return s_level;
}

bool halGpioLedInit(int8_t pin)
{
    s_initCalls++;
    s_initPin = pin;
    return s_initResult && pin >= 0;
}

void halGpioLedWrite(bool on)
{
    s_writeCalls++;
    if (s_writesAccepted) {
        s_level = on;
    }
}

void halGpioLedDeinit(void)
{
    s_deinitCalls++;
}
