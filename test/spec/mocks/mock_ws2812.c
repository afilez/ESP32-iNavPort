#include "mock_ws2812.h"

#include "hal_ws2812.h"

static int s_initCalls;
static int s_writeCalls;
static int s_deinitCalls;
static bool s_initResult;
static bool s_writeResult;
static uint8_t s_initGpio;
static uint8_t s_lastGrb[3];

void mockWs2812Reset(void)
{
    s_initCalls = 0;
    s_writeCalls = 0;
    s_deinitCalls = 0;
    s_initResult = true;
    s_writeResult = true;
    s_initGpio = 0xFF;
    s_lastGrb[0] = 0;
    s_lastGrb[1] = 0;
    s_lastGrb[2] = 0;
}

void mockWs2812SetInitResult(bool result)
{
    s_initResult = result;
}

void mockWs2812SetWriteResult(bool result)
{
    s_writeResult = result;
}

int mockWs2812InitCalls(void)
{
    return s_initCalls;
}

int mockWs2812WriteCalls(void)
{
    return s_writeCalls;
}

int mockWs2812DeinitCalls(void)
{
    return s_deinitCalls;
}

uint8_t mockWs2812InitGpio(void)
{
    return s_initGpio;
}

void mockWs2812LastGrb(uint8_t grb[3])
{
    grb[0] = s_lastGrb[0];
    grb[1] = s_lastGrb[1];
    grb[2] = s_lastGrb[2];
}

bool halWs2812Init(uint8_t gpio)
{
    s_initCalls++;
    s_initGpio = gpio;
    return s_initResult;
}

bool halWs2812WriteGrb(uint8_t r, uint8_t g, uint8_t b)
{
    s_writeCalls++;
    s_lastGrb[0] = r;
    s_lastGrb[1] = g;
    s_lastGrb[2] = b;
    return s_writeResult;
}

void halWs2812Deinit(void)
{
    s_deinitCalls++;
}
