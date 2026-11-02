#include "mock_ws2812.h"

#include <stddef.h>

#include "hal_ws2812.h"

#define MOCK_WS2812_MAX_PIXELS 128

static int s_initCalls;
static int s_writeCalls;
static int s_deinitCalls;
static int s_frameCalls;
static bool s_initResult;
static bool s_writeResult;
static bool s_frameResult;
static uint8_t s_initGpio;
static uint8_t s_lastGrb[3];
static uint16_t s_frameCount;
static uint8_t s_frame[MOCK_WS2812_MAX_PIXELS * 3u];
static bool s_frameReset;

void mockWs2812Reset(void)
{
    s_initCalls = 0;
    s_writeCalls = 0;
    s_deinitCalls = 0;
    s_frameCalls = 0;
    s_initResult = true;
    s_writeResult = true;
    s_frameResult = true;
    s_initGpio = 0xFF;
    s_lastGrb[0] = 0;
    s_lastGrb[1] = 0;
    s_lastGrb[2] = 0;
    s_frameCount = 0;
    s_frameReset = false;
    for (uint32_t i = 0; i < sizeof(s_frame); i++) {
        s_frame[i] = 0;
    }
}

void mockWs2812SetInitResult(bool result)
{
    s_initResult = result;
}

void mockWs2812SetWriteResult(bool result)
{
    s_writeResult = result;
}

void mockWs2812SetFrameResult(bool result)
{
    s_frameResult = result;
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

int mockWs2812FrameCalls(void)
{
    return s_frameCalls;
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

uint16_t mockWs2812FrameCount(void)
{
    return s_frameCount;
}

bool mockWs2812FramePixel(uint16_t index, uint8_t grb[3])
{
    if (index >= s_frameCount) {
        return false;
    }

    grb[0] = s_frame[index * 3u];
    grb[1] = s_frame[index * 3u + 1u];
    grb[2] = s_frame[index * 3u + 2u];
    return true;
}

bool mockWs2812LastFrameReset(void)
{
    return s_frameReset;
}

bool halWs2812Init(uint8_t gpio)
{
    s_initCalls++;
    s_initGpio = gpio;
    return s_initResult;
}

bool halWs2812WriteFrame(const uint8_t *grb, uint16_t count)
{
    s_frameCalls++;

    if (grb == NULL || count == 0u || count > MOCK_WS2812_MAX_PIXELS) {
        s_frameCount = 0;
        s_frameReset = false;
        return false;
    }

    s_frameCount = count;
    for (uint32_t i = 0; i < (uint32_t)count * 3u; i++) {
        s_frame[i] = grb[i];
    }
    s_frameReset = s_frameResult;
    return s_frameResult;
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
