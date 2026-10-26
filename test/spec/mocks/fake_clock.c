#include "fake_clock.h"

#include "platform.h"

#include <stdbool.h>
#include <stddef.h>

static uint64_t s_nowUsTotal;
static platformPeriodicFn s_periodicFn;
static void *s_periodicArg;
static bool s_periodicRunning;

void fakeClockReset(uint32_t startMs)
{
    s_nowUsTotal = (uint64_t)startMs * 1000ULL;
    s_periodicRunning = false;
    s_periodicFn = NULL;
    s_periodicArg = NULL;
}

void fakeClockAdvanceMs(uint32_t ms)
{
    s_nowUsTotal += (uint64_t)ms * 1000ULL;
}

void fakeClockAdvanceUs(uint32_t us)
{
    s_nowUsTotal += (uint64_t)us;
}

uint32_t fakeClockNowMs(void)
{
    return (uint32_t)(s_nowUsTotal / 1000ULL);
}

uint32_t fakeClockNowUs(void)
{
    return (uint32_t)s_nowUsTotal;
}

void fakeClockRunPeriodic(int steps, uint32_t stepUs)
{
    if (steps <= 0 || stepUs == 0U) {
        return;
    }

    for (int i = 0; i < steps; i++) {
        if (!s_periodicRunning || s_periodicFn == NULL) {
            return;
        }
        fakeClockAdvanceUs(stepUs);
        s_periodicFn(s_periodicArg);
    }
}

#if defined(TEST_MODE) && !defined(FAKE_CLOCK_EXTERNAL_PLATFORM)
uint32_t platformMillis(void)
{
    return fakeClockNowMs();
}

uint32_t platformMicros(void)
{
    return fakeClockNowUs();
}

bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg)
{
    if (hz == 0U || hz > PLATFORM_PERIODIC_MAX_HZ || fn == NULL ||
        s_periodicRunning) {
        return false;
    }
    s_periodicFn = fn;
    s_periodicArg = arg;
    s_periodicRunning = true;
    return true;
}

bool platformPeriodicStop(void)
{
    s_periodicRunning = false;
    s_periodicFn = NULL;
    s_periodicArg = NULL;
    return true;
}
#endif
