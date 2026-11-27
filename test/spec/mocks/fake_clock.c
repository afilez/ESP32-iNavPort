#include "fake_clock.h"

#include "platform.h"

#include <stdbool.h>
#include <stddef.h>

#define FAKE_CLOCK_CYCLES_PER_US 160U

static uint64_t s_nowUsTotal;
static uint64_t s_cpuCycles;
static platformPeriodicFn s_periodicFn;
static void *s_periodicArg;
static bool s_periodicRunning;
static uint32_t s_rebootCount;

void fakeClockReset(uint32_t startMs)
{
    s_nowUsTotal = (uint64_t)startMs * 1000ULL;
    s_cpuCycles = (uint64_t)startMs * 1000ULL * FAKE_CLOCK_CYCLES_PER_US;
    s_periodicRunning = false;
    s_periodicFn = NULL;
    s_periodicArg = NULL;
    s_rebootCount = 0;
}

uint32_t fakeClockRebootCount(void)
{
    return s_rebootCount;
}

void fakeClockAdvanceMs(uint32_t ms)
{
    s_nowUsTotal += (uint64_t)ms * 1000ULL;
    s_cpuCycles += (uint64_t)ms * 1000ULL * FAKE_CLOCK_CYCLES_PER_US;
}

void fakeClockAdvanceUs(uint32_t us)
{
    s_nowUsTotal += (uint64_t)us;
    s_cpuCycles += (uint64_t)us * FAKE_CLOCK_CYCLES_PER_US;
}

void fakeClockAdvanceUsBlocked(uint32_t us)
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

uint32_t platformCpuCycles(void)
{
    return (uint32_t)s_cpuCycles;
}

uint32_t platformCpuCyclesPerUs(void)
{
    return FAKE_CLOCK_CYCLES_PER_US;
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

bool platformPeriodicTaskInfo(uint32_t *stackFreeBytes, uint32_t *priority)
{
    (void)stackFreeBytes;
    (void)priority;
    return false;
}

void platformReboot(void)
{
    s_rebootCount++;
}
#endif

#if defined(TEST_MODE)
/*
 * Host builds model platformDelayMs as clock advance so a driver's bounded
 * settle time is visible to the test and costs no wall time. Firmware links
 * the platform implementation instead.
 */
void platformDelayMs(uint32_t ms)
{
    fakeClockAdvanceMs(ms);
}
#endif
