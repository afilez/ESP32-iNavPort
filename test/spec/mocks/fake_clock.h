/*
 * T2 - deterministic fake clock for host tests.
 *
 * Linked into a test executable, fake_clock.c supplies the platform time and
 * periodic-timer symbols so modules under test use the fake clock without any
 * production change.  platformMillis(), platformMicros(), platformPeriodicStart()
 * and platformPeriodicStop() are compiled in when TEST_MODE is defined.
 * FAKE_CLOCK_EXTERNAL_PLATFORM additionally suppresses those four symbols for
 * tests that must provide their own platform wrappers while still sharing the
 * fake clock state.
 *
 * Time is one 64-bit microsecond accumulator.  fakeClockNowUs() exposes its
 * low 32 bits and wraps at 2^32 us (~71.6 min); fakeClockNowMs() derives from
 * the full accumulator, so the millisecond counter remains authoritative for
 * the full 2^32 ms span (~49.7 days).  There is a single global clock, matching
 * the platform contract; no per-instance API is provided.
 */

#pragma once

#include <stdint.h>

/* Set time to startMs, stop and unregister the periodic callback. */
void fakeClockReset(uint32_t startMs);

/* Add time modulo 2^32. No periodic callback runs. */
void fakeClockAdvanceMs(uint32_t ms);
void fakeClockAdvanceUs(uint32_t us);

/* Advance wall time without advancing the CPU cycle counter, modelling a task
 * blocked in a driver. Normal advances move both so CPU/blocked accounting
 * stays deterministic. */
void fakeClockAdvanceUsBlocked(uint32_t us);

uint32_t fakeClockNowMs(void);
uint32_t fakeClockNowUs(void);

/* Number of platformReboot() calls since fakeClockReset(). The host backend
 * records the request instead of exiting. */
uint32_t fakeClockRebootCount(void);

/*
 * Invoke the callback registered through platformPeriodicStart() `steps`
 * times, advancing by `stepUs` before each call.  steps <= 0, stepUs == 0,
 * no registered callback, or a callback that stopped the timer invokes
 * nothing further and moves no more time.
 */
void fakeClockRunPeriodic(int steps, uint32_t stepUs);
