/*
 * H3 - Cooperative rate scheduler.
 *
 * Owns a static table of periodic tasks and dispatches them from one platform
 * periodic callback. Deadlines are absolute monotonic microsecond values; a
 * late tick runs each due task at most once and advances the deadline past the
 * current time instead of replaying skipped slots.
 *
 * Contract: docs/fc/components/h3-scheduler.md sections 3-5.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SCHEDULER_MAX_TASKS 8U
#define SCHEDULER_MAX_HZ    1000U

typedef void (*schedulerTaskFn)(void *arg);

typedef struct {
    uint32_t runs;
    uint32_t overruns;
} schedulerTaskStats_t;

/* Read-only snapshot of one registered task for diagnostics. name points at
 * the registration string and stays valid for the scheduler's lifetime.
 * lastIntervalUs is the start-to-start gap of the two most recent runs and
 * lastRunUs is the execution time of the most recent run. Both are measured
 * with platformMicros(); interval is 0 before the first run. */
typedef struct {
    const char *name;
    uint32_t hz;
    uint32_t runs;
    uint32_t overruns;
    uint32_t lastIntervalUs;
    uint32_t lastRunUs;
} schedulerTaskInfo_t;

/* Register a periodic task before schedulerStart. hz is 1..SCHEDULER_MAX_HZ,
 * fn must not be NULL. Returns false for an invalid argument, a full table or
 * a scheduler that is already running. */
bool schedulerRegister(const char *name, uint32_t hz, schedulerTaskFn fn,
                       void *arg);

/* Start the single platform periodic callback at the highest registered rate.
 * Resets deadlines and counters to the current platformMicros() value. Returns
 * false when no task is registered, when already running or when the platform
 * timer cannot be created. A failed start leaves the scheduler stopped. */
bool schedulerStart(void);

/* Stop dispatching and stop the platform timer. Idempotent; safe to call from
 * a task callback. */
void schedulerStop(void);

/* True between a successful schedulerStart and schedulerStop. */
bool schedulerIsRunning(void);

/* Idle until schedulerStop. Periodic work runs in the platform callback. */
void schedulerRun(void);

/* Run every task whose deadline has been reached, at most once per task.
 * Called by the platform timer; exposed so host tests can drive a fake clock. */
void schedulerTick(void);

/* Number of registered tasks, in registration order. */
uint32_t schedulerTaskCount(void);

/* Copy counters for a registration index. Returns false for a NULL output or
 * an index outside [0, schedulerTaskCount()). */
bool schedulerGetTaskStats(uint32_t index, schedulerTaskStats_t *out);

/* Copy the diagnostic snapshot for a registration index. Returns false for a
 * NULL output or an index outside [0, schedulerTaskCount()). Does not change
 * scheduling state or counters. */
bool schedulerGetTaskInfo(uint32_t index, schedulerTaskInfo_t *out);

#ifdef TEST_MODE
/* Clear the task table and stop the scheduler. Test builds only. */
void schedulerTestReset(void);
#endif
