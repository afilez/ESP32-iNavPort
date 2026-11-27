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

/* iNav's task table has more than eight entries; this tree adds SERIAL, NAV,
 * the optional RX-IBUS poll, the optional IBUS master and the SERVO-TRIM
 * service to the original six, which reaches twelve with both IBUS tasks
 * present. */
#define SCHEDULER_MAX_TASKS 12U
#define SCHEDULER_MAX_HZ    1000U

/* Length of the CPU-load averaging window. iNav keeps averageSystemLoadPercent
 * over a sample window (scheduler.c:40,120-128); this scheduler is
 * deadline-driven and has no waiting-task queue, so busy/elapsed over the same
 * window is the equivalent metric. The CLI column label tracks this value. */
#define SCHEDULER_LOAD_WINDOW_US 1000000U

typedef void (*schedulerTaskFn)(void *arg);

/* Static task priority, matching iNav scheduler/scheduler.h:22-30. The dynamic
 * priority is 1 + staticPriority * age for time-driven tasks; REALTIME is
 * forced as soon as its deadline is overdue. */
typedef enum {
    SCHEDULER_PRIORITY_IDLE = 0,
    SCHEDULER_PRIORITY_LOW = 1,
    SCHEDULER_PRIORITY_MEDIUM = 3,
    SCHEDULER_PRIORITY_MEDIUM_HIGH = 4,
    SCHEDULER_PRIORITY_HIGH = 5,
    SCHEDULER_PRIORITY_REALTIME = 18
} schedulerPriority_t;

typedef struct {
    uint32_t runs;
    uint32_t overruns;
} schedulerTaskStats_t;

/* Read-only snapshot of one registered task for diagnostics. name points at
 * the registration string and stays valid for the scheduler's lifetime.
 * lastIntervalUs is the start-to-start gap of the two most recent runs and
 * lastRunUs is the execution time of the most recent run. Both are measured
 * with platformMicros(); interval is 0 before the first run.
 * cpuUs and blockedUs split the task's wall time in the last completed load
 * window (Phase 0, docs/fc/performance-remediation-plan.md): cpuUs is the
 * platform cycle delta converted to microseconds, blockedUs is the remainder
 * of the task's wall busy time, and cpuUs + blockedUs is that wall time.
 * loadPermille is the task's CPU share of the window (0..1000) and
 * loadWindowUs is that window's measured length; both are 0 before the first
 * window closes. */
typedef struct {
    const char *name;
    uint32_t hz;
    uint8_t priority;
    uint32_t runs;
    uint32_t overruns;
    uint32_t lastIntervalUs;
    uint32_t lastRunUs;
    uint16_t loadPermille;
    uint32_t loadWindowUs;
    uint32_t cpuUs;
    uint32_t blockedUs;
} schedulerTaskInfo_t;

/* Register a periodic task before schedulerStart. hz is 1..SCHEDULER_MAX_HZ,
 * priority is at most SCHEDULER_PRIORITY_REALTIME, fn must not be NULL. Returns
 * false for an invalid argument, a full table or a scheduler that is already
 * running. */
bool schedulerRegister(const char *name, uint32_t hz, schedulerPriority_t priority,
                       schedulerTaskFn fn, void *arg);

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

/* Busy percentage (0..100) of the last completed SCHEDULER_LOAD_WINDOW_US
 * window, summed over all tasks. Returns 0 until the first window closes. */
uint32_t schedulerGetSystemLoadPercent(void);

#ifdef TEST_MODE
/* Clear the task table and stop the scheduler. Test builds only. */
void schedulerTestReset(void);
#endif
