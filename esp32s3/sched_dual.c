/*
 * ESP32-S3 dual-core scheduler.
 *
 * Implements the public scheduler.h API with two FreeRTOS shard tasks pinned to
 * core 0 and core 1 instead of one platform periodic callback. Task placement
 * follows docs/fc/s3-float-kernel-feasibility.md section 3.4: "control" runs on
 * core 1 with PID/mixer/output, every other registered task runs on core 0
 * with sensor sampling, attitude and protocol work.
 *
 * Deadline and counter semantics are copied from main/sched/scheduler.c so
 * schedulerGetTaskInfo() keeps the same field meanings. Each shard wakes at its
 * own maximum registered rate; a late tick runs a due task at most once and
 * advances its deadline by whole periods rather than replaying missed slots.
 *
 * Stats and last-run fields are updated and read under one shared spinlock.
 * The task callback itself always runs outside that lock.
 */
#include "sched/scheduler.h"

#include <stddef.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "platform.h"

#define SCHED_SHARD_COUNT     2U
#define SCHED_SHARD_STACK     8192U
#define SCHED_SHARD_PRIORITY  5U
#define SCHED_START_WAIT_MS   100U

typedef struct {
    const char *name;
    uint32_t hz;
    schedulerPriority_t priority;
    uint32_t periodUs;
    uint32_t nextUs;
    uint32_t lastStartUs;
    uint32_t lastIntervalUs;
    uint32_t lastRunUs;
    uint32_t loadBusyUs;
    uint16_t loadPermille;
    uint32_t loadWindowUs;
    schedulerTaskFn fn;
    void *arg;
    schedulerTaskStats_t stats;
    uint8_t core;
    bool inRun;
} schedulerTask_t;

static schedulerTask_t s_tasks[SCHEDULER_MAX_TASKS];
static uint32_t s_taskCount;
static volatile bool s_running;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_shardTask[SCHED_SHARD_COUNT];
static uint32_t s_shardHz[SCHED_SHARD_COUNT];
static uint32_t s_windowStartUs;
static uint32_t s_totalBusyUs;
static uint32_t s_systemLoadPercent;

static bool deadlineReached(uint32_t nowUs, uint32_t deadlineUs)
{
    return (int32_t)(nowUs - deadlineUs) >= 0;
}

static uint32_t ratioPermille(uint32_t busyUs, uint32_t elapsedUs)
{
    uint32_t permille;

    if (elapsedUs == 0U) {
        return 0U;
    }
    permille = (uint32_t)(((uint64_t)busyUs * 1000U) / elapsedUs);
    return permille > 1000U ? 1000U : permille;
}

/* Single-core accounting: both shards contribute their measured run time to
 * the same busy total. The existing CLI contract is a 0..100 percentage, so a
 * fully parallel dual-core workload is capped rather than reported above 100.
 * Called with s_lock held; only one shard closes a window. */
static void updateLoadWindowLocked(uint32_t nowUs)
{
    uint32_t elapsedUs = (uint32_t)(nowUs - s_windowStartUs);

    if (elapsedUs < SCHEDULER_LOAD_WINDOW_US) {
        return;
    }

    for (uint32_t i = 0U; i < s_taskCount; i++) {
        schedulerTask_t *task = &s_tasks[i];

        task->loadPermille =
            (uint16_t)ratioPermille(task->loadBusyUs, elapsedUs);
        task->loadWindowUs = elapsedUs;
        task->loadBusyUs = 0U;
    }

    s_systemLoadPercent =
        (uint32_t)(((uint64_t)s_totalBusyUs * 100U) / elapsedUs);
    if (s_systemLoadPercent > 100U) {
        s_systemLoadPercent = 100U;
    }
    s_totalBusyUs = 0U;
    s_windowStartUs = nowUs;
}

/* Same selection rule as selectNextTask() in main/sched/scheduler.c, applied to
 * the tasks pinned to one shard core. Called with s_lock held; inRun excludes a
 * task this shard is already executing. */
static schedulerTask_t *selectShardTask(uint8_t core, uint32_t nowUs,
                                        uint32_t ranMask)
{
    schedulerTask_t *best = NULL;
    schedulerTask_t *bestRealTime = NULL;
    uint32_t bestDynamicPriority = 0U;

    for (uint32_t i = 0U; i < s_taskCount; i++) {
        schedulerTask_t *task = &s_tasks[i];
        uint32_t age;
        uint32_t dynamicPriority;

        if (task->core != core || task->inRun ||
            (ranMask & (1U << i)) != 0U) {
            continue;
        }

        if (task->priority == SCHEDULER_PRIORITY_REALTIME) {
            if ((int32_t)(nowUs - task->nextUs) >= 0) {
                if (bestRealTime == NULL ||
                    (int32_t)(task->nextUs - bestRealTime->nextUs) < 0) {
                    bestRealTime = task;
                }
            }
            continue;
        }

        age = (uint32_t)(nowUs - task->lastStartUs) / task->periodUs;
        if (age == 0U) {
            continue;
        }
        dynamicPriority = 1U + (uint32_t)task->priority * age;
        if (dynamicPriority > bestDynamicPriority) {
            bestDynamicPriority = dynamicPriority;
            best = task;
        }
    }

    return bestRealTime != NULL ? bestRealTime : best;
}

/* Run the highest dynamic-priority due task assigned to `core`, repeat until no
 * task is due, bounded by the table size. ranMask keeps an overrun task from
 * being selected twice in one tick. The callback runs without the lock; only
 * the scheduling state and the stats/last-run fields are guarded. */
static void runShardTasks(uint8_t core)
{
    uint32_t ranMask = 0U;

    for (uint32_t i = 0U; i < s_taskCount; i++) {
        schedulerTask_t *task;
        uint32_t startUs;
        uint32_t endUs;

        if (!s_running) {
            return;
        }

        portENTER_CRITICAL(&s_lock);
        startUs = platformMicros();
        task = selectShardTask(core, startUs, ranMask);
        if (task != NULL) {
            task->inRun = true;
        }
        portEXIT_CRITICAL(&s_lock);

        if (task == NULL) {
            break;
        }
        ranMask |= 1U << (uint32_t)(task - s_tasks);

        task->fn(task->arg);
        endUs = platformMicros();

        portENTER_CRITICAL(&s_lock);
        task->lastIntervalUs = (uint32_t)(startUs - task->lastStartUs);
        task->lastStartUs = startUs;
        task->lastRunUs = (uint32_t)(endUs - startUs);
        task->loadBusyUs += task->lastRunUs;
        s_totalBusyUs += task->lastRunUs;
        task->stats.runs++;
        if (task->lastRunUs > task->periodUs) {
            task->stats.overruns++;
        }
        /* Anchor the next deadline to this run's actual start. Deriving it
         * from the old deadline preserves the shard-wake phase offset; when
         * that offset is a few hundred microseconds, every other 10 ms wake
         * sees the task as not-yet-due and control settles at 50 Hz. */
        task->nextUs = startUs + task->periodUs;
        while (deadlineReached(endUs, task->nextUs)) {
            task->nextUs += task->periodUs;
        }
        task->inRun = false;
        portEXIT_CRITICAL(&s_lock);
    }

    portENTER_CRITICAL(&s_lock);
    updateLoadWindowLocked(platformMicros());
    portEXIT_CRITICAL(&s_lock);
}

static void shardTask(void *arg)
{
    uint8_t core = (uint8_t)(uintptr_t)arg;
    uint32_t hz = s_shardHz[core];
    uint32_t ticks;
    TickType_t lastWake;

    ticks = (configTICK_RATE_HZ + hz / 2U) / hz;
    if (ticks == 0U) {
        ticks = 1U;
    }
    lastWake = xTaskGetTickCount();

    while (s_running) {
        runShardTasks(core);
        if (!s_running) {
            break;
        }
        vTaskDelayUntil(&lastWake, (TickType_t)ticks);
    }

    /* Publish the exit before self-deleting so a concurrent start can wait for
     * this handle to clear. Never delete our own handle from the outside. */
    portENTER_CRITICAL(&s_lock);
    if (s_shardTask[core] == xTaskGetCurrentTaskHandle()) {
        s_shardTask[core] = NULL;
    }
    portEXIT_CRITICAL(&s_lock);
    vTaskDelete(NULL);
}

/* Create one pinned shard task. The handle is published only while the
 * scheduler is still running: if a stop raced with creation, the new task sees
 * the cleared flag and exits without leaving a stale handle behind. */
static bool createShardTask(uint8_t core)
{
    TaskHandle_t handle = NULL;
    const char *name = (core == 0U) ? "sched_c0" : "sched_c1";

    if (xTaskCreatePinnedToCore(shardTask, name, SCHED_SHARD_STACK,
                                (void *)(uintptr_t)core, SCHED_SHARD_PRIORITY,
                                &handle, (BaseType_t)core) != pdPASS) {
        return false;
    }

    portENTER_CRITICAL(&s_lock);
    if (s_running) {
        s_shardTask[core] = handle;
    }
    portEXIT_CRITICAL(&s_lock);
    return true;
}

/* Wait briefly for previously stopped shard tasks to clear their handles.
 * Returns false if the caller is itself a shard task (it cannot exit while this
 * function runs) or if the timeout expires. */
static bool waitForShards(uint32_t timeoutMs)
{
    TaskHandle_t current = xTaskGetCurrentTaskHandle();
    TickType_t start = xTaskGetTickCount();
    TickType_t timeoutTicks = pdMS_TO_TICKS(timeoutMs);

    for (;;) {
        bool pending = false;

        portENTER_CRITICAL(&s_lock);
        for (uint32_t core = 0U; core < SCHED_SHARD_COUNT; core++) {
            TaskHandle_t handle = s_shardTask[core];

            if (handle == current) {
                portEXIT_CRITICAL(&s_lock);
                return false;
            }
            if (handle != NULL) {
                pending = true;
            }
        }
        portEXIT_CRITICAL(&s_lock);

        if (!pending) {
            return true;
        }
        if ((TickType_t)(xTaskGetTickCount() - start) >= timeoutTicks) {
            return false;
        }
        platformDelayMs(1U);
    }
}

bool schedulerRegister(const char *name, uint32_t hz, schedulerPriority_t priority,
                       schedulerTaskFn fn, void *arg)
{
    schedulerTask_t *task;

    if (hz == 0U || hz > SCHEDULER_MAX_HZ || fn == NULL || s_running ||
        priority > SCHEDULER_PRIORITY_REALTIME ||
        s_taskCount >= SCHEDULER_MAX_TASKS) {
        return false;
    }

    task = &s_tasks[s_taskCount];
    task->name = name;
    task->hz = hz;
    task->priority = priority;
    task->periodUs = 1000000U / hz;
    task->nextUs = 0U;
    task->lastStartUs = 0U;
    task->lastIntervalUs = 0U;
    task->lastRunUs = 0U;
    task->loadBusyUs = 0U;
    task->loadPermille = 0U;
    task->loadWindowUs = 0U;
    task->fn = fn;
    task->arg = arg;
    task->stats.runs = 0U;
    task->stats.overruns = 0U;
    task->core = (name != NULL && strcmp(name, "control") == 0) ? 1U : 0U;
    task->inRun = false;

    s_taskCount++;
    return true;
}

bool schedulerStart(void)
{
    bool hasTask[SCHED_SHARD_COUNT] = {false, false};
    uint32_t maxHz[SCHED_SHARD_COUNT] = {0U, 0U};
    uint32_t nowUs;

    if (s_running || s_taskCount == 0U) {
        return false;
    }
    if (!waitForShards(SCHED_START_WAIT_MS)) {
        return false;
    }

    nowUs = platformMicros();

    portENTER_CRITICAL(&s_lock);
    for (uint32_t i = 0U; i < s_taskCount; i++) {
        schedulerTask_t *task = &s_tasks[i];

        task->nextUs = nowUs + task->periodUs;
        task->lastStartUs = nowUs;
        task->lastIntervalUs = 0U;
        task->lastRunUs = 0U;
        task->loadBusyUs = 0U;
        task->loadPermille = 0U;
        task->loadWindowUs = 0U;
        task->inRun = false;
        task->stats.runs = 0U;
        task->stats.overruns = 0U;

        hasTask[task->core] = true;
        if (task->hz > maxHz[task->core]) {
            maxHz[task->core] = task->hz;
        }
    }
    for (uint32_t core = 0U; core < SCHED_SHARD_COUNT; core++) {
        s_shardHz[core] = maxHz[core];
    }
    s_windowStartUs = nowUs;
    s_totalBusyUs = 0U;
    s_systemLoadPercent = 0U;
    s_running = true;
    portEXIT_CRITICAL(&s_lock);

    for (uint32_t core = 0U; core < SCHED_SHARD_COUNT; core++) {
        if (hasTask[core] && !createShardTask((uint8_t)core)) {
            portENTER_CRITICAL(&s_lock);
            s_running = false;
            portEXIT_CRITICAL(&s_lock);
            return false;
        }
    }

    return true;
}

void schedulerStop(void)
{
    portENTER_CRITICAL(&s_lock);
    s_running = false;
    portEXIT_CRITICAL(&s_lock);
}

bool schedulerIsRunning(void)
{
    return s_running;
}

void schedulerRun(void)
{
    while (s_running) {
        platformDelayMs(1U);
    }
}

/* Compatibility entry point: dispatching both shards on the calling core keeps
 * the host-style "drive the scheduler manually" behaviour available. */
void schedulerTick(void)
{
    if (!s_running) {
        return;
    }
    runShardTasks(0U);
    runShardTasks(1U);
}

uint32_t schedulerTaskCount(void)
{
    return s_taskCount;
}

bool schedulerGetTaskStats(uint32_t index, schedulerTaskStats_t *out)
{
    if (out == NULL || index >= s_taskCount) {
        return false;
    }

    portENTER_CRITICAL(&s_lock);
    *out = s_tasks[index].stats;
    portEXIT_CRITICAL(&s_lock);
    return true;
}

bool schedulerGetTaskInfo(uint32_t index, schedulerTaskInfo_t *out)
{
    if (out == NULL || index >= s_taskCount) {
        return false;
    }

    portENTER_CRITICAL(&s_lock);
    out->name = s_tasks[index].name;
    out->hz = s_tasks[index].hz;
    out->priority = (uint8_t)s_tasks[index].priority;
    out->runs = s_tasks[index].stats.runs;
    out->overruns = s_tasks[index].stats.overruns;
    out->lastIntervalUs = s_tasks[index].lastIntervalUs;
    out->lastRunUs = s_tasks[index].lastRunUs;
    out->loadPermille = s_tasks[index].loadPermille;
    out->loadWindowUs = s_tasks[index].loadWindowUs;
    portEXIT_CRITICAL(&s_lock);
    return true;
}

uint32_t schedulerGetSystemLoadPercent(void)
{
    uint32_t percent;

    portENTER_CRITICAL(&s_lock);
    percent = s_systemLoadPercent;
    portEXIT_CRITICAL(&s_lock);
    return percent;
}
