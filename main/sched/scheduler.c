/*
 * H3 - Cooperative rate scheduler implementation.
 *
 * One platform periodic callback drives the whole table. Each task keeps an
 * absolute microsecond deadline; after a run the deadline is advanced by whole
 * periods until it is past the current time, so a late tick never replays
 * missed slots in a burst and the phase does not drift.
 */
#include "scheduler.h"

#include <stddef.h>
#include <string.h>

#include "platform.h"

typedef struct {
    const char *name;
    uint32_t hz;
    uint32_t periodUs;
    uint32_t nextUs;
    uint32_t lastStartUs;
    uint32_t lastIntervalUs;
    uint32_t lastRunUs;
    schedulerTaskFn fn;
    void *arg;
    schedulerTaskStats_t stats;
} schedulerTask_t;

static schedulerTask_t s_tasks[SCHEDULER_MAX_TASKS];
static uint32_t s_taskCount;
static volatile bool s_running;

static bool deadlineReached(uint32_t nowUs, uint32_t deadlineUs)
{
    return (int32_t)(nowUs - deadlineUs) >= 0;
}

static void schedulerTickCallback(void *arg)
{
    (void)arg;
    schedulerTick();
}

bool schedulerRegister(const char *name, uint32_t hz, schedulerTaskFn fn,
                       void *arg)
{
    schedulerTask_t *task;

    if (hz == 0U || hz > SCHEDULER_MAX_HZ || fn == NULL || s_running ||
        s_taskCount >= SCHEDULER_MAX_TASKS) {
        return false;
    }

    task = &s_tasks[s_taskCount];
    task->name = name;
    task->hz = hz;
    task->periodUs = 1000000U / hz;
    task->nextUs = 0U;
    task->lastStartUs = 0U;
    task->lastIntervalUs = 0U;
    task->lastRunUs = 0U;
    task->fn = fn;
    task->arg = arg;
    memset(&task->stats, 0, sizeof(task->stats));

    s_taskCount++;
    return true;
}

bool schedulerStart(void)
{
    uint32_t baseHz = 0U;
    uint32_t nowUs;

    if (s_running || s_taskCount == 0U) {
        return false;
    }

    for (uint32_t i = 0U; i < s_taskCount; i++) {
        if (s_tasks[i].hz > baseHz) {
            baseHz = s_tasks[i].hz;
        }
    }

    nowUs = platformMicros();
    for (uint32_t i = 0U; i < s_taskCount; i++) {
        s_tasks[i].nextUs = nowUs + s_tasks[i].periodUs;
        s_tasks[i].lastStartUs = nowUs;
        s_tasks[i].lastIntervalUs = 0U;
        s_tasks[i].lastRunUs = 0U;
        memset(&s_tasks[i].stats, 0, sizeof(s_tasks[i].stats));
    }

    s_running = true;
    if (!platformPeriodicStart(baseHz, schedulerTickCallback, NULL)) {
        s_running = false;
        return false;
    }
    return true;
}

void schedulerStop(void)
{
    s_running = false;
    (void)platformPeriodicStop();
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

void schedulerTick(void)
{
    if (!s_running) {
        return;
    }

    for (uint32_t i = 0U; i < s_taskCount; i++) {
        schedulerTask_t *task = &s_tasks[i];
        uint32_t startUs = platformMicros();
        uint32_t endUs;

        if (!deadlineReached(startUs, task->nextUs)) {
            continue;
        }

        task->fn(task->arg);
        endUs = platformMicros();

        task->lastIntervalUs = (uint32_t)(startUs - task->lastStartUs);
        task->lastStartUs = startUs;
        task->lastRunUs = (uint32_t)(endUs - startUs);
        task->stats.runs++;
        if (task->lastRunUs > task->periodUs) {
            task->stats.overruns++;
        }

        do {
            task->nextUs += task->periodUs;
        } while (deadlineReached(endUs, task->nextUs));
    }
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
    *out = s_tasks[index].stats;
    return true;
}

bool schedulerGetTaskInfo(uint32_t index, schedulerTaskInfo_t *out)
{
    if (out == NULL || index >= s_taskCount) {
        return false;
    }
    out->name = s_tasks[index].name;
    out->hz = s_tasks[index].hz;
    out->runs = s_tasks[index].stats.runs;
    out->overruns = s_tasks[index].stats.overruns;
    out->lastIntervalUs = s_tasks[index].lastIntervalUs;
    out->lastRunUs = s_tasks[index].lastRunUs;
    return true;
}

#ifdef TEST_MODE
void schedulerTestReset(void)
{
    schedulerStop();
    memset(s_tasks, 0, sizeof(s_tasks));
    s_taskCount = 0U;
}
#endif
