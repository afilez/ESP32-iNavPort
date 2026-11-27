/*
 * H3 - Cooperative rate scheduler implementation.
 *
 * One platform periodic callback drives the whole table. Each task keeps an
 * absolute microsecond deadline; after a run the deadline is advanced by whole
 * periods until it is past the current time, so a late tick never replays
 * missed slots in a burst and the phase does not drift.
 *
 * CPU load: iNav accumulates the waiting-task count into
 * averageSystemLoadPercent over a window (scheduler.c:40,120-128) and
 * fc_msp.c:452/:472 publishes it. This scheduler never queues work, so the
 * equivalent is measured CPU time over elapsed time. Phase 0
 * (docs/fc/performance-remediation-plan.md) adds platformCpuCycles(): every
 * run accumulates the raw cycle delta without dividing in the tick, and
 * SCHEDULER_LOAD_WINDOW_US converts the sum to cpuUs once per window. Wall
 * time still drives lastRunUs/overruns; blockedUs is the wall time a task
 * spent outside the CPU.
 */
#include "scheduler.h"

#include <stddef.h>
#include <string.h>

#include "platform.h"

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
    uint32_t loadCpuCycles;
    uint32_t cpuUs;
    uint32_t blockedUs;
    uint16_t loadPermille;
    uint32_t loadWindowUs;
    schedulerTaskFn fn;
    void *arg;
    schedulerTaskStats_t stats;
} schedulerTask_t;

static schedulerTask_t s_tasks[SCHEDULER_MAX_TASKS];
static uint32_t s_taskCount;
static volatile bool s_running;
static uint32_t s_windowStartUs;
static uint32_t s_totalCpuCycles;
static uint32_t s_cyclesPerUs;
static uint32_t s_systemLoadPercent;

static bool deadlineReached(uint32_t nowUs, uint32_t deadlineUs)
{
    return (int32_t)(nowUs - deadlineUs) >= 0;
}

static FC_HOT_CODE void schedulerTickCallback(void *arg)
{
    (void)arg;
    schedulerTick();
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

/* Close the load window when it is full. Called once per tick, but the cycle
 * conversion, the division and the per-task update run only at the window
 * boundary. The unsigned difference keeps the comparison valid across the
 * uint32 wrap of platformMicros(). Wall busy time is split into CPU cycles
 * (converted here, never in the tick) and the blocked remainder. */
static void updateLoadWindow(uint32_t nowUs)
{
    uint32_t elapsedUs = (uint32_t)(nowUs - s_windowStartUs);
    uint32_t cyclesPerUs = s_cyclesPerUs != 0U ? s_cyclesPerUs : 1U;

    if (elapsedUs < SCHEDULER_LOAD_WINDOW_US) {
        return;
    }

    for (uint32_t i = 0U; i < s_taskCount; i++) {
        schedulerTask_t *task = &s_tasks[i];
        uint32_t wallUs = task->loadBusyUs;

        task->cpuUs = task->loadCpuCycles / cyclesPerUs;
        task->blockedUs = wallUs >= task->cpuUs ? wallUs - task->cpuUs : 0U;
        task->loadPermille = (uint16_t)ratioPermille(task->cpuUs, elapsedUs);
        task->loadWindowUs = elapsedUs;
        task->loadCpuCycles = 0U;
        task->loadBusyUs = 0U;
    }

    s_systemLoadPercent = (uint32_t)(((uint64_t)(s_totalCpuCycles / cyclesPerUs) *
                                      100U) / elapsedUs);
    if (s_systemLoadPercent > 100U) {
        s_systemLoadPercent = 100U;
    }
    s_totalCpuCycles = 0U;
    s_windowStartUs = nowUs;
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
    task->loadCpuCycles = 0U;
    task->cpuUs = 0U;
    task->blockedUs = 0U;
    task->loadPermille = 0U;
    task->loadWindowUs = 0U;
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
        s_tasks[i].loadBusyUs = 0U;
        s_tasks[i].loadCpuCycles = 0U;
        s_tasks[i].cpuUs = 0U;
        s_tasks[i].blockedUs = 0U;
        s_tasks[i].loadPermille = 0U;
        s_tasks[i].loadWindowUs = 0U;
        memset(&s_tasks[i].stats, 0, sizeof(s_tasks[i].stats));
    }
    s_windowStartUs = nowUs;
    s_totalCpuCycles = 0U;
    s_cyclesPerUs = platformCpuCyclesPerUs();
    s_systemLoadPercent = 0U;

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

/* iNav scheduler.c:208-265 selects one task per scheduler() call: an overdue
 * REALTIME task is forced, otherwise the highest dynamic priority wins, where
 * dynamicPriority = 1 + staticPriority * taskAgeCycles. iNav's RT branch
 * overwrites selectedTask for every overdue RT task, so its loop ends up
 * keeping the last one; this tree chooses the earliest deadline instead, which
 * is deterministic and independent of registration order. */
static FC_HOT_CODE schedulerTask_t *selectNextTask(uint32_t nowUs, uint32_t ranMask)
{
    schedulerTask_t *best = NULL;
    schedulerTask_t *bestRealTime = NULL;
    uint32_t bestDynamicPriority = 0U;

    for (uint32_t i = 0U; i < s_taskCount; i++) {
        schedulerTask_t *task = &s_tasks[i];
        uint32_t age;
        uint32_t dynamicPriority;

        if ((ranMask & (1U << i)) != 0U) {
            continue;
        }

        if (task->priority == SCHEDULER_PRIORITY_REALTIME) {
            if ((int32_t)(nowUs - task->nextUs) > 0) {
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

FC_HOT_CODE void schedulerTick(void)
{
    if (!s_running) {
        return;
    }

    /* Bound the dispatch loop by the table size and exclude tasks that already
     * ran in this tick: with age-based candidacy an overrun task can stay due. */
    uint32_t ranMask = 0U;

    for (uint32_t i = 0U; i < s_taskCount; i++) {
        uint32_t startUs = platformMicros();
        uint32_t startCycles = platformCpuCycles();
        schedulerTask_t *task = selectNextTask(startUs, ranMask);
        uint32_t endUs;
        uint32_t endCycles;
        uint32_t deltaCycles;

        if (task == NULL) {
            break;
        }
        ranMask |= 1U << (uint32_t)(task - s_tasks);

        task->fn(task->arg);
        endUs = platformMicros();
        endCycles = platformCpuCycles();
        deltaCycles = (uint32_t)(endCycles - startCycles);

        task->lastIntervalUs = (uint32_t)(startUs - task->lastStartUs);
        task->lastStartUs = startUs;
        task->lastRunUs = (uint32_t)(endUs - startUs);
        task->loadBusyUs += task->lastRunUs;
        task->loadCpuCycles += deltaCycles;
        s_totalCpuCycles += deltaCycles;
        task->stats.runs++;
        if (task->lastRunUs > task->periodUs) {
            task->stats.overruns++;
        }

        do {
            task->nextUs += task->periodUs;
        } while (deadlineReached(endUs, task->nextUs));
    }

    updateLoadWindow(platformMicros());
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
    out->priority = (uint8_t)s_tasks[index].priority;
    out->runs = s_tasks[index].stats.runs;
    out->overruns = s_tasks[index].stats.overruns;
    out->lastIntervalUs = s_tasks[index].lastIntervalUs;
    out->lastRunUs = s_tasks[index].lastRunUs;
    out->loadPermille = s_tasks[index].loadPermille;
    out->loadWindowUs = s_tasks[index].loadWindowUs;
    out->cpuUs = s_tasks[index].cpuUs;
    out->blockedUs = s_tasks[index].blockedUs;
    return true;
}

uint32_t schedulerGetSystemLoadPercent(void)
{
    return s_systemLoadPercent;
}

#ifdef TEST_MODE
void schedulerTestReset(void)
{
    schedulerStop();
    memset(s_tasks, 0, sizeof(s_tasks));
    s_taskCount = 0U;
    s_windowStartUs = 0U;
    s_totalCpuCycles = 0U;
    s_cyclesPerUs = 0U;
    s_systemLoadPercent = 0U;
}
#endif
