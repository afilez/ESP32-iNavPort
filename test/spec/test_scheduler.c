/*
 * H3 - Scheduler host tests.
 *
 * Contract: docs/fc/components/h3-scheduler.md section 7. Time is a fake
 * microsecond counter; the fake platform timer only records the callback so
 * each test can dispatch it explicitly.
 */
#include "unity.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "platform.h"
#include "sched/scheduler.h"

#define TEST_CYCLES_PER_US 160U

static uint32_t s_nowUs;
static uint32_t s_nowCycles;
static platformPeriodicFn s_periodicFn;
static void *s_periodicArg;
static uint32_t s_periodicHz;
static bool s_periodicRunning;
static bool s_failStart;
static uint32_t s_startCalls;
static uint32_t s_stopCalls;

static uint32_t s_count500;
static uint32_t s_count100;
static uint32_t s_count10;
static uint32_t s_burnUs;
static uint32_t s_taskWallUs;
static uint32_t s_taskCpuUs;
static char s_order[8];
static uint32_t s_orderCount;

uint32_t platformMicros(void)
{
    return s_nowUs;
}

uint32_t platformMillis(void)
{
    return s_nowUs / 1000U;
}

uint32_t platformCpuCycles(void)
{
    return s_nowCycles;
}

uint32_t platformCpuCyclesPerUs(void)
{
    return TEST_CYCLES_PER_US;
}

void platformInit(void)
{
}

void platformDelayMs(uint32_t ms)
{
    s_nowUs += ms * 1000U;
}

bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg)
{
    if (hz == 0U || hz > PLATFORM_PERIODIC_MAX_HZ || fn == NULL ||
        s_periodicRunning || s_failStart) {
        return false;
    }
    s_periodicHz = hz;
    s_periodicFn = fn;
    s_periodicArg = arg;
    s_periodicRunning = true;
    s_startCalls++;
    return true;
}

bool platformPeriodicStop(void)
{
    s_periodicRunning = false;
    s_periodicFn = NULL;
    s_periodicArg = NULL;
    s_stopCalls++;
    return true;
}

static void countTask(void *arg)
{
    uint32_t *counter = (uint32_t *)arg;

    (*counter)++;
}

static void slowTask(void *arg)
{
    countTask(arg);
    s_nowUs += 3000U;
    s_nowCycles += 3000U * TEST_CYCLES_PER_US;
}

/* Consumes s_burnUs of the fake clock as CPU time so load assertions use
 * exact numbers. */
static void burnTask(void *arg)
{
    countTask(arg);
    s_nowUs += s_burnUs;
    s_nowCycles += s_burnUs * TEST_CYCLES_PER_US;
}

/* Wall time advances by s_taskWallUs but the cycle counter only by the CPU
 * part s_taskCpuUs, so the remainder is blocked time. */
static void splitTask(void *arg)
{
    countTask(arg);
    s_nowUs += s_taskWallUs;
    s_nowCycles += s_taskCpuUs * TEST_CYCLES_PER_US;
}

static void recordOrderTask(void *arg)
{
    const char *tag = (const char *)arg;

    if (s_orderCount < sizeof(s_order)) {
        s_order[s_orderCount++] = tag[0];
    }
}

static void tickAt(uint32_t nowUs)
{
    uint32_t deltaUs = (uint32_t)(nowUs - s_nowUs);

    s_nowUs = nowUs;
    s_nowCycles += deltaUs * TEST_CYCLES_PER_US;
    if (s_periodicFn != NULL) {
        s_periodicFn(s_periodicArg);
    }
}

static void registerThree(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerRegister("control", 100U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count100));
    TEST_ASSERT_TRUE(schedulerRegister("housekeeping", 10U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count10));
}

static void assertStats(uint32_t index, uint32_t runs, uint32_t overruns)
{
    schedulerTaskStats_t stats;

    TEST_ASSERT_TRUE(schedulerGetTaskStats(index, &stats));
    TEST_ASSERT_EQUAL_UINT32(runs, stats.runs);
    TEST_ASSERT_EQUAL_UINT32(overruns, stats.overruns);
}

void setUp(void)
{
    schedulerTestReset();
    s_nowUs = 0U;
    s_nowCycles = 0U;
    s_periodicFn = NULL;
    s_periodicArg = NULL;
    s_periodicHz = 0U;
    s_periodicRunning = false;
    s_failStart = false;
    s_startCalls = 0U;
    s_stopCalls = 0U;
    s_count500 = 0U;
    s_count100 = 0U;
    s_count10 = 0U;
    s_burnUs = 0U;
    s_taskWallUs = 0U;
    s_taskCpuUs = 0U;
    s_orderCount = 0U;
}

void tearDown(void)
{
    schedulerStop();
}

static void test_rejects_invalid_registration(void)
{
    schedulerTaskStats_t stats;

    TEST_ASSERT_FALSE(schedulerRegister("zero", 0U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count500));
    TEST_ASSERT_FALSE(schedulerRegister("null", 500U, SCHEDULER_PRIORITY_MEDIUM, NULL, NULL));
    TEST_ASSERT_FALSE(schedulerRegister("fast", SCHEDULER_MAX_HZ + 1U,
                                        SCHEDULER_PRIORITY_MEDIUM, countTask,
                                        &s_count500));
    TEST_ASSERT_EQUAL_UINT32(0U, schedulerTaskCount());
    TEST_ASSERT_FALSE(schedulerGetTaskStats(0U, &stats));
    TEST_ASSERT_FALSE(schedulerGetTaskStats(0U, NULL));
    TEST_ASSERT_EQUAL_UINT32(0U, s_startCalls);
}

static void test_start_without_tasks_fails(void)
{
    TEST_ASSERT_FALSE(schedulerStart());
    TEST_ASSERT_FALSE(schedulerIsRunning());
    TEST_ASSERT_EQUAL_UINT32(0U, s_startCalls);
}

static void test_platform_start_failure_leaves_scheduler_stopped(void)
{
    registerThree();
    s_failStart = true;

    TEST_ASSERT_FALSE(schedulerStart());
    TEST_ASSERT_FALSE(schedulerIsRunning());
    TEST_ASSERT_FALSE(s_periodicRunning);

    s_failStart = false;
    TEST_ASSERT_TRUE(schedulerStart());
    TEST_ASSERT_TRUE(schedulerIsRunning());
    TEST_ASSERT_EQUAL_UINT32(500U, s_periodicHz);
}

static void test_second_start_and_register_while_running_rejected(void)
{
    registerThree();
    TEST_ASSERT_TRUE(schedulerStart());
    TEST_ASSERT_EQUAL_UINT32(1U, s_startCalls);

    TEST_ASSERT_FALSE(schedulerStart());
    TEST_ASSERT_EQUAL_UINT32(1U, s_startCalls);
    TEST_ASSERT_FALSE(schedulerRegister("late", 50U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count10));
    TEST_ASSERT_EQUAL_UINT32(3U, schedulerTaskCount());
}

static void test_exact_rates_over_one_second(void)
{
    registerThree();
    TEST_ASSERT_TRUE(schedulerStart());
    TEST_ASSERT_EQUAL_UINT32(500U, s_periodicHz);

    for (uint32_t i = 1U; i <= 500U; i++) {
        tickAt(i * 2000U);
    }

    TEST_ASSERT_EQUAL_UINT32(500U, s_count500);
    TEST_ASSERT_EQUAL_UINT32(100U, s_count100);
    TEST_ASSERT_EQUAL_UINT32(10U, s_count10);
    assertStats(0U, 500U, 0U);
    assertStats(1U, 100U, 0U);
    assertStats(2U, 10U, 0U);
}

static void test_no_drift_over_ten_seconds(void)
{
    registerThree();
    TEST_ASSERT_TRUE(schedulerStart());

    for (uint32_t i = 1U; i <= 5000U; i++) {
        tickAt(i * 2000U);
    }

    TEST_ASSERT_EQUAL_UINT32(5000U, s_count500);
    TEST_ASSERT_EQUAL_UINT32(1000U, s_count100);
    TEST_ASSERT_EQUAL_UINT32(100U, s_count10);
    assertStats(0U, 5000U, 0U);
    assertStats(1U, 1000U, 0U);
    assertStats(2U, 100U, 0U);
}

static void test_missed_deadline_no_burst_and_phase_kept(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(7000U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);

    schedulerTick();
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);

    /* Age is measured from the start of the last run (iNav scheduler.c:254),
     * so the run at 7 ms makes the next one due at 9 ms even though the
     * absolute deadline advanced to 8 ms. */
    tickAt(8000U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);

    tickAt(9000U);
    TEST_ASSERT_EQUAL_UINT32(2U, s_count500);
    assertStats(0U, 2U, 0U);
}

static void test_overrun_counter(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("slow", 500U, SCHEDULER_PRIORITY_MEDIUM, slowTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(2000U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);
    assertStats(0U, 1U, 1U);

    tickAt(5000U);
    TEST_ASSERT_EQUAL_UINT32(2U, s_count500);
    assertStats(0U, 2U, 2U);

    tickAt(6000U);
    TEST_ASSERT_EQUAL_UINT32(2U, s_count500);

    tickAt(7000U);
    TEST_ASSERT_EQUAL_UINT32(3U, s_count500);
    assertStats(0U, 3U, 3U);
}

static void assertInfo(uint32_t index, const char *name, uint32_t hz,
                       uint32_t runs, uint32_t overruns,
                       uint32_t lastIntervalUs, uint32_t lastRunUs,
                       uint16_t loadPermille, uint32_t loadWindowUs)
{
    schedulerTaskInfo_t info;

    TEST_ASSERT_TRUE(schedulerGetTaskInfo(index, &info));
    TEST_ASSERT_NOT_NULL(info.name);
    TEST_ASSERT_EQUAL_STRING(name, info.name);
    TEST_ASSERT_EQUAL_UINT32(hz, info.hz);
    TEST_ASSERT_EQUAL_UINT32(runs, info.runs);
    TEST_ASSERT_EQUAL_UINT32(overruns, info.overruns);
    TEST_ASSERT_EQUAL_UINT32(lastIntervalUs, info.lastIntervalUs);
    TEST_ASSERT_EQUAL_UINT32(lastRunUs, info.lastRunUs);
    TEST_ASSERT_EQUAL_UINT16(loadPermille, info.loadPermille);
    TEST_ASSERT_EQUAL_UINT32(loadWindowUs, info.loadWindowUs);
}

static void assertLoad(uint16_t loadPermille, uint32_t loadWindowUs,
                       uint32_t systemPercent)
{
    schedulerTaskInfo_t info;

    TEST_ASSERT_TRUE(schedulerGetTaskInfo(0U, &info));
    TEST_ASSERT_EQUAL_UINT16(loadPermille, info.loadPermille);
    TEST_ASSERT_EQUAL_UINT32(loadWindowUs, info.loadWindowUs);
    TEST_ASSERT_EQUAL_UINT32(systemPercent, schedulerGetSystemLoadPercent());
}

static void test_info_rejects_invalid_index_and_null(void)
{
    schedulerTaskInfo_t info;

    TEST_ASSERT_FALSE(schedulerGetTaskInfo(0U, &info));
    TEST_ASSERT_FALSE(schedulerGetTaskInfo(0U, NULL));

    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count500));
    TEST_ASSERT_FALSE(schedulerGetTaskInfo(1U, &info));
    TEST_ASSERT_FALSE(schedulerGetTaskInfo(0U, NULL));
}

static void test_info_reports_name_rate_and_interval(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(2000U);
    assertInfo(0U, "sensor", 500U, 1U, 0U, 2000U, 0U, 0U, 0U);

    tickAt(4000U);
    assertInfo(0U, "sensor", 500U, 2U, 0U, 2000U, 0U, 0U, 0U);
}

static void test_info_tracks_run_time_and_overrun(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("slow", 500U, SCHEDULER_PRIORITY_MEDIUM, slowTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(2000U);
    assertInfo(0U, "slow", 500U, 1U, 1U, 2000U, 3000U, 0U, 0U);

    tickAt(8000U);
    assertInfo(0U, "slow", 500U, 2U, 2U, 6000U, 3000U, 0U, 0U);
}

/*
 * iNav's averageSystemLoadPercent is windowed (scheduler.c:120-128). This
 * scheduler never queues tasks, so the window closes on elapsed time and each
 * completed window publishes busy/elapsed.
 */
static void test_load_stays_zero_before_first_window(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("burn", 100U, SCHEDULER_PRIORITY_MEDIUM, burnTask,
                                       &s_count100));
    TEST_ASSERT_TRUE(schedulerStart());

    s_burnUs = 250000U;
    tickAt(250000U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count100);
    assertLoad(0U, 0U, 0U);
    TEST_ASSERT_EQUAL_UINT32(0U, schedulerGetSystemLoadPercent());
}

static void test_load_window_averages_busy_time(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("burn", 100U, SCHEDULER_PRIORITY_MEDIUM, burnTask,
                                       &s_count100));
    TEST_ASSERT_TRUE(schedulerStart());

    /* Two 250 ms runs inside the first second: 500 ms busy of 1 s elapsed. */
    s_burnUs = 250000U;
    tickAt(250000U);
    tickAt(750000U);
    TEST_ASSERT_EQUAL_UINT32(2U, s_count100);
    assertLoad(500U, 1000000U, 50U);

    /* The published values belong to the completed window and must not drift
     * while the next one is still filling. */
    tickAt(1100000U);
    TEST_ASSERT_EQUAL_UINT32(3U, s_count100);
    assertLoad(500U, 1000000U, 50U);

    /* The next window holds two runs over 1.25 s elapsed: 500/1250 = 400. */
    tickAt(2000000U);
    TEST_ASSERT_EQUAL_UINT32(4U, s_count100);
    assertLoad(400U, 1250000U, 40U);
}

static void test_cpu_and_blocked_split_last_window(void)
{
    schedulerTaskInfo_t info;

    TEST_ASSERT_TRUE(schedulerRegister("split", 100U, SCHEDULER_PRIORITY_MEDIUM,
                                       splitTask, &s_count100));
    TEST_ASSERT_TRUE(schedulerStart());

    /* One run inside the window: 250 ms wall, 100 ms CPU, 150 ms blocked. */
    s_taskWallUs = 250000U;
    s_taskCpuUs = 100000U;
    tickAt(1000000U);

    TEST_ASSERT_EQUAL_UINT32(1U, s_count100);
    TEST_ASSERT_TRUE(schedulerGetTaskInfo(0U, &info));
    TEST_ASSERT_EQUAL_UINT32(250000U, info.lastRunUs);
    TEST_ASSERT_EQUAL_UINT32(100000U, info.cpuUs);
    TEST_ASSERT_EQUAL_UINT32(150000U, info.blockedUs);
    TEST_ASSERT_EQUAL_UINT32(info.lastRunUs, info.cpuUs + info.blockedUs);
    TEST_ASSERT_TRUE(info.cpuUs <= info.lastRunUs);
    TEST_ASSERT_EQUAL_UINT32(1250000U, info.loadWindowUs);
    TEST_ASSERT_EQUAL_UINT16(80U, info.loadPermille);
    TEST_ASSERT_EQUAL_UINT32(8U, schedulerGetSystemLoadPercent());
}

static void test_blocked_time_is_not_cpu_load(void)
{
    schedulerTaskInfo_t info;

    TEST_ASSERT_TRUE(schedulerRegister("blocked", 100U, SCHEDULER_PRIORITY_MEDIUM,
                                       splitTask, &s_count100));
    TEST_ASSERT_TRUE(schedulerStart());

    /* Wall time advances but no cycles: the whole run is blocked, not CPU. */
    s_taskWallUs = 250000U;
    s_taskCpuUs = 0U;
    tickAt(1000000U);

    TEST_ASSERT_EQUAL_UINT32(1U, s_count100);
    TEST_ASSERT_TRUE(schedulerGetTaskInfo(0U, &info));
    TEST_ASSERT_EQUAL_UINT32(250000U, info.lastRunUs);
    TEST_ASSERT_EQUAL_UINT32(0U, info.cpuUs);
    TEST_ASSERT_EQUAL_UINT32(250000U, info.blockedUs);
    TEST_ASSERT_EQUAL_UINT16(0U, info.loadPermille);
    TEST_ASSERT_EQUAL_UINT32(0U, schedulerGetSystemLoadPercent());
}

static void test_stop_flag_blocks_dispatch(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(2000U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);

    schedulerStop();
    TEST_ASSERT_FALSE(schedulerIsRunning());
    TEST_ASSERT_FALSE(s_periodicRunning);

    s_nowUs = 4000U;
    schedulerTick();
    s_nowUs = 6000U;
    schedulerTick();
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);
}

static void test_deadlines_wrap_at_uint32(void)
{
    uint32_t startUs = UINT32_MAX - 5000U;
    uint32_t firstDeadline = startUs + 2000U;

    s_nowUs = startUs;
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(firstDeadline);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);

    tickAt(firstDeadline + 2000U);
    TEST_ASSERT_EQUAL_UINT32(2U, s_count500);
    assertStats(0U, 2U, 0U);
}

static void test_realtime_runs_before_due_medium(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("medium", 100U,
                                       SCHEDULER_PRIORITY_MEDIUM,
                                       recordOrderTask, "M"));
    TEST_ASSERT_TRUE(schedulerRegister("rt", 100U,
                                       SCHEDULER_PRIORITY_REALTIME,
                                       recordOrderTask, "R"));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(20000U);

    TEST_ASSERT_EQUAL_UINT32(2U, s_orderCount);
    TEST_ASSERT_EQUAL_INT('R', (int)s_order[0]);
    TEST_ASSERT_EQUAL_INT('M', (int)s_order[1]);
}

static void test_higher_dynamic_priority_runs_first(void)
{
    /* Both are due at t=20 ms: the 1 kHz LOW task has age 20 (dynamic 21) and
     * the 100 Hz MEDIUM task has age 2 (dynamic 7), so the older LOW task is
     * selected first even though it was registered second. */
    TEST_ASSERT_TRUE(schedulerRegister("medium", 100U,
                                       SCHEDULER_PRIORITY_MEDIUM,
                                       recordOrderTask, "M"));
    TEST_ASSERT_TRUE(schedulerRegister("low", 1000U,
                                       SCHEDULER_PRIORITY_LOW,
                                       recordOrderTask, "L"));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(20000U);

    TEST_ASSERT_EQUAL_UINT32(2U, s_orderCount);
    TEST_ASSERT_EQUAL_INT('L', (int)s_order[0]);
    TEST_ASSERT_EQUAL_INT('M', (int)s_order[1]);
}

static void test_rejects_priority_above_realtime(void)
{
    TEST_ASSERT_FALSE(schedulerRegister(
        "bad", 100U, (schedulerPriority_t)(SCHEDULER_PRIORITY_REALTIME + 1),
        countTask, &s_count100));
    TEST_ASSERT_EQUAL_UINT32(0U, schedulerTaskCount());
}

static void test_registration_capacity_covers_fc_tasks(void)
{
    static const char *const fcTasks[] = {
        "imu", "sensor-slow", "nav", "control", "serial", "servo-trim",
        "battery", "telemetry", "rx-ibus", "ibus-master", "housekeeping",
        "rx-jeti"
    };
    size_t i;

    TEST_ASSERT_TRUE(SCHEDULER_MAX_TASKS >= 12U);
    for (i = 0U; i < sizeof(fcTasks) / sizeof(fcTasks[0]); i++) {
        TEST_ASSERT_TRUE(schedulerRegister(fcTasks[i], 500U,
                                           SCHEDULER_PRIORITY_HIGH, countTask,
                                           &s_count500));
    }
    TEST_ASSERT_EQUAL_UINT32((uint32_t)(sizeof(fcTasks) / sizeof(fcTasks[0])),
                             schedulerTaskCount());
    while (schedulerTaskCount() < SCHEDULER_MAX_TASKS) {
        TEST_ASSERT_TRUE(schedulerRegister("extra", 10U,
                                           SCHEDULER_PRIORITY_LOW, countTask,
                                           &s_count10));
    }
    TEST_ASSERT_FALSE(schedulerRegister("overflow", 10U,
                                        SCHEDULER_PRIORITY_LOW, countTask,
                                        &s_count10));
    TEST_ASSERT_EQUAL_UINT32(SCHEDULER_MAX_TASKS, schedulerTaskCount());
}

static void test_info_indices_follow_registration_order(void)
{
    schedulerTaskInfo_t info;

    TEST_ASSERT_TRUE(schedulerRegister("first", 400U,
                                       SCHEDULER_PRIORITY_HIGH, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerRegister("second", 200U,
                                       SCHEDULER_PRIORITY_IDLE, countTask,
                                       &s_count100));
    TEST_ASSERT_TRUE(schedulerRegister("third", 100U,
                                       SCHEDULER_PRIORITY_MEDIUM, countTask,
                                       &s_count10));
    TEST_ASSERT_EQUAL_UINT32(3U, schedulerTaskCount());

    TEST_ASSERT_TRUE(schedulerGetTaskInfo(0U, &info));
    TEST_ASSERT_EQUAL_STRING("first", info.name);
    TEST_ASSERT_EQUAL_UINT32(400U, info.hz);
    TEST_ASSERT_EQUAL_UINT8(SCHEDULER_PRIORITY_HIGH, info.priority);

    TEST_ASSERT_TRUE(schedulerGetTaskInfo(1U, &info));
    TEST_ASSERT_EQUAL_STRING("second", info.name);
    TEST_ASSERT_EQUAL_UINT32(200U, info.hz);
    TEST_ASSERT_EQUAL_UINT8(SCHEDULER_PRIORITY_IDLE, info.priority);

    TEST_ASSERT_TRUE(schedulerGetTaskInfo(2U, &info));
    TEST_ASSERT_EQUAL_STRING("third", info.name);
    TEST_ASSERT_EQUAL_UINT32(100U, info.hz);
    TEST_ASSERT_EQUAL_UINT8(SCHEDULER_PRIORITY_MEDIUM, info.priority);
}

static void test_overrun_task_runs_once_per_tick(void)
{
    /* The HIGH task overruns by more than one period; it must not consume the
     * second dispatch slot and starve the LOW task in the same tick. */
    TEST_ASSERT_TRUE(schedulerRegister("slow", 500U, SCHEDULER_PRIORITY_HIGH,
                                       slowTask, &s_count500));
    TEST_ASSERT_TRUE(schedulerRegister("fast", 500U, SCHEDULER_PRIORITY_LOW,
                                       countTask, &s_count100));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(2000U);

    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count100);
    assertStats(0U, 1U, 1U);
    assertStats(1U, 1U, 0U);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_rejects_invalid_registration);
    RUN_TEST(test_start_without_tasks_fails);
    RUN_TEST(test_platform_start_failure_leaves_scheduler_stopped);
    RUN_TEST(test_second_start_and_register_while_running_rejected);
    RUN_TEST(test_exact_rates_over_one_second);
    RUN_TEST(test_no_drift_over_ten_seconds);
    RUN_TEST(test_missed_deadline_no_burst_and_phase_kept);
    RUN_TEST(test_overrun_counter);
    RUN_TEST(test_info_rejects_invalid_index_and_null);
    RUN_TEST(test_info_reports_name_rate_and_interval);
    RUN_TEST(test_info_tracks_run_time_and_overrun);
    RUN_TEST(test_load_stays_zero_before_first_window);
    RUN_TEST(test_load_window_averages_busy_time);
    RUN_TEST(test_cpu_and_blocked_split_last_window);
    RUN_TEST(test_blocked_time_is_not_cpu_load);
    RUN_TEST(test_stop_flag_blocks_dispatch);
    RUN_TEST(test_deadlines_wrap_at_uint32);
    RUN_TEST(test_realtime_runs_before_due_medium);
    RUN_TEST(test_higher_dynamic_priority_runs_first);
    RUN_TEST(test_rejects_priority_above_realtime);
    RUN_TEST(test_registration_capacity_covers_fc_tasks);
    RUN_TEST(test_info_indices_follow_registration_order);
    RUN_TEST(test_overrun_task_runs_once_per_tick);
    return UNITY_END();
}
