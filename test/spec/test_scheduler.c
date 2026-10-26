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

static uint32_t s_nowUs;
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

uint32_t platformMicros(void)
{
    return s_nowUs;
}

uint32_t platformMillis(void)
{
    return s_nowUs / 1000U;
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
}

static void tickAt(uint32_t nowUs)
{
    s_nowUs = nowUs;
    if (s_periodicFn != NULL) {
        s_periodicFn(s_periodicArg);
    }
}

static void registerThree(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerRegister("control", 100U, countTask,
                                       &s_count100));
    TEST_ASSERT_TRUE(schedulerRegister("housekeeping", 10U, countTask,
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
}

void tearDown(void)
{
    schedulerStop();
}

static void test_rejects_invalid_registration(void)
{
    schedulerTaskStats_t stats;

    TEST_ASSERT_FALSE(schedulerRegister("zero", 0U, countTask, &s_count500));
    TEST_ASSERT_FALSE(schedulerRegister("null", 500U, NULL, NULL));
    TEST_ASSERT_FALSE(schedulerRegister("fast", SCHEDULER_MAX_HZ + 1U,
                                        countTask, &s_count500));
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
    TEST_ASSERT_FALSE(schedulerRegister("late", 50U, countTask, &s_count10));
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
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(7000U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);

    schedulerTick();
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);

    tickAt(8000U);
    TEST_ASSERT_EQUAL_UINT32(2U, s_count500);
    assertStats(0U, 2U, 0U);
}

static void test_overrun_counter(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("slow", 500U, slowTask, &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(2000U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);
    assertStats(0U, 1U, 1U);

    tickAt(5000U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);

    tickAt(6000U);
    TEST_ASSERT_EQUAL_UINT32(2U, s_count500);
    assertStats(0U, 2U, 2U);
}

static void assertInfo(uint32_t index, const char *name, uint32_t hz,
                       uint32_t runs, uint32_t overruns,
                       uint32_t lastIntervalUs, uint32_t lastRunUs)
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
}

static void test_info_rejects_invalid_index_and_null(void)
{
    schedulerTaskInfo_t info;

    TEST_ASSERT_FALSE(schedulerGetTaskInfo(0U, &info));
    TEST_ASSERT_FALSE(schedulerGetTaskInfo(0U, NULL));

    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, countTask,
                                       &s_count500));
    TEST_ASSERT_FALSE(schedulerGetTaskInfo(1U, &info));
    TEST_ASSERT_FALSE(schedulerGetTaskInfo(0U, NULL));
}

static void test_info_reports_name_rate_and_interval(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(2000U);
    assertInfo(0U, "sensor", 500U, 1U, 0U, 2000U, 0U);

    tickAt(4000U);
    assertInfo(0U, "sensor", 500U, 2U, 0U, 2000U, 0U);
}

static void test_info_tracks_run_time_and_overrun(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("slow", 500U, slowTask, &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(2000U);
    assertInfo(0U, "slow", 500U, 1U, 1U, 2000U, 3000U);

    tickAt(8000U);
    assertInfo(0U, "slow", 500U, 2U, 2U, 6000U, 3000U);
}

static void test_stop_flag_blocks_dispatch(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, countTask,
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
    TEST_ASSERT_TRUE(schedulerRegister("sensor", 500U, countTask,
                                       &s_count500));
    TEST_ASSERT_TRUE(schedulerStart());

    tickAt(firstDeadline);
    TEST_ASSERT_EQUAL_UINT32(1U, s_count500);

    tickAt(firstDeadline + 2000U);
    TEST_ASSERT_EQUAL_UINT32(2U, s_count500);
    assertStats(0U, 2U, 0U);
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
    RUN_TEST(test_stop_flag_blocks_dispatch);
    RUN_TEST(test_deadlines_wrap_at_uint32);
    return UNITY_END();
}
