/*
 * T2 - fake clock host self-test.
 *
 * Contract: docs/fc/components/t2-fake-clock.md sections 3, 4, 5 and 7.
 */
#include "unity.h"

#include <stdint.h>

#include "fake_clock.h"
#include "platform.h"

static uint32_t s_ticks;

static void countTick(void *arg)
{
    (void)arg;
    s_ticks++;
}

void setUp(void)
{
    s_ticks = 0U;
    fakeClockReset(0U);
}

void tearDown(void)
{
    (void)platformPeriodicStop();
}

static void test_reset_sets_initial_milliseconds(void)
{
    fakeClockReset(0x100U);

    TEST_ASSERT_EQUAL_UINT32(0x100U, fakeClockNowMs());
    TEST_ASSERT_EQUAL_UINT32(256000U, fakeClockNowUs());
}

static void test_advance_ms_and_us_accumulate(void)
{
    fakeClockReset(0U);

    fakeClockAdvanceMs(5U);
    TEST_ASSERT_EQUAL_UINT32(5U, fakeClockNowMs());
    TEST_ASSERT_EQUAL_UINT32(5000U, fakeClockNowUs());

    fakeClockAdvanceUs(1500U);
    TEST_ASSERT_EQUAL_UINT32(6U, fakeClockNowMs());
    TEST_ASSERT_EQUAL_UINT32(6500U, fakeClockNowUs());
}

static void test_ms_is_derived_from_microseconds(void)
{
    fakeClockReset(0U);

    fakeClockAdvanceUs(1500U);
    TEST_ASSERT_EQUAL_UINT32(1U, fakeClockNowMs());
    TEST_ASSERT_EQUAL_UINT32(1500U, fakeClockNowUs());

    fakeClockAdvanceUs(499U);
    TEST_ASSERT_EQUAL_UINT32(1U, fakeClockNowMs());
    TEST_ASSERT_EQUAL_UINT32(1999U, fakeClockNowUs());

    fakeClockAdvanceUs(1U);
    TEST_ASSERT_EQUAL_UINT32(2U, fakeClockNowMs());
    TEST_ASSERT_EQUAL_UINT32(2000U, fakeClockNowUs());
}

static void test_millisecond_counter_wraps_at_2_pow_32(void)
{
    fakeClockReset(0xFFFFFF00U);
    TEST_ASSERT_EQUAL_UINT32(0xFFFFFF00U, fakeClockNowMs());

    fakeClockAdvanceMs(0x200U);
    TEST_ASSERT_EQUAL_UINT32(0x100U, fakeClockNowMs());
}

static void test_microsecond_counter_wraps_at_2_pow_32(void)
{
    fakeClockReset(0U);

    fakeClockAdvanceUs(0xFFFFFF00U);
    TEST_ASSERT_EQUAL_UINT32(0xFFFFFF00U, fakeClockNowUs());

    fakeClockAdvanceUs(0x100U);
    TEST_ASSERT_EQUAL_UINT32(0U, fakeClockNowUs());

    fakeClockAdvanceUs(0x200U);
    TEST_ASSERT_EQUAL_UINT32(0x200U, fakeClockNowUs());
}

static void test_wrap_arithmetic_is_forward_and_modular(void)
{
    uint32_t start = 0xFFFFFF00U;

    fakeClockReset(start);
    fakeClockAdvanceMs(0x200U);

    TEST_ASSERT_EQUAL_UINT32(0x200U, fakeClockNowMs() - start);
}

static void test_zero_advances_leave_time_unchanged(void)
{
    TEST_ASSERT_TRUE(platformPeriodicStart(1000U, countTick, NULL));
    fakeClockReset(100U);

    fakeClockAdvanceMs(0U);
    fakeClockAdvanceUs(0U);

    TEST_ASSERT_EQUAL_UINT32(100U, fakeClockNowMs());
    TEST_ASSERT_EQUAL_UINT32(100000U, fakeClockNowUs());
    TEST_ASSERT_EQUAL_UINT32(0U, s_ticks);
}

static void test_run_periodic_zero_step_invokes_nothing(void)
{
    TEST_ASSERT_TRUE(platformPeriodicStart(1000U, countTick, NULL));

    fakeClockRunPeriodic(3, 0U);

    TEST_ASSERT_EQUAL_UINT32(0U, s_ticks);
    TEST_ASSERT_EQUAL_UINT32(0U, fakeClockNowUs());
}

static void test_run_periodic_zero_steps_invokes_nothing(void)
{
    TEST_ASSERT_TRUE(platformPeriodicStart(1000U, countTick, NULL));

    fakeClockRunPeriodic(0, 2000U);

    TEST_ASSERT_EQUAL_UINT32(0U, s_ticks);
    TEST_ASSERT_EQUAL_UINT32(0U, fakeClockNowUs());
}

static void test_run_periodic_advances_and_invokes(void)
{
    TEST_ASSERT_TRUE(platformPeriodicStart(500U, countTick, NULL));

    fakeClockRunPeriodic(3, 2000U);

    TEST_ASSERT_EQUAL_UINT32(3U, s_ticks);
    TEST_ASSERT_EQUAL_UINT32(6000U, fakeClockNowUs());
    TEST_ASSERT_EQUAL_UINT32(6U, fakeClockNowMs());
}

static void test_run_periodic_without_registration_moves_nothing(void)
{
    fakeClockRunPeriodic(2, 1000U);

    TEST_ASSERT_EQUAL_UINT32(0U, s_ticks);
    TEST_ASSERT_EQUAL_UINT32(0U, fakeClockNowUs());
}

static void test_reset_stops_the_periodic_callback(void)
{
    TEST_ASSERT_TRUE(platformPeriodicStart(1000U, countTick, NULL));

    fakeClockReset(500U);
    fakeClockRunPeriodic(2, 1000U);

    TEST_ASSERT_EQUAL_UINT32(0U, s_ticks);
    TEST_ASSERT_EQUAL_UINT32(500U, fakeClockNowMs());
}

static void test_platform_hooks_read_the_fake_clock(void)
{
    fakeClockReset(1234U);

    TEST_ASSERT_EQUAL_UINT32(1234U, platformMillis());
    TEST_ASSERT_EQUAL_UINT32(1234000U, platformMicros());
    TEST_ASSERT_EQUAL_UINT32(1234000U * platformCpuCyclesPerUs(),
                             platformCpuCycles());

    fakeClockAdvanceUs(500U);
    TEST_ASSERT_EQUAL_UINT32(1234U, platformMillis());
    TEST_ASSERT_EQUAL_UINT32(1234500U, platformMicros());
    TEST_ASSERT_EQUAL_UINT32(1234500U * platformCpuCyclesPerUs(),
                             platformCpuCycles());
}

static void test_blocked_advance_moves_time_not_cycles(void)
{
    uint32_t cycles;

    fakeClockReset(0U);
    cycles = platformCpuCycles();

    fakeClockAdvanceUsBlocked(1000U);

    TEST_ASSERT_EQUAL_UINT32(1000U, platformMicros());
    TEST_ASSERT_EQUAL_UINT32(cycles, platformCpuCycles());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_reset_sets_initial_milliseconds);
    RUN_TEST(test_advance_ms_and_us_accumulate);
    RUN_TEST(test_ms_is_derived_from_microseconds);
    RUN_TEST(test_millisecond_counter_wraps_at_2_pow_32);
    RUN_TEST(test_microsecond_counter_wraps_at_2_pow_32);
    RUN_TEST(test_wrap_arithmetic_is_forward_and_modular);
    RUN_TEST(test_zero_advances_leave_time_unchanged);
    RUN_TEST(test_run_periodic_zero_step_invokes_nothing);
    RUN_TEST(test_run_periodic_zero_steps_invokes_nothing);
    RUN_TEST(test_run_periodic_advances_and_invokes);
    RUN_TEST(test_run_periodic_without_registration_moves_nothing);
    RUN_TEST(test_reset_stops_the_periodic_callback);
    RUN_TEST(test_platform_hooks_read_the_fake_clock);
    RUN_TEST(test_blocked_advance_moves_time_not_cycles);
    return UNITY_END();
}
