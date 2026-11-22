/*
 * RC stick command tests: outer-eight save gesture.
 *
 * iNav rc_controls.c:192-345 requires 20 identical positions 20 ms apart and
 * blocks commands while armed or in CLI.  Only the save-config combination is
 * implemented: throttle low + yaw left + pitch down + roll right.
 */
#include "unity.h"

#include <string.h>

#include "rc/stick_commands.h"

static bool s_armed;
static bool s_cli;
static unsigned s_saves;

bool rcOutputIsArmed(void)
{
    return s_armed;
}

bool consoleIsActive(void)
{
    return s_cli;
}

bool storageSaveForce(void)
{
    ++s_saves;
    return true;
}

static rcChannels_t combo(void)
{
    rcChannels_t rc;

    memset(&rc, 0, sizeof(rc));
    rc.channel[0].data = 2000;  /* roll right */
    rc.channel[1].data = 1000;  /* pitch down */
    rc.channel[2].data = 1000;  /* throttle low */
    rc.channel[3].data = 1000;  /* yaw left */
    rc.count = 4;
    rc.valid = true;
    return rc;
}

static rcChannels_t center(void)
{
    rcChannels_t rc;

    memset(&rc, 0, sizeof(rc));
    rc.channel[0].data = 1500;
    rc.channel[1].data = 1500;
    rc.channel[2].data = 1500;
    rc.channel[3].data = 1500;
    rc.count = 4;
    rc.valid = true;
    return rc;
}

static void runHold(const rcChannels_t *rc, uint32_t *nowMs, unsigned calls)
{
    stickCommandsProcess(rc, *nowMs);
    for (unsigned i = 1; i < calls; ++i) {
        *nowMs += 20;
        stickCommandsProcess(rc, *nowMs);
    }
}

void setUp(void)
{
    s_armed = false;
    s_cli = false;
    s_saves = 0;
    stickCommandsReset();
}

void tearDown(void)
{
}

static void test_save_after_twenty_ticks(void)
{
    rcChannels_t rc = combo();
    uint32_t nowMs = 0;

    runHold(&rc, &nowMs, 21);
    TEST_ASSERT_EQUAL_UINT(1, s_saves);

    for (unsigned i = 0; i < 10; ++i) {
        nowMs += 20;
        stickCommandsProcess(&rc, nowMs);
    }
    TEST_ASSERT_EQUAL_UINT(1, s_saves);
}

static void test_armed_or_cli_blocks_the_save(void)
{
    rcChannels_t rcCombo = combo();
    rcChannels_t rcCenter = center();
    uint32_t nowMs = 0;

    s_armed = true;
    runHold(&rcCombo, &nowMs, 21);
    TEST_ASSERT_EQUAL_UINT(0, s_saves);

    s_armed = false;
    s_cli = true;
    nowMs += 20;
    stickCommandsProcess(&rcCenter, nowMs);
    runHold(&rcCombo, &nowMs, 21);
    TEST_ASSERT_EQUAL_UINT(0, s_saves);

    s_cli = false;
    nowMs += 20;
    stickCommandsProcess(&rcCenter, nowMs);
    runHold(&rcCombo, &nowMs, 21);
    TEST_ASSERT_EQUAL_UINT(1, s_saves);
}

static void test_center_and_short_hold_do_not_save(void)
{
    rcChannels_t rcCenter = center();
    rcChannels_t rcCombo = combo();
    uint32_t nowMs = 0;

    runHold(&rcCenter, &nowMs, 30);
    TEST_ASSERT_EQUAL_UINT(0, s_saves);

    runHold(&rcCombo, &nowMs, 20);
    TEST_ASSERT_EQUAL_UINT(0, s_saves);

    nowMs += 20;
    stickCommandsProcess(&rcCenter, nowMs);
    runHold(&rcCombo, &nowMs, 20);
    TEST_ASSERT_EQUAL_UINT(0, s_saves);

    nowMs += 20;
    stickCommandsProcess(&rcCombo, nowMs);
    TEST_ASSERT_EQUAL_UINT(1, s_saves);
}

static void test_invalid_frame_never_saves(void)
{
    rcChannels_t rc = combo();
    uint32_t nowMs = 0;

    rc.valid = false;
    runHold(&rc, &nowMs, 30);
    TEST_ASSERT_EQUAL_UINT(0, s_saves);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_save_after_twenty_ticks);
    RUN_TEST(test_armed_or_cli_blocks_the_save);
    RUN_TEST(test_center_and_short_hold_do_not_save);
    RUN_TEST(test_invalid_frame_never_saves);
    return UNITY_END();
}
