#include "unity.h"
#include "rc_output.h"
#include "pwm/pwm_output.h"

#include <stdint.h>
#include <string.h>

static uint16_t s_pulses[9];
static uint32_t s_nowMs;

bool pwmOutputInit(void)
{
    memset(s_pulses, 0, sizeof(s_pulses));
    return true;
}

void pwmOutputSetAllUs(uint16_t pulseUs)
{
    for (int i = 0; i < 9; i++) {
        s_pulses[i] = pulseUs;
    }
}

void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs)
{
    if (channel < 9) {
        s_pulses[channel] = pulseUs;
    }
}

void pwmOutputDeinit(void) {}

uint32_t platformMillis(void)
{
    return s_nowMs;
}

static void makeChannels(rcChannels_t *channels, uint16_t armUs, uint16_t throttleUs)
{
    memset(channels, 0, sizeof(*channels));
    channels->count = RC_CHANNEL_COUNT;
    for (int i = 0; i < RC_CHANNEL_COUNT; i++) {
        channels->us[i] = RC_CHANNEL_CENTER_US;
    }
    channels->us[4] = armUs;
    channels->us[2] = throttleUs;
    channels->valid = true;
    channels->lastUpdateMs = s_nowMs;
}

void setUp(void)
{
    s_nowMs = 0;
    memset(s_pulses, 0, sizeof(s_pulses));
    TEST_ASSERT_TRUE(rcOutputInit());
}

void tearDown(void) {}

void test_rc_output_disarmed_and_armed(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1600);
    rcOutputProcess(&channels);
    TEST_ASSERT_EQUAL_UINT16(1600, channels.us[2]);
    TEST_ASSERT_EQUAL_UINT16(1000, s_pulses[2]);

    channels.us[4] = 2000;
    rcOutputProcess(&channels);
    TEST_ASSERT_EQUAL_UINT16(1600, s_pulses[2]);
}

void test_rc_output_failsafe_requires_rearm(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1600);
    rcOutputProcess(&channels);
    channels.us[4] = 2000;
    rcOutputProcess(&channels);
    TEST_ASSERT_EQUAL_UINT16(1600, s_pulses[2]);

    s_nowMs += 200;
    rcOutputProcess(&channels);
    TEST_ASSERT_EQUAL_UINT16(1500, s_pulses[0]);
    TEST_ASSERT_EQUAL_UINT16(1000, s_pulses[2]);

    channels.lastUpdateMs = s_nowMs;
    channels.us[4] = 2000;
    rcOutputProcess(&channels);
    TEST_ASSERT_EQUAL_UINT16(1000, s_pulses[2]);

    channels.us[4] = 1000;
    rcOutputProcess(&channels);
    TEST_ASSERT_EQUAL_UINT16(1000, s_pulses[2]);

    channels.us[4] = 2000;
    rcOutputProcess(&channels);
    TEST_ASSERT_EQUAL_UINT16(1600, s_pulses[2]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_rc_output_disarmed_and_armed);
    RUN_TEST(test_rc_output_failsafe_requires_rearm);
    return UNITY_END();
}
