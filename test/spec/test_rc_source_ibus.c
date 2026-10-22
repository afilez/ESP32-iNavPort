/*
 * Host unit tests for the IBUS branch of rc_source.c.
 *
 * The slave getter and the millisecond clock are stubbed here; ibus_slave.c
 * and fake_uart.c are deliberately not linked so the test isolates the raw
 * channel to microsecond mapping.
 */

#include "unity.h"

#include "protocol/ibus/ibus_slave.h"
#include "rc_channels.h"
#include "rc_source.h"

#include <stdint.h>
#include <string.h>

static ibusSlaveChannels_t s_slave;
static uint32_t s_nowMs;

const ibusSlaveChannels_t *ibusSlaveGetChannels(void)
{
    return &s_slave;
}

uint32_t platformMillis(void)
{
    return s_nowMs;
}

void setUp(void)
{
    memset(&s_slave, 0, sizeof(s_slave));
    s_nowMs = 0;
    TEST_ASSERT_TRUE(rcSourceInit());
}

void tearDown(void)
{
}

void test_init_reports_16_channels_invalid(void)
{
    const rcChannels_t *out = rcSourceGetChannels();
    TEST_ASSERT_EQUAL_UINT8(16, out->count);
    TEST_ASSERT_FALSE(out->valid);
    TEST_ASSERT_EQUAL_UINT8(0, out->linkQuality);
}

void test_valid_slave_maps_and_clamps_channels(void)
{
    s_slave.raw[0] = 900;
    s_slave.raw[1] = 1000;
    s_slave.raw[2] = 1500;
    s_slave.raw[3] = 2000;
    s_slave.raw[4] = 2500;
    for (int i = 5; i < 16; i++) {
        s_slave.raw[i] = 1234;
    }
    s_slave.count = 16;
    s_slave.valid = true;
    s_slave.lastUpdateMs = 4242;
    s_nowMs = 9999;

    rcSourceProcess();

    const rcChannels_t *out = rcSourceGetChannels();
    TEST_ASSERT_EQUAL_UINT8(16, out->count);
    TEST_ASSERT_TRUE(out->valid);
    TEST_ASSERT_EQUAL_UINT32(4242, out->lastUpdateMs);
    TEST_ASSERT_EQUAL_UINT8(0, out->linkQuality);
    TEST_ASSERT_EQUAL_UINT16(1000, out->us[0]);
    TEST_ASSERT_EQUAL_UINT16(1000, out->us[1]);
    TEST_ASSERT_EQUAL_UINT16(1500, out->us[2]);
    TEST_ASSERT_EQUAL_UINT16(2000, out->us[3]);
    TEST_ASSERT_EQUAL_UINT16(2000, out->us[4]);
    for (int i = 5; i < 16; i++) {
        TEST_ASSERT_EQUAL_UINT16(1234, out->us[i]);
    }
}

void test_invalid_slave_keeps_source_invalid(void)
{
    s_slave.valid = false;
    s_slave.count = 16;
    s_slave.raw[0] = 1500;

    rcSourceProcess();

    const rcChannels_t *out = rcSourceGetChannels();
    TEST_ASSERT_FALSE(out->valid);
    TEST_ASSERT_EQUAL_UINT8(16, out->count);
}

void test_boundary_values_pass_through(void)
{
    for (int i = 0; i < 16; i++) {
        s_slave.raw[i] = RC_CHANNEL_MIN_US;
    }
    s_slave.raw[0] = RC_CHANNEL_MAX_US;
    s_slave.valid = true;
    s_slave.lastUpdateMs = 7;

    rcSourceProcess();

    const rcChannels_t *out = rcSourceGetChannels();
    TEST_ASSERT_EQUAL_UINT16(2000, out->us[0]);
    TEST_ASSERT_EQUAL_UINT16(1000, out->us[1]);
    TEST_ASSERT_EQUAL_UINT32(7, out->lastUpdateMs);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_reports_16_channels_invalid);
    RUN_TEST(test_valid_slave_maps_and_clamps_channels);
    RUN_TEST(test_invalid_slave_keeps_source_invalid);
    RUN_TEST(test_boundary_values_pass_through);
    return UNITY_END();
}
