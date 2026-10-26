/*
 * iBUS provider clamping tests.
 *
 * Kept from the former rc_source test target: the provider is selected at
 * runtime, frames come through the fake UART, and raw servo values are
 * clamped to the canonical 1000..2000 us band.
 */

#include "unity.h"

#include "config/port_config.h"
#include "fake_uart.h"
#include "protocol/ibus/ibus_slave.h"
#include "rx/rx.h"

#include <stdint.h>
#include <string.h>

#define TEST_PORT 0
#define IBUS_FRAME_LEN 32

static int buildFrame(const uint16_t raw[16], uint8_t *out)
{
    uint16_t chk = 0xFFFFu;

    memset(out, 0, IBUS_FRAME_LEN);
    out[0] = IBUS_FRAME_LEN;
    out[1] = 0x40;
    for (int i = 0; i < 14; i++) {
        out[2 + 2 * i] = (uint8_t)(raw[i] & 0xFFu);
        out[3 + 2 * i] = (uint8_t)((raw[i] >> 8) & 0x0Fu);
    }
    for (int i = 0; i < IBUS_FRAME_LEN - 2; i++) {
        chk = (uint16_t)(chk - out[i]);
    }
    out[IBUS_FRAME_LEN - 2] = (uint8_t)(chk & 0xFFu);
    out[IBUS_FRAME_LEN - 1] = (uint8_t)(chk >> 8);
    return IBUS_FRAME_LEN;
}

static void queueFrame(const uint16_t raw[16])
{
    uint8_t frame[IBUS_FRAME_LEN];

    (void)buildFrame(raw, frame);
    fakeUartQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
}

static void selectIbus(void)
{
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.serialRxProvider = PORT_PROVIDER_IBUS;
    cfg.serialRxUart = TEST_PORT;
    cfg.ports[TEST_PORT].function = PORT_FUNCTION_SERIAL_RX;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
}

void setUp(void)
{
    fakeUartReset();
    TEST_ASSERT_TRUE(ibusSlaveInit());
    fakeClockSetMs(0);
    selectIbus();
}

void tearDown(void)
{
}

void test_init_reports_16_channels_invalid(void)
{
    const rcChannels_t *out = rxGetChannels();

    TEST_ASSERT_EQUAL_UINT8(16, out->count);
    TEST_ASSERT_FALSE(out->valid);
    TEST_ASSERT_EQUAL_UINT8(0, out->linkQuality);
}

void test_valid_slave_maps_and_clamps_channels(void)
{
    uint16_t raw[16];

    for (int i = 0; i < 16; i++) {
        raw[i] = 1234u;
    }
    raw[0] = 900u;
    raw[1] = 1000u;
    raw[2] = 1500u;
    raw[3] = 2000u;
    raw[4] = 2500u;

    fakeClockSetMs(4242);
    queueFrame(raw);
    rxProcess();

    const rcChannels_t *out = rxGetChannels();

    TEST_ASSERT_EQUAL_UINT8(16, out->count);
    TEST_ASSERT_TRUE(out->valid);
    TEST_ASSERT_EQUAL_UINT32(4242, out->lastUpdateMs);
    TEST_ASSERT_EQUAL_UINT8(0, out->linkQuality);
    TEST_ASSERT_EQUAL_UINT16(1000, out->us[0]);
    TEST_ASSERT_EQUAL_UINT16(1000, out->us[1]);
    TEST_ASSERT_EQUAL_UINT16(1500, out->us[2]);
    TEST_ASSERT_EQUAL_UINT16(2000, out->us[3]);
    TEST_ASSERT_EQUAL_UINT16(2000, out->us[4]);
    for (int i = 5; i < 14; i++) {
        TEST_ASSERT_EQUAL_UINT16(1234, out->us[i]);
    }
    TEST_ASSERT_EQUAL_UINT16(1000, out->us[14]);
    TEST_ASSERT_EQUAL_UINT16(1000, out->us[15]);
}

void test_invalid_slave_keeps_source_invalid(void)
{
    const rcChannels_t *out = rxGetChannels();

    TEST_ASSERT_FALSE(out->valid);
    TEST_ASSERT_EQUAL_UINT8(16, out->count);
}

void test_boundary_values_pass_through(void)
{
    uint16_t raw[16];

    for (int i = 0; i < 16; i++) {
        raw[i] = 1000u;
    }
    raw[0] = 2000u;

    fakeClockSetMs(7);
    queueFrame(raw);
    rxProcess();

    const rcChannels_t *out = rxGetChannels();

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
