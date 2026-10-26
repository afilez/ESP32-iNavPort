/*
 * Runtime provider-selection tests.
 *
 * Kept from the former rc_source test target: selection now goes through
 * rxApplyConfig/rxInit and every provider is available regardless of the
 * compiled TARGET.  The UART and clock come from the fake host port.
 */

#include "unity.h"

#include "config/port_config.h"
#include "fake_uart.h"
#include "protocol/crsf/crsf_protocol.h"
#include "protocol/ibus/ibus_slave.h"
#include "rx/rx.h"

#include <stdint.h>
#include <string.h>

#define TEST_CHANNELS 16
#define IBUS_FRAME_LEN 32

static void makeConfig(portConfig_t *cfg, portProvider_t provider,
                       uint8_t uart)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->serialRxProvider = provider;
    cfg->serialRxUart = uart;
    cfg->ports[uart].function = PORT_FUNCTION_SERIAL_RX;
    cfg->ports[uart].provider = provider;
}

static int buildCrsfFrame(const uint16_t raw[TEST_CHANNELS], uint8_t *out)
{
    uint8_t payload[CRSF_FRAMETYPE_RC_CHANNELS_PAYLOAD_SIZE];
    uint32_t bit = 0;

    memset(payload, 0, sizeof(payload));
    for (int ch = 0; ch < TEST_CHANNELS; ch++) {
        uint32_t value = (uint32_t)raw[ch] & 0x7FFu;

        for (int b = 0; b < 11; b++) {
            if ((value & (1u << b)) != 0u) {
                payload[bit >> 3] |= (uint8_t)(1u << (bit & 7u));
            }
            ++bit;
        }
    }
    return crsfBuildFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                          CRSF_FRAMETYPE_RC_CHANNELS_PACKED,
                          payload, (uint8_t)sizeof(payload), out,
                          CRSF_FRAME_SIZE_MAX);
}

static int buildIbusFrame(const uint16_t raw[16], uint8_t *out)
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

void setUp(void)
{
    fakeUartReset();
    TEST_ASSERT_TRUE(ibusSlaveInit());
    fakeClockSetMs(0);
    TEST_ASSERT_TRUE(rxApplyConfig(NULL));
    TEST_ASSERT_TRUE(rxInit());
}

void tearDown(void)
{
}

void test_default_source_is_compile_time_ibus(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];

    for (int i = 0; i < 16; i++) {
        raw[i] = 1000u;
    }
    raw[0] = 1500u;
    (void)buildIbusFrame(raw, frame);
    fakeUartQueueRx(0u, frame, IBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT8(16, rxGetChannels()->count);
    TEST_ASSERT_EQUAL_UINT16(1500, rxGetChannels()->us[0]);
}

void test_apply_crsf_reads_selected_uart(void)
{
    static const uint16_t raw[TEST_CHANNELS] = {
        172, 991, 1811, 500, 600, 700, 800, 900,
        1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700
    };
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    portConfig_t cfg;
    int frameLen;

    makeConfig(&cfg, PORT_PROVIDER_CRSF, 1u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    frameLen = buildCrsfFrame(raw, frame);
    TEST_ASSERT_GREATER_THAN_INT(0, frameLen);
    fakeUartQueueRx(1u, frame, frameLen);
    fakeUartQueueRx(0u, frame, frameLen);
    rxProcess();

    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1000, rxGetChannels()->us[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, rxGetChannels()->us[1]);
    TEST_ASSERT_EQUAL_UINT16(2000, rxGetChannels()->us[2]);
}

void test_apply_ibus_uses_slave_data(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    portConfig_t cfg;
    int frameLen;

    makeConfig(&cfg, PORT_PROVIDER_IBUS, 0u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    for (int i = 0; i < 16; i++) {
        raw[i] = 1000u;
    }
    raw[0] = 900u;
    raw[1] = 2000u;
    frameLen = buildIbusFrame(raw, frame);
    fakeUartQueueRx(0u, frame, frameLen);
    rxProcess();

    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1000, rxGetChannels()->us[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, rxGetChannels()->us[1]);
}

void test_apply_accepts_ibus_on_second_uart(void)
{
    portConfig_t cfg;

    makeConfig(&cfg, PORT_PROVIDER_IBUS, 1u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
}

void test_apply_rejects_crsf_uart_out_of_range(void)
{
    portConfig_t cfg;
    uint8_t bytes[] = {CRSF_ADDRESS_FLIGHT_CONTROLLER, 0x18u};

    makeConfig(&cfg, PORT_PROVIDER_CRSF, 2u);
    TEST_ASSERT_FALSE(rxApplyConfig(&cfg));

    fakeUartQueueRx(0u, bytes, (int)sizeof(bytes));
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);
}

void test_apply_rejects_invalid_provider(void)
{
    portConfig_t cfg;

    makeConfig(&cfg, (portProvider_t)PORT_PROVIDER_COUNT, 0u);
    TEST_ASSERT_FALSE(rxApplyConfig(&cfg));
}

void test_apply_null_restores_compile_time_source(void)
{
    static const uint16_t raw[TEST_CHANNELS] = {
        172, 172, 172, 172, 172, 172, 172, 172,
        172, 172, 172, 172, 172, 172, 172, 172
    };
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    portConfig_t cfg;
    int frameLen;

    makeConfig(&cfg, PORT_PROVIDER_CRSF, 0u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    frameLen = buildCrsfFrame(raw, frame);
    TEST_ASSERT_GREATER_THAN_INT(0, frameLen);
    fakeUartQueueRx(0u, frame, frameLen);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);

    TEST_ASSERT_TRUE(rxApplyConfig(NULL));
    TEST_ASSERT_TRUE(rxInit());
    fakeClockSetMs(5000);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_default_source_is_compile_time_ibus);
    RUN_TEST(test_apply_crsf_reads_selected_uart);
    RUN_TEST(test_apply_ibus_uses_slave_data);
    RUN_TEST(test_apply_accepts_ibus_on_second_uart);
    RUN_TEST(test_apply_rejects_crsf_uart_out_of_range);
    RUN_TEST(test_apply_rejects_invalid_provider);
    RUN_TEST(test_apply_null_restores_compile_time_source);
    return UNITY_END();
}
