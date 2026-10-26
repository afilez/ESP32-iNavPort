/*
 * N2 UBX auto-configuration host tests.
 *
 * Contract: docs/fc/components/n2-ubx-config.md section 7.
 * Fixed vectors are the u-blox wire frames for MON-VER, CFG-PRT, CFG-RATE,
 * CFG-NAV5 and CFG-MSG, including their Fletcher checksums.
 */

#include "unity.h"

#include "fake_uart.h"
#include "nav/gnss_uart.h"
#include "nav/nmea.h"
#include "nav/ubx_cfg.h"

#include <stdint.h>
#include <string.h>

static const uint8_t s_monVerPoll[] = {
    0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34
};

static const uint8_t s_verResponse[] = {
    0xB5, 0x62, 0x0A, 0x04, 0x20, 0x00,
    0x52, 0x4F, 0x4D, 0x20, 0x43, 0x4F, 0x52, 0x45, 0x20, 0x33,
    0x2E, 0x30, 0x31, 0x20, 0x28, 0x31, 0x30, 0x37, 0x38, 0x38,
    0x38, 0x29, 0x00, 0x30, 0x30, 0x30, 0x38, 0x30, 0x30, 0x30,
    0x30, 0x00, 0x80, 0x17
};

static const uint8_t s_cfgPrt[] = {
    0xB5, 0x62, 0x06, 0x00, 0x14, 0x00,
    0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00, 0x80, 0x25,
    0x00, 0x00, 0x03, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x9E, 0x95
};

static const uint8_t s_cfgRate[] = {
    0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
    0xC8, 0x00, 0x01, 0x00, 0x01, 0x00, 0xDE, 0x6A
};

static const uint8_t s_cfgNav5[] = {
    0xB5, 0x62, 0x06, 0x24, 0x24, 0x00,
    0x01, 0x00, 0x07, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x56, 0xD6
};

static const uint8_t s_cfgMsgGga[] = {
    0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x00, 0x01, 0xFB, 0x10
};

static const uint8_t s_cfgMsgRmc[] = {
    0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x04, 0x01, 0xFF, 0x18
};

static const uint8_t s_ackPrt[] = {
    0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x00, 0x0E, 0x37
};
static const uint8_t s_ackRate[] = {
    0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x08, 0x16, 0x3F
};
static const uint8_t s_ackNav5[] = {
    0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x24, 0x32, 0x5B
};
static const uint8_t s_ackGga[] = {
    0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x01, 0x0F, 0x38
};
static const uint8_t s_ackRmc[] = {
    0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x01, 0x0F, 0x38
};
static const uint8_t s_nakPrt[] = {
    0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, 0x06, 0x00, 0x0D, 0x32
};
static const uint8_t s_nakRate[] = {
    0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, 0x06, 0x08, 0x15, 0x3A
};
static const uint8_t s_nakNav5[] = {
    0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, 0x06, 0x24, 0x31, 0x56
};
static const uint8_t s_nakGga[] = {
    0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, 0x06, 0x01, 0x0E, 0x33
};
static const uint8_t s_nakRmc[] = {
    0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, 0x06, 0x01, 0x0E, 0x33
};

static const uint8_t *const s_acks[5] = {
    s_ackPrt, s_ackRate, s_ackNav5, s_ackGga, s_ackRmc
};
static const uint8_t *const s_naks[5] = {
    s_nakPrt, s_nakRate, s_nakNav5, s_nakGga, s_nakRmc
};

static void advanceMs(uint32_t ms)
{
    fakeClockSetMs(fakeClockGetMs() + ms);
}

static void feedBytes(const uint8_t *data, int len)
{
    TEST_ASSERT_EQUAL_INT(len, gnssUbxFeedBytes(data, len));
}

static void drainTx(void)
{
    uint8_t buf[64];

    while (fakeUartTakeTx(GNSS_UART_PORT, buf, (int)sizeof(buf)) > 0) {
    }
}

static void assertTx(const uint8_t *expected, int len)
{
    uint8_t buf[128];
    int got = fakeUartTakeTx(GNSS_UART_PORT, buf, (int)sizeof(buf));

    TEST_ASSERT_EQUAL_INT(len, got);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, (size_t)len);
}

static int makeFrame(uint8_t cls, uint8_t id, const uint8_t *payload,
                     uint16_t len, uint8_t *out)
{
    uint8_t ckA = 0U;
    uint8_t ckB = 0U;
    int pos = 0;

    out[pos++] = 0xB5U;
    out[pos++] = 0x62U;
    out[pos++] = cls;
    out[pos++] = id;
    out[pos++] = (uint8_t)(len & 0xFFU);
    out[pos++] = (uint8_t)((len >> 8) & 0xFFU);
    if (len > 0U) {
        memcpy(&out[pos], payload, len);
    }
    pos += (int)len;

    ckA = (uint8_t)(ckA + cls);
    ckB = (uint8_t)(ckB + ckA);
    ckA = (uint8_t)(ckA + id);
    ckB = (uint8_t)(ckB + ckA);
    ckA = (uint8_t)(ckA + (uint8_t)(len & 0xFFU));
    ckB = (uint8_t)(ckB + ckA);
    ckA = (uint8_t)(ckA + (uint8_t)((len >> 8) & 0xFFU));
    ckB = (uint8_t)(ckB + ckA);
    for (uint16_t i = 0U; i < len; i++) {
        ckA = (uint8_t)(ckA + payload[i]);
        ckB = (uint8_t)(ckB + ckA);
    }
    out[pos++] = ckA;
    out[pos++] = ckB;
    return pos;
}

static void resetModule(void)
{
    gnssUbxAbort();
    fakeUartReset();
    fakeClockSetMs(1000U);
    TEST_ASSERT_TRUE(gnssUartInit(true));
    TEST_ASSERT_TRUE(gnssInit());
}

static void reachStep(int target)
{
    gnssUbxStart();
    gnssUbxProcess();
    drainTx();
    for (int p = 0; p < target; p++) {
        if (p == 0) {
            feedBytes(s_verResponse, (int)sizeof(s_verResponse));
        } else {
            feedBytes(s_acks[p - 1], 10);
        }
        gnssUbxProcess();
        if ((p + 1) < target) {
            advanceMs(20U);
            gnssUbxProcess();
            drainTx();
        }
    }
}

static void feedValidGga(void)
{
    static const char sentence[] =
        "$GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,*44\r\n";

    TEST_ASSERT_EQUAL_INT((int)(sizeof(sentence) - 1U),
                          gnssFeedBytes((const uint8_t *)sentence,
                                        (int)(sizeof(sentence) - 1U)));
}

void setUp(void)
{
    resetModule();
}

void tearDown(void)
{
}

void test_no_tx_before_start(void)
{
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));
    TEST_ASSERT_FALSE(gnssUbxIsConfigured());
}

void test_feed_null_and_empty_are_safe(void)
{
    TEST_ASSERT_EQUAL_INT(0, gnssUbxFeedBytes(NULL, 4));
    TEST_ASSERT_EQUAL_INT(0, gnssUbxFeedBytes(s_verResponse, 0));
    TEST_ASSERT_EQUAL_INT(0, gnssUbxFeedBytes(s_verResponse, -1));
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));
}

void test_mon_ver_and_cfg_prt_vectors(void)
{
    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    feedBytes(s_verResponse, (int)sizeof(s_verResponse));
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));

    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgPrt, (int)sizeof(s_cfgPrt));
}

void test_cfg_rate_vector(void)
{
    reachStep(2);
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgRate, (int)sizeof(s_cfgRate));
}

void test_cfg_nav5_vector(void)
{
    reachStep(3);
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgNav5, (int)sizeof(s_cfgNav5));
}

void test_cfg_msg_vectors(void)
{
    reachStep(4);
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgMsgGga, (int)sizeof(s_cfgMsgGga));

    feedBytes(s_ackGga, 10);
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgMsgRmc, (int)sizeof(s_cfgMsgRmc));
}

void test_full_ack_sequence_configures(void)
{
    reachStep(5);
    advanceMs(20U);
    gnssUbxProcess();
    drainTx();
    feedBytes(s_ackRmc, 10);
    gnssUbxProcess();
    TEST_ASSERT_TRUE(gnssUbxIsConfigured());
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));

    advanceMs(1000U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));
}

void test_nak_at_each_step_aborts(void)
{
    for (int target = 1; target <= 5; target++) {
        resetModule();
        reachStep(target);
        advanceMs(20U);
        gnssUbxProcess();
        drainTx();
        feedBytes(s_naks[target - 1], 10);
        gnssUbxProcess();
        TEST_ASSERT_FALSE(gnssUbxIsConfigured());
        advanceMs(1000U);
        gnssUbxProcess();
        TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));
    }
}

void test_timeout_retries_three_then_aborts(void)
{
    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    for (int retry = 0; retry < 3; retry++) {
        advanceMs(201U);
        gnssUbxProcess();
        assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));
    }

    advanceMs(201U);
    gnssUbxProcess();
    TEST_ASSERT_FALSE(gnssUbxIsConfigured());
    advanceMs(1000U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));
}

void test_ack_for_wrong_step_is_ignored(void)
{
    reachStep(1);
    advanceMs(20U);
    gnssUbxProcess();
    drainTx();

    feedBytes(s_ackRate, 10);
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));

    feedBytes(s_ackPrt, 10);
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgRate, (int)sizeof(s_cfgRate));
}

void test_version_ack_does_not_advance(void)
{
    uint8_t payload[2] = {0x0AU, 0x04U};
    uint8_t frame[16];
    int len = makeFrame(0x05U, 0x01U, payload, 2U, frame);

    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    feedBytes(frame, len);
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));

    feedBytes(s_verResponse, (int)sizeof(s_verResponse));
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgPrt, (int)sizeof(s_cfgPrt));
}

void test_bad_sync_pair_is_rejected(void)
{
    static const uint8_t bad[] = {0xB5U, 0x63U, 0x00U, 0x01U, 0xB5U};

    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    feedBytes(bad, (int)sizeof(bad));
    feedBytes(s_verResponse, (int)sizeof(s_verResponse));
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgPrt, (int)sizeof(s_cfgPrt));
}

void test_wrong_class_id_is_rejected(void)
{
    uint8_t frame[16];
    int len = makeFrame(0x0AU, 0x05U, NULL, 0U, frame);

    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    feedBytes(frame, len);
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));

    feedBytes(s_verResponse, (int)sizeof(s_verResponse));
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgPrt, (int)sizeof(s_cfgPrt));
}

void test_wrong_payload_length_is_rejected(void)
{
    uint8_t payload[3] = {0x06U, 0x00U, 0x00U};
    uint8_t frame[16];
    int len = makeFrame(0x05U, 0x01U, payload, 3U, frame);

    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    feedBytes(frame, len);
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));

    feedBytes(s_verResponse, (int)sizeof(s_verResponse));
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgPrt, (int)sizeof(s_cfgPrt));
}

void test_bad_checksum_is_rejected(void)
{
    uint8_t bad[sizeof(s_verResponse)];

    memcpy(bad, s_verResponse, sizeof(bad));
    bad[sizeof(bad) - 1U] ^= 0xFFU;

    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    feedBytes(bad, (int)sizeof(bad));
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));

    feedBytes(s_verResponse, (int)sizeof(s_verResponse));
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgPrt, (int)sizeof(s_cfgPrt));
}

void test_header_length_129_is_discarded(void)
{
    static const uint8_t overlong[] = {0xB5U, 0x62U, 0x0AU, 0x04U, 0x81U, 0x00U};

    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    feedBytes(overlong, (int)sizeof(overlong));
    feedBytes(s_verResponse, (int)sizeof(s_verResponse));
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgPrt, (int)sizeof(s_cfgPrt));
}

void test_non_hex_version_aborts(void)
{
    uint8_t payload[30];
    uint8_t frame[48];
    int len;

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "ZZZZ", 4U);
    len = makeFrame(0x0AU, 0x04U, payload, (uint16_t)sizeof(payload), frame);

    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    feedBytes(frame, len);
    gnssUbxProcess();
    TEST_ASSERT_FALSE(gnssUbxIsConfigured());

    advanceMs(1000U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));

    feedValidGga();
    gnssFix_t fix;
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
}

void test_abort_mid_step_returns_to_nmea(void)
{
    gnssFix_t fix;

    reachStep(2);
    gnssUbxAbort();
    gnssUbxProcess();
    TEST_ASSERT_FALSE(gnssUbxIsConfigured());
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));

    feedValidGga();
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);

    feedBytes(s_ackRate, 10);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, fakeUartTxPending(GNSS_UART_PORT));
}

void test_fourth_timeout_keeps_nmea_running(void)
{
    gnssFix_t fix;

    gnssUbxStart();
    gnssUbxProcess();
    drainTx();

    for (int retry = 0; retry < 4; retry++) {
        advanceMs(201U);
        gnssUbxProcess();
    }
    TEST_ASSERT_FALSE(gnssUbxIsConfigured());

    feedValidGga();
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_no_tx_before_start);
    RUN_TEST(test_feed_null_and_empty_are_safe);
    RUN_TEST(test_mon_ver_and_cfg_prt_vectors);
    RUN_TEST(test_cfg_rate_vector);
    RUN_TEST(test_cfg_nav5_vector);
    RUN_TEST(test_cfg_msg_vectors);
    RUN_TEST(test_full_ack_sequence_configures);
    RUN_TEST(test_nak_at_each_step_aborts);
    RUN_TEST(test_timeout_retries_three_then_aborts);
    RUN_TEST(test_ack_for_wrong_step_is_ignored);
    RUN_TEST(test_version_ack_does_not_advance);
    RUN_TEST(test_bad_sync_pair_is_rejected);
    RUN_TEST(test_wrong_class_id_is_rejected);
    RUN_TEST(test_wrong_payload_length_is_rejected);
    RUN_TEST(test_bad_checksum_is_rejected);
    RUN_TEST(test_header_length_129_is_discarded);
    RUN_TEST(test_non_hex_version_aborts);
    RUN_TEST(test_abort_mid_step_returns_to_nmea);
    RUN_TEST(test_fourth_timeout_keeps_nmea_running);
    return UNITY_END();
}
