/*
 * N2 UBX auto-configuration host tests.
 *
 * Contract: docs/fc/components/n2-ubx-config.md section 7.
 * Fixed vectors are the u-blox wire frames for MON-VER, CFG-PRT, CFG-RATE,
 * CFG-NAV5 and CFG-MSG, including their Fletcher checksums.
 */

#include "unity.h"

#include "config/param.h"
#include "fake_uart.h"
#include "fc_log.h"
#include "mock_serial_platform.h"
#include "nav/gnss_uart.h"
#include "nav/nmea.h"
#include "nav/ubx_cfg.h"
#include "uart/serial_port.h"

#include <stdint.h>
#include <string.h>

#define GNSS_TEST_PORT 2u

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    return frame;
}

extern char g_fcLogLast[256];
extern unsigned g_fcLogCount;
void fcLogResetCapture(void);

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

/* Default gps_ublox_nav_hz = 10 -> measRate 100 ms. */
static const uint8_t s_cfgRate[] = {
    0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
    0x64, 0x00, 0x01, 0x00, 0x01, 0x00, 0x7A, 0x12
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
/* CFG step order after MON-VER: PRT, RATE, SBAS, GNSS, NAV5, GGA, RMC. */
static const uint8_t s_cfgStepIds[7] = {
    0x00U, 0x08U, 0x32U, 0x3EU, 0x24U, 0x01U, 0x01U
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

    while (mockSerialPlatformTakeTx(GNSS_TEST_PORT, buf, (int)sizeof(buf)) > 0) {
    }
}

static void assertTx(const uint8_t *expected, int len)
{
    uint8_t buf[128];
    int got = mockSerialPlatformTakeTx(GNSS_TEST_PORT, buf, (int)sizeof(buf));

    TEST_ASSERT_EQUAL_INT(len, got);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buf, (size_t)len);
}

#define TX_CAPTURE_MAX 1024

typedef struct {
    uint8_t data[TX_CAPTURE_MAX];
    int len;
} txCapture_t;

static void captureTx(txCapture_t *cap)
{
    int got;

    while (cap->len < (int)sizeof(cap->data) &&
           (got = mockSerialPlatformTakeTx(GNSS_TEST_PORT, &cap->data[cap->len],
                                 (int)sizeof(cap->data) - cap->len)) > 0) {
        cap->len += got;
    }
}

static const uint8_t *findFrame(const uint8_t *buf, int len, uint8_t cls,
                                uint8_t id, uint16_t *payloadLen)
{
    int pos = 0;

    while (pos + 8 <= len) {
        uint16_t plen;

        if (buf[pos] != 0xB5U || buf[pos + 1] != 0x62U) {
            pos++;
            continue;
        }
        plen = (uint16_t)buf[pos + 4] | (uint16_t)((uint16_t)buf[pos + 5] << 8);
        if (pos + 6 + (int)plen + 2 > len) {
            break;
        }
        if (buf[pos + 2] == cls && buf[pos + 3] == id) {
            if (payloadLen != NULL) {
                *payloadLen = plen;
            }
            return &buf[pos + 6];
        }
        pos += 6 + (int)plen + 2;
    }
    return NULL;
}

static uint32_t readU32Le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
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

static void feedStepReply(uint8_t cfgIndex, bool ack)
{
    uint8_t payload[2] = {0x06U, s_cfgStepIds[cfgIndex]};
    uint8_t frame[16];
    int len = makeFrame(0x05U, ack ? 0x01U : 0x00U, payload, 2U, frame);

    feedBytes(frame, len);
}

static void resetModule(void)
{
    gnssUbxAbort();
    fakeUartReset();
    serialInit();
    mockSerialPlatformReset();
    fcLogResetCapture();
    fakeClockSetMs(1000U);
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(serialOpen(GNSS_TEST_PORT, PORT_FUNCTION_GNSS, 9600u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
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
            feedStepReply(p - 1, true);
        }
        gnssUbxProcess();
        if ((p + 1) < target) {
            advanceMs(20U);
            gnssUbxProcess();
            drainTx();
        }
    }
}

static void runFullSequence(txCapture_t *cap)
{
    int i;

    cap->len = 0;
    TEST_ASSERT_TRUE(gnssUbxInitFromParams());
    gnssUbxProcess();
    captureTx(cap);

    feedBytes(s_verResponse, (int)sizeof(s_verResponse));
    gnssUbxProcess();

    for (i = 0; i < 7; i++) {
        advanceMs(20U);
        gnssUbxProcess();
        captureTx(cap);
        feedStepReply((uint8_t)i, true);
        gnssUbxProcess();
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
    TEST_ASSERT_TRUE(paramSet("gps_auto_config", 1, NULL));
}

void tearDown(void)
{
}

void test_no_tx_before_start(void)
{
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
    TEST_ASSERT_FALSE(gnssUbxIsConfigured());
}

void test_feed_null_and_empty_are_safe(void)
{
    TEST_ASSERT_EQUAL_INT(0, gnssUbxFeedBytes(NULL, 4));
    TEST_ASSERT_EQUAL_INT(0, gnssUbxFeedBytes(s_verResponse, 0));
    TEST_ASSERT_EQUAL_INT(0, gnssUbxFeedBytes(s_verResponse, -1));
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
}

void test_mon_ver_and_cfg_prt_vectors(void)
{
    gnssUbxStart();
    gnssUbxProcess();
    assertTx(s_monVerPoll, (int)sizeof(s_monVerPoll));

    feedBytes(s_verResponse, (int)sizeof(s_verResponse));
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));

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
    reachStep(5);
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgNav5, (int)sizeof(s_cfgNav5));
}

void test_cfg_msg_vectors(void)
{
    reachStep(6);
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgMsgGga, (int)sizeof(s_cfgMsgGga));

    feedStepReply(5U, true);
    gnssUbxProcess();
    advanceMs(20U);
    gnssUbxProcess();
    assertTx(s_cfgMsgRmc, (int)sizeof(s_cfgMsgRmc));
}

void test_full_ack_sequence_configures(void)
{
    reachStep(7);
    advanceMs(20U);
    gnssUbxProcess();
    drainTx();
    feedStepReply(6U, true);
    gnssUbxProcess();
    TEST_ASSERT_TRUE(gnssUbxIsConfigured());
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));

    advanceMs(1000U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
}

void test_nak_at_each_step_aborts(void)
{
    for (int target = 1; target <= 7; target++) {
        resetModule();
        reachStep(target);
        advanceMs(20U);
        gnssUbxProcess();
        drainTx();
        feedStepReply((uint8_t)(target - 1), false);
        gnssUbxProcess();
        TEST_ASSERT_FALSE(gnssUbxIsConfigured());
        advanceMs(1000U);
        gnssUbxProcess();
        TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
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
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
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
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));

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
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));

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
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));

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
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));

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
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));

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
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));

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
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));

    feedValidGga();
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);

    feedBytes(s_ackRate, 10);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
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

void test_auto_config_disabled_emits_no_ubx(void)
{
    txCapture_t cap;

    TEST_ASSERT_TRUE(paramSet("gps_auto_config", 0, NULL));
    TEST_ASSERT_FALSE(gnssUbxInitFromParams());

    cap.len = 0;
    for (int i = 0; i < 4; i++) {
        advanceMs(250U);
        gnssUbxProcess();
    }
    captureTx(&cap);

    TEST_ASSERT_EQUAL_INT(0, cap.len);
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
}

void test_auto_config_enabled_emits_all_steps(void)
{
    txCapture_t cap;
    uint16_t plen = 0;

    runFullSequence(&cap);
    TEST_ASSERT_NOT_NULL(findFrame(cap.data, cap.len, 0x0AU, 0x04U, &plen));
    TEST_ASSERT_NOT_NULL(findFrame(cap.data, cap.len, 0x06U, 0x00U, &plen));
    TEST_ASSERT_NOT_NULL(findFrame(cap.data, cap.len, 0x06U, 0x08U, &plen));
    TEST_ASSERT_NOT_NULL(findFrame(cap.data, cap.len, 0x06U, 0x32U, &plen));
    TEST_ASSERT_NOT_NULL(findFrame(cap.data, cap.len, 0x06U, 0x3EU, &plen));
    TEST_ASSERT_NOT_NULL(findFrame(cap.data, cap.len, 0x06U, 0x24U, &plen));
    TEST_ASSERT_NOT_NULL(findFrame(cap.data, cap.len, 0x06U, 0x01U, &plen));
}

void test_nav_hz_sets_meas_rate(void)
{
    static const uint8_t expected5[] = {
        0xC8, 0x00, 0x01, 0x00, 0x01, 0x00
    };
    uint8_t payload[6];
    txCapture_t cap;
    uint16_t plen = 0;
    const uint8_t *frame;

    TEST_ASSERT_EQUAL_UINT16(6U, ubxCfgBuildRate(payload, 5U));
    TEST_ASSERT_EQUAL_UINT8(200U, payload[0]);
    TEST_ASSERT_EQUAL_UINT8(0U, payload[1]);

    TEST_ASSERT_EQUAL_UINT16(6U, ubxCfgBuildRate(payload, 10U));
    TEST_ASSERT_EQUAL_UINT8(100U, payload[0]);

    /* Out-of-range values clamp instead of dividing by zero or below 5 ms. */
    TEST_ASSERT_EQUAL_UINT16(6U, ubxCfgBuildRate(payload, 0U));
    TEST_ASSERT_EQUAL_UINT8(200U, payload[0]);
    TEST_ASSERT_EQUAL_UINT16(6U, ubxCfgBuildRate(payload, 300U));
    TEST_ASSERT_EQUAL_UINT8(5U, payload[0]);

    TEST_ASSERT_TRUE(paramSet("gps_ublox_nav_hz", 5, NULL));
    runFullSequence(&cap);
    frame = findFrame(cap.data, cap.len, 0x06U, 0x08U, &plen);
    TEST_ASSERT_NOT_NULL(frame);
    TEST_ASSERT_EQUAL_UINT16(6U, plen);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected5, frame, sizeof(expected5));
}

void test_sbas_mode_reflects_in_payload(void)
{
    static const uint8_t expectedWaas[] = {
        0x03, 0x03, 0x03, 0x00, 0x00, 0xA8, 0x04, 0x00
    };
    uint8_t payload[8];
    txCapture_t cap;
    uint16_t plen = 0;
    const uint8_t *frame;

    TEST_ASSERT_EQUAL_UINT16(8U, ubxCfgBuildSbas(payload, 2U));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expectedWaas, payload, sizeof(expectedWaas));

    TEST_ASSERT_EQUAL_UINT16(8U, ubxCfgBuildSbas(payload, 6U));
    TEST_ASSERT_EQUAL_UINT8(2U, payload[0]);
    TEST_ASSERT_EQUAL_UINT8(0U, payload[4]);

    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 2, NULL));
    runFullSequence(&cap);
    frame = findFrame(cap.data, cap.len, 0x06U, 0x32U, &plen);
    TEST_ASSERT_NOT_NULL(frame);
    TEST_ASSERT_EQUAL_UINT16(8U, plen);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expectedWaas, frame, sizeof(expectedWaas));
}

void test_constellation_params_set_cfg_gnss_bits(void)
{
    uint8_t payload[60];
    txCapture_t cap;
    uint16_t plen = 0;
    const uint8_t *frame;

    TEST_ASSERT_EQUAL_UINT16(60U, ubxCfgBuildGnss(payload, false, false, false));
    TEST_ASSERT_EQUAL_UINT8(7U, payload[3]);
    TEST_ASSERT_EQUAL_UINT32(0x00010000UL, readU32Le(&payload[24]));
    TEST_ASSERT_EQUAL_UINT32(0x00010000UL, readU32Le(&payload[32]));
    TEST_ASSERT_EQUAL_UINT32(0x00010000UL, readU32Le(&payload[56]));

    TEST_ASSERT_EQUAL_UINT16(60U, ubxCfgBuildGnss(payload, true, false, false));
    TEST_ASSERT_EQUAL_UINT32(0x00010001UL, readU32Le(&payload[24]));
    TEST_ASSERT_EQUAL_UINT32(0x00010000UL, readU32Le(&payload[32]));

    TEST_ASSERT_EQUAL_UINT16(60U, ubxCfgBuildGnss(payload, false, true, false));
    TEST_ASSERT_EQUAL_UINT32(0x00010001UL, readU32Le(&payload[32]));

    TEST_ASSERT_EQUAL_UINT16(60U, ubxCfgBuildGnss(payload, false, false, true));
    TEST_ASSERT_EQUAL_UINT32(0x00010001UL, readU32Le(&payload[56]));

    TEST_ASSERT_TRUE(paramSet("gps_ublox_use_galileo", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("gps_ublox_use_beidou", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("gps_ublox_use_glonass", 1, NULL));
    runFullSequence(&cap);
    frame = findFrame(cap.data, cap.len, 0x06U, 0x3EU, &plen);
    TEST_ASSERT_NOT_NULL(frame);
    TEST_ASSERT_EQUAL_UINT16(60U, plen);
    TEST_ASSERT_EQUAL_UINT32(0x00010001UL, readU32Le(&frame[24]));
    TEST_ASSERT_EQUAL_UINT32(0x00010001UL, readU32Le(&frame[32]));
    TEST_ASSERT_EQUAL_UINT32(0x00010001UL, readU32Le(&frame[56]));
}

void test_auto_baud_notice_is_once(void)
{
    TEST_ASSERT_TRUE(paramSet("gps_auto_baud", 0, NULL));
    (void)gnssUbxInitFromParams();

    fcLogResetCapture();
    TEST_ASSERT_TRUE(paramSet("gps_auto_baud", 1, NULL));
    (void)gnssUbxInitFromParams();
    (void)gnssUbxInitFromParams();
    TEST_ASSERT_EQUAL_UINT(1U, g_fcLogCount);
    TEST_ASSERT_EQUAL_STRING("gps: autobaud not implemented, using the port baud\n",
                             g_fcLogLast);

    TEST_ASSERT_TRUE(paramSet("gps_auto_baud", 0, NULL));
    fcLogResetCapture();
    (void)gnssUbxInitFromParams();
    (void)gnssUbxInitFromParams();
    TEST_ASSERT_EQUAL_UINT(0U, g_fcLogCount);
}

void test_provider_selection_is_latched(void)
{
    fcLogResetCapture();
    TEST_ASSERT_TRUE(gnssParserSelect(GPS_PROVIDER_NMEA));
    TEST_ASSERT_EQUAL_UINT(0U, g_fcLogCount);

    TEST_ASSERT_TRUE(gnssParserSelect(GPS_PROVIDER_UBLOX));
    TEST_ASSERT_EQUAL_UINT(1U, g_fcLogCount);
    TEST_ASSERT_EQUAL_STRING("gps: UBX parser not implemented\n", g_fcLogLast);

    TEST_ASSERT_TRUE(gnssParserSelect(GPS_PROVIDER_UBLOX7));
    TEST_ASSERT_EQUAL_UINT(1U, g_fcLogCount);

    TEST_ASSERT_FALSE(gnssParserSelect(GPS_PROVIDER_MSP));
    TEST_ASSERT_FALSE(gnssParserSelect(GPS_PROVIDER_FAKE));
}

void test_gps_provider_rejects_msp_and_fake(void)
{
    int32_t applied = 0;
    const char *reason = NULL;

    TEST_ASSERT_FALSE(paramSetChecked("gps_provider", 2, &applied, &reason));
    TEST_ASSERT_EQUAL_STRING("gps_provider MSP/FAKE not supported", reason);

    reason = NULL;
    TEST_ASSERT_FALSE(paramSetChecked("gps_provider", 4, &applied, &reason));
    TEST_ASSERT_EQUAL_STRING("gps_provider MSP/FAKE not supported", reason);

    reason = NULL;
    TEST_ASSERT_TRUE(paramSetChecked("gps_provider", 3, &applied, &reason));
    TEST_ASSERT_EQUAL_INT(3, applied);
    TEST_ASSERT_NULL(reason);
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
    RUN_TEST(test_auto_config_disabled_emits_no_ubx);
    RUN_TEST(test_auto_config_enabled_emits_all_steps);
    RUN_TEST(test_nav_hz_sets_meas_rate);
    RUN_TEST(test_sbas_mode_reflects_in_payload);
    RUN_TEST(test_constellation_params_set_cfg_gnss_bits);
    RUN_TEST(test_auto_baud_notice_is_once);
    RUN_TEST(test_provider_selection_is_latched);
    RUN_TEST(test_gps_provider_rejects_msp_and_fake);
    return UNITY_END();
}
