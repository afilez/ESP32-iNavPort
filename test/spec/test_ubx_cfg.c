/*
 * T10 UBX version-aware configuration sequence host tests.
 *
 * Reference: iNav 8.0 src/main/io/gps_ublox.c:896-1135,1180-1240.
 */

#include "unity.h"

#include "config/param.h"
#include "fake_uart.h"
#include "mock_serial_platform.h"
#include "nav/gnss_uart.h"
#include "nav/ubx_cfg.h"
#include "nav/ubx_parse.h"
#include "uart/serial_port.h"
#include "uart/uart_config.h"

#include <string.h>

#define GNSS_TEST_PORT 2u
#define FRAME_CAP 1600

static uint32_t s_now;

static uint16_t buildFrame(uint8_t cls, uint8_t id, const uint8_t *payload,
                           uint16_t len, uint8_t *out)
{
    uint8_t a = 0U;
    uint8_t b = 0U;
    uint16_t pos = 0U;

    out[pos++] = 0xB5U;
    out[pos++] = 0x62U;
    out[pos++] = cls;
    out[pos++] = id;
    out[pos++] = (uint8_t)(len & 0xFFU);
    out[pos++] = (uint8_t)(len >> 8);
    for (uint16_t i = 0U; i < len; i++) {
        out[pos++] = payload[i];
    }
    for (uint16_t i = 2U; i < pos; i++) {
        a = (uint8_t)(a + out[i]);
        b = (uint8_t)(b + a);
    }
    out[pos++] = a;
    out[pos++] = b;
    return pos;
}

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    return frame;
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    fakeUartReset();
    serialInit();
    mockSerialPlatformReset();
    s_now = 1000U;
    fakeClockSetMs(s_now);
    TEST_ASSERT_TRUE(serialOpen(GNSS_TEST_PORT, PORT_FUNCTION_GNSS, 9600u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(gnssUartInit(true));
    ubxParseReset();
    gnssUbxAbort();
}

void tearDown(void)
{
}

static void advance(uint32_t ms)
{
    s_now += ms;
    fakeClockSetMs(s_now);
}

static int nextFrame(uint8_t *out)
{
    for (int i = 0; i < 6; i++) {
        advance(20U);
        gnssUbxProcess();
        int n = mockSerialPlatformTakeTx(GNSS_TEST_PORT, out, FRAME_CAP);
        if (n > 0) {
            return n;
        }
    }
    return 0;
}

static void expectFrame(const uint8_t *frame, int n, uint8_t cls, uint8_t id,
                        uint16_t len)
{
    TEST_ASSERT_GREATER_THAN(6, n);
    TEST_ASSERT_EQUAL_UINT8(0xB5U, frame[0]);
    TEST_ASSERT_EQUAL_UINT8(0x62U, frame[1]);
    TEST_ASSERT_EQUAL_UINT8(cls, frame[2]);
    TEST_ASSERT_EQUAL_UINT8(id, frame[3]);
    TEST_ASSERT_EQUAL_UINT16(len, (uint16_t)(frame[4] | (frame[5] << 8)));
    TEST_ASSERT_EQUAL_INT(len + 8, n);
}

static void feedMonVer(const char *hw, const char *prot)
{
    uint8_t payload[70] = {0};
    uint8_t frame[96];
    uint16_t len;

    memcpy(&payload[30], hw, 8U);
    memcpy(&payload[40], prot, strlen(prot));
    len = buildFrame(0x0AU, 0x04U, payload, sizeof(payload), frame);
    TEST_ASSERT_EQUAL_INT(len, ubxParseFeed(frame, len));
}

static void feedMonGnss(uint8_t supported, uint8_t max)
{
    uint8_t payload[8] = {0};
    uint8_t frame[16];
    uint16_t len;

    payload[1] = supported;
    payload[4] = max;
    len = buildFrame(0x0AU, 0x28U, payload, sizeof(payload), frame);
    (void)ubxParseFeed(frame, len);
}

static void feedAck(uint8_t cls, uint8_t id, bool nak)
{
    uint8_t payload[2] = {cls, id};
    uint8_t frame[10];
    uint16_t len = buildFrame(0x05U, nak ? 0x00U : 0x01U, payload, 2U, frame);

    (void)ubxParseFeed(frame, len);
}

static void ackFrame(const uint8_t *frame)
{
    feedAck(frame[2], frame[3], false);
}

void test_auto_config_disabled_emits_nothing(void)
{
    int32_t applied = -1;
    uint8_t frame[FRAME_CAP];

    TEST_ASSERT_TRUE(paramSet("gps_auto_config", 0, &applied));
    TEST_ASSERT_FALSE(gnssUbxInitFromParams());
    advance(50U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame,
                                                      FRAME_CAP));
}

void test_dyn_model_param_change_is_live(void)
{
    uint8_t frame[FRAME_CAP];
    int n;
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_dyn_model", 5, &applied));
    TEST_ASSERT_EQUAL_INT32(5, applied);
    TEST_ASSERT_TRUE(gnssUbxStart());
    n = nextFrame(frame);
    expectFrame(frame, n, 0x0AU, 0x04U, 0U);

    feedMonVer("00190000", "PROTVER=27.11");
    n = nextFrame(frame);
    expectFrame(frame, n, 0x0AU, 0x28U, 0U);

    feedMonGnss(0x0EU, 4U);
    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x8AU, 14U);
    TEST_ASSERT_EQUAL_UINT8(5U, frame[14]);
}

void test_valset_sequence_has_five_groups(void)
{
    uint8_t frame[FRAME_CAP];
    int n;

    TEST_ASSERT_TRUE(gnssUbxStart());
    n = nextFrame(frame);
    expectFrame(frame, n, 0x0AU, 0x04U, 0U);

    feedMonVer("00190000", "PROTVER=27.11");
    n = nextFrame(frame);
    expectFrame(frame, n, 0x0AU, 0x28U, 0U);

    feedMonGnss(0x0EU, 4U);

    n = nextFrame(frame); /* dynamic model VALSET, 2 keys */
    expectFrame(frame, n, 0x06U, 0x8AU, 14U);
    TEST_ASSERT_EQUAL_HEX32(0x20110021UL,
        (uint32_t)frame[10] | ((uint32_t)frame[11] << 8) |
        ((uint32_t)frame[12] << 16) | ((uint32_t)frame[13] << 24));
    ackFrame(frame);

    n = nextFrame(frame); /* NMEA VALSET, 5 keys */
    expectFrame(frame, n, 0x06U, 0x8AU, 29U);
    ackFrame(frame);

    n = nextFrame(frame); /* UBX VALSET, 7 keys */
    expectFrame(frame, n, 0x06U, 0x8AU, 39U);
    ackFrame(frame);

    n = nextFrame(frame); /* RATE VALSET U2, 2 keys */
    expectFrame(frame, n, 0x06U, 0x8AU, 16U);
    ackFrame(frame);

    n = nextFrame(frame); /* SBAS */
    expectFrame(frame, n, 0x06U, 0x16U, 8U);
    ackFrame(frame);

    n = nextFrame(frame); /* M8/M9 CFG-GNSS, SBAS only by default */
    expectFrame(frame, n, 0x06U, 0x3EU, 12U);
    TEST_ASSERT_EQUAL_UINT8(1U, frame[9]);
    ackFrame(frame);
    advance(20U);
    gnssUbxProcess();

    TEST_ASSERT_TRUE(gnssUbxIsConfigured());
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame,
                                                      FRAME_CAP));
}

void test_m8_sequence_uses_six_nmea_and_eight_ubx_frames(void)
{
    uint8_t frame[FRAME_CAP];
    int n;

    TEST_ASSERT_TRUE(gnssUbxStart());
    (void)nextFrame(frame);
    feedMonVer("00080000", "PROTVER=15.00");
    (void)nextFrame(frame); /* MON-GNSS */
    feedMonGnss(0x0EU, 3U);

    n = nextFrame(frame); /* CFG-NAV5 */
    expectFrame(frame, n, 0x06U, 0x24U, 36U);
    ackFrame(frame);

    for (int i = 0; i < 6; i++) {
        n = nextFrame(frame);
        expectFrame(frame, n, 0x06U, 0x01U, 3U);
        TEST_ASSERT_EQUAL_UINT8(0xF0U, frame[6]);
        if (i == 5) {
            TEST_ASSERT_EQUAL_UINT8(0x05U, frame[7]); /* VGS, not VTG */
        }
        ackFrame(frame);
    }

    for (int i = 0; i < 8; i++) {
        n = nextFrame(frame);
        expectFrame(frame, n, 0x06U, 0x01U, 3U);
        TEST_ASSERT_EQUAL_UINT8(0x01U, frame[6]);
        ackFrame(frame);
    }

    n = nextFrame(frame); /* CFG-RATE */
    expectFrame(frame, n, 0x06U, 0x08U, 6U);
    ackFrame(frame);

    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x16U, 8U);
    ackFrame(frame);

    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x3EU, 12U);
    ackFrame(frame);
    advance(20U);
    gnssUbxProcess();

    TEST_ASSERT_TRUE(gnssUbxIsConfigured());
}

void test_old_sequence_omits_m9_and_gnss_steps(void)
{
    uint8_t frame[FRAME_CAP];
    int n;
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_ublox_nav_hz", 20, &applied));
    TEST_ASSERT_TRUE(gnssUbxStart());
    n = nextFrame(frame);
    expectFrame(frame, n, 0x0AU, 0x04U, 0U);
    feedMonVer("00040007", "PROTVER=14.00");

    n = nextFrame(frame); /* NAV5 directly: no MON-GNSS for M7 */
    expectFrame(frame, n, 0x06U, 0x24U, 36U);
    ackFrame(frame);

    for (int i = 0; i < 6; i++) {
        n = nextFrame(frame);
        expectFrame(frame, n, 0x06U, 0x01U, 3U);
        ackFrame(frame);
    }

    for (int i = 0; i < 6; i++) {
        static const uint8_t ids[6] = {0x02U, 0x03U, 0x06U, 0x12U, 0x21U,
                                       0x30U};
        static const uint8_t rates[6] = {1U, 1U, 1U, 1U, 10U, 0U};

        n = nextFrame(frame);
        expectFrame(frame, n, 0x06U, 0x01U, 3U);
        TEST_ASSERT_EQUAL_UINT8(0x01U, frame[6]); /* NAV class */
        TEST_ASSERT_EQUAL_UINT8(ids[i], frame[7]);
        TEST_ASSERT_EQUAL_UINT8(rates[i], frame[8]);
        ackFrame(frame);
    }

    n = nextFrame(frame); /* RATE 5 Hz */
    expectFrame(frame, n, 0x06U, 0x08U, 6U);
    TEST_ASSERT_EQUAL_UINT8(200U, frame[6]);
    TEST_ASSERT_EQUAL_UINT8(0U, frame[7]);
    ackFrame(frame);
    advance(20U);
    gnssUbxProcess();
    {
        int32_t navHz = 0;
        TEST_ASSERT_TRUE(paramGet("gps_ublox_nav_hz", &navHz));
        TEST_ASSERT_EQUAL_INT32(10, navHz);
    }

    n = nextFrame(frame); /* SBAS */
    expectFrame(frame, n, 0x06U, 0x16U, 8U);
    ackFrame(frame);
    advance(20U);
    gnssUbxProcess();

    TEST_ASSERT_TRUE(gnssUbxIsConfigured());
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame,
                                                      FRAME_CAP));
}

void test_rate_nak_falls_back_to_five_hz(void)
{
    uint8_t frame[FRAME_CAP];
    int n;

    TEST_ASSERT_TRUE(gnssUbxStart());
    (void)nextFrame(frame);
    feedMonVer("00080000", "PROTVER=15.00");
    (void)nextFrame(frame);
    feedMonGnss(0x0EU, 3U);
    (void)nextFrame(frame); /* NAV5 */
    ackFrame(frame);
    for (int i = 0; i < 6; i++) {
        (void)nextFrame(frame);
        ackFrame(frame);
    }
    for (int i = 0; i < 8; i++) {
        (void)nextFrame(frame);
        ackFrame(frame);
    }

    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x08U, 6U);
    TEST_ASSERT_EQUAL_UINT8(100U, frame[6]); /* 10 Hz */
    feedAck(frame[2], frame[3], true);

    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x08U, 6U);
    TEST_ASSERT_EQUAL_UINT8(200U, frame[6]); /* fallback 5 Hz */
    ackFrame(frame);

    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x16U, 8U);
}

void test_gnss_nak_resets_constellation_params(void)
{
    uint8_t frame[FRAME_CAP];
    int n;
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_ublox_use_galileo", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_ublox_use_beidou", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_ublox_use_glonass", 1, &applied));

    TEST_ASSERT_TRUE(gnssUbxStart());
    (void)nextFrame(frame);
    feedMonVer("00190000", "PROTVER=27.11");
    (void)nextFrame(frame);
    feedMonGnss(0x0EU, 4U);
    (void)nextFrame(frame); /* dyn */
    ackFrame(frame);
    /* NMEA + UBX + RATE + SBAS */
    for (int i = 0; i < 4; i++) {
        (void)nextFrame(frame);
        ackFrame(frame);
    }

    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x3EU, 36U);
    feedAck(frame[2], frame[3], true);
    advance(20U);
    gnssUbxProcess();

    TEST_ASSERT_TRUE(gnssUbxIsConfigured());
    {
        int32_t value = 1;
        TEST_ASSERT_TRUE(paramGet("gps_ublox_use_galileo", &value));
        TEST_ASSERT_EQUAL_INT32(0, value);
        TEST_ASSERT_TRUE(paramGet("gps_ublox_use_beidou", &value));
        TEST_ASSERT_EQUAL_INT32(0, value);
        TEST_ASSERT_TRUE(paramGet("gps_ublox_use_glonass", &value));
        TEST_ASSERT_EQUAL_INT32(0, value);
    }
}

void test_parse_feed_boundaries_are_unchanged(void)
{
    uint8_t frame[8];

    TEST_ASSERT_EQUAL_INT(0, ubxParseFeed(NULL, 8));
    TEST_ASSERT_EQUAL_INT(0, ubxParseFeed(frame, 0));
    TEST_ASSERT_EQUAL_INT(0, ubxParseFeed(frame, -1));
}

void test_builders_keep_documented_lengths(void)
{
    uint8_t payload[128];

    TEST_ASSERT_EQUAL_UINT16(6U, ubxCfgBuildRate(payload, 10U));
    TEST_ASSERT_EQUAL_UINT16(8U, ubxCfgBuildSbas(payload, 6U));
    TEST_ASSERT_EQUAL_UINT16(12U,
        ubxCfgBuildGnss(payload, false, false, false, 0U));
    TEST_ASSERT_EQUAL_UINT8(1U, payload[3]);
    TEST_ASSERT_EQUAL_UINT16(20U,
        ubxCfgBuildGnss(payload, true, false, false, UBX_CAP_GALILEO));
    TEST_ASSERT_EQUAL_UINT8(2U, payload[3]);
    TEST_ASSERT_EQUAL_UINT16(36U, ubxCfgBuildGnss(payload, true, true, true,
        UBX_CAP_GALILEO | UBX_CAP_BEIDOU | UBX_CAP_GLONASS));
    TEST_ASSERT_EQUAL_UINT8(4U, payload[3]);
}

void test_gnss_payload_sbas_only(void)
{
    uint8_t payload[128];
    int32_t applied = -1;
    static const uint8_t expected[12] = {
        0x00U, 0x00U, 0xFFU, 0x01U,
        0x01U, 0x01U, 0x03U, 0x00U, 0x01U, 0x00U, 0x01U, 0x00U
    };

    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 0, &applied));
    TEST_ASSERT_EQUAL_UINT16(12U,
        ubxCfgBuildGnss(payload, true, true, true, 0U));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, payload, 12U);
}

void test_gnss_payload_gates_on_capability_and_parameter(void)
{
    uint8_t payload[128];
    int32_t applied = -1;
    static const uint8_t expected[20] = {
        0x00U, 0x00U, 0xFFU, 0x02U,
        0x01U, 0x01U, 0x03U, 0x00U, 0x01U, 0x00U, 0x01U, 0x00U,
        0x02U, 0x04U, 0x08U, 0x00U, 0x01U, 0x00U, 0x01U, 0x00U
    };

    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 0, &applied));
    TEST_ASSERT_EQUAL_UINT16(12U,
        ubxCfgBuildGnss(payload, false, false, false, UBX_CAP_GALILEO));
    TEST_ASSERT_EQUAL_UINT8(1U, payload[3]);
    TEST_ASSERT_EQUAL_UINT16(20U,
        ubxCfgBuildGnss(payload, true, false, false, UBX_CAP_GALILEO));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, payload, 20U);
}

void test_gnss10_payload_is_twelve_keys(void)
{
    uint8_t payload[128];
    int32_t applied = -1;
    static const uint32_t keys[12] = {
        0x10310020UL, 0x10310005UL, 0x10310021UL, 0x10310007UL,
        0x10310022UL, 0x1031000DUL, 0x1031000FUL, 0x10310024UL,
        0x10310012UL, 0x10310014UL, 0x10310025UL, 0x10310018UL};
    static const uint8_t values[12] = {
        0U, 0U, 1U, 1U, 1U, 1U, 0U, 1U, 1U, 1U, 0U, 0U};

    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 6, &applied));
    TEST_ASSERT_EQUAL_UINT16(64U,
        ubxCfgBuildGnss10(payload, true, true, false));
    TEST_ASSERT_EQUAL_UINT8(0x01U, payload[0]);
    TEST_ASSERT_EQUAL_UINT8(0x01U, payload[1]);
    TEST_ASSERT_EQUAL_UINT8(0x00U, payload[2]);
    TEST_ASSERT_EQUAL_UINT8(0x00U, payload[3]);
    for (int i = 0; i < 12; i++) {
        uint16_t base = (uint16_t)(4 + i * 5);

        TEST_ASSERT_EQUAL_HEX8((uint8_t)(keys[i] & 0xFFU), payload[base]);
        TEST_ASSERT_EQUAL_HEX8((uint8_t)((keys[i] >> 8) & 0xFFU),
                               payload[base + 1]);
        TEST_ASSERT_EQUAL_HEX8((uint8_t)((keys[i] >> 16) & 0xFFU),
                               payload[base + 2]);
        TEST_ASSERT_EQUAL_HEX8((uint8_t)((keys[i] >> 24) & 0xFFU),
                               payload[base + 3]);
        TEST_ASSERT_EQUAL_UINT8(values[i], payload[base + 4]);
    }

    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 0, &applied));
    TEST_ASSERT_EQUAL_UINT16(64U,
        ubxCfgBuildGnss10(payload, false, true, true));
    TEST_ASSERT_EQUAL_UINT8(1U, payload[4 + 0 * 5 + 4]);
    TEST_ASSERT_EQUAL_UINT8(1U, payload[4 + 1 * 5 + 4]);
    TEST_ASSERT_EQUAL_UINT8(0U, payload[4 + 2 * 5 + 4]);
    TEST_ASSERT_EQUAL_UINT8(0U, payload[4 + 3 * 5 + 4]);
    TEST_ASSERT_EQUAL_UINT8(0U, payload[4 + 5 * 5 + 4]);
    TEST_ASSERT_EQUAL_UINT8(1U, payload[4 + 6 * 5 + 4]);
    TEST_ASSERT_EQUAL_UINT8(1U, payload[4 + 10 * 5 + 4]);
    TEST_ASSERT_EQUAL_UINT8(1U, payload[4 + 11 * 5 + 4]);
}

static void completeM8Configuration(uint8_t supported)
{
    uint8_t frame[FRAME_CAP];
    int n;

    TEST_ASSERT_TRUE(gnssUbxStart());
    (void)nextFrame(frame);
    feedMonVer("00080000", "PROTVER=15.00");
    (void)nextFrame(frame);
    feedMonGnss(supported, 3U);

    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x24U, 36U);
    ackFrame(frame);
    for (int i = 0; i < 6; i++) {
        (void)nextFrame(frame);
        ackFrame(frame);
    }
    for (int i = 0; i < 8; i++) {
        (void)nextFrame(frame);
        ackFrame(frame);
    }
    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x08U, 6U);
    ackFrame(frame);
    n = nextFrame(frame);
    expectFrame(frame, n, 0x06U, 0x16U, 8U);
    ackFrame(frame);
    (void)nextFrame(frame);
    ackFrame(frame);
    advance(20U);
    gnssUbxProcess();
    TEST_ASSERT_TRUE(gnssUbxIsConfigured());
}

void test_runtime_poll_known_version_uses_mon_gnss(void)
{
    uint8_t frame[FRAME_CAP];
    int n;

    completeM8Configuration(0x0EU);

    advance(4000U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame,
                                                      FRAME_CAP));
    advance(1000U);
    gnssUbxProcess();
    n = mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame, FRAME_CAP);
    expectFrame(frame, n, 0x0AU, 0x28U, 0U);

    advance(2000U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame,
                                                      FRAME_CAP));
    advance(3000U);
    gnssUbxProcess();
    n = mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame, FRAME_CAP);
    expectFrame(frame, n, 0x0AU, 0x28U, 0U);
}

void test_runtime_poll_unknown_version_polls_ver_then_gnss(void)
{
    uint8_t frame[FRAME_CAP];
    int n;

    completeM8Configuration(0x0EU);
    ubxParseReset();

    advance(4999U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame,
                                                      FRAME_CAP));
    advance(1U);
    gnssUbxProcess();
    n = mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame, FRAME_CAP);
    expectFrame(frame, n, 0x0AU, 0x04U, 0U);

    advance(20U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame,
                                                      FRAME_CAP));

    feedMonVer("00080000", "PROTVER=15.00");
    advance(20U);
    gnssUbxProcess();
    n = mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame, FRAME_CAP);
    expectFrame(frame, n, 0x0AU, 0x28U, 0U);

    advance(2000U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame,
                                                      FRAME_CAP));
}

void test_runtime_poll_unknown_version_times_out_mon_ver(void)
{
    uint8_t frame[FRAME_CAP];
    int n;

    completeM8Configuration(0x0EU);
    ubxParseReset();

    advance(5000U);
    gnssUbxProcess();
    n = mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame, FRAME_CAP);
    expectFrame(frame, n, 0x0AU, 0x04U, 0U);

    advance(499U);
    gnssUbxProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame,
                                                      FRAME_CAP));
    advance(1U);
    gnssUbxProcess();
    n = mockSerialPlatformTakeTx(GNSS_TEST_PORT, frame, FRAME_CAP);
    expectFrame(frame, n, 0x0AU, 0x28U, 0U);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_auto_config_disabled_emits_nothing);
    RUN_TEST(test_dyn_model_param_change_is_live);
    RUN_TEST(test_valset_sequence_has_five_groups);
    RUN_TEST(test_m8_sequence_uses_six_nmea_and_eight_ubx_frames);
    RUN_TEST(test_old_sequence_omits_m9_and_gnss_steps);
    RUN_TEST(test_rate_nak_falls_back_to_five_hz);
    RUN_TEST(test_gnss_nak_resets_constellation_params);
    RUN_TEST(test_parse_feed_boundaries_are_unchanged);
    RUN_TEST(test_builders_keep_documented_lengths);
    RUN_TEST(test_gnss_payload_sbas_only);
    RUN_TEST(test_gnss_payload_gates_on_capability_and_parameter);
    RUN_TEST(test_gnss10_payload_is_twelve_keys);
    RUN_TEST(test_runtime_poll_known_version_uses_mon_gnss);
    RUN_TEST(test_runtime_poll_unknown_version_polls_ver_then_gnss);
    RUN_TEST(test_runtime_poll_unknown_version_times_out_mon_ver);
    return UNITY_END();
}
