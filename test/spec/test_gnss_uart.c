/*
 * H4 GNSS UART transport host tests.
 *
 * Contract: docs/fc/components/h4-uart-gnss.md section 7.  The driver binds
 * through the runtime serial usage table; the layered serial platform mock
 * supplies the bytes and fake_uart supplies the deterministic clock.
 */

#include "unity.h"

#include "config/param.h"
#include "fake_uart.h"
#include "mock_gnss_feed.h"
#include "mock_serial_platform.h"
#include "nav/gnss_uart.h"
#include "uart/serial_port.h"
#include "uart/uart_config.h"

#include <string.h>

#define RING_SIZE UART_BUF_GNSS_SIZE
#define GNSS_TEST_PORT 2u

static uint8_t s_pattern[600];

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    return frame;
}

static void fillPattern(uint8_t value)
{
    for (int i = 0; i < (int)sizeof(s_pattern); i++) {
        s_pattern[i] = (uint8_t)(value + i);
    }
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    fakeUartReset();
    serialInit();
    mockSerialPlatformReset();
    fillPattern(1);
    TEST_ASSERT_TRUE(serialOpen(GNSS_TEST_PORT, PORT_FUNCTION_GNSS, 9600u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    gnssUartInit(true);
}

void tearDown(void)
{
}

void test_init_binds_and_clears_state(void)
{
    TEST_ASSERT_TRUE(gnssUartInit(true));
    TEST_ASSERT_EQUAL_INT(0, gnssUartAvailable());
    TEST_ASSERT_EQUAL_UINT32(0, gnssUartOverflowCount());
}

void test_init_failure_when_uart_not_ready(void)
{
    uint8_t buf[16];

    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 8);
    TEST_ASSERT_FALSE(gnssUartInit(false));
    TEST_ASSERT_EQUAL_INT(0, gnssUartAvailable());
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_INT(0, gnssUartPump());

    TEST_ASSERT_TRUE(gnssUartInit(true));
    TEST_ASSERT_EQUAL_INT(8, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, 8);
}

void test_init_failure_clears_buffered_state(void)
{
    uint8_t buf[16];

    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 16);
    TEST_ASSERT_EQUAL_INT(16, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(16, gnssUartAvailable());

    TEST_ASSERT_FALSE(gnssUartInit(false));
    TEST_ASSERT_EQUAL_INT(0, gnssUartAvailable());
    TEST_ASSERT_EQUAL_UINT32(0, gnssUartOverflowCount());
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, sizeof(buf), 0));
}

void test_pump_moves_queued_bytes_into_ring(void)
{
    uint8_t buf[16];

    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 10);
    TEST_ASSERT_EQUAL_INT(10, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(10, gnssUartAvailable());
    TEST_ASSERT_EQUAL_INT(10, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, 10);
}

void test_read_pumps_without_explicit_pump(void)
{
    uint8_t buf[16];

    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 5);
    TEST_ASSERT_EQUAL_INT(5, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, 5);
}

void test_ring_wraps_across_cycles(void)
{
    uint8_t buf[RING_SIZE];
    uint8_t second[200];

    fillPattern(1);
    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 200);
    TEST_ASSERT_EQUAL_INT(200, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(200, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, 200);

    for (int i = 0; i < (int)sizeof(second); i++) {
        second[i] = (uint8_t)(0x40 + i);
    }
    mockSerialPlatformQueueRx(GNSS_TEST_PORT, second, sizeof(second));
    TEST_ASSERT_EQUAL_INT(200, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(200, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(second, buf, 200);
}

void test_ring_wrap_preserves_straddled_bytes(void)
{
    uint8_t buf[RING_SIZE];
    uint8_t fresh[200];

    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 100);
    TEST_ASSERT_EQUAL_INT(100, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(60, uartReadGNSS(buf, 60, 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, 60);

    for (int i = 0; i < (int)sizeof(fresh); i++) {
        fresh[i] = (uint8_t)(0x80 + i);
    }
    mockSerialPlatformQueueRx(GNSS_TEST_PORT, fresh, sizeof(fresh));
    TEST_ASSERT_EQUAL_INT(200, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(240, gnssUartAvailable());

    TEST_ASSERT_EQUAL_INT(40, uartReadGNSS(buf, 40, 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(&s_pattern[60], buf, 40);
    TEST_ASSERT_EQUAL_INT(200, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(fresh, buf, 200);
}

void test_overflow_keeps_oldest_and_counts_newest(void)
{
    uint8_t buf[RING_SIZE];

    fillPattern(1);
    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 300);
    TEST_ASSERT_EQUAL_INT(RING_SIZE, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(RING_SIZE, gnssUartAvailable());
    TEST_ASSERT_EQUAL_UINT32(300 - RING_SIZE, gnssUartOverflowCount());

    TEST_ASSERT_EQUAL_INT(RING_SIZE, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, RING_SIZE);
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, sizeof(buf), 0));
}

void test_non_positive_max_len_consumes_nothing(void)
{
    uint8_t buf[16];

    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 8);
    TEST_ASSERT_EQUAL_INT(8, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, 0, 0));
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, -5, 0));
    TEST_ASSERT_EQUAL_INT(8, gnssUartAvailable());
}

void test_null_buffer_consumes_nothing(void)
{
    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 8);
    TEST_ASSERT_EQUAL_INT(8, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(NULL, 8, 0));
    TEST_ASSERT_EQUAL_INT(8, gnssUartAvailable());
}

void test_read_clamps_max_len_to_ring(void)
{
    uint8_t buf[600];

    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 300);
    TEST_ASSERT_EQUAL_INT(RING_SIZE, uartReadGNSS(buf, 4096, 0));
    TEST_ASSERT_EQUAL_UINT32(300 - RING_SIZE, gnssUartOverflowCount());
    TEST_ASSERT_EQUAL_INT(0, gnssUartAvailable());
}

void test_empty_ring_zero_timeout_does_not_block(void)
{
    uint8_t buf[16];

    fakeClockSetMs(4242);
    fakeClockSetUs(4242000u);
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, sizeof(buf), -1));
    TEST_ASSERT_EQUAL_UINT32(4242, fakeClockGetMs());
    TEST_ASSERT_EQUAL_UINT32(4242000u, fakeClockGetUs());
}

void test_write_non_positive_len_writes_nothing(void)
{
    TEST_ASSERT_EQUAL_INT(0, uartWriteGNSS(s_pattern, 0));
    TEST_ASSERT_EQUAL_INT(0, uartWriteGNSS(s_pattern, -3));
    TEST_ASSERT_EQUAL_INT(0, uartWriteGNSS(NULL, 4));
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
}

void test_write_returns_bytes_written(void)
{
    uint8_t tx[8];

    TEST_ASSERT_EQUAL_INT(4, uartWriteGNSS(s_pattern, 4));
    TEST_ASSERT_EQUAL_INT(4, mockSerialPlatformTxPending(GNSS_TEST_PORT));
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(1u));
    TEST_ASSERT_EQUAL_INT(4, mockSerialPlatformTakeTx(GNSS_TEST_PORT, tx, sizeof(tx)));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, tx, 4);
}

void test_usage_table_binds_non_default_port(void)
{
    serialPortUsage_t *usage = serialFindFirstByFunction(PORT_FUNCTION_GNSS);

    TEST_ASSERT_NOT_NULL(usage);
    TEST_ASSERT_EQUAL_UINT8(GNSS_TEST_PORT, usage->identifier);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_GNSS, usage->function);
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(GNSS_TEST_PORT));
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(9600u, mockSerialPlatformBaud(GNSS_TEST_PORT));
}

void test_init_fails_without_gnss_function(void)
{
    uint8_t buf[16];

    serialInit();
    mockSerialPlatformReset();
    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 8);

    TEST_ASSERT_FALSE(gnssUartInit(true));
    TEST_ASSERT_EQUAL_INT(0, gnssUartAvailable());
    TEST_ASSERT_EQUAL_INT(0, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, sizeof(buf), 0));

    TEST_ASSERT_TRUE(serialOpen(GNSS_TEST_PORT, PORT_FUNCTION_GNSS, 9600u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(gnssUartInit(true));
    TEST_ASSERT_EQUAL_INT(8, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, 8);
}

void test_tx_pin_stays_idle_after_init_pump_and_read(void)
{
    uint8_t buf[32];

    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 32);
    TEST_ASSERT_EQUAL_INT(32, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(32, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
}

void test_nmea_autobaud_cycles_all_rates(void)
{
    static const uint32_t rates[] = {115200U, 57600U, 38400U, 19200U, 9600U,
                                     230400U, 460800U, 921600U};

    for (size_t i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        gnssUartNmeaRestart();
        TEST_ASSERT_EQUAL_UINT32(rates[i], mockSerialPlatformBaud(GNSS_TEST_PORT));
    }
    gnssUartNmeaRestart();
    TEST_ASSERT_EQUAL_UINT32(115200U, mockSerialPlatformBaud(GNSS_TEST_PORT));
}

void test_nmea_autobaud_settles_before_reading(void)
{
    uint8_t buf[16];

    fakeClockSetMs(1000U);
    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 8);
    gnssUartNmeaRestart();
    TEST_ASSERT_EQUAL_UINT32(115200U, mockSerialPlatformBaud(GNSS_TEST_PORT));

    fakeClockSetMs(1099U);
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_INT(0, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(0, gnssUartAvailable());

    fakeClockSetMs(1100U);
    TEST_ASSERT_EQUAL_INT(8, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, 8);
}

void test_nmea_autobaud_ignores_auto_baud_max(void)
{
    static const uint32_t rates[] = {115200U, 57600U, 38400U, 19200U, 9600U,
                                     230400U, 460800U, 921600U};
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_auto_baud_max_supported", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    for (size_t i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        gnssUartNmeaRestart();
        TEST_ASSERT_EQUAL_UINT32(rates[i], mockSerialPlatformBaud(GNSS_TEST_PORT));
    }
}

void test_nmea_restart_sends_no_bytes(void)
{
    gnssUartNmeaRestart();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
    gnssUartNmeaRestart();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
}

void test_auto_baud_off_keeps_configured_baud(void)
{
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_auto_baud", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    for (int i = 0; i < 9; i++) {
        gnssUartNmeaRestart();
        TEST_ASSERT_EQUAL_UINT32(9600U, mockSerialPlatformBaud(GNSS_TEST_PORT));
    }
}

void test_dispatch_provider_gating(void)
{
    mockGnssFeedReset();

    gnssDispatchBytes(GPS_PROVIDER_UBLOX, s_pattern, 4);
    TEST_ASSERT_EQUAL_UINT32(1U, mockGnssUbxCalls());
    TEST_ASSERT_EQUAL_UINT32(0U, mockGnssNmeaCalls());

    mockGnssFeedReset();
    gnssDispatchBytes(GPS_PROVIDER_NMEA, s_pattern, 4);
    TEST_ASSERT_EQUAL_UINT32(1U, mockGnssNmeaCalls());
    TEST_ASSERT_EQUAL_UINT32(0U, mockGnssUbxCalls());

    mockGnssFeedReset();
    gnssDispatchBytes(GPS_PROVIDER_MSP, s_pattern, 4);
    gnssDispatchBytes(GPS_PROVIDER_FAKE, s_pattern, 4);
    TEST_ASSERT_EQUAL_UINT32(0U, mockGnssNmeaCalls());
    TEST_ASSERT_EQUAL_UINT32(0U, mockGnssUbxCalls());
}

static void reopenAt(uint32_t baud)
{
    serialClose(GNSS_TEST_PORT);
    TEST_ASSERT_TRUE(serialOpen(GNSS_TEST_PORT, PORT_FUNCTION_GNSS, baud,
                                frame8n1(), false, false,
                                SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(gnssUartInit(true));
    mockGnssFeedReset();
}

static void runUbxAutobaud(uint32_t *rates, int *count, char *tx, int txCap)
{
    uint8_t chunk[128];

    *count = 0;
    tx[0] = '\0';
    gnssUartUbxRestart();
    for (int i = 0; i < 20; i++) {
        fakeClockSetMs((uint32_t)(1000 + (i + 1) * 100));
        if (gnssUartUbxAutobaudTick()) {
            break;
        }
        int n = mockSerialPlatformTakeTx(GNSS_TEST_PORT, chunk,
                                         (int)sizeof(chunk));
        if (n > 0) {
            if (rates != NULL && *count < 16) {
                rates[*count] = mockSerialPlatformBaud(GNSS_TEST_PORT);
            }
            (*count)++;
            if (txCap > 1) {
                size_t used = strlen(tx);
                size_t copy = (size_t)n;
                if (used + copy >= (size_t)txCap) {
                    copy = (size_t)txCap - used - 1U;
                }
                memcpy(tx + used, chunk, copy);
                tx[used + copy] = '\0';
            }
        }
    }
}

static int countSubstring(const char *haystack, const char *needle)
{
    int count = 0;
    const char *p = haystack;

    while ((p = strstr(p, needle)) != NULL) {
        count++;
        p += strlen(needle);
    }
    return count;
}

void test_ubx_autobaud_bounded_by_max_5(void)
{
    uint32_t rates[16];
    char tx[1024];
    int count;
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_auto_baud", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_auto_baud_max_supported", 5, &applied));
    reopenAt(57600U);
    runUbxAutobaud(rates, &count, tx, sizeof(tx));

    TEST_ASSERT_EQUAL_INT(6, count);
    TEST_ASSERT_EQUAL_UINT32(115200U, rates[0]);
    TEST_ASSERT_EQUAL_UINT32(57600U, rates[1]);
    TEST_ASSERT_EQUAL_UINT32(38400U, rates[2]);
    TEST_ASSERT_EQUAL_UINT32(19200U, rates[3]);
    TEST_ASSERT_EQUAL_UINT32(9600U, rates[4]);
    TEST_ASSERT_EQUAL_UINT32(230400U, rates[5]);
    TEST_ASSERT_EQUAL_INT(6, countSubstring(tx, ",57600,"));
    TEST_ASSERT_EQUAL_UINT32(57600U, mockSerialPlatformBaud(GNSS_TEST_PORT));
}

void test_ubx_autobaud_bounded_by_max_4(void)
{
    char tx[1024];
    int count;
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_auto_baud_max_supported", 4, &applied));
    reopenAt(57600U);
    runUbxAutobaud(NULL, &count, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_INT(5, count);
}

void test_ubx_autobaud_max_7_scans_all(void)
{
    char tx[1024];
    int count;
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_auto_baud_max_supported", 7, &applied));
    reopenAt(57600U);
    runUbxAutobaud(NULL, &count, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_INT(8, count);
}

void test_ubx_autobaud_disabled_sends_nothing(void)
{
    char tx[1024];
    int count;
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_auto_baud", 0, &applied));
    reopenAt(57600U);
    runUbxAutobaud(NULL, &count, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, count);
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(GNSS_TEST_PORT));
    TEST_ASSERT_EQUAL_UINT32(57600U, mockSerialPlatformBaud(GNSS_TEST_PORT));
}

void test_ubx_autobaud_bound_change_is_live(void)
{
    uint8_t chunk[128];
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_auto_baud", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_auto_baud_max_supported", 7, &applied));
    reopenAt(57600U);
    gnssUartUbxRestart();
    fakeClockSetMs(1100U);
    TEST_ASSERT_FALSE(gnssUartUbxAutobaudTick());
    TEST_ASSERT_EQUAL_UINT32(115200U, mockSerialPlatformBaud(GNSS_TEST_PORT));
    TEST_ASSERT_GREATER_THAN(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, chunk,
                                                        (int)sizeof(chunk)));

    TEST_ASSERT_TRUE(paramSet("gps_auto_baud_max_supported", 0, &applied));
    fakeClockSetMs(1200U);
    TEST_ASSERT_FALSE(gnssUartUbxAutobaudTick());
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(GNSS_TEST_PORT, chunk,
                                                      (int)sizeof(chunk)));
    TEST_ASSERT_TRUE(gnssUartUbxAutobaudTick());
    TEST_ASSERT_EQUAL_UINT32(57600U, mockSerialPlatformBaud(GNSS_TEST_PORT));
}

void test_uart_is_ready_reflects_usage(void)
{
    TEST_ASSERT_TRUE(gnssUartIsReady());
    serialClose(GNSS_TEST_PORT);
    TEST_ASSERT_FALSE(gnssUartIsReady());
    serialInit();
    TEST_ASSERT_FALSE(gnssUartIsReady());
}

void test_passthrough_blocks_pump_and_normal_read_but_raw_reads_rx(void)
{
    uint8_t buf[8];

    gnssUartSetPassthrough(true);
    TEST_ASSERT_TRUE(gnssUartPassthroughActive());
    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 5);

    TEST_ASSERT_EQUAL_INT(0, gnssUartPump());
    TEST_ASSERT_EQUAL_INT(0, uartReadGNSS(buf, sizeof(buf), 0));
    TEST_ASSERT_EQUAL_INT(5, gnssUartReadRaw(buf, sizeof(buf)));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, 5);
}

void test_passthrough_raw_read_pops_existing_ring_first(void)
{
    uint8_t buf[8];

    mockSerialPlatformQueueRx(GNSS_TEST_PORT, s_pattern, 8);
    TEST_ASSERT_EQUAL_INT(8, gnssUartPump());
    gnssUartSetPassthrough(true);

    TEST_ASSERT_EQUAL_INT(4, gnssUartReadRaw(buf, 4));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_pattern, buf, 4);
    TEST_ASSERT_EQUAL_INT(4, gnssUartReadRaw(buf, sizeof(buf)));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(&s_pattern[4], buf, 4);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_binds_and_clears_state);
    RUN_TEST(test_init_failure_when_uart_not_ready);
    RUN_TEST(test_init_failure_clears_buffered_state);
    RUN_TEST(test_pump_moves_queued_bytes_into_ring);
    RUN_TEST(test_read_pumps_without_explicit_pump);
    RUN_TEST(test_ring_wraps_across_cycles);
    RUN_TEST(test_ring_wrap_preserves_straddled_bytes);
    RUN_TEST(test_overflow_keeps_oldest_and_counts_newest);
    RUN_TEST(test_non_positive_max_len_consumes_nothing);
    RUN_TEST(test_null_buffer_consumes_nothing);
    RUN_TEST(test_read_clamps_max_len_to_ring);
    RUN_TEST(test_empty_ring_zero_timeout_does_not_block);
    RUN_TEST(test_write_non_positive_len_writes_nothing);
    RUN_TEST(test_write_returns_bytes_written);
    RUN_TEST(test_usage_table_binds_non_default_port);
    RUN_TEST(test_init_fails_without_gnss_function);
    RUN_TEST(test_tx_pin_stays_idle_after_init_pump_and_read);
    RUN_TEST(test_nmea_autobaud_cycles_all_rates);
    RUN_TEST(test_nmea_autobaud_settles_before_reading);
    RUN_TEST(test_nmea_autobaud_ignores_auto_baud_max);
    RUN_TEST(test_nmea_restart_sends_no_bytes);
    RUN_TEST(test_auto_baud_off_keeps_configured_baud);
    RUN_TEST(test_dispatch_provider_gating);
    RUN_TEST(test_ubx_autobaud_bounded_by_max_5);
    RUN_TEST(test_ubx_autobaud_bounded_by_max_4);
    RUN_TEST(test_ubx_autobaud_max_7_scans_all);
    RUN_TEST(test_ubx_autobaud_disabled_sends_nothing);
    RUN_TEST(test_ubx_autobaud_bound_change_is_live);
    RUN_TEST(test_uart_is_ready_reflects_usage);
    RUN_TEST(test_passthrough_blocks_pump_and_normal_read_but_raw_reads_rx);
    RUN_TEST(test_passthrough_raw_read_pops_existing_ring_first);
    return UNITY_END();
}
