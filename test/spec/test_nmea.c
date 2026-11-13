/*
 * N1 NMEA parser host tests.
 *
 * Contract: docs/fc/components/n1-nmea-parser.md section 7.
 * Drives the parser both directly (gnssFeedBytes) and through the H4
 * transport (uartReadGNSS/gnssProcess) with the runtime serial usage table.
 */

#include "unity.h"

#include "config/param.h"
#include "fake_uart.h"
#include "mock_serial_platform.h"
#include "nav/gnss_uart.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"
#include "uart/serial_port.h"

#include <string.h>

#define SENTENCE_CAP 192U
#define GNSS_TEST_PORT 2u

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    return frame;
}

static uint8_t sentenceChecksum(const char *body)
{
    uint8_t sum = 0;

    while (*body != '\0') {
        sum ^= (uint8_t)*body;
        body++;
    }
    return sum;
}

static void buildSentence(const char *body, int checksumDelta, bool crlf,
                          char *out, size_t cap)
{
    static const char hex[] = "0123456789ABCDEF";
    size_t bodyLen = strlen(body);
    uint8_t sum = (uint8_t)(sentenceChecksum(body) + (uint8_t)checksumDelta);
    size_t pos = 0;

    TEST_ASSERT_TRUE(bodyLen + 7U <= cap);
    out[pos++] = '$';
    memcpy(out + pos, body, bodyLen);
    pos += bodyLen;
    out[pos++] = '*';
    out[pos++] = hex[(sum >> 4) & 0x0FU];
    out[pos++] = hex[sum & 0x0FU];
    if (crlf) {
        out[pos++] = '\r';
    }
    out[pos++] = '\n';
    out[pos] = '\0';
}

static void feedText(const char *text)
{
    (void)gnssFeedBytes((const uint8_t *)text, (int)strlen(text));
}

static void feedBody(const char *body)
{
    char sentence[SENTENCE_CAP];

    buildSentence(body, 0, true, sentence, sizeof(sentence));
    feedText(sentence);
}

static void feedBodyLf(const char *body)
{
    char sentence[SENTENCE_CAP];

    buildSentence(body, 0, false, sentence, sizeof(sentence));
    feedText(sentence);
}

static void feedBodyBadChecksum(const char *body)
{
    char sentence[SENTENCE_CAP];

    buildSentence(body, 1, true, sentence, sizeof(sentence));
    feedText(sentence);
}

static void fillOverflowSentence(char *out, size_t cap)
{
    size_t pos = 0;

    TEST_ASSERT_TRUE(cap > 133U);
    out[pos++] = '$';
    while (pos < 130U) {
        out[pos++] = 'A';
    }
    out[pos++] = '\r';
    out[pos++] = '\n';
    out[pos] = '\0';
}

static void assertFix(const char *body, int32_t latE7, int32_t lonE7,
                      int32_t altMm, uint8_t fixType, uint8_t satellites,
                      uint16_t hdop, uint16_t ephCm, uint16_t epvCm,
                      bool validEPE, bool validTime, uint32_t utcMs)
{
    gnssFix_t fix;

    feedBody(body);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(latE7, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(lonE7, fix.lonE7);
    TEST_ASSERT_EQUAL_INT32(altMm, fix.altMm);
    TEST_ASSERT_EQUAL_UINT8(fixType, fix.fixType);
    TEST_ASSERT_EQUAL_UINT8(satellites, fix.satellites);
    TEST_ASSERT_EQUAL_UINT16(hdop, fix.hdop);
    TEST_ASSERT_EQUAL_UINT16(ephCm, fix.ephCm);
    TEST_ASSERT_EQUAL_UINT16(epvCm, fix.epvCm);
    TEST_ASSERT_EQUAL(validEPE, fix.validEPE);
    TEST_ASSERT_EQUAL(validTime, fix.validTime);
    TEST_ASSERT_FALSE(fix.validVelNE);
    TEST_ASSERT_FALSE(fix.validVelD);
    TEST_ASSERT_EQUAL_UINT32(utcMs, fix.utcMsOfDay);
    TEST_ASSERT_EQUAL_UINT32(3000U, fix.timestampMs);
}

static uint32_t s_errorsBase;

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    fakeUartReset();
    serialInit();
    mockSerialPlatformReset();
    fakeClockSetMs(3000U);
    fakeClockSetUs(1000000U);
    TEST_ASSERT_TRUE(serialOpen(GNSS_TEST_PORT, PORT_FUNCTION_GNSS, 9600u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(gnssUartInit(true));
    TEST_ASSERT_TRUE(gnssInit());
    s_errorsBase = gnssStatsSnapshot().errors;
}

void tearDown(void)
{
}

void test_valid_gga_publishes_fix(void)
{
    assertFix("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,",
              481173000, 115166667, 545400, 2U, 8U, 90U, 180U, 180U, false, false, 0U);
    TEST_ASSERT_EQUAL_UINT32(s_errorsBase, gnssChecksumErrors());
}

void test_valid_rmc_updates_speed_and_course(void)
{
    gnssFix_t fix;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    feedBody("GPRMC,123520.00,A,4807.038,N,01131.000,E,10.00,90.00,230626,,,A");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(115166667, fix.lonE7);
    TEST_ASSERT_EQUAL_INT32(514, fix.speedCms);
    TEST_ASSERT_EQUAL_INT32(9000, fix.courseCdeg);
    TEST_ASSERT_EQUAL_UINT8(2U, fix.fixType);
    TEST_ASSERT_EQUAL_UINT32(45320000U, fix.utcMsOfDay);
    TEST_ASSERT_TRUE(fix.validTime);
    TEST_ASSERT_EQUAL_UINT16(2026U, fix.year);
    TEST_ASSERT_EQUAL_UINT8(6U, fix.month);
    TEST_ASSERT_EQUAL_UINT8(23U, fix.day);
}

void test_nmea_never_reports_velocity_vectors(void)
{
    gnssFix_t fix;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    feedBody("GPRMC,123520.00,A,4807.038,N,01131.000,E,10.00,90.00,230626,,,A");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(514, fix.speedCms);
    TEST_ASSERT_EQUAL_INT32(9000, fix.courseCdeg);
    TEST_ASSERT_FALSE(fix.validVelNE);
    TEST_ASSERT_FALSE(fix.validVelD);
    TEST_ASSERT_EQUAL_INT32(0, fix.velNE_cms[0]);
    TEST_ASSERT_EQUAL_INT32(0, fix.velNE_cms[1]);
    TEST_ASSERT_EQUAL_INT32(0, fix.velD_cms);
}

void test_get_fix_copies_velocity_model_fields(void)
{
    gnssFix_t seed;
    gnssFix_t fix;

    memset(&seed, 0, sizeof(seed));
    seed.latE7 = 123456789;
    seed.lonE7 = -987654321;
    seed.altMm = 12345;
    seed.velNE_cms[0] = 250;
    seed.velNE_cms[1] = -175;
    seed.velD_cms = -42;
    seed.fixType = 2U;
    seed.satellites = 8U;
    seed.hdop = 90U;
    seed.validVelNE = true;
    seed.validVelD = true;
    gnssSetFixForTest(&seed);

    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_INT32(seed.latE7, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(seed.lonE7, fix.lonE7);
    TEST_ASSERT_EQUAL_INT32(seed.altMm, fix.altMm);
    TEST_ASSERT_EQUAL_INT32(seed.velNE_cms[0], fix.velNE_cms[0]);
    TEST_ASSERT_EQUAL_INT32(seed.velNE_cms[1], fix.velNE_cms[1]);
    TEST_ASSERT_EQUAL_INT32(seed.velD_cms, fix.velD_cms);
    TEST_ASSERT_TRUE(fix.validVelNE);
    TEST_ASSERT_TRUE(fix.validVelD);
}

void test_vtg_is_ignored(void)
{
    gnssFix_t before;
    gnssFix_t after;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&before));
    feedBody("GNVTG,90.0,T,,M,10.00,N,18.52,K,A");
    TEST_ASSERT_TRUE(gnssGetFix(&after));
    TEST_ASSERT_EQUAL_INT32(before.latE7, after.latE7);
    TEST_ASSERT_EQUAL_INT32(before.lonE7, after.lonE7);
    TEST_ASSERT_EQUAL_INT32(before.speedCms, after.speedCms);
    TEST_ASSERT_EQUAL_INT32(before.courseCdeg, after.courseCdeg);
    TEST_ASSERT_EQUAL_UINT8(before.fixType, after.fixType);
}

void test_bad_checksum_is_counted_and_dropped(void)
{
    feedBodyBadChecksum(
        "GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_EQUAL_UINT32(s_errorsBase + 1U, gnssChecksumErrors());
    TEST_ASSERT_FALSE(gnssGetFix(NULL));
}

void test_non_hex_checksum_is_counted_and_dropped(void)
{
    char sentence[SENTENCE_CAP];
    char *star;

    buildSentence("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,",
                  0, true, sentence, sizeof(sentence));
    star = strchr(sentence, '*');
    TEST_ASSERT_NOT_NULL(star);
    star[1] = 'G';
    star[2] = 'Z';
    feedText(sentence);
    TEST_ASSERT_EQUAL_UINT32(s_errorsBase + 1U, gnssChecksumErrors());
    TEST_ASSERT_FALSE(gnssGetFix(NULL));
}

void test_truncated_sentence_is_dropped(void)
{
    feedText("$GPGGA,123519,4807.038,N\r\n");
    TEST_ASSERT_EQUAL_UINT32(s_errorsBase, gnssChecksumErrors());
    TEST_ASSERT_FALSE(gnssGetFix(NULL));
}

void test_lf_terminator_is_accepted(void)
{
    gnssFix_t fix;

    feedBodyLf("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
}

void test_interleaved_garbage_is_ignored(void)
{
    gnssFix_t fix;

    feedText("noise\r\n$GPXYZ,1,2\r\n");
    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
}

void test_partial_chunks_are_assembled(void)
{
    char sentence[SENTENCE_CAP];
    gnssFix_t fix;
    size_t i;

    buildSentence("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,",
                  0, true, sentence, sizeof(sentence));
    for (i = 0; i < strlen(sentence); i++) {
        (void)gnssFeedBytes((const uint8_t *)&sentence[i], 1);
    }
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(115166667, fix.lonE7);
}

void test_empty_required_field_keeps_last_fix(void)
{
    gnssFix_t before;
    gnssFix_t after;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&before));
    feedBody("GPGGA,123520,4807.038,,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&after));
    TEST_ASSERT_EQUAL_INT32(before.latE7, after.latE7);
    TEST_ASSERT_EQUAL_INT32(before.lonE7, after.lonE7);
    TEST_ASSERT_EQUAL_INT32(before.altMm, after.altMm);
    TEST_ASSERT_EQUAL_UINT32(before.utcMsOfDay, after.utcMsOfDay);
    TEST_ASSERT_TRUE(after.valid);
}

void test_short_gga_keeps_last_fix(void)
{
    gnssFix_t before;
    gnssFix_t after;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&before));
    feedBody("GPGGA,123520,4807.038,N");
    TEST_ASSERT_TRUE(gnssGetFix(&after));
    TEST_ASSERT_EQUAL_INT32(before.latE7, after.latE7);
    TEST_ASSERT_EQUAL_UINT32(before.utcMsOfDay, after.utcMsOfDay);
}

void test_south_west_is_negative(void)
{
    assertFix("GPGGA,123519,4807.038,S,01131.000,W,2,08,0.9,545.4,M,46.9,M,,",
              -481173000, -115166667, 545400, 2U, 8U, 90U, 180U, 180U, false, false, 0U);
}

void test_high_precision_fraction(void)
{
    assertFix("GPGGA,123519,4807.0381234,N,01131.0000000,E,2,08,0.9,545.4,M,46.9,M,,",
              481173021, 115166667, 545400, 2U, 8U, 90U, 180U, 180U, false, false, 0U);
}

void test_e7_rounding_and_carry(void)
{
    assertFix("GPGGA,123519,4807.038,N,01131.99999995,E,2,08,0.9,545.4,M,46.9,M,,",
              481173000, 115333333, 545400, 2U, 8U, 90U, 180U, 180U, false, false, 0U);
}

void test_no_fix_keeps_position_and_reports_invalid(void)
{
    gnssFix_t fix;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    feedBody("GPGGA,,,,,,0,00,99.99,,,,,,");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_FALSE(fix.valid);
    TEST_ASSERT_EQUAL_UINT8(0U, fix.fixType);
    TEST_ASSERT_EQUAL_UINT8(0U, fix.satellites);
    TEST_ASSERT_EQUAL_UINT16(90U, fix.hdop);
    TEST_ASSERT_EQUAL_UINT16(180U, fix.ephCm);
    TEST_ASSERT_EQUAL_UINT16(180U, fix.epvCm);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(115166667, fix.lonE7);
}

void test_rmc_status_v_keeps_fix(void)
{
    gnssFix_t fix;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    feedBody("GPRMC,123520.00,V,4807.038,N,01131.000,E,12.34,45.67,230626,,,A");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_UINT8(2U, fix.fixType);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(632, fix.speedCms);
    TEST_ASSERT_EQUAL_INT32(4560, fix.courseCdeg);
}

void test_timeout_invalidates_after_one_second(void)
{
    gnssFix_t fix;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    fakeClockSetMs(4000U);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    fakeClockSetMs(4001U);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_FALSE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
}

void test_inject_fix_publishes_valid_fix(void)
{
    gnssFix_t seed;
    gnssFix_t fix;

    memset(&seed, 0, sizeof(seed));
    seed.latE7 = 481173000;
    seed.lonE7 = 115166667;
    seed.altMm = 545400;
    seed.speedCms = 1234;
    seed.courseCdeg = 9050;
    seed.fixType = 2U;
    seed.satellites = 10U;
    seed.hdop = 100U;
    seed.valid = true;
    seed.velNE_cms[0] = 100;
    seed.velNE_cms[1] = -200;
    seed.velD_cms = 50;
    seed.validVelNE = true;
    seed.validVelD = true;

    fakeClockSetMs(3500U);
    gnssInjectFix(&seed);

    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(seed.latE7, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(seed.lonE7, fix.lonE7);
    TEST_ASSERT_EQUAL_INT32(seed.altMm, fix.altMm);
    TEST_ASSERT_EQUAL_INT32(seed.speedCms, fix.speedCms);
    TEST_ASSERT_EQUAL_INT32(seed.courseCdeg, fix.courseCdeg);
    TEST_ASSERT_EQUAL_UINT8(seed.fixType, fix.fixType);
    TEST_ASSERT_EQUAL_UINT8(seed.satellites, fix.satellites);
    TEST_ASSERT_EQUAL_UINT16(seed.hdop, fix.hdop);
    TEST_ASSERT_EQUAL_INT32(seed.velNE_cms[0], fix.velNE_cms[0]);
    TEST_ASSERT_EQUAL_INT32(seed.velNE_cms[1], fix.velNE_cms[1]);
    TEST_ASSERT_EQUAL_INT32(seed.velD_cms, fix.velD_cms);
    TEST_ASSERT_TRUE(fix.validVelNE);
    TEST_ASSERT_TRUE(fix.validVelD);
    TEST_ASSERT_EQUAL_UINT32(3500U, fix.timestampMs);
}

void test_inject_invalid_fix_is_not_valid(void)
{
    gnssFix_t seed;
    gnssFix_t fix;

    memset(&seed, 0, sizeof(seed));
    seed.latE7 = 481173000;
    seed.lonE7 = 115166667;
    seed.fixType = 0U;
    seed.hdop = 9999U;
    seed.valid = false;

    gnssInjectFix(&seed);

    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_FALSE(fix.valid);
    TEST_ASSERT_EQUAL_UINT8(0U, fix.fixType);
}

void test_injected_fix_uses_the_same_age_timeout(void)
{
    gnssFix_t seed;
    gnssFix_t fix;

    memset(&seed, 0, sizeof(seed));
    seed.latE7 = 481173000;
    seed.fixType = 2U;
    seed.satellites = 8U;
    seed.valid = true;

    fakeClockSetMs(3000U);
    gnssInjectFix(&seed);
    fakeClockSetMs(4000U);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    fakeClockSetMs(4001U);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_FALSE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
}

void test_multi_sentence_state_is_merged(void)
{
    gnssFix_t fix;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    feedBody("GPRMC,123520.00,A,4807.039,N,01131.001,E,10.00,90.00,230626,,,A");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_UINT8(2U, fix.fixType);
    TEST_ASSERT_EQUAL_UINT8(8U, fix.satellites);
    TEST_ASSERT_EQUAL_UINT16(90U, fix.hdop);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(115166667, fix.lonE7);
    TEST_ASSERT_EQUAL_INT32(514, fix.speedCms);
    TEST_ASSERT_EQUAL_INT32(9000, fix.courseCdeg);
}

void test_latitude_above_ninety_is_rejected(void)
{
    gnssFix_t before;
    gnssFix_t after;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&before));
    feedBody("GPGGA,123520,9107.000,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&after));
    TEST_ASSERT_EQUAL_INT32(before.latE7, after.latE7);
    TEST_ASSERT_EQUAL_INT32(before.lonE7, after.lonE7);
}

void test_longitude_above_one_eighty_is_rejected(void)
{
    gnssFix_t before;
    gnssFix_t after;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&before));
    feedBody("GPGGA,123520,4807.038,N,18131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&after));
    TEST_ASSERT_EQUAL_INT32(before.latE7, after.latE7);
    TEST_ASSERT_EQUAL_INT32(before.lonE7, after.lonE7);
}

void test_unknown_sentence_is_ignored(void)
{
    feedBody("GPXYZ,123519,4807.038,N");
    TEST_ASSERT_EQUAL_UINT32(s_errorsBase, gnssChecksumErrors());
    TEST_ASSERT_FALSE(gnssGetFix(NULL));
}

void test_overlong_sentence_is_dropped_without_overrun(void)
{
    char overflow[160];
    gnssFix_t fix;

    fillOverflowSentence(overflow, sizeof(overflow));
    feedText(overflow);
    TEST_ASSERT_EQUAL_UINT32(s_errorsBase, gnssChecksumErrors());
    TEST_ASSERT_FALSE(gnssGetFix(NULL));

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
}

void test_null_and_empty_feed_are_safe(void)
{
    TEST_ASSERT_EQUAL_INT(0, gnssFeedBytes(NULL, 8));
    TEST_ASSERT_EQUAL_INT(0, gnssFeedBytes((const uint8_t *)"abc", 0));
    TEST_ASSERT_FALSE(gnssGetFix(NULL));
}

void test_gnss_process_drains_transport(void)
{
    char sentence[SENTENCE_CAP];
    gnssFix_t fix;

    buildSentence("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,",
                  0, true, sentence, sizeof(sentence));
    mockSerialPlatformQueueRx(GNSS_TEST_PORT, (const uint8_t *)sentence,
                              (int)strlen(sentence));
    gnssProcess();
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
}

/* Acceptance: iNav gps_nmea.c:134-135 disables GGA time parsing; only RMC
 * owns date/time. */
void test_acceptance_gga_does_not_set_time(void)
{
    gnssFix_t fix;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_UINT32(0U, fix.utcMsOfDay);
}

/* Acceptance: iNav gps_nmea.c:199 increments packetCount for every frame with
 * a valid checksum, including frames it does not decode (e.g. VTG). */
void test_acceptance_vtg_still_counts_as_packet(void)
{
    uint32_t before = gnssStatsSnapshot().packetCount;

    feedBody("GNVTG,90.0,T,,M,10.00,N,18.52,K,A");
    TEST_ASSERT_EQUAL_UINT32(before + 1U, gnssStatsSnapshot().packetCount);
}

void test_talkers_gl_ga_are_rejected(void)
{
    gnssFix_t before;
    gnssFix_t after;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&before));
    feedBody("GLGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&after));
    TEST_ASSERT_EQUAL_INT32(before.latE7, after.latE7);
    TEST_ASSERT_EQUAL_INT32(before.lonE7, after.lonE7);
    feedBody("GAGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    TEST_ASSERT_TRUE(gnssGetFix(&after));
    TEST_ASSERT_EQUAL_INT32(before.latE7, after.latE7);
}

void test_talker_gn_is_accepted(void)
{
    gnssFix_t fix;

    feedBody("GNGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    feedBody("GNRMC,123519.50,A,4807.038,N,01131.000,E,10.00,90.00,230626,,,A");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(514, fix.speedCms);
    TEST_ASSERT_EQUAL_INT32(9000, fix.courseCdeg);
}

void test_rmc_millis_and_date_time(void)
{
    gnssFix_t fix;

    feedBody("GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
    feedBody("GPRMC,123519.50,A,4807.038,N,01131.000,E,10.00,90.00,230626,,,A");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_UINT8(12U, fix.hour);
    TEST_ASSERT_EQUAL_UINT8(35U, fix.minute);
    TEST_ASSERT_EQUAL_UINT8(19U, fix.second);
    TEST_ASSERT_EQUAL_UINT16(680U, fix.millis);
    TEST_ASSERT_EQUAL_UINT32(45319680U, fix.utcMsOfDay);
    TEST_ASSERT_EQUAL_UINT16(2026U, fix.year);
    TEST_ASSERT_EQUAL_UINT8(6U, fix.month);
    TEST_ASSERT_EQUAL_UINT8(23U, fix.day);
    TEST_ASSERT_TRUE(fix.validTime);
}

void test_rmc_millis_bitwise_zero_case(void)
{
    gnssFix_t fix;

    feedBody("GPRMC,123519.00,A,,,,,,10.00,90.00,230626,,,A");
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_UINT16(40U, fix.millis);
    TEST_ASSERT_TRUE(fix.validTime);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_valid_gga_publishes_fix);
    RUN_TEST(test_valid_rmc_updates_speed_and_course);
    RUN_TEST(test_nmea_never_reports_velocity_vectors);
    RUN_TEST(test_get_fix_copies_velocity_model_fields);
    RUN_TEST(test_vtg_is_ignored);
    RUN_TEST(test_bad_checksum_is_counted_and_dropped);
    RUN_TEST(test_non_hex_checksum_is_counted_and_dropped);
    RUN_TEST(test_truncated_sentence_is_dropped);
    RUN_TEST(test_lf_terminator_is_accepted);
    RUN_TEST(test_interleaved_garbage_is_ignored);
    RUN_TEST(test_partial_chunks_are_assembled);
    RUN_TEST(test_empty_required_field_keeps_last_fix);
    RUN_TEST(test_short_gga_keeps_last_fix);
    RUN_TEST(test_south_west_is_negative);
    RUN_TEST(test_high_precision_fraction);
    RUN_TEST(test_e7_rounding_and_carry);
    RUN_TEST(test_no_fix_keeps_position_and_reports_invalid);
    RUN_TEST(test_rmc_status_v_keeps_fix);
    RUN_TEST(test_timeout_invalidates_after_one_second);
    RUN_TEST(test_inject_fix_publishes_valid_fix);
    RUN_TEST(test_inject_invalid_fix_is_not_valid);
    RUN_TEST(test_injected_fix_uses_the_same_age_timeout);
    RUN_TEST(test_multi_sentence_state_is_merged);
    RUN_TEST(test_latitude_above_ninety_is_rejected);
    RUN_TEST(test_longitude_above_one_eighty_is_rejected);
    RUN_TEST(test_unknown_sentence_is_ignored);
    RUN_TEST(test_overlong_sentence_is_dropped_without_overrun);
    RUN_TEST(test_null_and_empty_feed_are_safe);
    RUN_TEST(test_gnss_process_drains_transport);
    RUN_TEST(test_acceptance_gga_does_not_set_time);
    RUN_TEST(test_acceptance_vtg_still_counts_as_packet);
    RUN_TEST(test_talkers_gl_ga_are_rejected);
    RUN_TEST(test_talker_gn_is_accepted);
    RUN_TEST(test_rmc_millis_and_date_time);
    RUN_TEST(test_rmc_millis_bitwise_zero_case);
    return UNITY_END();
}
