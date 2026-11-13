/*
 * P4 CRSF attitude/position telemetry host test.
 *
 * Contract: docs/fc/components/p4-crsf-attitude.md sections 3, 4, 5 and 7.
 *
 * The attitude frame is CRSF 0x1E (pitch, roll, yaw as radians * 10000) and
 * the position frame is CRSF 0x02 GPS (E7 degrees, 0.1 km/h, 0.01 degree,
 * metres + 1000, satellites).  Both reuse crsfBuildFrame() for framing and
 * CRC8/DVB-S2.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "crsf_protocol.h"
#include "mock_serial_platform.h"
#include "nav/position.h"
#include "telemetry/crsf_telem.h"
#include "uart/serial_port.h"

#include <stdint.h>
#include <string.h>

#define TEST_SINK_MAX_FRAMES 8
#define TELEM_TEST_PORT 2u
#define TELEM_ALT_PORT 3u

static attitudeSnapshot_t s_att;
static gnssFix_t s_fix;
static position_t s_position;
static bool s_featureGps;

bool feature(uint32_t mask)
{
    return (mask & FEATURE_GPS) != 0U && s_featureGps;
}

const position_t *positionGet(void)
{
    return &s_position;
}

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    return frame;
}

static uint8_t s_frames[TEST_SINK_MAX_FRAMES][CRSF_FRAME_SIZE_MAX];
static int s_frameLens[TEST_SINK_MAX_FRAMES];
static int s_frameCount;
static int s_writeAttempts;
static bool s_sinkBusy;

static int fakeSink(const uint8_t *data, int len)
{
    s_writeAttempts++;
    if (s_sinkBusy || len <= 0 || len > CRSF_FRAME_SIZE_MAX) {
        return 0;
    }
    if (s_frameCount < TEST_SINK_MAX_FRAMES) {
        memcpy(s_frames[s_frameCount], data, (size_t)len);
        s_frameLens[s_frameCount] = len;
        s_frameCount++;
    }
    return len;
}

static int32_t readBe32(const uint8_t *p)
{
    return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                     ((uint32_t)p[2] << 8) | (uint32_t)p[3]);
}

static uint16_t readBeU16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static int16_t readBeS16(const uint8_t *p)
{
    return (int16_t)readBeU16(p);
}

static void resetSink(void)
{
    memset(s_frames, 0, sizeof(s_frames));
    memset(s_frameLens, 0, sizeof(s_frameLens));
    s_frameCount = 0;
    s_writeAttempts = 0;
    s_sinkBusy = false;
}

void setUp(void)
{
    memset(&s_att, 0, sizeof(s_att));
    s_att.valid = true;
    s_att.rollCentideg = 1000;   /* 10.0 deg */
    s_att.pitchCentideg = 500;   /* +5.0 deg iNav nose-down */
    s_att.yawCentideg = 9000;    /* 90.0 deg */

    memset(&s_fix, 0, sizeof(s_fix));
    s_fix.valid = true;
    s_fix.latE7 = 475000000;
    s_fix.lonE7 = 85000000;
    s_fix.altMm = 512345;
    s_fix.speedCms = 1234;
    s_fix.courseCdeg = 27050;
    s_fix.satellites = 11;

    memset(&s_position, 0, sizeof(s_position));
    s_featureGps = true;

    resetSink();
    serialInit();
    mockSerialPlatformReset();
    TEST_ASSERT_TRUE(crsfTelemInit(fakeSink));
}

void tearDown(void)
{
}

static void test_attitude_frame_is_byte_exact(void)
{
    /* iNav telemetry/crsf.c:307 sends attitude.values.pitch unchanged, so the
     * +500 cdeg nose-down snapshot is +872 rad*10000 (0x0368). */
    const uint8_t expected[] = {
        0xC8, 0x08, 0x1E, 0x03, 0x68, 0x06, 0xD1, 0x3D, 0x5B, 0xA8
    };
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len;

    len = crsfBuildAttitudeFrame(&s_att, frame, (int)sizeof(frame));

    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, frame, sizeof(expected));
}

static void test_position_frame_is_byte_exact(void)
{
    const uint8_t expected[] = {
        0xC8, 0x11, 0x02,
        0x1C, 0x4F, 0xEC, 0xC0,
        0x05, 0x10, 0xFF, 0x40,
        0x01, 0xBC,
        0x69, 0xAA,
        0x05, 0xE8,
        0x0B,
        0xAE
    };
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len;

    len = crsfBuildPositionFrame(&s_fix, 51234, frame, (int)sizeof(frame));

    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, frame, sizeof(expected));
}

static void test_frames_have_valid_length_and_crc(void)
{
    uint8_t att[CRSF_FRAME_SIZE_MAX];
    uint8_t pos[CRSF_FRAME_SIZE_MAX];
    int attLen;
    int posLen;

    attLen = crsfBuildAttitudeFrame(&s_att, att, (int)sizeof(att));
    posLen = crsfBuildPositionFrame(&s_fix, 0, pos, (int)sizeof(pos));

    TEST_ASSERT_EQUAL_HEX8(CRSF_ADDRESS_FLIGHT_CONTROLLER, att[0]);
    TEST_ASSERT_EQUAL_HEX8(0x08, att[1]);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_ATTITUDE, att[2]);
    TEST_ASSERT_EQUAL_HEX8(crsfCrc8(&att[2], 7), att[attLen - 1]);

    TEST_ASSERT_EQUAL_HEX8(CRSF_ADDRESS_FLIGHT_CONTROLLER, pos[0]);
    TEST_ASSERT_EQUAL_HEX8(0x11, pos[1]);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_GPS, pos[2]);
    TEST_ASSERT_EQUAL_HEX8(crsfCrc8(&pos[2], 16), pos[posLen - 1]);
}

static void test_attitude_angles_wrap_and_preserve_sign(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len;

    s_att.rollCentideg = 18000;
    s_att.pitchCentideg = 18000;
    s_att.yawCentideg = 18000;
    len = crsfBuildAttitudeFrame(&s_att, frame, (int)sizeof(frame));
    TEST_ASSERT_EQUAL_INT(10, len);
    TEST_ASSERT_EQUAL_HEX8(0x7A, frame[3]);  /* pitch = 31415 (iNav direct) */
    TEST_ASSERT_EQUAL_HEX8(0xB7, frame[4]);
    TEST_ASSERT_EQUAL_HEX8(0x7A, frame[5]);  /* roll = 31415 */
    TEST_ASSERT_EQUAL_HEX8(0xB7, frame[6]);

    s_att.rollCentideg = 0;
    s_att.pitchCentideg = 0;
    s_att.yawCentideg = 35999;
    len = crsfBuildAttitudeFrame(&s_att, frame, (int)sizeof(frame));
    TEST_ASSERT_EQUAL_INT(10, len);
    TEST_ASSERT_EQUAL_HEX8(0xFF, frame[7]);  /* yaw wraps to -0.1 deg */
    TEST_ASSERT_EQUAL_HEX8(0xEF, frame[8]);
}

static void test_position_scales_speed_altitude_and_course(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len;

    s_fix.latE7 = 0;
    s_fix.lonE7 = 0;
    s_fix.speedCms = 1000;       /* 36.0 km/h -> 360 */
    s_fix.courseCdeg = 35999;
    s_fix.satellites = 0;

    len = crsfBuildPositionFrame(&s_fix, -50, frame, (int)sizeof(frame));

    TEST_ASSERT_EQUAL_INT(19, len);
    TEST_ASSERT_EQUAL_HEX8(0x01, frame[11]);
    TEST_ASSERT_EQUAL_HEX8(0x68, frame[12]);
    TEST_ASSERT_EQUAL_HEX8(0x8C, frame[13]);
    TEST_ASSERT_EQUAL_HEX8(0x9F, frame[14]);
    TEST_ASSERT_EQUAL_HEX8(0x03, frame[15]);
    TEST_ASSERT_EQUAL_HEX8(0xE8, frame[16]);
    TEST_ASSERT_EQUAL_UINT8(0, frame[17]);
}

/* Acceptance: iNav telemetry/crsf.c:471-476,508-511 schedules the GPS frame
 * from feature(FEATURE_GPS) alone; a missing fix still produces a frame. */
static void test_acceptance_gps_frame_without_fix_is_still_sent(void)
{
    s_featureGps = true;

    crsfTelemProcess(0u, &s_att, NULL, true, 12.3f);
    crsfTelemProcess(33u, &s_att, NULL, true, 12.3f);

    TEST_ASSERT_EQUAL_INT(2, s_frameCount);
    TEST_ASSERT_EQUAL_INT(19, s_frameLens[1]);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_GPS, s_frames[1][2]);
}

static void test_null_fix_with_feature_on_sends_zeroed_gps_frame(void)
{
    s_featureGps = true;

    crsfTelemProcess(0u, &s_att, NULL, true, 12.3f);
    crsfTelemProcess(33u, &s_att, NULL, true, 12.3f);

    TEST_ASSERT_EQUAL_INT(2, s_frameCount);
    TEST_ASSERT_EQUAL_INT(0, readBe32(&s_frames[1][3]));
    TEST_ASSERT_EQUAL_INT(0, readBe32(&s_frames[1][7]));
    TEST_ASSERT_EQUAL_INT(0, readBeU16(&s_frames[1][11]));
    TEST_ASSERT_EQUAL_INT(0, readBeU16(&s_frames[1][13]));
    TEST_ASSERT_EQUAL_INT(1000, readBeU16(&s_frames[1][15]));
    TEST_ASSERT_EQUAL_UINT8(0, s_frames[1][17]);
    TEST_ASSERT_EQUAL_HEX8(crsfCrc8(&s_frames[1][2], 16), s_frames[1][18]);
}

static void test_feature_gps_off_suppresses_gps_slot(void)
{
    s_featureGps = false;

    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);
    crsfTelemProcess(33u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(1, s_frameCount);

    crsfTelemProcess(66u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(2, s_frameCount);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_AIRSPEED, s_frames[1][2]);
}

static void test_service_uses_estimated_position_altitude(void)
{
    s_position.altMm = 123000;
    s_featureGps = true;

    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);
    crsfTelemProcess(33u, &s_att, &s_fix, true, 12.3f);

    TEST_ASSERT_EQUAL_INT(2, s_frameCount);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_GPS, s_frames[1][2]);
    TEST_ASSERT_EQUAL_INT(1123, readBeU16(&s_frames[1][15]));
}

static void test_invalid_attitude_suppressed_but_invalid_position_sent(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];

    TEST_ASSERT_EQUAL_INT(0, crsfBuildAttitudeFrame(NULL, frame,
                                                    (int)sizeof(frame)));
    s_att.valid = false;
    TEST_ASSERT_EQUAL_INT(0, crsfBuildAttitudeFrame(&s_att, frame,
                                                    (int)sizeof(frame)));

    TEST_ASSERT_EQUAL_INT(0, crsfBuildPositionFrame(NULL, 0, frame,
                                                    (int)sizeof(frame)));
    s_fix.valid = false;
    TEST_ASSERT_EQUAL_INT(19, crsfBuildPositionFrame(&s_fix, 0, frame,
                                                     (int)sizeof(frame)));
}

static void test_null_and_short_buffers_are_rejected(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];

    TEST_ASSERT_EQUAL_INT(0, crsfBuildAttitudeFrame(&s_att, NULL,
                                                    (int)sizeof(frame)));
    TEST_ASSERT_EQUAL_INT(0, crsfBuildAttitudeFrame(&s_att, frame, 0));
    TEST_ASSERT_EQUAL_INT(0, crsfBuildAttitudeFrame(&s_att, frame, -1));
    TEST_ASSERT_EQUAL_INT(0, crsfBuildAttitudeFrame(&s_att, frame, 7));
    TEST_ASSERT_EQUAL_INT(0, crsfBuildAttitudeFrame(&s_att, frame, 9));

    TEST_ASSERT_EQUAL_INT(0, crsfBuildPositionFrame(&s_fix, 0, NULL,
                                                    (int)sizeof(frame)));
    TEST_ASSERT_EQUAL_INT(0, crsfBuildPositionFrame(&s_fix, 0, frame, 0));
    TEST_ASSERT_EQUAL_INT(0, crsfBuildPositionFrame(&s_fix, 0, frame, -1));
    TEST_ASSERT_EQUAL_INT(0, crsfBuildPositionFrame(&s_fix, 0, frame, 18));
}

static void test_out_of_range_coordinates_still_send_frame(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];

    s_fix.latE7 = 900000001;
    TEST_ASSERT_EQUAL_INT(19, crsfBuildPositionFrame(&s_fix, 0, frame,
                                                     (int)sizeof(frame)));
    TEST_ASSERT_EQUAL_INT(900000001, readBe32(&frame[3]));
    s_fix.latE7 = -900000001;
    TEST_ASSERT_EQUAL_INT(19, crsfBuildPositionFrame(&s_fix, 0, frame,
                                                     (int)sizeof(frame)));
    s_fix.latE7 = 0;
    s_fix.lonE7 = 1800000001;
    TEST_ASSERT_EQUAL_INT(19, crsfBuildPositionFrame(&s_fix, 0, frame,
                                                     (int)sizeof(frame)));
    TEST_ASSERT_EQUAL_INT(1800000001, readBe32(&frame[7]));

    TEST_ASSERT_EQUAL_INT(10, crsfBuildAttitudeFrame(&s_att, frame,
                                                     (int)sizeof(frame)));
}

static void test_geodetic_boundaries_are_accepted(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];

    s_fix.latE7 = 900000000;
    s_fix.lonE7 = 1800000000;
    TEST_ASSERT_EQUAL_INT(19, crsfBuildPositionFrame(&s_fix, 0, frame,
                                                     (int)sizeof(frame)));
    s_fix.latE7 = -900000000;
    s_fix.lonE7 = -1800000000;
    TEST_ASSERT_EQUAL_INT(19, crsfBuildPositionFrame(&s_fix, 0, frame,
                                                     (int)sizeof(frame)));
}

static void test_attitude_boundary_values(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len;

    s_att.rollCentideg = 18000;
    s_att.pitchCentideg = 18000;
    s_att.yawCentideg = 18000;
    len = crsfBuildAttitudeFrame(&s_att, frame, (int)sizeof(frame));
    TEST_ASSERT_EQUAL_INT(10, len);
    TEST_ASSERT_EQUAL_INT(31415, readBeS16(&frame[3]));
    TEST_ASSERT_EQUAL_INT(31415, readBeS16(&frame[5]));
    TEST_ASSERT_EQUAL_INT(31415, readBeS16(&frame[7]));

    s_att.rollCentideg = 0;
    s_att.pitchCentideg = 0;
    s_att.yawCentideg = 0;
    len = crsfBuildAttitudeFrame(&s_att, frame, (int)sizeof(frame));
    TEST_ASSERT_EQUAL_INT(10, len);
    TEST_ASSERT_EQUAL_INT(0, readBeS16(&frame[3]));
    TEST_ASSERT_EQUAL_INT(0, readBeS16(&frame[5]));
    TEST_ASSERT_EQUAL_INT(0, readBeS16(&frame[7]));

    s_att.yawCentideg = 3599;
    len = crsfBuildAttitudeFrame(&s_att, frame, (int)sizeof(frame));
    TEST_ASSERT_EQUAL_INT(10, len);
    TEST_ASSERT_EQUAL_INT(6265, readBeS16(&frame[7]));

    s_att.valid = false;
    TEST_ASSERT_EQUAL_INT(0, crsfBuildAttitudeFrame(&s_att, frame,
                                                    (int)sizeof(frame)));
}

static void test_position_boundary_values(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len;

    s_fix.latE7 = 900000000;
    s_fix.lonE7 = -1800000000;
    s_fix.speedCms = 0;
    s_fix.courseCdeg = 36000;
    s_fix.satellites = 0;
    len = crsfBuildPositionFrame(&s_fix, -100000, frame, (int)sizeof(frame));
    TEST_ASSERT_EQUAL_INT(19, len);
    TEST_ASSERT_EQUAL_INT(900000000, readBe32(&frame[3]));
    TEST_ASSERT_EQUAL_INT(-1800000000, readBe32(&frame[7]));
    TEST_ASSERT_EQUAL_INT(0, readBeU16(&frame[11]));
    TEST_ASSERT_EQUAL_INT(0, readBeU16(&frame[13]));
    TEST_ASSERT_EQUAL_INT(0, readBeU16(&frame[15]));
    TEST_ASSERT_EQUAL_INT(0, frame[17]);

    s_fix.latE7 = -900000000;
    s_fix.lonE7 = 1800000000;
    s_fix.speedCms = 200000;
    s_fix.courseCdeg = 35999;
    s_fix.satellites = 255;
    len = crsfBuildPositionFrame(&s_fix, 123400, frame, (int)sizeof(frame));
    TEST_ASSERT_EQUAL_INT(19, len);
    TEST_ASSERT_EQUAL_INT(-900000000, readBe32(&frame[3]));
    TEST_ASSERT_EQUAL_INT(1800000000, readBe32(&frame[7]));
    TEST_ASSERT_EQUAL_INT(65535, readBeU16(&frame[11]));
    TEST_ASSERT_EQUAL_INT(35999, readBeU16(&frame[13]));
    TEST_ASSERT_EQUAL_INT(2234, readBeU16(&frame[15]));
    TEST_ASSERT_EQUAL_INT(255, frame[17]);

    s_fix.valid = false;
    TEST_ASSERT_EQUAL_INT(19, crsfBuildPositionFrame(&s_fix, 0, frame,
                                                     (int)sizeof(frame)));
}

static void test_failed_attitude_build_does_not_disturb_airspeed(void)
{
    const uint8_t expectedAirspeed[] = {
        0xC8, 0x04, 0x0A, 0x00, 0x7B, 0xDD
    };
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int len;

    TEST_ASSERT_EQUAL_INT(0, crsfBuildAttitudeFrame(&s_att, frame, 9));
    len = crsfBuildAirspeedFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, 12.3f,
                                 frame, sizeof(frame));
    TEST_ASSERT_EQUAL_INT((int)sizeof(expectedAirspeed), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expectedAirspeed, frame,
                                  sizeof(expectedAirspeed));
}

static void test_service_rotates_three_slots_at_ten_hertz(void)
{
    /* iNav spreads three frame types over CRSF_CYCLETIME_US 100 ms, so one
     * slot is due every 33 ms (integer division). */
    TEST_ASSERT_TRUE(crsfTelemInit(fakeSink));

    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(1, s_frameCount);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_ATTITUDE, s_frames[0][2]);

    crsfTelemProcess(32u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(1, s_frameCount);

    crsfTelemProcess(33u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(2, s_frameCount);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_GPS, s_frames[1][2]);

    crsfTelemProcess(66u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(3, s_frameCount);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_AIRSPEED, s_frames[2][2]);

    crsfTelemProcess(99u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(4, s_frameCount);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_ATTITUDE, s_frames[3][2]);
}

static void test_airspeed_slot_is_not_gated_on_zero(void)
{
    TEST_ASSERT_TRUE(crsfTelemInit(fakeSink));

    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);
    crsfTelemProcess(33u, &s_att, &s_fix, true, 12.3f);
    crsfTelemProcess(66u, &s_att, &s_fix, true, 0.0f);

    TEST_ASSERT_EQUAL_INT(3, s_frameCount);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_AIRSPEED, s_frames[2][2]);
    TEST_ASSERT_EQUAL_HEX8(0x00, s_frames[2][3]);
    TEST_ASSERT_EQUAL_HEX8(0x00, s_frames[2][4]);
}

static void test_service_drops_frame_when_port_is_busy(void)
{
    TEST_ASSERT_TRUE(crsfTelemInit(fakeSink));
    s_sinkBusy = true;

    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(1, s_writeAttempts);
    TEST_ASSERT_EQUAL_INT(0, s_frameCount);

    crsfTelemProcess(32u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(1, s_writeAttempts);

    s_sinkBusy = false;
    crsfTelemProcess(33u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(2, s_writeAttempts);
    TEST_ASSERT_EQUAL_INT(1, s_frameCount);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_GPS, s_frames[0][2]);
}

static void test_service_requires_link_and_valid_sources(void)
{
    TEST_ASSERT_TRUE(crsfTelemInit(fakeSink));

    crsfTelemProcess(0u, &s_att, &s_fix, false, 12.3f);
    TEST_ASSERT_EQUAL_INT(0, s_writeAttempts);

    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(1, s_writeAttempts);

    s_att.valid = false;
    crsfTelemProcess(33u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(2, s_writeAttempts);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_GPS, s_frames[1][2]);

    s_fix.valid = false;
    crsfTelemProcess(66u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(3, s_writeAttempts);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_AIRSPEED, s_frames[2][2]);

    crsfTelemProcess(99u, &s_att, &s_fix, true, 12.3f);
    TEST_ASSERT_EQUAL_INT(3, s_writeAttempts);
}

static void test_init_rejects_null_sink(void)
{
    TEST_ASSERT_FALSE(crsfTelemInit(NULL));
}

static void test_failed_reinit_clears_previous_binding(void)
{
    /* A runtime remap can leave no CRSF receiver open.  The failed re-init must
     * disable the previous sink/port instead of emitting on stale state. */
    TEST_ASSERT_FALSE(crsfTelemInit(NULL));

    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);

    TEST_ASSERT_EQUAL_INT(0, s_writeAttempts);
    TEST_ASSERT_EQUAL_INT(0, s_frameCount);
}

static void test_runtime_receiver_port_preferred_over_callback(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];

    TEST_ASSERT_TRUE(serialOpen(TELEM_TEST_PORT, PORT_FUNCTION_SERIAL_RX,
                                420000u, frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);

    TEST_ASSERT_EQUAL_INT(0, s_writeAttempts);
    TEST_ASSERT_EQUAL_INT(10, mockSerialPlatformTakeTx(
                                  TELEM_TEST_PORT, frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_ATTITUDE, frame[2]);
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(TELEM_ALT_PORT));
}

static void test_non_crsf_receiver_port_keeps_callback_fallback(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];

    TEST_ASSERT_TRUE(serialOpen(TELEM_TEST_PORT, PORT_FUNCTION_SERIAL_RX,
                                115200u, frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);

    TEST_ASSERT_EQUAL_INT(1, s_writeAttempts);
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(TELEM_TEST_PORT));
    TEST_ASSERT_EQUAL_INT(CRSF_FRAMETYPE_ATTITUDE, s_frames[0][2]);
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTakeTx(TELEM_TEST_PORT, frame,
                                                      sizeof(frame)));
}

static void test_explicit_port_identifier_overrides_runtime_lookup(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];

    TEST_ASSERT_TRUE(serialOpen(TELEM_TEST_PORT, PORT_FUNCTION_SERIAL_RX,
                                420000u, frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(serialOpen(TELEM_ALT_PORT, PORT_FUNCTION_SERIAL_RX,
                                420000u, frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(crsfTelemInit(fakeSink));
    TEST_ASSERT_TRUE(crsfTelemBindPort(TELEM_ALT_PORT));
    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);

    TEST_ASSERT_EQUAL_INT(0, s_writeAttempts);
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(TELEM_TEST_PORT));
    TEST_ASSERT_EQUAL_INT(10, mockSerialPlatformTakeTx(TELEM_ALT_PORT, frame,
                                                       sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_ATTITUDE, frame[2]);
}

static void test_null_sink_accepted_when_runtime_receiver_exists(void)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];

    TEST_ASSERT_TRUE(serialOpen(TELEM_TEST_PORT, PORT_FUNCTION_SERIAL_RX,
                                420000u, frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(crsfTelemInit(NULL));
    crsfTelemProcess(0u, &s_att, &s_fix, true, 12.3f);

    TEST_ASSERT_EQUAL_INT(0, s_writeAttempts);
    TEST_ASSERT_EQUAL_INT(10, mockSerialPlatformTakeTx(
                                  TELEM_TEST_PORT, frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_ATTITUDE, frame[2]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_attitude_frame_is_byte_exact);
    RUN_TEST(test_position_frame_is_byte_exact);
    RUN_TEST(test_frames_have_valid_length_and_crc);
    RUN_TEST(test_attitude_angles_wrap_and_preserve_sign);
    RUN_TEST(test_acceptance_gps_frame_without_fix_is_still_sent);
    RUN_TEST(test_null_fix_with_feature_on_sends_zeroed_gps_frame);
    RUN_TEST(test_feature_gps_off_suppresses_gps_slot);
    RUN_TEST(test_service_uses_estimated_position_altitude);
    RUN_TEST(test_position_scales_speed_altitude_and_course);
    RUN_TEST(test_invalid_attitude_suppressed_but_invalid_position_sent);
    RUN_TEST(test_null_and_short_buffers_are_rejected);
    RUN_TEST(test_out_of_range_coordinates_still_send_frame);
    RUN_TEST(test_geodetic_boundaries_are_accepted);
    RUN_TEST(test_attitude_boundary_values);
    RUN_TEST(test_position_boundary_values);
    RUN_TEST(test_failed_attitude_build_does_not_disturb_airspeed);
    RUN_TEST(test_service_rotates_three_slots_at_ten_hertz);
    RUN_TEST(test_airspeed_slot_is_not_gated_on_zero);
    RUN_TEST(test_service_drops_frame_when_port_is_busy);
    RUN_TEST(test_service_requires_link_and_valid_sources);
    RUN_TEST(test_init_rejects_null_sink);
    RUN_TEST(test_failed_reinit_clears_previous_binding);
    RUN_TEST(test_runtime_receiver_port_preferred_over_callback);
    RUN_TEST(test_non_crsf_receiver_port_keeps_callback_fallback);
    RUN_TEST(test_explicit_port_identifier_overrides_runtime_lookup);
    RUN_TEST(test_null_sink_accepted_when_runtime_receiver_exists);
    return UNITY_END();
}
