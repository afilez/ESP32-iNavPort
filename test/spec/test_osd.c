/*
 * P11 - OSD wind element tests.
 *
 * The estimator getters are stubbed so the test pins the renderer format:
 * iNav's wind symbols, the decoration index and the centi-km/h 3-character
 * number.  An invalid estimate must leave the element blank.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "math/fixed.h"
#include "osd/osd.h"
#include "rc/failsafe.h"
#include "rx/rx.h"
#include "sensors/bmp180.h"

#include <string.h>

static bool s_valid;
static q16_t s_horizontal;
static q16_t s_vertical;
static int32_t s_course;
static int32_t s_yawCdeg;
static rxRuntimeState_t s_rxState;

bool windEstimatorValid(void)
{
    return s_valid;
}

q16_t windEstimatorHorizontalSpeed(int32_t *courseCdeg)
{
    if (courseCdeg != NULL) {
        *courseCdeg = s_course;
    }
    return s_horizontal;
}

q16_t windEstimatorSpeed(int axis)
{
    return axis == 2 ? s_vertical : 0;
}

const rxRuntimeState_t *rxGetRuntimeState(void)
{
    return &s_rxState;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    (void)channel;
    return 1500;
}

uint32_t platformMillis(void)
{
    return 0;
}

bool sensorBusGetBaro(baroSample_t *out)
{
    (void)out;
    return false;
}

float mspSensorGetDiffPressure(void)
{
    return 0.0f;
}

bool feature(uint32_t mask)
{
    (void)mask;
    return true;
}

uint32_t rcModesGetBoxMask(void)
{
    return 0;
}

failsafeState_t failsafeGetState(void)
{
    failsafeState_t state;

    memset(&state, 0, sizeof(state));
    return state;
}

uint8_t pidGainToWire(q16_t gain)
{
    (void)gain;
    return 0;
}

bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                           int32_t *yawCdeg, bool *valid)
{
    *rollCdeg = 0;
    *pitchCdeg = 0;
    *yawCdeg = s_yawCdeg;
    *valid = true;
    return true;
}

void setUp(void)
{
    memset(&s_rxState, 0, sizeof(s_rxState));
    s_valid = false;
    s_horizontal = 0;
    s_vertical = 0;
    s_course = 0;
    s_yawCdeg = 0;
    osdInit();
    memset(osdLayouts()->item_pos, 0, sizeof(osdLayouts()->item_pos));
    osdLayouts()->item_pos[0][OSD_WIND_SPEED_HORIZONTAL] =
        OSD_POS(0, 0) | OSD_VISIBLE_FLAG;
    osdLayouts()->item_pos[0][OSD_WIND_SPEED_VERTICAL] =
        OSD_POS(0, 1) | OSD_VISIBLE_FLAG;
    osdSetLayout(0);
}

void tearDown(void)
{
}

static void test_horizontal_renders_inav_symbols_and_kmh(void)
{
    s_valid = true;
    s_horizontal = 1000 * Q16_ONE;
    s_course = 9000;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_WIND_HORIZONTAL, osdCharAt(0, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_DECORATION + 2, osdCharAt(1, 0));
    TEST_ASSERT_EQUAL_HEX16('3', osdCharAt(2, 0));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('6' - '0') + SYM_ZERO_HALF_TRAILING_DOT), osdCharAt(3, 0));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(4, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_KMH, osdCharAt(5, 0));
}

static void test_horizontal_direction_follows_yaw(void)
{
    s_valid = true;
    s_horizontal = 1000 * Q16_ONE;
    s_course = 9000;

    s_yawCdeg = 0;
    osdRender();
    TEST_ASSERT_EQUAL_HEX16(SYM_DECORATION + 2, osdCharAt(1, 0));

    s_yawCdeg = 9000;
    osdRender();
    TEST_ASSERT_EQUAL_HEX16(SYM_DECORATION, osdCharAt(1, 0));
}

static void test_vertical_up_and_down_symbols(void)
{
    s_valid = true;
    s_vertical = -200 * Q16_ONE;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_WIND_VERTICAL, osdCharAt(0, 1));
    TEST_ASSERT_EQUAL_HEX16(SYM_AH_DECORATION_UP, osdCharAt(1, 1));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('7' - '0') + SYM_ZERO_HALF_TRAILING_DOT), osdCharAt(2, 1));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(3, 1));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(4, 1));
    TEST_ASSERT_EQUAL_HEX16(SYM_KMH, osdCharAt(5, 1));

    s_vertical = 200 * Q16_ONE;
    osdRender();
    TEST_ASSERT_EQUAL_HEX16(SYM_AH_DECORATION_DOWN, osdCharAt(1, 1));
}

static void test_invalid_estimate_leaves_the_element_blank(void)
{
    s_valid = false;
    s_horizontal = 1000 * Q16_ONE;
    s_vertical = -200 * Q16_ONE;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(0, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(1, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(2, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(0, 1));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(1, 1));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(2, 1));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_horizontal_renders_inav_symbols_and_kmh);
    RUN_TEST(test_horizontal_direction_follows_yaw);
    RUN_TEST(test_vertical_up_and_down_symbols);
    RUN_TEST(test_invalid_estimate_leaves_the_element_blank);
    return UNITY_END();
}
