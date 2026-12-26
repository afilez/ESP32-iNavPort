/*
 * Host tests for the WS2812 strip driver.
 *
 * test/spec/mocks/mock_ws2812.c replaces the ESP-IDF HAL so the frame
 * payload, pixel count and reset contract can be observed without hardware.
 */

#include "unity.h"

#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "led_config.h"
#include "led_effect.h"
#include "led_strip.h"
#include "mock_ws2812.h"
#include "nav/nmea.h"
#include "pwm/output_candidate.h"
#include "pwm/output_model.h"
#include "pwm/output_slot.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Frame-capture mock API implemented in mocks/mock_ws2812.c. The shared mock
 * header is outside this task's claim list, so the prototypes live here. */
void mockWs2812SetFrameResult(bool result);
int mockWs2812FrameCalls(void);
uint16_t mockWs2812FrameCount(void);
bool mockWs2812FramePixel(uint16_t index, uint8_t grb[3]);
bool mockWs2812LastFrameReset(void);

static int s_paramGetCalls;

bool __real_paramGet(const char *name, int32_t *out);
bool __wrap_paramGet(const char *name, int32_t *out)
{
    ++s_paramGetCalls;
    return __real_paramGet(name, out);
}

static bool s_gnssHaveFix;
static gnssFix_t s_gnssFix;
static bool s_gnssHasCommunication;

bool gnssGetFix(gnssFix_t *out)
{
    if (!s_gnssHaveFix) {
        return false;
    }
    *out = s_gnssFix;
    return true;
}

bool gnssSolutionHasCommunication(void)
{
    return s_gnssHasCommunication;
}

void setUp(void)
{
    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    ledStripDeinit();
    mockWs2812Reset();
    s_gnssHaveFix = false;
    memset(&s_gnssFix, 0, sizeof(s_gnssFix));
    s_gnssHasCommunication = false;
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    s_paramGetCalls = 0;
}

void tearDown(void)
{
}

static void assertPixel(uint16_t index, uint8_t g, uint8_t r, uint8_t b)
{
    uint8_t grb[3];

    TEST_ASSERT_TRUE(mockWs2812FramePixel(index, grb));
    TEST_ASSERT_EQUAL_UINT8(g, grb[0]);
    TEST_ASSERT_EQUAL_UINT8(r, grb[1]);
    TEST_ASSERT_EQUAL_UINT8(b, grb[2]);
}

void test_default_length_is_one_and_write_needs_init(void)
{
    TEST_ASSERT_EQUAL_UINT16(1, ledStripLength());
    TEST_ASSERT_FALSE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812FrameCalls());
}

void test_init_forwards_gpio_and_length(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 8));

    TEST_ASSERT_EQUAL_UINT16(8, ledStripLength());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_UINT8(8, mockWs2812InitGpio());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812FrameCalls());
}

void test_init_rejects_length_zero_and_above_max(void)
{
    uint16_t before = ledStripLength();

    TEST_ASSERT_FALSE(ledStripInit(8, 0));
    TEST_ASSERT_FALSE(ledStripInit(8, LED_STRIP_MAX_PIXELS + 1));

    TEST_ASSERT_EQUAL_UINT16(before, ledStripLength());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
}

void test_init_hal_failure_disables_write(void)
{
    mockWs2812SetInitResult(false);

    TEST_ASSERT_FALSE(ledStripInit(8, 8));
    ledStripSetAll(1, 2, 3);
    TEST_ASSERT_FALSE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812FrameCalls());
}

void test_one_pixel_frame_gbr_order_and_reset(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 1));
    TEST_ASSERT_TRUE(ledStripSetPixel(0, 10, 20, 30));

    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    TEST_ASSERT_EQUAL_UINT16(1, mockWs2812FrameCount());
    assertPixel(0, 20, 10, 30);
    TEST_ASSERT_TRUE(mockWs2812LastFrameReset());
}

void test_eight_pixel_frame_keeps_input_order(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 8));

    for (uint16_t i = 0; i < 8; i++) {
        uint8_t r = (uint8_t)i;
        uint8_t g = (uint8_t)(100u + i);
        uint8_t b = (uint8_t)(200u + i);

        TEST_ASSERT_TRUE(ledStripSetPixel(i, r, g, b));
    }

    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    TEST_ASSERT_EQUAL_UINT16(8, mockWs2812FrameCount());

    for (uint16_t i = 0; i < 8; i++) {
        assertPixel(i, (uint8_t)(100u + i), (uint8_t)i,
                    (uint8_t)(200u + i));
    }
    TEST_ASSERT_TRUE(mockWs2812LastFrameReset());
}

void test_128_pixel_frame_single_transfer(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, LED_STRIP_MAX_PIXELS));
    ledStripSetAll(1, 2, 3);

    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    TEST_ASSERT_EQUAL_UINT16(LED_STRIP_MAX_PIXELS, mockWs2812FrameCount());
    assertPixel(0, 2, 1, 3);
    assertPixel(LED_STRIP_MAX_PIXELS - 1u, 2, 1, 3);
    TEST_ASSERT_TRUE(mockWs2812LastFrameReset());
}

void test_set_all_covers_active_length_only(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 4));
    ledStripSetAll(7, 8, 9);

    TEST_ASSERT_FALSE(ledStripSetPixel(4, 1, 1, 1));
    TEST_ASSERT_FALSE(ledStripSetPixel(5, 1, 1, 1));

    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_UINT16(4, mockWs2812FrameCount());
    for (uint16_t i = 0; i < 4; i++) {
        assertPixel(i, 8, 7, 9);
    }
}

void test_pixel_index_bounds(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 3));

    TEST_ASSERT_TRUE(ledStripSetPixel(2, 1, 2, 3));
    TEST_ASSERT_FALSE(ledStripSetPixel(3, 1, 2, 3));
    TEST_ASSERT_FALSE(ledStripSetPixel(65535, 1, 2, 3));
}

void test_write_failure_is_reported(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 2));
    ledStripSetAll(4, 5, 6);
    mockWs2812SetFrameResult(false);

    TEST_ASSERT_FALSE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    TEST_ASSERT_FALSE(mockWs2812LastFrameReset());
}

void test_reinit_updates_active_length(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 4));
    ledStripSetAll(1, 1, 1);
    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_UINT16(4, mockWs2812FrameCount());

    TEST_ASSERT_TRUE(ledStripInit(8, 2));
    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_UINT16(2, mockWs2812FrameCount());
    TEST_ASSERT_EQUAL_INT(2, mockWs2812FrameCalls());
}

void test_invalid_reinit_keeps_previous_length(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 4));

    TEST_ASSERT_FALSE(ledStripInit(8, 0));
    TEST_ASSERT_FALSE(ledStripInit(8, LED_STRIP_MAX_PIXELS + 1));

    TEST_ASSERT_EQUAL_UINT16(4, ledStripLength());
    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_UINT16(4, mockWs2812FrameCount());
}


static void configureSolid(uint8_t colorIndex)
{
    ledConfigInit();
    for (uint16_t i = 0; i < 4; i++) {
        ledConfig_t config;
        memset(&config, 0, sizeof(config));
        config.color = colorIndex;
        TEST_ASSERT_TRUE(ledConfigSet(i, &config));
    }
}

static void test_effect_repaints_at_5hz_and_skips_identical_frames(void)
{
    ledHsv_t white;

    mockWs2812Reset();
    ledEffectInit();
    configureSolid(0);
    white.h = 0;
    white.s = 0;
    white.v = 255;
    TEST_ASSERT_TRUE(ledConfigSetColor(0, &white));
    TEST_ASSERT_TRUE(ledStripInit(8, 4));

    /* iNav inverts saturation: s == 0 is fully saturated red. */
    ledEffectTick(0);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    assertPixel(0, 0, 255, 0);

    ledEffectTick(100);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());

    ledEffectTick(200);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());

    white.h = 0;
    white.s = 255;
    white.v = 255;
    TEST_ASSERT_TRUE(ledConfigSetColor(0, &white));

    ledEffectTick(300);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());

    /* s == 255 is grey/white. */
    ledEffectTick(400);
    TEST_ASSERT_EQUAL_INT(2, mockWs2812FrameCalls());
    assertPixel(0, 255, 255, 255);
}

/*
 * GPS layer fixtures.  iNav io/ledstrip.c:643-663 maps SENSOR_GPS to
 * gnssSolutionHasCommunication(), GPS_FIX to gnssGetFix().valid, and paints
 * GPSNOSATS/NOLOCK/LOCKED from the special-colour table.  The base function
 * code 5 is LED_FUNCTION_GPS (led_effect.c ledBaseFunction_e order).
 */
static void configureGpsStrip(void)
{
    ledHsv_t red = {0, 0, 255};
    ledHsv_t green = {120, 0, 255};
    ledHsv_t blue = {240, 0, 255};
    ledHsv_t black = {0, 0, 0};

    ledConfigInit();
    TEST_ASSERT_TRUE(ledConfigSetColor(0, &red));
    TEST_ASSERT_TRUE(ledConfigSetColor(1, &green));
    TEST_ASSERT_TRUE(ledConfigSetColor(2, &blue));
    TEST_ASSERT_TRUE(ledConfigSetColor(3, &black));
    /* Special-colour indexes follow ledSpecialColor_e: 3 BACKGROUND,
     * 5 GPSNOSATS, 6 GPSNOLOCK, 7 GPSLOCKED. */
    TEST_ASSERT_TRUE(ledConfigSetSpecialColor(3, 3));
    TEST_ASSERT_TRUE(ledConfigSetSpecialColor(5, 0));
    TEST_ASSERT_TRUE(ledConfigSetSpecialColor(6, 1));
    TEST_ASSERT_TRUE(ledConfigSetSpecialColor(7, 2));

    for (uint16_t i = 0; i < 4; i++) {
        ledConfig_t config;

        memset(&config, 0, sizeof(config));
        config.position = i;
        config.function = 5; /* LED_FUNCTION_GPS */
        TEST_ASSERT_TRUE(ledConfigSet(i, &config));
    }
    TEST_ASSERT_TRUE(ledStripInit(8, 4));
}

static void gpsLayerTick(void)
{
    /* Repaint slots are the even tick counts; 400 ms is the GPS timer. */
    ledEffectTick(0);
    ledEffectTick(200);
    ledEffectTick(400);
}

static void test_effect_gps_layer_active_without_communication(void)
{
    ledEffectInit();
    configureGpsStrip();
    s_gnssHaveFix = true;
    s_gnssFix.satellites = 7;
    s_gnssFix.valid = true;
    s_gnssHasCommunication = false;

    gpsLayerTick();

    /* No communication wins over the stale 7-satellite fix. */
    assertPixel(0, 0, 255, 0);
}

static void test_effect_gps_layer_no_satellites(void)
{
    ledEffectInit();
    configureGpsStrip();
    s_gnssHaveFix = true;
    s_gnssFix.satellites = 0;
    s_gnssFix.valid = false;
    s_gnssHasCommunication = true;

    gpsLayerTick();

    assertPixel(0, 0, 255, 0);
}

static void test_effect_gps_layer_no_lock(void)
{
    ledEffectInit();
    configureGpsStrip();
    s_gnssHaveFix = true;
    s_gnssFix.satellites = 7;
    s_gnssFix.valid = false;
    s_gnssHasCommunication = true;

    ledEffectTick(0);
    assertPixel(0, 0, 255, 0);
    ledEffectTick(200);
    ledEffectTick(400);

    assertPixel(0, 255, 0, 0);
}

static void test_effect_gps_layer_locked(void)
{
    ledEffectInit();
    configureGpsStrip();
    s_gnssHaveFix = true;
    s_gnssFix.satellites = 7;
    s_gnssFix.valid = true;
    s_gnssHasCommunication = true;

    ledEffectTick(0);
    assertPixel(0, 0, 0, 0);
    ledEffectTick(200);
    ledEffectTick(400);

    assertPixel(0, 0, 0, 255);
}

static void test_paramset_reaches_led_effect_without_param_lookups(void)
{
    ledHsv_t white = {0, 0, 255};

    mockWs2812Reset();
    ledConfigInit();
    for (uint16_t i = 0; i < 4; i++) {
        ledConfig_t config;

        memset(&config, 0, sizeof(config));
        config.color = 0;
        TEST_ASSERT_TRUE(ledConfigSet(i, &config));
    }
    TEST_ASSERT_TRUE(ledConfigSetColor(0, &white));
    TEST_ASSERT_TRUE(ledStripInit(8, 4));

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    ledEffectInit();
    s_paramGetCalls = 0;
    ledEffectTick(0);
    TEST_ASSERT_EQUAL_INT(0, mockWs2812FrameCalls());
    TEST_ASSERT_EQUAL_INT(0, s_paramGetCalls);

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
    ledEffectInit();
    s_paramGetCalls = 0;
    ledEffectTick(0);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    TEST_ASSERT_EQUAL_INT(0, s_paramGetCalls);

    TEST_ASSERT_TRUE(paramSet("ledstrip_visual_beeper", 1, NULL));
    TEST_ASSERT_TRUE(ledConfigVisualBeeper());
    TEST_ASSERT_TRUE(paramSet("ledstrip_visual_beeper", 0, NULL));
    TEST_ASSERT_FALSE(ledConfigVisualBeeper());

    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(false));
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(true));
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
    TEST_ASSERT_TRUE(ledConfigSetVisualBeeper(true));
    TEST_ASSERT_TRUE(ledConfigVisualBeeper());
    TEST_ASSERT_TRUE(ledConfigSetVisualBeeper(false));
    TEST_ASSERT_FALSE(ledConfigVisualBeeper());
}

static void test_candidate_model_claims_gy87_strip_pin(void)
{
    motorMixer_t motor = {65536, 0, 0, 0};
    servoMixer_t rule = {0, INPUT_RC_ROLL, 100, 0, -1};
    ledConfig_t config;
    int32_t value = 0;

    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_TRUE(outputModelCandidatePinInTable(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    portConfigInit();
    serialConfig.portConfigs[serialPortToRow(1u)].functionMask = 0u;
    serialConfig.portConfigs[serialPortToRow(2u)].functionMask = 0u;
    motorProfileReset();
    mixerProfilesReset();
    TEST_ASSERT_TRUE(motorMixerSet(0, &motor));
    TEST_ASSERT_TRUE(servoMixerSet(0, &rule));
    ledConfigInit();
    ledConfigSetStripPin(TARGET_LED_STRIP_GPIO);
    memset(&config, 0, sizeof(config));
    config.function = 1;
    for (uint16_t i = 0; i < 4u; ++i) {
        TEST_ASSERT_TRUE(ledConfigSet(i, &config));
    }
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelPlan()->activeCount);
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(true));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
    TEST_ASSERT_FALSE(ledStripReady());
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelPlan()->activeCount);

    outputConfigTestSetBootFrozen(false);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_TRUE(ledStripReady());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(false));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
    TEST_ASSERT_TRUE(ledStripReady());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812DeinitCalls());
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));

    outputConfigTestSetBootFrozen(false);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812DeinitCalls());
    TEST_ASSERT_FALSE(ledStripReady());
    outputConfigTestSetBootFrozen(false);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_default_length_is_one_and_write_needs_init);
    RUN_TEST(test_init_forwards_gpio_and_length);
    RUN_TEST(test_init_rejects_length_zero_and_above_max);
    RUN_TEST(test_init_hal_failure_disables_write);
    RUN_TEST(test_one_pixel_frame_gbr_order_and_reset);
    RUN_TEST(test_eight_pixel_frame_keeps_input_order);
    RUN_TEST(test_128_pixel_frame_single_transfer);
    RUN_TEST(test_set_all_covers_active_length_only);
    RUN_TEST(test_pixel_index_bounds);
    RUN_TEST(test_write_failure_is_reported);
    RUN_TEST(test_reinit_updates_active_length);
    RUN_TEST(test_invalid_reinit_keeps_previous_length);
    RUN_TEST(test_effect_repaints_at_5hz_and_skips_identical_frames);
    RUN_TEST(test_effect_gps_layer_active_without_communication);
    RUN_TEST(test_effect_gps_layer_no_satellites);
    RUN_TEST(test_effect_gps_layer_no_lock);
    RUN_TEST(test_effect_gps_layer_locked);
    RUN_TEST(test_paramset_reaches_led_effect_without_param_lookups);
    RUN_TEST(test_candidate_model_claims_gy87_strip_pin);
    return UNITY_END();
}
