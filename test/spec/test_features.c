#include "unity.h"

#include "beep/feature_config.h"
#include "config/param.h"
#include "config/port_config.h"

#include <stdint.h>

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    portConfigInit();
    TEST_ASSERT_TRUE(featureConfigInit());
}

void tearDown(void)
{
}

static void assertApplied(bool beeper, int16_t pin, bool statusLed)
{
    TEST_ASSERT_EQUAL_INT(beeper, featureBeeperEnabled());
    TEST_ASSERT_EQUAL_INT(pin == 255, !featureBeeperBound());
    TEST_ASSERT_EQUAL_INT16(pin, featureBeeperPin());
    TEST_ASSERT_EQUAL_INT(statusLed, featureStatusLedEnabled());
}

static int32_t paramValue(const char *name)
{
    int32_t value = -1;

    TEST_ASSERT_TRUE(paramGet(name, &value));
    return value;
}

static void test_defaults_are_applied(void)
{
    assertApplied(false, 255, true);
    TEST_ASSERT_EQUAL_INT32(0, paramValue("feature_beeper"));
    TEST_ASSERT_EQUAL_INT32(255, paramValue("beeper_pin"));
    TEST_ASSERT_EQUAL_INT32(1, paramValue("feature_status_led"));
}

static void test_enabling_unbound_beeper_is_reported(void)
{
    int32_t applied = 0;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("feature_beeper", 1, &applied));
    TEST_ASSERT_FALSE(featureConfigPrepareSave(false, err, sizeof(err)));
    TEST_ASSERT_TRUE(err[0] != '\0');
    TEST_ASSERT_FALSE(featureBeeperEnabled());
    TEST_ASSERT_FALSE(featureBeeperBound());
}

static void test_boot_reports_unbound_beeper(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("feature_beeper", 1, &applied));
    TEST_ASSERT_FALSE(featureConfigInit());
    TEST_ASSERT_FALSE(featureBeeperEnabled());
    TEST_ASSERT_FALSE(featureBeeperBound());
}

static void test_armed_rejects_enabling(void)
{
    int32_t applied = 0;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("beeper_pin", 5, &applied));
    TEST_ASSERT_TRUE(paramSet("feature_beeper", 1, &applied));
    TEST_ASSERT_FALSE(featureConfigPrepareSave(true, err, sizeof(err)));
    TEST_ASSERT_FALSE(featureBeeperEnabled());
    TEST_ASSERT_EQUAL_INT32(1, paramValue("feature_beeper"));
}

static void test_armed_rejects_disabling_status_led(void)
{
    int32_t applied = 0;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, &applied));
    TEST_ASSERT_FALSE(featureConfigPrepareSave(true, err, sizeof(err)));
    TEST_ASSERT_TRUE(featureStatusLedEnabled());
}

static void test_armed_service_restores_parameters(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("beeper_pin", 5, &applied));
    TEST_ASSERT_TRUE(paramSet("feature_beeper", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, &applied));

    featureConfigService(true);

    TEST_ASSERT_EQUAL_INT32(0, paramValue("feature_beeper"));
    TEST_ASSERT_EQUAL_INT32(255, paramValue("beeper_pin"));
    TEST_ASSERT_EQUAL_INT32(1, paramValue("feature_status_led"));
    assertApplied(false, 255, true);
}

static void test_disarmed_beeper_takes_ownership(void)
{
    int32_t applied = 0;
    char err[96] = "";
    pinResourceUsage_t usage;
    int8_t pool[16];
    uint8_t count;

    TEST_ASSERT_TRUE(paramSet("beeper_pin", 5, &applied));
    TEST_ASSERT_TRUE(paramSet("feature_beeper", 1, &applied));
    TEST_ASSERT_TRUE(featureConfigPrepareSave(false, err, sizeof(err)));
    assertApplied(true, 5, true);

    pinResourceCaptureUsage(&usage);
    TEST_ASSERT_TRUE(usage.beeperEnabled);
    TEST_ASSERT_EQUAL_INT16(5, usage.beeperPin);

    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    for (uint8_t i = 0; i < count; ++i) {
        TEST_ASSERT_NOT_EQUAL_INT8(5, pool[i]);
    }
}

static void test_status_led_returns_on(void)
{
    int32_t applied = 0;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, &applied));
    TEST_ASSERT_TRUE(featureConfigPrepareSave(false, err, sizeof(err)));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, &applied));
    TEST_ASSERT_TRUE(featureConfigPrepareSave(false, err, sizeof(err)));
    assertApplied(false, 255, true);
}

static void test_repeated_init_reads_live_bound_parameters(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("beeper_pin", 5, &applied));
    TEST_ASSERT_TRUE(paramSet("feature_beeper", 1, &applied));
    TEST_ASSERT_TRUE(featureConfigInit());
    assertApplied(true, 5, true);

    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, &applied));
    TEST_ASSERT_TRUE(featureConfigInit());
    assertApplied(true, 5, false);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults_are_applied);
    RUN_TEST(test_enabling_unbound_beeper_is_reported);
    RUN_TEST(test_boot_reports_unbound_beeper);
    RUN_TEST(test_armed_rejects_enabling);
    RUN_TEST(test_armed_rejects_disabling_status_led);
    RUN_TEST(test_armed_service_restores_parameters);
    RUN_TEST(test_disarmed_beeper_takes_ownership);
    RUN_TEST(test_status_led_returns_on);
    RUN_TEST(test_repeated_init_reads_live_bound_parameters);
    return UNITY_END();
}
