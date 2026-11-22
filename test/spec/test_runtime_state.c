/*
 * Runtime platform state and the fixed-wing auto-mode predicate host test.
 *
 * Provenance: iNav 8.0 src/main/fc/runtime_config.h:122,137 (FIXED_WING_LEGACY
 * bit 4, AIRPLANE bit 17), src/main/flight/mixer.c:160-185
 * (mixerUpdateStateFlags) and src/main/fc/rc_modes.c:122-134
 * (isFwAutoModeActive).  The box names are the project's permanent-id table:
 * BOXAUTOTUNE, BOXSERVOAUTOTRIM, BOXAUTOLEVELTRIM.
 *
 * The receiver is replaced by a raw snapshot so an auxiliary channel can drive
 * several box conditions at once.
 */
#include "unity.h"

#include "config/param.h"
#include "config/pg.h"
#include "control/mixer.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "rx/rx.h"

#include <string.h>

static rcChannels_t s_rx;

const rcChannels_t *rxGetChannels(void)
{
    return &s_rx;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    if (channel >= s_rx.count) {
        return 0;
    }
    return s_rx.channel[channel].data;
}

static void setPlatform(uint8_t platform)
{
    mixerProfiles[systemConfig.current_mixer_profile_index]
        .mixer_config.platformType = platform;
}

static void clearAllConditions(void)
{
    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        modeActivationCondition_t condition = {BOXID_NONE, 0, {0, 0}};

        TEST_ASSERT_TRUE(rcModesSetCondition(i, &condition));
    }
}

static void setCondition(uint8_t index, boxId_e box, uint8_t aux,
                         uint8_t start, uint8_t end)
{
    modeActivationCondition_t condition = {box, aux, {start, end}};

    TEST_ASSERT_TRUE(rcModesSetCondition(index, &condition));
}

/* Step range 24..48 spans 1500..2100 us on auxiliary channel `aux`. */
static void driveAux(uint8_t aux, uint16_t us)
{
    s_rx.channel[NON_AUX_CHANNEL_COUNT + aux].data = us;
    rcModesUpdateActivated(&s_rx);
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    memset(&s_rx, 0, sizeof(s_rx));
    s_rx.count = RC_CHANNEL_COUNT;
    s_rx.valid = true;
    TEST_ASSERT_TRUE(rcModesInit());
    clearAllConditions();
}

void tearDown(void)
{
}

static void test_airplane_platform_sets_both_states(void)
{
    setPlatform(PLATFORM_AIRPLANE);
    mixerUpdateStateFlags();

    TEST_ASSERT_TRUE(STATE(AIRPLANE));
    TEST_ASSERT_TRUE(STATE(FIXED_WING_LEGACY));
    TEST_ASSERT_FALSE(STATE(MULTIROTOR));
}

static void test_multicopter_platform_clears_both_states(void)
{
    setPlatform(PLATFORM_AIRPLANE);
    mixerUpdateStateFlags();
    setPlatform(PLATFORM_MULTIROTOR);
    mixerUpdateStateFlags();

    TEST_ASSERT_FALSE(STATE(AIRPLANE));
    TEST_ASSERT_FALSE(STATE(FIXED_WING_LEGACY));
    TEST_ASSERT_TRUE(STATE(MULTIROTOR));
}

static void test_other_platform_clears_multirotor(void)
{
    setPlatform(PLATFORM_MULTIROTOR);
    mixerUpdateStateFlags();
    TEST_ASSERT_TRUE(STATE(MULTIROTOR));

    setPlatform(PLATFORM_HELICOPTER);
    mixerUpdateStateFlags();
    TEST_ASSERT_FALSE(STATE(MULTIROTOR));
    TEST_ASSERT_FALSE(STATE(AIRPLANE));
}

static void test_platform_switch_back_sets_states_again(void)
{
    setPlatform(PLATFORM_MULTIROTOR);
    mixerUpdateStateFlags();
    TEST_ASSERT_FALSE(STATE(AIRPLANE));

    setPlatform(PLATFORM_AIRPLANE);
    mixerUpdateStateFlags();

    TEST_ASSERT_TRUE(STATE(AIRPLANE));
    TEST_ASSERT_TRUE(STATE(FIXED_WING_LEGACY));
    TEST_ASSERT_FALSE(STATE(MULTIROTOR));
}

static void test_autotune_wins_over_both_trims(void)
{
    setCondition(0, BOXAUTOTUNE, 0, 24, 48);
    setCondition(1, BOXSERVOAUTOTRIM, 0, 24, 48);
    setCondition(2, BOXAUTOLEVELTRIM, 0, 24, 48);
    driveAux(0, 2000);

    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXAUTOTUNE));
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXSERVOAUTOTRIM));
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXAUTOLEVELTRIM));

    TEST_ASSERT_TRUE(isFwAutoModeActive(BOXAUTOTUNE));
    TEST_ASSERT_FALSE(isFwAutoModeActive(BOXSERVOAUTOTRIM));
    TEST_ASSERT_FALSE(isFwAutoModeActive(BOXAUTOLEVELTRIM));
}

static void test_servo_autotrim_wins_over_level_trim(void)
{
    setCondition(0, BOXSERVOAUTOTRIM, 0, 24, 48);
    setCondition(1, BOXAUTOLEVELTRIM, 0, 24, 48);
    driveAux(0, 2000);

    TEST_ASSERT_TRUE(isFwAutoModeActive(BOXSERVOAUTOTRIM));
    TEST_ASSERT_FALSE(isFwAutoModeActive(BOXAUTOLEVELTRIM));
    TEST_ASSERT_FALSE(isFwAutoModeActive(BOXAUTOTUNE));
}

static void test_level_trim_alone_and_unrelated_box(void)
{
    setCondition(0, BOXAUTOLEVELTRIM, 0, 24, 48);
    setCondition(1, BOXARM, 0, 24, 48);
    driveAux(0, 2000);

    TEST_ASSERT_TRUE(isFwAutoModeActive(BOXAUTOLEVELTRIM));
    TEST_ASSERT_FALSE(isFwAutoModeActive(BOXARM));
}

static void test_flight_mode_and_state_bits_match_inav(void)
{
    flightModeFlags = 0;
    ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
    TEST_ASSERT_EQUAL_UINT32(1u << 9, FLIGHT_MODE(FAILSAFE_MODE));
    TEST_ASSERT_EQUAL_UINT32(0, FLIGHT_MODE(AUTO_TUNE));
    DISABLE_FLIGHT_MODE(FAILSAFE_MODE);
    TEST_ASSERT_EQUAL_UINT32(0, FLIGHT_MODE(FAILSAFE_MODE));

    ENABLE_FLIGHT_MODE(AUTO_TUNE);
    TEST_ASSERT_EQUAL_UINT32(1u << 10, flightModeFlags);
    TEST_ASSERT_EQUAL_UINT32(0, stateFlags & (1u << 10));
    DISABLE_FLIGHT_MODE(AUTO_TUNE);

    ENABLE_STATE(GPS_ESTIMATED_FIX);
    TEST_ASSERT_EQUAL_UINT32(1u << 10, STATE(GPS_ESTIMATED_FIX));
    TEST_ASSERT_EQUAL_UINT32(0, FLIGHT_MODE(AUTO_TUNE));
    DISABLE_STATE(GPS_ESTIMATED_FIX);

    TEST_ASSERT_EQUAL_UINT32(1u << 0, GPS_FIX_HOME);
    TEST_ASSERT_EQUAL_UINT32(1u << 1, GPS_FIX);
    TEST_ASSERT_EQUAL_UINT32(1u << 26, LANDING_DETECTED);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_airplane_platform_sets_both_states);
    RUN_TEST(test_multicopter_platform_clears_both_states);
    RUN_TEST(test_other_platform_clears_multirotor);
    RUN_TEST(test_platform_switch_back_sets_states_again);
    RUN_TEST(test_autotune_wins_over_both_trims);
    RUN_TEST(test_servo_autotrim_wins_over_level_trim);
    RUN_TEST(test_level_trim_alone_and_unrelated_box);
    RUN_TEST(test_flight_mode_and_state_bits_match_inav);
    return UNITY_END();
}
