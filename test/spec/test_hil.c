#include "unity.h"

#include <string.h>

#include "fc/hil.h"
#include "fake_clock.h"

static int s_hookCalls;
static bool s_hookLastActive;
static int s_gnssResetCalls;

/* Strong definition overrides the weak O3 hook in hil.c so the test observes
 * whether a transition drives the disarm/rearm latch. */
void rcOutputHilSetActive(bool active)
{
    s_hookCalls++;
    s_hookLastActive = active;
}

/* Strong definition overrides the weak GNSS session hook in hil.c. */
void gnssSolutionHilReset(void)
{
    s_gnssResetCalls++;
}

void setUp(void)
{
    fakeClockReset(1000);
    hilInit();
    s_hookCalls = 0;
    s_hookLastActive = false;
    s_gnssResetCalls = 0;
}

void tearDown(void)
{
}

void testHilStartsInactive(void)
{
    imuSample_t imu = { 0 };

    TEST_ASSERT_FALSE(hilIsActive());
    TEST_ASSERT_FALSE(hilGetImu(&imu));
}

void testImuRoundTripWhileActive(void)
{
    imuSample_t in = { 100, -200, 16384, 65, -66, 7, 2500, 0 };
    imuSample_t out = { 0 };

    TEST_ASSERT_TRUE(hilSetActive(true));
    hilInjectImu(&in);
    TEST_ASSERT_TRUE(hilGetImu(&out));
    TEST_ASSERT_EQUAL_INT16(in.ax, out.ax);
    TEST_ASSERT_EQUAL_INT16(in.ay, out.ay);
    TEST_ASSERT_EQUAL_INT16(in.az, out.az);
    TEST_ASSERT_EQUAL_INT16(in.gx, out.gx);
    TEST_ASSERT_EQUAL_INT16(in.gy, out.gy);
    TEST_ASSERT_EQUAL_INT16(in.gz, out.gz);
    TEST_ASSERT_EQUAL_UINT32(1000, out.timestampMs);
}

void testImuRejectedWhenInactive(void)
{
    imuSample_t in = { 1, 2, 3, 4, 5, 6, 2500, 0 };
    imuSample_t out = { 0 };

    hilInjectImu(&in);
    TEST_ASSERT_FALSE(hilGetImu(&out));
}

void testImuExpiresAfterTimeout(void)
{
    imuSample_t in = { 1, 2, 3, 4, 5, 6, 2500, 0 };
    imuSample_t out = { 0 };

    hilSetActive(true);
    hilInjectImu(&in);
    fakeClockAdvanceMs(HIL_SAMPLE_TIMEOUT_MS);
    TEST_ASSERT_TRUE(hilGetImu(&out));
    fakeClockAdvanceMs(1);
    TEST_ASSERT_FALSE(hilGetImu(&out));
}

void testImuFreshUsesHilMaxAge(void)
{
    imuSample_t in = { 1, 2, 3, 4, 5, 6, 2500, 0 };

    hilSetActive(true);
    hilInjectImu(&in);
    TEST_ASSERT_TRUE(hilImuFresh());
    fakeClockAdvanceMs(HIL_MAX_SAMPLE_AGE_MS);
    TEST_ASSERT_TRUE(hilImuFresh());
    fakeClockAdvanceMs(1);
    TEST_ASSERT_FALSE(hilImuFresh());
}

void testTruthRoundTripWhileActive(void)
{
    hilAttitudeTruth_t truth = { 0 };

    TEST_ASSERT_TRUE(hilSetActive(true));
    hilInjectAttitudeTruth(1000, -2000, 36000);
    TEST_ASSERT_TRUE(hilGetAttitudeTruth(&truth));
    TEST_ASSERT_EQUAL_INT32(1000, truth.rollCentideg);
    TEST_ASSERT_EQUAL_INT32(-2000, truth.pitchCentideg);
    TEST_ASSERT_EQUAL_INT32(0, truth.yawCentideg);
    TEST_ASSERT_EQUAL_UINT32(1000, truth.timestampMs);
}

void testTruthRejectedWhenInactive(void)
{
    hilAttitudeTruth_t truth = { 0 };

    hilInjectAttitudeTruth(1000, 2000, 3000);
    TEST_ASSERT_FALSE(hilGetAttitudeTruth(&truth));
}

void testTruthExpiresAtHilMaxAge(void)
{
    hilAttitudeTruth_t truth = { 0 };

    hilSetActive(true);
    hilInjectAttitudeTruth(1000, 2000, 3000);
    fakeClockAdvanceMs(HIL_MAX_SAMPLE_AGE_MS);
    TEST_ASSERT_TRUE(hilGetAttitudeTruth(&truth));
    fakeClockAdvanceMs(1);
    TEST_ASSERT_FALSE(hilGetAttitudeTruth(&truth));
}

void testLeavingHilClearsSamples(void)
{
    imuSample_t in = { 1, 2, 3, 4, 5, 6, 2500, 0 };
    imuSample_t out = { 0 };

    hilSetActive(true);
    hilInjectImu(&in);
    TEST_ASSERT_FALSE(hilSetActive(false));
    TEST_ASSERT_TRUE(hilSetActive(true));
    TEST_ASSERT_FALSE(hilGetImu(&out));
}

void testHasBaroReflectsInjection(void)
{
    baroSample_t baroIn = { 101325, 2500, 0 };

    TEST_ASSERT_FALSE(hilHasBaro());

    hilSetActive(true);
    hilInjectBaro(&baroIn);
    TEST_ASSERT_TRUE(hilHasBaro());

    hilSetActive(false);
    TEST_ASSERT_FALSE(hilHasBaro());
}

void testBaroAndMagRoundTrip(void)
{
    baroSample_t baroIn = { 101325, 2500, 0 };
    baroSample_t baroOut = { 0 };
    magNormalizedSample_t magIn = { 100, -200, 300, 0 };
    magNormalizedSample_t magOut = { 0 };

    hilSetActive(true);
    hilInjectBaro(&baroIn);
    hilInjectMag(&magIn);
    TEST_ASSERT_TRUE(hilGetBaro(&baroOut));
    TEST_ASSERT_TRUE(hilGetMag(&magOut));
    TEST_ASSERT_EQUAL_INT32(101325, baroOut.pressurePa);
    TEST_ASSERT_EQUAL_INT32(100, magOut.x);
    TEST_ASSERT_EQUAL_INT32(-200, magOut.y);
    TEST_ASSERT_EQUAL_INT32(300, magOut.z);
}

void testRcRoundTrip(void)
{
    uint16_t in[HIL_RC_CHANNELS] = { 1500, 1600, 1400, 1500, 1000, 2000, 0 };
    uint16_t out[HIL_RC_CHANNELS] = { 0 };
    uint8_t count = 0;

    hilSetActive(true);
    hilInjectRc(in, 6, fakeClockNowMs());
    TEST_ASSERT_TRUE(hilGetRc(out, &count));
    TEST_ASSERT_EQUAL_UINT8(6, count);
    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[5]);
}

void testSessionSurvivesUntilHilTimeout(void)
{
    hilSetActive(true);
    fakeClockAdvanceMs(HIL_TIMEOUT_MS - 1U);
    hilTick(fakeClockNowMs());
    TEST_ASSERT_TRUE(hilIsActive());
    TEST_ASSERT_EQUAL_UINT32(0, hilTimeoutCount());
}

void testSessionExitsAtHilTimeout(void)
{
    imuSample_t out = { 0 };
    imuSample_t in = { 1, 2, 3, 4, 5, 6, 2500, 0 };

    hilSetActive(true);
    hilInjectImu(&in);
    fakeClockAdvanceMs(HIL_TIMEOUT_MS);
    hilTick(fakeClockNowMs());
    TEST_ASSERT_FALSE(hilIsActive());
    TEST_ASSERT_EQUAL_UINT32(1, hilTimeoutCount());
    TEST_ASSERT_FALSE(hilGetImu(&out));
}

void testLiveFrameRefreshesTimeout(void)
{
    hilSetActive(true);
    fakeClockAdvanceMs(HIL_TIMEOUT_MS - 10U);
    hilTick(fakeClockNowMs());
    TEST_ASSERT_TRUE(hilIsActive());

    hilSetActive(true);
    fakeClockAdvanceMs(HIL_TIMEOUT_MS - 1U);
    hilTick(fakeClockNowMs());
    TEST_ASSERT_TRUE(hilIsActive());
    TEST_ASSERT_EQUAL_UINT32(0, hilTimeoutCount());
}

void testTimeoutExitSkipsDisarmHookAndResumeDoesNotRepeatIt(void)
{
    hilSetActive(true);
    TEST_ASSERT_EQUAL_INT(1, s_hookCalls);
    TEST_ASSERT_TRUE(s_hookLastActive);

    fakeClockAdvanceMs(HIL_TIMEOUT_MS);
    hilTick(fakeClockNowMs());
    TEST_ASSERT_FALSE(hilIsActive());
    TEST_ASSERT_EQUAL_UINT32(1, hilTimeoutCount());
    TEST_ASSERT_EQUAL_INT(1, s_hookCalls);

    hilSetActive(true);
    TEST_ASSERT_TRUE(hilIsActive());
    TEST_ASSERT_EQUAL_INT(1, s_hookCalls);

    hilSetActive(false);
    TEST_ASSERT_EQUAL_INT(2, s_hookCalls);
    TEST_ASSERT_FALSE(s_hookLastActive);

    hilSetActive(true);
    TEST_ASSERT_EQUAL_INT(3, s_hookCalls);
    TEST_ASSERT_TRUE(s_hookLastActive);
}

void testRcExpiresAfterTimeout(void)
{
    uint16_t in[HIL_RC_CHANNELS] = { 1500 };
    uint16_t out[HIL_RC_CHANNELS] = { 0 };
    uint8_t count = 0;

    hilSetActive(true);
    hilInjectRc(in, 1, fakeClockNowMs());
    fakeClockAdvanceMs(HIL_SAMPLE_TIMEOUT_MS + 1);
    TEST_ASSERT_FALSE(hilGetRc(out, &count));
}

void testT10NormalizedMagRoundTripAndStale(void)
{
    magNormalizedSample_t in = { 0, 100, 0, 0 };
    magNormalizedSample_t out = { 0 };

    TEST_ASSERT_FALSE(hilGetMag(&out));
    TEST_ASSERT_TRUE(hilSetActive(true));
    hilInjectMag(&in);
    TEST_ASSERT_TRUE(hilGetMag(&out));
    TEST_ASSERT_EQUAL_INT32(0, out.x);
    TEST_ASSERT_EQUAL_INT32(100, out.y);
    TEST_ASSERT_EQUAL_INT32(0, out.z);

    fakeClockAdvanceMs(HIL_SAMPLE_TIMEOUT_MS + 1U);
    TEST_ASSERT_FALSE(hilGetMag(&out));
    hilSetActive(false);
}

void testHilEntryCallsGnssResetOnce(void)
{
    TEST_ASSERT_TRUE(hilSetActive(true));
    TEST_ASSERT_EQUAL_INT(1, s_gnssResetCalls);
}

void testHilExplicitExitCallsGnssReset(void)
{
    hilSetActive(true);
    TEST_ASSERT_EQUAL_INT(1, s_gnssResetCalls);
    TEST_ASSERT_FALSE(hilSetActive(false));
    TEST_ASSERT_EQUAL_INT(2, s_gnssResetCalls);
}

void testHilTimeoutCallsGnssReset(void)
{
    hilSetActive(true);
    fakeClockAdvanceMs(HIL_TIMEOUT_MS);
    hilTick(fakeClockNowMs());
    TEST_ASSERT_FALSE(hilIsActive());
    TEST_ASSERT_EQUAL_INT(2, s_gnssResetCalls);
}

void testActiveFrameDoesNotCallGnssResetAgain(void)
{
    hilSetActive(true);
    TEST_ASSERT_EQUAL_INT(1, s_gnssResetCalls);
    hilSetActive(true);
    hilSetActive(true);
    TEST_ASSERT_TRUE(hilIsActive());
    TEST_ASSERT_EQUAL_INT(1, s_gnssResetCalls);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(testHilStartsInactive);
    RUN_TEST(testImuRoundTripWhileActive);
    RUN_TEST(testImuRejectedWhenInactive);
    RUN_TEST(testImuExpiresAfterTimeout);
    RUN_TEST(testImuFreshUsesHilMaxAge);
    RUN_TEST(testTruthRoundTripWhileActive);
    RUN_TEST(testTruthRejectedWhenInactive);
    RUN_TEST(testTruthExpiresAtHilMaxAge);
    RUN_TEST(testLeavingHilClearsSamples);
    RUN_TEST(testHasBaroReflectsInjection);
    RUN_TEST(testBaroAndMagRoundTrip);
    RUN_TEST(testT10NormalizedMagRoundTripAndStale);
    RUN_TEST(testRcRoundTrip);
    RUN_TEST(testRcExpiresAfterTimeout);
    RUN_TEST(testSessionSurvivesUntilHilTimeout);
    RUN_TEST(testSessionExitsAtHilTimeout);
    RUN_TEST(testLiveFrameRefreshesTimeout);
    RUN_TEST(testTimeoutExitSkipsDisarmHookAndResumeDoesNotRepeatIt);
    RUN_TEST(testHilEntryCallsGnssResetOnce);
    RUN_TEST(testHilExplicitExitCallsGnssReset);
    RUN_TEST(testHilTimeoutCallsGnssReset);
    RUN_TEST(testActiveFrameDoesNotCallGnssResetAgain);
    return UNITY_END();
}
