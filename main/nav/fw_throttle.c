#include "nav/fw_throttle.h"

#include <stddef.h>

#include "config/param.h"
#include "math/fixed.h"
#include "nav/position.h"
#include "rx/rx.h"

extern const rcChannels_t *rxGetChannels(void) __attribute__((weak));

#define FW_THROTTLE_MAX_UPDATE_US 200000L
#define FW_THROTTLE_SPEED_DEADBAND_CMS 50
#define FW_THROTTLE_SPEED_BOOST_Q16 ((q16_t)(3 * Q16_ONE / 2)) /* 1.5 */
#define FW_THROTTLE_ADJUST_MAX_US 500

static q16_t s_speedAdjustQ16;
static uint32_t s_prevPositionUs;
static uint32_t s_prevPitchUs;
static q16_t s_pitchFilter;
static bool s_havePitch;
static uint16_t s_throttleUs = 1000;

static int32_t paramOr(const char *name, int32_t fallback)
{
    int32_t value;

    if (!paramGet(name, &value)) {
        return fallback;
    }
    return value;
}

static q16_t pt1Alpha(int32_t milliHz, uint32_t dtUs)
{
    int64_t dtQ16 = ((int64_t)dtUs * Q16_ONE) / 1000000;
    int64_t rcQ16;

    if (milliHz <= 0) {
        return (q16_t)Q16_ONE;
    }
    rcQ16 = ((int64_t)1000 * Q16_ONE * Q16_ONE) /
            ((int64_t)RAD_2PI * milliHz);
    if (rcQ16 + dtQ16 <= 0) {
        return 0;
    }
    return (q16_t)((dtQ16 * Q16_ONE) / (rcQ16 + dtQ16));
}

static q16_t pt1Apply(q16_t state, q16_t input, q16_t alpha)
{
    return (q16_t)((int64_t)state + q16Mul(alpha, input - state));
}

static int32_t absI32(int32_t value)
{
    return value < 0 ? -value : value;
}

static int32_t clampI32(int32_t value, int32_t low, int32_t high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static int32_t pitchToThrottleCorrection(int16_t pitchDdeg,
                                         int32_t pitchToThrottleModPct,
                                         uint32_t nowUs)
{
    int32_t smoothness = clampI32(
        paramOr("nav_fw_pitch2thr_smoothing", 6), 0, 9);
    int32_t offset = 10 - smoothness;
    int32_t cube = offset * offset * offset;
    int32_t milliHz = 2 * cube + 10;
    q16_t filteredQ16;
    int32_t filtered;
    int32_t chosen;
    int32_t threshold = paramOr("nav_fw_pitch2thr_threshold", 50);
    int32_t pitchToThrottle = paramOr("nav_fw_pitch2thr", 10);

    /* navigation_fixedwing.c:596-601: FINAL_APPROACH dive modifier. */
    pitchToThrottle = pitchToThrottle * pitchToThrottleModPct / 100;

    /*
     * iNav's static filter has no first-call special case: its first delta is
     * the process uptime, so the PT1 passes the first sample almost
     * unchanged.  Seeding the state with the sample is the same limit.
     */
    if (!s_havePitch) {
        s_pitchFilter = (q16_t)((int32_t)pitchDdeg * Q16_ONE);
    } else {
        uint32_t dtUs = nowUs - s_prevPitchUs;

        s_pitchFilter = pt1Apply(s_pitchFilter,
                                 (q16_t)((int32_t)pitchDdeg * Q16_ONE),
                                 pt1Alpha(milliHz, dtUs));
    }
    filteredQ16 = s_pitchFilter;
    filtered = filteredQ16 / Q16_ONE;
    if (absI32((int32_t)pitchDdeg - filtered) > threshold) {
        chosen = pitchDdeg;
    } else {
        chosen = filtered;
    }
    s_prevPitchUs = nowUs;
    s_havePitch = true;
    return chosen * pitchToThrottle / 10;
}

static int32_t minSpeedAdjustment(uint32_t nowUs)
{
    const position_t *pos = positionGet();
    uint32_t dtUs;
    int32_t minCms = paramOr("nav_min_ground_speed", 7) * 100;
    int32_t velXY;
    int64_t boost;

    if (pos == NULL || !pos->valid) {
        s_speedAdjustQ16 = 0;
        return 0;
    }
    if (s_prevPositionUs == 0U ||
        (nowUs - s_prevPositionUs) > (uint32_t)FW_THROTTLE_MAX_UPDATE_US) {
        s_speedAdjustQ16 = 0;
        s_prevPositionUs = nowUs;
        return 0;
    }
    dtUs = nowUs - s_prevPositionUs;
    s_prevPositionUs = nowUs;
    velXY = pos->groundSpeedCms;

    if (absI32(velXY - minCms) > FW_THROTTLE_SPEED_DEADBAND_CMS) {
        boost = (int64_t)(minCms - velXY) * FW_THROTTLE_SPEED_BOOST_Q16 *
                (int64_t)dtUs / 1000000;
        s_speedAdjustQ16 = (q16_t)((int64_t)s_speedAdjustQ16 + boost);
        if (s_speedAdjustQ16 < 0) {
            s_speedAdjustQ16 = 0;
        } else if (s_speedAdjustQ16 >
                   (q16_t)(FW_THROTTLE_ADJUST_MAX_US * Q16_ONE)) {
            s_speedAdjustQ16 = (q16_t)(FW_THROTTLE_ADJUST_MAX_US * Q16_ONE);
        }
    }
    return s_speedAdjustQ16 / Q16_ONE;
}

void fwThrottleReset(void)
{
    s_speedAdjustQ16 = 0;
    s_prevPositionUs = 0;
    s_prevPitchUs = 0;
    s_pitchFilter = 0;
    s_havePitch = false;
    s_throttleUs = 1000;
}

void fwThrottleForceIdle(void)
{
    s_throttleUs = 1000;
}

void fwApplyThrottle(int16_t pitchCorrectionDdeg, uint16_t navFlags,
                     fwAutolandState_t autolandState, uint32_t nowUs)
{
    int32_t cruise = paramOr("nav_fw_cruise_thr", 1400);
    int32_t minThrottle = paramOr("nav_fw_min_thr", 1200);
    int32_t maxThrottle = paramOr("nav_fw_max_thr", 1700);
    int32_t minCorrection = minThrottle - cruise;
    int32_t maxCorrection = maxThrottle - cruise;
    int32_t pitchToThrottleMod = 100;
    int32_t correction;
    int32_t corrected;

    /*
     * navigation_fixedwing.c:663-669: GLIDE/FLARE have no NAV_CTL_ALT and
     * force NAV_MOTOR_STOP_OR_IDLE, so the composition is skipped.
     */
    if (autolandState == FW_AUTOLAND_STATE_GLIDE ||
        autolandState == FW_AUTOLAND_STATE_FLARE) {
        fwThrottleForceIdle();
        return;
    }
    if (autolandState == FW_AUTOLAND_STATE_FINAL_APPROACH &&
        pitchCorrectionDdeg < 0) {
        pitchToThrottleMod = paramOr(
            "nav_fw_land_final_approach_pitch2throttle_mod", 100);
    }
    correction = pitchToThrottleCorrection(pitchCorrectionDdeg,
                                           pitchToThrottleMod, nowUs);

    if ((navFlags & FW_NAV_CTL_LAND) != 0U) {
        correction = clampI32(correction, minCorrection, 0);
    } else {
        correction = clampI32(correction, minCorrection, maxCorrection);
    }

    if ((navFlags & FW_NAV_CTL_POS) != 0U &&
        (navFlags & FW_NAV_CTL_LAND) == 0U) {
        correction += minSpeedAdjustment(nowUs);
        correction = clampI32(correction, minCorrection, maxCorrection);
    }

    corrected = clampI32(cruise + correction, minThrottle, maxThrottle);

    if (paramOr("nav_fw_allow_manual_thr_increase", 0) != 0) {
        const rcChannels_t *rc = rxGetChannels != NULL ? rxGetChannels() : NULL;

        if (rc != NULL && rc->count > RC_CHANNEL_THROTTLE) {
            int32_t manual = rc->channel[RC_CHANNEL_THROTTLE].data;

            if (manual < 1950) {
                if (manual > cruise) {
                    corrected += manual - cruise;
                }
            } else {
                corrected = paramOr("max_throttle", 1850);
            }
        }
    }

    s_throttleUs = (uint16_t)clampI32(corrected, 1000, 2000);
}

uint16_t fwThrottleUs(void)
{
    return s_throttleUs;
}
