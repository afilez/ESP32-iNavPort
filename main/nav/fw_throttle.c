#include "nav/fw_throttle.h"

#include "platform.h"

#include <stddef.h>

#include "config/param.h"
#include "math/div64.h"
#include "math/fixed.h"
#include "nav/position.h"
#include "rx/rx.h"

extern const rcChannels_t *rxGetChannels(void) __attribute__((weak));
extern uint16_t legacyMaxThrottleUs(void) __attribute__((weak));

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

typedef struct {
    uint8_t pitch2ThrSmoothing;
    uint16_t pitch2ThrThreshold;
    uint8_t pitch2Thr;
    uint8_t minGroundSpeed;
    uint16_t cruiseThr;
    uint16_t minThr;
    uint16_t maxThr;
    uint16_t finalApproachPitch2ThrMod;
    uint8_t allowManualThrIncrease;
    uint16_t maxThrottle;
} fwThrottleCfg_t;

static fwThrottleCfg_t s_fwThrottleCfg = {
    .pitch2ThrSmoothing = 6,
    .pitch2ThrThreshold = 50,
    .pitch2Thr = 10,
    .minGroundSpeed = 7,
    .cruiseThr = 1400,
    .minThr = 1200,
    .maxThr = 1700,
    .finalApproachPitch2ThrMod = 100,
    .allowManualThrIncrease = 0,
    .maxThrottle = 1850,
};

static uint32_t s_bindGeneration;
static bool s_bound;

static void fwThrottleBindCfg(void)
{
    uint32_t generation = paramTableGeneration();

    if (s_bound && generation == s_bindGeneration) {
        return;
    }
    s_bindGeneration = generation;
    s_bound = true;
    (void)paramBind("nav_fw_pitch2thr_smoothing",
                    &s_fwThrottleCfg.pitch2ThrSmoothing);
    (void)paramBind("nav_fw_pitch2thr_threshold",
                    &s_fwThrottleCfg.pitch2ThrThreshold);
    (void)paramBind("nav_fw_pitch2thr", &s_fwThrottleCfg.pitch2Thr);
    (void)paramBind("nav_min_ground_speed", &s_fwThrottleCfg.minGroundSpeed);
    (void)paramBind("nav_fw_cruise_thr", &s_fwThrottleCfg.cruiseThr);
    (void)paramBind("nav_fw_min_thr", &s_fwThrottleCfg.minThr);
    (void)paramBind("nav_fw_max_thr", &s_fwThrottleCfg.maxThr);
    (void)paramBind("nav_fw_land_final_approach_pitch2throttle_mod",
                    &s_fwThrottleCfg.finalApproachPitch2ThrMod);
    (void)paramBind("nav_fw_allow_manual_thr_increase",
                    &s_fwThrottleCfg.allowManualThrIncrease);
    if (legacyMaxThrottleUs != NULL) {
        s_fwThrottleCfg.maxThrottle = legacyMaxThrottleUs();
    } else {
        (void)paramBind("max_throttle", &s_fwThrottleCfg.maxThrottle);
    }
}

static q16_t pt1Alpha(int32_t milliHz, uint32_t dtUs)
{
    /* 65536/1e6 = 1024/15625; dtUs <= 200000 keeps dtUs*1024 in int32. */
    int32_t dtQ16 = ((int32_t)dtUs * 1024) / 15625;
    int64_t rcQ16;

    if (milliHz <= 0) {
        return (q16_t)Q16_ONE;
    }
    /* RAD_2PI * milliHz < 2^32 and rcQ16 <= ~8.7e5 here. */
    rcQ16 = fcDivS64U32((int64_t)1000 * Q16_ONE * Q16_ONE,
                        (uint32_t)((int64_t)RAD_2PI * milliHz));
    if (rcQ16 + dtQ16 <= 0) {
        return 0;
    }
    return (q16_t)((int32_t)(dtQ16 * Q16_ONE) /
                   (int32_t)(rcQ16 + dtQ16));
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
    int32_t smoothness =
        clampI32(s_fwThrottleCfg.pitch2ThrSmoothing, 0, 9);
    int32_t offset = 10 - smoothness;
    int32_t cube = offset * offset * offset;
    int32_t milliHz = 2 * cube + 10;
    q16_t filteredQ16;
    int32_t filtered;
    int32_t chosen;
    int32_t threshold = s_fwThrottleCfg.pitch2ThrThreshold;
    int32_t pitchToThrottle = s_fwThrottleCfg.pitch2Thr;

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
    filtered = fcQ16ToInt(filteredQ16);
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
    int32_t minCms = s_fwThrottleCfg.minGroundSpeed * 100;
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
        boost = fcDivS64U32(
            (int64_t)(minCms - velXY) * FW_THROTTLE_SPEED_BOOST_Q16 *
                (int64_t)dtUs,
            1000000);
        s_speedAdjustQ16 = (q16_t)((int64_t)s_speedAdjustQ16 + boost);
        if (s_speedAdjustQ16 < 0) {
            s_speedAdjustQ16 = 0;
        } else if (s_speedAdjustQ16 >
                   (q16_t)(FW_THROTTLE_ADJUST_MAX_US * Q16_ONE)) {
            s_speedAdjustQ16 = (q16_t)(FW_THROTTLE_ADJUST_MAX_US * Q16_ONE);
        }
    }
    return fcQ16ToInt(s_speedAdjustQ16);
}

void fwThrottleReset(void)
{
    fwThrottleBindCfg();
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

FC_HOT_CODE void fwApplyThrottle(int16_t pitchCorrectionDdeg, uint16_t navFlags,
                     fwAutolandState_t autolandState, uint32_t nowUs)
{
    int32_t cruise;

    fwThrottleBindCfg();
    cruise = s_fwThrottleCfg.cruiseThr;
    int32_t minThrottle = s_fwThrottleCfg.minThr;
    int32_t maxThrottle = s_fwThrottleCfg.maxThr;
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
        pitchToThrottleMod =
            s_fwThrottleCfg.finalApproachPitch2ThrMod;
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

    if (s_fwThrottleCfg.allowManualThrIncrease != 0) {
        const rcChannels_t *rc = rxGetChannels != NULL ? rxGetChannels() : NULL;

        if (rc != NULL && rc->count > RC_CHANNEL_THROTTLE) {
            int32_t manual = rc->channel[RC_CHANNEL_THROTTLE].data;

            if (manual < 1950) {
                if (manual > cruise) {
                    corrected += manual - cruise;
                }
            } else {
                corrected = legacyMaxThrottleUs != NULL
                                ? (int32_t)legacyMaxThrottleUs()
                                : (int32_t)s_fwThrottleCfg.maxThrottle;
            }
        }
    }

    s_throttleUs = (uint16_t)clampI32(corrected, 1000, 2000);
}

uint16_t fwThrottleUs(void)
{
    return s_throttleUs;
}

uint16_t fwThrottleCruiseThrUs(void)
{
    fwThrottleBindCfg();
    return s_fwThrottleCfg.cruiseThr;
}

uint16_t fwThrottleFinalApproachPitch2ThrottleMod(void)
{
    fwThrottleBindCfg();
    return s_fwThrottleCfg.finalApproachPitch2ThrMod;
}
