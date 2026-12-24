#include "nav/fw_altitude.h"

#include "platform.h"

#include <stddef.h>

#include "config/param.h"
#include "config/pg.h"
#include "control/pid.h"
#include "math/div64.h"
#include "math/fixed.h"

#define FW_ALT_MAX_UPDATE_US      200000L
#define FW_ALT_DTERM_MILLIHZ      10000L  /* NAV_DTERM_CUT_HZ 10 */
#define FW_ALT_INCLINATION_DEG    10

static fwAltMode_e s_mode;
static int32_t s_targetAltCm;
static int32_t s_demandCms;
static q16_t s_desiredClimbCms;
static q16_t s_integ;
static q16_t s_lastError;
static q16_t s_dFilter;
static q16_t s_pitchFilter;
static bool s_haveLast;
static bool s_emergencyActive;

typedef struct {
    uint16_t autoClimbRate;
    uint16_t emergencyLandingSpeed;
    uint8_t altControlResponse;
    uint8_t climbAngle;
    uint8_t diveAngle;
    uint8_t controlSmoothness;
} fwAltCfg_t;

static fwAltCfg_t s_fwAltCfg = {500, 500, 20, 20, 15, 0};

static uint32_t s_bindGeneration;
static bool s_bound;

static void fwAltBindCfg(void)
{
    uint32_t generation = paramTableGeneration();

    if (s_bound && generation == s_bindGeneration) {
        return;
    }
    s_bindGeneration = generation;
    s_bound = true;
    (void)paramBind("nav_fw_auto_climb_rate", &s_fwAltCfg.autoClimbRate);
    (void)paramBind("nav_emerg_landing_speed", &s_fwAltCfg.emergencyLandingSpeed);
    (void)paramBind("nav_fw_alt_control_response",
                    &s_fwAltCfg.altControlResponse);
    (void)paramBind("nav_fw_climb_angle", &s_fwAltCfg.climbAngle);
    (void)paramBind("nav_fw_dive_angle", &s_fwAltCfg.diveAngle);
    (void)paramBind("nav_fw_control_smoothness",
                    &s_fwAltCfg.controlSmoothness);
}

uint16_t fwAltitudeEmergencyLandingSpeedCms(void)
{
    fwAltBindCfg();
    return s_fwAltCfg.emergencyLandingSpeed;
}

uint8_t fwAltitudeControlSmoothness(void)
{
    fwAltBindCfg();
    return s_fwAltCfg.controlSmoothness;
}

static q16_t satQ16(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (q16_t)value;
}

static q16_t clampQ16(q16_t value, q16_t low, q16_t high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static pidProfile_t *altitudeProfile(void)
{
    uint8_t index = systemConfig.current_profile_index;

    if (index >= MAX_PID_PROFILE_COUNT) {
        index = 0;
    }
    return &pidProfiles[index];
}

/* alpha = dt / (RC + dt), RC = 1 / (2*pi*f) in Q16 seconds. */
static q16_t pt1Alpha(int32_t milliHz, uint32_t dtUs)
{
    /* 65536/1e6 = 1024/15625; dtUs <= 200000 keeps dtUs*1024 in int32. */
    int32_t dtQ16 = ((int32_t)dtUs * 1024) / 15625;
    int64_t rcQ16;

    if (milliHz <= 0) {
        return (q16_t)Q16_ONE;
    }
    /* RAD_2PI * milliHz < 2^32 and rcQ16 <= ~1.02e8 for this module. */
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

void fwAltitudeReset(void)
{
    fwAltBindCfg();
    s_integ = 0;
    s_lastError = 0;
    s_dFilter = 0;
    s_pitchFilter = 0;
    s_desiredClimbCms = 0;
    s_haveLast = false;
}

void fwAltitudeSetEmergencyActive(bool active)
{
    s_emergencyActive = active;
}

void fwAltitudeSetClimbRate(int32_t desiredClimbCms, int32_t targetAltCm,
                            fwAltMode_e mode)
{
    s_mode = mode;
    s_demandCms = desiredClimbCms;
    s_targetAltCm = targetAltCm;
}

q16_t fwAltitudeDesiredClimbCms(void)
{
    return s_desiredClimbCms;
}

FC_HOT_CODE int16_t fwAltitudeUpdate(uint32_t dtUs, int32_t currentAltCm,
                         q16_t currentClimbCms)
{
    pidBank_t *bank = &altitudeProfile()->bank_fw;

    fwAltBindCfg();
    uint8_t pWire = pidGainToWire(bank->pid[PID_POS_Z].P);
    uint8_t iWire = pidGainToWire(bank->pid[PID_POS_Z].I);
    uint8_t dWire = pidGainToWire(bank->pid[PID_POS_Z].D);
    uint8_t ffWire = pidGainToWire(bank->pid[PID_POS_Z].FF);
    /* navigation.c:4961-4966: POS_Z is P/100, I/100, D/300, FF/100. */
    q16_t kP = (q16_t)((int32_t)pWire * Q16_ONE / 100);
    q16_t kI = (q16_t)((int32_t)iWire * Q16_ONE / 100);
    q16_t kD = (q16_t)((int32_t)dWire * Q16_ONE / 300);
    q16_t kFF = (q16_t)((int32_t)ffWire * Q16_ONE / 100);
    q16_t kT = 0;
    q16_t maxAuto;
    q16_t desired;
    q16_t error;
    q16_t pTerm;
    q16_t dTerm = 0;
    q16_t out;
    q16_t clamped;
    q16_t back = 0;
    int64_t dtQ16;
    int32_t maxClimbDdeg;
    int32_t minDiveDdeg;
    q16_t maxClimbQ16;
    q16_t minDiveQ16;
    int32_t smoothness;

    if (dtUs == 0U || dtUs > (uint32_t)FW_ALT_MAX_UPDATE_US) {
        fwAltitudeReset();
        return 0;
    }
    dtQ16 = ((int32_t)dtUs * 1024) / 15625;
    if (dtQ16 <= 0) {
        return 0;
    }

    maxAuto = (q16_t)((int64_t)s_fwAltCfg.autoClimbRate * Q16_ONE);
    if (s_emergencyActive) {
        maxAuto =
            (q16_t)((int64_t)s_fwAltCfg.emergencyLandingSpeed * Q16_ONE);
    }
    if (s_mode == FW_ALT_CONSTANT) {
        desired = satQ16((int64_t)s_demandCms * Q16_ONE);
        desired = clampQ16(desired, (q16_t)-maxAuto, maxAuto);
    } else {
        if (s_demandCms != 0) {
            int64_t absDemand = (int64_t)s_demandCms * Q16_ONE;

            if (absDemand < 0) {
                absDemand = -absDemand;
            }
            if (absDemand < maxAuto) {
                maxAuto = (q16_t)absDemand;
            }
        }
        if (s_mode == FW_ALT_CURRENT) {
            s_targetAltCm = currentAltCm;
        }
        error = satQ16(((int64_t)s_targetAltCm - currentAltCm) * Q16_ONE);
        desired = satQ16(fcDivS64U32(
            (int64_t)s_fwAltCfg.altControlResponse * error, 100));
        desired = clampQ16(desired, (q16_t)-maxAuto, maxAuto);
        if (s_emergencyActive && (s_targetAltCm - currentAltCm) > -50) {
            desired = (q16_t)(-100 * Q16_ONE);
        }
    }
    s_desiredClimbCms = desired;

    if (pWire > 0 && iWire > 0) {
        int32_t ti = ((int32_t)pWire << 16) / iWire;
        int32_t td = ((int32_t)dWire << 16) / pWire;

        if (ti + td > 0) {
            kT = (q16_t)fcDivS64U32(
                (int64_t)2 * Q16_ONE * Q16_ONE, (uint32_t)(ti + td));
        }
    }

    error = desired - currentClimbCms;
    pTerm = q16Mul(error, kP);
    if (s_haveLast) {
        q16_t rawD = (q16_t)fcDivS64U32(
            ((int64_t)error - s_lastError) * Q16_ONE, (uint32_t)dtQ16);
        q16_t alphaD = pt1Alpha(FW_ALT_DTERM_MILLIHZ, dtUs);

        s_dFilter = pt1Apply(s_dFilter, rawD, alphaD);
        dTerm = q16Mul(kD, s_dFilter);
    }

    /* fp_pid.c navPidApply3: feed-forward is setpoint * kFF. */
    out = satQ16((int64_t)pTerm + s_integ + dTerm + q16Mul(desired, kFF));
    maxClimbDdeg = s_fwAltCfg.climbAngle * FW_ALT_INCLINATION_DEG;
    minDiveDdeg = -s_fwAltCfg.diveAngle * FW_ALT_INCLINATION_DEG;
    maxClimbQ16 = (q16_t)((int64_t)maxClimbDdeg * Q16_ONE);
    minDiveQ16 = (q16_t)((int64_t)minDiveDdeg * Q16_ONE);
    clamped = clampQ16(out, minDiveQ16, maxClimbQ16);

    back = satQ16((int64_t)clamped - out);
    if (back != 0 && ((back < 0) == (s_integ < 0))) {
        back = 0;
    }
    s_integ = satQ16((int64_t)s_integ +
                     q16Mul(q16Mul(error, kI), (q16_t)dtQ16) +
                     q16Mul(q16Mul(back, kT), (q16_t)dtQ16));

    smoothness = s_fwAltCfg.controlSmoothness;
    if (smoothness < 0) {
        smoothness = 0;
    } else if (smoothness > 9) {
        smoothness = 9;
    }
    {
        int32_t offset = 10 - smoothness;
        int32_t cube = offset * offset * offset;
        int32_t milliHz = 2 * cube + 100;
        q16_t alphaP = pt1Alpha(milliHz, dtUs);

        s_pitchFilter = pt1Apply(s_pitchFilter, clamped, alphaP);
        s_pitchFilter = clampQ16(s_pitchFilter, minDiveQ16, maxClimbQ16);
    }

    s_lastError = error;
    s_haveLast = true;
    return (int16_t)fcQ16ToInt(s_pitchFilter);
}
