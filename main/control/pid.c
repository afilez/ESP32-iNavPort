/*
 * O1 - Q16.16 PID, iNav-shaped terms and state.
 *
 * Terms: P = P * error, I accumulates I * error * dt, D = -D * rate
 * (derivative on measurement), FF = FF * (error + rate) = FF * rate setpoint,
 * matching tools/reference/inav-7.1.0-rc1/src/main/flight/pid.c:764 (`rateTarget * kFF`).
 *
 * The returned sum and the integrator are clamped to
 * +-PID_MIXER_FULL_AUTHORITY_Q16 (+-500 mixer units) on every update. The
 * integrator is held when the output is already saturated in the direction the
 * error pushes, which bounds windup during long saturation.
 *
 * Contract: docs/fc/components/o1-pid.md.
 */
#include "pid.h"

#include "platform.h"

#include <stddef.h>

#define PID_DT_MIN_US 1u
#define PID_DT_MAX_US 100000u
#define PID_US_PER_S 1000000L

/* Clamp an intermediate term to the axis limit. */
static q16_t pidClampTerm(int64_t value, q16_t limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return (q16_t)-limit;
    }
    return (q16_t)value;
}

static q16_t pidLimit(const pidState_t *state)
{
    return state->limit > 0 ? state->limit : PID_MIXER_FULL_AUTHORITY_Q16;
}

/* dt in Q16.16 seconds. The dt only changes when the scheduler interval does,
 * so the conversion is cached (audit section 3.4). 65536/1e6 = 1024/15625, so
 * dtUs <= 100000 keeps dtUs*1024 inside int32 and off __divdi3. */
static uint32_t s_dtUsCached;
static q16_t s_dtQ16Cached;
static bool s_dtCached;

static q16_t pidDtQ16(uint32_t dtUs)
{
    if (!s_dtCached || dtUs != s_dtUsCached) {
        s_dtUsCached = dtUs;
        s_dtQ16Cached = (q16_t)(((int32_t)dtUs * 1024) / 15625);
        s_dtCached = true;
    }
    return s_dtQ16Cached;
}

void pidStateReset(pidState_t *state)
{
    if (state == NULL) {
        return;
    }
    state->integ = 0;
    state->prevError = 0;
    state->prevMeasurement = 0;
    state->prevDterm = 0;
    state->integLimit = 0;
    state->attenuation.aI = Q16_ONE;
    state->attenuation.aP = Q16_ONE;
    state->attenuation.aD = Q16_ONE;
    state->attenuation.targetOverThresholdTimeMs = 0;
    state->itermLimitActive = false;
    state->itermFreezeActive = false;
    state->initialised = true;
}

void pidStateSetLimit(pidState_t *state, q16_t limit)
{
    if (state == NULL) {
        return;
    }
    state->limit = (limit > 0 && limit <= PID_MIXER_FULL_AUTHORITY_Q16)
                       ? limit
                       : 0;
}

void pidStateSetItermLimitActive(pidState_t *state, bool active)
{
    if (state == NULL) {
        return;
    }
    state->itermLimitActive = active;
}

/* iNav flight/pid.c:1098-1112 checkItermFreezingActive(). */
void pidStateSetItermFreezeActive(pidState_t *state, bool active)
{
    if (state == NULL) {
        return;
    }
    state->itermFreezeActive = active;
}

FC_HOT_CODE q16_t pidUpdate(pidState_t *state, const pidTerms_t *terms, q16_t error,
                q16_t rate, uint32_t dtUs)
{
    int64_t pTerm;
    int64_t dTerm;
    int64_t ffTerm;
    int64_t iStep;
    int64_t preOut;
    q16_t dt;
    q16_t limit;

    if (state == NULL || terms == NULL) {
        return 0;
    }
    if (!state->initialised) {
        pidStateReset(state);
    }
    limit = pidLimit(state);

    pTerm = q16Mul(terms->P, error);
    dTerm = -(int64_t)q16Mul(terms->D, rate);
    ffTerm = (int64_t)q16Mul(terms->FF, error) + (int64_t)q16Mul(terms->FF, rate);

    /*
     * No time has elapsed: hold the integrator and the derivative. The
     * return value is the P + I part of the output, clamped.
     */
    if (dtUs == 0) {
        return pidClampTerm(pTerm + state->integ, limit);
    }

    if (dtUs > PID_DT_MAX_US) {
        dtUs = PID_DT_MAX_US;
    }
    if (dtUs < PID_DT_MIN_US) {
        dtUs = PID_DT_MIN_US;
    }

    dt = pidDtQ16(dtUs);
    iStep = q16Mul(q16Mul(terms->I, error), dt);

    preOut = pTerm + state->integ + dTerm + ffTerm;

    /* Conditional integration: do not push further into saturation. */
    if (!((preOut >= limit && iStep > 0) ||
          (preOut <= -limit && iStep < 0))) {
        state->integ = pidClampTerm((int64_t)state->integ + iStep, limit);
    } else {
        state->integ = pidClampTerm(state->integ, limit);
    }

    /*
     * iNav flight/pid.c:738-745 applyItermLimiting(): while the limit is
     * active the accumulator may not exceed the magnitude captured on the
     * last unfrozen update; while it is inactive that magnitude follows |I|.
     */
    if (state->itermLimitActive) {
        state->integ = pidClampTerm(state->integ, state->integLimit);
    } else {
        state->integLimit = state->integ < 0 ? (q16_t)-state->integ
                                             : state->integ;
    }

    state->prevError = error;
    state->prevMeasurement = rate;
    state->prevDterm = (q16_t)dTerm;

    return pidClampTerm(pTerm + state->integ + dTerm + ffTerm, limit);
}

q16_t pidItermToMixerUnits(q16_t integ, q16_t limit)
{
    if (limit <= 0) {
        return 0;
    }
    return (q16_t)(((int64_t)integ * ((int64_t)PID_MIXER_FULL_AUTHORITY *
                                      Q16_ONE)) /
                   limit);
}

q16_t pidMixerUnitsToIterm(q16_t units, q16_t limit)
{
    if (limit <= 0) {
        return 0;
    }
    return (q16_t)(((int64_t)units * limit) /
                   ((int64_t)PID_MIXER_FULL_AUTHORITY * Q16_ONE));
}

void pidReduceErrorAccumulator(pidState_t *state, int16_t deltaMixerUnits)
{
    q16_t loopDelta;

    if (state == NULL) {
        return;
    }
    loopDelta = pidMixerUnitsToIterm((q16_t)deltaMixerUnits * Q16_ONE,
                                     state->limit);
    state->integ -= loopDelta;
    state->integLimit -= loopDelta;
}

uint8_t pidGainToWire(q16_t gain)
{
    int64_t scaled;

    if (gain <= 0) {
        return 0;
    }
    scaled = ((int64_t)gain * PID_WIRE_SCALE + (Q16_ONE / 2)) / Q16_ONE;
    if (scaled > PID_WIRE_MAX) {
        return (uint8_t)PID_WIRE_MAX;
    }
    return (uint8_t)scaled;
}

q16_t pidGainFromWire(uint8_t wire)
{
    if (wire == 0) {
        return 0;
    }
    return (q16_t)(((int64_t)wire * Q16_ONE + (PID_WIRE_SCALE / 2)) /
                   PID_WIRE_SCALE);
}

pidControllerType_e pidControllerTypeSelect(pidControllerType_e configured,
                                            flyingPlatformType_e platform)
{
    if (configured != PID_TYPE_AUTO) {
        return configured;
    }
    if (platform == PLATFORM_AIRPLANE || platform == PLATFORM_BOAT ||
        platform == PLATFORM_ROVER) {
        return PID_TYPE_PIFF;
    }
    return PID_TYPE_PID;
}

/* iNav flight/pid.c:1377-1383 pidBank()/pidBankMutable(). */
const pidBank_t *pidProfileBank(const pidProfile_t *profile,
                                pidControllerType_e resolvedType)
{
    return resolvedType == PID_TYPE_PIFF ? &profile->bank_fw
                                         : &profile->bank_mc;
}

pidBank_t *pidProfileBankMutable(pidProfile_t *profile,
                                 pidControllerType_e resolvedType)
{
    return resolvedType == PID_TYPE_PIFF ? &profile->bank_fw
                                         : &profile->bank_mc;
}

q16_t *pidBankTerm(pidBank_t *bank, uint8_t axis, uint8_t term)
{
    pidTerms_t *item = &bank->pid[axis];

    switch (term) {
    case 0:
        return &item->P;
    case 1:
        return &item->I;
    case 2:
        return &item->D;
    default:
        return &item->FF;
    }
}

const q16_t *pidBankTermConst(const pidBank_t *bank, uint8_t axis,
                              uint8_t term)
{
    const pidTerms_t *item = &bank->pid[axis];

    switch (term) {
    case 0:
        return &item->P;
    case 1:
        return &item->I;
    case 2:
        return &item->D;
    default:
        return &item->FF;
    }
}

int16_t pidRcCommandToAngle(int16_t stick, int16_t maxInclination)
{
    if (stick < -500) {
        stick = -500;
    } else if (stick > 500) {
        stick = 500;
    }
    return (int16_t)(((int32_t)stick * (int32_t)maxInclination) / 500);
}

q16_t pidRcCommandToRate(int16_t stick, uint8_t rate)
{
    if (stick < -500) {
        stick = -500;
    } else if (stick > 500) {
        stick = 500;
    }
    return (q16_t)(((int64_t)stick * (int32_t)rate * 10 * Q16_ONE) / 500);
}

/* 2 * pi in Q24.24: 6.283185307 * 2^24, for pt1ComputeRC() = 1 / (2*pi*f). */
#define PID_TWO_PI_Q24 ((int64_t)105414357)
#define PID_Q24_ONE    ((int64_t)16777216)

int16_t pidLevelComputeTarget(int16_t stick, int16_t maxInclination,
                              bool pitchAxis, int32_t pitchTrimDecidegrees)
{
    int32_t target = pidRcCommandToAngle(stick, maxInclination);

    if (pitchAxis) {
        /*
         * iNav writes angleTarget -= DEGREES_TO_DECIDEGREES(fixedWingLevelTrim)
         * (pid.c:629) where angleTarget is positive nose-down and the trim is
         * positive nose-up.  This project now uses the same iNav frame, so the
         * trim is subtracted.  It arrives already in decidegrees, iNav's
         * DEGREES_TO_DECIDEGREES() output unit.
         */
        target -= pitchTrimDecidegrees;
    }
    if (target > INT16_MAX) {
        return INT16_MAX;
    }
    if (target < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)target;
}

int16_t pidLevelThrottlePitchDown(int16_t throttleUs, int16_t cruiseThrottleUs,
                                  int16_t minThrottleDownPitchDecideg)
{
    int32_t below;
    int32_t span;

    if (minThrottleDownPitchDecideg <= 0) {
        return 0;
    }
    /* iNav: MAX(0, currentBatteryProfile->nav.fw.cruise_throttle -
     * rcCommand[THROTTLE]) (pid.c:611). */
    below = (int32_t)cruiseThrottleUs - throttleUs;
    if (below < 0) {
        below = 0;
    }
    span = (int32_t)cruiseThrottleUs - PID_THROTTLE_RANGE_MIN;
    if (span <= 0) {
        return 0;
    }
    /* scaleRange(..., 0, span, 0, minThrottleDownPitchAngle): destMin and
     * srcMin are both 0, so only the proportional term remains. */
    return (int16_t)((below * minThrottleDownPitchDecideg) / span);
}

q16_t pidHorizonRateMagnitude(int16_t rollStick, int16_t pitchStick,
                              uint8_t dLevel)
{
    int32_t roll = rollStick < 0 ? -(int32_t)rollStick : rollStick;
    int32_t pitch = pitchStick < 0 ? -(int32_t)pitchStick : pitchStick;
    int32_t most = roll > pitch ? roll : pitch;
    int32_t transition;
    int32_t deflection;
    int64_t blend;

    if (most > 500) {
        most = 500;
    }
    if (dLevel > 100) {
        dLevel = 100;
    }
    transition = (int32_t)dLevel * Q16_ONE / 100;
    if (transition <= 0) {
        return most > 0 ? Q16_ONE : 0;
    }
    deflection = (int32_t)(((int64_t)most * Q16_ONE) / 500);
    if (deflection <= transition) {
        blend = (int64_t)deflection * Q16_ONE / transition;
        return (q16_t)blend;
    }
    return Q16_ONE;
}

void pidLevelFilterReset(pidLevelFilter_t *filter)
{
    if (filter == NULL) {
        return;
    }
    filter->state = 0;
    filter->initialised = true;
}

/*
 * iNav pt1FilterApply4() alpha = dT / (RC + dT) with RC = 1 / (2 * pi * f).
 * With x = 2 * pi * f * dT: alpha = x / (1 + x), clamped to 0..1.
 */
static q16_t pidLevelAlphaQ16(uint8_t cutoffHz, uint32_t dtUs)
{
    int64_t x;

    if (cutoffHz == 0) {
        return Q16_ONE;
    }
    if (dtUs > PID_DT_MAX_US) {
        dtUs = PID_DT_MAX_US;
    }
    x = PID_TWO_PI_Q24 * cutoffHz * (int64_t)dtUs / PID_US_PER_S;
    if (x <= 0) {
        return 0;
    }
    x = (x * Q16_ONE + (PID_Q24_ONE + x) / 2) / (PID_Q24_ONE + x);
    if (x > Q16_ONE) {
        return Q16_ONE;
    }
    return (q16_t)x;
}

static q16_t pidSaturateI32(int64_t value);

/*
 * error * pLevel * (25 / 164) with one rounding, so the fixed-point result
 * stays within half an LSB of the iNav float product.
 */
static q16_t pidLevelProportional(q16_t angleErrorDeg, uint8_t pLevel)
{
    int64_t scaled = (int64_t)angleErrorDeg * pLevel *
                     PID_FW_LEVEL_P_MULTIPLIER_NUM;
    int64_t half = PID_FW_LEVEL_P_MULTIPLIER_DEN / 2;
    int64_t result;

    if (scaled >= 0) {
        result = (scaled + half) / PID_FW_LEVEL_P_MULTIPLIER_DEN;
    } else {
        result = -((-scaled + half) / PID_FW_LEVEL_P_MULTIPLIER_DEN);
    }
    return pidSaturateI32(result);
}

q16_t pidLevelRateTarget(pidLevelFilter_t *filter, q16_t angleErrorDeg,
                         uint8_t pLevel, uint8_t iLevelHz, q16_t maxRateDps,
                         uint32_t dtUs)
{
    q16_t target;
    q16_t alpha;

    target = pidLevelProportional(angleErrorDeg, pLevel);
    if (maxRateDps > 0) {
        target = q16Clamp(target, -maxRateDps, maxRateDps);
    }
    if (filter == NULL || iLevelHz == 0) {
        return target;
    }
    if (!filter->initialised) {
        pidLevelFilterReset(filter);
    }
    alpha = pidLevelAlphaQ16(iLevelHz, dtUs);
    filter->state = (q16_t)((int64_t)filter->state +
                            q16Mul(alpha, target - filter->state));
    return filter->state;
}

q16_t pidLevelHorizonBlend(q16_t angleRateTarget, q16_t rawRateTarget,
                           q16_t horizonRateMagnitude)
{
    q16_t h = q16Clamp(horizonRateMagnitude, 0, Q16_ONE);

    return (q16_t)((int64_t)q16Mul(Q16_ONE - h, angleRateTarget) +
                   q16Mul(h, rawRateTarget));
}

/* iNav flight/pid.h:41-44 FP_PID_RATE_*_MULTIPLIER. */
#define PID_FW_P_MULTIPLIER  31
#define PID_FW_I_MULTIPLIER  4
#define PID_FW_D_MULTIPLIER  1905
#define PID_FW_FF_MULTIPLIER 31
#define PID_FW_WIRE_SCALE    1000

/* iNav flight/pid.c:455-459 TPA clamp and curve constants. */
#define PID_FW_TPA_MIN_Q16    (Q16_ONE / 2)
#define PID_FW_TPA_MAX_Q16    (2 * Q16_ONE)

/* iNav flight/maths.c:544-548 sigma = width / 2.35482. */
#define PID_FW_GAUSSIAN_TABLE_STEP 32 /* entries per unit width */
#define PID_FW_GAUSSIAN_TABLE_LEN  73

/*
 * exp(-2.772588722239781 * (i / 32)^2) in Q16.16, the iNav gaussian of
 * maths.c:544-548 normalised to attenuation(width / 2) = 0.5.  Linear
 * interpolation between entries; the table ends where the curve is below
 * 1e-5 (t = 2.25 width units).
 */
static const q16_t s_gaussianQ16[PID_FW_GAUSSIAN_TABLE_LEN] = {
    65536, 65359, 64830, 63958, 62757, 61247, 59449, 57393,
    55109, 52630, 49991, 47228, 44376, 41472, 38548, 35637,
    32768, 29967, 27258, 24659, 22188, 19857, 17674, 15647,
    13777, 12065, 10509, 9104, 7845, 6723, 5730, 4858,
    4096, 3435, 2865, 2377, 1961, 1609, 1314, 1066,
    861, 692, 552, 439, 347, 272, 213, 166,
    128, 98, 75, 57, 43, 33, 24, 18,
    13, 10, 7, 5, 4, 3, 2, 1,
    1, 1, 0, 0, 0, 0, 0, 0,
    0,
};

static int64_t pidAbs64(int64_t value)
{
    return value < 0 ? -value : value;
}

static q16_t pidSaturateI32(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (q16_t)value;
}

static q16_t pidGaussian(q16_t value, q16_t width)
{
    int64_t ratio;
    int64_t position;
    int64_t index;
    int64_t fraction;
    int64_t low;
    int64_t high;

    if (width <= 0) {
        return value == 0 ? Q16_ONE : 0;
    }
    ratio = (int64_t)pidAbs64(value) * Q16_ONE / width;
    position = ratio * PID_FW_GAUSSIAN_TABLE_STEP;
    index = position >> 16;
    if (index >= PID_FW_GAUSSIAN_TABLE_LEN - 1) {
        return 0;
    }
    fraction = position - (index << 16);
    low = s_gaussianQ16[index];
    high = s_gaussianQ16[index + 1];
    return (q16_t)(low + ((high - low) * fraction >> 16));
}

static q16_t pidFixedWingGain(q16_t term, q16_t limit, int32_t multiplier)
{
    int64_t scaled;

    if (term == 0 || limit <= 0) {
        return 0;
    }
    scaled = ((int64_t)term * limit) / Q16_ONE;
    return (q16_t)(scaled * PID_FW_WIRE_SCALE /
                   (PID_MIXER_FULL_AUTHORITY * multiplier));
}

q16_t pidFixedWingTPAFactor(const pidFixedWingTpaConfig_t *config,
                            uint16_t throttle)
{
    q16_t factor;
    q16_t ratio;
    q16_t attenuation;
    int32_t idle;
    int32_t span;
    int32_t delta;
    int32_t percent;

    if (config == NULL || !config->armed || config->autoTune ||
        config->tpaRate == 0 ||
        config->tpaBreakpoint <= config->throttleIdle) {
        return Q16_ONE;
    }

    idle = (int32_t)config->throttleIdle;
    if ((int32_t)throttle > idle) {
        span = (int32_t)throttle - idle;
        delta = (int32_t)config->tpaBreakpoint - idle;
        ratio = (q16_t)(((int64_t)delta * Q16_ONE) / span);
        factor = (q16_t)(PID_FW_TPA_MIN_Q16 + ratio / 2);
        if (factor < PID_FW_TPA_MIN_Q16) {
            factor = PID_FW_TPA_MIN_Q16;
        } else if (factor > PID_FW_TPA_MAX_Q16) {
            factor = PID_FW_TPA_MAX_Q16;
        }
    } else {
        factor = PID_FW_TPA_MAX_Q16;
    }

    percent = (int32_t)config->tpaRate * Q16_ONE / 100;
    attenuation = Q16_ONE + q16Mul(factor - Q16_ONE, (q16_t)percent);
    return attenuation;
}

void pidFixedWingGainsUpdate(pidFixedWingGains_t *gains,
                             const pidTerms_t *terms, q16_t limit,
                             q16_t tpaFactor)
{
    if (gains == NULL || terms == NULL) {
        return;
    }
    gains->kP = q16Mul(pidFixedWingGain(terms->P, limit, PID_FW_P_MULTIPLIER),
                       tpaFactor);
    gains->kI = q16Mul(pidFixedWingGain(terms->I, limit, PID_FW_I_MULTIPLIER),
                       tpaFactor);
    gains->kD = q16Mul(pidFixedWingGain(terms->D, limit, PID_FW_D_MULTIPLIER),
                       tpaFactor);
    gains->kFF = q16Mul(pidFixedWingGain(terms->FF, limit, PID_FW_FF_MULTIPLIER),
                        tpaFactor);
}

static void pidFixedWingRateAttenuation(pidState_t *state, q16_t rateTarget,
                                        q16_t rateError,
                                        const pidFixedWingRateConfig_t *config,
                                        uint32_t nowMs)
{
    q16_t width;
    q16_t engage;
    q16_t stick;
    q16_t damping;
    bool errorThresholdReached;
    bool lock;

    width = (q16_t)(((int64_t)config->maxRate * config->itermLockRateLimit) /
                    100);
    damping = pidGaussian(rateTarget, width);

    engage = (q16_t)(((int64_t)config->maxRate *
                       config->itermLockEngageThreshold) / 100);
    errorThresholdReached =
        (q16_t)pidAbs64(rateError) > engage;

    stick = (q16_t)(((int64_t)config->maxRate * 20) / 100);
    if ((q16_t)pidAbs64(rateTarget) > stick) {
        state->attenuation.targetOverThresholdTimeMs = nowMs;
    }
    if (!errorThresholdReached) {
        state->attenuation.targetOverThresholdTimeMs = 0;
    }

    lock = errorThresholdReached &&
           (uint32_t)(nowMs - state->attenuation.targetOverThresholdTimeMs) <
               config->itermLockTimeMaxMs;

    state->attenuation.aI = lock ? 0 : damping;
    state->attenuation.aP = damping;
    state->attenuation.aD = damping;
}

q16_t pidApplyFixedWingRateController(pidState_t *state,
                                      const pidFixedWingGains_t *gains,
                                      q16_t rateTarget, q16_t rate,
                                      uint32_t dtUs, uint32_t nowMs,
                                      const pidFixedWingRateConfig_t *config)
{
    return pidApplyFixedWingRateControllerEx(state, gains, rateTarget, rate,
                                             dtUs, nowMs, config, NULL);
}

q16_t pidApplyFixedWingRateControllerEx(pidState_t *state,
                                        const pidFixedWingGains_t *gains,
                                        q16_t rateTarget, q16_t rate,
                                        uint32_t dtUs, uint32_t nowMs,
                                        const pidFixedWingRateConfig_t *config,
                                        q16_t *pffOut)
{
    int64_t pTerm;
    int64_t dTerm = 0;
    int64_t ffTerm;
    int64_t iStep;
    int64_t sum;
    q16_t rateError;
    q16_t limit;

    if (state == NULL || gains == NULL || config == NULL) {
        return 0;
    }
    if (!state->initialised) {
        pidStateReset(state);
    }
    limit = pidLimit(state);
    rateError = rateTarget - rate;

    pidFixedWingRateAttenuation(state, rateTarget, rateError, config, nowMs);

    pTerm = q16Mul(q16Mul(rateError, gains->kP), state->attenuation.aP);
    ffTerm = q16Mul(rateTarget, gains->kFF);
    if (pffOut != NULL) {
        *pffOut = pidClampTerm(pTerm + ffTerm, limit);
    }

    if (dtUs == 0) {
        return pidClampTerm(pTerm + state->integ, limit);
    }
    if (dtUs > PID_DT_MAX_US) {
        dtUs = PID_DT_MAX_US;
    }

    if (gains->kD != 0) {
        int64_t delta = (int64_t)state->prevMeasurement - rate;

        dTerm = (delta * gains->kD) / Q16_ONE;
        dTerm = dTerm * PID_US_PER_S / (int64_t)dtUs;
        dTerm = q16Mul(pidSaturateI32(dTerm), state->attenuation.aD);
    }

    if (!state->itermFreezeActive && !state->itermLimitActive) {
        iStep = q16Mul(rateError, gains->kI);
        iStep = iStep * (int64_t)dtUs / PID_US_PER_S;
        iStep = q16Mul((q16_t)iStep, state->attenuation.aI);
        state->integ = pidSaturateI32((int64_t)state->integ + iStep);
    }

    if (state->itermLimitActive) {
        state->integ = pidClampTerm(state->integ, state->integLimit);
    } else {
        state->integLimit = state->integ < 0 ? (q16_t)-state->integ
                                             : state->integ;
    }

    if (config->itermLimitPercent != 0) {
        q16_t itermLimit = (q16_t)(((int64_t)limit *
                                    config->itermLimitPercent) / 100);

        state->integ = pidClampTerm(state->integ, itermLimit);
    }

    sum = pTerm + ffTerm + dTerm + state->integ;
    state->prevMeasurement = rate;
    return pidClampTerm(sum, limit);
}
