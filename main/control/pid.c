/*
 * O1 - Q16.16 PID, iNav-shaped terms and state.
 *
 * Terms: P = P * error, I accumulates I * error * dt, D = -D * rate
 * (derivative on measurement), FF = FF * (error + rate) = FF * rate setpoint,
 * matching inav-6.0/src/main/flight/pid.c:764 (`rateTarget * kFF`).
 *
 * The returned sum and the integrator are clamped to +-PID_TERM_LIMIT_Q16 on
 * every update. The integrator is held when the output is already saturated in
 * the direction the error pushes, which bounds windup during long saturation.
 *
 * Contract: docs/fc/components/o1-pid.md.
 */
#include "pid.h"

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
    return state->limit > 0 ? state->limit : PID_TERM_LIMIT_Q16;
}

/* dt in Q16.16 seconds, computed once per update. */
static q16_t pidDtQ16(uint32_t dtUs)
{
    return (q16_t)(((int64_t)dtUs * Q16_ONE) / PID_US_PER_S);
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
    state->itermLimitActive = false;
    state->initialised = true;
}

void pidStateSetLimit(pidState_t *state, q16_t limit)
{
    if (state == NULL) {
        return;
    }
    state->limit = (limit > 0 && limit <= PID_TERM_LIMIT_Q16) ? limit : 0;
}

void pidStateSetItermLimitActive(pidState_t *state, bool active)
{
    if (state == NULL) {
        return;
    }
    state->itermLimitActive = active;
}

q16_t pidUpdate(pidState_t *state, const pidTerms_t *terms, q16_t error,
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

int16_t pidRcCommandToAngle(int16_t stick, int16_t maxInclination)
{
    if (stick < -500) {
        stick = -500;
    } else if (stick > 500) {
        stick = 500;
    }
    return (int16_t)(((int32_t)stick * (int32_t)maxInclination) / 500);
}
