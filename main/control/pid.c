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

/* Clamp an intermediate term to the module limit. */
static q16_t pidClampTerm(int64_t value)
{
    if (value > PID_TERM_LIMIT_Q16) {
        return PID_TERM_LIMIT_Q16;
    }
    if (value < -PID_TERM_LIMIT_Q16) {
        return (q16_t)-PID_TERM_LIMIT_Q16;
    }
    return (q16_t)value;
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
    state->initialised = true;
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

    if (state == NULL || terms == NULL) {
        return 0;
    }
    if (!state->initialised) {
        pidStateReset(state);
    }

    pTerm = q16Mul(terms->P, error);
    dTerm = -(int64_t)q16Mul(terms->D, rate);
    ffTerm = (int64_t)q16Mul(terms->FF, error) + (int64_t)q16Mul(terms->FF, rate);

    /*
     * No time has elapsed: hold the integrator and the derivative. The
     * return value is the P + I part of the output, clamped.
     */
    if (dtUs == 0) {
        return pidClampTerm(pTerm + state->integ);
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
    if (!((preOut >= PID_TERM_LIMIT_Q16 && iStep > 0) ||
          (preOut <= -PID_TERM_LIMIT_Q16 && iStep < 0))) {
        state->integ = pidClampTerm((int64_t)state->integ + iStep);
    } else {
        state->integ = pidClampTerm(state->integ);
    }

    state->prevError = error;
    state->prevMeasurement = rate;
    state->prevDterm = (q16_t)dTerm;

    return pidClampTerm(pTerm + state->integ + dTerm + ffTerm);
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
