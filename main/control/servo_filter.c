/*
 * O3 servo output low-pass filter.
 *
 * Integer implementation of iNav 8.0 filterServos() / biquadFilterInitLPF().
 * Coefficients are built with the fixed-point sine/cosine polynomial from
 * math/fixed.c and stored in Q1.30; the difference equation accumulates in
 * 64 bits, so no floating-point operation is involved.
 */
#include "control/servo_filter.h"

#include "platform.h"

#include <limits.h>
#include <stddef.h>

#include "math/fixed.h"
#include "math/units.h"

/* 1 / (2 * BIQUAD_Q), Q30: 1/sqrt(2). */
#define SERVO_FILTER_INV_2Q_Q30 759250125LL
#define SERVO_FILTER_ONE_Q30    ((int64_t)Q30_ONE)
#define SERVO_FILTER_HALF_Q30   ((int64_t)Q30_ONE / 2)
#define SERVO_FILTER_US_PER_S   1000000LL

static int32_t servoFilterRoundQ30(int64_t value)
{
    if (value >= 0) {
        return (int32_t)((value + (SERVO_FILTER_ONE_Q30 / 2)) >> 30);
    }
    return (int32_t)(-(((-value) + (SERVO_FILTER_ONE_Q30 / 2)) >> 30));
}

static int32_t servoFilterClamp(int32_t value, uint16_t minUs, uint16_t maxUs)
{
    if (value < (int32_t)minUs) {
        return (int32_t)minUs;
    }
    if (value > (int32_t)maxUs) {
        return (int32_t)maxUs;
    }
    return value;
}

static int32_t servoFilterRatioQ30(int64_t numerator, int64_t denominator)
{
    int64_t result;

    if (denominator <= 0) {
        return 0;
    }
    if (numerator >= 0) {
        result = (numerator * SERVO_FILTER_ONE_Q30 +
                  denominator / 2) / denominator;
    } else {
        result = -((-numerator) * SERVO_FILTER_ONE_Q30 +
                   denominator / 2) / denominator;
    }
    if (result > INT32_MAX) {
        return INT32_MAX;
    }
    if (result < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)result;
}

void servoFilterCoeffsInit(servoFilterCoeffs_t *coeffs, uint16_t cutoffHz,
                           uint32_t dtUs)
{
    uint32_t nyquistHz;

    if (coeffs == NULL) {
        return;
    }

    coeffs->cutoffHz = cutoffHz;
    coeffs->dtUs = dtUs;
    coeffs->b0 = (int32_t)SERVO_FILTER_ONE_Q30;
    coeffs->b1 = 0;
    coeffs->b2 = 0;
    coeffs->a1 = 0;
    coeffs->a2 = 0;
    coeffs->passthrough = true;

    if (cutoffHz == 0 || dtUs == 0) {
        return;
    }
    nyquistHz = (uint32_t)(SERVO_FILTER_US_PER_S / (int64_t)dtUs / 2);
    if ((uint32_t)cutoffHz >= nyquistHz) {
        return;
    }

    {
        int64_t omegaQ16 =
            ((int64_t)RAD_2PI * (int64_t)cutoffHz * (int64_t)dtUs +
             SERVO_FILTER_US_PER_S / 2) /
            SERVO_FILTER_US_PER_S;
        int32_t sinQ30;
        int32_t cosQ30;
        int64_t alphaQ30;
        int64_t a0Q30;
        int64_t oneMinusCosQ30;

        radSinCosQ30((rad_t)omegaQ16, &sinQ30, &cosQ30);
        alphaQ30 =
            ((int64_t)sinQ30 * SERVO_FILTER_INV_2Q_Q30 +
             SERVO_FILTER_HALF_Q30) >>
            30;
        a0Q30 = SERVO_FILTER_ONE_Q30 + alphaQ30;
        oneMinusCosQ30 = SERVO_FILTER_ONE_Q30 - (int64_t)cosQ30;

        coeffs->b0 = servoFilterRatioQ30((oneMinusCosQ30 + 1) / 2, a0Q30);
        coeffs->b1 = servoFilterRatioQ30(oneMinusCosQ30, a0Q30);
        coeffs->b2 = coeffs->b0;
        coeffs->a1 = servoFilterRatioQ30(-2 * (int64_t)cosQ30, a0Q30);
        coeffs->a2 = servoFilterRatioQ30(SERVO_FILTER_ONE_Q30 - alphaQ30,
                                         a0Q30);
        coeffs->passthrough = false;
    }
}

void servoFilterStateReset(servoFilterState_t *state, int32_t inputUs)
{
    if (state == NULL) {
        return;
    }
    state->x1 = inputUs;
    state->x2 = inputUs;
    state->y1 = inputUs;
    state->y2 = inputUs;
    state->initialized = true;
}

FC_HOT_CODE int32_t servoFilterApply(const servoFilterCoeffs_t *coeffs,
                         servoFilterState_t *state, int32_t inputUs,
                         uint16_t minUs, uint16_t maxUs)
{
    int64_t accumulator;
    int32_t result;

    if (state == NULL) {
        return servoFilterClamp(inputUs, minUs, maxUs);
    }
    if (!state->initialized) {
        servoFilterStateReset(state, inputUs);
        return servoFilterClamp(inputUs, minUs, maxUs);
    }
    if (coeffs == NULL) {
        return servoFilterClamp(inputUs, minUs, maxUs);
    }

    accumulator = (int64_t)coeffs->b0 * inputUs +
                  (int64_t)coeffs->b1 * state->x1 +
                  (int64_t)coeffs->b2 * state->x2 -
                  (int64_t)coeffs->a1 * state->y1 -
                  (int64_t)coeffs->a2 * state->y2;

    result = servoFilterRoundQ30(accumulator);
    state->x2 = state->x1;
    state->x1 = inputUs;
    state->y2 = state->y1;
    state->y1 = result;

    return servoFilterClamp(result, minUs, maxUs);
}
