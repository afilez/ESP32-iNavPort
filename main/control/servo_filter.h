/*
 * O3 servo output low-pass filter.
 *
 * Provenance: iNav 8.0 src/main/flight/servos.c:230-247 (filterServos),
 * src/main/common/filter.c:208-224 (biquadFilterInitLPF/biquadFilterInit),
 * src/main/common/filter.c:266-283 (biquadFilterApply/biquadFilterReset) and
 * src/main/common/filter.h:94 (BIQUAD_Q = 1/sqrt(2)).
 *
 * The difference equation is the DF1 form of iNav's normalised biquad:
 *
 *   y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
 *
 * with every coefficient in Q1.30.  The coefficient set is shared by all
 * servo outputs; only the per-output state differs.  A cutoff of 0, a zero
 * sample interval, or a cutoff at/above Nyquist yields iNav's passthrough
 * (b0 = 1, all other coefficients 0).
 *
 * Contract: docs/fc/components/o3-output-layer.md section 4.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t b0;
    int32_t b1;
    int32_t b2;
    int32_t a1;
    int32_t a2;
    uint16_t cutoffHz;
    uint32_t dtUs;
    bool passthrough;
} servoFilterCoeffs_t;

typedef struct {
    int32_t x1;
    int32_t x2;
    int32_t y1;
    int32_t y2;
    bool initialized;
} servoFilterState_t;

/* Recompute coefficients for this cutoff and loop period. */
void servoFilterCoeffsInit(servoFilterCoeffs_t *coeffs, uint16_t cutoffHz,
                           uint32_t dtUs);

/* Seed the history so a subsequent sample continues from inputUs. */
void servoFilterStateReset(servoFilterState_t *state, int32_t inputUs);

/*
 * Apply one sample and clamp the returned pulse to [minUs, maxUs].  The first
 * call on an uninitialised state seeds the history with inputUs, so its output
 * equals the input; iNav's biquadFilterReset() has the same first-sample
 * behaviour.
 */
int32_t servoFilterApply(const servoFilterCoeffs_t *coeffs,
                         servoFilterState_t *state, int32_t inputUs,
                         uint16_t minUs, uint16_t maxUs);
