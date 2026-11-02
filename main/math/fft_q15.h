/*
 * 64-point real-input radix-2 FFT, Q15.
 *
 * The caller drives one stage at a time so the dynamic notch can spread the
 * transform over several gyro cycles:
 *
 *   fftQ15WindowPack() -> fftQ15Butterflies() -> fftQ15BitReverse()
 *   -> fftQ15RealSpectrum() -> fftQ15Magnitude()
 *
 * The transform uses the standard even/odd packing identity: the 64 real
 * samples become a 32-point complex sequence, and the split stage recovers
 * bins 0..32 of the 64-point spectrum. Every butterfly stage halves the data
 * (1/32 in total) and the split stage halves again, so a full-scale sine keeps
 * one bit of headroom. No heap, no float, no libm; all tables are compile-time
 * constants.
 *
 * The local Q15 multiply rounds exactly like q15Mul() in fixed.c. It is
 * inlined here because these are the FFT inner loops; fixed.c remains the
 * general arithmetic primitive for the rest of the firmware.
 */
#pragma once

#include <stdint.h>

#include "fixed.h"

#define FFT_Q15_SIZE          64
#define FFT_Q15_COMPLEX_SIZE  (FFT_Q15_SIZE / 2)
#define FFT_Q15_BIN_COUNT     (FFT_Q15_SIZE / 2)
#define FFT_Q15_SPECTRUM_BINS (FFT_Q15_COMPLEX_SIZE + 1)

/*
 * Apply the Hanning window and pack even/odd samples:
 *   re[n] = window[2n]   * samples[2n]
 *   im[n] = window[2n+1] * samples[2n+1]
 * Returns the number of Q15 saturations (zero for in-range input).
 */
uint32_t fftQ15WindowPack(const q15_t samples[FFT_Q15_SIZE],
                          q15_t re[FFT_Q15_COMPLEX_SIZE],
                          q15_t im[FFT_Q15_COMPLEX_SIZE]);

/*
 * Same as fftQ15WindowPack() but reads a circular buffer of FFT_Q15_SIZE
 * samples starting at `start`, avoiding a temporary copy in the caller.
 */
uint32_t fftQ15WindowPackRing(const q15_t ring[FFT_Q15_SIZE], uint8_t start,
                              q15_t re[FFT_Q15_COMPLEX_SIZE],
                              q15_t im[FFT_Q15_COMPLEX_SIZE]);

/*
 * 32-point radix-2 decimation-in-frequency butterflies. Input is in natural
 * order, output is in bit-reversed order. Halves every stage.
 * Returns the number of Q15 saturations.
 */
uint32_t fftQ15Butterflies(q15_t re[FFT_Q15_COMPLEX_SIZE],
                           q15_t im[FFT_Q15_COMPLEX_SIZE]);

/* Reorder the bit-reversed butterfly output into natural order. */
void fftQ15BitReverse(q15_t re[FFT_Q15_COMPLEX_SIZE],
                      q15_t im[FFT_Q15_COMPLEX_SIZE]);

/*
 * Real-FFT post stage: split the packed 32-point spectrum into 33 complex
 * bins (0..32) of the 64-point real transform, normalized to the same scale
 * as a 64-point complex FFT with per-stage halving.
 * Returns the number of Q15 saturations.
 */
uint32_t fftQ15RealSpectrum(const q15_t zRe[FFT_Q15_COMPLEX_SIZE],
                            const q15_t zIm[FFT_Q15_COMPLEX_SIZE],
                            q15_t re[FFT_Q15_SPECTRUM_BINS],
                            q15_t im[FFT_Q15_SPECTRUM_BINS]);

/*
 * Q15 magnitude of bins 0..31 (bin 32, Nyquist, is not analysed).
 * Saturates at INT16_MAX and returns the saturation count.
 */
uint32_t fftQ15Magnitude(const q15_t re[FFT_Q15_SPECTRUM_BINS],
                         const q15_t im[FFT_Q15_SPECTRUM_BINS],
                         q15_t mag[FFT_Q15_BIN_COUNT]);
