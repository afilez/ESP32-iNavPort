/*
 * M5a - Q15 FFT tests.
 *
 * The reference is a double-precision DFT in this file only; production code
 * is fixed point. Covers the staged pipeline end to end: Hanning window and
 * packing, radix-2 butterflies, bit reversal, real-FFT split and magnitude.
 */
#include "unity.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "fft_q15.h"

#define BIN_COUNT FFT_Q15_BIN_COUNT
#define PI_D 3.14159265358979323846

void setUp(void)
{
}

void tearDown(void)
{
}

static double hanning(int n)
{
    return 0.5 - 0.5 * cos(2.0 * PI_D * (double)n / (double)(FFT_Q15_SIZE - 1));
}

static void referenceSpectrum(const q15_t samples[FFT_Q15_SIZE], double re[BIN_COUNT],
                              double im[BIN_COUNT])
{
    for (int k = 0; k < BIN_COUNT; k++) {
        double sr = 0.0;
        double si = 0.0;

        for (int n = 0; n < FFT_Q15_SIZE; n++) {
            const double x = (double)samples[n] * hanning(n) / 32768.0;
            const double phase = -2.0 * PI_D * (double)k * (double)n / (double)FFT_Q15_SIZE;
            sr += x * cos(phase);
            si += x * sin(phase);
        }
        re[k] = sr / 64.0;
        im[k] = si / 64.0;
    }
}

static void fixedSpectrum(const q15_t samples[FFT_Q15_SIZE], q15_t mag[BIN_COUNT])
{
    q15_t re[FFT_Q15_COMPLEX_SIZE];
    q15_t im[FFT_Q15_COMPLEX_SIZE];
    q15_t specRe[FFT_Q15_SPECTRUM_BINS];
    q15_t specIm[FFT_Q15_SPECTRUM_BINS];

    TEST_ASSERT_EQUAL_UINT32(0, fftQ15WindowPack(samples, re, im));
    TEST_ASSERT_EQUAL_UINT32(0, fftQ15Butterflies(re, im));
    fftQ15BitReverse(re, im);
    (void)fftQ15RealSpectrum(re, im, specRe, specIm);
    (void)fftQ15Magnitude(specRe, specIm, mag);
}

static void makeTone(q15_t samples[FFT_Q15_SIZE], int bin, double amplitude)
{
    for (int n = 0; n < FFT_Q15_SIZE; n++) {
        samples[n] = (q15_t)lround(amplitude *
                                   sin(2.0 * PI_D * (double)bin * (double)n / (double)FFT_Q15_SIZE));
    }
}

static int argmaxMagnitude(const q15_t mag[BIN_COUNT])
{
    int best = 0;
    for (int k = 1; k < BIN_COUNT; k++) {
        if (mag[k] > mag[best]) {
            best = k;
        }
    }
    return best;
}

static void test_zero_input_is_zero(void)
{
    q15_t samples[FFT_Q15_SIZE] = {0};
    q15_t mag[BIN_COUNT];

    fixedSpectrum(samples, mag);
    for (int k = 0; k < BIN_COUNT; k++) {
        TEST_ASSERT_EQUAL_INT16(0, mag[k]);
    }
}

static void test_window_sanity(void)
{
    q15_t samples[FFT_Q15_SIZE];
    q15_t re[FFT_Q15_COMPLEX_SIZE];
    q15_t im[FFT_Q15_COMPLEX_SIZE];

    for (int n = 0; n < FFT_Q15_SIZE; n++) {
        samples[n] = INT16_MAX;
    }

    (void)fftQ15WindowPack(samples, re, im);

    TEST_ASSERT_INT16_WITHIN(2, 0, re[0]);
    TEST_ASSERT_INT16_WITHIN(2, 81, im[0]);
    TEST_ASSERT_INT16_WITHIN(2, 0, im[FFT_Q15_COMPLEX_SIZE - 1]);
    TEST_ASSERT_INT16_WITHIN(2, 2847, re[3]);
    TEST_ASSERT_INT16_WITHIN(2, 32584, re[15]);
}

static void test_sine_peak_matches_float_reference(void)
{
    static const int toneBins[] = { 3, 5, 8, 11, 16, 24, 30 };
    q15_t samples[FFT_Q15_SIZE];
    q15_t mag[BIN_COUNT];

    for (size_t t = 0; t < sizeof(toneBins) / sizeof(toneBins[0]); t++) {
        double refRe[BIN_COUNT];
        double refIm[BIN_COUNT];

        makeTone(samples, toneBins[t], 16000.0);
        fixedSpectrum(samples, mag);
        referenceSpectrum(samples, refRe, refIm);

        int refPeak = 0;
        double refBest = 0.0;
        for (int k = 0; k < BIN_COUNT; k++) {
            const double m = sqrt(refRe[k] * refRe[k] + refIm[k] * refIm[k]);
            if (m > refBest) {
                refBest = m;
                refPeak = k;
            }
        }

        const int fixedPeak = argmaxMagnitude(mag);
        TEST_ASSERT_INT_WITHIN(1, refPeak, fixedPeak);
        TEST_ASSERT_FLOAT_WITHIN((float)(refBest * 0.03), (float)refBest,
                                (float)mag[fixedPeak] / 32768.0f);
    }
}

static void test_impulse_has_flat_spectrum(void)
{
    q15_t re[FFT_Q15_COMPLEX_SIZE] = {0};
    q15_t im[FFT_Q15_COMPLEX_SIZE] = {0};
    q15_t specRe[FFT_Q15_SPECTRUM_BINS];
    q15_t specIm[FFT_Q15_SPECTRUM_BINS];
    q15_t mag[BIN_COUNT];

    re[0] = 16384;
    (void)fftQ15Butterflies(re, im);
    fftQ15BitReverse(re, im);
    (void)fftQ15RealSpectrum(re, im, specRe, specIm);
    (void)fftQ15Magnitude(specRe, specIm, mag);

    for (int k = 0; k < BIN_COUNT; k++) {
        TEST_ASSERT_INT16_WITHIN(2, 256, mag[k]);
    }
}

static void test_dc_lands_in_bin_zero(void)
{
    q15_t samples[FFT_Q15_SIZE];
    q15_t mag[BIN_COUNT];

    for (int n = 0; n < FFT_Q15_SIZE; n++) {
        samples[n] = 16384;
    }
    fixedSpectrum(samples, mag);

    TEST_ASSERT_EQUAL_INT(0, argmaxMagnitude(mag));
    TEST_ASSERT_TRUE(mag[0] > mag[1]);
    TEST_ASSERT_TRUE(mag[0] > 4000);
    TEST_ASSERT_TRUE(mag[2] < mag[0] / 10);
}

static void test_magnitude_saturation_flags_clip(void)
{
    q15_t re[FFT_Q15_SPECTRUM_BINS] = {0};
    q15_t im[FFT_Q15_SPECTRUM_BINS] = {0};
    q15_t mag[BIN_COUNT];

    re[0] = INT16_MAX;
    im[0] = INT16_MAX;
    re[1] = -32768;
    im[1] = -32768;

    const uint32_t clips = fftQ15Magnitude(re, im, mag);

    TEST_ASSERT_EQUAL_INT16(INT16_MAX, mag[0]);
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, mag[1]);
    TEST_ASSERT_EQUAL_UINT32(2, clips);
}

static void test_full_scale_dc_does_not_wrap(void)
{
    q15_t samples[FFT_Q15_SIZE];
    q15_t mag[BIN_COUNT];

    for (int n = 0; n < FFT_Q15_SIZE; n++) {
        samples[n] = INT16_MAX;
    }
    fixedSpectrum(samples, mag);

    TEST_ASSERT_TRUE(mag[0] > 10000);
    for (int k = 3; k < BIN_COUNT; k++) {
        TEST_ASSERT_TRUE(mag[k] < mag[0]);
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_zero_input_is_zero);
    RUN_TEST(test_window_sanity);
    RUN_TEST(test_sine_peak_matches_float_reference);
    RUN_TEST(test_impulse_has_flat_spectrum);
    RUN_TEST(test_dc_lands_in_bin_zero);
    RUN_TEST(test_magnitude_saturation_flags_clip);
    RUN_TEST(test_full_scale_dc_does_not_wrap);
    return UNITY_END();
}
