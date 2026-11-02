/*
 * M5b - dynamic gyro notch analysis tests.
 *
 * Covers the state machine, three-axis sequencing, peak frequencies, PT1
 * smoothing, notch attenuation, error/clip counters and a host benchmark.
 * Floating point is used only for synthetic tones and the double reference.
 */
#include "unity.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "fft_q15.h"
#include "gyro_analysis.h"

#define FS        ((double)GYRO_ANALYSIS_SAMPLE_RATE_HZ)
#define BIN_HZ    ((double)GYRO_ANALYSIS_FFT_RATE_HZ / (double)GYRO_FFT_WINDOW_SIZE)
#define PI_D      3.14159265358979323846
#define TONE_AMP  1500.0
#define MEAS_AMP  1800.0

void setUp(void)
{
}

void tearDown(void)
{
}

static void configure(bool enabled, uint8_t peakCount, uint16_t notchQ)
{
    gyroNotchConfig_t cfg;

    cfg.enabled = enabled;
    cfg.is3d = false;
    cfg.minHz = 20;
    cfg.maxHz = GYRO_ANALYSIS_MAX_HZ;
    cfg.notchQ = notchQ;
    cfg.peakCount = peakCount;

    TEST_ASSERT_TRUE(gyroAnalysisConfigure(&cfg));
}

static q15_t toneDps(double hz, int n, double amplitude)
{
    return (q15_t)lround(amplitude * sin(2.0 * PI_D * hz * (double)n / FS));
}

static void runTones(double f0, double f1, double f2, int cycles)
{
    for (int c = 0; c < cycles; c++) {
        gyroAnalysisPush(0, toneDps(f0, c, TONE_AMP));
        gyroAnalysisPush(1, toneDps(f1, c, TONE_AMP));
        gyroAnalysisPush(2, toneDps(f2, c, TONE_AMP));
        gyroAnalysisStep();
    }
}

static void runSingleTone(double hz, int cycles, double amplitude)
{
    for (int c = 0; c < cycles; c++) {
        gyroAnalysisPush(0, toneDps(hz, c, amplitude));
        gyroAnalysisPush(1, 0);
        gyroAnalysisPush(2, 0);
        gyroAnalysisStep();
    }
}

static double rmsDps(const int16_t *values, int count)
{
    double sum = 0.0;

    for (int i = 0; i < count; i++) {
        sum += (double)values[i] * (double)values[i];
    }
    return sqrt(sum / (double)count);
}

static void test_push_and_step_before_init_count_error(void)
{
    gyroPeak_t peaks[GYRO_NOTCH_PEAK_COUNT];

    gyroAnalysisPush(0, 100);
    gyroAnalysisStep();
    TEST_ASSERT_EQUAL_UINT32(2, gyroAnalysisErrorCount());
    TEST_ASSERT_FALSE(gyroAnalysisGetPeaks(0, peaks));
    TEST_ASSERT_EQUAL_UINT32(3, gyroAnalysisErrorCount());
}

static void test_config_validation_and_q_clamp(void)
{
    gyroNotchConfig_t cfg;

    TEST_ASSERT_TRUE(gyroAnalysisInit());

    TEST_ASSERT_FALSE(gyroAnalysisConfigure(NULL));

    cfg.enabled = true;
    cfg.is3d = false;
    cfg.minHz = 20;
    cfg.maxHz = GYRO_ANALYSIS_MAX_HZ;
    cfg.notchQ = 300;
    cfg.peakCount = 0;
    TEST_ASSERT_FALSE(gyroAnalysisConfigure(&cfg));

    cfg.peakCount = GYRO_NOTCH_PEAK_COUNT + 1;
    TEST_ASSERT_FALSE(gyroAnalysisConfigure(&cfg));

    cfg.peakCount = 1;
    cfg.minHz = 400;
    cfg.maxHz = 100;
    TEST_ASSERT_FALSE(gyroAnalysisConfigure(&cfg));

    cfg.minHz = 20;
    cfg.maxHz = GYRO_ANALYSIS_MAX_HZ;
    cfg.notchQ = 50;
    TEST_ASSERT_TRUE(gyroAnalysisConfigure(&cfg));
    cfg.notchQ = 5000;
    TEST_ASSERT_TRUE(gyroAnalysisConfigure(&cfg));

    TEST_ASSERT_EQUAL_UINT32(6, gyroAnalysisErrorCount());

    gyroPeak_t peaks[GYRO_NOTCH_PEAK_COUNT];
    uint16_t centres[GYRO_NOTCH_PEAK_COUNT];
    TEST_ASSERT_FALSE(gyroAnalysisGetPeaks(0, NULL));
    TEST_ASSERT_FALSE(gyroAnalysisGetCentres(0, NULL));
    TEST_ASSERT_FALSE(gyroAnalysisGetPeaks(GYRO_ANALYSIS_AXIS_COUNT, peaks));
    TEST_ASSERT_FALSE(gyroAnalysisGetCentres(GYRO_ANALYSIS_AXIS_COUNT, centres));
}

static void test_disabled_apply_is_passthrough(void)
{
    static const int16_t inputs[] = { 0, 1, -1, 1500, -1999, 2000, -2000 };

    TEST_ASSERT_TRUE(gyroAnalysisInit());
    configure(false, 1, 300);

    for (size_t i = 0; i < sizeof(inputs) / sizeof(inputs[0]); i++) {
        TEST_ASSERT_EQUAL_INT16(inputs[i], gyroAnalysisApply(0, inputs[i]));
    }
}

static void test_three_axes_detect_their_tone(void)
{
    static const double tones[GYRO_ANALYSIS_AXIS_COUNT] = { 250.0, 375.0, 125.0 };
    static const int expected[GYRO_ANALYSIS_AXIS_COUNT] = { 16, 24, 8 };

    TEST_ASSERT_TRUE(gyroAnalysisInit());
    configure(true, 1, 100);
    runTones(tones[0], tones[1], tones[2], 1500);

    for (uint8_t axis = 0; axis < GYRO_ANALYSIS_AXIS_COUNT; axis++) {
        gyroPeak_t peaks[GYRO_NOTCH_PEAK_COUNT];
        uint16_t centres[GYRO_NOTCH_PEAK_COUNT];

        TEST_ASSERT_TRUE(gyroAnalysisGetPeaks(axis, peaks));
        TEST_ASSERT_TRUE(gyroAnalysisGetCentres(axis, centres));
        TEST_ASSERT_INT_WITHIN(1, expected[axis], (int)peaks[0].bin);
        TEST_ASSERT_TRUE(peaks[0].value > 1000);
        TEST_ASSERT_EQUAL_UINT8(0, peaks[1].bin);
        TEST_ASSERT_UINT16_WITHIN((uint16_t)BIN_HZ, (uint16_t)lround(tones[axis]), centres[0]);
    }
}

static void test_notch_attenuates_detected_tone(void)
{
    int16_t input[1000];
    int16_t output[1000];

    TEST_ASSERT_TRUE(gyroAnalysisInit());
    configure(true, 1, 100);

    for (int c = 0; c < 5000; c++) {
        gyroAnalysisPush(0, toneDps(250.0, c, MEAS_AMP));
        gyroAnalysisPush(1, 0);
        gyroAnalysisPush(2, 0);
        gyroAnalysisStep();
    }

    for (int n = 0; n < 1000; n++) {
        input[n] = toneDps(250.0, n, MEAS_AMP);
        output[n] = gyroAnalysisApply(0, input[n]);
    }

    const double attenuation = 20.0 * log10(rmsDps(input, 1000) / rmsDps(output, 1000));
    TEST_ASSERT_TRUE(attenuation >= 12.0);
}

static void test_pt1_centre_step_does_not_overshoot(void)
{
    enum { MAX_SAMPLES = 512 };
    uint16_t history[MAX_SAMPLES];
    int count = 0;
    uint16_t previous = 0;
    double target = 125.0;

    TEST_ASSERT_TRUE(gyroAnalysisInit());
    configure(true, 1, 100);

    for (int c = 0; c < 5000; c++) {
        if (c == 1500) {
            target = 375.0;
        }
        gyroAnalysisPush(0, toneDps(target, c, TONE_AMP));
        gyroAnalysisPush(1, 0);
        gyroAnalysisPush(2, 0);
        gyroAnalysisStep();

        if (c > 1500) {
            uint16_t centres[GYRO_NOTCH_PEAK_COUNT];
            TEST_ASSERT_TRUE(gyroAnalysisGetCentres(0, centres));
            if (centres[0] != previous) {
                TEST_ASSERT_TRUE(count < MAX_SAMPLES);
                history[count++] = centres[0];
                previous = centres[0];
            }
        }
    }

    TEST_ASSERT_TRUE(count >= 5);
    for (int i = 0; i < count; i++) {
        TEST_ASSERT_TRUE(history[i] <= 377);
        if (i > 0) {
            TEST_ASSERT_TRUE((int)history[i] + 2 >= (int)history[i - 1]);
        }
    }
    TEST_ASSERT_UINT16_WITHIN((uint16_t)BIN_HZ, 375, history[count - 1]);
}

static void test_invalid_axis_clipping_and_reset(void)
{
    gyroPeak_t peaks[GYRO_NOTCH_PEAK_COUNT];

    TEST_ASSERT_TRUE(gyroAnalysisInit());
    configure(true, 1, 100);

    gyroAnalysisPush(GYRO_ANALYSIS_AXIS_COUNT, 0);
    TEST_ASSERT_EQUAL_UINT32(1, gyroAnalysisErrorCount());

    gyroAnalysisPush(0, GYRO_RATE_Q15_SCALE + 1000);
    TEST_ASSERT_EQUAL_UINT32(1, gyroAnalysisClipCount());

    TEST_ASSERT_EQUAL_INT16(1234, gyroAnalysisApply(GYRO_ANALYSIS_AXIS_COUNT, 1234));
    TEST_ASSERT_EQUAL_UINT32(2, gyroAnalysisErrorCount());

    TEST_ASSERT_FALSE(gyroAnalysisGetPeaks(GYRO_ANALYSIS_AXIS_COUNT, peaks));
    TEST_ASSERT_EQUAL_UINT32(3, gyroAnalysisErrorCount());

    gyroAnalysisReset();
    TEST_ASSERT_EQUAL_UINT32(0, gyroAnalysisErrorCount());
    TEST_ASSERT_EQUAL_UINT32(0, gyroAnalysisClipCount());
}

static void test_apply_stays_bounded_at_notch_q_max(void)
{
    TEST_ASSERT_TRUE(gyroAnalysisInit());
    configure(true, 1, 1000);

    for (int c = 0; c < 3000; c++) {
        gyroAnalysisPush(0, toneDps(437.5, c, 2000.0));
        gyroAnalysisPush(1, 0);
        gyroAnalysisPush(2, 0);
        gyroAnalysisStep();
    }

    int16_t input[4000];
    int16_t output[4000];
    for (int n = 0; n < 4000; n++) {
        input[n] = toneDps(437.5, n, 2000.0);
        output[n] = gyroAnalysisApply(0, input[n]);
        TEST_ASSERT_TRUE(output[n] >= -GYRO_RATE_Q15_SCALE);
        TEST_ASSERT_TRUE(output[n] <= GYRO_RATE_Q15_SCALE);
    }
    TEST_ASSERT_TRUE(rmsDps(output, 4000) < rmsDps(input, 4000));
}

static uint64_t nowNs(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint64_t medianNs(uint64_t *values, int count)
{
    for (int i = 1; i < count; i++) {
        const uint64_t key = values[i];
        int j = i - 1;
        while (j >= 0 && values[j] > key) {
            values[j + 1] = values[j];
            j--;
        }
        values[j + 1] = key;
    }
    return values[count / 2];
}

static void fftPipeline(const q15_t samples[FFT_Q15_SIZE], q15_t mag[FFT_Q15_BIN_COUNT])
{
    q15_t re[FFT_Q15_COMPLEX_SIZE];
    q15_t im[FFT_Q15_COMPLEX_SIZE];
    q15_t specRe[FFT_Q15_SPECTRUM_BINS];
    q15_t specIm[FFT_Q15_SPECTRUM_BINS];

    (void)fftQ15WindowPack(samples, re, im);
    (void)fftQ15Butterflies(re, im);
    fftQ15BitReverse(re, im);
    (void)fftQ15RealSpectrum(re, im, specRe, specIm);
    (void)fftQ15Magnitude(specRe, specIm, mag);
}

static void test_host_benchmark_and_operation_counts(void)
{
    enum { ROUNDS = 51, FFT_BATCH = 32, APPLY_BATCH = 256 };
    static uint64_t fftTimes[ROUNDS];
    static uint64_t applyTimes[ROUNDS];
    q15_t samples[FFT_Q15_SIZE];
    q15_t mag[FFT_Q15_BIN_COUNT];
    volatile int32_t checksum = 0;

    for (int n = 0; n < FFT_Q15_SIZE; n++) {
        samples[n] = (q15_t)lround(16000.0 * sin(2.0 * PI_D * 16.0 * (double)n / 64.0));
    }

    for (int round = 0; round < ROUNDS; round++) {
        const uint64_t start = nowNs();
        for (int i = 0; i < FFT_BATCH; i++) {
            fftPipeline(samples, mag);
            checksum += mag[16];
        }
        fftTimes[round] = (nowNs() - start) / FFT_BATCH;
    }
    TEST_ASSERT_TRUE(mag[16] > mag[15] && mag[16] > mag[17]);

    TEST_ASSERT_TRUE(gyroAnalysisInit());
    configure(true, 1, 300);
    for (int c = 0; c < 3000; c++) {
        gyroAnalysisPush(0, toneDps(250.0, c, MEAS_AMP));
        gyroAnalysisPush(1, 0);
        gyroAnalysisPush(2, 0);
        gyroAnalysisStep();
    }

    for (int round = 0; round < ROUNDS; round++) {
        const uint64_t start = nowNs();
        for (int i = 0; i < APPLY_BATCH; i++) {
            const q15_t x = toneDps(250.0, i, MEAS_AMP);
            checksum += gyroAnalysisApply(0, x);
            checksum += gyroAnalysisApply(1, x);
            checksum += gyroAnalysisApply(2, x);
        }
        applyTimes[round] = (nowNs() - start) / APPLY_BATCH;
    }

    const uint64_t fftMedian = medianNs(fftTimes, ROUNDS);
    const uint64_t applyMedian = medianNs(applyTimes, ROUNDS);
    const double fftUs = (double)fftMedian / 1000.0;
    const double applyUs = (double)applyMedian / 1000.0;
    const double fftCyclesLow = 516.0 * 2.0 + 480.0 + 32.0 * 20.0;
    const double fftCyclesHigh = fftCyclesLow * 2.0;
    const double applyCyclesLow = 45.0 * 2.0 + 36.0;
    const double applyCyclesHigh = applyCyclesLow * 2.0;

    printf("\nM5 host benchmark (clock_gettime CLOCK_MONOTONIC, median of %d rounds)\n", ROUNDS);
    printf("  64-point real FFT (window+80 butterflies+split+magnitude): %.3f us\n", fftUs);
    printf("  9-biquad apply (3 axes x 3 notches) per sample:            %.3f us\n", applyUs);
    printf("  operation counts: 80 butterflies, 320 butterfly Q15 multiplies,\n");
    printf("                    132 split multiplies, 64 window multiplies, 32 sqrt\n");
    printf("  C6 @160 MHz extrapolation (NOT measured, 1-2 cycles/MAC, 20 cycles/sqrt):\n");
    printf("                    FFT %.0f-%.0f us; 9-biquad apply %.2f-%.2f us\n",
           fftCyclesLow / 160.0, fftCyclesHigh / 160.0,
           applyCyclesLow / 160.0, applyCyclesHigh / 160.0);
    printf("  V1-7b single-stage <= 20 us and gyro-cycle <= 3%%: HIL PENDING\n");

    TEST_ASSERT_TRUE(checksum != 0);
    TEST_ASSERT_TRUE(fftUs > 0.0);
    TEST_ASSERT_TRUE(applyUs > 0.0);
}

static void test_single_tone_keeps_one_stable_slot(void)
{
    gyroPeak_t peaks[GYRO_NOTCH_PEAK_COUNT];
    uint16_t centres[GYRO_NOTCH_PEAK_COUNT];

    TEST_ASSERT_TRUE(gyroAnalysisInit());
    configure(true, GYRO_NOTCH_PEAK_COUNT, 100);
    runSingleTone(250.0, 4096, TONE_AMP);

    TEST_ASSERT_TRUE(gyroAnalysisGetPeaks(0, peaks));
    TEST_ASSERT_TRUE(gyroAnalysisGetCentres(0, centres));
    TEST_ASSERT_INT_WITHIN(1, 16, (int)peaks[0].bin);
    TEST_ASSERT_EQUAL_UINT8(0, peaks[1].bin);
    TEST_ASSERT_EQUAL_UINT8(0, peaks[2].bin);
    TEST_ASSERT_UINT16_WITHIN((uint16_t)BIN_HZ, 250, centres[0]);

    for (int block = 0; block < 4; block++) {
        uint8_t previousBin = peaks[0].bin;
        uint16_t previousCentre = centres[0];

        runSingleTone(250.0, 128, TONE_AMP);
        TEST_ASSERT_TRUE(gyroAnalysisGetPeaks(0, peaks));
        TEST_ASSERT_TRUE(gyroAnalysisGetCentres(0, centres));
        TEST_ASSERT_EQUAL_UINT8(previousBin, peaks[0].bin);
        TEST_ASSERT_UINT16_WITHIN((uint16_t)BIN_HZ, previousCentre, centres[0]);
        TEST_ASSERT_EQUAL_UINT8(0, peaks[1].bin);
    }
}

static void test_low_amplitude_spur_is_ignored(void)
{
    gyroPeak_t peaks[GYRO_NOTCH_PEAK_COUNT];

    TEST_ASSERT_TRUE(gyroAnalysisInit());
    configure(true, GYRO_NOTCH_PEAK_COUNT, 100);
    for (int c = 0; c < 1500; c++) {
        gyroAnalysisPush(0, (q15_t)(toneDps(250.0, c, TONE_AMP) +
                                    toneDps(437.5, c, 1.0)));
        gyroAnalysisPush(1, 0);
        gyroAnalysisPush(2, 0);
        gyroAnalysisStep();
    }

    TEST_ASSERT_TRUE(gyroAnalysisGetPeaks(0, peaks));
    TEST_ASSERT_INT_WITHIN(1, 16, (int)peaks[0].bin);
    TEST_ASSERT_EQUAL_UINT8(0, peaks[1].bin);
    TEST_ASSERT_EQUAL_UINT8(0, peaks[2].bin);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_push_and_step_before_init_count_error);
    RUN_TEST(test_config_validation_and_q_clamp);
    RUN_TEST(test_disabled_apply_is_passthrough);
    RUN_TEST(test_three_axes_detect_their_tone);
    RUN_TEST(test_notch_attenuates_detected_tone);
    RUN_TEST(test_pt1_centre_step_does_not_overshoot);
    RUN_TEST(test_invalid_axis_clipping_and_reset);
    RUN_TEST(test_apply_stays_bounded_at_notch_q_max);
    RUN_TEST(test_single_tone_keeps_one_stable_slot);
    RUN_TEST(test_low_amplitude_spur_is_ignored);
    RUN_TEST(test_host_benchmark_and_operation_counts);
    return UNITY_END();
}
