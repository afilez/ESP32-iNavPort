/*
 * Dynamic gyro notch analysis. See gyro_analysis.h and
 * docs/fc/components/m5-gyro-analysis.md.
 *
 * The analysis state machine runs one FFT stage per call:
 *   CFFT -> bit reversal + real split -> magnitude/peaks -> PT1/retune/Hanning
 * One axis is completed every four calls, so all three axes are covered every
 * twelve gyro cycles. Notch biquads are transposed direct form II with Q30
 * coefficients and Q15 state.
 */
#include "gyro_analysis.h"

#include "platform.h"

#include <stddef.h>

#include "math/fft_q15.h"
#include "units.h"

#define GYRO_BIN_WIDTH_Q8 (GYRO_ANALYSIS_FFT_RATE_HZ * 4)

typedef struct {
    int32_t b0;
    int32_t b1;
    int32_t b2;
    int32_t a1;
    int32_t a2;
    int32_t s1;
    int32_t s2;
} gyroBiquadQ31_t;

static bool s_initialized;
static gyroNotchConfig_t s_cfg;
static uint16_t s_minHz;
static uint16_t s_maxHz;
static int32_t s_pt1AlphaQ15;

static q15_t s_buf[GYRO_ANALYSIS_AXIS_COUNT][GYRO_FFT_WINDOW_SIZE];
static uint8_t s_ringIdx[GYRO_ANALYSIS_AXIS_COUNT];
static uint8_t s_decim[GYRO_ANALYSIS_AXIS_COUNT];

static q15_t s_zRe[FFT_Q15_COMPLEX_SIZE];
static q15_t s_zIm[FFT_Q15_COMPLEX_SIZE];
static q15_t s_xRe[FFT_Q15_SPECTRUM_BINS];
static q15_t s_xIm[FFT_Q15_SPECTRUM_BINS];
static q15_t s_mag[FFT_Q15_BIN_COUNT];

static gyroPeak_t s_peaks[GYRO_ANALYSIS_AXIS_COUNT][GYRO_NOTCH_PEAK_COUNT];
static int32_t s_pt1Q8[GYRO_ANALYSIS_AXIS_COUNT][GYRO_NOTCH_PEAK_COUNT];
static uint16_t s_centreHz[GYRO_ANALYSIS_AXIS_COUNT][GYRO_NOTCH_PEAK_COUNT];
static int32_t s_appliedQ8[GYRO_ANALYSIS_AXIS_COUNT][GYRO_NOTCH_PEAK_COUNT];
static gyroBiquadQ31_t s_notch[GYRO_ANALYSIS_AXIS_COUNT][GYRO_NOTCH_PEAK_COUNT];

static uint8_t s_step;
static uint8_t s_axis;
static uint32_t s_errorCount;
static uint32_t s_clipCount;

static q15_t satQ15(int32_t value)
{
    if (value > INT16_MAX) {
        return INT16_MAX;
    }
    if (value < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)value;
}

static int32_t satI32(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static int32_t mulQ30Q15(int32_t coeff, int32_t value)
{
    return satI32(((int64_t)coeff * value + (1 << 29)) >> 30);
}

static void notchPassthrough(gyroBiquadQ31_t *f)
{
    f->b0 = Q30_ONE;
    f->b1 = 0;
    f->b2 = 0;
    f->a1 = 0;
    f->a2 = 0;
    f->s1 = 0;
    f->s2 = 0;
}

static void notchInit(gyroBiquadQ31_t *f, uint16_t centreHz, uint16_t notchQ)
{
    if (centreHz == 0 || centreHz >= (GYRO_ANALYSIS_SAMPLE_RATE_HZ / 2U)) {
        notchPassthrough(f);
        return;
    }

    const rad_t omega = (rad_t)(((int64_t)centreHz * RAD_2PI) / GYRO_ANALYSIS_SAMPLE_RATE_HZ);
    q15_t sn;
    q15_t cs;
    radSinCos(omega, &sn, &cs);

    const int32_t alphaQ15 = ((int32_t)sn * 50) / (int32_t)notchQ;
    const int64_t a0Q30 = Q30_ONE + ((int64_t)alphaQ15 << 15);

    f->b0 = satI32(((int64_t)Q30_ONE << 30) / a0Q30);
    f->b1 = satI32(((-2LL * cs) << 45) / a0Q30);
    f->b2 = f->b0;
    f->a1 = f->b1;
    f->a2 = satI32((((int64_t)Q30_ONE - ((int64_t)alphaQ15 << 15)) << 30) / a0Q30);
    f->s1 = 0;
    f->s2 = 0;
}

static q15_t notchApply(gyroBiquadQ31_t *f, q15_t x)
{
    const int32_t y = satI32(mulQ30Q15(f->b0, x) + f->s1);
    const int32_t s1 = satI32(mulQ30Q15(f->b1, x) - mulQ30Q15(f->a1, y) + f->s2);
    const int32_t s2 = satI32(mulQ30Q15(f->b2, x) - mulQ30Q15(f->a2, y));

    f->s1 = s1;
    f->s2 = s2;
    return satQ15(y);
}

static q15_t dpsToQ15(int16_t dps, bool *clipped)
{
    int32_t value = dps;

    if (value > GYRO_RATE_Q15_SCALE) {
        value = GYRO_RATE_Q15_SCALE;
        *clipped = true;
    } else if (value < -GYRO_RATE_Q15_SCALE) {
        value = -GYRO_RATE_Q15_SCALE;
        *clipped = true;
    }

    return satQ15((value * 32768) / GYRO_RATE_Q15_SCALE);
}

static int16_t q15ToDps(q15_t q)
{
    const int32_t scaled = (int32_t)q * GYRO_RATE_Q15_SCALE;
    const int32_t rounded = (scaled >= 0) ? (scaled + 16384) : (scaled - 16384);
    return (int16_t)(rounded / 32768);
}

static int32_t computePt1Alpha(void)
{
    const int32_t dtQ16 = (int32_t)(((int64_t)GYRO_ANALYSIS_UPDATE_CYCLES << 16) /
                                    GYRO_ANALYSIS_SAMPLE_RATE_HZ);
    const int32_t rcQ16 = (int32_t)(((int64_t)1 << 32) /
                                    ((int64_t)RAD_2PI * GYRO_NOTCH_SMOOTH_HZ));

    return (int32_t)(((int64_t)dtQ16 << 15) / (dtQ16 + rcQ16));
}

static void applyWindowPack(uint8_t axis)
{
    (void)fftQ15WindowPackRing(s_buf[axis], s_ringIdx[axis], s_zRe, s_zIm);
}

static bool peakInRange(uint8_t bin)
{
    const int32_t binHzNumerator = (int32_t)bin * GYRO_ANALYSIS_FFT_RATE_HZ;
    const int32_t minNumerator = (int32_t)s_minHz * GYRO_FFT_WINDOW_SIZE;
    const int32_t maxNumerator = (int32_t)s_maxHz * GYRO_FFT_WINDOW_SIZE;

    return binHzNumerator >= minNumerator && binHzNumerator <= maxNumerator;
}

static void detectPeaks(void)
{
    gyroPeak_t found[GYRO_NOTCH_PEAK_COUNT];
    const uint8_t keep = s_cfg.peakCount;

    for (uint8_t i = 0; i < GYRO_NOTCH_PEAK_COUNT; i++) {
        found[i].bin = 0;
        found[i].value = 0;
    }

    q15_t maxMag = 0;
    for (uint8_t bin = 1; bin < (FFT_Q15_BIN_COUNT - 1); bin++) {
        if (s_mag[bin] > maxMag) {
            maxMag = s_mag[bin];
        }
    }
    const q15_t floorMag = (q15_t)(maxMag / 16);

    for (uint8_t bin = 1; bin < (FFT_Q15_BIN_COUNT - 1); bin++) {
        if (s_mag[bin] <= s_mag[bin - 1] || s_mag[bin] < s_mag[bin + 1]) {
            continue;
        }
        if (s_mag[bin] < floorMag || !peakInRange(bin)) {
            continue;
        }

        for (uint8_t p = 0; p < keep; p++) {
            if (s_mag[bin] > found[p].value) {
                for (uint8_t k = (uint8_t)(GYRO_NOTCH_PEAK_COUNT - 1); k > p; k--) {
                    found[k] = found[k - 1];
                }
                found[p].bin = bin;
                found[p].value = s_mag[bin];
                break;
            }
        }
    }

    for (uint8_t i = keep; i < GYRO_NOTCH_PEAK_COUNT; i++) {
        found[i].bin = 0;
        found[i].value = 0;
    }

    for (uint8_t p = (uint8_t)(keep - 1U); p > 0; p--) {
        for (uint8_t k = 0; k < p; k++) {
            if (found[k].bin > found[k + 1].bin && found[k + 1].bin != 0) {
                const gyroPeak_t swap = found[k];
                found[k] = found[k + 1];
                found[k + 1] = swap;
            }
        }
    }

    for (uint8_t i = 0; i < GYRO_NOTCH_PEAK_COUNT; i++) {
        s_peaks[s_axis][i] = found[i];
    }
}

static int32_t clampI32(int32_t value, int32_t lo, int32_t hi)
{
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}

static int32_t interpolatePeakQ8(uint8_t bin)
{
    const int32_t y0 = s_mag[bin - 1];
    const int32_t y1 = s_mag[bin];
    const int32_t y2 = s_mag[bin + 1];
    const int32_t den = 2 * (y0 - 2 * y1 + y2);
    int32_t offsetQ16 = 0;

    if (den != 0) {
        offsetQ16 = (int32_t)((((int64_t)(y0 - y2)) << 16) / den);
        offsetQ16 = clampI32(offsetQ16, -32768, 32768);
    }

    return ((int32_t)bin << 8) + (offsetQ16 >> 8);
}

static void updateNotches(void)
{
    const int32_t minQ8 = (int32_t)s_minHz << 8;
    const int32_t maxQ8 = (int32_t)s_maxHz << 8;
    const uint8_t keep = s_cfg.peakCount;

    for (uint8_t i = 0; i < GYRO_NOTCH_PEAK_COUNT; i++) {
        const uint8_t bin = s_peaks[s_axis][i].bin;

        if (i >= keep || bin == 0) {
            s_centreHz[s_axis][i] = 0;
            continue;
        }

        const int32_t binQ8 = interpolatePeakQ8(bin);
        int32_t freqQ8 = (int32_t)(((int64_t)binQ8 * GYRO_BIN_WIDTH_Q8) >> 8);
        freqQ8 = clampI32(freqQ8, minQ8, maxQ8);

        int32_t state = s_pt1Q8[s_axis][i];
        state += (int32_t)(((int64_t)s_pt1AlphaQ15 * (freqQ8 - state)) >> 15);
        s_pt1Q8[s_axis][i] = state;
        s_centreHz[s_axis][i] = (uint16_t)((state + 128) >> 8);

        const int32_t applied = s_appliedQ8[s_axis][i];
        if (applied < 0 || (state - applied) > (int32_t)GYRO_BIN_WIDTH_Q8 ||
                (applied - state) > (int32_t)GYRO_BIN_WIDTH_Q8) {
            uint16_t centreHz = (uint16_t)((state + 128) >> 8);
            if (centreHz == 0) {
                centreHz = 1;
            }
            notchInit(&s_notch[s_axis][i], centreHz, s_cfg.notchQ);
            s_appliedQ8[s_axis][i] = state;
        }
    }
}

bool gyroAnalysisInit(void)
{
    s_initialized = false;
    s_cfg.enabled = false;
    s_cfg.is3d = false;
    s_cfg.minHz = 20;
    s_cfg.maxHz = GYRO_ANALYSIS_MAX_HZ;
    s_cfg.notchQ = 300;
    s_cfg.peakCount = GYRO_NOTCH_PEAK_COUNT;
    gyroAnalysisReset();
    s_initialized = true;
    return true;
}

void gyroAnalysisReset(void)
{
    for (uint8_t axis = 0; axis < GYRO_ANALYSIS_AXIS_COUNT; axis++) {
        s_ringIdx[axis] = 0;
        s_decim[axis] = 0;
        for (uint8_t n = 0; n < GYRO_FFT_WINDOW_SIZE; n++) {
            s_buf[axis][n] = 0;
        }
        for (uint8_t i = 0; i < GYRO_NOTCH_PEAK_COUNT; i++) {
            s_peaks[axis][i].bin = 0;
            s_peaks[axis][i].value = 0;
            s_pt1Q8[axis][i] = 0;
            s_centreHz[axis][i] = 0;
            s_appliedQ8[axis][i] = -1;
            notchPassthrough(&s_notch[axis][i]);
        }
    }

    for (uint8_t n = 0; n < FFT_Q15_COMPLEX_SIZE; n++) {
        s_zRe[n] = 0;
        s_zIm[n] = 0;
    }
    for (uint8_t n = 0; n < FFT_Q15_SPECTRUM_BINS; n++) {
        s_xRe[n] = 0;
        s_xIm[n] = 0;
    }
    for (uint8_t n = 0; n < FFT_Q15_BIN_COUNT; n++) {
        s_mag[n] = 0;
    }

    s_minHz = s_cfg.minHz;
    s_maxHz = (s_cfg.maxHz > GYRO_ANALYSIS_MAX_HZ) ? GYRO_ANALYSIS_MAX_HZ : s_cfg.maxHz;
    s_pt1AlphaQ15 = computePt1Alpha();
    s_step = 0;
    s_axis = 0;
    s_errorCount = 0;
    s_clipCount = 0;

    applyWindowPack(0);
}

bool gyroAnalysisConfigure(const gyroNotchConfig_t *cfg)
{
    if (!s_initialized || cfg == NULL) {
        s_errorCount++;
        return false;
    }
    if (cfg->peakCount == 0 || cfg->peakCount > GYRO_NOTCH_PEAK_COUNT) {
        s_errorCount++;
        return false;
    }
    if (cfg->minHz >= cfg->maxHz) {
        s_errorCount++;
        return false;
    }

    s_cfg = *cfg;
    if (s_cfg.notchQ < 100) {
        s_cfg.notchQ = 100;
        s_errorCount++;
    } else if (s_cfg.notchQ > 1000) {
        s_cfg.notchQ = 1000;
        s_errorCount++;
    }

    s_minHz = s_cfg.minHz;
    s_maxHz = (s_cfg.maxHz > GYRO_ANALYSIS_MAX_HZ) ? GYRO_ANALYSIS_MAX_HZ : s_cfg.maxHz;
    return true;
}

void gyroAnalysisPush(uint8_t axis, q15_t rateDps)
{
    if (!s_initialized) {
        s_errorCount++;
        return;
    }
    if (axis >= GYRO_ANALYSIS_AXIS_COUNT) {
        s_errorCount++;
        return;
    }

    bool clipped = false;
    const q15_t sample = dpsToQ15(rateDps, &clipped);
    if (clipped) {
        s_clipCount++;
    }

    if (s_decim[axis] == 0) {
        s_buf[axis][s_ringIdx[axis]] = sample;
        s_ringIdx[axis] = (uint8_t)((s_ringIdx[axis] + 1U) % GYRO_FFT_WINDOW_SIZE);
    }
    s_decim[axis] = (uint8_t)((s_decim[axis] + 1U) % GYRO_ANALYSIS_DECIMATION);
}

FC_HOT_CODE void gyroAnalysisStep(void)
{
    if (!s_initialized) {
        s_errorCount++;
        return;
    }
    if (!s_cfg.enabled) {
        return;
    }

    switch (s_step) {
    case GYRO_STEP_CFFT:
        s_clipCount += fftQ15Butterflies(s_zRe, s_zIm);
        break;
    case GYRO_STEP_BITREVERSAL_RFFT:
        fftQ15BitReverse(s_zRe, s_zIm);
        s_clipCount += fftQ15RealSpectrum(s_zRe, s_zIm, s_xRe, s_xIm);
        break;
    case GYRO_STEP_MAGNITUDE_PEAKS:
        s_clipCount += fftQ15Magnitude(s_xRe, s_xIm, s_mag);
        detectPeaks();
        break;
    case GYRO_STEP_UPDATE_NOTCH_HANNING:
        updateNotches();
        s_axis = (uint8_t)((s_axis + 1U) % GYRO_ANALYSIS_AXIS_COUNT);
        applyWindowPack(s_axis);
        break;
    default:
        break;
    }

    s_step = (uint8_t)((s_step + 1U) % GYRO_STEP_COUNT);
}

bool gyroAnalysisGetPeaks(uint8_t axis, gyroPeak_t out[GYRO_NOTCH_PEAK_COUNT])
{
    if (!s_initialized || axis >= GYRO_ANALYSIS_AXIS_COUNT || out == NULL) {
        s_errorCount++;
        return false;
    }

    for (uint8_t i = 0; i < GYRO_NOTCH_PEAK_COUNT; i++) {
        out[i] = s_peaks[axis][i];
    }
    return true;
}

bool gyroAnalysisGetCentres(uint8_t axis, uint16_t outHz[GYRO_NOTCH_PEAK_COUNT])
{
    if (!s_initialized || axis >= GYRO_ANALYSIS_AXIS_COUNT || outHz == NULL) {
        s_errorCount++;
        return false;
    }

    for (uint8_t i = 0; i < GYRO_NOTCH_PEAK_COUNT; i++) {
        outHz[i] = s_centreHz[axis][i];
    }
    return true;
}

q15_t gyroAnalysisApply(uint8_t axis, q15_t rateDps)
{
    if (!s_initialized) {
        s_errorCount++;
        return rateDps;
    }
    if (axis >= GYRO_ANALYSIS_AXIS_COUNT) {
        s_errorCount++;
        return rateDps;
    }
    if (!s_cfg.enabled) {
        return rateDps;
    }

    bool clipped = false;
    q15_t value = dpsToQ15(rateDps, &clipped);
    if (clipped) {
        s_clipCount++;
    }

    for (uint8_t i = 0; i < GYRO_NOTCH_PEAK_COUNT; i++) {
        value = notchApply(&s_notch[axis][i], value);
    }

    return q15ToDps(value);
}

uint32_t gyroAnalysisErrorCount(void)
{
    return s_errorCount;
}

uint32_t gyroAnalysisClipCount(void)
{
    return s_clipCount;
}
