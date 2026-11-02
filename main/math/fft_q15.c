/*
 * 64-point real-input radix-2 FFT in Q15. See fft_q15.h for the staged API
 * and the scaling convention. The twiddle and Hanning tables are compile-time
 * constants generated from the radix-2 definition (no CMSIS or iNav source).
 */
#include "fft_q15.h"

#include "units.h"

static const q15_t s_hanning[FFT_Q15_SIZE] = {
         0,     81,    325,    728,   1286,   1995,   2847,   3833,
      4944,   6169,   7495,   8909,  10398,  11946,  13539,  15159,
     16792,  18421,  20029,  21601,  23122,  24575,  25947,  27224,
     28393,  29443,  30363,  31145,  31779,  32260,  32584,  32747,
     32747,  32584,  32260,  31779,  31145,  30363,  29443,  28393,
     27224,  25947,  24575,  23122,  21601,  20029,  18421,  16792,
     15159,  13539,  11946,  10398,   8909,   7495,   6169,   4944,
      3833,   2847,   1995,   1286,    728,    325,     81,      0,
};

static const q15_t s_twiddleRe[FFT_Q15_COMPLEX_SIZE / 2] = {
     32767,  32137,  30273,  27245,  23170,  18204,  12539,   6393,
         0,  -6393, -12539, -18204, -23170, -27245, -30273, -32137,
};

static const q15_t s_twiddleIm[FFT_Q15_COMPLEX_SIZE / 2] = {
         0,  -6393, -12539, -18204, -23170, -27245, -30273, -32137,
    -32767, -32137, -30273, -27245, -23170, -18204, -12539,  -6393,
};

static const q15_t s_splitRe[FFT_Q15_SPECTRUM_BINS] = {
     32767,  32609,  32137,  31356,  30273,  28898,  27245,  25329,
     23170,  20787,  18204,  15446,  12539,   9512,   6393,   3212,
         0,  -3212,  -6393,  -9512, -12539, -15446, -18204, -20787,
    -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
    -32767,
};

static const q15_t s_splitIm[FFT_Q15_SPECTRUM_BINS] = {
         0,  -3212,  -6393,  -9512, -12539, -15446, -18204, -20787,
    -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
    -32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329,
    -23170, -20787, -18204, -15446, -12539,  -9512,  -6393,  -3212,
         0,
};

static const uint8_t s_bitReverse[FFT_Q15_COMPLEX_SIZE] = {
     0, 16,  8, 24,  4, 20, 12, 28,  2, 18, 10, 26,  6, 22, 14, 30,
     1, 17,  9, 25,  5, 21, 13, 29,  3, 19, 11, 27,  7, 23, 15, 31,
};

static q15_t satQ15(int64_t value)
{
    if (value > INT16_MAX) {
        return INT16_MAX;
    }
    if (value < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)value;
}

static q15_t mulQ15(q15_t a, q15_t b)
{
    return satQ15(((int32_t)a * (int32_t)b + 0x4000) >> 15);
}

uint32_t fftQ15WindowPack(const q15_t samples[FFT_Q15_SIZE],
                          q15_t re[FFT_Q15_COMPLEX_SIZE],
                          q15_t im[FFT_Q15_COMPLEX_SIZE])
{
    for (uint8_t n = 0; n < FFT_Q15_COMPLEX_SIZE; n++) {
        re[n] = mulQ15(samples[2U * n], s_hanning[2U * n]);
        im[n] = mulQ15(samples[2U * n + 1U], s_hanning[2U * n + 1U]);
    }
    return 0;
}

uint32_t fftQ15WindowPackRing(const q15_t ring[FFT_Q15_SIZE], uint8_t start,
                              q15_t re[FFT_Q15_COMPLEX_SIZE],
                              q15_t im[FFT_Q15_COMPLEX_SIZE])
{
    for (uint8_t n = 0; n < FFT_Q15_COMPLEX_SIZE; n++) {
        const uint8_t even = (uint8_t)((start + 2U * n) % FFT_Q15_SIZE);
        const uint8_t odd = (uint8_t)((start + 2U * n + 1U) % FFT_Q15_SIZE);
        re[n] = mulQ15(ring[even], s_hanning[even]);
        im[n] = mulQ15(ring[odd], s_hanning[odd]);
    }
    return 0;
}

uint32_t fftQ15Butterflies(q15_t re[FFT_Q15_COMPLEX_SIZE],
                           q15_t im[FFT_Q15_COMPLEX_SIZE])
{
    uint32_t clips = 0;

    for (uint16_t len = FFT_Q15_COMPLEX_SIZE; len >= 2U; len >>= 1) {
        const uint16_t half = len >> 1;
        const uint16_t step = FFT_Q15_COMPLEX_SIZE / len;

        for (uint16_t start = 0; start < FFT_Q15_COMPLEX_SIZE; start += len) {
            for (uint16_t k = 0; k < half; k++) {
                const uint16_t i = start + k;
                const uint16_t j = i + half;

                const int32_t ur = re[i];
                const int32_t ui = im[i];
                const int32_t vr = re[j];
                const int32_t vi = im[j];

                re[i] = (q15_t)((ur + vr) >> 1);
                im[i] = (q15_t)((ui + vi) >> 1);

                const int32_t dr = ur - vr;
                const int32_t di = ui - vi;
                const int32_t wr = s_twiddleRe[k * step];
                const int32_t wi = s_twiddleIm[k * step];

                const int64_t tr = ((int64_t)dr * wr - (int64_t)di * wi + (1 << 15)) >> 16;
                const int64_t ti = ((int64_t)dr * wi + (int64_t)di * wr + (1 << 15)) >> 16;

                if (tr > INT16_MAX || tr < INT16_MIN || ti > INT16_MAX || ti < INT16_MIN) {
                    clips++;
                }
                re[j] = satQ15(tr);
                im[j] = satQ15(ti);
            }
        }
    }

    return clips;
}

void fftQ15BitReverse(q15_t re[FFT_Q15_COMPLEX_SIZE],
                      q15_t im[FFT_Q15_COMPLEX_SIZE])
{
    for (uint8_t i = 0; i < FFT_Q15_COMPLEX_SIZE; i++) {
        const uint8_t j = s_bitReverse[i];
        if (j > i) {
            const q15_t r = re[i];
            const q15_t m = im[i];
            re[i] = re[j];
            im[i] = im[j];
            re[j] = r;
            im[j] = m;
        }
    }
}

uint32_t fftQ15RealSpectrum(const q15_t zRe[FFT_Q15_COMPLEX_SIZE],
                            const q15_t zIm[FFT_Q15_COMPLEX_SIZE],
                            q15_t re[FFT_Q15_SPECTRUM_BINS],
                            q15_t im[FFT_Q15_SPECTRUM_BINS])
{
    uint32_t clips = 0;

    for (uint8_t k = 0; k < FFT_Q15_SPECTRUM_BINS; k++) {
        const uint8_t ka = (uint8_t)(k % FFT_Q15_COMPLEX_SIZE);
        const uint8_t kb = (uint8_t)((FFT_Q15_COMPLEX_SIZE - k) % FFT_Q15_COMPLEX_SIZE);

        const int32_t ar = ((int32_t)zRe[ka] + zRe[kb]) >> 1;
        const int32_t ai = ((int32_t)zIm[ka] - zIm[kb]) >> 1;
        const int32_t dr = (int32_t)zRe[ka] - zRe[kb];
        const int32_t di = (int32_t)zIm[ka] + zIm[kb];
        const int32_t br = di >> 1;
        const int32_t bi = (int32_t)satQ15(-(dr >> 1));
        const int32_t wr = s_splitRe[k];
        const int32_t wi = s_splitIm[k];

        const int32_t tr = mulQ15((q15_t)br, (q15_t)wr) - mulQ15((q15_t)bi, (q15_t)wi);
        const int32_t ti = mulQ15((q15_t)br, (q15_t)wi) + mulQ15((q15_t)bi, (q15_t)wr);
        const int32_t xr = (ar + tr) >> 1;
        const int32_t xi = (ai + ti) >> 1;

        if (xr > INT16_MAX || xr < INT16_MIN || xi > INT16_MAX || xi < INT16_MIN) {
            clips++;
        }
        re[k] = satQ15(xr);
        im[k] = satQ15(xi);
    }

    return clips;
}

uint32_t fftQ15Magnitude(const q15_t re[FFT_Q15_SPECTRUM_BINS],
                         const q15_t im[FFT_Q15_SPECTRUM_BINS],
                         q15_t mag[FFT_Q15_BIN_COUNT])
{
    uint32_t clips = 0;

    for (uint8_t k = 0; k < FFT_Q15_BIN_COUNT; k++) {
        const int64_t sq = (int64_t)re[k] * re[k] + (int64_t)im[k] * im[k];
        const int32_t m = sqrtI64(sq);

        if (m > INT16_MAX) {
            mag[k] = INT16_MAX;
            clips++;
        } else {
            mag[k] = (q15_t)m;
        }
    }

    return clips;
}
