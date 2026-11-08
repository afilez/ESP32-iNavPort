/*
 * S3 numerical benchmark.
 *
 * Mirrors bench/f1_bench (same out-of-line call pattern, same empty-loop
 * baseline subtraction) so the fixed-point columns are directly comparable
 * with the C6 F1b record. Adds a float column and a two-core column:
 *
 *   - fixed: q15/q16/q30 primitives from main/math/fixed.c
 *   - float: the same operations through the S3 single-precision FPU
 *   - dual:  single-core 2N vs pinned two-core N+N, plus cross-core ping-pong
 *
 * Everything is measured with esp_cpu_get_cycle_count() on one core; the
 * dual-core wall clock uses esp_timer_get_time() because the two cores do not
 * share a cycle counter.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_cpu.h"
#include "esp_timer.h"
#include "fft_q15.h"
#include "fixed.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static volatile uint32_t s_sink;
static volatile int s_start;
static volatile uint32_t s_ping;
static volatile uint32_t s_pong;
static volatile int s_pongStop;

static uint32_t cycles_baseline(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    uint32_t acc = 0;

    for (int i = 0; i < n; i++) {
        acc += (uint32_t)i;
    }
    s_sink = acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q15_mul(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int16_t a = INT16_MIN + 17;
    q15_t acc = 0;

    for (int i = 0; i < n; i++) {
        a = (int16_t)(a + 37);
        acc = q15Mul(a, (q15_t)-1234);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q15_mac(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int16_t a = INT16_MIN + 17;
    q15_t acc = 0;

    for (int i = 0; i < n; i++) {
        a = (int16_t)(a + 37);
        acc = q15Mac(acc, a, (q15_t)1234);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q30_mul(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t a = INT32_MIN + 17;
    q30_t acc = 0;

    for (int i = 0; i < n; i++) {
        a += 7919;
        acc = q30Mul(a, 123456789);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q16_mul(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t a = INT32_MIN + 17;
    q16_t acc = 0;

    for (int i = 0; i < n; i++) {
        a += 7919;
        acc = q16Mul(a, 123456);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q15_div(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int16_t a = INT16_MIN + 17;
    q15_t acc = 0;

    for (int i = 0; i < n; i++) {
        a = (int16_t)(a + 37);
        acc = q15Div(a, (q15_t)1234);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q16_div(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t a = INT32_MIN + 17;
    q16_t acc = 0;

    for (int i = 0; i < n; i++) {
        a += 7919;
        acc = q16Div(a, 123456);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q15_sqrt(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    q15_t acc = 0;

    for (int i = 0; i < n; i++) {
        acc = q15Sqrt((q15_t)(1 + (i & 0x7FFE)));
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q30_sqrt(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t acc = 0;
    uint64_t sq = (uint64_t)1 << 58;

    for (int i = 0; i < n; i++) {
        sq += (uint64_t)0x1F3A5C7E9ULL;
        if (sq >= ((uint64_t)1 << 62)) {
            sq = ((uint64_t)1 << 58) + 12345;
        }
        acc = q30SqrtFromSq(sq);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_atan2(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int16_t a = INT16_MIN + 17;
    int32_t acc = 0;

    for (int i = 0; i < n; i++) {
        a = (int16_t)(a + 37);
        acc = radAtan2(a, (q15_t)(a >> 1));
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_sincos(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t ang = -RAD_PI;
    q15_t s = 0;
    q15_t c = 0;

    for (int i = 0; i < n; i++) {
        ang += 137;
        if (ang >= RAD_PI) {
            ang = -RAD_PI;
        }
        radSinCos(ang, &s, &c);
    }
    s_sink = (uint32_t)s + (uint32_t)c;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_normalize(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    q30_t w = 900000000, x = -400000000, y = 200000000, z = 100000000;

    for (int i = 0; i < n; i++) {
        w += 1000;
        if (w > Q30_ONE) {
            w = 900000000;
        }
        q30Normalize(&w, &x, &y, &z);
    }
    s_sink = (uint32_t)w;
    return esp_cpu_get_cycle_count() - c0;
}

/* Float counterparts, out of line so the call overhead is comparable. */
static float __attribute__((noinline)) f32_mul(float a, float b)
{
    return a * b;
}

static float __attribute__((noinline)) f32_mac(float acc, float a, float b)
{
    return acc + a * b;
}

static float __attribute__((noinline)) f32_div(float a, float b)
{
    return a / b;
}

static float __attribute__((noinline)) f32_sqrt(float a)
{
    return sqrtf(a);
}

static float __attribute__((noinline)) f32_atan2(float y, float x)
{
    return atan2f(y, x);
}

static void __attribute__((noinline)) f32_sincos(float a, float *s, float *c)
{
    *s = sinf(a);
    *c = cosf(a);
}

static void __attribute__((noinline)) f32_normalize(float *w, float *x,
                                                    float *y, float *z)
{
    float n = 1.0f / sqrtf((*w) * (*w) + (*x) * (*x) + (*y) * (*y) + (*z) * (*z));

    *w *= n;
    *x *= n;
    *y *= n;
    *z *= n;
}

static uint32_t cycles_f32_mul(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    volatile float a = 1.0f;
    float acc = 1.0f;

    for (int i = 0; i < n; i++) {
        a = 1.0f + (float)(i & 0xFF) * 1e-6f;
        acc = f32_mul(a, 0.999999f);
    }
    s_sink = (uint32_t)(int32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_f32_mac(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    volatile float a = 1.0f;
    float acc = 1.0f;

    for (int i = 0; i < n; i++) {
        a = 1.0f + (float)(i & 0xFF) * 1e-6f;
        acc = f32_mac(acc, a, 0.999999f);
    }
    s_sink = (uint32_t)(int32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_f32_div(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    volatile float a = 1.0f;
    float acc = 1.0f;

    for (int i = 0; i < n; i++) {
        a = 1.0f + (float)(i & 0xFF) * 1e-6f;
        acc = f32_div(a, 1.0001f);
    }
    s_sink = (uint32_t)(int32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_f32_sqrt(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    float acc = 0;

    for (int i = 0; i < n; i++) {
        acc = f32_sqrt(1.0f + (float)(i & 0x7FFE));
    }
    s_sink = (uint32_t)(int32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_f32_atan2(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    volatile float a = -1.0f;
    float acc = 0;

    for (int i = 0; i < n; i++) {
        a = -1.0f + (float)(i & 0xFF) * (2.0f / 255.0f);
        acc = f32_atan2(a, 0.5f);
    }
    s_sink = (uint32_t)(int32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_f32_sincos(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    float ang = -3.14159265f;
    float s = 0;
    float c = 0;

    for (int i = 0; i < n; i++) {
        ang += 0.001f;
        if (ang >= 3.14159265f) {
            ang = -3.14159265f;
        }
        f32_sincos(ang, &s, &c);
    }
    s_sink = (uint32_t)(int32_t)(s + c);
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_f32_normalize(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    float w = 0.9f, x = -0.4f, y = 0.2f, z = 0.1f;

    for (int i = 0; i < n; i++) {
        w += 0.001f;
        if (w > 1.0f) {
            w = 0.9f;
        }
        f32_normalize(&w, &x, &y, &z);
    }
    s_sink = (uint32_t)(int32_t)w;
    return esp_cpu_get_cycle_count() - c0;
}

static volatile float s_divisor = 1.0001f;

static uint32_t cycles_f32_div_var(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    volatile float a = 1.0f;
    float d = s_divisor;
    float acc = 1.0f;

    for (int i = 0; i < n; i++) {
        a = 1.0f + (float)(i & 0xFF) * 1e-6f;
        acc = f32_div(a, d);
    }
    s_sink = (uint32_t)(int32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

/*
 * One flight-controller step: quaternion integration, normalisation, three
 * rate PID axes and a nine-channel mixer. Both variants perform the same
 * arithmetic so the cycle counts are directly comparable.
 */
static uint32_t cycles_fc_float(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    volatile float gx = 0.01f, gy = -0.02f, gz = 0.03f;
    float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
    float i0 = 0.0f, i1 = 0.0f, i2 = 0.0f;
    float l0 = 0.0f, l1 = 0.0f, l2 = 0.0f;
    float out[9];

    for (int k = 0; k < n; k++) {
        float a = gx, b = gy, c = gz;
        float d0 = 0.5f * (-q1 * a - q2 * b - q3 * c) * 0.001f;
        float d1 = 0.5f * (q0 * a + q2 * c - q3 * b) * 0.001f;
        float d2 = 0.5f * (q0 * b - q1 * c + q3 * a) * 0.001f;
        float d3 = 0.5f * (q0 * c + q1 * b - q2 * a) * 0.001f;

        q0 += d0;
        q1 += d1;
        q2 += d2;
        q3 += d3;
        f32_normalize(&q0, &q1, &q2, &q3);

        float e0 = -a, e1 = -b, e2 = -c;

        i0 += e0 * 0.01f;
        i1 += e1 * 0.01f;
        i2 += e2 * 0.01f;

        float p0 = e0 + i0 + (e0 - l0) * 0.1f;
        float p1 = e1 + i1 + (e1 - l1) * 0.1f;
        float p2 = e2 + i2 + (e2 - l2) * 0.1f;

        l0 = e0;
        l1 = e1;
        l2 = e2;
        for (int ch = 0; ch < 9; ch++) {
            out[ch] = p0 * 0.1f + p1 * 0.2f + p2 * 0.3f;
        }
    }
    s_sink = (uint32_t)(int32_t)(out[0] + q0);
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_fc_fixed(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    volatile int16_t gx = 328, gy = -655, gz = 983;
    q30_t q0 = Q30_ONE, q1 = 0, q2 = 0, q3 = 0;
    q15_t i0 = 0, i1 = 0, i2 = 0;
    q15_t l0 = 0, l1 = 0, l2 = 0;
    q15_t out[9];

    for (int k = 0; k < n; k++) {
        q15_t a = gx, b = gy, c = gz;
        q30_t d0 = q30MulQ15(q30MulQ15(-q1, a) - q30MulQ15(q2, b) -
                                 q30MulQ15(q3, c),
                             (q15_t)33);
        q30_t d1 = q30MulQ15(q30MulQ15(q0, a) + q30MulQ15(q2, c) -
                                 q30MulQ15(q3, b),
                             (q15_t)33);
        q30_t d2 = q30MulQ15(q30MulQ15(q0, b) - q30MulQ15(q1, c) +
                                 q30MulQ15(q3, a),
                             (q15_t)33);
        q30_t d3 = q30MulQ15(q30MulQ15(q0, c) + q30MulQ15(q1, b) -
                                 q30MulQ15(q2, a),
                             (q15_t)33);

        q0 += d0;
        q1 += d1;
        q2 += d2;
        q3 += d3;
        q30Normalize(&q0, &q1, &q2, &q3);

        q15_t e0 = -a, e1 = -b, e2 = -c;

        i0 = (q15_t)(i0 + q15Mul(e0, (q15_t)328));
        i1 = (q15_t)(i1 + q15Mul(e1, (q15_t)328));
        i2 = (q15_t)(i2 + q15Mul(e2, (q15_t)328));

        q15_t p0 = (q15_t)(e0 + i0 + q15Mul((q15_t)(e0 - l0), (q15_t)3277));
        q15_t p1 = (q15_t)(e1 + i1 + q15Mul((q15_t)(e1 - l1), (q15_t)3277));
        q15_t p2 = (q15_t)(e2 + i2 + q15Mul((q15_t)(e2 - l2), (q15_t)3277));

        l0 = e0;
        l1 = e1;
        l2 = e2;
        for (int ch = 0; ch < 9; ch++) {
            out[ch] = (q15_t)(q15Mul(p0, (q15_t)3277) +
                              q15Mul(p1, (q15_t)6554) +
                              q15Mul(p2, (q15_t)9830));
        }
    }
    s_sink = (uint32_t)(out[0] + q0);
    return esp_cpu_get_cycle_count() - c0;
}

#define FFT_F32_SIZE 64
#define FFT_F32_CN 32
#define FFT_F32_BINS 33

static float s_fftWin[FFT_F32_SIZE];
static float s_fftTwRe[FFT_F32_CN / 2];
static float s_fftTwIm[FFT_F32_CN / 2];
static float s_fftSplitRe[FFT_F32_BINS];
static float s_fftSplitIm[FFT_F32_BINS];
static uint8_t s_fftBitRev[FFT_F32_CN];
static float s_fftSamples[FFT_F32_SIZE];
static q15_t s_fftQ15Samples[FFT_Q15_SIZE];
static q15_t s_fftQ15SeedRe[FFT_Q15_COMPLEX_SIZE];
static q15_t s_fftQ15SeedIm[FFT_Q15_COMPLEX_SIZE];
static float s_fftSeedRe[FFT_F32_CN];
static float s_fftSeedIm[FFT_F32_CN];

static void fftF32Init(void)
{
    const float pi = 3.14159265358979f;

    for (int n = 0; n < FFT_F32_SIZE; n++) {
        s_fftWin[n] =
            0.5f - 0.5f * cosf(2.0f * pi * (float)n / (float)FFT_F32_SIZE);
        s_fftSamples[n] =
            sinf(2.0f * pi * 4.0f * (float)n / (float)FFT_F32_SIZE);
        s_fftQ15Samples[n] = (q15_t)(s_fftSamples[n] * 16000.0f);
    }
    for (int k = 0; k < FFT_F32_CN / 2; k++) {
        s_fftTwRe[k] = cosf(2.0f * pi * (float)k / (float)FFT_F32_CN);
        s_fftTwIm[k] = -sinf(2.0f * pi * (float)k / (float)FFT_F32_CN);
    }
    for (int k = 0; k < FFT_F32_BINS; k++) {
        s_fftSplitRe[k] = cosf(2.0f * pi * (float)k / (float)FFT_F32_SIZE);
        s_fftSplitIm[k] = -sinf(2.0f * pi * (float)k / (float)FFT_F32_SIZE);
    }
    for (int i = 0; i < FFT_F32_CN; i++) {
        uint8_t r = 0;

        for (int b = 0; b < 5; b++) {
            r = (uint8_t)((r << 1) | ((i >> b) & 1));
        }
        s_fftBitRev[i] = r;
    }
    for (int i = 0; i < FFT_F32_CN; i++) {
        s_fftSeedRe[i] = (float)i * 0.001f;
        s_fftSeedIm[i] = -(float)i * 0.0005f;
        s_fftQ15SeedRe[i] = (q15_t)(1000 + i * 37);
        s_fftQ15SeedIm[i] = (q15_t)(-800 + i * 23);
    }
}

static void fftF32Butterflies(float *re, float *im)
{
    for (int len = FFT_F32_CN; len >= 2; len >>= 1) {
        const int half = len >> 1;
        const int step = FFT_F32_CN / len;

        for (int start = 0; start < FFT_F32_CN; start += len) {
            for (int k = 0; k < half; k++) {
                const int i = start + k;
                const int j = i + half;
                const float ur = re[i], ui = im[i];
                const float vr = re[j], vi = im[j];
                const float wr = s_fftTwRe[k * step];
                const float wi = s_fftTwIm[k * step];

                re[i] = 0.5f * (ur + vr);
                im[i] = 0.5f * (ui + vi);
                const float dr = ur - vr;
                const float di = ui - vi;
                re[j] = dr * wr - di * wi;
                im[j] = dr * wi + di * wr;
            }
        }
    }
}

static void fftF32BitReverse(float *re, float *im)
{
    for (int i = 0; i < FFT_F32_CN; i++) {
        const int j = s_fftBitRev[i];

        if (j > i) {
            const float r = re[i], m = im[i];

            re[i] = re[j];
            im[i] = im[j];
            re[j] = r;
            im[j] = m;
        }
    }
}

static void fftF32RealSpectrum(const float *zRe, const float *zIm, float *re,
                               float *im)
{
    for (int k = 0; k < FFT_F32_BINS; k++) {
        const int ka = k % FFT_F32_CN;
        const int kb = (FFT_F32_CN - k) % FFT_F32_CN;
        const float ar = 0.5f * (zRe[ka] + zRe[kb]);
        const float ai = 0.5f * (zIm[ka] - zIm[kb]);
        const float dr = zRe[ka] - zRe[kb];
        const float di = zIm[ka] + zIm[kb];
        const float br = 0.5f * di;
        const float bi = -0.5f * dr;
        const float tr = br * s_fftSplitRe[k] - bi * s_fftSplitIm[k];
        const float ti = br * s_fftSplitIm[k] + bi * s_fftSplitRe[k];

        re[k] = 0.5f * (ar + tr);
        im[k] = 0.5f * (ai + ti);
    }
}

static void fftF32Full(const float *samples, float *mag)
{
    float re[FFT_F32_CN], im[FFT_F32_CN];
    float sre[FFT_F32_BINS], sim[FFT_F32_BINS];

    for (int n = 0; n < FFT_F32_CN; n++) {
        re[n] = s_fftWin[2 * n] * samples[2 * n];
        im[n] = s_fftWin[2 * n + 1] * samples[2 * n + 1];
    }
    fftF32Butterflies(re, im);
    fftF32BitReverse(re, im);
    fftF32RealSpectrum(re, im, sre, sim);
    for (int k = 0; k < FFT_Q15_BIN_COUNT; k++) {
        mag[k] = sqrtf(sre[k] * sre[k] + sim[k] * sim[k]);
    }
}

static uint32_t cycles_fft_q15_butterflies(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    uint32_t clips = 0;
    q15_t re[FFT_Q15_COMPLEX_SIZE], im[FFT_Q15_COMPLEX_SIZE];

    for (int k = 0; k < n; k++) {
        memcpy(re, s_fftQ15SeedRe, sizeof(re));
        memcpy(im, s_fftQ15SeedIm, sizeof(im));
        clips += fftQ15Butterflies(re, im);
    }
    s_sink = (uint32_t)re[0] + clips;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_fft_q15_full(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    uint32_t clips = 0;
    q15_t re[FFT_Q15_COMPLEX_SIZE], im[FFT_Q15_COMPLEX_SIZE];
    q15_t sre[FFT_Q15_SPECTRUM_BINS], sim[FFT_Q15_SPECTRUM_BINS];
    q15_t mag[FFT_Q15_BIN_COUNT];

    for (int k = 0; k < n; k++) {
        clips += fftQ15WindowPack(s_fftQ15Samples, re, im);
        clips += fftQ15Butterflies(re, im);
        fftQ15BitReverse(re, im);
        clips += fftQ15RealSpectrum(re, im, sre, sim);
        clips += fftQ15Magnitude(sre, sim, mag);
    }
    s_sink = (uint32_t)mag[0] + clips;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_fft_f32_butterflies(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    float re[FFT_F32_CN], im[FFT_F32_CN];

    for (int k = 0; k < n; k++) {
        memcpy(re, s_fftSeedRe, sizeof(re));
        memcpy(im, s_fftSeedIm, sizeof(im));
        fftF32Butterflies(re, im);
    }
    s_sink = (uint32_t)(int32_t)(re[0] + im[0]);
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_fft_f32_full(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    float mag[FFT_Q15_BIN_COUNT];

    for (int k = 0; k < n; k++) {
        fftF32Full(s_fftSamples, mag);
    }
    s_sink = (uint32_t)(int32_t)mag[0];
    return esp_cpu_get_cycle_count() - c0;
}

static void report(const char *name, uint32_t total, uint32_t base, int n,
                   uint32_t mhz)
{
    int32_t per = (int32_t)((total - base) / (uint32_t)n);
    /* 1 cycle = 1000/mhz ns */
    int32_t ns = (int32_t)((int64_t)per * 1000 / (int64_t)mhz);

    printf("%-18s %6ld cycles  %5ld ns\n", name, (long)per, (long)ns);
}

static uint32_t measure_mhz(void)
{
    uint64_t t0 = esp_timer_get_time();
    uint32_t c0 = esp_cpu_get_cycle_count();

    while (esp_timer_get_time() - t0 < 20000) {
    }

    uint32_t c1 = esp_cpu_get_cycle_count();
    uint64_t t1 = esp_timer_get_time();

    return (uint32_t)(((uint64_t)(c1 - c0)) / (t1 - t0));
}

typedef struct {
    int n;
    int use_float;
    volatile int done;
    uint64_t us;
} benchJob_t;

static void benchWorker(void *arg)
{
    benchJob_t *job = (benchJob_t *)arg;

    while (!s_start) {
        vTaskDelay(1);
    }

    uint64_t t0 = esp_timer_get_time();

    if (job->use_float) {
        volatile float a = 1.0f;
        float acc = 1.0f;

        for (int i = 0; i < job->n; i++) {
            a = 1.0f + (float)(i & 0xFF) * 1e-6f;
            acc = f32_mac(acc, a, 0.999999f);
        }
        s_sink = (uint32_t)(int32_t)acc;
    } else {
        volatile int16_t a = 1;
        q15_t acc = 0;

        for (int i = 0; i < job->n; i++) {
            a = (int16_t)(a + 37);
            acc = q15Mac(acc, a, (q15_t)1234);
        }
        s_sink = (uint32_t)acc;
    }

    job->us = esp_timer_get_time() - t0;
    job->done = 1;
    vTaskDelete(NULL);
}

static uint64_t run_single(int n, int use_float)
{
    benchJob_t job = { .n = n, .use_float = use_float, .done = 0, .us = 0 };

    s_start = 0;
    if (xTaskCreatePinnedToCore(benchWorker, "bench0", 4096, &job, 5, NULL, 0) !=
        pdPASS) {
        return 0;
    }
    s_start = 1;
    while (!job.done) {
        vTaskDelay(1);
    }
    return job.us;
}

static uint64_t run_dual(int n_each, int use_float)
{
    benchJob_t a = { .n = n_each, .use_float = use_float, .done = 0, .us = 0 };
    benchJob_t b = { .n = n_each, .use_float = use_float, .done = 0, .us = 0 };

    s_start = 0;
    if (xTaskCreatePinnedToCore(benchWorker, "bench0", 4096, &a, 5, NULL, 0) !=
        pdPASS) {
        return 0;
    }
    if (xTaskCreatePinnedToCore(benchWorker, "bench1", 4096, &b, 5, NULL, 1) !=
        pdPASS) {
        return 0;
    }
    s_start = 1;
    while (!a.done || !b.done) {
        vTaskDelay(1);
    }
    return a.us > b.us ? a.us : b.us;
}

static void pongWorker(void *arg)
{
    uint32_t last = 0;

    (void)arg;
    while (!s_pongStop) {
        while (s_ping == last && !s_pongStop) {
            __asm__ __volatile__("" ::: "memory");
        }
        if (s_pongStop) {
            break;
        }
        last = s_ping;
        s_pong = last;
    }
    vTaskDelete(NULL);
}

static uint32_t ipc_roundtrip_ns(uint32_t rounds)
{
    uint64_t t0;
    uint64_t t1;

    s_ping = 0;
    s_pong = 0;
    s_pongStop = 0;
    if (xTaskCreatePinnedToCore(pongWorker, "pong", 4096, NULL, 6, NULL, 1) !=
        pdPASS) {
        return 0;
    }
    vTaskDelay(10);

    t0 = esp_timer_get_time();
    for (uint32_t i = 1; i <= rounds; i++) {
        s_ping = i;
        while (s_pong != i) {
            __asm__ __volatile__("" ::: "memory");
        }
    }
    t1 = esp_timer_get_time();

    s_pongStop = 1;
    vTaskDelay(2);
    return (uint32_t)((t1 - t0) * 1000ULL / rounds);
}

void app_main(void)
{
    const int n_fast = 200000;
    const int n_slow = 20000;
    const int n_dual = 2000000;
    fftF32Init();
    uint32_t mhz = measure_mhz();
    uint32_t b_fast = cycles_baseline(n_fast);
    uint32_t b_slow = cycles_baseline(n_slow);

    printf("\nS3 numerical benchmark (%lu MHz, two cores)\n",
           (unsigned long)mhz);
    printf("lifecycle: flash 4 MB, PSRAM 2 MB, console USB Serial/JTAG\n");

    for (int round = 0; round < 3; round++) {
        uint64_t single_f;
        uint64_t dual_f;
        uint64_t single_q;
        uint64_t dual_q;
        uint32_t ipc;

        printf("--- round %d ---\n", round + 1);
        report("q15Mul", cycles_q15_mul(n_fast), b_fast, n_fast, mhz);
        report("q15Mac", cycles_q15_mac(n_fast), b_fast, n_fast, mhz);
        report("q30Mul", cycles_q30_mul(n_fast), b_fast, n_fast, mhz);
        report("q16Mul", cycles_q16_mul(n_fast), b_fast, n_fast, mhz);
        report("q15Div", cycles_q15_div(n_fast), b_fast, n_fast, mhz);
        report("q16Div", cycles_q16_div(n_fast), b_fast, n_fast, mhz);
        report("q15Sqrt", cycles_q15_sqrt(n_slow), b_slow, n_slow, mhz);
        report("q30SqrtFromSq", cycles_q30_sqrt(n_slow), b_slow, n_slow, mhz);
        report("radAtan2", cycles_atan2(n_slow), b_slow, n_slow, mhz);
        report("radSinCos", cycles_sincos(n_slow), b_slow, n_slow, mhz);
        report("q30Normalize", cycles_normalize(n_slow), b_slow, n_slow, mhz);

        report("f32Mul", cycles_f32_mul(n_fast), b_fast, n_fast, mhz);
        report("f32Mac", cycles_f32_mac(n_fast), b_fast, n_fast, mhz);
        report("f32Div", cycles_f32_div(n_fast), b_fast, n_fast, mhz);
        report("f32DivVar", cycles_f32_div_var(n_fast), b_fast, n_fast, mhz);
        report("f32Sqrt", cycles_f32_sqrt(n_slow), b_slow, n_slow, mhz);
        report("f32Atan2", cycles_f32_atan2(n_slow), b_slow, n_slow, mhz);
        report("f32SinCos", cycles_f32_sincos(n_slow), b_slow, n_slow, mhz);
        report("f32Normalize", cycles_f32_normalize(n_slow), b_slow, n_slow,
               mhz);
        report("fcFloatStep", cycles_fc_float(n_slow), b_slow, n_slow, mhz);
        report("fcFixedStep", cycles_fc_fixed(n_slow), b_slow, n_slow, mhz);
        report("fftQ15Butter", cycles_fft_q15_butterflies(n_slow), b_slow,
               n_slow, mhz);
        report("fftQ15Full", cycles_fft_q15_full(n_slow), b_slow, n_slow, mhz);
        report("fftF32Butter", cycles_fft_f32_butterflies(n_slow), b_slow,
               n_slow, mhz);
        report("fftF32Full", cycles_fft_f32_full(n_slow), b_slow, n_slow, mhz);

        single_f = run_single(n_dual * 2, 1);
        dual_f = run_dual(n_dual, 1);
        single_q = run_single(n_dual * 2, 0);
        dual_q = run_dual(n_dual, 0);
        ipc = ipc_roundtrip_ns(100000);

        printf("dual f32 mac: single 2N %llu us, dual N+N %llu us, speedup %.2f\n",
               (unsigned long long)single_f, (unsigned long long)dual_f,
               dual_f ? (double)single_f / (double)dual_f : 0.0);
        printf("dual q15 mac: single 2N %llu us, dual N+N %llu us, speedup %.2f\n",
               (unsigned long long)single_q, (unsigned long long)dual_q,
               dual_q ? (double)single_q / (double)dual_q : 0.0);
        printf("ipc ping-pong: %lu ns/round\n", (unsigned long)ipc);
        printf("bench done\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
