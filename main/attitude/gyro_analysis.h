/*
 * Dynamic gyro notch analysis: 64-point FFT peak detection, PT1 smoothing and
 * three notch biquads per axis. Contract: docs/fc/components/m5-gyro-analysis.md.
 *
 * Input rates are signed dps (int16), converted to Q15 with
 * GYRO_RATE_Q15_SCALE as full scale. The analysis runs one FFT stage per
 * gyroAnalysisStep() call, so one axis is analysed every four gyro cycles and
 * three axes every twelve. The notch biquads run on every Apply call.
 *
 * No heap, no float, no clock: the caller supplies the cadence through
 * Push/Step. GYRO_ANALYSIS_SAMPLE_RATE_HZ is the design point used for the
 * FFT bin width, the PT1 timer and the notch coefficient computation; a
 * caller pushing at a different rate must override it at build time.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"

#define GYRO_FFT_WINDOW_SIZE      64
#define GYRO_FFT_BIN_COUNT        32
#define GYRO_NOTCH_PEAK_COUNT     3
#define GYRO_ANALYSIS_AXIS_COUNT  3
#define GYRO_RATE_Q15_SCALE       2000

#ifndef GYRO_ANALYSIS_SAMPLE_RATE_HZ
#define GYRO_ANALYSIS_SAMPLE_RATE_HZ 2000U
#endif

#define GYRO_ANALYSIS_DECIMATION  2U
#define GYRO_ANALYSIS_FFT_RATE_HZ (GYRO_ANALYSIS_SAMPLE_RATE_HZ / GYRO_ANALYSIS_DECIMATION)
#define GYRO_ANALYSIS_MAX_HZ      (GYRO_ANALYSIS_FFT_RATE_HZ / 2U)
#define GYRO_NOTCH_SMOOTH_HZ      25U
#define GYRO_ANALYSIS_UPDATE_CYCLES 12U

typedef enum {
    GYRO_STEP_CFFT = 0,
    GYRO_STEP_BITREVERSAL_RFFT,
    GYRO_STEP_MAGNITUDE_PEAKS,
    GYRO_STEP_UPDATE_NOTCH_HANNING,
    GYRO_STEP_COUNT
} gyroStep_e;

typedef struct {
    uint8_t bin;
    q15_t value;
} gyroPeak_t;

typedef struct {
    bool enabled;
    bool is3d;
    uint16_t minHz;
    uint16_t maxHz;
    uint16_t notchQ;
    uint8_t peakCount;
} gyroNotchConfig_t;

bool gyroAnalysisInit(void);
void gyroAnalysisReset(void);
bool gyroAnalysisConfigure(const gyroNotchConfig_t *cfg);
void gyroAnalysisPush(uint8_t axis, q15_t rateDps);
void gyroAnalysisStep(void);
bool gyroAnalysisGetPeaks(uint8_t axis, gyroPeak_t out[GYRO_NOTCH_PEAK_COUNT]);
bool gyroAnalysisGetCentres(uint8_t axis, uint16_t outHz[GYRO_NOTCH_PEAK_COUNT]);
q15_t gyroAnalysisApply(uint8_t axis, q15_t rateDps);
uint32_t gyroAnalysisErrorCount(void);
uint32_t gyroAnalysisClipCount(void);
