# M5 — Gyro Filtering and Dynamic Notch

Status: draft for approval
Layer: L2
Milestone: V1
Depends on: F1 (fixed-point primitives), H3 (monotonic time), C1 (parameters)

## 0. Provenance

| Public symbol | iNav reference (path:line) | Difference |
|---|---|---|
| `gyroAnalysisState_t` | `inav-6.0/src/main/flight/gyroanalyse.h:30` | `reshape`: float buffers become `q15_t`/`q31_t`; same field intent |
| `gyroPeak_t` | `inav-6.0/src/main/flight/gyroanalyse.h:58` | `rename`: `peak_t` -> `gyroPeak_t`, `float value` -> `q15_t` |
| `GYRO_FFT_WINDOW_SIZE` | `inav-6.0/src/main/flight/gyroanalyse.h:32` | `rename`: `FFT_WINDOW_SIZE`, same value 64 |
| `GYRO_NOTCH_PEAK_COUNT` | `inav-6.0/src/main/flight/dynamic_gyro_notch.h:36` | `rename`: `DYN_NOTCH_PEAK_COUNT`, same value 3 |
| `gyroAnalysisPush` | `inav-6.0/src/main/flight/gyroanalyse.c:104` | `rename`: `gyroDataAnalysePush`, same push-one-sample semantics |
| `gyroAnalysisStep` | `inav-6.0/src/main/flight/gyroanalyse.c:114` | `rename`: `gyroDataAnalyse`, one step per gyro cycle |
| `gyroAnalysisInit` | `inav-6.0/src/main/flight/gyroanalyse.c:72` | `rename`: `gyroDataAnalyseStateInit` |
| `gyroNotchConfig_t` | `inav-6.0/src/main/fc/settings.yaml:272` | `reshape`: `dynamic_gyro_notch_*` settings collected into one struct |
| `biquadFilter_t` | `inav-6.0/src/main/common/filter.h:43` | `reshape`: coefficients `q31_t` instead of `float` |
| `pt1Filter_t` | `inav-6.0/src/main/common/filter.h:24` | `same` shape, `q15_t` state |
| 64-point Q15 radix-2 FFT | — | `CUSTOM`; `D19`: iNav uses CMSIS-DSP float, which has no C6 counterpart |
| 32-entry Q15 twiddle table | — | `CUSTOM`; `D19`, generated at compile time |

The FFT is independently implemented from the radix-2 definition. No iNav or
CMSIS source is copied (iNav is GPL, this repository is MIT).

## 1. Purpose

Remove narrow-band gyro noise before attitude estimation. A 64-point Q15 FFT
finds up to three peaks per axis; a bank of three notch biquads per axis is
retuned from those peaks. The chain runs one stage per gyro cycle so no single
cycle carries the whole transform.

## 2. Responsibilities

- Accept one gyro sample per axis from the caller.
- Downsample by two into a 64-point circular buffer.
- Execute exactly one FFT stage per call to `gyroAnalysisStep()`.
- Detect the three largest local maxima per axis and sort them by bin.
- Smooth the peak frequencies with a PT1 filter at 25 Hz.
- Retune the three notch biquads of the analysed axis.
- Apply the three notch biquads in series to the incoming rate.
- Expose peaks, centre frequencies and error counters.
- Never allocate, never call `printf`, never use float.

## 3. Interface

Header: `main/attitude/gyro_analysis.h`

```c
#define GYRO_FFT_WINDOW_SIZE      64
#define GYRO_FFT_BIN_COUNT        32
#define GYRO_NOTCH_PEAK_COUNT     3
#define GYRO_ANALYSIS_AXIS_COUNT  3
#define GYRO_RATE_Q15_SCALE       2000   /* full scale, dps */

typedef enum {
    GYRO_STEP_CFFT = 0,
    GYRO_STEP_BITREVERSAL_RFFT,
    GYRO_STEP_MAGNITUDE_PEAKS,
    GYRO_STEP_UPDATE_NOTCH_HANNING,
    GYRO_STEP_COUNT
} gyroStep_e;

typedef struct {
    uint8_t bin;      /* 0..31, 0 means no peak */
    q15_t   value;    /* magnitude, Q15 normalized */
} gyroPeak_t;

typedef struct {
    bool     enabled;
    bool     is3d;      /* reserved, see §9 */
    uint16_t minHz;
    uint16_t maxHz;
    uint16_t notchQ;    /* Q * 100, 100..1000 */
    uint8_t  peakCount; /* 1..3 */
} gyroNotchConfig_t;

bool gyroAnalysisInit(void);
void gyroAnalysisReset(void);
bool gyroAnalysisConfigure(const gyroNotchConfig_t *cfg);
void gyroAnalysisPush(uint8_t axis, q15_t rateDps);
void gyroAnalysisStep(void);
bool gyroAnalysisGetPeaks(uint8_t axis, gyroPeak_t out[GYRO_NOTCH_PEAK_COUNT]);
q15_t gyroAnalysisApply(uint8_t axis, q15_t rateDps);
uint32_t gyroAnalysisErrorCount(void);
uint32_t gyroAnalysisClipCount(void);
```

Sample scale: `q15 = rateDps * 32768 / GYRO_RATE_Q15_SCALE`, saturating.
Axis order is roll, pitch, yaw, matching `02-coordinate-and-units.md`.

### 3.1 Numeric ranges

| Field | Min | Max | Unit | Resolution |
|---|---|---|---|---|
| `rateDps` | -2000 | +2000 | dps | 1 |
| `GYRO_FFT_WINDOW_SIZE` | 64 | 64 | samples | fixed |
| `GYRO_FFT_BIN_COUNT` | 32 | 32 | bins | fixed |
| bin width at 1 kHz sampling | 15.625 | 15.625 | Hz | fixed |
| `minHz` | 20 | 500 | Hz | 1 |
| `maxHz` | 40 | 1000 | Hz | 1 |
| `notchQ` | 100 | 1000 | 0.01 | 10 |
| `peakCount` | 1 | 3 | peaks | 1 |
| `bin` | 0 | 31 | bin | 1 |
| `value` | 0 | 32767 | Q15 | 1 |
| `axis` | 0 | 2 | index | 1 |

Sampling rate is supplied by the caller through the push cadence; the module
does not read a clock. At 500 Hz gyro with a downsampling factor of two, one
full window spans 64 ms.

## 4. Behaviour

1. `gyroAnalysisPush` stores the sample for one axis and returns. It does no
   arithmetic beyond the Q15 saturation.
2. Every second push per axis writes the sample into the circular buffer and
   advances the index.
3. `gyroAnalysisStep` executes one stage:
   - `GYRO_STEP_CFFT`: 64-point radix-2 butterflies on the windowed buffer.
   - `GYRO_STEP_BITREVERSAL_RFFT`: bit reversal and the real-FFT post stage.
   - `GYRO_STEP_MAGNITUDE_PEAKS`: magnitudes, local maxima, keep three,
     sort ascending by bin.
   - `GYRO_STEP_UPDATE_NOTCH_HANNING`: parabola interpolation, PT1 smoothing
     at 25 Hz, notch retune, and the Hanning window for the next axis.
4. The stage counter advances modulo four. The analysed axis advances after
   every fourth step, so three axes are covered every twelve gyro cycles.
5. A peak is a bin strictly greater than its two neighbours. A peak below
   `minHz` or above `maxHz` is discarded.
6. Notch coefficients are recomputed only when the smoothed centre frequency
   moves by more than one bin; otherwise the previous coefficients are kept.
7. `gyroAnalysisApply` runs the three notch biquads of one axis in series.
   With the module disabled or unconfigured it returns the input unchanged.
8. All state is static. No heap, no float, no blocking call.

## 5. Error handling

| Condition | Behaviour |
|---|---|
| `gyroAnalysisPush` before `gyroAnalysisInit` | ignored, error counter incremented |
| `axis >= GYRO_ANALYSIS_AXIS_COUNT` | ignored, error counter incremented |
| `gyroAnalysisConfigure(NULL)` | rejected, returns false, previous config kept |
| `peakCount == 0` or `> 3` | rejected, returns false |
| `minHz >= maxHz` | rejected, returns false |
| `notchQ` outside 100..1000 | clamped, error counter incremented |
| sample outside +-2000 dps | saturated, clip counter incremented |
| accumulator overflow in a butterfly | saturating add, clip counter incremented |
| `gyroAnalysisGetPeaks` with a null output | rejected, returns false |
| module disabled | `Step` returns without work, `Apply` returns input |

Error and clip counters are monotonic and never reset except by
`gyroAnalysisReset`.

## 6. Resource budget

| Item | Size |
|---|---|
| Three-axis circular buffers (3 x 64 x 2 B) | 384 B |
| FFT work buffer (64 x 2 x 2 B) | 256 B |
| Twiddle table (32 x 2 x 2 B) | 128 B |
| Hanning window (64 x 2 B) | 128 B |
| Peak and smoothing state (3 axes x 3 peaks) | 108 B |
| Nine notch biquads (9 x 7 x 4 B) | 252 B |
| **Total static** | **< 1.4 KB** |

| Metric | Budget |
|---|---|
| Full 64-point Q15 FFT | 25-45 us on C6 at 160 MHz |
| One stage (1/4 of the transform) | 6-11 us |
| Heaviest stage (`CFFT`) | 10-20 us |
| Per-sample notch cost (9 biquads) | ~135 instructions |
| Gyro-cycle CPU share at 500 Hz | <= 3 % |

## 7. Tests

Unit:

- 64-point FFT against the float reference in `test/sil/`: every bin within
  +-1 LSB relative to full scale.
- Single tone at a known frequency: peak lands in the expected bin +-1.
- Impulse input: flat spectrum within 5 %.
- Full-scale square wave: no wrap-around, only saturation; clip counter
  increases.
- `gyroAnalysisPush` with an invalid axis index: no crash, error counter
  increases.
- `gyroAnalysisConfigure(NULL)` and `peakCount = 0`: rejected, returns false,
  configuration unchanged.
- Uninitialised push and step: no crash, error counter increases.
- Disabled module: `Apply` returns the input bit-for-bit.
- Notch response: a tone at the detected peak is attenuated by at least 12 dB.

Contract:

- Exactly four stages per cycle; twelve cycles cover three axes once.
- `GetPeaks` returns peaks sorted ascending by bin, unused entries have
  `bin = 0`.
- No floating point: `tools/check_fixed.sh` scans the new files.

Integration:

- SIL: at least two of the three peaks within +-1 bin of the float reference
  on a recorded gyro trace (V1-7a).

## 8. Acceptance evidence

| Item | Evidence |
|---|---|
| V1-7a | UT, SIL |
| V1-7b | HIL |

V1-7a is host-only and never waits on V1-7b. V1-7b records the measured stage
time and the synthetic-tone notch response on the C6 board.

## 9. Open questions

1. Q15 with per-stage scaling gives 9 effective bits. If V1-7a cannot hold two
   peaks, switch to Q31 intermediate accumulators; the interface does not
   change.
2. The secondary dynamic notch (`dynamic_gyro_notch_3d_q`) is declared in the
   config struct but not implemented in V1; it is a separate stage.
3. Q31 notch coefficients may be required at low centre frequencies; measure
   the coefficient sensitivity before freezing the type.
4. Whether yaw needs all three notches or only one; iNav analyses all three
   axes, so V1 keeps symmetry.

## 10. Generation segments

| Segment | Scope | Gate |
|---|---|---|
| M5a | `main/math/fft_q15.c/.h`: radix-2 core, twiddle table, Hanning window, bit reversal, magnitude; unit tests against the float reference | FFT bins within +-1 LSB |
| M5b | `main/attitude/gyro_analysis.c/.h`: push/step/peaks/PT1/notch biquad/apply; SIL and contract tests | V1-7a green |

M5a must land before M5b; M5b reads the `fft_q15` header only.
