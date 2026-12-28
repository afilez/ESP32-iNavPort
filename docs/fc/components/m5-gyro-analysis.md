# M5 — Gyro Filtering and Dynamic Notch

Status: implemented (M5a/M5b), wired into M4 (r63, host tests); V1-7b HIL pass (r77)
Layer: L2
Milestone: V1
Depends on: F1 (fixed-point primitives), H3 (monotonic time), C1 (parameters)

## 0. Provenance

| Public symbol | iNav reference (path:line) | Difference |
|---|---|---|
| `gyroAnalysisState_t` | `tools/reference/inav/src/main/flight/gyroanalyse.h:30` | `reshape`: float buffers become `q15_t`/`q31_t`; same field intent |
| `gyroPeak_t` | `tools/reference/inav/src/main/flight/gyroanalyse.h:58` | `rename`: `peak_t` -> `gyroPeak_t`, `float value` -> `q15_t` |
| `GYRO_FFT_WINDOW_SIZE` | `tools/reference/inav/src/main/flight/gyroanalyse.h:32` | `rename`: `FFT_WINDOW_SIZE`, same value 64 |
| `GYRO_NOTCH_PEAK_COUNT` | `tools/reference/inav/src/main/flight/dynamic_gyro_notch.h:36` | `rename`: `DYN_NOTCH_PEAK_COUNT`, same value 3 |
| `gyroAnalysisPush` | `tools/reference/inav/src/main/flight/gyroanalyse.c:104` | `rename`: `gyroDataAnalysePush`, same push-one-sample semantics |
| `gyroAnalysisStep` | `tools/reference/inav/src/main/flight/gyroanalyse.c:114` | `rename`: `gyroDataAnalyse`, one step per gyro cycle |
| `gyroAnalysisInit` | `tools/reference/inav/src/main/flight/gyroanalyse.c:72` | `rename`: `gyroDataAnalyseStateInit` |
| `gyroNotchConfig_t` | `tools/reference/inav/src/main/fc/settings.yaml:312` | `reshape`: `dynamic_gyro_notch_*` settings collected into one struct |
| `biquadFilter_t` | `tools/reference/inav/src/main/common/filter.h:45` | `reshape`: coefficients `q31_t` instead of `float` |
| `pt1Filter_t` | `tools/reference/inav/src/main/common/filter.h:26` | `same` shape, `q15_t` state |
| 64-point Q15 radix-2 FFT | — | `CUSTOM`; `D19`: iNav uses CMSIS-DSP float, which has no C6 counterpart. Implemented as a 32-point packed complex FFT plus the real-FFT split |
| 16-entry W32 + 33-entry W64 Q15 twiddle tables | — | `CUSTOM`; `D19`, generated at compile time |

The FFT is written from the radix-2 definition; no iNav or CMSIS source is
copied for it. (Licence note: this repository is GPL-3.0, the same licence as
iNav; the earlier "this repository is MIT" statement in this document was wrong.
Copying is permitted, and the FFT simply did not need a reference.)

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

/* Nominal analysis cadence; the caller must push at this rate. The FFT
 * runs at half the rate (decimation by two). The C1 wiring task rebinds it
 * to the physical gyro loop instead of overriding build-time. */
#ifndef GYRO_ANALYSIS_SAMPLE_RATE_HZ
#define GYRO_ANALYSIS_SAMPLE_RATE_HZ 2000U
#endif
#define GYRO_ANALYSIS_FFT_RATE_HZ (GYRO_ANALYSIS_SAMPLE_RATE_HZ / 2U)
#define GYRO_ANALYSIS_MAX_HZ      (GYRO_ANALYSIS_FFT_RATE_HZ / 2U)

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
bool gyroAnalysisGetCentres(uint8_t axis, uint16_t outHz[GYRO_NOTCH_PEAK_COUNT]);
q15_t gyroAnalysisApply(uint8_t axis, q15_t rateDps);
uint32_t gyroAnalysisErrorCount(void);
uint32_t gyroAnalysisClipCount(void);
```

Sample scale: `rateDps` is a signed int16 in dps (`q15_t` is the storage
type, not the unit). The module converts to internal Q15 with
`q15 = rateDps * 32768 / GYRO_RATE_Q15_SCALE`, saturating at the ±2000 dps
full scale, and converts back on `Apply`. `GetCentres` exposes the smoothed
centre frequency in Hz (§2 requires the centres to be observable).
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
does not read a clock. At the 2 kHz design point the FFT runs at 1 kHz, bins
are 15.625 Hz wide, and one 64-sample window spans 64 ms.

## 4. Behaviour

1. `gyroAnalysisPush` converts the input to Q15, saturating and counting a
   clip at ±2000 dps, then stores the sample for one axis.
2. Every second push per axis writes the sample into the circular buffer and
   advances that axis's index.
3. `gyroAnalysisStep` executes one stage:
   - `GYRO_STEP_CFFT`: 32-point packed radix-2 butterflies on the windowed buffer.
   - `GYRO_STEP_BITREVERSAL_RFFT`: bit reversal and the real-FFT split
     (bins 0..32 of the 64-point transform).
   - `GYRO_STEP_MAGNITUDE_PEAKS`: magnitudes, local maxima, keep three,
     sort ascending by bin.
   - `GYRO_STEP_UPDATE_NOTCH_HANNING`: parabola interpolation, PT1 smoothing
     at 25 Hz, notch retune, and the Hanning window for the next axis.
4. The stage counter advances modulo four. The analysed axis advances after
   every fourth step, so three axes are covered every twelve gyro cycles.
5. A peak is a bin greater than its left neighbour and greater than or equal
   to its right neighbour. The `>=` on the right edge breaks exact Q15 ties in
   favour of the lower bin; float iNav never sees such ties. A peak below
   `minHz` or above `maxHz` is discarded.
6. Notch coefficients are recomputed only when the smoothed centre frequency
   moves by more than one bin; otherwise the previous coefficients are kept.
   A window without a peak reports centre 0 but leaves the PT1 state alone
   (as iNav does), so the next peak resumes from the last centre instead of
   winding up from zero.
7. `gyroAnalysisApply` runs the three notch biquads of one axis in series,
   transposed direct form II with Q30 coefficients and Q15 state. With the
   module disabled or unconfigured it returns the input unchanged.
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

Measured from the host object (`nm -S`), 2026-10-27. Tables are `const` and
live in flash; only the state below is RAM.

| Item | Size |
|---|---|
| Three-axis circular buffers (3 x 64 x 2 B) | 384 B |
| FFT work buffers (32 complex x 2 + 33 complex x 2) | 260 B |
| Magnitude buffer (32 x 2 B) | 64 B |
| Peak and smoothing state | 126 B |
| Nine notch biquads (9 x 7 x 4 B) | 252 B |
| Indices, config, counters | < 40 B |
| **Total static RAM** | **~1.1 KB** |
| Hanning table (64 x 2 B) | 128 B flash |
| Twiddle + split tables (16 x 2 x 2 B + 33 x 2 x 2 B) | 196 B flash |
| Bit-reversal table (32 x 1 B) | 32 B flash |

| Metric | Budget | Host measurement (see §8.1) |
|---|---|---|
| Full 64-point Q15 FFT | 25-45 us on C6 at 160 MHz | 4.4 us median on the host |
| One stage (1/4 of the transform) | 6-11 us | part of the 4.4 us full transform |
| Heaviest stage (`CFFT`) | 10-20 us | HIL pending (extrapolates to 8-16 us, §8.1) |
| Per-sample notch cost (9 biquads) | ~135 instructions | 0.31 us median on the host |
| Gyro-cycle CPU share at 2 kHz | <= 3 % | extrapolated, HIL pending |

## 7. Tests

Host unit tests (implemented, `test/spec/test_fft_q15.c` and
`test/spec/test_gyro_analysis.c`):

- Zero input gives zero magnitudes and no saturation.
- Hanning window endpoints and centre match the analytic window.
- A synthetic 64-point sine at seven bins has its peak within +-1 bin of the
  double-precision DFT, and the peak magnitude within 3 % of the reference.
- Unwindowed impulse: flat spectrum, 256 +- 2 per bin.
- Full-scale DC: bin 0 dominates and no bin wraps.
- Magnitude saturation clamps to `INT16_MAX` and reports two clips.
- Three axes with 250/375/125 Hz tones detect bins 16/24/8 +-1 and centres
  within one bin.
- A 250 Hz tone at the detected peak is attenuated by at least 12 dB
  (measured 28.3 dB with `notchQ = 100`).
- PT1 centre after a 125 -> 375 Hz step rises monotonically, never exceeds the
  target, and settles within one bin.
- Invalid axis, pre-init push/step, configure rejection and Q clamping update
  the error counter; out-of-range samples update the clip counter; reset
  clears both.
- `notchQ = 1000` at full scale stays bounded and attenuates.
- The benchmark test prints host timings and asserts only functional output.

Contract:

- Exactly four stages per cycle; twelve cycles cover three axes once.
- `GetPeaks` returns peaks sorted ascending by bin; entries below one
  sixteenth of the strongest bin are ignored (noise floor), and unused entries
  stay at the end of the array with `bin = 0` (iNav sort parity).
- No floating point: `tools/check_fixed.sh` reports OK on the new files.

Integration/SIL:

- V1-7a (recorded gyro trace, at least two of three peaks within +-1 bin of the
  float reference) is still pending; it needs the recorded trace and the SIL
  binding.

## 8. Acceptance evidence

| Item | Evidence |
|---|---|
| V1-7a | UT, SIL |
| V1-7b | HIL |

V1-7a is host-only and never waits on V1-7b. V1-7b records the measured stage
time and the synthetic-tone notch response on the C6 board.

### 8.1 Host performance (2026-10-27)

Benchmark: `test/spec/test_gyro_analysis.c`, `clock_gettime(CLOCK_MONOTONIC)`,
median of 51 rounds (`-O2`, x86-64 host). These are **host** numbers, not
target numbers. The test prints them and asserts only functional output, so a
slow host never fails ctest.

| Measurement | Host median | Host spread (5 runs) |
|---|---|---|
| 64-point real FFT: window + 80 butterflies + split + magnitude | 4.4 us | 3.7 - 5.6 us |
| 9-biquad apply (3 axes x 3 notches) per sample | 0.31 us | 0.26 - 0.36 us |

Operation count for the full FFT: 80 butterflies, 320 Q15 multiplies in the
butterflies, 132 Q15 multiplies in the split, 64 window multiplies, 32 integer
square roots. The 9-biquad path is 45 Q30 x Q15 multiplies and 36 adds per
sample.

C6 @160 MHz extrapolation (clearly an **extrapolation from the operation
count**, assuming 1-2 cycles per multiply-accumulate, 20 cycles per integer
square root, and ignoring cache/flash wait states): FFT 13-27 us, 9-biquad
apply 0.8-1.6 us, total gyro-cycle share ~0.8-1.7 % at 2 kHz. The heaviest
stage (`CFFT`) extrapolates to ~8-16 us, inside the 20 us step budget.

**HIL status: V1-7b PASS (2026-10-27).** The `-O2` board run measured 9.042 us
per stage (threshold 20 us), 1.8% of the 6 ms three-axis window (threshold 3%),
and a 250 Hz centre held at 250 Hz for four consecutive 128-cycle windows. The
current build is `-O2`; the historical `-Og` figures are not used for performance
acceptance. Raw capture: `docs/fc/evidence/V1/V1-7b-record.md`.

## 9. Open questions

1. Q15 with per-stage scaling gives 9 effective bits. The implemented FFT
   keeps Q15 throughout (32-point packed complex FFT, per-stage halving, split
   halving again). If V1-7a cannot hold two peaks, switch the transform to Q31
   intermediate accumulators; the interface does not change.
2. The secondary dynamic notch (`dynamic_gyro_notch_3d_q`) is declared in the
   config struct but not implemented in V1; it is a separate stage.
3. The notch coefficients are Q30 with Q15 state (transposed direct form II).
   At a 20 Hz centre and `notchQ = 1000` the measured notch depth is limited by
   the one-bin retune threshold, not by coefficient resolution; coefficient
   sensitivity is acceptable at the current range. Re-measure if the centre
   range is widened.
4. Whether yaw needs all three notches or only one; iNav analyses all three
   axes, so V1 keeps symmetry.

## 10. Generation segments

| Segment | Scope | Status | Gate |
|---|---|---|---|
| M5a | `main/math/fft_q15.c/.h`: 32-point packed radix-2 core, twiddle/split tables, Hanning window, bit reversal, magnitude; `test/spec/test_fft_q15.c` | implemented | FFT peak within +-1 bin of the double DFT; magnitudes within 3 % |
| M5b | `main/attitude/gyro_analysis.c/.h`: push/step/peaks/PT1/notch biquad/apply; `test/spec/test_gyro_analysis.c` | implemented; SIL pending | host contract green; V1-7a still pending |

M5a must land before M5b; M5b reads the `fft_q15` header only. M5b does not
touch `attitude.c`, `mahony.c`, `main/config/*`, `main/protocol/*` or
`main/fc_main.c`; parameter, MSP and attitude wiring is a follow-up task.

## 11. Runtime integration (r63)

The M5 core is now called from the M4 attitude service. It is still the same
host-validated core; r63 adds configuration, persistence and the call path.

### 11.1 Parameters

The five `dynamic_gyro_notch_*` settings are appended to the C1 table with
iNav 8.0.0 names, defaults and bounds
(`tools/reference/inav/src/main/fc/settings.yaml:282-314`). `dynamic_gyro_notch_mode`
is a lookup table with iNav's spellings (`settings.yaml:184-186`).

| Parameter | Type | Min | Max | Default | Runtime use |
|---|---|---|---|---|---|
| `dynamic_gyro_notch_enabled` | U8 | 0 | 1 | 1 (ON) | enables Push/Step/Apply |
| `dynamic_gyro_notch_q` | U16 | 1 | 1000 | 120 | `notchQ`, Q * 100 |
| `dynamic_gyro_notch_min_hz` | U16 | 30 | 250 | 50 | `minHz` |
| `dynamic_gyro_notch_mode` | U8 lookup | 0 | 7 | 0 (`2D`) | sets `is3d`; secondary 3D notch still absent |
| `dynamic_gyro_notch_3d_q` | U16 | 1 | 1000 | 200 | stored for iNav parity; unused until the 3D stage lands |

Not parameterized, because iNav derives them instead of storing a setting:

- `maxHz` is `GYRO_ANALYSIS_MAX_HZ` (1000 Hz at the 2 kHz design point).
- `peakCount` is `GYRO_NOTCH_PEAK_COUNT` (3), as in iNav.

The M5 core clamps `notchQ` to 100..1000 (§3.1); the stored iNav range stays
1..1000 and the module reports the clamp through its error counter. The feature
defaults to ON exactly as iNav does; V1-7b HIL is still pending, so this is not
evidence that the notch is tuned correctly on the aircraft.

Persistence uses storage layout version 12 (188 parameter values plus the logic
block). Version 11 (183 values), version 10 (177 values) and version 9
(parameters only) still load; the five new entries keep their compiled defaults
when an older blob is loaded. The parameters are owned by the local PG 2012
`gyro_analysis`; iNav's `PG_GYRO_CONFIG` 10 cannot own them because they are
appended after the receiver block and group 10 is already split by
`gyro_bias_*`.

### 11.2 Call path

- `attitudeInit()` calls `gyroAnalysisInit()` once per service initialisation,
  then applies the current parameter set with `gyroAnalysisConfigure()`.
- `attitudeUpdate()` consumes one new S4 IMU sample, converts the bias-corrected
  gyro counts to signed dps, calls `gyroAnalysisPush()` for all three axes,
  calls `gyroAnalysisStep()` once, then replaces each axis rate with
  `gyroAnalysisApply()`. `Apply` runs the three notch biquads of an axis in
  series, so nine biquads run per sample.
- With `dynamic_gyro_notch_enabled = 0` the three M5 calls are skipped
  entirely: no FFT stage, no biquad, and the gyro vector reaching Mahony is
  bit-identical to the pre-r63 path.
- A runtime parameter write bumps `paramChangeCount()`. On the next update the
  service compares the new configuration; if it differs it calls
  `gyroAnalysisReset()` and reconfigures. This retunes the analysis only: the
  Mahony state, quaternion and published snapshot are not reset. The retune
  count is observable through `attitudeGyroFilterRetunes()`.

Ordering is deliberate: the FFT sees the unfiltered rate for the current
window; the notch output of the current sample is what Mahony integrates. Axis
order is roll, pitch, yaw.

### 11.3 Sample-rate caveat

The service pushes at the physical sensor cadence, currently 250 Hz
(`FC_IMU_HZ`). `GYRO_ANALYSIS_SAMPLE_RATE_HZ` remains the 2 kHz design point
because rebinding it is a build-time definition (`main/CMakeLists.txt`), which
r63 is not allowed to change. FFT bin mapping and the notch biquad share that
constant, so the digital attenuation works, but the frequency labels reported
by `gyroAnalysisGetCentres()` are four times the physical frequency until the
build-time rebind lands. V1-7b must record the rebind and re-run the notch
response; this document does not claim the physical frequency mapping is
verified.

### 11.4 Evidence

Host tests cover the parameter defaults/ranges, the mode lookup table, the
storage round trip and legacy v11/v10/v9 loads, the disabled bit-exact bypass,
the default-ON zero-input path, three-tone attenuation through
`attitudeUpdate()` and a retune without attitude discontinuity. V1-7a SIL and
V1-7b HIL remain pending; see §8.
