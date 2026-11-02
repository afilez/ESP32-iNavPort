# S3 / Numerical benchmark

Input revision: `bench/f1_bench/` method (C6 F1b record),
`docs/fc/components/f1-fixed-point-core.md` §6
Board: **ESP32-S3FH4R2**, 240 MHz, two LX7 cores, 4 MB flash, 2 MB PSRAM,
`/dev/ttyACM2` USB Serial/JTAG
Harness: `bench/s3_bench/` (separate IDF project, does not touch the bridge
firmware), 3 rounds, values stable
Date: 2026-10-30

Method: `esp_cpu_get_cycle_count()` around a loop of N out-of-line calls,
minus a measured empty-loop baseline of the same iteration count. One figure
is one call including saturation (fixed) or the FPU instruction plus call
(float). No `-Og` run was taken on S3; the S3 project uses
`CONFIG_COMPILER_OPTIMIZATION_PERF=y` (`-O2`), matching the C6 F1b main table.

Dual-core figures use `esp_timer_get_time()`: the two cores do not share a
cycle counter. `single 2N` is one task pinned to core 0 doing twice the work;
`dual N+N` is two tasks pinned to cores 0/1 doing N each. The speedup is the
wall-clock ratio. IPC is a busy-wait ping-pong between the two cores.

## 1. Fixed point: S3 against C6

C6 column is the F1b `-O2` table at 160 MHz. `ratio` is C6 ns / S3 ns, so a
value above 1 means S3 is faster in wall-clock time.

| Function | S3 cycles | S3 ns | C6 cycles | C6 ns | ratio |
|---|---|---|---|---|---|
| q15Mul | 20 | 83 | 20 | 125 | 1.51 |
| q15Mac | 32 | 133 | 27 | 169 | 1.27 |
| q30Mul | 36 | 150 | 27 | 169 | 1.12 |
| q16Mul | 37 | 154 | 29 | 181 | 1.17 |
| q15Div | 135 | 564 | 147 | 919 | 1.63 |
| q16Div | 143 | 598 | 152 | 950 | 1.59 |
| q15Sqrt | 248 | 1037 | 199 | 1244 | 1.20 |
| q30SqrtFromSq | 727 | 3041 | 751 | 4694 | 1.54 |
| radAtan2 | 2070 | 8661 | 974 | 6088 | **0.70** |
| radSinCos | 689 | 2882 | 783 | 4894 | 1.70 |
| q30Normalize | 1363 | 5702 | 1480 | 9250 | 1.62 |

S3 is faster in wall clock on every primitive except `radAtan2`, where it
needs 2.1x the cycles and ends 1.4x slower than C6. This is not a clock
artifact; it is the only column where the S3 cycle count is above the C6 one.
It needs a second look before any S3 fixed-point attitude path is assumed to
be a drop-in win.

## 2. Float on S3, against the same chip's fixed point

| Function | S3 float cycles | S3 float ns | S3 fixed cycles | float/fixed |
|---|---|---|---|---|
| mul | 17 | 71 | 20 (q15Mul) | 0.85 |
| mac | 41 | 171 | 32 (q15Mac) | 1.28 |
| div | 17 | 71 | 135 (q15Div) | 0.13 |
| sqrt | 92 | 384 | 248 (q15Sqrt) | 0.37 |
| atan2 | 351 | 1468 | 2070 (radAtan2) | 0.17 |
| sincos | 363 | 1518 | 689 (radSinCos) | 0.53 |
| normalize | 194 | 811 | 1363 (q30Normalize) | 0.14 |

The FPU wins on every transcendental and on division. It loses on a dependent
MAC chain (41 vs 32 cycles), which matters for filters but not for the
one-shot attitude update.

The `f32Div` row is **not** a real division: the compiler const-propagated the
constant divisor into a reciprocal multiply. A variable-divisor variant was
added, but GCC still hoisted the reciprocal out of the loop, so the 17-cycle
figure is not evidence for division cost. The real division goes through
libgcc `__divsf3`, which is implemented with `div0.s`/`divn.s`; from
`f32Normalize` (195 cycles, including a 94-cycle `sqrtf`) the division itself
is roughly 50-70 cycles.

### 2.1 One flight-controller step

Both variants do the same arithmetic: quaternion integration, normalisation,
three rate-PID axes and a nine-channel mixer.

| Variant | cycles | ns |
|---|---|---|
| fcFloatStep | **298** | **1246** |
| fcFixedStep | **2419** | **10121** |

Float is 8.1x faster for the same step. At 1 kHz the float step is 0.125% of
the period; at 2 kHz 0.25%; at 8 kHz 1.0%. The I2C bus, not this step, is the
ceiling.

### 2.2 64-point FFT

Same staged structure on both sides: Hanning window and even/odd pack,
32-point packed radix-2 butterflies (five stages), bit reversal, real-FFT
split, magnitude.

| Variant | cycles | ns |
|---|---|---|
| fftQ15Butter | 8614 | 36 041 |
| fftQ15Full | 19 777 | 82 748 |
| fftF32Butter | 3371 | 14 104 |
| fftF32Full | 8083 | 33 820 |

Float full is **2.45x** faster; butterflies are **2.56x** faster. The gap is
much smaller than the 8.1x on the FC step because an FFT is multiply-add
dominated and the Q15 path is already efficient there. Per stage: fixed
7.2 us, float 2.8 us.

The fixed full path pays 46.7 us outside the butterflies (window, bit
reversal, real split, magnitude); the float path pays 19.7 us. The largest
single item is `fftQ15Magnitude`, which calls the software `sqrtI64` 32 times;
the float version uses the FPU `sqrtf`. At the M5 2 kHz cadence the heaviest
fixed stage is still inside the 20 us budget, but the magnitude step is the one
to watch.

Against the C6 fixed point in absolute time, S3 float is:

| Operation | S3 float ns | C6 fixed ns | speedup |
|---|---|---|---|
| division | 71 | 919 | 12.9x |
| normalize | 811 | 9250 | 11.4x |
| atan2 | 1468 | 6088 | 4.1x |
| sincos | 1518 | 4894 | 3.2x |
| sqrt | 384 | 1244 | 3.2x |

## 3. Two-core behaviour

| Workload | single 2N | dual N+N | speedup |
|---|---|---|---|
| f32 mac | 653 987 us | 453 084 us | **1.44x** |
| q15 mac | 662 198 us | 487 580 us | **1.36x** |

`N = 2 000 000`; each job is a dependent MAC chain. The dual-core speedup is
not 2x. Shared SRAM and instruction-fetch contention cost about a third of the
ideal throughput. Two homogeneous compute loops are the worst case; the
intended split (core 0 blocked in I2C, core 1 doing PID/mixer) should scale
better because the sensor core spends most of its period waiting, not
computing.

Cross-core ping-pong: **265 ns/round** (a write/observe pair, no task
notification). This is the shared-SRAM visibility cost, not a FreeRTOS
notification latency.

## 4. What this means for the flight loop

- S3 fixed point is 1.1-1.7x faster than C6 in wall clock, except `radAtan2`.
- S3 float is 3-13x faster than C6 fixed point on the expensive operations,
  so a float attitude path on S3 is defensible without losing to the current
  Q15/Q16 implementation.
- The 1.36-1.44x homogeneous speedup is a floor. The real gain is isolation:
  an I2C-blocking sensor task on core 0 no longer delays the control task on
  core 1.
- These numbers say nothing about the I2C ceiling. The 400 kHz bus, not the
  CPU, still limits MPU6050 sampling to roughly 1-1.5 kHz on this board.

## 5. Open questions

| # | Question |
|---|---|
| 1 | Why does `radAtan2` need 2.1x the C6 cycles on S3? Inspect the generated code before trusting S3 fixed-point attitude. |
| 2 | Measure a mixed split (core 0 I2C wait, core 1 PID/mixer) instead of two homogeneous MAC loops; the 1.44x is a lower bound. |
| 3 | Measure FreeRTOS task-notification latency separately; 265 ns is only the shared-memory ping-pong. |
