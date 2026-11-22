> Historical record. Superseded; not a current source.

# Numeric Kernel — Memo (deferred)

Status: **memo only, no code, no build changes.** This records the conclusion of
the 2026-10-28 discussion so it does not have to be re-derived. It is
deliberately **parked** until the in-flight revision of the current
flight-control kernel lands; that revision is owned by a separate agent and is
the prerequisite for the algorithm-library refactor described here.

Related: `docs/esp32s3_supermini_platform.md` (new FPU-capable platform),
`AGENTS.md` (platform/layering rules).

## 1. Measured baseline

### 1.1 FPU availability

| Platform | FPU | Evidence |
|---|---|---|
| ESP32-S3 | yes, single precision | `SOC_CPU_HAS_FPU 1`, `components/soc/esp32s3/include/soc/soc_caps.h:147` |
| STM32F401/F411 | yes, single precision (Cortex-M4F) | device spec |
| **ESP32-C6** | **none** | no FPU symbol anywhere in `components/soc/esp32c6/include/soc/soc_caps.h` → libgcc soft-float |

Consequence: a "use float everywhere" policy would make the C6 — currently the
only platform with bench-verified results — the slowest member, while the S3
sits with an unused FPU.

### 1.2 Existing float usage on the C6 (inventory, 2026-10-28)

Real floating-point arithmetic is limited to six sites, three of which are the
same airspeed formula copied three times:

```
main/bridge/msp_to_crsf.c:55,67        fabsf / sqrtf(2*dp/rho)
main/protocol/msp/msp_sensor.c:75      sqrtf(variance)     (calibration guard)
main/protocol/msp/msp_sensor.c:278     sqrtf(2*dp/rho)*scale*100
main/protocol/msp/msp_fc.c:1931,1935   fabsf / sqrtf(2*dp/rho)*100
```

`printf("%f")` appears exactly once in `main/`, so formatted output is not a
concern.

Everything else that matters numerically is fixed point: `Q15` is referenced 494
times in `main/`, and the gyro notch filter carries **Q31** coefficients
(`gyroBiquadQ31_t` in `main/attitude/gyro_analysis.c`).

### 1.3 Why Q31 matters for the design

float32 has a 24-bit significand. Normalising a Q31 value to [-1, 1) therefore
keeps 24 bits of precision where Q31 keeps 31 — **a 7-bit loss (128x)**. A Q15
product needs 30 bits internally but only 15 bits of result, so float32 is
sufficient there.

This is the main reason the numeric representation cannot simply be unified on
float: the Q31 notch coefficients would drift, moving the notch frequency and
depth.

### 1.4 S3 internal memory (measured on the bench unit)

| Region | Size | Note |
|---|---|---|
| DIRAM | 416 KiB | `0x40378000` / `0x3FC88000` aliases of one physical block |
| IRAM-only | 32 KiB | `0x40370000-0x40378000` |
| DRAM-only | 64 KiB | `0x3FCF0000-0x3FD00000` |
| HP SRAM total | 512 KiB | |
| RTC SRAM | 16 KiB | 8 KiB FAST + 8 KiB SLOW, **outside** the 512 KiB |
| App-usable, PSRAM+flash-cache build | ~334 KiB DIRAM + 16 KiB IRAM | `idf.py size`; I-cache 16 KiB + D-cache 32 KiB carved out |

PSRAM (2 MiB quad) and flash (4 MiB quad) are separate dies in the package on
SPI0/1; PSRAM is memory-mapped at `0x3C000000`. See the platform document for the
pin table.

## 2. Decisions already taken

| # | Decision | Rationale |
|---|---|---|
| D1 | The **C6 does not use float at all**, not even on low-rate paths | Soft-float has no place in a kernel that must stay portable and cheap; the current low-rate float was tolerated only because the bridge load happened to be low |
| D2 | FPU-capable platforms get their **own float kernel** | Keeps each kernel optimisable for its numeric domain instead of forcing one abstraction over both |
| D3 | The **interface between callers and kernel is integer-domain** | Protocols, params, storage and PWM are integers already; C6 pays zero conversion cost; only the float kernel converts, internally |
| D4 | Two implementations selected at build time, never `#if` inside one `.c` | Readability, test coverage, review visibility |
| D5 | Selection is a Kconfig choice whose **default is derived from TARGET** | Prevents a wrong manual pick; still allows an A/B run of the fixed kernel on the S3 |
| D6 | The kernel must stay platform-independent (pure C, no platform headers) | Matches the existing `main/` layering rule |

## 3. Target shape

```
protocol / params / storage / PWM outputs      <- integers, single source of truth
                  |
          num_ops.h (integer interface)        <- only integer engineering units
        /                  \
kernel_fixed/          kernel_float/
Q15, Q31, int32        float32
(C6, default)          (S3, STM32F4)
```

Interface units (proposal, to be finalised with the algorithm-library refactor):

| Quantity | Type | Unit |
|---|---|---|
| RC channel | `int16_t` | -10000..10000 normalised |
| Servo pulse | `int16_t` | us |
| Airspeed | `int32_t` | mm/s |
| Differential pressure | `int32_t` | Pa x 100 |
| Angular rate | `int32_t` | 0.01 deg/s |
| Attitude angle | `int32_t` | 1e-6 rad |

Proposed layout (reusing the existing `main/math/` directory):

```
main/math/
├── num_ops.h              # the only interface, platform independent
├── kernel_fixed/          # q_mul_sat, q_sqrt, q_biquad, q_pid, ...
└── kernel_float/          # same function names, float32 bodies
```

`main/CMakeLists.txt` includes exactly one kernel directory based on
`CONFIG_NUMERIC_KERNEL_*`.

## 4. Contracts

1. **Params have one source of truth.** The param table stores scaled integers
   in physical units, once. Each kernel converts at init. Two sets of defaults
   would drift and nobody would know which one is correct.
2. **Kernel state is not portable across kernels.** A Q15 integrator is not a
   float integrator; reinterpreting one as the other is undefined. Switching
   kernels means clearing state and re-converging. Any hot-swap needs an
   explicit conversion function and is debug-only.
3. **Saturation and rounding are specified, not incidental.** For the fixed
   kernel: Q15-in-int32, 64-bit product, round-half-up after the shift. Without a
   fixed rule the same algorithm behaves differently per TARGET.

## 5. Test strategy

The main risk is drift between the two kernels. Mitigation:

- One **golden-vector set** (input sequence -> allowed output band) per
  algorithm.
- Both kernels are compiled **in the same host test run** (not mutually
  exclusive), so a single CI pass reports the delta.
- Tolerances are physical (PWM +-1 us, attitude +-0.01 deg), not arbitrary
  epsilon.
- The initial fixed-kernel vectors can be recorded from today's 494 Q15 call
  sites, so the abstraction is introduced with zero behaviour change.

## 6. Sequencing

| Step | Work | Gate |
|---|---|---|
| 0 | Revision of the current flight-control kernel (high-rate fixed + low-rate float) | **in flight, separate agent** — prerequisite for everything below |
| 1 | Collapse the three airspeed `sqrtf` copies into one module with an integer sqrt | must not change reported airspeed |
| 2 | Introduce `num_ops.h`; fill `kernel_fixed` from existing code; behaviour unchanged | all existing host tests pass |
| 3 | Write `kernel_float`; align against golden vectors | deltas inside physical tolerance |
| 4 | New modules use `num_ops.h` only, no bare `float` in `main/` outside `kernel_float/` | grep audit |
| 5 | Rewrite `docs/esp32s3_supermini_platform.md` §2.6 ("the FPU exists but stays unused") to the new contract | doc review |

The algorithm-library refactor proper starts **after step 0** and runs alongside
steps 1-4.

## 7. Open decisions

| # | Question | Current lean |
|---|---|---|
| O1 | Kernel boundary: operators only (single algorithm source with a `num_t` alias) vs operators **and** numeric-sensitive algorithms (PID, filters, mixer, airspeed, attitude integration) | **wide** — a generic operator abstraction flattens the shift/saturation schedule the Q31 notch needs, and the fixed kernel would lose both speed and precision |
| O2 | Does the C6 ever regain a non-integer kernel? | No, per D1 |
| O3 | float32 vs double inside `kernel_float` | float32 only; double is not affordable on any target and is not needed at these magnitudes |

## 8. Explicitly out of scope in this revision

No source changes, no `main/math/kernel_*/` directories, no Kconfig entry, no
CMake change, no `AGENTS.md` edit, no change to the platform document beyond the
eventual §2.6 rewrite in step 5. This file is the only artefact.
