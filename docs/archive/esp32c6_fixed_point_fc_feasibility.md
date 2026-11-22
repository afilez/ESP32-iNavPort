> Historical record. Superseded; not a current source.

# ESP32-C6 Fixed-Point Attitude and Navigation — Feasibility Study

Status: research / discussion record, no implementation started
Date: 2026-10-21
Scope: whether attitude control and navigation control can be implemented on
ESP32-C6 using fixed-point arithmetic, as a replacement for an STM32F401 based
solution (one soft UART to GNSS, I2C sensor module, existing PCB).
Hardware under evaluation: GY-87 10-DOF module on a single I2C bus
(MPU6050 + QMC5883L/HMC5883L + BMP180); no SPI abstraction.
Architecture stance: iNav-shaped, implementation ported from iNav (see §12).
The MIT / clean-room conditionals in §9.3 and §12 are historical: the licence
decision is GPL-3.0 (`COPYING`), iNav is GPL-3.0 as well, so porting is
permitted. See `docs/fc/port-fidelity-findings.md` §0.
Related: `docs/hardware_design.md`, `docs/crsf_pwm_target_design.md`,
`main/bridge/msp_to_crsf.c`, `main/protocol/`, `main/target_config.h`

---

## 1. Purpose

The existing F401 solution uses:

- one soft UART for GNSS;
- one I2C bus for the sensor module;
- PWM outputs for servos / motors.

The question is whether ESP32-C6 can host attitude estimation plus navigation
control, given that C6 has **no FPU** and **no DSP/SIMD extension**. The
discussion started from iNav source analysis to derive the real-time
requirement, then compared it against measured C6 capabilities.

This document records the findings. It is not an implementation plan.

---

## 2. iNav real-time requirement (source analysis)

### 2.1 Version caveat

The reference tree at `/home/felix/Downloads/inav-6.0` is **iNav 7.1.0-RC1** (the directory name is misleading):

```
git describe --tags  ->  7.1.0-RC1
git log -1           ->  4695d6a92 2024-02-14
git status           ->  config.h, fc_tasks.c, settings.yaml among others
```

The local modifications include an F401-specific gyro task override
(`src/main/fc/config.h:32-37`):

```c
#if defined(STM32F401xx)
    #define TASK_GYRO_LOOPTIME 4000 //MPU6050 runs at 250Hz
#else
    #define TASK_GYRO_LOOPTIME 1000 //MPU6050 runs at 1kHz
#endif
```

Values from the local iNav 7.1.0-RC1 tree are used throughout this document
unless explicitly marked otherwise. The historical comparison is not a local reference tree and must not be used
as the current baseline.

### 2.2 Loop rates

| Item | Historical upstream comparison | Local tree |
|---|---|---|
| PID loop | `looptime` default **1000 us -> 1 kHz** | same |
| Gyro task | `TASK_GYRO_LOOPTIME 250` -> **4 kHz** | 1 kHz task period; sensor ODR 250 Hz on `STM32F401xx` (task still polls at 1 kHz) |
| Task reschedule | `fc_tasks.c:321,324` | `fc_tasks.c:331-343` |

Notes:

- iNav has **no `pid_process_denom`** (that is a Betaflight concept). PID rate
  is derived only from `gyroConfig()->looptime`.
- The gyro task and the PID task are independent scheduler entries. There is no
  runtime coupling and no sample averaging: at 4 kHz gyro / 1 kHz PID, only
  every fourth gyro sample reaches the PID-level filter chain.
- A 512 Hz PID loop requires `looptime = 1953 us`.

### 2.3 Work performed per PID iteration

Line numbers in this subsection refer to the local tree (7.1.0-RC1); older
reference line numbers may be offset by a few lines but the structure is the same.

From the local tree `src/main/fc/fc_core.c`:

```c
884:    cycleTime = getTaskDeltaTime(TASK_SELF);
910:    gyroFilter();
912:    imuUpdateAccelerometer();
913:    imuUpdateAttitude(currentTimeUs);
943:    pidController(dT);
945:    mixTable();
```

Component cost (default configuration, quad, rate mode, no magnetometer):

| Block | Location | float ops | sqrt | div | notes |
|---|---|---|---|---|---|
| Gyro LPF2 (biquad/axis) | `sensors/gyro.c:456-487` | ~27 | 0 | 0 | 5 mul + 4 add per biquad |
| Dynamic notch (3 biquads/axis) | `dynamic_gyro_notch.h:36` | ~81 | 0 | 0 | `DYN_NOTCH_PEAK_COUNT 3` |
| Gyro Kalman (3 axes) | `sensors/gyro.c:483` | ~51 | 3 | 6 | |
| Dynamic notch FFT (amortised) | `gyroanalyse.h:32` | ~550 | 8 | 0 | 64-point CFFT, 4 steps/iteration, 3-axis rotation |
| Accel filters | `sensors/acceleration.c` | ~48 | 3 | 0 | 3x PT1 + 3x PT1 + 3x biquad |
| Mahony AHRS + Euler angles | `flight/imu.c:345-576` | ~540 | 9 | ~22 | quaternion rotate, normalize, atan2/acos |
| PID (3 axes, includes filters) | `flight/pid.c:822-873` | ~160 | 0 | ~5 | |
| **Total** | | **~1450** | **~23** | **~33** | plus 1 `powf` |

Additional known hot-path inefficiencies in iNav:

- `bellCurve()` calls `powf()` (`common/maths.c:519-521`) once per attitude
  update.
- `pt1FilterApply4()` recomputes a division on every call
  (`common/filter.c:93-104`); seven instances run per PID iteration.
- `quaternionNormalize()` performs four divisions
  (`common/quaternion.h:143-161`).

### 2.4 Derived requirement

```
1 kHz, full chain      ~1.45 M float ops/s
512 Hz, full chain     ~0.74 M float ops/s
1 kHz, trimmed chain   ~0.78 M float ops/s
   (no FFT, no dynamic notch, no Kalman, no nav)
```

The trimmed figure is the table total minus FFT (550), dynamic notch (81)
and Kalman (51): 1450 - 682 = 768 float ops per iteration.

These numbers are arithmetic instructions, not cycles. Cycle cost depends
entirely on whether the target has an FPU.

---

## 3. Platform comparison

| Item | ESP32-C6 | STM32F401 |
|---|---|---|
| Core | RV32IMAC, 4-stage in-order | Cortex-M4F |
| Clock | 160 MHz | 84 MHz (verified: PLL 8/336/4) |
| ISA extensions | `zmmul`, `zaamo`, `zalrsc`, `zicsr`, `zifencei` | Thumb-2 + DSP (SIMD/MAC/saturate) |
| FPU | **none** | **single precision**, `fpv4-sp-d16`, hard ABI |
| float mul/add | `__mulsf3` / `__addsf3` call | `vmul.f32` / `vadd.f32`, ~1 cycle |
| float div | `__divsf3` | `vdiv.f32`, ~14 cycles |
| float sqrt | newlib software iteration | `vsqrt.f32`, ~14 cycles |
| Integer SIMD | **none** | `SMLAD` etc., 2x16-bit MAC/cycle |
| SRAM | 512 KB HP + 16 KB LP, **no PSRAM** | 64-96 KB depending on F401xC variant |
| Real-time model | FreeRTOS + radio/PM interrupts | bare metal + NVIC |
| GPIO | 31 total; 24 not used by in-package flash (board availability depends on module) | board dependent |

### 3.1 Measured ISA of C6 objects

`riscv32-esp-elf-readelf -A` on the current firmware object:

```
Tag_RISCV_arch: "rv32i2p1_m2p0_a2p1_c2p0_zicsr2p0_zifencei2p0_zmmul1p0_zaamo1p0_zalrsc1p0"
```

`SOC_CPU_HAS_FPU` is not defined in
`components/soc/esp32c6/include/soc/soc_caps.h`. All `float` operations in the
current firmware are calls to libgcc soft-float helpers.

### 3.2 Soft-float cost (measured from `libgcc.a`)

Instruction counts for the full routine including cold paths:

| Symbol | Instructions |
|---|---|
| `__addsf3` | 269 |
| `__mulsf3` | 201 |
| `__divsf3` | 201 |
| `__floatsisf` | 69 |

Conservative cycle estimates: add/sub 40-80, mul 50-100, div 150-250,
sqrt 200-400. Effective float throughput on C6 is roughly **2-4 Mflop/s**,
versus **~84 Mflop/s** on F401 (1 float op/cycle). The gap is 20-40x, while the
clock ratio is only 1.9x.

---

## 4. Current protocol bridge float/division audit

The bridge is not a performance problem today, but it is worth recording the
actual load.

Call cadence: `main/main.c:60` and `main/main.c:80` invoke
`bridgeMspToCrsfProcess()` every `MSP_RX_POLL_MS = 2` ms -> 500 Hz.

| # | Location | Operation | Rate | C6 estimate | F401 estimate |
|---|---|---|---|---|---|
| 1 | `main/bridge/msp_to_crsf.c:55` | `fabsf(dp - zero)` | 500 Hz | ~10 cycles | ~2 |
| 2 | `main/bridge/msp_to_crsf.c:67` | `sqrtf(2*dp/rho)` | 500 Hz | 350-650 cycles | ~30 |
| 3 | `main/bridge/msp_to_crsf.c:68-69` | 2x multiply | 500 Hz | ~120 | 2 |
| 4 | `main/protocol/ibus/ibus_protocol.c:87-92` | compare + float->uint16 | iBUS poll rate (~125-140 Hz; README: 7-8 ms) | ~60-100 | ~5 |
| 5 | `main/protocol/crsf/crsf_protocol.c:200` | multiply + float->uint32 | telemetry period (no caller yet) | ~80-120 | ~5 |
| 6 | `main/protocol/msp/msp_sensor.c:48-49` | `delta / (float)samples` | per MSP frame during 4 s calibration | ~200 | ~14 |
| 7 | `main/protocol/msp/msp_sensor.c:56-60` | 1 div + 1 sqrt | once at calibration end | one-shot | one-shot |
| 8 | `main/protocol/msp/msp_sensor.c:130-140` | `pressurePa / 10000.0f` + sqrt | **no caller (dead code)** | 0 | 0 |

Aggregate hot-path load: **~0.2% CPU on C6**, **~0.02% on F401**. This is
two to three orders of magnitude below the iNav full chain, so the bridge does
not need fixed-point conversion.

Three structural issues were identified (not performance critical, but
zero-risk to fix):

1. **10x redundant recompute**: `updateAirspeedData()` runs `sqrtf` every 2 ms
   while the MSP airspeed frame rate is around 50 Hz. A dirty flag set in
   `mspSensorProcess()` would remove the redundancy without changing behaviour.
2. **Division by a compile-time constant**: `2.0f * dp / rho` with
   `rho = 1.225f` remains a real division because the project does not build
   with `-ffast-math`. Replacing it with `* (1.0f / 1.225f)` is equivalent
   within 1 ulp.
3. **Dead code**: `mspSensorCalculateAirspeedCms()` has no caller and is already
   flagged in `main/protocol/msp/AGENTS.md:72`.

---

## 5. Fixed-point library survey

| Library | Format | Coverage | C6 usability | License | Verdict |
|---|---|---|---|---|---|
| **libfixmath** | Q16.16 | `+-*/`, sqrt, sin/cos, atan2, exp/log | pure C, no platform deps | MIT | usable for conversions / slow filters |
| **NMSIS-DSP** (Nuclei) | Q7/Q15/Q31 + f32 | biquad, FIR, FFT, matrix, sqrt, sin/cos, statistics | pure C fallback exists; headers need shimming | Apache-2.0 | most complete, needs one-time port |
| **esp-dsp** (Espressif) | f32 + s16 | FFT, FIR, biquad, matrix, dotprod | official component, but **README lists ESP32/S3/P4 only** | Apache-2.0 | not suitable for C6 fixed-point |
| **CMSIS-DSP (ARM)** | Q7/Q15/Q31 + f32 | full | ARM intrinsics (`__SMLAD` etc.) do not compile | Apache-2.0 | not portable as-is |
| **fixedptc** | Q16.16 | single header, basic math | pure C | MIT | lighter libfixmath alternative |
| **PULP-DSP** | Q15/Q31 | full | requires PULP SIMD extensions | Apache-2.0 | not applicable |
| **Hand-written Q15/Q31** | any | on demand | optimal | - | preferred for hot paths |

### 5.1 Measured fixed-point cost on C6

Compiled with `riscv32-esp-elf-gcc -O2 -march=rv32imac_zicsr_zifencei`:

```asm
q15_mul:   mul a0,a0,a1 ; srai a0,a0,0xf ; ret          -> 3 instructions
q15_mac:   mul a1,a1,a2 ; srai a1,a1,0xf ; add a0,a0,a1 -> 4 instructions
q31_mul:   mul a5,a0,a1 ; mulh a0,a0,a1 ; srli/slli/or  -> 6 instructions
q16_mul:   same shape as q31_mul                        -> 6 instructions
```

Fixed-point is **10-30x cheaper than soft-float**, which is the entire basis
for the feasibility conclusion.

### 5.2 Recommended format layering

| Quantity | Format | Rationale |
|---|---|---|
| Quaternion `q0..q3` | Q30 (int32) | +/-2 range, 9.3e-10 resolution, `q.q` fits int64 |
| Gyro / accel (normalised) | Q15 | sensor range scaled to +/-1 |
| Gyro integration delta | Q30 | 2000 dps at 1 ms = 0.035 rad, no overflow |
| Biquad coefficients/state | Q15 with 64-bit accumulator | matches NMSIS `df1_q15` |
| Position x/y/z | int32 centimetres | matches iNav semantics |
| Velocity | Q16.16 cm/s | covers 300 m/s |
| Squared distance | **int64** | 100 km = 1e7 cm, square = 1e14, overflows int32 |
| Heading / bearing | int32 centidegrees | integer comparisons |
| Barometric altitude | int32 centimetres | table lookup + interpolation |
| PID output | Q16.16 or Q20.12 | I-term needs dynamic range |

---

## 6. Fixed-point budget for attitude + navigation

| Loop | Rate | Ops per iteration | Fixed-point cycles | C6 load |
|---|---|---|---|---|
| Attitude (Mahony, Q30) | 1 kHz | ~600 MAC + sqrt + sin/cos | ~3000 | **~1.9%** |
| Gyro filtering (Q15 biquad x4) | 1 kHz | ~150 MAC | ~600 | **~0.4%** |
| Position estimator | 100 Hz | ~300 MAC | ~1200 | **~0.08%** |
| Navigation PID + waypoints | 50 Hz | ~500 MAC | ~2000 | **~0.06%** |
| Protocol bridge | 500 Hz | ~55 | ~600 | **~0.2%** |
| **Total** | | | | **< 3%** |

Even at 2 kHz attitude and 200 Hz navigation the total stays below 6%.

### 6.1 Why the navigation layer is a good fit for fixed point

iNav already stores navigation quantities in integer units:

```c
/* src/main/io/gps.h:117 */
int32_t lat;    // Latitude * 1e+7
int32_t lon;    // Longitude * 1e+7

/* src/main/navigation/navigation_private.h */
typedef struct {
    fpVector3_t pos;    // float, centimetres
    fpVector3_t vel;    // float, cm/s
    int32_t     yaw;    // centidegrees
} navigationDesiredState_t;
```

The unit system (1e-7 degrees, centimetres, centidegrees) is already
fixed-point compatible. Only the arithmetic is floating point, so fixed-point
conversion does not require redefining units.

Three precision traps must be handled explicitly:

1. **Squared-distance overflow** - use int64 or pre-scale.
2. **Geodetic to local NE conversion** - needs `cos(latitude)`; a 181-entry
   table with linear interpolation is sufficient for metre-level accuracy.
3. **Barometric altitude** - iNav uses `powf` for the ISA conversion; a
   pressure table at 100 Pa intervals plus interpolation replaces it.

---

## 7. Resource budget

### 7.1 Pins

| Item | Value | Source |
|---|---|---|
| GPIO count | 31 (GPIO0-30) | `soc_caps.h:191` |
| Usable on QFN32 | 24 GPIO not used by in-package flash (24-30); board availability depends on module | `docs/hardware_design.md` |
| Restricted | GPIO4/5 (MTMS/MTDI strapping), GPIO12/13 (USB D-/D+) | `docs/hardware_design.md` |
| Current PWM pins | GPIO0,1,2,3,5,14 (LEDC 0-5), GPIO18,19,20 (MCPWM 0-2) | `main/target_config.h:93-94` |

Minimum fixed-wing system:

| Function | Pins |
|---|---|
| GNSS UART | 2 (TX for UBX configuration, RX for data) |
| Receiver CRSF | 1-2 (RX only for control, TX optional for telemetry) |
| I2C (IMU + baro + mag) | 2 |
| PWM | 3-5 (fixed wing: 2 aileron + elevator + rudder + throttle) |
| USB Serial/JTAG | 2 |
| **Total** | **10-13** |

Conclusion: five PWM channels are sufficient for a conventional fixed-wing
airframe. Nine channels are a multirotor requirement, not a navigation
requirement.

### 7.2 Peripherals

| Peripheral | Count | Minimum navigation use |
|---|---|---|
| UART | 3 (`SOC_UART_NUM=3`) | GNSS + receiver + telemetry/ESC = exactly 3 |
| I2C | 2 (`SOC_I2C_NUM=2`) | IMU + baro + mag share one bus, LP I2C spare |
| SPI | 1 GPSPI | optional: gyro over SPI, 1 kHz with no bandwidth pressure |
| RMT | 4 | DShot / WS2812 / soft UART |
| LEDC | 6 | PWM |
| MCPWM | 6 | PWM |

I2C bandwidth is the real constraint if the gyro stays on I2C: a 14-byte
6-axis read at 400 kHz takes about 0.39 ms (plus driver overhead), which is
close to 40% of a 1 kHz period. Adding the magnetometer and barometer pushes it
to roughly 48-50%. The first bring-up target therefore uses a **500 Hz attitude
loop** (about 25% bus occupancy). See §11 for the device-level budget.

### 7.3 Flash and RAM

| Item | Value |
|---|---|
| Flash | 4 MiB configured (`CONFIG_ESPTOOLPY_FLASHSIZE="4MB"`), full chip |
| Partition table | Custom, no OTA (`partitions.csv`): NVS 64 KiB at `0x9000`, `phy_init` 4 KiB at `0x19000`, factory app `0x3E0000` (3.875 MiB) at `0x20000` |
| Current firmware | `build/sensor_converter.bin` = 224832 bytes (~220 KiB) |
| HP SRAM | 512 KB |
| PSRAM | not supported (`SOC_SPIRAM_SUPPORTED` undefined) |

Estimated control firmware (estimate, not measured): 450-650 KB. The single
factory app partition is `0x3E0000` (3.875 MiB), so even the upper estimate
fits with several MiB of flash headroom. See `docs/fc/partition-layout.md`.

WiFi and BT must be disabled in the control firmware:

- the WiFi stack is commonly reported to add roughly 600 KB flash and 80 KB RAM
  (order of magnitude, not measured on this project);
- radio interrupts are incompatible with a 1 kHz loop.

`CONFIG_BT_ENABLED` is already off; `CONFIG_ESP_WIFI_ENABLED=y` is still on.

---

## 8. Prior art: ESP32 flight controllers

Star counts are as of 2026-10 and will drift.

| Project | Stars | License | Platform | Capability | Relevance |
|---|---|---|---|---|---|
| `rtlopez/esp-fc` | 802 | MIT | ESP32 / S3 / C3 | Betaflight-compatible, GPS telemetry, 4 kHz | closest architecture, **GPS navigation listed as Todo** |
| `qqqlab/madflight` | 469 | MIT | ESP32 / S3 / RP2040 / STM32 | attitude, airplane example, GPS/baro/mag | clean structure, weak navigation |
| `plainFlight/plainFlightController` | 39 | GPL-3.0 | **ESP32-S3** | fixed wing, **1 kHz loop**, GPS telemetry in progress | proves fixed wing at 1 kHz on ESP32, but uses an FPU-equipped S3 |
| `WingFlight` | - | GPL-3.0 | STM32F405/F722/F745/H743 | full fixed-wing suite | does not support ESP32 |
| `Embedded-MUTEX-1/Autopilot-FC` | 3 | MIT | ESP32-S3 | GPS navigation in progress | limited reference value |
| `derdoktor667/flight32` | 5 | MIT | ESP32 | attitude + PID, no navigation | limited reference value |

Key evidence: `esp-fc` lists ESP32-C3 as *"experimental, lack of performance,
no FPU"* and RP2040 as *"lack of performance, no FPU"*. C3 and C6 share the
same RV32IMC, no-FPU class. This confirms that **float-based flight control is
not viable on this class of core**, and that fixed point is the only path.

No public project implements fixed-point attitude plus navigation on C6.

---

## 9. Clean-room process and licensing

iNav is **GPL-3.0** (`LICENSE`, line 1). PlainFlight is GPL-3.0. ESP-FC and
madflight are MIT.

**Project status (updated 2026-11):** the project is **GPL-3.0** (`COPYING`;
`README.md` §License names the iNav derivation). The GPL-3.0 row of §9.1
applies: iNav code is reusable with attribution and the same licence. The
MIT row is kept for reference only and no longer describes this project.

### 9.1 License fork

| Project license | Can reuse iNav code | Can use ESP-FC / madflight | Distribution obligation |
|---|---|---|---|
| GPL-3.0 | yes, with attribution and same license | yes (MIT -> GPL is one-way compatible) | provide complete corresponding source when distributing binaries |
| MIT | **no** | yes | minimal, but must not contain GPL code |
| Apache-2.0 | no | yes | NOTICE file, patent grant |

Apache-2.0 (ESP-IDF) is compatible with GPL-3.0 in the direction
Apache -> GPL. The reverse is not allowed.

### 9.2 ESP-IDF binary blobs

The WiFi/BT stacks ship as pre-compiled libraries under Espressif's own
license, not Apache-2.0. A GPL-3.0 project that distributes firmware binaries
including those blobs has a compliance gap. Disabling WiFi/BT in the control
firmware avoids this, and also matches the real-time requirement.

### 9.3 Clean-room requirements (historical, superseded)

**Superseded.** The licence decision is GPL-3.0; this section no longer governs
any work (`docs/fc/port-fidelity-findings.md` §0). It is kept only as the record
of what an MIT/Apache distribution would have required.

If the project had stayed MIT/Apache, a clean-room process would be required:

1. Extract behavioural specifications only: input domain, output domain, units,
   update rate, boundary behaviour, failure behaviour.
2. Do not translate GPL code into pseudo-code; that is still a derivative work.
3. Keep parameter tables as ranges and tuning methods, not verbatim copies.
4. Record provenance in the README ("behavioural specification informed by
   iNav 7.1.0-RC1, implementation is an independent rewrite").
5. Verify against a floating-point reference implementation and synthetic
   stimuli, not against iNav output.

### 9.4 Requirements that are easy to miss

These iNav behaviours are safety-relevant but poorly documented:

| Category | Examples |
|---|---|
| Sensor calibration | gyro bias tolerance, 6-face accelerometer thresholds, baro zero window |
| Filter chain | LPF1/LPF2 order, cutoffs, dynamic notch range and Q |
| Attitude initialisation | gravity alignment convergence, yaw alignment fallback |
| Navigation FSM | state entry/exit conditions, timeouts, retries |
| Failsafe | RX loss / GPS loss / IMU failure grading and delays |
| Mixer | limits, anti-windup, servo centre/travel, differential throttle |
| Numeric boundaries | integral clamping, division by zero, NaN propagation, unit overflow |

---

## 10. Conclusions

1. **Fixed-point attitude control on C6 is feasible**: below 2% CPU at 1 kHz,
   with roughly 300-500 lines of Q30/Q15 code (estimate).
2. **Fixed-point navigation is feasible but is a rewrite, not a port**: below
   0.5% CPU, but 1500-2500 lines (estimate) and three precision traps
   (distance overflow, geodetic conversion, barometric conversion).
3. **Five PWM channels are sufficient for fixed-wing**; the pin budget closes
   at 10-13 pins out of 24 GPIO not used by in-package flash.
4. **UART count, not I2C, is the peripheral constraint**: three UARTs exactly
   cover GNSS, receiver and telemetry. CRSF bidirectional telemetry can remove
   the need for a dedicated telemetry UART.
5. **Flash and RAM are sufficient** with two changes: `SINGLE_APP_LARGE`
   partition and WiFi/BT disabled.
6. **No C6 precedent exists**. ESP-FC (MIT) is the closest architectural
   reference but has no navigation; madflight (MIT) has an airplane example but
   limited navigation; PlainFlight proves fixed-wing 1 kHz only on the
   FPU-equipped ESP32-S3.
7. **The dominant risk is not CPU throughput**; it is real-time jitter
   (FreeRTOS plus radio interrupts), fixed-point precision at boundaries, and
   the verification effort for combined failure cases.
8. **Licensing is a design choice, not a blocker** — **resolved 2026-11:
   GPL-3.0**, the same licence as iNav; direct reuse of iNav behaviour and code
   is permitted. The MIT/clean-room branch of this option no longer applies.
9. **The most valuable open-source contribution is the evidence, not the
   code**: measured cycle counts for fixed-point attitude/navigation on
   RV32IMAC without FPU, accuracy comparisons against a floating-point
   reference, and jitter measurements.
10. **The confirmed GY-87 module forces a 500 Hz attitude loop, not 1 kHz**:
    the MPU6050 burst read plus magnetometer and barometer traffic consumes
    about 25% of a 400 kHz bus at 500 Hz, and the MPU6050 DLPF group delay
    (3-4 ms) makes a higher sample rate pointless for fixed-wing control.
    See §11.
11. **The architecture is iNav-shaped and ported from iNav**: user-facing
    concepts (MSP, CLI, parameter names, flight modes) follow iNav/Betaflight
    conventions, and the behaviour is ported with its reference lines recorded;
    scheduler, persistence and fixed-point formats are project-specific
    adaptations. See §12 and the top note.

---

## 11. Hardware constraints: GY-87 sensor module

Status: hardware selection confirmed for the first bring-up target
Date: 2026-10-21
Module: GY-87 (10-DOF), single I2C bus, no SPI abstraction required

### 11.1 Devices

| Device | I2C address | Identity | Key limits |
|---|---|---|---|
| MPU6050 | `0x68` (AD0=0) or `0x69` | `WHO_AM_I (0x75) = 0x68` | I2C max 400 kHz; 1 kHz output with DLPF enabled |
| QMC5883L | `0x0D` | no HMC-compatible ID register; ACK-based detection (same approach as iNav) | up to ~200 Hz |
| HMC5883L | `0x1E` | `ID_A (0x0A) = 0x48` | continuous mode 15/75 Hz |
| BMP180 | `0x77` | `ID (0xD0) = 0x55` | **pressure conversion 4.5-25.5 ms** |

Notes:

- The module carries a **BMP180**, not a BMP085. Register layout and the
  eleven calibration coefficients are compatible; the chip ID is the same
  (`0x55`). A BMP280 (`0x58`) is a different device and is not drop-in
  compatible.
- The magnetometer may be either QMC5883L or HMC5883L depending on the module
  batch. The driver must probe `0x0D` first (ACK means QMC5883L), then `0x1E`
  and verify `0x48` at register `0x0A` (HMC5883L).
- The three addresses do not conflict and share one bus.

### 11.2 I2C bus timing (400 kHz)

One bit is 2.5 us. Each byte including ACK is 9 bits = 22.5 us; each address
phase is also 9 bits.

| Transaction | Bits (approx.) | Time | Notes |
|---|---|---|---|
| MPU6050 burst read, 14 B from `0x3B` | 153 | **~0.39 ms** | one address phase, one repeated START |
| Magnetometer read, 6 B | 81 | ~0.20 ms | |
| BMP180 write conversion command + read 2 B | 73 | ~0.18 ms | two separate transactions |

Scheduling budget:

| Device | Rate | Theoretical bus time/s | Occupancy |
|---|---|---|---|
| MPU6050 (14 B burst) | 500 Hz | 195 ms | 19.5% |
| Magnetometer (6 B) | 50 Hz | 10.5 ms | 1.1% |
| BMP180 (write + read) | 10 Hz | 1.9 ms | 0.2% |
| **Total at 500 Hz** | | | **~21% theoretical, ~26% with driver overhead** |
| MPU6050 at 1 kHz | 1 kHz | 390 ms | 39% |
| **Total at 1 kHz** | | | **~40% theoretical, ~48-50% with driver overhead** |

The 25% allowance covers FreeRTOS semaphore/mutex, ISR entry and task
switching per transaction (estimated 50-100 us each, not measured on this
project).

### 11.3 Why 500 Hz and not 1 kHz

MPU6050 DLPF group delay (datasheet typical values):

| DLPF_CFG | Bandwidth | Group delay |
|---|---|---|
| 0 | 260 Hz | ~1.0 ms |
| 1 | 184 Hz | ~2.9 ms |
| 2 | 94 Hz | ~3.9 ms |
| 3 | 44 Hz | ~5.9 ms |
| 4 | 21 Hz | ~8.5 ms |
| 5 | 10 Hz | ~13.8 ms |
| 6 | 5 Hz | ~18.6 ms |

With DLPF enabled the MPU6050 outputs at 1 kHz, so a 1 kHz read matches the
device rate but does not reduce the effective latency: a fixed-wing tune uses
DLPF_CFG 1-3, which already costs 3-6 ms. Fixed-wing control bandwidth is
typically below 10 Hz, so a 500 Hz inner loop is sufficient and leaves roughly
half of the bus free for retries, calibration and MSP traffic.

### 11.4 Device-specific handling

**MPU6050**

- Read the 14-byte burst starting at `0x3B` (accel X/Y/Z, temp, gyro X/Y/Z);
  splitting into two reads costs an extra address phase.
- Initialisation: reset, wake (`PWR_MGMT_1`), sample-rate divider, DLPF,
  gyro range, accel range.
- Suggested ranges for fixed wing: gyro ±500 or ±1000 dps, accel ±4g or ±8g.
- Scale factors are compile-time Q15 constants; normalisation happens once per
  sample.

**Magnetometer**

- Probe `0x0D` (QMC5883L) then `0x1E` (HMC5883L); the two have different
  register maps and need separate init sequences.
- It may be left out of the attitude fusion for the first milestone. Without a
  magnetometer, yaw drifts with gyro integration; the Configurator 3D model
  will slowly rotate, which is expected. Fixed-wing heading can use GPS course
  over ground instead.
- Hard-iron calibration (per-axis min/max midpoint) requires a 360-degree
  rotation and belongs after the first attitude milestone.

**BMP180**

- Read the eleven calibration coefficients from `0xAA-0xBF` once at boot and
  persist them to NVS.
- Conversion is a non-blocking state machine; it must never block the
  attitude loop:

```
IDLE -> start temperature conversion -> wait 4.5 ms -> read temperature
     -> start pressure conversion    -> wait oss-dependent time -> read pressure
     -> integer compensation         -> publish altitude -> IDLE
```

| Oversampling | Pressure conversion time |
|---|---|
| oss = 0 | 4.5 ms |
| oss = 1 | 7.5 ms |
| oss = 2 | 13.5 ms |
| oss = 3 | 25.5 ms |

- The Bosch compensation formulas are integer arithmetic (int32/int64) and are
  therefore fixed-point friendly by construction.
- Only the final pressure-to-altitude conversion uses `powf`; replace it with a
  table lookup (100 Pa steps with linear interpolation).

### 11.5 Impact on the six prerequisites

| Prerequisite | Impact |
|---|---|
| 1. Fixed point | unchanged; sensor outputs are already integers |
| 2. I2C sampling and filtering | attitude loop at 500 Hz; filtering starts with PT1 + one biquad; dynamic notch deferred |
| 3. Persistence | additionally stores MPU6050 bias and the BMP180 calibration coefficients |
| 4. MSP/CLI | unchanged; report "uncalibrated" flags for mag/baro |
| 5. Calibration | L1 = gyro bias + accel level bias; magnetometer calibration deferred |
| 6. Configurator 3D | roll/pitch unaffected; yaw drifts without a magnetometer |

### 11.6 Risks

1. **The I2C bus is the bottleneck**, not the CPU. At 1 kHz any retry or clock
   stretch drops samples.
2. **Counterfeit MPU6050** modules are common; bias and noise vary widely, so
   calibration thresholds must be measured, not copied from the datasheet.
3. **Magnetometer model is uncertain** (QMC5883L vs HMC5883L); address probing
   and two init paths are mandatory.
4. **BMP180 vs BMP280**: a BMP280 (`0x58`) is not register compatible. Verify
   the chip ID at boot and fail explicitly if it is not `0x55`.
5. **GY-87 supply and pull-ups**: the module is usually powered from 5 V with a
   board-level 3.3 V regulator. Confirm that SDA/SCL pull-ups go to 3.3 V before
   connecting to C6.
6. **Shared pull-ups and bus capacitance**: a single GY-87 board has one set of
   pull-ups, but long wires or additional modules can degrade 400 kHz edges.

### 11.7 Proposed bring-up order

| Stage | Content | Rate |
|---|---|---|
| A | MPU6050 only, raw values over CLI | 500 Hz |
| B | fixed-point filter + attitude + `MSP_ATTITUDE` | 500 Hz |
| C | + magnetometer (probe, optional fusion) | 50 Hz |
| D | + BMP180 state machine and altitude | 10 Hz |

This is an order of dependencies, not an implementation plan.

---

## 12. Architecture stance

Status: agreed; implementation stance superseded 2026-11
Date: 2026-10-21
Position: **iNav-shaped, ported from iNav** (the earlier "independently
implemented" position is withdrawn; see the top note)

### 12.1 Statement

The architecture and the user-facing concepts follow iNav/Betaflight
conventions, so that experienced users can recognise the system and reuse
existing tuning knowledge. The implementation is new: fixed-point arithmetic
from the start, FreeRTOS scheduling, ESP-IDF platform layer, and no code
lineage from iNav or Betaflight.

This is a deliberate middle ground:

- it is **not** a fork of iNav (no STM32 HAL, no float control path, no target
  macro system, no attempt to track upstream);
- it is **not** an unrelated design either (same domain decomposition, same
  protocol and parameter vocabulary, same flight-mode semantics).

### 12.2 Alignment matrix

| Layer | Aligned with iNav/BF | Reason |
|---|---|---|
| Terminology (ARM/DISARM, ANGLE/HORIZON/ACRO, RTH, WP, failsafe) | **yes** | industry conventions, lowest user cost |
| CLI command grammar and parameter names | **yes** | users can follow existing guides |
| MSP command set and field semantics | **yes** | required for Configurator compatibility |
| Module responsibilities (sensors, attitude, control, navigation, mixer, outputs) | **yes** | generic flight-controller decomposition |
| State machine state names (IDLE/ARMED/FAILSAFE/RTH) | **yes** | generic |
| Calibration stage names (gyro / accel / mag cal) | **yes** | user familiarity |
| Directory and file layout | **no** | expression layer; must fit ESP-IDF components |
| In-memory data layout | **no** | fixed-point formats differ fundamentally |
| Parameter persistence mechanism (PG / EEPROM emulation) | **no** | NVS is a better fit on C6 |
| Task scheduler | **no** | FreeRTOS, GPTimer-driven attitude loop |
| Target macro system | **no** | ESP-IDF target/CMake |
| Function signatures and internal naming | **no** | expression layer; copying adds GPL risk |

Rule of thumb: **align what the user sees, not what the compiler sees.**

### 12.3 Compatibility priorities

Ordered by user value divided by implementation cost:

| Priority | Compatibility surface | Outcome |
|---|---|---|
| P0 | MSP: `MSP_API_VERSION`, `MSP_FC_VARIANT`, `MSP_ATTITUDE`, `MSP_RAW_IMU`, `MSP_STATUS` | Configurator connects and shows attitude |
| P1 | CLI: `save`, `diff`, `dump`, `defaults`, `set <name> = <value>` | basic tuning workflow |
| P2 | Parameter names: PID, rates, failsafe, nav, board alignment | users can follow iNav tuning guides |
| P3 | Flight mode names and channel semantics | switch mapping is familiar |
| P4 | `MSP_ACC_CALIBRATION`, `MSP_MAG_CALIBRATION` | Configurator calibration pages work |
| P5 | Telemetry protocols (CRSF already implemented) | existing bridge is reused |

After P0 and P1 an iNav user recognises the system; P2 is where the manual
stops being necessary.

### 12.4 Same-name-different-meaning rule

A parameter name may be reused **only if its semantics are identical**.

| Situation | Action |
|---|---|
| Same semantics | keep the iNav name |
| Different semantics | **rename** and document the difference in CLI help |
| Same unit | keep the unit (cm, cm/s, centidegree, 0.1 deg) |
| Different unit | encode the unit in the name (`_cm`, `_dps`, `_hz`) |

This prevents a user from applying iNav tuning advice to a parameter that
happens to share a name but controls something else.

### 12.5 Conceptual module map

```
platform      UART / I2C / PWM / NVS / time           (ESP-IDF)
drivers       MPU6050 / QMC5883L / HMC5883L / BMP180  (datasheets)
sensors       gyro / acc / mag / baro abstraction + filtering (Q15)
attitude      fixed-point Mahony + calibration + alignment    (Q30)
control       rate / angle PID + mixer                        (Q16.16)
navigation    position estimate + waypoint FSM + RTH          (int32 / Q16.16)
io            MSP / CLI / CRSF / iBUS                  (existing bridge reused)
config        parameter table + NVS persistence + migration
scheduler     FreeRTOS task layout + GPTimer interrupt
```

This is structurally isomorphic to iNav's `sensors/`, `flight/`,
`navigation/`, `io/` and `fc/`, but every module is fixed-point native and
FreeRTOS native.

### 12.6 Explicit non-goals

- No STM32 HAL, no ChibiOS, no iNav target macros.
- No float control path, not even as a fallback on C6.
- No byte-for-byte iNav compatibility of internal structures or file layout.
- No attempt to follow iNav releases or accept iNav patches.
- No full iNav feature surface: OSD, blackbox, MAVLink and multi-frame mixers
  are out of scope for the first version. Mission planning is limited to
  waypoint navigation and RTH; full mission upload/management comes later if
  needed.

### 12.7 Consequences

Positive:

- Users can migrate: MSP, CLI, parameter names and mode names are familiar.
- The implementation can evolve independently: fixed-point formats, scheduling
  and persistence are not constrained by iNav.
- Licensing is settled: the project is GPL-3.0 (decided 2026-11), the same
  licence as iNav, so iNav behaviour code is directly reusable with attribution.
  The earlier MIT/clean-room option in §9.3 no longer applies.

Negative:

- Configurator compatibility is emulated, not inherited: INAV's API version and
  capability negotiation must be reproduced and kept in sync by hand.
- Tuning defaults cannot be copied verbatim; they must be re-derived for the
  fixed-point implementation and the GY-87 sensor characteristics.
- The module map is similar enough to invite "just port this file" pressure;
  §12.6 exists to resist it.

---

## Appendix A: Measured instruction counts

Soft-float helpers from `libgcc.a` (rv32imac_zicsr_zifencei/ilp32):

| Symbol | Instructions |
|---|---|
| `__addsf3` | 269 |
| `__mulsf3` | 201 |
| `__divsf3` | 201 |
| `__floatsisf` | 69 |

Fixed-point helpers compiled at `-O2`:

| Function | Instructions |
|---|---|
| `q15_mul` | 3 |
| `q15_mac` | 4 |
| `q31_mul` | 6 |
| `q16_mul` | 6 |

## Appendix B: Referenced locations

iNav (local 7.1.0-RC1 tree unless noted):

- `src/main/fc/settings.yaml` - `looptime` default 1000 us
- `src/main/fc/config.h:32` - `TASK_GYRO_LOOPTIME 250`
- `src/main/fc/fc_tasks.c:321,324` - PID/gyro reschedule
- `src/main/fc/fc_core.c:884,910,913,943,945` - local tree PID loop body
- `src/main/sensors/gyro.c:456-487` - gyro filter chain
- `src/main/flight/dynamic_gyro_notch.h:36` - `DYN_NOTCH_PEAK_COUNT 3`
- `src/main/flight/gyroanalyse.h:32` - `FFT_WINDOW_SIZE 64`
- `src/main/flight/imu.c:345-576` - Mahony AHRS and Euler angles
- `src/main/common/maths.c:519-521` - `bellCurve` uses `powf`
- `src/main/common/filter.c:93-104,287-293` - PT1 and biquad
- `src/main/flight/pid.c:822-873` - rate controller
- `src/main/common/quaternion.h:143-161` - quaternion normalisation
- `src/main/io/gps.h:117` - integer lat/lon units
- `src/main/navigation/navigation_private.h` - navigation state types

Project:

- `main/main.c:60,80` - bridge call cadence
- `main/bridge/msp_to_crsf.c:55,67,68-69` - airspeed conversion
- `main/protocol/msp/msp_sensor.c:48-49,56-60,130-140` - calibration and dead code
- `main/protocol/ibus/ibus_protocol.c:87-92` - iBUS airspeed encoding
- `main/protocol/crsf/crsf_protocol.c:193-210` - CRSF airspeed frame
- `main/target_config.h:93-94` - PWM pin map
- `stm32f401/toolchain.cmake` - `-mfloat-abi=hard -mfpu=fpv4-sp-d16`
- `sdkconfig:608-615,629,705` - flash size, partition table, BT disabled

ESP-IDF:

- `components/soc/esp32c6/include/soc/soc_caps.h:191,245,290,338-351,510`
- `components/soc/esp32c6/include/soc/gpio_num.h`
