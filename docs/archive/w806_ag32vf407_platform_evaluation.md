> Historical record. Superseded; not a current source.

# W801/W806 and AG32VF407RGT6 — Platform Introduction Evaluation

Status: **decision record, not a plan**. No `w806/`, `ag32vf407/`, `TARGET_*`
macro, Kconfig choice, BOM change or source change follows from this document.
It records why one candidate was rejected and under which conditions the other
would become worth a port, so the discussion is not repeated later.

Scope: whether either part is worth introducing into this repository. It does
not evaluate price, supply chain or vendor strategy beyond the facts listed.

Date: 2026-10-27. Prices are LCSC list prices seen on that date and are not a
commitment.

---

## 1. Conclusion

| Part | Verdict | Reason |
|---|---|---|
| W801 / W806 | **Do not introduce** for the current project goal (fixed-point FC with 9 PWM outputs) | 5 PWM channels is a hard functional gap; the core is CK804EF (C-SKY), not RISC-V |
| AG32VF407RGT6 | **Conditionally worth evaluating** | Real RISC-V + FPU and a 2K LE CPLD on the AHB bus; but the value comes from hardware determinism, not from the core |

The important qualifier: if the AG32 CPLD is not used, the part is **worse than
the ESP32-C6** for this project (128 KB SRAM vs 441.5 KiB usable, weaker
toolchain, weaker vendor support). Introducing it "because it is RISC-V" is not
justified.

---

## 2. Correction: W801/W806 are not RISC-V

The premise "both are RISC-V MCUs" is wrong for the Winner Micro parts.

- Vendor text calls the core **XT804** at 240 MHz.
- The W80x Arduino core declares the machine as **CK804EF**:
  `board707/w80x_arduino/boards.txt` has `build.mcu=ck804ef` and
  `build.mcpu=ck804ef` for both `w800` and `air101` variants.
- RT-Thread maps `csky-abiv2-elf-gcc` to C-SKY parts (`ck802`), while RISC-V
  parts use `riscv32-unknown-elf-gcc`.

CK804EF is the C-SKY instruction set. The "XT" prefix is easy to confuse with
T-Head XuanTie RISC-V cores (C906/C910); the CK series is not RISC-V.

Consequence: no RISC-V toolchain, startup code, assembly or ecosystem reuse is
possible. A W806 port would be a new C-SKY platform backend, not a RISC-V port.

*Evidence level: vendor naming plus a community toolchain configuration. If this
decision ever becomes active, re-check the W806 datasheet before committing.*

---

## 3. Chip facts

### 3.1 W801 / W806

Source: Winner Micro product pages, checked 2026-10-27.

| Item | W801 | W806 |
|---|---|---|
| Core | XT804 / CK804EF, 240 MHz | XT804 / CK804EF, 240 MHz |
| FPU / DSP | yes | yes |
| Flash | 2 MB | 1 MB |
| SRAM | 288 KB | 288 KB |
| UART | 6 | 6 |
| I2C | 1 | 1 |
| PWM | **5 channels** | **5 channels** |
| GPIO | up to 44 | up to 44 |
| Other | Wi-Fi 802.11 b/g/n, BT/BLE 4.2 | security engine, PSRAM interface |
| Package | QFN56 6x6 | QFN56 6x6 |
| LCSC price | CNY 5.6 | CNY 6.1 |

### 3.2 AG32VF407RGT6

Source: AGM product pages, checked 2026-10-27.

| Item | Value |
|---|---|
| Core | 32-bit RISC-V, up to 248 MHz, single-precision FPU |
| Programmable logic | 2K LUT / 2K LE CPLD |
| Flash | 1 MB, zero-wait execution |
| SRAM | 128 KB |
| UART | 5 |
| I2C | 2 |
| Timers | 5 advanced + 2 basic |
| Other | Ethernet MAC, USB FS + OTG, CAN 2.0, 3 x 12-bit ADC (3 MSPS, 17 ch), 2 x 10-bit DAC |
| Package | LQFP-64 |
| Pin compatibility | pin-to-pin with STM32F407 |
| LCSC price | CNY 9.68 |

### 3.3 CPLD facts from field use (secondary source)

From a 2024 user report (`crossni`, CSDN), to be re-verified before any port:

- the logic domain is attached **directly to the AHB bus**; the MCU can read and
  write its registers, and DMA can move data (the logic can even be a DMA
  master);
- the 128 KB SRAM is MCU-owned by default but part of it can be given to the
  logic domain over AHB;
- all usable IOs can be mapped/swapped arbitrarily;
- **one PLL is shared by MCU and logic**, and the MCU clock cannot be changed
  dynamically;
- the toolchain is a vendor-modified VS Code + PlatformIO + SDK, with Quartus
  and Supra for the logic side; the SDK takes over PlatformIO and can break
  other projects;
- the part supports JTAG/SWD.

---

## 4. What a port would actually touch

The repository is already layered for multiple platforms:

```
main/                      platform-neutral application and protocol layer
  └── uart/uart_manager.c  the only place that switches on TARGET_*
hw/                        platform-neutral interfaces
  ├── hal_uart.h
  ├── hal_i2c.h
  ├── hal_pwm.h            HAL_PWM_MAX_CHANNELS = 12
  ├── hal_storage.h        opaque blob, backend moves bytes
  ├── hal_console.h
  ├── hal_ws2812.h
  └── platform.h           platformInit / DelayMs / Millis / Micros /
                           PeriodicStart (max 1000 Hz)
esp32c6/                   ESP-IDF + FreeRTOS backend (full FC)
stm32f401/                 bare-metal backend (protocol bridge only)
```

Two facts bound the work:

1. **The STM32F401 build is protocol-bridge only.** `stm32f401/CMakeLists.txt`
   compiles `main.c`, `uart_manager.c`, the bridge and the MSP/CRSF/IBUS
   protocols, `math/fixed.c` and `fc_log.c`. It does **not** compile
   `fc_main.c`, `rc/`, `control/`, `nav/`, `sensors/` or `config/`. The full
   flight controller currently exists only on the ESP32-C6 backend.
2. **A new target must be explicit.** `hw/platform.h` ends in
   `#error "Unsupported target platform"`; there is no silent fallback. A port
   must add a branch there, a platform directory, a CMake target and a
   `TARGET_*` macro.

So "port" means one of two very different jobs:

| Scope | Work |
|---|---|
| Protocol bridge (matches the current STM32F401 scope) | UART backend, storage backend, `platform.c`, startup/linker, toolchain file, CMake target, `TARGET_*` macro |
| Full flight controller | everything above plus I2C/IMU drivers, 9-channel PWM, parameter storage, scheduling, MSP/Configurator surface, and a new HIL acceptance pass |

---

## 5. Requirement check

| Requirement | W801/W806 | AG32VF407RGT6 |
|---|---|---|
| 3 business UARTs + console = 4 | 6, enough | 5, enough (console can move to USB CDC, leaving all 5 for business) |
| **9 x 50 Hz PWM** | **5 total, not enough** | 5 advanced timers, enough subject to pin-mux check |
| I2C 400 kHz (IMU, GY-87 single bus) | 1, enough | 2, comfortable |
| CRSF 420 kbaud | hardware UART; divider error must be measured | hardware UART; divider error must be measured |
| IBUS single-wire open-drain, microsecond turnaround | community reports slow GPIO toggling; high risk | 248 MHz; lower risk, still to be measured |
| SRAM | 288 KB | 128 KB, needs a full-FC budget check |
| Flash | 1 MB / 2 MB | 1 MB, but see the flash ambiguity below |
| FPU | yes | yes |
| Float ban (`main/math`, `attitude`, `control`, `nav`) | unaffected | unaffected; FPU is not a reason to reintroduce float |
| Parameter storage | new `halStorage` backend (flash sector emulation) | same |
| Scheduling | `platformPeriodicStart` <= 1000 Hz is enough | same |
| C6 LP-core airspeed path | **no counterpart**; must move to a main-core UART | **no counterpart**; same |
| Toolchain | `csky-abiv2-elf-gcc` / T-Head CDK, vendor FreeRTOS SDK | RISC-V GCC + Quartus/Supra; CMake can be reused |
| Debug/flash | mainly serial download | JTAG/SWD |

---

## 6. Per-part conclusion

### 6.1 W801 / W806 — reject for the current goal

Hard reasons:

1. **Not RISC-V** (CK804EF / C-SKY). No RISC-V reuse; a new C-SKY backend is
   required.
2. **Five PWM channels** against a nine-channel requirement. This is a
   functional gap, not a configuration issue. Software PWM is not acceptable for
   servo/ESC output.
3. IBUS single-wire timing is a risk on a part whose GPIO toggling is reported
   as slow.

Where it would still fit:

- a **protocol-bridge-only** product with no PWM output: 6 UARTs, 288 KB SRAM,
  1 MB (W806) or 2 MB (W801) flash, at CNY 5.6-6.1;
- W801 only if wireless telemetry/configuration is a requirement. Wi-Fi/BLE is
  irrelevant to the current wired three-way bridge and only adds power and
  complexity.

Revisit only if the project drops the flight controller and keeps the bridge.

### 6.2 AG32VF407RGT6 — conditional

Value comes from the **CPLD on the AHB bus**, not from the RISC-V core:

1. **IBUS single-wire hardware state machine** — the 712 us turnaround, echo
   filtering and open-drain sequencing that the C6 software path still does not
   implement (`AGENTS.md`, KNOWN ISSUES) are exactly what a small state machine
   should own.
2. **9-channel PWM in hardware** — removes scheduling jitter from the servo
   output and frees MCU timers.
3. **Hardware failsafe** — the logic domain can hold a safe pulse width when the
   MCU stops.
4. **CRSF 420 kbaud FIFO/CRC in hardware** — lowers interrupt load.
5. **UART expansion** — last, because the native five are already enough for the
   current four-port requirement.

Without those uses, the part is worse than the C6 for this project.

#### CPLD resource budget (engineering estimate, confirm by synthesis)

The official figure is 2K LUT / 2K LE. A conventional estimate:

| Block | Approximate LE |
|---|---|
| one 8N1 UART with 16x oversampling | 150-250 |
| 16-byte RX/TX FIFO | 100-150 |
| AHB slave + register decode + interrupt | 200-300 |
| **one usable UART (with FIFO)** | **450-700** |

Therefore:

- UART-only use: **2-3 UARTs with FIFO** is the realistic ceiling;
- with 9 PWM (about 200-360 LE) and an IBUS state machine (about 200-400 LE),
  only about 1K LE remains: **1-2 extra UARTs**;
- four or more FIFO UARTs do not fit.

The existing `uart_manager` polls at 10 ms and consumes a completed frame
immediately. At 420 kbaud that model needs a CPLD-side FIFO or an interrupt; a
single-byte register would lose data. This is a design constraint, not an
optional refinement.

---

## 7. Decision rule

- **W801/W806**: introduce only if the product becomes protocol-bridge-only and
  cost dominates. Otherwise no.
- **AG32VF407RGT6**: introduce only when at least one of these is a real
  requirement: hardware IBUS timing, hardware 9-channel PWM, hardware failsafe,
  or more than five UARTs. "It is RISC-V" alone is not a reason.
- If AG32 is pursued, the order is: protocol bridge first (same scope as the
  STM32F401 build) -> full-FC SRAM budget -> CPLD for IBUS/PWM before UART.

---

## 8. Open items before any port

1. **AG32 flash size is contradictory.** The official RGT6 page says 1 MB. A
   field report says 1 MB only on 100-pin parts, 256 KB on smaller packages,
   with the last 100 KB used for logic configuration. Confirm against the
   LQFP-64 datasheet and the actual part marking.
2. **Toolchain platform.** The field report describes a Windows-oriented
   VS Code + PlatformIO + Quartus + Supra flow. Linux support is unconfirmed and
   is relevant because this repository is developed on Linux.
3. **CRSF 420 kbaud divider error** on both candidates; measure, do not assume.
4. **IBUS single-wire turnaround** on AG32 GPIO and on the CPLD state machine.
5. **Nine PWM pins** on the LQFP-64 pinout, with the I2C and four UARTs already
   mapped.
6. **128 KB SRAM** for a full flight controller: attitude, control, navigation,
   MSP, parameters and buffers.
7. **CPLD synthesis report** for the intended combination, not an estimate.
8. **W806 datasheet** confirming CK804EF if that option is ever revisited.

---

## 9. Non-goals

This document does not authorize:

- a `w806/`, `w801/` or `ag32vf407/` directory;
- a new `TARGET_*` macro or Kconfig choice;
- a BOM or hardware change;
- any change to `main/`, `hw/`, `esp32c6/`, `stm32f401/` or the build files.

---

## 10. Sources

| Claim | Source | Date |
|---|---|---|
| W806: XT804 240 MHz, 1 MB flash, 288 KB RAM, 6 UART, 1 I2C, 5 PWM | https://www.winnermicro.com/html/1/156/248/571.html | 2026-10-27 |
| W801: XT804 240 MHz, 2 MB flash, 288 KB RAM, 6 UART, 1 I2C, 5 PWM, Wi-Fi/BLE | https://www.winnermicro.com/html/1/156/158/569.html | 2026-10-27 |
| W80x machine is `ck804ef` | `board707/w80x_arduino/boards.txt` on GitHub | 2026-10-27 |
| C-SKY toolchain mapping | `RT-Thread/rt-thread/tools/ci/bsp_detail.yml` | 2026-10-27 |
| AG32VF407: RISC-V 248 MHz, FPU, 128 KB SRAM, 1 MB flash, 2K LUT, 5 UART, 2 I2C, 5 advanced timers, pin-to-pin F407 | https://www.agmcn.com/product/4185.html and https://www.ag32mcu.com/aum-product/products_mcu_ag32vf407_64/ | 2026-10-27 |
| CPLD on AHB, DMA, shared PLL, toolchain behavior | https://blog.csdn.net/crossni/article/details/139497827 (secondary) | 2024-06-06 |
| LCSC prices | https://item.szlcsc.com/3266651.html (W806), https://item.szlcsc.com/3266650.html (W801), https://item.szlcsc.com/6101358.html (AG32VF407RGT6) | 2026-10-27 |
