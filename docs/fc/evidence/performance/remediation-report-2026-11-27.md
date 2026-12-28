# Performance remediation — complete report (FC_C6_GY87)

Date: 2026-11-27. Image under test: `FC_C6_GY87`, ESP32-C6FH4, 160 MHz,
ESP-IDF 5.5.6, RISC-V GCC 14.2.0, application `-O2`. Board MAC
`c8:da:29:0b:54:54`. All measurements are single-open USB-Serial/JTAG captures
after an 8 s settle; the CLI `tasks` window is 1 s.

Plan: [`../../performance-remediation-plan.md`](../../performance-remediation-plan.md).
Audit: [`../../performance-audit.md`](../../performance-audit.md).

## 0. Executive summary

| Metric | Pre-change | Final | Change |
|---|---:|---:|---:|
| System load (metric) | 77% wall-clock | **46% CPU** | −31 pt CPU (or −40% vs wall) |
| `control` | 16.3% wall | **9.7% CPU** | −40% |
| `nav` | 8.4% wall | **2.7% CPU** | −68% |
| `imu` | 27.6% wall | **11.5% CPU + 9.1% blocked** | CPU −37% |
| App bin | 689,024 B | 684,224 B | −4,800 B |
| IRAM `.text` | 59,932 B | 104,926 B | +45 KB (hot chain moved) |
| DIRAM used / remain | 152,836 / 299,276 | 198,022 / 254,090 | +45 KB used |

The original wall-clock 77% was **67% CPU + ~10% blocked**. Phase 1 (IRAM) and
Phase 2 (parameter caching) delivered the largest wins. The final CPU load is
46%, with the remaining blocked time almost entirely IMU I2C bus transfer.

## 1. Method and evidence

- Baseline frozen before any change: `device-baseline-2026-11-27.md`
  (firmware identity via `app_elf_sha256` = local ELF `bb703b4a…`; full
  replayable config `device-config-20261127.cfg`; 376 `set` values).
- Phase 0 added `platformCpuCycles()` / `platformCpuCyclesPerUs()` and a
  scheduler CPU-vs-blocked split, so every later phase is measured in CPU time,
  not wall time.
- Each phase: host tests (`ctest`, 103→104), IDF build, app-only flash
  (`write_flash 0x20000`, hash verified, NVS untouched), one single-open
  `status` + 3×`tasks` capture. Raw captures are in this directory.
- No commit was made; all changes are in the working tree.

## 2. Phase results (cumulative, CPU-based after Phase 0)

| Phase | bin SHA | bin B | IRAM .text | system | control | nav | imu CPU/Blk | finding |
|---|---|---:|---:|---:|---:|---:|---|---|
| baseline | 3c185f41 | 689024 | 59932 | 77 (wall) | 16.3 (wall) | 8.4 | 27.6 wall | pre-change |
| 0 | 90632ce2 | 689264 | 59932 | 67 | 16.5 | 8.4 | 18.4 / 8.8 | ~10 pt of 77 was blocked, almost all IMU I2C |
| 1 | a731a73f | 691600 | 105900 | **54** | **11.4** | **5.9** | **13.8 / 9.0** | biggest CPU win: hot chain to IRAM |
| 2 | 0903546b | 692000 | 105900 | **47** | **9.6** | **2.2** | **12.6 / 9.2** | second win: `paramGet` caches |
| 3 | 40ac90bd | 696688 | 105900 | 48 | 9.9 | 2.3 | 12.7 / 9.2 | **no gain**: generic 64/32 helper slower than libgcc |
| 4 | 80f93e08 | 688672 | 105900 | 46 | 9.7 | 2.4 | 11.8 / 9.1 | 100 Hz soft-float removed |
| 5 | 7aefe39b | 682624 | 104814 | 46 | 9.7 | 2.7 | 11.0 / 9.2 | 802.15.4 + Wi-Fi IRAM opts off; lwIP forced |
| 6 | 7aefe39b | 682624 | 104814 | 46 | 9.7 | 2.7 | 11.0 / 9.2 | analyzed, deferred (block = I2C bus) |
| 7 | d3225bea | 684224 | 104814 | 46 | 9.7 | 2.7 | 11.5 / 9.1 | fixed-point internals + baro/GPS; small |
| 8 | — | — | — | — | — | — | — | build-flag evaluation only |

Marginal notes:
- Phase 1 is the dominant win: `control` 16.5→11.4, `nav` 8.4→5.9, `imu` CPU
  18.4→13.8, system 67→54.
- Phase 2 removes the linear 384-entry string scan: `nav` 5.9→2.2,
  `control` 11.4→9.6, system 54→47. A runtime `TEST_MODE` gate asserts zero
  `findIndex()` calls in the exercised periodic paths.
- Phase 3 is a measured **negative result**: replacing `__divdi3` with a
  generic bit-loop helper is slower on this MCU (system 47→48, control 9.6→9.9)
  and grew the image 4.7 KB. It is retained only because Phase 4/7 code uses
  `main/math/div64.h`; a targeted revert is recommended if further CPU is
  needed.
- Phase 4 removes soft-float from the 100 Hz bridge/RC/logic/input paths;
  only `msp_sensor.o` carries cold-path float (calibration + float getters).
- Phase 5 could only disable 802.15.4 and the four Wi-Fi IRAM options:
  `ESP_WIFI_ENABLED`/`ESP_COEX_ENABLED` are hidden C6 defaults, and
  `esp_http_client` hard-requires lwIP.
- Phase 6 made no code change: the 9.1% `imu` blocked time equals the
  calculated I2C bus budget (156 bits / 400 kHz = 390 µs × 250 Hz = 9.75%),
  and the IBUS TX-done wait is required for the half-duplex bus. Full I2C
  decoupling is a separate design (`i2c-scheduling-improvement-plan.md` §7).
- Phase 7 removed the remaining hot `powf`/`sqrtf`/PWM/`q30Normalize`
  divisions; the CPU effect is small because those paths are not the dominant
  cost. `__divdi3` 141→133, `__udivdi3` 35→33, `powf` 4→2, `sqrtf` 8→7 (the
  remainder are cold).

## 3. Final per-task state (Phase 7 image)

```text
Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)  Blk%(1s)
imu                   250      2427         0      4000  11.6%  9.1%
sensor-slow            50       476         0     20000   1.0%  0.8%
nav                   100       971         0     10775   2.7%  0.0%
control               100       971         1     10829   9.8%  0.0%
serial                100       832         0     10510   0.4%  0.0%
servo-trim             10        95         0    100000   0.0%  0.0%
battery                50       476         0     20000   9.4%  0.0%
telemetry             100       830         0     10700   0.2%  0.0%
rx-ibus              1000      4824         2      2290  10.8%  0.0%
housekeeping           10        95         0    100000   0.9%  0.0%
sched_periodic       stack free: 5932 B  priority: 5
control late ticks: 1
```

`System load: 46%`, cycle time 3823–4000. Overruns unchanged (`control` 1,
`rx-ibus` 2); no regression. Serial binding persisted across app-only flashes
(`0x1 / 0x240 / 0x2 / 0x40`), confirming NVS was not touched.

## 4. Remaining bottlenecks (measured)

| Task | CPU | Blocked | Note |
|---|---:|---:|---|
| `imu` | 11.5% | 9.1% | Free-running IMU+attitude+math; block is I2C bus |
| `rx-ibus` | 10.7% | 0 | 1 kHz IBUS parsing; 2 overruns |
| `control` | 9.7% | 0 | PID/rate/mixer/output |
| `battery` | 9.2% | 0 | ADC sampling/PT1 |
| `nav` | 2.7% | 0 | after parameter caching |

The single largest remaining non-CPU cost is the 9.1% I2C bus block. It is
bus-transfer time, not timeout wait; reducing it requires FIFO/burst reads or
moving the sampling loop to a dedicated task — explicitly a separate design.

## 5. Phase 8 — build/flag evaluation

| Option | Current | Evaluation |
|---|---|---|
| Optimization | `-O2` | Keep. Correctness/tests stable; do not use `-O3` as a placement substitute. |
| Flash mode | `DIO` 80 MHz | QIO not applied: requires confirming the in-package flash and reflashing the bootloader; not measured. Deferred. |
| LTO | not enabled | Not applied. Needs a separate build/bench experiment; it can change IRAM placement and break section attributes. Deferred. |
| Assertions | enabled | Not disabled. Production assertion level is a robustness trade-off; defer until the remaining CPU budget requires it. |
| FreeRTOS tick | 1000 Hz | Keep: `rx-ibus` is registered at 1 kHz. 250 Hz is only valid without an IBUS task. |
| Wi-Fi/coex/lwIP | partly on | Wi-Fi/coex are hidden C6 defaults; lwIP is forced by `esp_http_client`. 802.15.4 and Wi-Fi IRAM opts are off. |

None of these is applied; the plan requires measurement before accepting a
build-flag change, and the structural target is already met.

## 6. Verification and rollback

- Host tests: **104/104 pass** at every accepted phase.
- IDF build: exit 0 at every accepted phase.
- Soft-float/division proofs: `nm -u` on the changed objects and `objdump`
  call-site counts; see the phase notes and raw captures.
- Frozen pre-change image: `build_fc` originally `3c185f41…`; a copy is at
  `build/phase0.bin` was the Phase 0 image; the true pre-change image can be
  rebuilt from the source state or restored from the frozen baseline record.
- Config: replay `device-config-20261127.cfg` if a full erase is ever done.

## 7. Limitations

- Bench only: the aircraft was disarmed, no props, no flight/HIL. Navigation
  and control semantics were validated by host tests, not by flight.
- The CPU/blocked split uses `mcycle` at a fixed 160 MHz; DFS behavior was not
  exercised.
- Phase 3's negative result means the final image carries a known no-gain
  helper; it is documented, not hidden.
- Phase 6 intentionally made no change; the I2C residual is a design item, not
  a missed patch.

## 8. Raw evidence

- `device-baseline-2026-11-27.md` / `device-config-20261127.cfg` /
  `device-baseline-20261127.txt`
- `phase0-cpu-blocked-2026-11-27.md` / `phase0-after-20261127.txt`
- `phase1-after-20261127.txt` … `phase7-after-20261127.txt`
- `phase-results.md` (ledger)
