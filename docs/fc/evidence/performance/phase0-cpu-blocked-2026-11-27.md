# Phase 0 result — CPU vs blocked split — 2026-11-27

Status: Phase 0 of
[`../../performance-remediation-plan.md`](../../performance-remediation-plan.md)
implemented, built, flashed (app partition only), and measured on the bench.
Measurement only: no task rate, priority, dispatch order or control logic
changed.

## 0. Images

| Item | Pre-change (frozen) | Post-Phase-0 |
|---|---|---|
| App bin SHA-256 | `3c185f41…` (689,024 B) | `90632ce2…` (689,264 B) |
| ELF SHA-256 | `bb703b4a…` | `ab5e13e1…` |
| Flash method | — | `esptool write_flash 0x20000` (stub, hash verified) |
| NVS config | frozen `device-config-20261127.cfg` | unchanged (serial masks identical after flash) |

The pre-change image is the frozen baseline
[`device-baseline-2026-11-27.md`](device-baseline-2026-11-27.md). Reflash
`build_fc/sensor_converter.bin` (`3c185f41…`) to restore it if needed.

## 1. What changed

- `hw/platform.h`, `esp32c6/platform.c`, `esp32s3/platform.c`: added
  `platformCpuCycles()` (`esp_cpu_get_cycle_count()`) and
  `platformCpuCyclesPerUs()` (`esp_clk_cpu_freq()/1e6`).
- `main/sched/scheduler.c`: accumulates raw cycle deltas per task in the tick
  (no division in the tick); converts to `cpuUs` once per load window;
  `blockedUs = wallBusyUs - cpuUs`; load/system percentages are now CPU-based.
- `main/sched/scheduler.h`: `schedulerTaskInfo_t` gains `cpuUs`, `blockedUs`.
- `main/cli/console.c`: `tasks` prints `CPU%(1s)` and `Blk%(1s)`.
- Host stubs/tests updated; all 103 host tests pass.

## 2. Measurement (single-open session, stable, 3 samples)

Post-change, three consistent windows:

```text
Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)  Blk%(1s)
imu                   250      2510         0      3494  18.4%  8.8%
sensor-slow            50       482         0     20901   1.7%  0.9%
nav                   100      1015         0      8927   8.4%  0.0%
control               100      1014         1      8787  16.5%  0.0%
serial                100       870         0     10444   0.4%  0.0%
servo-trim             10        99         0    100531   0.0%  0.0%
battery                50       481         0     20723   9.3%  0.0%
telemetry             100       867         0     10434   0.2%  0.0%
rx-ibus              1000      3758         3      1342  11.5%  0.0%
housekeeping           10       100         0    101230   0.9%  0.1%
sched_periodic       stack free: 5932 B  priority: 5
control late ticks: 1
```

`status`: `System load: 67%` (was 77% on the wall-clock metric).

## 3. Before / after

| Task | Old wall busy % | New CPU % | New blocked % | Wall reconstructed |
|---|---:|---:|---:|---:|
| `imu` | 27.5–27.8 | 18.3–18.4 | 8.8 | 27.1–27.2 |
| `control` | 16.3 | 16.4–16.5 | 0.0 | 16.4–16.5 |
| `nav` | 8.3–8.4 | 8.4 | 0.0 | 8.4 |
| `battery` | 9.1–9.3 | 9.1–9.3 | 0.0 | 9.1–9.3 |
| `rx-ibus` | 11.3–11.4 | 11.5–11.7 | 0.0 | 11.5–11.7 |
| `sensor-slow` | 2.5–2.7 | 1.5–1.7 | 0.9 | 2.4–2.6 |
| `serial` | 0.4–0.5 | 0.4–0.5 | 0.0 | 0.4–0.5 |
| system | 77 | **67** | — | — |

## 4. Findings

1. **~10 percentage points of the old 77% was blocked time, not CPU.** It is
   almost entirely in `imu` (8.8%), i.e. the 250 Hz slot waiting on I2C. This
   directly confirms audit §6.1. The old wall-clock load overstated CPU use by
   ~13% relative.
2. **`control` is genuinely CPU-bound at ~16.4%.** The old 16.3% was real CPU,
   not blocking. So the control loop is a CPU cost, not an I/O stall.
3. **`imu` spends ~1/3 of its wall time blocked.** CPU 18.4% + blocked 8.8% ≈
   the old 27.2%. Top remediation candidates: move I2C waiting out of the
   measurement/control slot or use FIFO/burst reads (Phase 6), and reduce the
   `imu` CPU cost via IRAM placement of the IMU/attitude chain (Phase 1).
4. **Audit §11.4 targets are only barely met on CPU basis:** `control + nav`
   = 16.5 + 8.4 = **24.9%** (target < 25%), `imu` = **18.4%** (target < 20%).
   There is almost no margin; Phase 1 placement is needed to create margin.
5. **No regression:** overruns unchanged (`control` 1, `rx-ibus` 3), `control
   late ticks` 1, scheduler stack free 5932 B (was 5948 B). Config persisted
   across the app-only flash (serial masks identical).

## 5. Reproduce

```bash
# host tests
cmake -S test -B test/build && cmake --build test/build -j
(cd test/build && ctest --output-on-failure)

# build
source tools/reference/esp-idf/export.sh
idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 build

# flash app only (NVS untouched)
esptool.py -p /dev/ttyACM0 -b 460800 --before no_reset --after hard_reset \
  write_flash 0x20000 build_fc/sensor_converter.bin

# capture (single open; closing the USB-Serial/JTAG port resets the chip)
python3 tools/msp_probe/msp_probe.py cli /dev/ttyACM0 "status" "tasks"
```

Raw capture: [`phase0-after-20261127.txt`](phase0-after-20261127.txt).
