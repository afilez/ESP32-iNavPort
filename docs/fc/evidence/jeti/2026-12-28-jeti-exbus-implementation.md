# jeti / 2026-12-28 Jeti EX Bus implementation record

Input revision: `99eaa47` (Task 9 `feat(fc): integrate Jeti EX Bus RX and telemetry service`), plus Task 10 documentation
Produced: `main/protocol/jeti/jeti_exbus_protocol.c/.h`, `main/rx/rx_jetiexbus.c/.h`, `main/telemetry/jeti_telem.c/.h`, `main/uart/serial_port.c/.h`, `main/uart/uart_manager.c`, `main/config/param_defaults.c`, `main/config/param_inav_index.c`, `main/config/pg_registry.c`, `main/config/storage.h`, `main/config/port_config.c/.h`, `main/protocol/msp/msp_fc.c`, `main/rx/rx.c/.h`, `main/fc_main.c`, `tools/inav_import.py`, `test/spec/test_rx_jeti.c`, `test/spec/test_jeti_telem.c`
Build: see command results below -> host/test targets exit 0; `tools/verify.sh` exit 1 at pre-existing `check_fixed` baseline
Tests: `ctest --output-on-failure` -> 127/127 pass; `tools/target.sh test` -> 127/127 pass; `test_no_target_port_bindings.py` -> 13/13 OK
Deviations: D25 polling gap heuristic; D29 HP/LP `serialTxIdle` semantics and transactional `serialTryWrite`; D30 lazy init on `FEATURE_TELEMETRY` toggle; D26 Trip Distance=0 and no-active-value-sensor boundary; D27 `report_cell_voltage` + storage v39 and non-inverted EX Bus only (see `docs/fc/jeti-exbus-telemetry-design.md` §11.2)
Next: bench hardware capture (all rows below remain missing/not verified)
Open questions: bench timing/waveform, LP UART 125000 behaviour, external diode echo, real receiver/EX Bus simulator, channel/failsafe on hardware (see below)

This record follows `docs/fc/evidence/README.md`: the host/build checks that
were actually executed are listed with exact command results; bench/hardware
items that were not measured are explicitly `missing` / `not verified`.

## Environment

- Working tree based on `99eaa47`; host build/tests in `test/build`.
- ESP-IDF toolchain resolved through `tools/target.sh` (ESP-IDF v5.5.6 local
  symlink per `AGENTS.md`).
- Date: 2026-12-28.

## Executed command results

### Host configure/build/test

Command:

```bash
cmake -S test -B test/build && cmake --build test/build -j && (cd test/build && ctest --output-on-failure)
```

Exit: `0`.

Observed exact tail:

```text
 11/127 Test  #11: test_rx_jeti ..........................   Passed    0.01 sec
 12/127 Test  #12: test_jeti_telem .......................   Passed    0.05 sec
...
127/127 Test #127: test_ibus_telemetry ...................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 127

Total Test time (real) =  12.61 sec
```

### `tools/target.sh test`

Command: `tools/target.sh test`

Exit: `0`.

```text
Test project /home/felix/Downloads/sensor_converter/test/build
100% tests passed, 0 tests failed out of 127
Total Test time (real) =  12.32 sec
```

### Target-port guard

Command: `python3 tools/tests/test_no_target_port_bindings.py`

Exit: `0`.

```text
Ran 13 tests in 0.029s

OK
```

### Fixed-point gate (pre-existing baseline failure)

Command: `bash tools/check_fixed.sh`

Exit: `1`.

```text
21:static float s_pressurePa;                # main/sensors/barometer.c (float/double)
...
FAIL: float/double in main/sensors
44:#define ACCEL_CAL_STDDEV_Q15 (0.05f * (float)ACCEL_ONE_G_Q15)   # main/sensors/calibration.c (float/double)
...
FAIL: float/double in main/sensors
main/protocol/msp/msp_sensor.c:35:#define PITOT_LPF_RC                  (1.0f / (2.0f * 3.14159265358979323846f * \
main/nav/fw_position.c:116:    /* RAD_2PI * milliHz <= 411775*10100 < 2^32; rcQ16 <= ~1.02e8. */
FAIL: pi or 2*pi defined outside units.h
```

This is the known pre-existing baseline, unrelated to Jeti: float/double in
`main/sensors/barometer.c` and `main/sensors/calibration.c`, and pi grep
matches in `main/protocol/msp/msp_sensor.c:35` and `main/nav/fw_position.c:116`.
No unrelated sensor/nav source or check script was modified to hide it.

### Plan and deviation gates

Commands: `bash tools/check_plan.sh && bash tools/check_deviations.sh`

Exit: `0` (both).

Observed exact summary:

```text
provenance warnings: 34
SUMMARY components=47 checkpoints=43 sessions=47 gaps=0
```

```text
deviations: OK
```

`check_plan.sh` regenerated the tracked `docs/archive/fc/PLAN-STATUS.md`
(`Gaps: 0`). The provenance warnings are advisory-only pre-existing warnings
for other component documents; `gaps=0`.

### Target builds

Commands:

```bash
tools/target.sh build FC_C6_GY87
tools/target.sh build FC_S3_GY87
tools/target.sh build FC_C6_NOGYRO
```

All three exit `0`.

| Target | Exit | Observed final image line |
|---|---:|---|
| `FC_C6_GY87` | 0 | `sensor_converter.bin binary size 0x128350 bytes. Smallest app partition is 0x3e0000 bytes. 0x2b7cb0 bytes (70%) free.` |
| `FC_S3_GY87` | 0 | `sensor_converter.bin binary size 0xeb0d0 bytes. Smallest app partition is 0x3e0000 bytes. 0x2f4f30 bytes (76%) free.` |
| `FC_C6_NOGYRO` | 0 | `sensor_converter.bin binary size 0x121a40 bytes. Smallest app partition is 0x3e0000 bytes. 0x2be5c0 bytes (71%) free.` |

These are build results only; S3 runtime/bench behaviour remains unverified.

### `sil_core`

Command: `cmake --build test/build --target sil_core`

Exit: `0`.

```text
[  0%] Built target fixmath_host
[100%] Built target sil_core
```

### `tools/verify.sh` (stops at pre-existing `check_fixed`)

Command: `bash tools/verify.sh`

Exit: `1`.

Observed end of output:

```text
100% tests passed, 0 tests failed out of 127

Total Test time (real) =  11.91 sec

== check_fixed ==
...
FAIL: float/double in main/sensors
...
FAIL: pi or 2*pi defined outside units.h

== verify summary ==
PASS host ctest
FAIL check_fixed
progress: strict 34/55 (61.8%), achievable 34/52 (65.4%), blocked 3, not applicable 4
verify: FAIL (exit 1)
```

`tools/verify.sh` passed its host ctest step and stopped at the pre-existing
`check_fixed` baseline failure before its IDF build steps. The individually
run C6/S3/NOGYRO builds, `sil_core`, `check_plan.sh`, `check_deviations.sh`
and guard above were therefore run separately.

## Verified / not-verified table

### Verified (host/build only)

| # | Check | Result | Evidence / observation |
|---|---|---|---|
| 1 | Host configure/build | PASS (exit 0) | `cmake -S test -B test/build && cmake --build test/build -j` |
| 2 | Full host ctest | PASS (127/127, exit 0) | Includes `test_rx_jeti` (#11) and `test_jeti_telem` (#12); time 12.61 s |
| 3 | `tools/target.sh test` | PASS (127/127, exit 0) | time 12.32 s |
| 4 | `test_no_target_port_bindings.py` | PASS (13/13, exit 0) | `Ran 13 tests in 0.029s`, `OK` |
| 5 | `check_plan.sh` | PASS (gaps=0, exit 0) | `SUMMARY components=47 checkpoints=43 sessions=47 gaps=0` |
| 6 | `check_deviations.sh` | PASS (`deviations: OK`, exit 0) | no gaps |
| 7 | `FC_C6_GY87` IDF build | PASS (exit 0) | image `0x128350` bytes |
| 8 | `FC_S3_GY87` IDF build | PASS (exit 0) | image `0xeb0d0` bytes; build only |
| 9 | `FC_C6_NOGYRO` IDF build | PASS (exit 0) | image `0x121a40` bytes |
| 10 | `sil_core` build | PASS (exit 0) | `[100%] Built target sil_core` |
| 11 | `check_fixed.sh` | FAIL (exit 1, pre-existing baseline) | Unrelated float/double and pi hits listed above; not hidden or modified |
| 12 | `tools/verify.sh` | FAIL (exit 1) | `PASS host ctest`; `FAIL check_fixed`; stops before IDF steps |

### Not verified (bench / hardware — `missing`)

| # | Bench item | Result | Missing constraint |
|---|---|---|---|
| B1 | 125000 8N1 half-duplex waveform | NOT VERIFIED | `missing`: no logic analyser/oscilloscope capture of 125000 8N1 TX/RX frames and line turnaround on C6/S3 |
| B2 | Open-drain TX + external diode combined single-wire waveform | NOT VERIFIED | `missing`: no bench capture of the shared single-wire bus, TX open-drain drive, or diode isolation/combining node |
| B3 | 500 Hz request-to-response timing (3 ms / 4 ms window) | NOT VERIFIED | `missing`: no hardware timing measurement of request completion → byte read → decode → reply on C6/S3; only host 500 Hz batched model |
| B4 | Real Jeti receiver / EX Bus simulator request-response | NOT VERIFIED | `missing`: no physical receiver or EX Bus simulator connected; no request/description/value exchange observed |
| B5 | Channel decode and failsafe on real receiver link | NOT VERIFIED | `missing`: no real channel frame capture or RX-timeout/failsafe hardware observation |
| B6 | LP UART 125000 with D25 polling gaps and D29 ring-empty `serialTxIdle` | NOT VERIFIED | `missing`: no hardware run of JETIEXBUS on the C6 LP UART; contract allowed only |
| B7 | S3 runtime/bench behaviour | NOT VERIFIED | `missing`: build-only result; no flash/run on S3 board |

Rows B1-B7 are open, not failed: nothing was measured and found out of spec.
No hardware "verified" claim is made by this record.
