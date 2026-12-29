# FC documentation — current entry point

Status: the single entry point for the current FC documentation set.
This file replaces the old programme scheme as the index. It makes no
behavioural claims of its own; each entry below is the authority for its subject.

## 0. Authority

- [AGENTS.md](../../AGENTS.md) — project rules, hardware limits, port model,
  build targets, conventions, AI reading order, toolchain/reference symlinks.
- iNav 8.0.0 source at `tools/reference/inav` (local symlink, see
  `AGENTS.md` §REFERENCE SOURCES) — the
  behavioural reference for every ported symbol, parameter, message and test
  criterion. Cite it by path and line; never cite a clone or a memory of it.
- Evidence records under [`evidence/`](evidence/README.md) — measurements and
  bench captures. A claim without a record here is not closed.

Engineering rules: [engineering-rules.md](engineering-rules.md) is mandatory for
every agent and every task.

## 1. Current contracts and entry points

| Subject | Document |
|---|---|
| Interface index, acceptance matrix, decisions | [03-interface-and-acceptance.md](03-interface-and-acceptance.md) |
| Acceptance ledger (source of truth for checkpoint state) | [acceptance.yaml](acceptance.yaml) |
| Coordinate frames, signs, units | [02-coordinate-and-units.md](02-coordinate-and-units.md) |
| Component contracts and index | [components/README.md](components/README.md) |
| Scheduler, task map, control-slot cost | [task-scheduling-remediation.md](task-scheduling-remediation.md) |
| Port-fidelity findings and remediation record | [port-fidelity-findings.md](port-fidelity-findings.md) |
| Verifying a port by executing iNav | [inav-oracle-verification.md](inav-oracle-verification.md) |
| Evidence store and layout | [evidence/README.md](evidence/README.md) |
| Evidence index for the control-config remediation | [evidence/index.md](evidence/index.md) |

UART and port model:

- [uart-port-decoupling.md](uart-port-decoupling.md) — runtime port/protocol
  binding, multi-instance model.
- [uart-half-duplex-design.md](uart-half-duplex-design.md) — communication mode
  versus physical layer.
- [uart-use-cases.md](uart-use-cases.md) — deployment profiles.
- [pin-resource-architecture.md](pin-resource-architecture.md) — pin
  capability, request and allocation.
- [jeti-exbus-telemetry-design.md](jeti-exbus-telemetry-design.md) — Jeti EX Bus
  telemetry port scheme (JETIEXBUS RX link + Ex Telemetry responder) implemented
  on the shared 125000 8N1 half-duplex link; host tests and C6/S3/NOGYRO builds
  pass, bench items unverified. Component contracts:
  [components/r4-rx-jetiexbus.md](components/r4-rx-jetiexbus.md),
  [components/p5-jeti-ex-telemetry.md](components/p5-jeti-ex-telemetry.md);
  evidence: [evidence/jeti/2026-12-28-jeti-exbus-implementation.md](evidence/jeti/2026-12-28-jeti-exbus-implementation.md).
- [ble-msp-transport-design.md](ble-msp-transport-design.md) — BLE as a
  VCP-type serial port: 3-minute connectable window after boot, connection
  never times out, any disconnect re-arms the window; Stage 1 binds MSP and is
  CLI-exposed only, Stage 2 adds persisted/MSP2-exposed configurable function;
  advertising name is the persisted CraftName (TARGET name when unset); CLI
  keeps the existing single-instance, armed-block rule. Stage 1 is implemented
  and board-validated on `FC_C6_GY87` (Android, Windows 11 26H2/AX210 and
  iPhone SpeedyBee connect and subscribe); Windows requires a non-empty scan
  response. S3 board
  validation is pending. Evidence:
  [evidence/rf/ble-msp-c6-2026-12-03.md](evidence/rf/ble-msp-c6-2026-12-03.md).

iNav surface compliance:

- [inav-cli-compat.md](inav-cli-compat.md) — CLI compatibility policy.
- [inav-msp-cli-alignment.md](inav-msp-cli-alignment.md) — **historical
  snapshot** (commit `619f73c`, 2026-11); not current parity status. Use
  `msp-conformance.md`, `surface-matrix.md` and `components/p1-msp-fc.md`.
- [msp-conformance.md](msp-conformance.md) — MSP conformance, page by page.
- [surface-matrix.md](surface-matrix.md) — configuration surface matrix
  (kernel / CLI / MSP).
- [config-surface-policy.md](config-surface-policy.md) — rules against inventing
  configuration surface.
- [port-deviations.md](port-deviations.md) — hardware-forced substitutions with
  their equivalence tests.
- [inav-8.0-business-logic-differences.md](inav-8.0-business-logic-differences.md)
  — **historical code-review checklist snapshot (2026-11-19)**; retained for
  provenance and unresolved-gap tracking, not a current parity claim. Current
  behaviour is owned by the component contracts, `port-deviations.md` and
  `inav-implementation-differences.zh-CN.md`.
- [inav-implementation-differences.zh-CN.md](inav-implementation-differences.zh-CN.md)
  — Chinese overview of firmware and hardware implementation differences from
  iNav (multi-RX instances, disarmed throttle servo override, fixed-point/no
  FPU, UART half-duplex and external circuit guidance).

GNSS:

- [gnss-requirements-inventory.md](gnss-requirements-inventory.md)
- [gnss-acceptance-tests.md](gnss-acceptance-tests.md)
- [gnss-conformance-matrix.md](gnss-conformance-matrix.md)
- [gnss-consumer-acceptance.md](gnss-consumer-acceptance.md)

Platform and deployment:

- [../hardware_design.md](../hardware_design.md) — board, pins, port roles.
- [../esp32s3_supermini_platform.md](../esp32s3_supermini_platform.md) — S3
  platform (wired and building; old runtime claims — build size, flash,
  240 MHz, 100 Hz, load — are unverified per `AGENTS.md`, re-verify before
  treating as facts).
- [partition-layout.md](partition-layout.md) — flash table, 4 MiB, no OTA.
- [provisioning.md](provisioning.md) — post-erase bench provisioning.
- [adc-support-design.md](adc-support-design.md) — iNav ADC voltage/current sampling, channel mapping, CLI/MSP calibration (its 9-slot/TARGET_OUTPUT_SLOTS and storage-34 notes are historical; current output model is `candidate-output-model-design.md`).

Open work and history:

- [performance-audit.md](performance-audit.md) — **historical audit baseline
  (2026-11-27)** of performance debt: IRAM/flash placement, 64-bit division,
  string-keyed parameter lookup, soft-float, blocking I/O, scheduler load
  accounting. Its 100 Hz measurements predate the `looptime`-driven default
  control rate (200 Hz, 2026-12-01); do not quote it as a current measurement.
- [performance-remediation-plan.md](performance-remediation-plan.md) —
  implementation plan derived from the audit: measurement harness, IRAM/DRAM
  placement, parameter caching, fixed-point replacement, blocking-I/O removal,
  with per-phase acceptance gates. Phase 0–7 are applied; remaining items
  (G-1 `check_fixed.sh`, scheduler `age` division, Phase 3 div64 revert, Phase 8
  flags) are tracked in plan §8 and
  [evidence/performance/gap-check-2026-12-01.md](evidence/performance/gap-check-2026-12-01.md).
- [i2c-scheduling-improvement-plan.md](i2c-scheduling-improvement-plan.md) —
  **historical plan snapshot** for I2C scheduling/error handling; P0–P2 were
  implemented, P3 not implemented, and its pre-refactor single-task/100 Hz
  scheduling description is superseded by `task-scheduling-remediation.md`.
- [fix-list.md](fix-list.md) — historical defect log. It is a log, not current
  status: behaviour lives in the code and the component contracts.
- [handoff/2026-11-20-ibus-rth-analysis.md](handoff/2026-11-20-ibus-rth-analysis.md)
  — **historical analysis snapshot** for autonomous-waypoint RTH and the iBUS
  RX/telemetry path; later JETI/iBUS implementation changes supersede parts of
  it. No open hardware claim should be based on it alone.

Other current notes and analyses: [altitude-z-estimator-gap.md](altitude-z-estimator-gap.md),
[osd-renderer-gap.md](osd-renderer-gap.md), [sign-direction-audit.md](sign-direction-audit.md),
[failsafe-chain-design.md](failsafe-chain-design.md),
[gps-provider-8.0-alignment-plan.md](gps-provider-8.0-alignment-plan.md),
[s3-platform-float-kernel-plan.md](s3-platform-float-kernel-plan.md),
[ram-code-fastmem-memo.md](ram-code-fastmem-memo.md),
[candidate-output-model-design.md](candidate-output-model-design.md) (current
candidate S output model, Rev 4),
[fc-c6-nogyro-design.md](fc-c6-nogyro-design.md) (**superseded historical
proposal** for `FC_C6_NOGYRO`; current target is `main/targets/FC_C6_NOGYRO.h` +
`candidate-output-model-design.md`),
[motor-config-esc-rpm-design.md](motor-config-esc-rpm-design.md) (implemented;
see status note),
[blackbox-internal-flash-draft.md](blackbox-internal-flash-draft.md) (draft, not implemented).

Superseded issue logs, transport memos, early feasibility studies and platform
evaluations are archived under [`../archive/`](../archive/README.md); they are
not current contracts. In particular, the old `cli-issues.md`,
`configurator-issues.md`, `bench-issues.md`, `inter-board-link-notes.md`,
`ble-msp-transport-memo.md`, `s3-float-kernel-feasibility.md`,
`round-2026-11-13-rules-and-scope.md` and
`failsafe-chain-implementation-plan.md` moved there in this documentation
cleanup.

## 2. Current task and rate table

Verified against `main/fc_main.c` on 2026-12-29; base analysis in
[task-scheduling-remediation.md](task-scheduling-remediation.md) §2 (applied
2026-11-18; `FC_C6_GY87`). The control rate follows the `looptime` parameter at
boot (default 5000 us = 200 Hz; scheduler 1 kHz ceiling).

| Task | Rate | Priority (iNav value) |
|---|---:|---|
| `imu` | 250 Hz | REALTIME (18) |
| `sensor-slow` | 50 Hz | MEDIUM (3) |
| `nav` | 100 Hz | REALTIME (18) |
| `control` | 200 Hz (`looptime`, default 5000 us) | REALTIME (18) |
| `serial` | 100 Hz | LOW (1) |
| `servo-trim` | 10 Hz | LOW (1) |
| `battery` | 50 Hz | MEDIUM (3) |
| `telemetry` | 100 Hz | IDLE (0) |
| `rx-ibus` | 1 kHz (only with an IBUS serial RX port) | HIGH (5) |
| `ibus-telemetry` | 1 kHz (only with `PORT_FUNCTION_TELEMETRY_IBUS` and no IBUS serial RX port) | HIGH (5) |
| `ibus-master` | 1 kHz (only with `PORT_FUNCTION_IBUS_MASTER`) | MEDIUM (3) |
| `rx-jeti` | 500 Hz (only with a JETIEXBUS serial RX port) | HIGH (5) |
| `housekeeping` | 10 Hz | HIGH (5) |

`rx-ibus` and `ibus-telemetry` are mutually exclusive at boot: they run the
same 1 kHz service (`rxIbusSlot`) under the role name that matches the active
port usage, and `rx-ibus` also services a standalone telemetry port when an
IBUS RX provider is active. `rx-jeti` is registered only when the boot-resolved
receiver provider is `JETIEXBUS`; `ibus-master` only with an IBUS master port.

The scheduler table holds 9 unconditional tasks and up to 3 conditional tasks
(`rx-ibus` or `ibus-telemetry`, `ibus-master`, `rx-jeti`), within the
12-task scheduler ceiling.
When a standalone `PORT_FUNCTION_TELEMETRY_IBUS` port is active with no IBUS
serial RX provider, the task is named `ibus-telemetry`. `nav` is registered
before `control` at the same
rate and priority; the dispatcher runs the earliest overdue REALTIME deadline
first and keeps the first match, so `nav` publishes the setpoint that the same
tick's `control` run consumes.

## 3. Historical bench facts (2026-11-18; not current measurements)

> These are historical captures for the 2026-11-18 image. Image sizes, the
> 100 Hz control rate and load figures below are **not current facts**; current
> code defaults to `looptime=5000 us` (200 Hz control) and AGENTS.md forbids
> quoting old build sizes as current. The performance-debt audit and reported
> baseline are in [`performance-audit.md`](performance-audit.md).

### 3.1 O2 capture (historical 2026-11-18 image)

The 2026-11-18 image was built at `-O2`
(`CONFIG_COMPILER_OPTIMIZATION_PERF=y`, set in `sdkconfig.defaults`); the
bootloader stays `-Os` (`CONFIG_BOOTLOADER_COMPILER_OPTIMIZATION_SIZE=y`).
All figures in this subsection are from that historical build, not from the
current tree.

Historical image sizes: `FC_C6_GY87` 656080 B; `FC_S3_GY87` 609840 B. The S3
target was flashed on 2026-11-19 and reported booting to the CLI at 240 MHz;
per current `AGENTS.md`, all S3 runtime claims remain unverified and must be
re-measured. S3 `control` was 100 Hz in the 2026-11-19 capture by anchoring
shard deadlines; the residual `control late ticks` count is recorded in
`evidence/ESP32S3/bringup/p02-flash-240.md`.

Board ESP32-C6FH4, `/dev/ttyACM0`, image 656080 B, flashed 2026-11-18,
MAC `c8:da:29:0b:54:54`.

- `status`: System load 56%, cycle time ~4186.
- Three 1 s `tasks` windows, per-task CPU-share range:
  `imu` 23.8–24.0%, `nav` 9.4–9.5%, `control` 12.6–12.9%, `serial` 0.6%,
  `servo-trim` 0.1–0.2%, `battery` 1.1–1.3%, `telemetry` 0.2%,
  `rx-ibus` 4.8–5.1%, `housekeeping` 1.3–1.4%.
- Zero `nav` and zero `control` overruns across the three windows; `rx-ibus`
  carries 2 cumulative overruns since `schedulerStart()`.
- `sched_periodic` stack free: 4648–6004 B.
- `control late ticks` 0 (the line was not printed).
- **`control` 12.6–12.9% is below the < 15% acceptance target: the target is
  met on this image.** The O2 build initially exposed an OSD
  `formatWindSpeed` range warning; a defensive `if (ptr > 0)` guard was added
  and host tests pass 103/103.
- The build is **not HIL- or flight-verified**: the board was flashed, but no
  HIL RTH run was performed.

Record: `docs/fc/evidence/port/2026-11-18-o2.md`.

### 3.2 Post-nav-rate capture — historical (`-Og`, 100 Hz `nav`)

Labelled historical, not the current image. This `-Og` build (System load 61%,
cycle time 4689) measured `imu` 24.0–24.2% (interval 2.96–3.85 ms),
`sensor-slow` 2.1–2.3%, `nav` 12.4–12.6% (interval 9.23–10.72 ms), `control`
15.3–15.5% (interval 9.15–10.93 ms), `serial` 0.6%, `servo-trim` 0.1–0.2%,
`battery` 1.2–1.3%, `telemetry` 0.2%, `rx-ibus` 3.0–3.2%, `housekeeping`
1.3–1.4%; zero `nav`/`control` overruns, `rx-ibus` 1 cumulative
overrun, `sched_periodic` stack free 4788 B. Image `0xa4ee0` (675552 B); S3
`0x9cb10` (641808 B). On that image `control` was above the < 15% target. It is
superseded by the O2 image in §3.1 and does not describe the current build.
Record: `docs/fc/evidence/port/2026-11-18-nav-rate.md`.

### 3.3 Pre-nav-rate capture — historical (`-Og`, 10 Hz nav)

Labelled historical, not the current image: System load 48%, control slot
14.7% / 14.8% and `servo-trim` 0.2% come from a **pre-nav-rate `-Og` capture
(10 Hz nav)**. Control had zero overruns and `servo-trim` zero overruns; one
cumulative `rx-ibus` overrun.
Record: `docs/fc/evidence/port/2026-11-18-scheduler.md`.

Measurements are recorded in
[task-scheduling-remediation.md](task-scheduling-remediation.md) §3 and the
evidence store; treat the record, not this summary, as the source.

## 4. Historical — not current

- [archive](../archive/README.md) holds superseded plans, audits, milestone
  documents and design schemes. Archived files carry a historical header and
  are frozen records.
- [evidence/](evidence/README.md) holds measurement records; records stay valid
  as records even when the code moves on.
- [logic-audit/](logic-audit/) holds the CLI/logic comparison records.
- [alignment/](alignment/) holds the MSP alignment result records.

None of these is a current source of behaviour. When an archived or evidence
document and a current contract disagree, the current contract and the code win,
and the evidence record is cited for what was measured at that time.