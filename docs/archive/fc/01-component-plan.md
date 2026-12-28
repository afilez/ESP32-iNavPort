> Historical record. Superseded; not a current source.

# Component and Parallel Work Plan

Status: draft for approval
Parent: `docs/fc_development_scheme.md` (program scheme)
Companion: `docs/fc/v0-bringup.md` … `docs/fc/v5-navigation.md`

The milestone documents are ordered by delivery. This document orders the work
by **component**, so independent parts can proceed in parallel and meet at
frozen interfaces.

---

## 1. Purpose

Six sequential milestones do not describe how the work is actually built. A
flight controller has parts that share almost nothing:

- pure math that runs on a host,
- protocol and storage code that runs on a host,
- hardware bring-up that needs the board,
- integration that needs both.

This plan separates those parts, fixes their interfaces early, and assigns
them to parallel layers. It does not change scope or acceptance; it changes
the order of construction.

### 1.1 Provenance of the public surface

The component contracts follow one rule: **iNav-shaped, ported from iNav**.
Every public symbol in a component's §3 must cite iNav 8.0.0 under
`tools/reference/inav/src/main/<path>:<line>` in its `## 0. Provenance` table
(`docs/fc/components/README.md` §0). Aligning the public surface with iNav keeps
a stock Configurator, `set` command or MSP client working against this
firmware. The implementation is ported from iNav as well: both trees are
GPL-3.0, so there is no clean-room constraint, and a re-implementation that
does not cite the reference is the defect this rule prevents. A component
document without that section is not ready
for implementation. Citations to the legacy `tools/reference/inav-7.1.0-rc1/` tree are accepted only
when explicitly labelled iNav 7.1.0-RC1; that tree is not the 8.0 baseline.

---

## 2. Component model

Each component has a single owner, a header contract, and a host test where
possible. `HW` means the component needs the board to verify.

### 2.0 Foundation

| ID | Component | Responsibility | Depends on | Host test | HW | Milestone |
|---|---|---|---|---|---|---|
| F1 | Fixed-point core | libfixmath vendoring, Q15/Q30/Q16.16 adapters, normalise, Euler | — | yes | no | V1 |

F1 is not a normal component. It is the only fixed-point implementation and
its gate (G-F1) blocks L0.

### 2.1 Build and platform

| ID | Component | Responsibility | Depends on | Host test | HW | Milestone |
|---|---|---|---|---|---|---|
| B1 | Target binding | Kconfig, `target_config.h`, `platform_def.h`, CMake | — | build | no | V0 |
| B2 | Test registration | `enable_testing`, `add_test`, per-component binaries | B1 | yes | no | V0 |
| H1 | I2C HAL | bus init, probe, read/write | B1 | mock | yes | V0 |
| H2 | Console HAL | USB Serial/JTAG byte stream | B1 | mock | yes | V0 |
| H3 | Scheduler | periodic callback, monotonic time | B1 | fake clock | yes | V0 |
| H4 | UART GNSS accessors | port 1 read/write, buffer size | B1 | mock | yes | V0 |
| H5 | Output HAL | existing `hal_pwm` (no change) | — | mock | yes | V0 |
| H6 | WS2812 status LED | RMT backend, state-to-colour map, brightness, write-on-change | B1, H3 | mock | yes | V0 |

### 2.2 Sensors

| ID | Component | Responsibility | Depends on | Host test | HW | Milestone |
|---|---|---|---|---|---|---|
| S1 | MPU6050 | init, 14-byte burst, raw Q15 | H1 | mock | yes | V0 |
| S2 | BMP180 | ID, calibration, conversion state machine | H1 | mock | yes | V0 |
| S3 | QMC5883L / HMC5883L | probe, 6-byte burst | H1 | mock | yes | V0 |
| S4 | Sensor bus | schedule, counters, health | S1-S3, H3 | yes | yes | V0 |

### 2.3 Math and attitude

| ID | Component | Responsibility | Depends on | Host test | HW | Milestone |
|---|---|---|---|---|---|---|
| M1 | Attitude math | LPF, rate limit, centidegree wrap (no arithmetic primitives) | F1 | yes | no | V1 |
| M2 | Quaternion | normalise, rotate, integrate | M1 | yes | no | V1 |
| M3 | Mahony filter | complementary filter | M2 | yes | no | V1 |
| M4 | Attitude service | 500 Hz orchestration, seqlock snapshot | F1, M3, S4, H3 | yes | yes | V1 |

### 2.4 Protocol and ground station

| ID | Component | Responsibility | Depends on | Host test | HW | Milestone |
|---|---|---|---|---|---|---|
| P1 | MSP FC handlers | command dispatch on existing parser/encoder | M4 (later), B2 | yes | no | V1 |
| P2 | Console router + CLI | `$M`/`$X` vs text line; line command dispatch | H2, P1 | yes | yes | V0 |
| P3 | Bridge base | existing MSP airspeed, CRSF rx, CRSF telemetry | — | yes | yes | V0 |
| P4 | CRSF attitude telemetry | 0x1E frame | P3, M4 | yes | yes | V5 |

### 2.5 Config, storage, calibration

| ID | Component | Responsibility | Depends on | Host test | HW | Milestone |
|---|---|---|---|---|---|---|
| C1 | Parameter table | typed entries, get/set, bounds | B2 | yes | no | V2 |
| C2 | Storage | NVS on C6, file on host, versioned blob | C1 | yes | yes | V2 |
| C3 | Calibration | gyro bias, six-face accel | S4, C1 | yes | yes | V3 |
| C4 | Magnetometer calibration | sphere fit, matrix | S3, C1 | yes | yes | V3 |

### 2.6 Control and output

| ID | Component | Responsibility | Depends on | Host test | HW | Milestone |
|---|---|---|---|---|---|---|
| O1 | PID | rate/angle loops, anti-windup | M1 | yes | no | V4 |
| O2 | Mixer | source/rate/offset/reverse/neutral | F1, L0 `setpoint.h` | yes | no | V4 |
| O3 | Output layer | `rc_output` with mode select | O2, H5, `rc_channels.h` | yes | yes | V0/V4 |
| O4 | Failsafe | health aggregation to a request | `rc_channels.h` | yes | no | V4 |
| O5 | Control service | 100 Hz loop, mode dispatch | O1, O2, M4 | yes | yes | V4 |

### 2.7 Navigation

| ID | Component | Responsibility | Depends on | Host test | HW | Milestone |
|---|---|---|---|---|---|---|
| N1 | NMEA parser | GGA/RMC/VTG, checksum | H4 | yes | yes | V5 |
| N2 | UBX config | version poll, CFG sequence, NAK fallback | H4, N1 | yes | yes | V5 |
| N3 | Position | int32 cm local frame, velocity | N1 | yes | no | V5 |
| N4 | Waypoint | bearing, distance, cross-track | N3 | yes | no | V5 |
| N5 | Navigation FSM | MANUAL/WP/RTH/LOITER | N3, N4, O5 | yes | yes | V5 |
| N6 | Altitude hold | baro loop, climb command | S2, O5 | yes | yes | V5 |

### 2.8 Test infrastructure

| ID | Component | Responsibility | Depends on | Host test | HW | Milestone |
|---|---|---|---|---|---|---|
| T1 | Mock I2C | scripted ACK/NACK and register maps | B2 | — | no | V0 |
| T2 | Fake clock | deterministic `platformMicros` / `platformMillis` | H3 | — | no | V0 |
| T3 | SIL harness | fixed-step replay, scenario driver | M1-M3, O1-O2, N3-N5 | — | no | V1/V5 |
| T4 | Float reference | attitude and navigation reference | M1-M3, N3-N5 | — | no | V1 |

---

## 3. Dependency graph

```
F1 ──> M1, M2, M3, O1, O2, N3, N4

B1 ──> B2 ──> T1, T2
 │
 ├──> H1 ──> S1, S2, S3 ──> S4 ──> M4 ──> O5 ──> N5
 ├──> H2 ──> P2 ──> P1 ──> M4
 ├──> H3 ──> S4, M4, O5, H6
 ├──> H4 ──> N1 ──> N2, N3 ──> N4 ──> N5
 └──> H5 ──> O3

M1 ──> M2 ──> M3 ──> M4
M1 ──> O1, O2 ──> O5
C1 ──> C2
S4 ──> C3, O4
S3 ──> C4
```

Read the graph as "left must freeze before right starts". A component may be
developed against a header before its dependency is finished, using the mock
from T1/T2.

---

## 4. Layer 0 — contract freeze

L0 is the only serial layer: it creates the headers every later layer is
generated against.

Deliverables:

| Item | Contents |
|---|---|
| `hw/hal_i2c.h` | config struct, probe, read, write |
| `hw/hal_console.h` | byte in/out, line feed |
| `hw/platform.h` | `platformPeriodicStart`, `platformMicros` (added to existing) |
| `main/sensors/*.h` | sample structs, init/read signatures |
| `main/math/fixed.h` | types and operations |
| `main/attitude/*.h` | quat, Mahony, snapshot |
| `main/config/param.h` | parameter types and table entry |
| `main/control/*.h` | setpoint, PID, mixer, output mode |
| `main/nav/*.h` | fix, position, waypoint, FSM |
| `test/CMakeLists.txt` | `enable_testing`, `add_test`, per-component targets |
| Numeric ranges | every parameter in every frozen header has min/max/resolution recorded in component doc §3.1 |
| Failure-path tests | every fallible function has a failing-input case in component doc §7 |
| Fault injection | O3 and O4 list an injection matrix (RC loss, stale IMU, invalid setpoint, ARM bounce) and test it |
| Plan convergence | `tools/check_plan.sh` exits 0; no RANGES, FAILURE-TEST, SEGMENTS, REF or COUNT gap remains |

Rules:

- A header in this list is frozen for the build. Changes require a note in
  this plan and a rebuild of every affected layer.
- Every header ships with a stub implementation that compiles and links, so
  no layer waits on another layer's internals.
- Units and ownership are stated in the header, not left to the implementation.
- `test/CMakeLists.txt` registers every stub as a test target, so the harness
  exists before the first real component.

Exit: `idf.py build` passes with stubs, `ctest` runs every stub target, and
every header compiles in isolation.

---

## 5. Layer model

Each layer is generated in parallel internally, accepted as a layer, then
assembled into the layer above.

| Layer | Name | Components | Exit gate |
|---|---|---|---|
| L-1 | Foundation | F1 (libfixmath plus adapters), bootstrap items | G-F1 |
| L0 | Contracts | headers, stubs, test harness, mocks (T1, T2) | build + ctest stubs |
| L1 | Leaves | M1, H1, H2, H3, H4, H5, H6, C1, O1, O2, N1, N3, N4 | per-component tests + contract tests |
| L2 | Composites | M2, M3, S1, S2, S3, C2, O3 (MANUAL), O4, N2, P2, P3 | composite tests + bridge regression |
| L3 | Services | M4, S4, C3, C4, O5 | service acceptance + HIL |
| L4 | Application | P1, N5, N6, P4, T3, T4 | Configurator + SIL mission |
| L5 | Final assembly | `FC_C6_GY87` integration, bridge regression, HIL, flight | V0-V6 acceptance |

Rules:

- A layer may include only headers from lower layers, with one exception: a
  composite may include a same-layer component it composes (`O3 -> O2`,
  `O5 -> M4/O3`, `M4 -> S4`). The composed header is frozen first, and the
  direction is the acyclic order in §3. A cycle is a contract defect.
- Components inside a layer never include each other's private headers.
- Generation may overlap across layers as soon as the needed dependency
  headers are frozen. Only **acceptance** is ordered: layer N+1 cannot be
  accepted before layer N.
- A failing component is regenerated alone. A failing contract goes back to
  L0 and invalidates every layer that used it.
- A layer is accepted on captured evidence, not on a claim.

### 5.1 Layer contents

| Layer | Components | Count |
|---|---|---|
| L-1 | F1 | 1 |
| L0 | B1, B2, T1, T2 | 4 |
| L1 | M1, H1, H2, H3, H4, H5, H6, C1, O1, O2, N1, N3, N4 | 13 |
| L2 | M2, M3, S1, S2, S3, C2, O3 (MANUAL), O4, N2, P2, P3 | 11 |
| L3 | M4, S4, C3, C4, O5 | 5 |
| L4 | P1, N5, N6, P4, T3, T4 | 6 |
| L5 | integration, regression, HIL, flight | — |

Total: 1 + 4 + 13 + 11 + 5 + 6 = 40 components.

P2 (console router) and P3 (bridge base) are thin shims over existing code but
are accepted as full L2 components because they own a header and a test.

A layer is generated **by segment**, not by component: one segment is one
subagent session (`05-single-session-generation.md`).

### 5.2 Session map

40 components, 45 sessions. One session = one segment = one subagent task.

| Layer | Sessions |
|---|---|
| L-1 | 3 (F1a, F1b, F1c) |
| L0 | 4 |
| L1 | 13 |
| L2 | 13 (O3 and N2 split) |
| L3 | 5 |
| L4 | 7 (N5 split) |
| L5 | 1 (integration, not a component segment) |

45 development sessions plus 1 integration session.
Multi-session components: F1 (3), O3 (2), N5 (2), N2 (2). The other 36
components are single-session. The authoritative per-component count and the
segment ids are the `Sessions` column in `docs/fc/components/README.md` §2 and
the §10 table in each component document.

The main session dispatches, re-runs the recorded commands and closes the
batch. It never implements a component; no planning step assumes that one main
session writes the tree.

---

## 6. Integration points and regression

| Point | What is combined | Regression that must stay green |
|---|---|---|
| I1 | S4 + bridge base | CRSF channels, MSP airspeed, 0x0A telemetry, PWM safe |
| I2 | M4 + P1 | Configurator orientation |
| I3 | C1/C2 + all | parameter round-trip |
| I4 | O3 + O5 | bridge passthrough unchanged; FC MANUAL equals mixer on RC axes |
| I5 | N5 + O5 | SIL mission and RTH |

Every integration point runs the full host test suite plus the bridge
regression before it is accepted.

---

## 7. Generation pipeline

Every component is generated by one or more segments, one segment per subagent
session. Dispatch procedure and prompt template:
`docs/fc/06-generation-runbook.md`.

| Step | Input | Output | Gate |
|---|---|---|---|
| Contract task | component doc §3 | header, stub, test skeleton | compiles and links |
| Segment task | component doc §10 row + frozen headers | code, tests, record | segment tests pass |
| Component assembly | all segments of one component | component test binary | component tests pass |
| Layer assembly | accepted components + lower-layer stubs | linked test binary | assembly tests pass |
| Layer acceptance | layer evidence | layer record | §5 gate |
| Final assembly | all accepted layers | `FC_C6_GY87` image | V0-V6 acceptance |

Submission rules:

- One segment is one subagent session, with the whitelist and 10k-token input
  budget of `05-single-session-generation.md`.
- A segment reads only its component document, `02` §6-§7, its frozen headers
  and its own test. Program and milestone documents are out of scope.
- A segment that cannot finish inside the budget is split by updating §10 of
  the component document first; the session is not extended.
- A segment may modify only its own source file, its own test, and a
  source-list patch for the B1 owner.
- A segment may not modify a frozen header. A contract gap is reported, not
  patched.
- A segment returns build output, test output and a handoff record. No
  evidence means the segment is not complete.
- A failed segment is regenerated alone; the rest of the layer continues.
- Every component has exactly one `component complete` record before its layer
  assembly starts.

Conflict surface:

| Surface | Owner |
|---|---|
| Headers under `hw/`, `main/*/*.h` | L0 |
| `main/CMakeLists.txt`, `main/Kconfig.projbuild` | B1 |
| `main/rc/rc_output.c` | O3 |
| `main/main.c`, `main/fc_main.c` | integration owner from V0.0 onward |
| `test/CMakeLists.txt` | B2 |

Batch accounting:

| Batch | Contents | Parallel segments |
|---|---|---|
| 0 | L-1 foundation: F1, bootstrap items | F1 = 3 segments + bootstrap |
| 1 | L0 contracts and stubs | 4 |
| 2 | L1 leaves | 13 |
| 3 | L2 composites | 13 (O3, N2 split) |
| 4 | L3 services | 5 |
| 5 | L4 application | 7 (N5 split) |
| 6 | L5 final assembly | 1 |

Segment count: 36 single-segment components + F1 (3) + O3 (2) + N5 (2) +
N2 (2) = 45 segments. Parallelism is per segment; wall-clock is segment
generation plus verification time.

L2-L4 generation may overlap L1-L3 acceptance when their headers are frozen.

---

## 8. Exit criteria per layer

| Layer | Exit |
|---|---|
| L-1 | G-F1 passes; bootstrap items complete (`04-foundation-bootstrap.md`) |
| L0 | headers frozen, stubs link, every stub target runs, isolation compile |
| L1 | every component test passes; contract mocks exercise success and failure |
| L2 | composite tests pass; MANUAL bridge regression green |
| L3 | service tests pass; 500 Hz attitude; calibration residuals; control step |
| L4 | Configurator parses; SIL mission and RTH pass |
| L5 | V0-V6 acceptance lists complete with captured evidence; flight test |

---

## 9. Parallelization risks

| Risk | Impact | Mitigation |
|---|---|---|
| F1 numerical defect | every loop wrong, hard to localise | G-F1 exhaustive and reference tests; independent numerical review; frozen libfixmath version |
| Contract drift between layers | layer invalidation | L0 freeze; a gap is reported, not patched |
| `main/CMakeLists.txt` edits | merge conflicts | B1 single owner; tasks submit source-list patches |
| `rc_output.c` edits | bridge regression | O3 single owner; O5 adds calls, never logic |
| Host mocks diverge from hardware | integration surprises | T1/T2 owned by L0; HIL compares against real devices |
| One board bottleneck | hardware layers blocked | generate and test L1-L4 on host; board time only for L3/L5 |
| A layer accepted on a weak test | defect propagates | gate requires captured evidence, not assertions |
| Context overflow in a generation session | truncated contract, silent drift | one segment per session; 10k input budget; split before extending (`05`) |
| Handoff loss between segments | rework and contradiction | mandatory record per segment; later sessions read the record, not a transcript |

---

## 10. Relationship to milestones

Milestones are delivery checkpoints; components are work units. A component
can be finished before its milestone and held behind the frozen interface.

| Milestone | Components that must be complete |
|---|---|
| V0 | B1, B2, H1-H5, S1-S4, P2, P3, O3 (MANUAL), T1, T2 |
| V1 | F1, M1-M4, P1, T3, T4 |
| V2 | C1, C2 |
| V3 | C3, C4 |
| V4 | O1-O5 |
| V5 | N1-N6, P4 |
| V6 | N4, N5, N6, O3, O4, O5 extended at kickoff; no new component id until then |

This table is the bridge between the parallel plan and the milestone
acceptance lists.
