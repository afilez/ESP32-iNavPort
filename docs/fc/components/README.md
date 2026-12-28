# Component Design Documents

Status: current component index
Parent: `docs/fc/03-interface-and-acceptance.md` (current contract); historical component plan: `docs/archive/fc/01-component-plan.md`
Binding conventions: `docs/fc/02-coordinate-and-units.md`

One document per component. A component document is the contract for the
generation task that produces it: header, behaviour, errors, tests, evidence.

---

## 0. Provenance

This project is **iNav-shaped, and its implementation is ported from iNav**.
Both trees are GPL-3.0 (`COPYING`); porting code, parameter tables and
behaviour is permitted and is the intended method. There is no clean-room rule.
What is required is that the port stays traceable:

- every public symbol and every ported behaviour cites its iNav 8.0.0
  definition (`tools/reference/inav/<path>:<line>`) or is recorded as a deviation with its
  reason and its effect on behaviour;
- a deviation is accepted only when the iNav behaviour is wrong for this
  hardware, and the record says what changes for the caller, the tuning
  parameters and the tests.

An implementation that neither ports the reference nor records the deviation
is out of contract. Behaviour must be specified before it is implemented: a
parameter that appears in the table has to be consumed, or be listed as not
applicable with a reason.

Every public symbol in a component's §3 — type names, struct field names, macro
names, parameter names, CLI grammar, MSP message and payload layout, and enum
spellings — needs one row in a provenance table:

| Public symbol | iNav reference (path:line) | Difference |
|---|---|---|
| `quat_t.q0` | `tools/reference/inav/src/main/common/quaternion.h` | same spelling and order |
| `mixerChannel_t` | — | `CUSTOM`; `D8`, no iNav counterpart |

The `iNav reference` column is a path under
`tools/reference/inav/src/main/` (the local iNav 8.0.0 symlink, see
`AGENTS.md` §REFERENCE SOURCES) followed by `:line` (for example
`tools/reference/inav/src/main/flight/pid.h:83`). Every row cites the local iNav 8.0.0 tree; do not add a second reference tree. The row must point at the definition or the documentation of the
symbol, not at a call site. The `Difference` column is
`same`, `rename`, `reshape` (with the difference named), or `CUSTOM` (with the
`AGENTS.md` line or the `D<n>` decision that justifies it).

Rules:

- `NOT_APPLICABLE` is a valid table body for a component with no user-visible
  surface; the row must name why (platform layer, engineering layer, or test
  scaffold).
- An `INVENTED` symbol may not ship. Either align the name, grammar or layout
  with iNav, or record it as `CUSTOM` in the decision record
  (`03-interface-and-acceptance.md` §4) with the reason it differs.
- A component document that lacks this section is not ready for implementation.

---

## 1. Naming and template

File name: `<id>-<slug>.md`, lower case, e.g. `h1-hal-i2c.md`.

Every document uses the same sections:

```
# <ID> — <Name>
Status / Layer / Milestone / Depends on

## 0. Provenance
## 1. Purpose
## 2. Responsibilities
## 3. Interface            (header path, types, signatures, units, ranges)
## 4. Behaviour            (rules, ordering, state)
## 5. Error handling
## 6. Resource budget
## 7. Tests                (unit, contract, integration)
## 8. Acceptance evidence
## 9. Open questions
## 10. Generation segments
```

Rules:

- The interface section is normative. A generated implementation that differs
  from it is rejected even if its tests pass.
- Units and signs come from `02-coordinate-and-units.md`; do not restate a
  different convention.
- `float`/`double` are forbidden in `main/math`, `main/attitude`,
  `main/control` and `main/nav`.
- A component may include only headers from lower layers and its own.
- Every document names the layer gate it must pass (L-1 through L5).

---

## 2. Index

`Sessions` is the number of subagent sessions. `1` means the whole component
fits one session; a value above 1 lists the segments in §10 of that document.
The main session never implements a component (see §5).

| ID | Document | Layer | Milestone | Primary files | Sessions |
|---|---|---|---|---|---|
| F1 | `f1-fixed-point-core.md` | L-1 | V1 | `third_party/libfixmath/`, `main/math/fixed.c/.h` | 3 (a/b/c) |
| B1 | `b1-target-binding.md` | L0 | V0 | `main/Kconfig.projbuild`, `main/target_config.h`, `main/platform_def.h`, `main/CMakeLists.txt` | 1 |
| B2 | `b2-test-registration.md` | L0 | V0 | `test/CMakeLists.txt` | 1 |
| H1 | `h1-hal-i2c.md` | L1 | V0 | `hw/hal_i2c.h`, `esp32c6/hal_i2c.c` | 1 |
| H2 | `h2-hal-console.md` | L1 | V0 | `hw/hal_console.h`, `esp32c6/hal_console.c` | 1 |
| H3 | `h3-scheduler.md` | L1 | V0 | `hw/platform.h`, `esp32c6/platform.c` | 1 |
| H4 | `h4-uart-gnss.md` | L1 | V0 | `main/uart/uart_manager.c/.h`, `main/uart/uart_config.h` | 1 |
| R1 | `rx-abstraction.md` | L2 | V0 | `main/rx/*` | 1 |
| R2 | `rc-modes.md` | L2 | V4 | `main/fc/rc_modes.c/.h` | 1 |
| R3 | `rx-sbus.md` | L1 | V0 | `main/protocol/sbus/sbus.c/.h` | 1 |
| R4 | `r4-rx-jetiexbus.md` | L2 | V5 | `main/rx/rx_jetiexbus.c/.h`, `main/protocol/jeti/jeti_exbus_protocol.c/.h` | 1 |
| H5 | `h5-hal-pwm.md` | L1 | V0 | `hw/hal_pwm.h`, `esp32c6/hal_pwm.c` (existing) | 1 |
| H6 | `h6-ws2812-status-led.md` | L1 | V0 | `hw/hal_ws2812.h`, `esp32c6/hal_ws2812.c`, `main/led/status_led.c/.h` | 1 |
| S1 | `s1-mpu6050.md` | L2 | V0 | `main/sensors/mpu6050.c/.h` | 1 |
| S2 | `s2-bmp180.md` | L2 | V0 | `main/sensors/bmp180.c/.h` | 1 |
| S3 | `s3-magnetometer.md` | L2 | V0 | `main/sensors/qmc5883l.c/.h`, `main/sensors/compass_hmc5883l.c/.h` | 1 |
| S4 | `s4-sensor-bus.md` | L3 | V0 | `main/sensors/sensor_bus.c/.h` | 1 |
| M1 | `m1-fixed-math.md` | L1 | V1 | `main/math/attitude_math.c/.h` | 1 |
| M2 | `m2-quaternion.md` | L2 | V1 | `main/attitude/quat.c/.h` | 1 |
| M3 | `m3-mahony.md` | L2 | V1 | `main/attitude/mahony.c/.h` | 1 |
| M4 | `m4-attitude-service.md` | L3 | V1 | `main/attitude/attitude.c/.h` | 1 |
| M5 | `m5-gyro-analysis.md` | L2 | V1 | `main/attitude/gyro_analysis.c/.h`, `main/math/fft_q15.c/.h` | 2 (a/b) |
| P1 | `p1-msp-fc.md` | L4 | V1 | `main/protocol/msp/msp_fc.c/.h` | 1 |
| P2 | `p2-console-router.md` | L2 | V0 | `main/cli/console.c/.h` | 1 |
| P3 | `p3-bridge-base.md` | L2 | V0 | `main/bridge/*` (existing) | 1 |
| P4 | `p4-crsf-attitude.md` | L4 | V5 | `main/bridge/crsf_bridge.c` (extended) | 1 |
| P5 | `p5-jeti-ex-telemetry.md` | L4 | V5 | `main/telemetry/jeti_telem.c/.h` | 1 |
| C1 | `c1-param-table.md` | L1 | V2 | `main/config/param.c/.h` | 1 |
| C2 | `c2-storage.md` | L2 | V2 | `main/config/storage.c/.h` | 1 |
| C3 | `c3-calibration.md` | L3 | V3 | `main/sensors/calibration.c/.h` | 1 |
| C4 | `c4-mag-calibration.md` | L3 | V3 | `main/sensors/mag_cal.c/.h` | 1 |
| O1 | `o1-pid.md` | L1 | V4 | `main/control/pid.c/.h` | 1 |
| O2 | `o2-mixer.md` | L1 | V4 | `main/control/mixer.c/.h` | 1 |
| O3 | `o3-output-layer.md` | L2 | V0/V4 | `main/rc/rc_output.c/.h` | 2 (a/b) |
| O4 | `o4-failsafe.md` | L2 | V4 | `main/rc/failsafe.c/.h` | 1 |
| O5 | `o5-control-service.md` | L3 | V4 | `main/control/control.c/.h` | 1 |
| N1 | `n1-nmea-parser.md` | L1 | V5 | `main/nav/nmea.c/.h` | 1 |
| N2 | `n2-ubx-config.md` | L2 | V5 | `main/nav/ubx_parse.c/.h`, `main/nav/ubx_cfg.c/.h` | 2 (a/b) |
| N3 | `n3-position.md` | L1 | V5 | `main/nav/position.c/.h` | 1 |
| N4 | `n4-waypoint.md` | L1 | V5 | `main/nav/waypoint.c/.h` | 1 |
| N5 | `n5-nav-fsm.md` | L4 | V5 | `main/nav/nav.c/.h` | 2 (a/b) |
| N6 | `n6-altitude-hold.md` | L4 | V5 | `main/nav/alt_hold.c/.h`, `main/nav/fw_altitude.c/.h` | 1 |
| T1 | `t1-mock-i2c.md` | L0 | V0 | `test/spec/mocks/mock_i2c.c/.h` | 1 |
| T2 | `t2-fake-clock.md` | L0 | V0 | `test/spec/mocks/fake_clock.c/.h` | 1 |
| T3 | `t3-sil-harness.md` | L4 | V1/V5 | `test/sil/*` | 1 |
| T4 | `t4-float-reference.md` | L4 | V1/V5 | `test/sil/*_ref.c` | 1 |
| H7 | `h7-inav-hitl.md` | L3/L4 | V4 | `main/fc/hil.c/.h`, `main/attitude/attitude.c`, `main/sensors/sensor_bus.c`, `main/control/control.c`, `main/control/mixer.c/.h`, `main/rc/rc_output.c`, `main/pwm/pwm_output.c`, `main/protocol/msp/msp_fc.c`, `main/cli/console.c`, `main/fc_log.h`, `hw/hal_console.h`, `esp32c6/hal_console.c`, `main/CMakeLists.txt` | 1 |

`main/sensors/qmc5883l.c` and `main/sensors/hmc5883l.c` are bench-only
sources for `bench/i2c_probe`; they are excluded from the magnetometer
metadata check (`tools/check_mag_metadata.py`).

Total: 47 components, 53 development sessions (47 + F1 +2, O3 +1, N5 +1,
N2 +1, M5 +1), plus 1 integration session. No component is left to an implicit
main-session implementation.
F1 is a foundation: it is the only fixed-point implementation, and no other
component may call libfixmath directly.

---

## 3. Generation order

| Batch | Components | Gate |
|---|---|---|
| 0 | F1 | G-F1: numerical and performance gate, `docs/archive/fc/04-foundation-bootstrap.md` |
| 1 | B1, B2, T1, T2 | L0: headers and stubs compile, every stub test runs |
| 2 | M1, H1, H2, H4, H5, H6, C1, O1, O2, N1, N3, N4 | L1: component tests |
| 3 | M2, M3, M5, S1, S2, S3, C2, O3, O4, N2 | L2: composite tests and bridge regression |
| 4 | M4, S4, C3, C4, O5 | L3: service acceptance and HIL |
| 5 | P1, N5, N6, P4 | L4: Configurator and SIL |
| 6 | integration | L5: V0-V6 acceptance |

P2 and P3 are integration shims over existing code; they are accepted with
their adjacent batch (P2 in batch 2, P3 in batch 3).

---

## 4. Common rules

- Return `bool` for init and one-shot operations, `int` for byte counts.
- No dynamic allocation; all state is static.
- No blocking waits longer than 1 ms in a periodic callback.
- A driver never calls `printf`; diagnostics are counters.
- Errors are reported by return value, not by global errno.
- Every function that can fail has a test for the failure path.
- Names: `camelCase` functions, `s_` static state, `_t` types, `UPPER_SNAKE`
  macros, matching the existing tree.

---

## 5. Single-session rule

Each component is generated in one or more **segments**, and one segment is one
subagent session. The rules and the budget are in
`docs/archive/fc/05-single-session-generation.md`.

The main session is an orchestrator only: it dispatches segments, re-runs the
record's commands and closes batches. It does not implement a component. The
plan assumes no single main session writes the tree; the `Sessions` column
above is the authoritative per-module count.

Consequences for this index:

- A component document is self-contained: its §3 (interface, units, ranges) and
  §10 (segments) are enough to implement it.
- A session does not read the program scheme, the milestone documents, `01`,
  `03`, `04` or another component document.
- A component over 200 lines or 600 lines of implementation is split by
  segment in §10, not by trimming the contract.

## 6. Segment split

| Component | Segments | Split |
|---|---|---|
| F1 | 3 | F1a primitives, F1b wrappers, F1c composition |
| O3 | 2 | O3a MANUAL parity, O3b STAB/NAV |
| N5 | 2 | N5a state machine, N5b RTH/loiter |
| N2 | 2 | N2a version poll, N2b CFG sequence |
| M5 | 2 | M5a FFT core, M5b analysis/notch |
| all others | 1 | — |

Every other component is one segment. The authoritative list is §10 of each
document; this table is the default when a document does not override it.

## 7. Handoff

Every segment writes `docs/fc/evidence/<component>/<seg>-record.md` using the
template in `docs/archive/fc/05-single-session-generation.md` §6. A record is the only state a
later session may inherit.
