> Historical record. Superseded; not a current source.

# Foundation Bootstrap (L-1)

Status: draft for approval
Parent: `docs/fc_development_scheme.md`
Runs before: L0 (`docs/fc/01-component-plan.md`)
Generation protocol: `docs/fc/05-single-session-generation.md`

L-1 is the minimum foundation that lets L0 freeze contracts without guessing.
It contains the numerical core, the unit constants, the build and test
plumbing, and the baseline. It contains no sensor, attitude, control or
navigation logic.

---

## 1. Items (7)

| # | Item | Output | Gate |
|---|---|---|---|
| 1 | F1 fixed-point core | `third_party/libfixmath/`, `main/math/fixed.h`, `main/math/fixed.c` | G-F1a, G-F1b |
| 2 | Unit constants | `main/math/units.h` (`rad_t`, pi, deg/rad, full-scale macros) | compile + `test_units` |
| 3 | Assert and log macros | `main/fc_assert.h`, `main/fc_log.h` | compile + review |
| 4 | Test-only reference | `test/spec/fixed_ref.h` (fixed <-> double, never in firmware) | `test_fixed` uses it |
| 5 | Build integration | host, ESP-IDF and STM32 build files compile libfixmath | three builds exit 0 |
| 6 | Vendor record and static gate | `THIRD_PARTY.md`, `third_party/libfixmath/VERSION`, `tools/check_fixed.sh`, `tools/verify.sh` | script exits 0 |
| 7 | Parameter default data (V1 subset) | `main/config/param_defaults.c` | enumeration test |

### 1.1 Not in L-1 (moved to L0)

B1 target binding, B2 test registration, the HAL contract headers
(`hal_i2c`, `hal_console`, `hal_pwm`) and the GNSS accessors are L0 work. They
need F1's types and the unit constants first, but they are contract freezes,
not numerical foundation. `01` §5 owns them.

---

## 2. Order

```
1. units.h + F1a primitives     (host build)
2. F1b wrappers + F1c composition
3. G-F1a numerical gate
4. assert/log + fixed_ref + vendor record + build integration
5. parameter defaults + baseline snapshot + static gate
6. L0 contract freeze (B1, B2, HAL headers, stubs)
```

Steps 1-5 are L-1. Step 6 is L0 and does not start until G-F1a passes.
G-F1b (cycle budget) runs on the V0.1 board probe and must pass before V1.

---

## 3. F1 segments and gates

F1 is split into three sessions (`f1-fixed-point-core.md` §10):

| Segment | Produces | Gate |
|---|---|---|
| F1a | types, primitives, clamp, abs, div, mixed-format mul | `test_fixed_primitives` |
| F1b | sqrt, atan2, sin/cos wrappers, radian helpers | `test_fixed_transcendental` |
| F1c | normalise, Euler conversion, quaternion helpers | `test_fixed_composition` |

### G-F1a (host, blocks L0)

| Check | Pass |
|---|---|
| primitives | exhaustive boundaries and 10^7 random pairs vs `double`, <= 1 LSB |
| mixed format | 10^6 random triples per mixed operator, <= 1 LSB |
| division | random pairs, zero denominator, no trap |
| sqrt | `q15Sqrt` all 32768 non-negative, `q16Sqrt` range, `q30SqrtFromSq`, `sqrtI64`; <= 2 LSB |
| trig | `s^2 + c^2` over 4096 radian inputs, <= 2 LSB |
| atan2 | axes and four quadrants, <= 1 LSB |
| normalise | 10^6 random quaternions, norm error < 1e-4 |
| Euler | golden vectors from `02` §9, +-0.5 deg |
| dependency | no soft-float and no libm symbols in the F1 objects |

### G-F1b (board, blocks V1)

| Check | Pass |
|---|---|
| cycle budget | measured table in `f1` §6; loop budget below 5% of the 500 Hz period |
| no hidden float | `nm` and `objdump` on the linked image; no float call from F1 code |

G-F1b runs as part of V0.1. A miss is fixed inside F1 (algorithm or adapters),
never by letting a caller implement its own arithmetic.

### Failure fallback

1. Fix the adapter first; libfixmath is frozen.
2. If a wrapper cannot meet the bound, replace that one function inside F1
   (hand-written sqrt/atan2 with its own exhaustive test).
3. The interface never changes and no caller gets an exception.

---

## 4. Unit constants (`main/math/units.h`)

Single source for:

| Name | Value / rule |
|---|---|
| `RAD_PI` | Q16.16, `205887` |
| `RAD_2PI` | Q16.16, `411775` |
| `DEG_TO_RAD_Q16` | `1144` per degree (Q16.16), rounded once |
| `RAD_TO_DEG_Q16` | `3754936` per radian (Q16.16), rounded once |
| `GYRO_FS_DPS` | 2000 (default), compile-time |
| `ACCEL_FS_G` | 16 (default), compile-time |
| `CDEG_PER_DEG` | 100 |
| `Q15_ONE`, `Q16_ONE`, `Q30_ONE` | `32768`, `65536`, `1073741824` |

Rules:

- A radian value is `rad_t` (int32 Q16.16). A physical angle is `int32`
  centidegree. A normalized ratio is `q15_t`.
- No other file may define pi, 2*pi or a deg/rad constant.
- A literal angle in a test must be expressed through these macros.

---

## 5. Assert and log

| Macro | Debug | Release |
|---|---|---|
| `FC_ASSERT(cond)` | trap with file/line | `(void)0`; the expression must be side-effect free |
| `FC_LOG_ERROR(fmt, ...)` | one line to the console | same, rate-limited by the caller |
| `FC_LOG_INFO(fmt, ...)` | one line | compiled out when `FC_LOG_LEVEL < 2` |

- Before H2 exists, the backend is a platform port: `esp32c6/fc_log_port.c`
  calls `esp_rom_printf`, `stm32f401/fc_log_port.c` calls `_write` (USART2).
  `main/` never includes a platform header.
- No `printf` from a periodic callback; diagnostics are counters read by
  housekeeping.
- A fatal boot failure prints one line and stops the FC entry; it does not
  reset-loop.

---

## 6. Parameter defaults (V1 subset, executable values)

| Name | Type | Default | Unit | Note |
|---|---|---|---|---|
| `att_kp` | Q16.16 | `32768` | - | 0.5 |
| `att_ki` | Q16.16 | `1311` | - | 0.02 |
| `att_accel_lpf` | Q15 | `7282` | ratio | 20 Hz at 500 Hz, first order |
| `att_yaw_ref` | int32 | `0` | cdeg | level, nose north |

The table is data only. It is the input to C1, not an implementation of C1.
V2 extends it; V4/V5 add control and navigation entries.

---

## 7. Third-party and build integration

- One vendored library: libfixmath (MIT), committed into the tree, not a
  submodule.
- `THIRD_PARTY.md` records name, origin, commit, licence and files used.
- `third_party/libfixmath/VERSION` holds the pinned commit.
- Only needed sources compile: `fix16.c`, `fix16_sqrt.c`, `fix16_trig.c`,
  `fix16_exp.c` (only if used). No float I/O.
- Integration points:
  - host: `test/CMakeLists.txt` adds the libfixmath sources;
  - ESP-IDF: explicit `SRCS` in `main/CMakeLists.txt`, not an IDF component;
  - STM32: `stm32f401/CMakeLists.txt` adds the same sources.
- Firmware includes only `main/math/fixed.h`; libfixmath headers stay private.
- Vendored code is never edited; a needed change goes into the adapter.
- Updating the vendored copy requires rerunning G-F1a.

---

## 8. Static gate

`tools/check_fixed.sh`:

1. `grep -rn "\bfloat\b\|\bdouble\b" main/math main/attitude main/control
   main/nav` is empty except comments that explain fixed point.
2. `nm` on the F1 and `main/` objects has no `__addsf3`, `__mulsf3`,
   `__divsf3`, `sqrtf`, `powf`, `sinf`, `cosf`.
3. `main/` has no `driver/`, `freertos/` or `esp_*` include, except the
   documented existing exception `main/uart/uart_manager.c`.
4. `units.h` is the only file defining pi or 2*pi.

`tools/verify.sh` runs, in order: host configure/build, `ctest`, static gate,
`idf.py build`, STM32 build. It is the single entry for every later gate.

---

## 9. Baseline snapshot

Before any L-0 change, record in `docs/fc/evidence/baseline/`:

| Item | Source |
|---|---|
| `idf.py size` for `FC_C6_GY87` | build output |
| STM32 size | `arm-none-eabi-size` |
| host test result | `ctest` summary (3 binaries) |
| boot log of `FC_C6_GY87` | serial capture |

The snapshot is the reference for "existing targets did not regress". A later
size or boot difference is reported, not silently accepted.

---

## 10. Exit criteria

| Item | Evidence | Status |
|---|---|---|---|
| F1 | `evidence/F1/F1a-record.md`, `F1b-record.md` | done (G-F1a, G-F1b) |
| units | `test_units` | done |
| assert/log | `test_fc_log`, hardware line `[fc_log] demo line 1` | done |
| fixed_ref | used by the four F1 tests, firmware objects clean | done |
| build integration | host, IDF, STM32 exit 0 | done |
| vendor/static | `THIRD_PARTY.md`, `VERSION`, `check_fixed.sh`, `verify.sh` | done |
| parameter defaults | `test_param_defaults`, unique names | done |
| baseline | `evidence/baseline/` (IDF/STM32 size, ctest, boot log) | done |

L-1 is complete when all rows are captured; L0 starts after that.

---

## 11. What L-1 deliberately does not do

- No sensor driver, even a stub beyond the interface.
- No attitude, control or navigation code.
- No parameter storage, only the default table data.
- No hardware bring-up. G-F1b is the first board measurement and runs in V0.1.
- No contract headers for other components; those are L0.
