# B2 — Test Registration

Status: implemented; current contract
Layer: L0
Milestone: V0
Depends on: B1

## 1. Purpose

Make every component test runnable by one command. Today
`test/CMakeLists.txt` builds three binaries with no `add_test()`, so `ctest`
finds nothing.

## 2. Responsibilities

- Add `enable_testing()`.
- Register each test binary with `add_test()`.
- Provide one target per component family so a component can be tested alone.
- Keep the existing three binaries working.

## 3. Interface

CMake targets and test names:

```
inav_port_tests               protocol and bridge (existing)
ibus_master_tests             IBUS master (existing)
rc_output_tests               output layer (existing)
test_fixed / test_quat / ...  one per component
```

Naming: `test_<component-slug>`, e.g. `test_mpu6050`, `test_mixer`.

### 3.1 Numeric ranges

This interface is build-graph only: target names, test names and source paths.
It has no fixed-point parameter and no parameter carrying a physical unit, so
the table has no numeric row to constrain.

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| — | — | — | — | — | no numeric parameter in this interface |

## 4. Behaviour

- `ctest --test-dir test/build --output-on-failure` runs everything.
- A component test can be run alone: `ctest -R test_mixer`.
- Test sources live in `test/spec/test_<slug>.c`; mocks in
  `test/spec/mocks/`.
- The build must work with no ESP-IDF environment (host only).

## 5. Error handling

A missing test source is a configure error, not a silent skip. The CMake file
lists sources explicitly; there is no glob for production code.

## 6. Resource budget

No runtime cost. Build time grows with the number of binaries.

## 7. Tests

- `ctest -N` lists every registered test.
- Each registered test exits 0 on the current tree.
- A deliberately failing test fails the run (sanity check, removed after).
- Failure: a test named in §3 whose `test/spec/test_<slug>.c` is missing makes
  `cmake` fail at configure time with a named error; the test is never silently
  skipped and no glob stands in for the missing source.

## 8. Acceptance evidence

`ctest -N` output and a full `ctest` run with zero failures.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | One binary per component or per group | per component, grouped by layer in CMake |
