# C1 / param table

Input revision: `docs/fc/components/c1-param-table.md` (draft), `main/config/param_defaults.h`
Produced: `main/config/param.h`, `main/config/param.c`, `test/spec/test_param.c`,
`test/CMakeLists.txt` (`test_param`), `main/CMakeLists.txt` (`config/param.c` in SRCS)
Build: `cd test/build && cmake .. && make -j` -> exit 0
Tests: `ctest --output-on-failure` -> 12/12 passed; `./test_param` -> 13 Tests 0 Failures 0 Ignored

## Contract extension

`PARAM_Q15` is appended to `paramType_t` (after `PARAM_BOOL`) because
`main/config/param_defaults.h` stores `att_accel_lpf` as `PARAM_DEF_Q15`.
Mapping: `PARAM_DEF_I32 -> PARAM_I32`, `PARAM_DEF_Q16 -> PARAM_Q16`,
`PARAM_DEF_Q15 -> PARAM_Q15`. Q15 values clamp to -32768..32767 in addition
to the declared min/max.

## Behaviour notes

- Table and storage are static (`PARAM_MAX_ENTRIES` = 64); no allocation,
  float/double, platform include or printf.
- Defaults come only from `g_paramDefaults` / `g_paramDefaultCount`.
- `paramAt` returns a static descriptor whose `value` points at the live slot;
  descriptor metadata comes from the defaults table.
- `paramSet` clamps declared min/max first, then the type range (U8 0..255,
  U16 0..65535, U32 0.., Q15 -32768..32767, BOOL 0..1, I32/Q16 full int32).
- Lookup is ASCII case-insensitive to satisfy the P2 §3.4 exact-name,
  case-insensitive requirement.
- Duplicate-name detection is implemented in `paramInit`; the path cannot be
  exercised because §3 defines no table-injection hook and the L-1 table has no
  duplicates. `test_names_unique` asserts the live table is unique.
- `paramVersion()` returns the constant table-layout version 1; it is not a
  change counter. This follows the C1 segment instruction ("bump only on table
  layout changes") and differs from P2 §3.4 ("bumped by paramSet and
  paramDefaults"); P2b must reconcile.
- U8/U16/U32/BOOL clamp paths are implemented but unreachable with the current
  four-entry defaults table, so no test covers them.

Deviations: no log on duplicate names (§4 asks for a log; printf is forbidden
and no log facility was available without a new dependency).
Next: component complete; C2 owns persistence.
Open questions: none.
