# C5 / PWM-range — runtime PWM pulse range from C1 parameters

Status: implemented and host-verified; five `test_port_config_*` fixtures fail on
an out-of-scope hard-coded parameter count (see section 7)
Date: 2026-10-23
Scope: C1 rows -> C2 persistence -> `pwm_output` / `rc_output` output path

## 1. Delivered

| File | Change |
|---|---|
| `main/config/param_defaults.c` | `pwm_min_us`, `pwm_max_us` rows; per-TARGET defaults with 1000/2000 fallbacks |
| `main/config/param.c` | table version 5 -> 6; capacity 96 unchanged |
| `main/pwm/pwm_output.c` | `pwmOutputInit()` resolves both rows, applies them through `pwmOutputSetRange()`, falls back to 1000..2000 us and logs once |
| `main/pwm/pwm_output.h` | API comment documents the C1 binding |
| `main/rc/rc_output.c` | unchanged; already clamps every pulse, including the failsafe pulse, through `pwmOutputGetRange()` |
| `test/spec/test_param.c` | table count 85, version 6, PWM row defaults/set/clamp/discard |
| `test/spec/test_param_defaults.c` | count 85, PWM row schema, exact defaults and stored bounds |
| `test/spec/test_storage.c` | PWM pair save/load round-trip |
| `test/spec/test_hal_pwm.c` | explicit rejection of `0..2000` and `1000..0` |
| `test/spec/test_rc_output.c` | init applies the parameter range; invalid pair falls back and logs once; zero pair rejected; failsafe/throttle clamped |

## 2. C1 parameters

| Name | Type | Unit | Stored range | Default |
|---|---|---|---|---|
| `pwm_min_us` | `PARAM_DEF_I32` | us | 0..65535 | `TARGET_PWM_MIN_US` (1000) |
| `pwm_max_us` | `PARAM_DEF_I32` | us | 0..65535 | `TARGET_PWM_MAX_US` (2000) |

Targets without a PWM binding (`TARGET_PWM_MIN_US` undefined) default to
1000/2000. Both rows live inside the `PARAM_DEFAULTS_NO_MIXER` guard, so the
console fixture still sees only the four attitude entries and `test_console`
stays green.

The stored range is wider than the valid window on purpose, matching the C5
serial-port precedent: `paramSet()` is not the authority on pulse validity, so
an out-of-range stored value is rejected by the PWM resolver instead of being
silently clamped.

## 3. Validation and application

`pwmOutputInit()` runs `applyParamRange()` before touching the HAL:

- both rows must read successfully;
- each value must be within 500..2500;
- `min` must be strictly less than `max`;
- `0` (and anything below 500) is invalid.

A valid pair is applied with `pwmOutputSetRange()`. An invalid pair is replaced
with 1000..2000 us and reported once per boot through `fcLogPrintf()`
(`pwm: invalid pwm_min_us/pwm_max_us, using 1000..2000 us`).

`pwmOutputSetRange()` keeps its existing contract: it rejects values outside
500..2500 and `min >= max`, keeps the previous range on rejection, and
re-initialises the HAL when the outputs are already running.

`rc_output` needs no change: it clamps every commanded pulse to the active range
via `pwmOutputGetRange()`, so the failsafe pulse (1500 us) and the throttle-zero
pulse (1000 us) both land inside a narrower configured range.

### Link contract

`pwm_output.c` declares `paramGet()` and `fcLogPrintf()` as weak references.
The PWM-only host target links `pwm_output.c` without the parameter table and
without `fc_log.c`; those links stay valid and `pwmOutputInit()` then keeps the
compiled/default range. Production images (ESP-IDF and STM32) link both symbols
strongly, so the binding is always active there.

## 4. C2 compatibility

- `PARAM_TABLE_VERSION` is now `6`; an older blob is rejected and yields
  defaults.
- Capacity stays 96 in `param.c`, `storage.c` and the storage tests.
- 85 rows x 4 bytes = 340-byte payload, 352-byte blob with the 12-byte header.
- Prefix-blob load is unchanged: defaults first, then the stored entries.

## 5. Tests added

| Target | New coverage | Tests in binary |
|---|---|---|
| `test_param` | row defaults 1000/2000, set 500/2500, `0` stored, 2501 stored, negative clamped to 0, defaults restored | 16 |
| `test_param_defaults` | row schema, unit `us`, default 1000/2000, stored bounds 0..65535 | 7 |
| `test_storage` | `pwm_min_us`/`pwm_max_us` save -> defaults -> load round-trip | 15 |
| `test_hal_pwm` | `pwmOutputSetRange(0, 2000)` and `(1000, 0)` rejected | 14 |
| `test_rc_output` | init applies 1200..1800 from C1; reversed pair falls back to 1000..2000 with one log call across two inits; zero pair rejected; failsafe/throttle clamped into the active range | 21 |

## 6. Verification

Host, inside `.work/r1-pwm`:

```
cmake -S test -B test/build                              -> exit 0
cmake --build test/build -j                              -> exit 0, no warnings
ctest --test-dir test/build --output-on-failure           -> 44/49 passed
```

Claimed suites:

```
test_param             16 Tests 0 Failures
test_param_defaults     7 Tests 0 Failures
test_storage           15 Tests 0 Failures
test_rc_output         21 Tests 0 Failures
test_hal_pwm           14 Tests 0 Failures
test_console            pass (PARAM_DEFAULTS_NO_MIXER guard unchanged)
```

## 7. Deviation — out-of-scope test fixture

The five `test_port_config_*` targets fail with:

```
test_port_config.c:183:test_parameter_defaults:FAIL: Expected 83 Was 85
```

`test/spec/test_port_config.c` hard-codes `75 + 8` parameters. Adding two C1
rows necessarily changes the count to 85. That file is outside this change set
(claimed files and the "no other tests" rule), so it was not edited. Required
follow-up in the integration tree: replace `75 + 8` with `75 + 10`, or assert
against `g_paramDefaultCount` so later rows do not require an edit.

## 8. Not verified

- No ESP-IDF build was run in this copy (by instruction); only the host suite.
- No hardware capture: the pulse range has not been measured with a scope.
- "Logs once" is proven against the host `fcLogPrintf` stub, not a boot log.
