# L-1 / foundation bootstrap

Input revision: `docs/fc/04-foundation-bootstrap.md` (2026-10-22)
Produced: `main/math/units.h`, `main/math/fixed.h/.c`,
`third_party/libfixmath/`, `THIRD_PARTY.md`, `main/fc_log.h`, `main/fc_log.c`,
`main/fc_assert.h`, `esp32c6/fc_log_port.c`, `stm32f401/fc_log_port.c`,
`main/config/param_defaults.h/.c`, `tools/check_fixed.sh`, `tools/verify.sh`,
`docs/fc/evidence/baseline/`

Build:
- host: `cmake -S test -B test/build && cmake --build test/build` -> exit 0
- `idf.py build` -> exit 0
- STM32: `cmake --build stm32f401/build` -> exit 0

Tests: `ctest` -> 6/6 passed
- test_units 3, test_fixed_primitives 9, test_fixed_transcendental 9,
  test_fixed_composition 4, test_fc_log 4, test_param_defaults 3

Item status:

| # | Item | Evidence |
|---|---|---|
| 1 | F1 fixed-point core | `F1/F1a-record.md`, `F1/F1b-record.md` |
| 2 | Unit constants | `test_units`, `main/math/units.h` |
| 3 | Assert and log | `test_fc_log`; hardware line `[fc_log] demo line 1` on USB Serial/JTAG via `bench/f1_bench` |
| 4 | Test-only reference | `test/spec/fixed_ref.h` used by the four F1 tests; firmware objects have no float symbols |
| 5 | Build integration | host, IDF and STM32 all exit 0 |
| 6 | Vendor record and static gate | `THIRD_PARTY.md`, `VERSION`, `check_fixed.sh` OK, `verify.sh` OK |
| 7 | Parameter defaults | `test_param_defaults`; 4 V1 entries |

Deviations and gaps:
1. `fcLogWrite` is a platform port instead of a direct `esp_rom_printf` call in
   `main/`: `CRITICAL RULES` forbids `esp_*` includes under `main/`. The ESP
   port uses `esp_rom_printf`; the STM32 port uses the existing `_write`
   (USART2).
2. `param_defaults.h` defines `paramDefaultType_t` with `PARAM_DEF_Q15`.
   `C1`'s `paramType_t` (U8/U16/U32/I32/Q16/BOOL) has no Q15, so
   `att_accel_lpf` cannot be stored without extending C1 or storing it as Q16.
   Recorded as an L0/C1 contract gap, not resolved here.
3. Default `min`/`max` for the Q16/Q15 entries are the full type range because
   `04` §6 specifies values, not limits. C1 narrows them when it owns the
   table.
4. `radSinCos`/`radAtan2` are integer implementations; see `F1/F1a-record.md`.

Baseline: `docs/fc/evidence/baseline/`.

Next: L0 contract freeze (B1 target binding, B2 test registration, HAL
headers, GNSS accessors).
Open questions: C1 Q15 representation (item 2 above).
