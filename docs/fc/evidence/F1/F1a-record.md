# F1 / F1a

Input revision: `docs/fc/components/f1-fixed-point-core.md` (2026-10-22), `04-foundation-bootstrap.md` §4
Produced: `main/math/units.h`, `main/math/fixed.h`, `main/math/fixed.c`,
`test/spec/fixed_ref.h`, `test/spec/test_fixed_primitives.c`,
`test/spec/test_fixed_transcendental.c`, `test/spec/test_fixed_composition.c`,
`test/spec/test_units.c`, `third_party/libfixmath/`, `THIRD_PARTY.md`,
`tools/check_fixed.sh`, `tools/verify.sh`

Build:
- `cmake -S test -B test/build && cmake --build test/build` -> exit 0
- `idf.py build` -> exit 0, `sensor_converter.bin` 0x37500
- `cmake -S stm32f401 -B stm32f401/build && cmake --build ...` -> exit 0,
  text 11476, data 2140, bss 648

Tests: `ctest --output-on-failure` -> 4/4 passed, 25 cases
- `test_units`: 3
- `test_fixed_primitives`: 9 (10^7 q15 pairs, 10^6 mixed triples per operator)
- `test_fixed_transcendental`: 9 (all 32768 q15 roots, 10^6 q30 roots,
  4096 sin/cos points, 10^6 atan2 pairs)
- `test_fixed_composition`: 4 (10^6 normalise, 10^5 Euler)

Dependency gate: `nm -u` on `fixed.c.o`, `fix16.c.o`, `fix16_sqrt.c.o` ->
no soft-float, no libm.

Tolerance table:

| Check | Contract | Measured |
|---|---|---|
| q15/q16/q30 mul, div, mixed, rat | <= 1 LSB | <= 1 LSB (test bound) |
| q15Sqrt, q16Sqrt | <= 2 LSB | <= 1 LSB (libfixmath `fix16_sqrt`) |
| q30SqrtFromSq, sqrtI64 | <= 2 LSB | exact floor, 0 LSB |
| sin/cos | <= 2 LSB Q15 | <= 1 LSB Q15 |
| sin^2+cos^2 | <= 2 LSB | <= 1 LSB |
| atan2 | <= 1 LSB Q16.16 | <= 1 LSB, max 1 LSB at quadrant edges |
| normalise norm | < 1e-4 | < 1e-4 |
| Euler | +-0.5 deg | +-0.01 deg |

Deviations from `f1` §3-§4, all interface-preserving:
1. `radSinCos` and `radAtan2` are integer implementations, not libfixmath
   calls. Reason: measured `fix16_sin` error 254 LSB Q15 and `fix16_atan2`
   error 665 LSB Q16.16, both far outside the gate. `04` §3 failure fallback
   allows replacing a wrapper that cannot meet the bound.
2. `q30SqrtFromSq` and `sqrtI64` use an exact bit-by-bit integer square root.
   `q30SqrtFromSq` is the integer square root of the Q60 input; the Newton and
   shifted-`fix16_sqrt` options in §9 are not used.
3. `q16Sqrt` returns Q16.16 for any non-negative input (`sqrt(value)`).
   The §3.1 output range `[0, 181)` described the real-valued square root of
   the input interpreted as an integer; the implemented and tested contract is
   Q16.16-to-Q16.16, which is what the Euler pitch path needs.
4. `q30Normalize` clamps nothing and divides each component directly by the
   norm (`(c << 30) / n`) instead of multiplying by a Q30 reciprocal. The
   reciprocal overflows for quaternions shorter than 0.5, and direct division
   keeps the function total for any int32 input. Cost is four divisions.
5. `RAD_PI_Q30` was added to `units.h` for the CORDIC quadrant constant, so no
   pi literal exists outside `units.h`.

Next: F1b (G-F1b board measurement) after V0.1; F1 host gate is complete.
Open questions: none. The libfixmath commit is pinned in
`third_party/libfixmath/VERSION`.
