# Third-Party Components

## libfixmath

| Field | Value |
|---|---|
| Origin | https://github.com/PetteriAimonen/libfixmath |
| Commit | `ed9391c33a56078c126e3e7a811a883c8c87daa2` |
| Licence | MIT, see `third_party/libfixmath/LICENSE` |
| Vendored path | `third_party/libfixmath/` |
| Files used | `fix16.h`, `int64.h`, `fix16.c`, `fix16_sqrt.c` |
| Compile definition | `FIXMATH_NO_CACHE` (the upstream 4096-entry caches cost 48 KB of RAM) |
| Consumer | `main/math/fixed.c`, functions `q15Sqrt` and `q16Sqrt` |

No vendored file is modified. Updates require re-running G-F1a.

### Sources deliberately not vendored

`fix16_trig.c` and `fix16_trig_sin_lut.h`, `fixmath.h`, `uint32.h`,
`fract32.h` are not part of the copy.

The trigonometric path was measured on the host before integration:
`fix16_sin` reaches 254 LSB of Q15 error near +-pi (the degree-11 Taylor term
overflows `fix16_t`) and `fix16_atan2` reaches 665 LSB of Q16.16 error. The F1
gate is 2 LSB and 1 LSB respectively, so F1 evaluates `radSinCos` and
`radAtan2` with integer polynomial and CORDIC code instead. The measurement is
recorded in `docs/fc/evidence/F1/F1a-record.md`.
