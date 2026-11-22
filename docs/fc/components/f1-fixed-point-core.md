# F1 — Fixed-Point Core

Status: implemented; G-F1a and G-F1b passed
Layer: L-1 (before L0)
Milestone: V1 (used by M1-M4, O1-O5, N3-N5)
Depends on: none

## 1. Purpose

Provide the single numerical core for attitude, control and navigation. It is
a foundation, not a normal component: an error here propagates into every
loop and is hard to localise.

Policy: **do not reinvent what already has a proof or a mature test suite.**
libfixmath supplies the square roots. Its sine and atan2 miss the gate by two
orders of magnitude (measured: 254 LSB Q15 and 665 LSB Q16.16), so those two
functions are integer implementations whose error is verified over the whole
input domain. The measurement is in `docs/fc/evidence/F1/F1a-record.md`.

## 2. Responsibilities

- Types: `q15_t`, `q16_t`, `q30_t`, `rad_t`.
- Same-format arithmetic: mul, mac, div, clamp, abs.
- Mixed-format arithmetic: Q30xQ16, Q30xQ15, Q16xQ15, rational to Q15.
- Roots in four domains: Q15, Q16, Q60-to-Q30, int64.
- Radian boundary: sin/cos, atan2, wrap, centidegree conversion.
- Composition: quaternion normalise, Euler conversion.

No other module implements fixed-point arithmetic. `main/math/fixed.h` is the
only entry point.

## 3. Interface

```c
typedef int16_t q15_t;   /* normalized ratio, [-1, 1) */
typedef int32_t q16_t;   /* Q16.16, 1.0 = 65536 */
typedef int32_t q30_t;   /* Q1.30, 1.0 = 2^30 */
typedef int32_t rad_t;   /* Q16.16 radians, RAD_PI = 205887 */

/* same format */
q15_t q15Mul(q15_t a, q15_t b);
q15_t q15Mac(q15_t acc, q15_t a, q15_t b);
q15_t q15Div(q15_t a, q15_t b);
q16_t q16Mul(q16_t a, q16_t b);
q16_t q16Div(q16_t a, q16_t b);
q30_t q30Mul(q30_t a, q30_t b);
q30_t q30Div(q30_t a, q30_t b);

/* mixed format, explicit names, no implicit promotion */
q30_t q30MulQ16(q30_t a, q16_t b);
q30_t q30MulQ15(q30_t a, q15_t b);
q16_t q16MulQ15(q16_t a, q15_t b);
q15_t q15FromRat(int32_t num, int32_t den);   /* num/den, rounded once */

/* clamp and magnitude */
q15_t q15Clamp(q15_t v, q15_t lo, q15_t hi);
q16_t q16Clamp(q16_t v, q16_t lo, q16_t hi);
q30_t q30Clamp(q30_t v, q30_t lo, q30_t hi);
q15_t q15Abs(q15_t v);
q30_t q30Abs(q30_t v);

/* roots, one per domain */
q15_t q15Sqrt(q15_t x);              /* [0, 1) */
q16_t q16Sqrt(q16_t x);              /* [0, 32768) */
q30_t q30SqrtFromSq(uint64_t sq);    /* Q60 input, Q30 output */
int32_t sqrtI64(int64_t x);          /* centimetres */

/* radian boundary (libfixmath inside) */
void  radSinCos(rad_t angle, q15_t *s, q15_t *c);
rad_t radAtan2(q15_t y, q15_t x);
rad_t radWrapPi(rad_t angle);
rad_t cdegToRad(int32_t cdeg);
int32_t radToCdeg(rad_t angle);

/* composition, thin */
void  q30Normalize(q30_t *w, q30_t *x, q30_t *y, q30_t *z);
int32_t q30ToRollCdeg(q30_t w, q30_t x, q30_t y, q30_t z);
int32_t q30ToPitchCdeg(q30_t w, q30_t x, q30_t y, q30_t z);
int32_t q30ToYawCdeg(q30_t w, q30_t x, q30_t y, q30_t z);
```

`main/attitude/quat.h` defines `quat_t` as four `q30_t`; all arithmetic calls
F1.

### 3.1 Numeric ranges

Function-level table: each row is a function, so bounds are input and output
ranges rather than the Min/Max/Resolution columns used by data components.

| Function | Input range | Output range | Overflow |
|---|---|---|---|
| `q15Mul` | any `int16` pair | [-1,1) | saturate |
| `q15Div` | `b != 0` | [-1,1) | saturate; `b == 0` -> 0 |
| `q30Mul` | any `int32` pair | [-2,2) | saturate |
| `q30MulQ16` | q30 in [-2,2), q16 in [-32768,32768) | Q30 | saturate |
| `q30MulQ15` | q30 in [-2,2), q15 in [-1,1) | Q30 | saturate |
| `q16MulQ15` | q16, q15 | Q16 | saturate |
| `q15FromRat` | `den != 0` | [-1,1) | saturate; `den == 0` -> 0 |
| `q15Sqrt` | [0, 32767] | [0, 1) | negative -> 0 |
| `q16Sqrt` | any non-negative `q16` | Q16.16 `sqrt(value)` | negative -> 0; saturate |
| `q30SqrtFromSq` | [0, 2^62] | [0, 2) | saturate |
| `sqrtI64` | [0, 2^62] | [0, 2^31) | negative -> 0 |
| `radSinCos` | [-RAD_PI, RAD_PI] | s,c in [-1,1) | caller asserts; release wraps |
| `radAtan2` | q15 pair, not both zero | [-RAD_PI, RAD_PI] | (0,0) -> 0 |
| `radWrapPi` | any `rad_t` | [-RAD_PI, RAD_PI) | total |
| `cdegToRad` | [-18000, 18000] | [-RAD_PI, RAD_PI] | saturate |
| `radToCdeg` | any `rad_t` | [-3276800, 3276800] | saturate |
| `q30Normalize` | any quaternion | unit quaternion | zero -> identity |

## 4. Behaviour

### 4.1 Rounding

All rounding is round-half-up (towards +infinity), implemented as
`(product + half) >> shift`. It is not round-half-away-from-zero; the
difference is one LSB on negative half values and is covered by the tests.

### 4.2 Primitives

- `q15Mul`: `(int32)a * b`, `+ 0x4000`, `>> 15`, saturate to `int16`.
- `q15Mac`: `acc + q15Mul(a, b)`, saturating add.
- `q30Mul`: `(int64)a * b`, `+ 1 << 29`, `>> 30`, saturate to `int32`.
- `q16Mul`: `(int64)a * b`, `+ 1 << 15`, `>> 16`, saturate to `int32`.
- Division is integer long division with one rounding step; `0` denominator
  returns `0` and does not trap.

### 4.3 Roots

- `q15Sqrt`: convert to Q16.16 (`x << 1`), `fix16_sqrt`, halve, saturate.
- `q16Sqrt`: `fix16_sqrt` directly; non-positive input returns 0.
- `q30SqrtFromSq`: `sq` is Q60 and the result is its exact integer square root
  (bit-by-bit, 31 iterations), saturated at `INT32_MAX` for `sq >= 2^62`.
- `sqrtI64`: the same exact integer square root, floor for `x < 2^62`.

### 4.4 Radian boundary

- `radSinCos`: wraps to [-pi, pi], reduces to one octant, evaluates degree-8
  polynomials in Q30, applies quadrant signs, saturates to Q15. libfixmath's
  `fix16_sin` is not used: its degree-11 Taylor term overflows `fix16_t` and
  the measured error is 254 LSB Q15 near +-pi.
- `radAtan2`: 20-step CORDIC in Q30 with int64 accumulators and quadrant
  pre-rotation, returns Q16.16. libfixmath's `fix16_atan2` is not used: the
  measured error is 665 LSB Q16.16.
- `radWrapPi`: add or subtract `RAD_2PI` until inside; `+pi` maps to `-pi`.
- `cdegToRad` / `radToCdeg`: multiply by the `units.h` constant, round once.

### 4.5 Composition

- `q30Normalize`: `sq = w^2 + x^2 + y^2 + z^2` in Q60 (`uint64`, saturating);
  `n = isqrt64(sq)`; each component is `(c << 30) / n` in int64, saturated.
  Direct division replaces a Q30 reciprocal, which overflows for quaternions
  shorter than 0.5. Zero quaternion returns identity.
- Euler uses `radAtan2` and `q16Sqrt`; pitch is clamped to +-89.99 deg.

### 4.6 Call-site inventory

Every arithmetic expression in a component must resolve to a row here. A miss
is a contract gap reported to L0, not implemented locally.

| Caller | Expression | Uses |
|---|---|---|
| M2 integrate | `q * omega * dt` | `q16Mul`, `q30MulQ16` |
| M2 rotate | `q * v * q*` | `q30MulQ15`, `q15Mac` |
| M3 Mahony | `q * accel`, integral update | `q30MulQ15`, `q15Mac` |
| M4 snapshot | Euler, normalise | `q30To*Cdeg`, `q30Normalize` |
| O1 PID | `kp*e`, `ki*e*dt`, `kd*rate` | `q16Mul`, `q16MulQ15` |
| O2 mixer | `rate * axis` | `q16MulQ15` |
| N3 position | E7 to local, `delta/dt` | `cdegToRad`, `q16Div`, `sqrtI64` |
| N4 waypoint | bearing, distance | `radAtan2`, `radToCdeg`, `sqrtI64` |
| S1/S2/S3 | raw to Q15 at full scale | `q15Clamp`, `q15FromRat` |

## 5. Error handling

No error codes; the API is total.

| Input | Behaviour |
|---|---|
| negative root | returns 0 |
| zero denominator | returns 0 |
| zero quaternion | normalise returns identity |
| saturation | clamped to type range |
| angle out of range | test asserts; release wraps |
| `radAtan2(0,0)` | returns 0 |

## 6. Resource budget

Measured on the ESP32-C6 at 160 MHz during G-F1b. Each figure is one
out-of-line call with the empty-loop baseline subtracted; it includes call
overhead and saturation. The earlier estimates assumed inlining and 32-bit
intermediates and are superseded. The cycle table below and the conservative
values in §6.1 were taken on an `-Og` build and are **historical**; the current
default build is `-O2` (`CONFIG_COMPILER_OPTIMIZATION_PERF=y` in
`sdkconfig.defaults` and both target sdkconfigs), so `-O2` cycle counts are not
claimed by this table.

| Function | Measured cycles | Ratio to estimate |
|---|---|---|
| `q15Mul` | 20 | 6.7x |
| `q15Mac` | 27 | 6.8x |
| `q30Mul` | 27 | 3.4x |
| `q16Mul` | 29 | 3.6x |
| `q15Div` | 147 | 2.5x |
| `q16Div` | 152 | 2.5x |
| `q15Sqrt` | 199 | 1.7x |
| `q30SqrtFromSq` | 751 | 3.8x |
| `radAtan2` | 974 | 8.1x |
| `radSinCos` | 783 | 4.9x |
| `q30Normalize` | 1480 | 4.9x |

The cost is dominated by software 64-bit division and variable shifts
(`q30Normalize` has four int64 divisions, `radAtan2` has 20 int64 shifts per
call), not by the arithmetic itself.

### 6.1 Loop budget

The attitude callback runs at 250 Hz: 640000 cycles per 4 ms period. At the
time of the G-F1b measurement the repository's sdkconfig was DEBUG (`-Og`),
where the same calls measure
34 / 65 / 43 / 45 / 162 / 172 / 232 / 701 / 1138 / 918 / 1544 cycles in the
order of the table above. The budget below uses those conservative `-Og`
values; the current default build is `-O2`, so the budget is an upper bound,
not a current measurement.

| Work per period | Assumed calls | Cycles |
|---|---|---|
| accel low-pass | 3 `q15Mac` | 195 |
| Mahony update | ~24 `q30MulQ15`, 3 `q16MulQ15`, 3 `q15Mac` | 1362 |
| quaternion integrate | 6 `q30MulQ16`, 6 `q30MulQ15` | 528 |
| quaternion normalise | 1 `q30Normalize` | 1544 |
| Euler snapshot | 3 `radAtan2`, 1 `q30SqrtFromSq` | 4115 |
| total | | ~7744 |

This table covers the attitude math only: 7744 cycles is 1.2% of the 4 ms
period. The I2C transaction costs 0.39 ms of wall time per period (9.75%) and
is interrupt-driven in the ESP-IDF driver, not a CPU burn; after it the
attitude task has about 3.6 ms left before its own deadline. Whole-firmware CPU
load is not derived from this table. Current O2 image (`0xa8590`): 56% system
load, `control` 12.6–12.9%, `imu` 23.8–24.0% (three 1 s windows). Historical
`-Og` captures: pre-nav-rate (10 Hz nav) 48% system load, `control` 14.7/14.8%,
`imu` 22.6/22.8% (two 1 s windows); post-nav-rate (100 Hz nav) `control`
15.3–15.5%, `imu` 24.0–24.2% (three 1 s windows). See `docs/fc/README.md` §3.

The dominant item is the Euler snapshot at 250 Hz (53% of the attitude cycle).
If it ever needs to shrink, M4 can publish angles at 100 Hz while the
quaternion stays at 250 Hz; it is not required at the current load.

Flash: 5992 B of `.text` at `-Og` (fixed 4986, libfixmath 1006), 8.6 KB at
`-O2` where the wrappers inline. RAM: zero data/bss in `fixed.c`; the CORDIC
table is `const` and lives in flash.

## 7. Tests

### G-F1a (host, blocks L0)

| Test | Method | Pass |
|---|---|---|
| primitive boundaries | exhaustive over `int16` edges, saturation points, zero | no UB, expected values |
| primitive random | 10^7 random pairs vs `double` | error <= 1 LSB |
| mixed format | 10^6 random triples per function | error <= 1 LSB |
| division | random pairs, zero denominator, extremes | error <= 1 LSB, no trap |
| roots | `sqrt(x)^2` vs x over each domain | <= 2 LSB |
| trig identity | `s^2 + c^2` over 4096 radian inputs | <= 2 LSB |
| atan2 quadrants | all four quadrants and axes | <= 1 LSB vs reference |
| normalise | 10^6 random quaternions | norm error < 1e-4 |
| Euler golden | vectors from `02-coordinate-and-units.md` §9 | +-0.5 deg |
| dependency | `nm` on F1 objects | no soft-float, no libm |

### G-F1b (board, blocks V1)

| Test | Pass |
|---|---|
| cycle budget | measured table in §6; loop budget in §6.1 stays below 5% of the 250 Hz period |
| linked image | no float call from F1 code; `nm` and `objdump` show integer F1 symbols only |

G-F1a is a hard gate: L0 does not start until every row passes.

## 8. Acceptance evidence

- `docs/fc/evidence/F1/F1a-record.md` with test counts and tolerance table.
- `docs/fc/evidence/F1/F1b-record.md` with the measured cycle table.
- No deviations from §3 without a scheme change.

## 9. Vendoring and open questions

Vendoring:

- Path `third_party/libfixmath/`, committed (not a submodule), pinned in
  `third_party/libfixmath/VERSION`.
- `LICENSE` verbatim; `THIRD_PARTY.md` lists origin and commit.
- Only needed sources compile: `fix16.c`, `fix16_sqrt.c`, `fix16_trig.c`,
  `fix16_exp.c` if used.
- Firmware includes only `fixed.h`.
- Updating the copy requires rerunning G-F1a.

Open questions:

| # | Question | Default |
|---|---|---|
| 1 | Exact libfixmath commit | `ed9391c33a56078c126e3e7a811a883c8c87daa2`, pinned |
| 2 | `fix16_exp/log` needed by S2 | not needed; the barometric path uses the datasheet integer compensation |
| 3 | `q30SqrtFromSq`: Newton vs shifted `fix16_sqrt` | exact integer square root; 0 LSB error |
| 4 | sin/cos and atan2 provider | integer implementations; libfixmath misses the gate (record F1a) |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| F1a | types, mul/mac/div/clamp/abs, mixed format, `q15FromRat` | `units.h`, `fixed_ref.h` | `test_fixed_primitives` | 350 |
| F1b | four roots, `radSinCos`, `radAtan2`, `radWrapPi`, cdeg conversion | `units.h`, libfixmath headers | `test_fixed_transcendental` | 400 |
| F1c | `q30Normalize`, Euler conversion, quaternion helpers | F1a/F1b headers | `test_fixed_composition` | 300 |

Each segment is one session. A segment that exceeds 1500 output lines is split
again before the next attempt.
