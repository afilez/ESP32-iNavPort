# M1 — Attitude Math Utilities

Status: implemented; current contract
Layer: L1
Milestone: V1
Depends on: F1

## 1. Purpose

Provide the attitude-specific filters and wrappers built on top of F1. It does
not implement arithmetic primitives, does not convert units (F1 owns the
radian boundary) and does not call libm.

## 2. Responsibilities

- First-order low-pass filter on a normalized value.
- Slew-rate limiter on a normalized value.
- Centidegree wrapping to +-180 and to 0..35999.

## 3. Interface

`main/math/attitude_math.h`:

```c
int32_t cdegWrap180(int32_t cdeg);   /* result in [-18000, 18000) */
int32_t cdegWrap360(int32_t cdeg);   /* result in [0, 35999] */
q15_t   q15Lpf(q15_t state, q15_t input, q15_t alpha);
q15_t   q15RateLimit(q15_t prev, q15_t target, q15_t maxDelta);
```

### 3.1 Numeric ranges

| Function | Input | Output | Overflow |
|---|---|---|---|
| `cdegWrap180` | any `int32` | [-18000, 18000) | total (integer modulo) |
| `cdegWrap360` | any `int32` | [0, 35999] | total |
| `q15Lpf` | alpha in [0, 32767] | [-1, 1) | saturate; alpha clamped |
| `q15RateLimit` | any `q15` triple | [-1, 1) | saturate; `maxDelta >= 0` |

## 4. Behaviour

- `cdegWrap180`: reduce modulo 36000, then map to [-18000, 18000).
- `cdegWrap360`: reduce modulo 36000, negative input adds 36000.
- `q15Lpf`: `state + alpha * (input - state)`, one `q15Mul`; `alpha = 32767`
  passes the input through.
- `q15RateLimit`: clamp the step to `maxDelta`, preserving direction.

No degree/radian conversion here: `cdegToRad` and `radToCdeg` are in F1.

## 5. Error handling

No error codes; functions are total. Saturation is applied where the result
can exceed the type range.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | < 20 per call |
| RAM | none (state is caller-owned) |
| Flash | < 1 KB |

## 7. Tests

- Wrap: +-18000, +-36000, +-54000, `INT32_MIN` and `INT32_MAX`.
- LPF: step response matches the analytic first-order curve within 1 LSB;
  alpha 0, 32767, out-of-range.
- Rate limit: positive and negative steps, zero delta, zero `maxDelta`.
- No libm symbols, no float.

## 8. Acceptance evidence

`test_attitude_math` output and the static check from
`docs/archive/fc/04-foundation-bootstrap.md` §8.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Second-order filter | no in V1 |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| 1 | both wraps, LPF, rate limit | `fixed.h` | `test_attitude_math` | 120 |
