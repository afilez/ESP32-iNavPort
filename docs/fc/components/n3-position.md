# N3 — Position

Status: draft
Layer: L1
Milestone: V5
Depends on: N1 (fix type), F1

## 1. Purpose

Convert GNSS fixes into a local tangent-plane position in centimetres and a
velocity in Q16.16 m/s.

## 2. Responsibilities

- Set the origin from the first valid fix or from home.
- Convert each fix to north/east centimetres.
- Derive velocity from position differences, with a fallback to GNSS speed.
- Reject fixes that are stale or invalid.
- Never overflow within 1000 km.

## 3. Interface

`main/nav/position.h`:

```c
typedef struct {
    int32_t northCm;
    int32_t eastCm;
    q16_t   vNorth;
    q16_t   vEast;
    uint32_t timestampMs;
    bool valid;
} position_t;

void positionInit(const gnssFix_t *origin);
void positionSetOrigin(const gnssFix_t *origin);
void positionUpdate(const gnssFix_t *fix);
const position_t *positionGet(void);
int64_t positionDistanceSqCm(const position_t *a, const position_t *b);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `northCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | saturates at the int32 limits (about +-21475 km); the 1000 km contract keeps normal operation far inside |
| `eastCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | as `northCm` |
| `vNorth` | `q16_t` Q16.16 m/s | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 m/s | saturates at +-32768 m/s |
| `vEast` | `q16_t` Q16.16 m/s | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 m/s | saturates at +-32768 m/s |
| `timestampMs` | `uint32` ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (49.7 days) |
| `valid` | `bool` | 0 | 1 | - | no arithmetic; false is authoritative |
| `origin->latE7`, `fix->latE7` | `int32` E7 degrees | -900000000 | 900000000 | 1e-7 deg | out-of-range fix rejected: `valid = false`, position holds the last value |
| `origin->lonE7`, `fix->lonE7` | `int32` E7 degrees | -1800000000 | 1800000000 | 1e-7 deg | as the latitude row |
| `origin->timestampMs`, `fix->timestampMs` | `uint32` ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (49.7 days); staleness is judged on this value |
| `positionDistanceSqCm` return | `int64` cm^2 | 0 | 9223372036854775807 | 1 cm^2 | the sum of two int32-cm squares fits int64; saturates at INT64_MAX |

## 4. Behaviour

- Origin: first valid fix after boot, or `positionSetOrigin`.
- Conversion: E7 degrees to `rad_t` (Q16.16), then a local flat-earth
  approximation with the origin latitude; error < 1 m over 10 km.
- Velocities: position delta / dt, low-pass filtered; if dt is invalid, use
  GNSS speed and course.
- `positionGet` returns a pointer to static state; readers copy.
- Distance squared uses int64; no overflow below 1000 km.

## 5. Error handling

- Invalid or stale fix: `valid = false`, position holds the last value.
- Origin not set: `positionUpdate` sets it from the first valid fix.
- Large jump (> 100 m in one update): rejected as a glitch, counter
  incremented.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 32 B |
| CPU | < 0.5% at 5 Hz |

## 7. Tests

- `test_position`: known E7 pairs -> expected centimetres.
- 1 km track reconstruction within 2 m.
- Distance squared vs a reference for 1 m, 1 km, 100 km.
- Glitch rejection and stale fix.
- Failure: stale fix (timestamp older than the freshness window): `valid = false`,
  position unchanged.
- Failure: origin unset: the first valid fix is adopted as origin, the second
  fix gives non-zero north/east.
- Failure: 100 m jump in one update (for example a 10001 cm step): rejected as a
  glitch, glitch counter incremented, position unchanged.

## 8. Acceptance evidence

Test output and a track plot with error statistics.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Flat-earth vs full geodesic | flat-earth; revisit if error exceeds 2 m at 10 km |
