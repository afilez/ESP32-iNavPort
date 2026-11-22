# N3 — Position

Status: implemented (host/build; bench pending)
Layer: L1 conversion core / L4 data-provision contract
Milestone: V5
Depends on: N1 (fix type), F1; data provision uses M4, S2, airspeed/wind and arming state
Scope: position conversion plus navigation data provision

## 1. Purpose

Convert GNSS fixes into a local tangent-plane position in centimetres and a
velocity in Q16.16 m/s. This document also carries the navigation-module
contract for selecting the measured or estimated navigation fix and owning the
derived fix state.

## 2. Responsibilities

- Set the origin from the first valid fix or from home.
- Convert each fix to north/east centimetres.
- Derive velocity from the receiver NED velocity or position differences,
  with a fallback to GNSS speed.
- Reject fixes that are stale or invalid.
- Dead-reckon north/east with the iNav prediction step from the estimated
  horizontal velocity, for `nav_position_timeout` seconds after the last valid
  fix, decaying the velocity once the GPS topic times out.
- Never overflow within 1000 km.
- Provide the selected navigation fix: measured fix or the estimated fix.
- Own `GPS_FIX`, `GPS_FIX_HOME` and `GPS_ESTIMATED_FIX` transitions.
- Never parse a provider protocol and never run a failsafe phase.

### 2.1 Navigation data provision (measured / estimated fix)

Ownership: this is a navigation-module contract, not a GNSS driver feature.
The GNSS driver supplies a measured `gnssFix_t` and a timeout notification;
this module selects the navigation fix and owns the derived state. Failsafe
consumes that state and does not synthesize it.

Reference behavior (iNav 8.0):

- `canEstimateGPSFix()` requires `allow_gps_fix_estimation`, `AIRPLANE`, a
  detected/healthy barometer, `WAS_EVER_ARMED` and `GPS_FIX_HOME`
  (`io/gps.c:226-242`).
- While a real 3D fix exists or estimation is not allowed, retain the measured
  lat/lon/alt. Otherwise synthesize a 3D solution from the attitude forward
  vector, airspeed or `fixedWingReferenceAirspeed`, wind, home altitude and
  baro (`io/gps.c:273-344`).
- Estimated fields: `fixType = 3D`, `hdop = 99`, `numSat = 99`,
  `eph = 100`, `epv = 100`, `validVelNE = true`, `validVelD = false`,
  `validEPE = true`, `validTime = false`; update llh, ground speed,
  ground course and `velNED` (`io/gps.c:295-349`).
- Force horizontal velocity to zero on `LANDING_DETECTED`, or on
  `NAV_STATE_RTH_LANDING` with zero throttle (`io/gps.c:325-328`).
- Driver-data path runs estimation after copying the measured solution
  (`io/gps.c:353-360`); the timeout path resets the solution, disables
  `GPS_FIX`, estimates, and publishes a timeout solution when 3D
  (`io/gps.c:430-444`).
- `GPS_ESTIMATED_FIX` is set from the `numSat == 99` sentinel and clears
  `GPS_FIX`; otherwise `GPS_ESTIMATED_FIX` is cleared and `GPS_FIX` is set only
  for a 3D fix with `numSat >= gps_min_sats` (`io/gps.c:368-391`).

Project binding (`PROJECT_INTEGRATION`):

1. `GPS_FIX_HOME = (1 << 0)`, `GPS_FIX = (1 << 1)` and
   `GPS_ESTIMATED_FIX = (1 << 10)` live in the shared state flags. W10 moves
   `AUTO_TUNE` from state bit 10 to `flightModeFlags` bit 10 first.
2. `WAS_EVER_ARMED = (1 << 3)` in the arming flags; it latches on the first
   arm and clears only on explicit reset.
3. Inputs: measured fix and timeout from the GNSS driver; attitude snapshot
   and `quatRotate()` for the earth-frame forward vector; baro detection and
   altitude; `positionGetOrigin()` / origin altitude; airspeed via
   `bridgeHasValidReading()`/`bridgeGetAirspeedCms()`; wind via
   `windEstimatorValid()`/`windEstimatorSpeed()`; `navRthGetPhase()`; a
   read-only `controlGetThrottleUs()`.
4. `GPS_ESTIMATED_FIX` and `GPS_FIX` are mutually exclusive. A measured fix
   clears the estimate; a timeout estimate sets it and publishes the sentinel
   fields above.
5. A timeout estimate updates the published timestamp to now while
   `gnssSolutionHasCommunication()` remains false. This is required by the
   project's 1 s age gate; iNav has no equivalent age gate.
6. `allow_gps_fix_estimation` defaults OFF and
   `failsafe_gps_fix_estimation_delay` defaults 7 (range -1..600, minimum
   effective delay 7 s). The latter is settings-only; the 20-byte MSP failsafe
   layout does not change.
7. GNSS source ownership: the real provider (`gnssSolutionWriteDriver()` /
   `gnssSolutionPublish()`) and the MSP `MSP_SIMULATOR` HIL block
   (`gnssSolutionWriteHil()` / `gnssSolutionPublishHil()`) are alternate
   sources, never two writers to one buffer. While a HIL session owns the
   source, real driver writes and the real publish path are ignored, so a HIL
   position and a real no-fix/position cannot alternate in the published
   solution. A HIL no-fix frame is a complete zeroed no-fix and never inherits
   the real lat/lon/velocity from the driver (iNav `fc_msp.c:3998-4028`
   advances a single buffer; the project splits the sources).
8. `gnssSolutionHilReset()` ends HIL ownership on HIL entry, explicit
   disconnect and the `hilTick()` timeout. If HIL actually owned the published
   solution, it clears the HIL data, invalidates that published solution
   immediately (no HIL ghost), disables `GPS_FIX`/`GPS_ESTIMATED_FIX` and
   clears communication. A HIL entry without a HIL GPS sample leaves a live
   real solution untouched. The generic `gnssSolutionReset()` and timeout path
   never clear HIL ownership.
9. Consumers: N5 navigation uses the selected fix; O4 failsafe uses
   `GPS_FIX`/`GPS_ESTIMATED_FIX` for min-distance and
   `checkGPSFixFailsafe()`. No consumer may call `gnssSolutionHasCommunication()`
   as a fix.

Failsafe consumer details are in `docs/fc/failsafe-chain-design.md` §9.8;
this section owns the producer and state behavior.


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
void positionSetValidTimeoutMs(uint32_t timeoutMs);
const position_t *positionGet(void);
int64_t positionDistanceSqCm(const position_t *a, const position_t *b);
```

`positionSetValidTimeoutMs()` is the producer-side binding for
`nav_position_timeout` (iNav 8.0 `settings.yaml:2698-2703`,
`navigation.h:296` `pos_failure_timeout`). N5 calls it on every update with
`1000 * nav_position_timeout`; `0` disables dead reckoning and its emergency
transition. The module default is `GPS_TIMEOUT_MS`, so tests and reduced
targets that never call the setter keep the 1 s freshness gate.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `northCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | saturates at the int32 limits (about +-21475 km); the 1000 km contract keeps normal operation far inside |
| `eastCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | as `northCm` |
| `vNorth` | `q16_t` Q16.16 m/s | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 m/s | saturates at +-32768 m/s |
| `vEast` | `q16_t` Q16.16 m/s | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 m/s | saturates at +-32768 m/s |
| `timestampMs` | `uint32` ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (49.7 days) |
| `positionSetValidTimeoutMs` | `uint32` ms | 0 | 4294967295 | 1 ms | 0 disables dead reckoning; the caller bounds the value before scaling seconds to ms |
| `valid` | `bool` | 0 | 1 | - | no arithmetic; false is authoritative |
| `origin->latE7`, `fix->latE7` | `int32` E7 degrees | -900000000 | 900000000 | 1e-7 deg | out-of-range fix rejected: `valid = false`, position holds the last value |
| `origin->lonE7`, `fix->lonE7` | `int32` E7 degrees | -1800000000 | 1800000000 | 1e-7 deg | as the latitude row |
| `origin->timestampMs`, `fix->timestampMs` | `uint32` ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (49.7 days); staleness is judged on this value |
| `positionDistanceSqCm` return | `int64` cm^2 | 0 | 9223372036854775807 | 1 cm^2 | the sum of two int32-cm squares fits int64; saturates at INT64_MAX |

## 4. Behaviour

- Origin: first valid fix after boot, or `positionSetOrigin`.
- Conversion: E7 degrees to `rad_t` (Q16.16), then a local flat-earth
  approximation with the origin latitude; error < 1 m over 10 km.
- Velocities: the receiver NED velocity when `validVelNE` is set
  (iNav 8.0 `navigation_pos_estimator.c:232-237`); otherwise the position
  delta / dt averaged with the previous estimate
  (`navigation_pos_estimator.c:238-239`); when the fix-timestamp delta is zero,
  the GNSS speed and course are used instead.
- Dead reckoning (iNav 8.0 `navigation_pos_estimator.c:534-545`): while the
  last valid fix is older than the freshness gate but younger than the
  configured valid timeout, `positionUpdate()` sets `valid = true` and runs the
  iNav prediction step: the estimate is integrated from `vNorth/vEast` at every
  update (`pos += vel * dt`, `:536-538`). The acceleration term (`:539-545`) is
  skipped because it requires `navIsHeadingUsable()`, which with a GNSS fix
  requires `isImuHeadingValid()` (`:469-480`, `flight/imu.c:881-884`); this
  target has no INS and no compass, so the velocity-only branch is the iNav
  fallback that applies. Integration runs in Q16.16 centimetres, saturating at
  the int32 centimetre limits. Once the GPS topic is older than
  `INAV_GPS_TIMEOUT_MS` (`navigation_pos_estimator_private.h:43`) no XY
  correction is available and the velocity is decayed with `inav_w_xy_res_v`
  = 0.5 /s (`:762-766`, `settings.yaml:2463-2466`). The valid window stays the
  `nav_position_timeout` contract (`iNav navigation.c:2779-2790`,
  `pos_failure_timeout`), which the navigation layer binds through
  `positionSetValidTimeoutMs()`. Altitude (`altMm`, `gpsAltMm`) and vertical
  velocity (`vDown`, `gpsVDown`) keep their last values; no vertical model is
  invented.
- `positionGet` returns a pointer to static state; readers copy.
- Distance squared uses int64; no overflow below 1000 km.

## 5. Error handling

- Invalid or stale fix: horizontal position is predicted (integrated from the
  estimated velocity) while the valid timeout has not expired; the velocity
  decays after the GPS topic times out. After expiry (or with no prior valid
  sample) `valid = false` and the last horizontal value is held.
- Origin not set: `positionUpdate` sets it from the first valid fix.
- Large jump (> 100 m in one update): rejected as a glitch, counter
  incremented.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 104 B (60 B `position_t` + 44 B static state) |
| CPU | < 0.5% at 5 Hz |

## 7. Tests

- `test_position`: known E7 pairs -> expected centimetres.
- 1 km track reconstruction within 2 m.
- Distance squared vs a reference for 1 m, 1 km, 100 km.
- Glitch rejection and stale fix.
- Dead reckoning: invalid fix keeps `valid = true` and predicts from the
  estimated velocity; expiry and `positionSetValidTimeoutMs(0)` clear `valid`.
- Prediction: `test_prediction_integrates_gps_ned_velocity` (receiver NED
  velocity, iNav `navigation_pos_estimator.c:232-237` + `:536-538`),
  `test_prediction_falls_back_to_coordinate_velocity` (`:238-239`),
  `test_prediction_decays_velocity_after_gps_timeout` (`:762-766`,
  `navigation_pos_estimator_private.h:43`),
  `test_prediction_expires_at_valid_timeout` (`nav_position_timeout` window)
  and `test_prediction_reanchors_on_new_fix`.
- Failure: stale fix (timestamp older than the freshness window): horizontals
  are dead-reckoned, `valid = true` until the configured timeout, then
  `valid = false` with the last position held.
- Failure: origin unset: the first valid fix is adopted as origin, the second
  fix gives non-zero north/east.
- Failure: 100 m jump in one update (for example a 10001 cm step): rejected as a
  glitch, glitch counter incremented, position unchanged.
- Data provision: `canEstimateGPSFix()` prerequisites; measured-fix pass-through;
  timeout estimate; sentinel fields; measured-fix clear; `GPS_FIX`/
  `GPS_ESTIMATED_FIX` mutual exclusion; timeout timestamp freshness.
- Data provision: airspeed vs `fw_reference_airspeed`, wind addition, and
  landing/RTH-landing zero velocity.

## 8. Acceptance evidence

Test output and a track plot with error statistics.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Flat-earth vs full geodesic | flat-earth; revisit if error exceeds 2 m at 10 km |
