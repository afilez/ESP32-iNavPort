# T3 — SIL Harness

Status: implemented; current contract
Layer: L4
Milestone: V1 / V5
Depends on: M1-M4, O1-O5, N3-N5, T2, T4

## 1. Purpose

Run attitude, control and navigation on the host with a fixed-step clock and
recorded or synthetic inputs, so behaviour is verified before hardware.

## 2. Responsibilities

- Load a scenario: IMU samples, GNSS fixes, RC channels, waypoints.
- Step all services at their rates (500/100/10 Hz) using the fake clock.
- Record outputs: attitude, setpoints, PWM, navigation state.
- Compare against T4 where a float reference exists.
- Emit pass/fail against thresholds.

## 3. Interface

`test/sil/sil.h`:

```c
typedef struct {
    const char *name;
    uint32_t durationMs;
    const char *imuFile;
    const char *gnssFile;
    const char *rcFile;
    uint8_t waypointCount;
    const waypoint_t *waypoints;
} silScenario_t;

bool silRun(const silScenario_t *scenario, silResult_t *result);
```

`silResult_t` carries peak/RMS attitude error, cross-track max, RTH distance,
altitude error and the first failure reason.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `durationMs` (scenario length) | `uint32_t` ms | 2 | 4294967295 | 1 ms | rejected before stepping; never clamped. A length that is not a whole 2 ms multiple is TBD (open question 3) |
| `waypointCount` | `uint8_t` | 0 | 16 (`NAV_MAX_WAYPOINTS`) | 1 | rejected before stepping; never truncated; a non-zero count with `waypoints == NULL` is rejected |
| `waypoint[i].latE7` | `int32_t` E7 deg | -900000000 | 900000000 | 1e-7 deg | rejected before stepping |
| `waypoint[i].lonE7` | `int32_t` E7 deg | -1800000000 | 1800000000 | 1e-7 deg | rejected before stepping |
| `waypoint[i].altMm` | `int32_t` mm | -2147483648 | 2147483647 | 1 mm | stored unchanged; N4 does not consume it |
| Base step period | `uint32_t` ms | 2 | 2 | 1 ms | fixed by the fake clock; the step is never shortened, ticks are counters |
| Derived tick periods (10 ms / 100 ms) | `uint32_t` ms | 10 | 100 | 2 ms | derived from the base step only; not independently settable |
| Replay period of `imuFile` / `gnssFile` / `rcFile` | `uint32_t` ms | 2 | 100 | per log | a gap holds the last value and increments the missing counter; an absent file fails the scenario |
| Peak attitude error threshold | `int32_t` centidegrees | 0 | 500 | 0.01 deg | exceeded: scenario fails (§7) |
| RMS attitude error threshold | `int32_t` centidegrees | 0 | 200 | 0.01 deg | exceeded: scenario fails (§7) |
| Cross-track threshold | `int32_t` cm | 0 | 1000 | 1 cm | exceeded: scenario fails (§7) |
| RTH distance threshold | `int32_t` cm | 0 | 1500 | 1 cm | exceeded: scenario fails (§7) |
| Altitude error threshold | `int32_t` mm | -5000 | 5000 | 1 mm | exceeded: scenario fails (§7) |
| GNSS-loss transition threshold | `uint32_t` ms | 0 | 1000 | 1 ms | exceeded: scenario fails (§7) |

## 4. Behaviour

- Fixed step: 2 ms base, derived 10 ms and 100 ms ticks by counters.
- Inputs are replayed at their native rate; missing samples hold the last
  value and increment a counter.
- A scenario fails when any threshold is exceeded.
- Output is a text report plus optional CSV traces.

## 5. Error handling

- Missing input file: scenario fails with a clear message.
- Invalid scenario: fail before stepping.
- A service returning invalid is recorded, not ignored.

## 6. Resource budget

Host only; a 10-minute scenario should run in under 10 s.

## 7. Tests

- Attitude replay against T4: peak < 5 deg, RMS < 2 deg.
- Mission: cross-track < 10 m.
- RTH: < 15 m.
- Altitude: +-5 m.
- GNSS loss scenario: state transitions within 1 s.

Failing-input cases:

- Missing log: `imuFile` names a file that does not exist; `silRun` returns
  false, `result` names the file and no step runs.
- Zero length: `durationMs = 0` is rejected before stepping.
- Waypoint overflow: `waypointCount = 17`, or a non-zero count with
  `waypoints == NULL`, is rejected before stepping.
- Waypoint out of range: `latE7 = 900000001` is rejected before stepping.
- Service fault: a service returns invalid during stepping; the first failure
  reason is that service and the samples already recorded are kept.
- Threshold: an injected 6 deg attitude offset reports the 5 deg peak limit as
  the failure reason.
- Input gap: a gap in `rcFile` holds the last channel value, increments the
  missing counter and does not fail the scenario by itself.

## 8. Acceptance evidence

SIL reports for each scenario, checked into `test/sil/reports/` or attached to
the milestone record.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Trace format | CSV, 50 Hz decimation |
| 2 | Whether to include sensor noise models | yes, simple Gaussian in the generator |
| 3 | Whether a `durationMs` that is not a whole multiple of the 2 ms step is rejected, floored, or runs a short final step (currently TBD in §3.1) | reject before stepping |
