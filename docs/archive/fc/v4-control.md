> Historical record. Superseded; not a current source.

# V4 — Control Output, Mixer and Failsafe

> **SUPERSEDED.** This document is historical. It describes a control layer
> whose behaviour was invented rather than ported from iNav 8.0.0: a channel-5
> ARM gate, `controlSetpoint_t` with `axesValid`, a scalar `pid_t`, a
> `mixerChannel_t` mixer table with a conventional fixed-wing default, a
> `failsafeRequest_t` request/verdict pair and a 200 ms IMU freshness rule.
> The current contracts are `docs/fc/components/o1-pid.md` (PID),
> `o2-mixer.md` (mixer), `o3-output-layer.md` (output and arm gate) and
> `n5-nav-fsm.md` (navigation setpoints), with the failsafe chain in
> `docs/fc/failsafe-chain-design.md`. Do not implement against this document;
> its text is kept for history only.

Status: draft for approval
Parent: `docs/fc_development_scheme.md` §6 V4 (program scheme)
Predecessor: V1, V2, V3
Successor: V5 (navigation)

This is the implementation-level scheme for V4. It fixes the control setpoint
type, the single output layer, the mixer parameters and the failsafe contract.

**Status note (2026-11-18).** Everything below is the superseded design. It is
not a contract and not a description of current behaviour; the replacements are
named in the banner above.

---

## 1. Goal and runnable increment

At the end of V4 the aircraft can be flown in rate and angle stabilisation:

- rate PID at 100 Hz,
- angle PID cascade on roll/pitch,
- free per-channel mixer with a fixed-wing default table,
- ARM gating and mode selection from `rcChannels_t`,
- one output layer that writes PWM,
- failsafe demonstrated on the bench.

Runnable increment: arm, move the board, and watch the surfaces respond; pull
the RC link and watch every surface centre and throttle drop to zero within
the configured delay.

---

## 2. Scope boundary

### 2.1 In scope

| Area | Included |
|---|---|
| Rate loop | PID with anti-windup at 100 Hz |
| Angle loop | cascade on roll/pitch, rate damping on yaw |
| Mixer | per-channel source/rate/offset/reverse/neutral |
| Output layer | `rc_output.c` extended with `controlSetpoint_t` and `outputMode_t` |
| Modes | MANUAL, STAB, NAV placeholder (NAV is wired in V5) |
| ARM | channel 5, rearm after failsafe |
| Failsafe | RC loss, IMU unhealthy, request from `failsafe.c` |
| Tests | PID, mixer, failsafe, MANUAL parity |

### 2.2 Out of scope

| Excluded | Reason |
|---|---|
| Navigation setpoints | V5 |
| Altitude hold | V5 |
| Launch/landing aids | not required by the definition of done |
| Auto-trim | manual trim through `mixer_offset` |
| Multirotor mixing | fixed-wing only |

---

## 3. Interface contracts

### 3.1 Control setpoint (`main/control/setpoint.h`)

```c
typedef struct {
    q15_t axis[4];      /* roll, pitch, yaw, throttle; MANUAL path */
    q16_t rollDeg;      /* desired roll, degrees, Q16.16; STAB/NAV */
    q16_t pitchDeg;     /* desired pitch, degrees, Q16.16 */
    q16_t yawRateDps;   /* desired yaw rate, deg/s, Q16.16 */
    bool  axesValid;    /* true: use axis[]; false: use the angle fields */
    bool  valid;
} controlSetpoint_t;
```

### 3.2 Output layer (`main/rc/rc_output.h`, extended in V0.8)

```c
typedef enum {
    OUTPUT_MODE_MANUAL,
    OUTPUT_MODE_STAB,
    OUTPUT_MODE_NAV
} outputMode_t;

void rcOutputProcess(const rcChannels_t *rc,
                     const controlSetpoint_t *ctl,
                     outputMode_t mode);
```

Rules:

- `MANUAL` with `ctl == NULL` and `TARGET_MANUAL_MIXER == 0` reproduces the
  current passthrough exactly (bridge).
- `MANUAL` with `TARGET_MANUAL_MIXER == 1` builds axes from RC and runs the
  mixer, so MANUAL and STAB share one physical layout (no servo jump).
- `STAB` and `NAV` require `ctl != NULL && ctl->valid`; otherwise the layer
  falls back to failsafe.
- The layer is the only module that calls `pwmOutputSetChannelUs()` and the
  only owner of `s_armed`, `s_rearmRequired`, `s_failsafe`.
- `failsafe.c` produces a request; it never writes PWM.

### 3.3 PID (`main/control/pid.h`)

```c
typedef struct {
    q16_t kp, ki, kd;
    q16_t integ;
    q16_t outMin, outMax;
    q16_t integMin, integMax;
} pid_t;

void pidReset(pid_t *p);
q16_t pidUpdate(pid_t *p, q16_t error, q16_t rate, uint32_t dtUs);
```

Units: error and output in the same unit as the loop (deg or deg/s).
`pidUpdate` clamps the integrator before computing the output, so saturation
cannot wind it up.

### 3.4 Mixer parameters (`main/control/mixer.h`)

```c
typedef enum {
    MIXER_SRC_NONE,
    MIXER_SRC_ROLL,
    MIXER_SRC_PITCH,
    MIXER_SRC_YAW,
    MIXER_SRC_THROTTLE
} mixerSource_t;

typedef struct {
    mixerSource_t src;
    q16_t rate;        /* microseconds at full deflection, signed */
    q16_t offset;      /* microseconds, Q16.16 */
    bool  reverse;
    uint16_t neutral;  /* microseconds */
} mixerChannel_t;

void mixerApply(const controlSetpoint_t *ctl, uint16_t outUs[],
                uint8_t channelCount);
```

Axis source: `axesValid` selects the direct MANUAL axes; otherwise the mixer
normalizes the angle/rate fields by the configured limits.

Default table (program scheme §4.3):

| PWM | Source | Rate | Offset | Reverse | Neutral |
|---|---|---|---|---|---|
| 0 | roll | +500 | 0 | false | 1500 |
| 1 | roll | -500 | 0 | false | 1500 |
| 2 | throttle | +1000 | 0 | false | 1000 |
| 3 | pitch | +500 | 0 | false | 1500 |
| 4 | yaw | +500 | 0 | false | 1500 |

Output: `clamp(neutral + effectiveRate * axis + offset, 1000, 2000)`, with
`effectiveRate = reverse ? -rate : rate`.

### 3.5 Failsafe (`main/control/failsafe.h`)

```c
typedef struct {
    bool rcLost;
    bool imuUnhealthy;
    bool navFault;
} failsafeRequest_t;

failsafeRequest_t failsafeEvaluate(const rcChannels_t *rc,
                                   uint32_t nowMs,
                                   const imuSample_t *imu);
```

Rules:

- `rcLost` when `!rc->valid` or the last update is older than
  `TARGET_RC_FAILSAFE_MS`.
- `imuUnhealthy` when the attitude snapshot is invalid or older than 200 ms.
- The output layer maps any request to: surfaces centre, throttle zero, disarm,
  rearm required.

---

## 4. Manual-control independent track

Manual control is an independent track, not the tail of the sensor chain.

MANUAL requires exactly three things:

1. a valid `rcChannels_t` source,
2. the mixer (`main/control/mixer.c`),
3. the output layer and the PWM HAL (`main/rc/rc_output.c`, `pwm/*`).

MANUAL requires no IMU, no barometer, no magnetometer, no attitude estimate and
no calibration. No V0, V1, V2 or V3 checkpoint is a prerequisite for it.
`OUTPUT_MODE_MANUAL` with `axesValid == true` and `TARGET_MANUAL_MIXER == 1`
never reads `imuSample_t` (§3.2). The one IMU dependency in this milestone is
the `imuUnhealthy` input of `failsafeEvaluate()` (§3.5), which is why V4-5 is
split in §4.1.

Dependency statement:

- MANUAL: `rcChannels_t` -> mixer -> PWM. No attitude input.
- STAB/NAV: additionally require a valid `controlSetpoint_t`, which is produced
  from the V1 attitude estimate and made usable by V3 calibration.

### 4.1 Acceptance items that run without sensors

| Item | Criterion (`03-interface-and-acceptance.md`) | Needs attitude? | Note |
|---|---|---|---|
| V4-2 | every source x channel and both rate signs verified | no | host test of the mixer only |
| V4-3 | PWM 50 Hz, 1000-2000 us on all five channels | no | scope on the output layer |
| V4-4 | ARM off keeps throttle zero; mode switch works | no | RC, ARM gating and output layer |
| V4-5, `rcLost` half | RC loss to safe output within 100 ms + 20 ms | no | the `rcLost` path of `failsafeEvaluate` |
| V4-6 | bridge passthrough unchanged; FC MANUAL equals the mixer on RC axes | no | RC, mixer and PWM comparison |

The remaining items cannot close without sensors:

| Item | Blocker |
|---|---|
| V4-1 | closed-loop step response needs the attitude reference (V1) |
| V4-5, `imuUnhealthy` half | needs a valid-then-stale `imuSample_t` (V1) |
| V4-7 | stabilised bench/ground flight |

V4-5 is a single acceptance item with two inputs. Only its `rcLost` half can be
captured without sensors, and the item stays open until both halves are
captured.

### 4.2 Ordering change

Before: one serial chain, V0 -> V1 -> V2 -> V3 -> V4, and inside V4 the rows
ran V4.1 -> V4.6. The previous build-cost note deferred O5 (the 100 Hz service)
to L3 "only after the attitude service exists", so all of V4 waited for V1.

After: two tracks that share the output layer.

| Track | Rows | Entry condition | Exit |
|---|---|---|---|
| A, manual control | V4.2, V4.3, V4.4, the `rcLost` half of V4.5, the MANUAL part of V4.6 | an RC source and the PWM layer exist | V4-2, V4-3, V4-4, V4-6 captured; V4-5 half-captured |
| B, stabilisation | V4.1, the STAB/NAV part of V4.3, the `imuUnhealthy` half of V4.5, the stabilised part of V4.6, V4-7 | V1 attitude plus V3 calibration | V4-1, V4-5, V4-7 captured |

Consequences:

- `main/control/control.c` and the 100 Hz service can be assembled for track A
  first. STAB/NAV stay unreachable until `ctl->valid` can be produced, which is
  the existing guard in §3.2 and needs no second code path.
- Track A closing does not close V4 and does not support any stabilisation
  claim. V4 closes when both tracks close.
- The IBUS2 bench record (`evidence/integration/ibus2-hardware.md`) already
  shows RC -> PWM end to end with no IMU attached. It does not close V4-3,
  because this target has no waveform capture, and it does not close V4-4,
  because ARM gating was not exercised.

---

## 5. Work breakdown

| ID | Change | Files | Verification |
|---|---|---|---|
| V4.1 | PID with anti-windup | `main/control/pid.c/.h`, `test/spec/test_pid.c` | step response, clamp, reset |
| V4.2 | Mixer and default table | `main/control/mixer.c/.h`, `test/spec/test_mixer.c` | every source x channel, both rate signs, clamp |
| V4.3 | Output layer STAB/NAV + 100 Hz task | `main/rc/rc_output.c`, `main/control/control.c`, `main/fc_main.c` | scope: 50 Hz, 1000-2000 us on all channels |
| V4.4 | ARM and mode selection | `main/control/control.c/.h` (O5), `main/rc/rc_output.c` | ARM off keeps throttle at zero; mode switch takes effect |
| V4.5 | Failsafe | `main/control/failsafe.c/.h`, `test/spec/test_failsafe.c` | RC loss and IMU failure within 100 ms + 20 ms |
| V4.6 | Bench and ground flight | none | rate mode, then angle mode, recorded |

Gate for every row: build exit 0, host tests exit 0, and the row's
verification captured.

V4.2, V4.3, V4.4 and the `rcLost` half of V4.5 belong to track A (§4.2). They
are not blocked by V1, V2 or V3 and must not be sequenced behind them.

---

## 6. Resource budget

| Resource | Budget | Basis |
|---|---|---|
| CPU at 100 Hz | < 5% | 600 MAC plus mixer, feasibility study §6 |
| RAM | < 2 KB (PID states + mixer table) | static |
| Flash | < 12 KB added | control plus mixer plus failsafe |
| PWM latency | < 10 ms from setpoint to pulse | 100 Hz control task |
| Jitter | < 1 ms | `esp_timer` for the 500 Hz base, control derived by counter |

The control task must not call `printf`. Mode and failsafe transitions are
logged from the housekeeping task.

---

## 7. Failure modes and rollback

| Failure | Behaviour | Rollback |
|---|---|---|
| PID oscillation | rate mode oscillates | lower P, raise filter cut-off; do not touch the mixer |
| Mixer sign wrong | surface moves the wrong way | negate `mixer_rate` or set `mixer_reverse` |
| ARM stuck | throttle stays zero | check channel 5 range and `TARGET_ARM_THRESHOLD_US` |
| Failsafe not triggered | link loss keeps last output | check `lastUpdateMs` and `TARGET_RC_FAILSAFE_MS` |
| MANUAL parity fails | bridge passthrough differs, or FC MANUAL jumps on mode switch | fix the dispatch; V4 cannot close |
| IMU unhealthy false positive | intermittent failsafe | check snapshot age and validity flags |

---

## 8. Open questions

| # | Question | Needed by | Default |
|---|---|---|---|
| 1 | Mode channel and switch positions | V4.4 | channel 6, three positions |
| 2 | Rate/angle PID defaults per axis | V4.1 | conservative, tuned on the bench |
| 3 | Throttle curve | V4.2 | linear, `mixer_rate` +1000 |
| 4 | Whether NAV mode is selectable before V5 | V4.4 | no; the mode exists but is rejected until V5 |

---

## 9. Build cost

| Item | Value |
|---|---|
| Components | O1-O5 (5) |
| Layers | L2-L4 |
| Acceptance items | 7 |
| Code | 600-900 lines including tests |

Cost is counted in components and layers. O1 and O2 are accepted in L1/L2
against synthetic inputs; O5 (the 100 Hz service) is accepted in L3 as soon as
an RC source exists, because MANUAL needs no attitude service (§4.2). The
STAB/NAV paths through O5 still wait for the attitude service.

---

## 2026-11-17 amendment (geozone remediation plan, C0–C6)

- **Setpoint domain**: `controlSetpoint_t.axis[0..2]` are the signed iNav
  command domain **±500**, `axis[3]` is Q15 throttle; `axesValid` marks a
  usable roll/pitch/yaw triple. Manual sticks are converted once, in
  `controlComputeRcCommand()`. The previous Q15 manual builder is removed.
- **PID domain**: fixed-wing PID limits are `PID_MIXER_FULL_AUTHORITY_Q16`
  (500 << 16). `PID_TERM_LIMIT_Q16` no longer caps at 100. Stored gains are
  not rescaled: a bench retune is required.
- **Rate dynamics**: the official curve is ported behind
  `control/rate_dynamics.*` and applied to ROLL/PITCH/YAW in non-manual modes
  only; the default profile is the bit-exact no-op path.
- **Turn assistant**: full official `pidTurnAssistant()` behind the
  `TURN ASSIST` box (`BOXTURNASSIST`, permanent id 35), gated on ANGLE or
  HORIZON; there is no unconditional yaw assist.
- **Arming/output**: geozone blocking is reported as `0x40` and never as
  `NAVIGATION_UNSAFE` (0x800); the disarmed output policy is the table in
  `o3-output-layer.md` §12.
- **Channel map**: `rxInputConfig.channelMap` is the only owner; `rx_map_0..3`
  are deleted.
