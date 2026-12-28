# Verifying a port against iNav by executing iNav

Status: method record, 2026-11-17. No probe is part of this document.
Applies to: any behaviour this firmware claims to port from iNav 8.0.0.

## 0. Why this exists

Line-by-line reading has repeatedly failed to find real defects in this tree:

- `rate_dynamics.c` was compiled but never linked into the image (weak
  references do not pull archive members);
- injected GNSS solutions were cleared by the protocol timeout because the
  official HIL bypass was missing;
- an empty waypoint table made `navSetMode(NAV_WP)` fall back to MANUAL with no
  diagnostic.

Every one of them was found by accident (bench, HIL, or a user report), not by
review. The rule that follows from this: **a behaviour is only verified when
the reference implementation was executed and its output recorded.** Reading
the reference is a search tool, not evidence.

## 1. Two executable methods

| Method | What it executes | Hardware | Settles |
|---|---|---|---|
| U. Unit probe on the reference tree | iNav functions, direct arguments | none | pure functions, sign conventions, scaling, ranges, table contents |
| S. SIL baseline | the whole iNav firmware | none (X-Plane optional) | state machines, timing, mode selection, failsafe phases, nav progression |

The reference is the local tree `tools/reference/inav` (symlink to
`tools/reference/inav`; `CMakeLists.txt`: `project(INAV VERSION 8.0.0)`,
HEAD `87c503bceda9fc6d2fdc1c7d10d43caeac06610b`). It is the single authority:
probes copy that tree, never a separate tagged checkout.

## 2. Method U — unit probe on the reference

### 2.1 Base suite

```bash
cp -aL tools/reference/inav build/inav-probe && cd build/inav-probe
mkdir build && cd build
cmake -DTOOLCHAIN= -DCMAKE_BUILD_TYPE=Debug ..
make check
```

`make check` builds every `src/test/unit/*_unittest.cc`. In the reference tree, 10 of
31 tests are active and 21 are disabled as `*.cc.txt`, including the ones that
matter here: `flight_failsafe`, `flight_mixer`, `flight_imu`, `navigation`,
`rc_controls`, `rx_rx`.

### 2.2 Probe template

The reference entry points are often `static`, so the probe needs one change in
the throwaway copy:

1. remove `static` from the function under test (one word, copy only);
2. add `src/test/unit/<name>_unittest.cc` with explicit premises and one
   assertion;
3. add its source list in `src/test/unit/CMakeLists.txt`:

   ```
   set_property(SOURCE <name>_unittest.cc PROPERTY depends
       "<file>.c" "<dependency>.c")
   ```

4. add `-Wl,--gc-sections` with `-ffunction-sections -fdata-sections` so the
   unused parts of the translation unit do not need stubs:

   ```bash
   cmake -DTOOLCHAIN= -DCMAKE_BUILD_TYPE=Debug \
         -DCMAKE_C_FLAGS="-ffunction-sections -fdata-sections" \
         -DCMAKE_CXX_FLAGS="-ffunction-sections -fdata-sections" \
         -DCMAKE_EXE_LINKER_FLAGS="-Wl,--gc-sections" ..
   make <name>_unittest && ./src/test/unit/<name>_unittest
   ```

5. record the printed values, delete the copy.

### 2.3 Worked example: manual yaw sign (recorded 2026-11-17)

Premises: `MANUAL_MODE` set, `rcData[YAW] = 1000` (stick left, channel
minimum), expo 0, deadband 0, manual rates 100.

Probe body (abridged):

```cpp
int16_t rcCommand[4];
uint32_t flightModeFlags;
attitudeEulerAngles_t attitude;
const controlRateConfig_t *currentControlRateProfile;
rcControlsConfig_t rcControlsConfig_System;
rcControlsConfig_t rcControlsConfig_Copy;
int32_t debug[DEBUG32_VALUE_COUNT];
uint8_t debugMode;

bool failsafeShouldApplyControlInput(void) { return false; }
void failsafeApplyControlInput(void) {}
void failsafeUpdateRcCommandValues(void) {}
int  applyRateDynamics(int v, const int axis, const float dT) { return v; }
int16_t throttleStickMixedValue(void) { return 1000; }
int16_t rxGetChannelValue(unsigned ch) { return ch == YAW ? 1000 : 1500; }

TEST_F(Probe, manual_yaw_stick_min)
{
    processPilotAndFailSafeActions(0.01f);
    printf("rcCommand[YAW]=%d\n", rcCommand[YAW]);
    EXPECT_LT(rcCommand[YAW], 0);   /* the hypothesis under test */
}
```

Observed: `rcData[YAW]=1000 -> rcCommand[YAW]=500`.

Reading: iNav's manual yaw channel is negated at `fc_core.c:392` in the
declared authority. `INPUT_STABILIZED_YAW` therefore carries the
negated value while `INPUT_RC_YAW` carries the raw channel, which is exactly
what a hardware comparison on an STM32F401 target showed. The `EXPECT_LT`
failure is the probe working as intended: it prints the reference value and
the assertion states the hypothesis being tested.

### 2.4 Probe checklist

- state every premise that affects the result (mode bits, rates, expo,
  deadband, servo parameters, platform type);
- one observable per probe;
- print the reference value even when the assertion passes;
- never copy the project's formula into the probe — the probe must call the
  reference source;
- if a disabled upstream test already covers the case, enable it first
  (`git mv` the `.cc.txt` inside the copy) instead of writing a new probe.

## 3. Method S — SIL baseline

iNav SITL builds the full firmware for the host:

```bash
cp -aL tools/reference/inav build/inav-sitl && cd build/inav-sitl
mkdir build_SITL && cd build_SITL
cmake -DSITL=ON ..
make -j
```

- UARTs become TCP listeners from port 5760 upward; UART1 is 5760.
- X-Plane is one option, not a requirement: SITL accepts RC through
  `receiver_type = MSP` + `MSP_SET_RAW_RC`, and a solution through
  `MSP_SET_RAW_GPS`. An X-Plane HITL client is only needed when the attitude
  or the physics must come from the simulator.
- The project has its own SIL in `test/sil` with scenario files and CSVs under
  `test/sil/reports`.

Baseline procedure:

1. Write the scenario once, as data: initial mode, channel timeline, GPS
   timeline, mixer/servo/failsafe/nav parameters.
2. Run it against iNav SITL; record the state at fixed timestamps.
3. Run the same data through the project SIL; record the same fields.
4. Diff; the first diverging field is the finding.

Fields worth recording: `output_mode`, `nav_valid`, active box bitmap, arming
flags, per-servo pulse, active waypoint index, RTH phase, failsafe phase.

Caveat: SITL's default target differs from `FC_C6_GY87` (sensor backend,
platform type). Any difference that follows from the target itself must be
recorded as a declared difference before conclusions are drawn.

## 4. Comparison protocol

For anything compared across two builds:

- same platform type (`PLATFORM_AIRPLANE`), same mode bits;
- same `smix` rules **including rate signs**, same `servo` min/mid/max/rate;
- same rates/expo/deadband, same channel map;
- same failsafe and navigation parameters;
- same input timeline and the same sampling instants;
- record the reference commit and the exact command line next to the numbers.

A comparison that changes any of these is not a comparison.

## 5. Record format

```markdown
# <behaviour> — reference probe
Reference: tools/reference/inav @ 87c503b (CMakeLists 8.0.0)
Method: U | S
Premises: ...
Stimulus: ...
Reference result: ...
Project result: ...
Verdict: identical | declared difference | defect
Evidence: file:line at run time, command, raw output
```

Store records under `docs/fc/evidence/inav-probe/<behaviour>.md`. A record
without a raw output is not evidence.

## 6. Open items to settle this way

| Item | Method | Why it matters |
|---|---|---|
| Failsafe phase transitions on RX loss and stick recovery | U (enable `flight_failsafe_unittest.cc.txt`) | the HIL session timeout currently triggers RX loss in this tree |
| Waypoint entry, leg advance, arrival radius | U (`navigation_unittest.cc.txt`) and S | bench shows NAV WP falling back to MANUAL with an empty table |
| Servo pulse formula and rule signs | U (`flight_mixer_unittest.cc.txt`) | last remaining difference in the yaw investigation |
| IMU axis and attitude signs | U (`flight_imu_unittest.cc.txt`) | historical accident class: mirrored axis |
| Altitude datum in the estimator/hold path | S | historical accident class: hold pulling the aircraft down |
| Geozone init/detection/actions | U+S | already has project-side oracle tests; needs an iNav baseline |

## 7. Red lines

- Probes run in a throwaway copy; the reference tree and the project
  tree are never edited for a probe.
- The copy is deleted after the record is written.
- No hardware is required for U or S; a hardware result never replaces a
  reference run, it can only corroborate it.
- A behaviour without a record is `UNKNOWN`, regardless of how convincing the
  code looks.