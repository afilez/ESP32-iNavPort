# iNav 8.0 business-logic differences — historical checklist snapshot

Status: **historical evidence-graded code-review checklist, snapshot
2026-11-19; rechecked/annotated 2026-12-29.** It is retained for provenance
and unresolved-gap tracking; it is **not** a current parity claim or a
flight-release approval. Where this file conflicts with the current component
contracts, `port-deviations.md`, `inav-implementation-differences.zh-CN.md` or
the code, those current sources win. Several statements below describe the
2026-11-19 tree (for example the old 100 Hz control model, pre-candidate PWM
slot model and old storage version) and are marked or corrected inline only
where they otherwise mislead.

Authority: the project tree, the iNav 8.0.0 comparison tree, user-provided facts,
and the evidence records cited below. This pass compares code paths and
line-referenced behaviour; host tests and bench captures are additional local
evidence.

### 0.1 Evidence boundary

| Evidence kind | What it proves | Used here |
|---|---|---|
| `CODE` | The local source has this control flow | Most module rows |
| `HOST` | A local host test exercises this local behaviour | `test_*`, ctest 103/103 |
| `BENCH` | A local board capture shows this local behaviour | C6/S3 evidence records |
| `USER` | A fact explicitly supplied by the user | iNav 8.0.0 is the behavioural authority |
| `UNKNOWN` | Not established | rows without a code/test reference |

The document compares local code against the iNav 8.0.0 comparison tree. It must
not claim that a local branch is “incomplete” merely because a file name is
absent.

Scope: business logic only — initialisation and calibration, arming and
forced arming, safety conventions, and the module-level behaviour that feeds
those decisions. Hardware substitutions that have no behavioural effect are
listed in `port-deviations.md`; volatile build measurements stay in
`evidence/`.

## 0. Status vocabulary

| Status | Meaning |
|---|---|
| `LOCAL-CODE` | Local source shows this control flow; no executed test |
| `DEVIATION` | Deliberate, documented difference with a hardware or fixed-point reason |
| `GAP` | iNav behaviour is absent or materially different and no accepted equivalence exists |
| `UNKNOWN` | Code reading only, or no evidence at all; not a parity claim |
| `CUSTOM` | Project extension with no iNav 8.0 counterpart |
| `N/A` | The iNav feature has no applicable target on this board |

The status is module-level. `LOCAL-CODE` is not parity evidence. `GAP` and
`DEVIATION` are code-review assessments, not test results. A `UNKNOWN` row
must not be quoted as “same as iNav”.

## 1. Bottom line

The firmware is **iNav-shaped and ported**, not a parity build. The current
C6/S3 business logic is a fixed-wing, single-IMU subset with a deliberately
small arming interlock. The highest-risk differences are:

1. **Automatic gyro calibration at boot is now present.** `fcMain()` calls
   `calibStartBootGyro()` when `init_gyro_cal` is on; it uses iNav's 2000 ms
   window and 32 LSB variance gate. A fresh board no longer starts with only
   the stored neutral bias.
2. **The arming interlock now produces 17 of the 23 blockers.** The remaining
   six are `CMS_MENU`, `OSD_MENU`, `OOM`, `INVALID_SETTING`,
   `PWM_OUTPUT_ERROR` and `DSHOT_BEEPER`; the first two and the last are
   `N/A` on this fixed-wing target, the other three lack an equivalent local
   owner.
3. **Emergency arming is partially present.** The iNav gesture and
   `ARMING_DISABLED_EMERGENCY_OVERRIDE` mask are implemented in the output
   layer. In-flight rearm and the programming-framework arming override still
   have no counterpart; the only forced disarm is `rcOutputForceDisarm()` /
   the HIL session hook.
4. **The sensor-calibration arm gate is present.** `rcOutputProcess()` now
   consults gyro/accel/compass/baro/pitot completion; an in-progress window or
   a neutral calibration blocks arming with `SENSORS_CALIBRATING` or the
   calibrated-state bits.
5. **The `NOT_LEVEL` / `SMALL_ANGLE` gate is present.** The output layer
   publishes `STATE(SMALL_ANGLE)` from the attitude quaternion and the
   `small_angle` parameter.
6. **HIL session lifetime matches iNav.** `hilTick()` no longer ends the
   session on frame pause; only an explicit disconnect disarms and clears the
   injected samples.
7. **OSD is a partial renderer.** The 2026-11-19 snapshot had 29 `OSD_*`
   cases against 167 layout entries; current verification (2026-12-29) has
   109 unique cases and 58 without a case/data source. The rest remain blank
   even when placed (`osd-renderer-gap.md`).

Do not arm or fly this build while treating the missing gates as
“not applicable”; they are local behavioural gaps. The existing evidence is
host/SIL plus limited C6/S3 bench work, not HIL or flight validation. This is
a code/logic review, not a flight-release approval.

## 2. Boot, initialisation and calibration

### 2.1 Current boot order

`fcMain()` (`main/fc_main.c:1792-2010`) performs, in order:

1. console, parameters, features, legacy config, port config, storage, logic
   conditions, RC modes, OSD;
2. `storageLoad()`, mixer state, RC active boxes, feature config, LED, serial,
   receiver/bridge configuration;
3. `calibInit()`, console, UART, optional ESC/IBUS/MSP/RX/SBUS/GNSS/position/
   navigation/altitude/failsafe/output/control initialisation;
4. `mspSensorInit()`, I2C init, 100 ms settle, `sensorBusInit()`,
   `rcModesRebuildActiveBoxes()`;
5. `baroStartCalibration()`, `attitudeInit()`, `fcApplyCalibration()`,
   rangefinder, battery, scheduler registration and `schedulerStart()`.

The 2026-11-19 snapshot noted no `gyroStartCalibration()`/explicit
`pitotStartCalibration()` in this sequence. Current code calls
`calibStartBootGyro()` from `fcMain()` when `init_gyro_cal` is on (see
`components/c3-calibration.md`); pitot zeroing begins lazily when the first MSP
airspeed sample arrives (`main/protocol/msp/msp_sensor.c`).

### 2.2 iNav comparison

| Item | iNav 8.0 | Project | Status |
|---|---|---|---|
| Sensor detection | `sensorsAutodetect()` during init | Fixed GY-87 bus probe and `sensorBusInit()` after a 100 ms settle | `DEVIATION` (hardware) |
| Gyro bias at boot | `gyroStartCalibration()` (`fc_init.c:1277`), gated by `init_gyro_cal_enabled` | `calibStartBootGyro()` from `fcMain()`, 2000 ms / 32 LSB; `init_gyro_cal` disables it | `LOCAL-CODE` |
| Gyro while disarmed | iNav calibration state machine plus the boot run | Boot window plus explicit calibration; no background tracking | `LOCAL-CODE` |
| Barometer zero | `baroStartCalibration()` with variance rejection (`barometer.c:306`) | `baroStartCalibration()` uses `baro_cal_tolerance` and restarts on variance | `LOCAL-CODE` |
| Pitot zero | `pitotStartCalibration()` during init | `mspSensorInit()` opens the 4 s / 1.01325 Pa window; first sample anchors timing | `LOCAL-CODE` |
| Accelerometer | Manual `accStartCalibration()` / MSP 0x00CD; six faces | Manual CLI/MSP; six faces, same 500 ms windows; calibrated state gates arming | `LOCAL-CODE` |
| Magnetometer | Manual `CALIBRATE_MAG`; 30 s, 8° gate | Manual CLI/MSP; 30 s, 8° gate; calibrated state gates arming | `LOCAL-CODE` |
| Sensor-calibration state | `areSensorsCalibrating()` sets `ARMING_DISABLED_SENSORS_CALIBRATING` | `rcOutputProcess()` consumes gyro/accel/compass/baro/pitot completion | `LOCAL-CODE` |
| Accel/compass calibrated state | `STATE(ACCELEROMETER_CALIBRATED)` / `STATE(COMPASS_CALIBRATED)` drive arming | `validMask` drives both states and the arming gates | `LOCAL-CODE` |
| Level state | `STATE(SMALL_ANGLE)` → `ARMING_DISABLED_NOT_LEVEL` | `SMALL_ANGLE` published from quaternion + `small_angle` | `LOCAL-CODE` |
| Calibration completion indication | iNav beeps / state bits | Local state machine and LED only | `DEVIATION` |

### 2.3 Calibration consequences

- A stored non-neutral gyro bias is applied at boot; the first boot without a
  stored result has no bias estimate.
- A neutral accelerometer group is correctly *not* reported as calibrated
  (`calibration.c` mirrors iNav's `accSetCalibrationValues()` neutral rule),
  but arming does not check it.
- A neutral compass is likewise not reported as calibrated, but arming does not
  check it.
- `calibSetAccelCalibration()`/`calibSetMagCalibration()` update RAM and the
  parameter group; persistence still requires `save` / MSP EEPROM write,
  matching the local contract.
- The boot barometer average is capped at 2 s and is not rejected for motion;
  iNav rejects a window whose pressure variance exceeds the configured
  tolerance.

The old C3 contract claimed “estimate gyro bias at boot, track it while
disarmed”. That statement was corrected in
`docs/fc/components/c3-calibration.md`; the code does neither.

## 3. Arming and disarm

### 3.1 Local decision path

`rcOutputProcess()` (`main/rc/rc_output.c:674-760`) owns the arm decision:

1. refresh the RC-mode table and `rcModesThrottleStickIsLow()`;
2. while disarmed, build `s_armingDisableFlags` from
   `rcOutputComputeArmingDisableFlags()`;
3. while armed, report an empty mask (iNav `updateArmingStatus()` also
   returns after `ARMING_FLAG(ARMED)`);
4. if `BOXARM` is active and the mask is empty, set `s_armed`;
5. on release, disarm only after `switch_disarm_delay`, with a trusted
   receiver, no active failsafe, and `disarm_always || throttleLow`.

The local mask is implemented in
`rcOutputComputeArmingDisableFlags()` (`main/rc/rc_output.c:641-667`).

### 3.2 Arming blocker coverage

The arming names are in `runtime_config.h:21-50`; the local enum is
`main/fc/runtime_config.h:64-79`. The table below covers the 23-blocker
comparison set.

| iNav blocker | Bit | Local producer | Status / consequence |
|---|---:|---|---|
| `FAILSAFE_SYSTEM` | 7 | yes | `LOCAL-CODE` |
| `NOT_LEVEL` | 8 | yes | `LOCAL-CODE`: tilted arm is blocked |
| `SENSORS_CALIBRATING` | 9 | yes | `LOCAL-CODE`: calibration blocks arm |
| `SYSTEM_OVERLOADED` | 10 | yes | `LOCAL-CODE`: scheduler load >= 100 |
| `NAVIGATION_UNSAFE` | 11 | yes (nav blocker) | `LOCAL-CODE` for the local nav subset |
| `COMPASS_NOT_CALIBRATED` | 12 | yes | `LOCAL-CODE` |
| `ACCELEROMETER_NOT_CALIBRATED` | 13 | yes | `LOCAL-CODE` |
| `ARM_SWITCH` | 14 | yes | `LOCAL-CODE`: reason reported while another blocker is active |
| `HARDWARE_FAILURE` | 15 | yes | `LOCAL-CODE`: configured-but-absent bus sensor |
| `BOXFAILSAFE` | 16 | yes | `LOCAL-CODE` |
| `RC_LINK` | 18 | yes | `LOCAL-CODE` |
| `THROTTLE` | 19 | yes | `LOCAL-CODE` |
| `CLI` | 20 | yes | `LOCAL-CODE`: CLI mode blocks arm |
| `CMS_MENU` | 21 | no | `N/A` (no CMS menu) but absent |
| `OSD_MENU` | 22 | no | `N/A` (no OSD menu) but absent |
| `ROLLPITCH_NOT_CENTERED` | 23 | yes | `LOCAL-CODE` when NAV LAUNCH is enabled |
| `SERVO_AUTOTRIM` | 24 | yes | `LOCAL-CODE` |
| `OOM` | 25 | no | `N/A` in the current static-allocation design, but absent |
| `INVALID_SETTING` | 26 | no | **`GAP`** |
| `PWM_OUTPUT_ERROR` | 27 | no | **`GAP`** |
| `NO_PREARM` | 28 | yes | `LOCAL-CODE`: BOXPREARM and prearm_timeout |
| `DSHOT_BEEPER` | 29 | no | `N/A` (no DShot/beeper path) |
| `LANDING_DETECTED` | 30 | yes | `LOCAL-CODE` |

Summary: **17 blockers are produced** and **6 are not produced**.
The produced set is `FAILSAFE_SYSTEM`, `NOT_LEVEL`,
`SENSORS_CALIBRATING`, `SYSTEM_OVERLOADED`, `NAVIGATION_UNSAFE`,
`COMPASS_NOT_CALIBRATED`, `ACCELEROMETER_NOT_CALIBRATED`, `ARM_SWITCH`,
`HARDWARE_FAILURE`, `BOXFAILSAFE`, `RC_LINK`, `THROTTLE`, `CLI`,
`ROLLPITCH_NOT_CENTERED`, `SERVO_AUTOTRIM`, `NO_PREARM` and
`LANDING_DETECTED`; the remaining six are listed in §3.2. Several
of the missing ones are safety-critical on this board: calibration state,
level, overload, hardware health, servo autotrim, landing, prearm and
`ARM_SWITCH` reporting.

`WAS_EVER_ARMED` is a local boolean (`rcOutputWasEverArmed()`), not the iNav
arming-mask bit.

### 3.3 Switch semantics and edge latch

`s_armPrevious` is written in `rcOutputInit()`, `rcOutputProcess()`,
`rcOutputForceDisarm()` and `rcOutputHilSetActive()` but is **never read**. The
comments say a held ARM switch is not an arming edge; the code does not enforce
that. A held-high ARM box can arm as soon as the blockers clear. iNav
`tryArm()` is also called while the box is active (`rc_controls.c:213-242`), so
the practical difference is mainly the missing `ARMING_DISABLED_ARM_SWITCH`
reason and the dead local latch, not a proven extra arm event. Treat the
comments as `UNKNOWN` until an executable test covers the held-switch case.

### 3.4 Disarm

The local disarm path follows iNav's delay and trust rules:

- no switch disarm while `BOXFAILSAFE` is active;
- no switch disarm while `failsafeIsActive()` or the receiver is not trusted;
- `switch_disarm_delay` applies;
- `disarm_always` can disarm regardless of throttle;
- failsafe `LANDED` calls `rcOutputForceDisarm()`.

The local `disarm_always` default is **1** and `switch_disarm_delay` is
**250 ms** (`main/rc/rc_output.c:498-499`). iNav 8.0 uses `ON` and 250 ms
(`settings.yaml:1719-1727`), so the two defaults match.

### 3.5 Forced and emergency arming

iNav 8.0 has:

- the emergency-arming gesture and counter
  (`emergencyArmingUpdate()`, `fc_core.c:471-505`);
- `ARMING_DISABLED_EMERGENCY_OVERRIDE` (`runtime_config.h:68-73`), which
  deliberately excludes failsafe, RC link, throttle and some other blockers;
- `emergencyArmingCanOverrideArmingDisabled()` and
  `emergencyArmingIsEnabled()` (`fc_core.c:370-380`);
- in-flight emergency rearm (`emergInflightRearmEnabled()`, `fc_core.c:507-528`);
- the programming-framework arming override
  (`LOGIC_CONDITION_GLOBAL_FLAG_OVERRIDE_ARMING_SAFETY`).

`rc_output.c` implements the gesture, counter and override mask. In-flight
rearm and the programming-framework override remain absent; `rcOutputForceDisarm()`
and the HIL hook only disarm. There is no CLI/MSP force-arm path.

### 3.6 Prearm

`BOXPREARM` (permanent id 51), `ARMING_DISABLED_NO_PREARM` and
`prearm_timeout` are implemented. The local `BOX` table is 16 boxes
(`rc_modes.h`), not iNav's 60; see §6.

## 4. Safety conventions

| Convention | iNav 8.0 | Project | Status |
|---|---|---|---|
| Power-on failsafe delay | 5 s (`FAILSAFE_POWER_ON_DELAY_US`) | same constant in `failsafe.h`; monitoring starts in the control slot | `LOCAL-CODE` |
| RX-loss phases | Eight-phase `FAILSAFE_*` machine with delay/recovery/off delays | Ported machine in `main/rc/failsafe.c` | `LOCAL-CODE` |
| `BOXFAILSAFE` | Blocks arming and drives failsafe | Local box and bit | `LOCAL-CODE` |
| Failsafe disarm | `LANDED` disarms and latches the system block | Local `rcOutputForceDisarm()` + `s_armingDisabledBySystem` | `LOCAL-CODE` |
| Failsafe forced RTH / landing | Forced nav entry points | Local forced RTH/emergency landing hooks | `LOCAL-CODE` in the audited subset |
| Failsafe `NONE` | Holds last channels, no forced procedure | Local procedure table | `LOCAL-CODE` |
| HIL timeout | No 500 ms simulator watchdog; session ends explicitly | No timeout; stale samples expire but the session stays until disconnect | `LOCAL-CODE` |
| Navigation safe-distance gate | `nav_wp_max_safe_distance` blocks arm when the first WP is too far | Local nav blocker implements the gate | `LOCAL-CODE` |
| Navigation altitude ceiling | `nav_max_altitude` clamps targets / climbs | Local nav implements the clamp | `LOCAL-CODE` |
| Safehome | `navSafeHome_t` store, nearest-home search, usage mode | `main/nav/safehome.c`, CLI `safehome`, MSP 0x2038/0x2039 | `LOCAL-CODE` on the local contract; physical use not bench-verified |
| Landing detection | `LANDING_DETECTED` state and `ARMING_DISABLED_LANDING_DETECTED` | State sets the blocker while ARM is active | `LOCAL-CODE` |
| Servo autotrim | `BOXSERVOAUTOTRIM` blocks arming | Active mode sets the blocker | `LOCAL-CODE` |
| CLI/CMS/OSD activity | `ARMING_DISABLED_CLI/CMS_MENU/OSD_MENU` | CLI mode blocks; CMS/OSD menus are `N/A` | `LOCAL-CODE` / `N/A` |
| Invalid settings / PWM output errors | iNav blockers | No equivalent runtime owner; init failure is fatal | **`GAP`** |
| KILLSWITCH | Removed in iNav 8.0 | Removed locally | `LOCAL-CODE` (removal) |
| Motor stop / idle output | iNav mixer policy | Local disarmed-output policy and motor stop | `LOCAL-CODE` in the audited paths |

### 4.1 What “safe to arm” means here

On the current firmware, “safe to arm” means only:

- no active `BOXFAILSAFE`;
- no system failsafe latch;
- receiver link is trusted;
- throttle is low unless `fixed_wing_auto_arm`;
- navigation is not blocking.

It also requires the IMU/compass calibration state, a level board, completed
sensor calibration, inactive servo autotrim, a non-overloaded CPU and healthy
configured bus sensors. CMS/OSD menu, OOM, invalid-setting and PWM-error
blockers remain absent.

## 5. Module matrix

The table covers the original component index plus the modules added after it.
Statuses use §0. “Evidence” names the current code/contract/test; it is not a
parity claim.

| Module | iNav 8.0 relevance | Local behaviour / difference | Status | Evidence |
|---|---|---|---|---|
| B1 target binding | Target supplies pins/platform | Project target/Kconfig, no behavioural iNav analogue | `CUSTOM` | `components/b1-target-binding.md` |
| B2 test registration | Test build | Host test registration | `N/A` | `components/b2-test-registration.md` |
| H1 I2C | Platform HAL | ESP-IDF I2C; live scan verified | `N/A` | `components/h1-hal-i2c.md` |
| H2 console | CLI/MSP transport | USB Serial/JTAG; CLI/MSP router | `DEVIATION` | `components/h2-hal-console.md` |
| H3 scheduler | iNav task priorities | Cooperative scheduler (1 kHz base max); imu 250, sensor-slow 50, nav 100, serial 100, housekeeping 10; control follows `looptime` default 200 Hz; conditional 1 kHz IBUS / 500 Hz Jeti tasks | `DEVIATION` | `components/h3-scheduler.md` |
| H4 UART/GNSS transport | Runtime serial functions | 3 virtual ports, runtime binding | `DEVIATION` | `components/h4-uart-gnss.md` |
| H5 PWM | Motor/servo output | Candidate S output model: GY87 12 candidates/12 active cap, NOGYRO 14/12, S3 7; standard PWM only (no DShot/OneShot/MultiShot) | `DEVIATION` | `components/h5-hal-pwm.md` |
| H6 WS2812/status LED | Optional LED | Project extension | `CUSTOM` | `components/h6-ws2812-status-led.md` |
| H7 HIL | HITL/SITL | Ported HIL subset; explicit-disconnect session lifetime | `LOCAL-CODE` | `components/h7-inav-hitl.md` |
| R1 RX abstraction | RX providers | CRSF/IBUS/SBUS/JETIEXBUS + HIL selection; two-instance hot standby; iBUS per-instance state | `DEVIATION` | `components/rx-abstraction.md` |
| R2 RC modes | 60 boxes, PREARM, KILLSWITCH removal | 16 boxes including PREARM, 40 runtime slots | `DEVIATION` / `LOCAL-CODE` | `components/rc-modes.md` |
| R3 SBUS | SBUS decode | Local SBUS provider; hardware not revalidated | `UNKNOWN` | `components/rx-sbus.md` |
| S1 MPU6050 | IMU | MPU-family I2C driver | `DEVIATION` (bus) | `components/s1-mpu6050.md` |
| S2 BMP180 | Barometer | BMP180/BMP280 drivers | `DEVIATION` | `components/s2-bmp180.md` |
| S3 magnetometer | Compass | QMC/HMC/AK8963 subset | `DEVIATION` | `components/s3-magnetometer.md` |
| S4 sensor bus | Sensor detection/calibration | Fixed bus, no runtime autodetect rescan | `DEVIATION` | `components/s4-sensor-bus.md` |
| M1 fixed math | float math | Q15/Q16 fixed-point on C6 | `DEVIATION` | `components/m1-fixed-math.md` |
| M2 quaternion | Quaternion | Local Q30/Q16 port | `LOCAL-CODE` | `components/m2-quaternion.md` |
| M3 Mahony | Attitude filter | Fixed-point Mahony; gain defaults ported | `DEVIATION` | `components/m3-mahony.md` |
| M4 attitude service | Attitude/state | Snapshot service; `SMALL_ANGLE` and calibrated states published | `LOCAL-CODE` | `components/m4-attitude-service.md` |
| M5 gyro analysis | Dynamic notch/FFT | Local analysis subset | `UNKNOWN` | `components/m5-gyro-analysis.md` |
| P1 MSP FC | MSP surface | Large ported subset; several page/length differences | `DEVIATION` / `UNKNOWN` | `components/p1-msp-fc.md`, `msp-conformance.md` |
| P2 CLI | CLI surface | 65-command subset, stubs and formatting differences | `DEVIATION` | `components/p2-console-router.md` |
| P3 bridge | MSP/CRSF bridge | Local bridge routes | `LOCAL-CODE` | `components/p3-bridge-base.md` |
| P4 CRSF attitude | CRSF telemetry | Local CRSF attitude/bridge subset | `UNKNOWN` | `components/p4-crsf-attitude.md` |
| C1 parameter table | iNav settings surface | Custom parameter/PG model; some names are mirrors only | `CUSTOM` / `DEVIATION` | `components/c1-param-table.md` |
| C2 storage | PG/storage | Current storage version 39, 387 rows, exact-only no migration | `CUSTOM` | `components/c2-storage.md` |
| C3 calibration | Boot gyro + six-face accel | Boot gyro window; manual six-face accel; arm gates | `LOCAL-CODE` | `components/c3-calibration.md` |
| C4 mag calibration | Magnetometer calibration | Manual; 30 s/8°; calibrated state gates arm | `LOCAL-CODE` | `components/c4-mag-calibration.md` |
| O1 PID | PID/FF/iterm | Fixed-point PID; `pidItermLimitPercent` not implemented | `DEVIATION` / `GAP` | `components/o1-pid.md` |
| O2 mixer | Mixer profiles | Local servo/motor mixer subset | `DEVIATION` | `components/o2-mixer.md` |
| O3 output layer | Arm/mixer/PWM | 17/23 blockers, emergency override, servo filter; no edge latch | `LOCAL-CODE` / `GAP` | `components/o3-output-layer.md` |
| O4 failsafe | Failsafe chain | Ported chain; HIL lifetime matches iNav | `LOCAL-CODE` | `components/o4-failsafe.md` |
| O5 control service | Control law | Fixed-point; control rate follows `looptime` (default 5000 us = 200 Hz, 1 kHz ceiling); no iNav 1 kHz loop | `DEVIATION` | `components/o5-control-service.md` |
| N1 NMEA | GNSS parser | Local NMEA subset | `UNKNOWN` | `components/n1-nmea-parser.md` |
| N2 UBX config | GNSS configuration | Local UBX subset | `UNKNOWN` | `components/n2-ubx-config.md` |
| N3 position | Position estimator | Local dead-reckoning subset; no fused INS | `DEVIATION` | `components/n3-position.md` |
| N4 waypoint | Mission/waypoint | Local mission/waypoint subset | `UNKNOWN` | `components/n4-waypoint.md` |
| N5 nav FSM | Navigation FSM | Fixed-wing nav subset; no multicopter | `DEVIATION` | `components/n5-nav-fsm.md` |
| N6 altitude hold | Altitude/throttle | Baro-derivative vertical speed, not fused | `DEVIATION` | `components/n6-altitude-hold.md` |
| T1-T4 | Test scaffold | Mock I2C, fake clock, SIL, float reference | `N/A` | `components/t1...t4` |
| `gnss_solution`/`gps_fix_estimator` | GNSS solution/fix estimate | Local solution pipeline; no full iNav estimator | `UNKNOWN` | `main/nav/` |
| `mission` | Mission load/actions | Local load/action subset | `UNKNOWN` | `main/nav/mission.c` |
| `safehome` | Safe-home store/search | Local store, nearest search, usage mode; CLI/MSP | `LOCAL-CODE` | `main/nav/safehome.c` |
| `fw_autoland` | FW approach/flare/landing | Rangefinder gate, no AGL branch, no landing disarm | `DEVIATION` / `GAP` | `main/nav/fw_autoland.c`, `port-deviations.md` P10 |
| `fw_emergency` | Emergency landing | Local emergency detector/FSM | `UNKNOWN` | `main/nav/fw_emergency.c` |
| `fw_launch` | Launch FSM | Local 12-state launch FSM | `UNKNOWN` | `main/nav/fw_launch.c` |
| `fw_throttle` | FW throttle/pitch | Local throttle/pitch subset | `UNKNOWN` | `main/nav/fw_throttle.c` |
| `alt_estimator`/`wind_estimator` | Altitude/wind estimation | Local baro/wind estimators, not iNav fused | `DEVIATION` | `main/nav/` |
| `rangefinder` | Rangefinder/AGL | Ported drivers/median/MSP; no physical device | `DEVIATION` | `main/sensors/rangefinder*` |
| `diagnostics` | Sensor diagnostics | Local diagnostics helpers | `UNKNOWN` | `main/sensors/diagnostics.c` |
| `ibus_master_service` | IBUS accessory master | Local 1 kHz master service | `UNKNOWN` | `main/protocol/ibus/ibus_master_service.c` |
| `sbus output` | SBUS output | Local SBUS output; not bench-validated | `UNKNOWN` | `main/rc/rc_output.c`, `main/protocol/sbus` |
| `CRSF/IBUS telemetry` | Telemetry | CRSF/IBUS subset; no full frame set | `UNKNOWN` | `main/telemetry/`, `main/bridge/` |
| OSD layout/render | 167 iNav elements | 109 rendered, 58 blank (2026-12-29; snapshot had 29) | **`GAP`** | `osd-renderer-gap.md` |
| HIL/MSP simulator | HITL protocol | Local HIL subset; explicit-disconnect lifetime | `LOCAL-CODE` | `components/h7-inav-hitl.md` |

## 6. Detailed findings

### BL-01 — boot gyro calibration (closed)

iNav runs `gyroStartCalibration()` in `fc_init.c:1277`. The local `fcMain()`
calls `calibInit()` and `fcApplyCalibration()` but never `calibStart(CALIB_GYRO)`.
`calibStartBootGyro()` now starts the iNav window from `fcMain()`; `init_gyro_cal` disables it. This closes the boot-path gap.

### BL-02 — calibration state blocks arming (closed)

iNav `areSensorsCalibrating()` returns true for baro, compass, pitot, nav,
accelerometer and gyro states (`fc_core.c:145-177`), and
`updateArmingStatus()` sets `ARMING_DISABLED_SENSORS_CALIBRATING`
(`fc_core.c:201-222`). The output layer now consumes gyro, accel, compass, baro and pitot completion; an in-progress or neutral calibration sets `SENSORS_CALIBRATING` or the calibrated-state blocker.

### BL-03 — the arming mask is 17/23

Local producers are the 17 rows marked `LOCAL-CODE` in §3.2. Six remain absent: CMS/OSD menu, OOM, invalid-setting, PWM-error and DShot-beeper; the first two and DShot are `N/A` on this target.
The existing arming tests (`test_rc_output`, `test_hil_arming`, `test_console`,
`test_osd`) prove the local bits, not the absent iNav bits.

### BL-04 — emergency arming partial

The gesture and `ARMING_DISABLED_EMERGENCY_OVERRIDE` mask are implemented. In-flight rearm and the logic-condition override are still absent; do not emulate them by clearing the mask in CLI.

### BL-05 — level, overload and bus health interlocks

`NOT_LEVEL`, `SYSTEM_OVERLOADED` and bus `HARDWARE_FAILURE` now feed the arm decision. `PWM_OUTPUT_ERROR` remains absent; output initialisation failure is fatal instead.

### BL-06 — servo autotrim and landing detection block arm (closed)

`BOXSERVOAUTOTRIM` sets `ARMING_DISABLED_SERVO_AUTOTRIM`; `STATE(LANDING_DETECTED)` sets `ARMING_DISABLED_LANDING_DETECTED` while the ARM box is active.

### BL-07 — HIL session lifetime (closed)

`hilTick()` is now a no-op: a paused simulator keeps `SIMULATOR_MODE_HITL`; only an explicit disconnect clears samples and forces disarm. Stale injected samples still expire through `HIL_SAMPLE_TIMEOUT_MS`.

### BL-08 — barometer calibration variance (closed)

`baroStartCalibration()` now uses `baro_cal_tolerance` and restarts the 2000 ms window when the sample standard deviation exceeds the iNav pressure variance gate.

### BL-09 — pitot calibration starts at init (closed)

`mspSensorInit()` now opens the zero window; the first sample anchors the 4 s timing and the existing 1.01325 Pa variance gate still restarts it.

### BL-11 — OSD rendering is partial

`OSD_ITEM_COUNT` is 167; the 2026-11-19 snapshot counted 29 `case OSD_*`
labels. Current verification (2026-12-29) records **109** unique cases against
167 slots; 58 lack a renderer case in this build. See `osd-renderer-gap.md`.
It remains a feature gap, not a protocol bug.

### BL-12 — navigation is a fixed-wing subset

The project has fixed-wing position/altitude/throttle/launch/autoland/
emergency paths and a baro-derived vertical speed. It does not have iNav's
multicopter, rover/boat, full fused INS/GNSS estimate, AGL/EST_USABLE branch, or
the complete mission surface. `port-deviations.md` P8/P10 records the
accepted details; P8/P10 were corrected in this pass.

`nav_use_fw_yaw_control` is now in the parameter table; the `fw_position.c` heading path can be enabled and feeds `yawRateDps`.

### BL-13 — MSP/CLI surface is partially ported

`msp-conformance.md` records page-by-page differences. Current width facts:
`MSP_ACTIVEBOXES` is 8 bytes on both sides; `MSP2_INAV_STATUS` is 22 bytes on
both sides, but the local box-mode field is a 4-byte active mask plus four zero
bytes rather than iNav's two-word `boxBitmask_t`; `MSP_STATUS`/`STATUS_EX`
keep the 4-byte mask. `MSP_SET_MODE_RANGE` uses the 5-byte local request at
`main/protocol/msp/msp_fc.c:1585-1620`; `MSP_RC`/`MSP_RAW_IMU` retain the shape
differences recorded there. The component documents cited here now use iNav
8.0 line references.

### BL-14 — `safehome` documentation was stale

The safe-home store, CLI and MSP handlers are implemented (`main/nav/safehome.c`,
`console.c:380`, `msp_fc.c:2851-2908`). Older `cli-a-result.md`/`msp-d2-result.md`
records say “no store”; they are historical records and were not edited. The
current provisioning checklist and this audit supersede those statements.

### BL-15 — documentation debt

The following are current-document defects identified in this pass:

- `components/c3-calibration.md` said “gyro bias at boot / track while
  disarmed”; corrected.
- `port-deviations.md` P8 said the yaw controller was not ported and
  `nav_fw_pos_hdg_*` had no consumer; corrected to “ported but unreachable”.
- P10 said “no rangefinder” and “no LANDING_DETECTED state bit”; corrected to
  the current rangefinder/AGL and landing-state facts.
- `osd-renderer-gap.md` still had the old 14/159 counts; updated to 29/167.
- `provisioning.md` still called `safehome` a stub; corrected.
- `components/rc-modes.md` still described 11 boxes, 12 slots, KILLSWITCH and
  an enforced ARM edge; updated to 16 boxes, 40 slots, KILLSWITCH removal and
  the actual no-edge-latch behavior.
- `AGENTS.md` and the top-level README carry the current C6/S3 image sizes;
  older component evidence records still contain historical sizes and are not
  current build facts.

## 7. What would close the gaps

This is a documentation checklist, not an implementation plan. The minimum
evidence needed before claiming parity is:

1. a boot trace showing gyro calibration start/completion and the arm mask
   with a neutral vs stored bias (host boot-window case now exists; board trace still required);
2. host tests for each arming bit, including level, calibration, overload,
   hardware, servo autotrim, landing and prearm (local mask/decision cases now
   cover the existing bits; dedicated new-gate tests remain);
3. a direct code comparison for the emergency-arming subset and its exclusions;
4. an HIL run against the iNav 8.0.0 comparison build for HIL session lifetime, failsafe
   phases and arm state;
5. a bench capture of `safehome` CLI and MSP round-trips;
6. an OSD renderer coverage test, not just a case count;
7. a final grep for legacy source-tree references in current documents.

Until those checks exist, the missing arming gates remain safety-relevant
behavioural gaps.

## 8. Documentation cleanup record

Moved to `docs/archive/` in this pass (frozen, with the archive header):

- `fc/bench-issues.md`
- `fc/cli-issues.md`
- `fc/configurator-issues.md`
- `fc/inter-board-link-notes.md`
- `fc/ble-msp-transport-memo.md`
- `fc/s3-float-kernel-feasibility.md`
- `fc/round-2026-11-13-rules-and-scope.md`
- `fc/failsafe-chain-implementation-plan.md`
- `numeric_kernel_memo.md`
- `w806_ag32vf407_platform_evaluation.md`

Updated active documents:

- `components/c3-calibration.md`
- `components/rc-modes.md`
- `osd-renderer-gap.md`
- `provisioning.md`
- `port-deviations.md` (P8/P10)
- `docs/fc/README.md` and `docs/archive/README.md` indexes
- references in `s3-platform-float-kernel-plan.md`,
  `i2c-scheduling-improvement-plan.md`, `alignment/cli-a-result.md`,
  `alignment/cli-b-result.md`, `evidence/G8/G8-configurator.md`

## 9. Reference index

| Topic | Reference |
|---|---|
| Boot calibration | `tools/reference/inav/src/main/fc/fc_init.c:1277`, `:1284`, `:1288`; `sensors/gyro.c:384`; `sensors/barometer.c:306` |
| Arming flags | `tools/reference/inav/src/main/fc/runtime_config.h:21-50`, `:68-73` |
| Arming decision | `tools/reference/inav/src/main/fc/fc_core.c:201-368`, `:530-612`; `fc/rc_controls.c:213-242` |
| Emergency arming | `tools/reference/inav/src/main/fc/fc_core.c:370-380`, `:471-505`, `:507-528` |
| Calibration gates | `tools/reference/inav/src/main/fc/fc_core.c:145-177`, `:201-222` |
| Local arming | `main/rc/rc_output.c:641-667`, `:674-760`; `main/fc/runtime_config.h:64-79` |
| Local boot | `main/fc_main.c:1792-2010` |
| Local calibration | `main/sensors/calibration.c/.h`, `main/sensors/barometer.c`, `main/protocol/msp/msp_sensor.c` |
| Local HIL | `main/fc/hil.c:129-152` |
| Local nav | `main/nav/*`, `main/fc_main.c` nav slot |
| Local MSP | `main/protocol/msp/msp_fc.c`; `msp-conformance.md` |
| Local OSD | `main/osd/osd.c`; `osd-renderer-gap.md` |
