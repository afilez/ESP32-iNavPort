> Historical record. Superseded; not a current source.

# Fixed-Wing Flight Controller — Program Scheme and Milestones

Status: draft for approval
Scope owner: firmware
Companion documents:
`docs/esp32c6_fixed_point_fc_feasibility.md` (why fixed point, resource budget),
`docs/hardware_design.md` (port and pin facts),
`docs/crsf_pwm_target_design.md` (existing CRSF + PWM target).

This document answers **what is built, in what order, and how each step is
accepted**. It does not answer **which file changes on which day**; that is the
plan stage.

---

## 1. Goal

A single ESP32-C6 board that:

1. reads a GY-87 IMU/barometer/magnetometer over I2C at 500 Hz,
2. estimates attitude in fixed point and reports it to iNav Configurator,
3. stabilises a conventional fixed-wing airframe through five PWM channels,
4. flies waypoint navigation and return-to-home from a GNSS receiver,
5. keeps the protocol bridge as an internal subset: the FC target runs the
   same MSP/CRSF/UART/PWM base, and the existing bridge targets keep their
   current behaviour.

Definition of done for the program: a fixed-wing aircraft completes a
stabilised flight, a waypoint mission and an RTH with the firmware built from
this repository, without a companion computer.

---

## 2. Scope

### 2.1 In scope

| Area | Included |
|---|---|
| Platform | ESP32-C6 only |
| Sensors | GY-87: MPU6050, QMC5883L/HMC5883L, BMP180 |
| Inputs | CRSF receiver on UART0, GNSS on UART1, MSP airspeed on LP UART (retained for telemetry; not used by the control loop in V4 or V5) |
| Outputs | 5 PWM channels for a conventional fixed wing |
| Attitude | Fixed-point quaternion + Mahony-style complementary filter |
| Control | Rate and angle PID, fixed-wing mixer |
| Navigation | Waypoint navigation, RTH, barometric altitude hold (V5); autonomous GNSS approach and touchdown (V6) |
| Ground station | iNav Configurator over MSP v1 |
| Persistence | NVS parameter store |
| Bridge capability | The FC target runs the existing MSP airspeed input, CRSF receiver, CRSF telemetry and PWM output paths; the IBUS master is not bound because UART1 is GNSS |
| Verification | Host unit tests, host SIL, bench HIL, flight test |

### 2.2 Out of scope

| Excluded | Reason |
|---|---|
| STM32F401/F411 flight control | The F401 has an FPU; the fixed-point design does not apply. The existing STM32 bridge build stays green but is not extended. |
| Multirotor | The mixer, failsafe and sensor set are fixed-wing specific. |
| OSD, blackbox, MAVLink | Not required for the definition of done; each is a separate protocol surface. |
| Full mission upload/management | V5 covers waypoint navigation and RTH only. |
| Precision approach (ILS-like, differential GNSS) | V6 targets a GNSS waypoint approach with a fixed glide slope and a flare; it does not add ground-based or differential guidance. |
| Optical flow, lidar, rangefinder | No sensor on the target airframe. |
| ESC telemetry forwarding | The existing bridge feature remains as-is; the flight controller does not consume it. |
| IBUS master on `FC_C6_GY87` | iNav has no IBUS master either; it implements IBUS only as a receiver input (`src/main/rx/ibus.c`) and a telemetry provider. The sensor-chain polling in `main/protocol/ibus/ibus_master.c` is a project-specific extension. The code stays for the existing targets, but `FC_C6_GY87` does not bind or initialise it. |
| Runtime protocol switching | Protocol binding is build-time, per the existing port model. |
| WiFi/BT features | Disabled to free resources and avoid the GPL/binary-blob issue documented in the feasibility study. |

---

## 3. Architecture

### 3.1 Layer map

The flight controller is a superset of the bridge, not a peer of it. The
bridge paths are the bottom layer of the application:

```
                     FC_C6_GY87 application
    +-------------------------------------------------------+
    |  nav  ->  control  ->  output (mode select)           |
    |            ^                ^                         |
    |         attitude        rcChannels_t                  |
    |            ^                ^                         |
    |      sensors (GY-87)   bridge (MSP airspeed,          |
    |                        CRSF rx, CRSF telemetry)       |
    +-------------------------------------------------------+
                |                        |
          protocol drivers        pwm_output / hal_pwm
                |                        |
    hw/hal_uart.h, hw/hal_i2c.h, hw/hal_pwm.h, hw/hal_console.h, hw/platform.h
                |
    esp32c6/*.c                     stm32f401/*.c (unchanged)
```

Rules already enforced by the project and kept here:

- `main/` never includes `driver/*.h`, `freertos/*.h` or `esp_*.h`.
- New platform services (I2C, monotonic time, task/timer) enter through `hw/`.
- Protocol drivers never call platform UART directly.

### 3.2 New target instance

A new TARGET is added; the four existing targets are not modified.

Target name: `FC_C6_GY87` (fixed by project decision). Kconfig symbol
`CONFIG_TARGET_FC_C6_GY87`.

The name deliberately does not encode platform or protocol: the target is the
GY-87 flight controller. Making the target exist is itself work, because five
build-time files must agree:

| File | Change |
|---|---|
| `main/Kconfig.projbuild` | add `TARGET_FC_C6_GY87` to the `TARGET_INSTANCE` choice |
| `main/target_config.h` | add the `CONFIG_TARGET_FC_C6_GY87` macro block (ports, pins, PWM) |
| `main/platform_def.h` | map `CONFIG_TARGET_FC_C6_GY87` to `TARGET_ESP32C6` |
| `main/CMakeLists.txt` | add `CONFIG_TARGET_FC_C6_GY87` to the ESP32-C6 platform condition and to the source list |
| `main/main.c` | add the FC entry branch (see below) |

Without the `platform_def.h` mapping the build still succeeds, but only
through that file's silent fallback
(`#if !defined(TARGET_ESP32C6) ... #define TARGET_ESP32C6`). The fallback hides
a missing binding, so the explicit mapping is required, not optional.

**Boot path.** `app_main` currently initialises UART, the protocol bridge,
IBUS and CRSF telemetry. The flight controller is a superset of that
application, not a replacement. `fcMain()` in `main/fc_main.c` is called from
`app_main` under `#if defined(CONFIG_TARGET_FC_C6_GY87)` and runs:

```
uartInit()                    // CRSF UART0, GNSS UART1, LP MSP
rcSourceInit()                // CRSF channel source
rcOutputInit()                // PWM, ARM, failsafe
mspSensorInit()               // airspeed
bridgeMspToCrsfInitialize()   // airspeed bridge
crsfBridgeInit()              // CRSF telemetry
sensorsInit()                 // GY-87
attitudeInit()
controlInit()
navInit()
```

The only bridge initialisation omitted is the IBUS master, because UART1 is
bound to GNSS on this target. iNav has no IBUS master either, so omitting it
does not diverge from the reference behaviour. That is an instance choice, not
a capability removal. Bridge targets keep their path unchanged.

The console itself already works: `sdkconfig` selects
`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`, so `printf` reaches the USB
Serial/JTAG CDC port. V0 verifies that whole chain (newlib stdout -> USB
Serial/JTAG -> host serial terminal), not just that a `printf` call exists.

The binding:

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| LP UART | MSP airspeed | RX GPIO4; TX pad GPIO5 is capability only, default request off | receive only by default |
| UART0 | CRSF receiver | TX GPIO16, RX GPIO17 | full duplex, 420000 |
| UART1 | GNSS | TX GPIO6, RX GPIO7 | full duplex, 9600 default (configurable) |
| I2C | GY-87 | SDA GPIO20, SCL GPIO19 | 400 kHz |
| PWM 0..4 | Actuators | GPIO0, GPIO1, GPIO2, GPIO3, GPIO5 | 50 Hz, 1000-2000 us |

Pin rationale:

- GPIO20/19 are on the 2.54 mm header and avoid the strapping pins (4/5/8/9/15)
  and the USB pins (12/13). GPIO21/22/23 are pads without header pins and are
  not usable (see `docs/crsf_pwm_target_design.md` §2.2).
- GPIO0/1/2/3/5/14 already drive PWM in the existing targets; reusing the
  first five keeps the wiring harness compatible.
- GPIO14, 18 stay free for channels 6-7 if the airframe needs them.
- UART1 takes over GPIO6/7 from the IBUS master link because a fixed-wing
  airframe uses PWM ESCs, not an IBUS chain.

### 3.3 Task model

The current firmware runs one 2 ms polling loop. That is sufficient for the
bridge but not for a 500 Hz attitude loop with a 50 Hz control loop and a
10-50 Hz navigation loop, because `vTaskDelay(2)` has tick granularity and
drifts.

The flight-controller target introduces an explicit periodic scheduler:

| Task | Rate | Deadline | Work |
|---|---|---|---|
| attitude | 500 Hz | 2 ms | IMU read, filter, attitude update |
| bridge | 500 Hz | 2 ms | MSP byte pump, airspeed bridge |
| control | 100 Hz | 10 ms | PID, mixer, PWM update |
| navigation | 10 Hz | 100 ms | GNSS, position, waypoint/RTH |
| housekeeping | 10 Hz | 100 ms | CRSF telemetry, health counters, CLI/MSP poll |

The bridge task keeps the existing `MSP_RX_POLL_MS = 2` behaviour: the LP UART
ring buffer must be drained before it wraps, and the airspeed bridge is cheap
(about 0.2% CPU per the feasibility study). CRSF telemetry stays at 10 Hz in
the housekeeping task.

Implementation rules:

- The scheduler is created in the platform layer (`esp32c6/`) and exposed to
  `main/` as `hw/platform.h` callbacks. `main/` sees only "start periodic
  callback at N Hz".
- ESP32-C6 uses `esp_timer` for the 500 Hz tick and FreeRTOS tasks for the
  slower loops. `esp_timer` callbacks must not block; the attitude callback
  only reads a prepared IMU sample.
- STM32 implementations are stubs returning `false`; the flight-controller
  target is C6-only.

### 3.4 Data flow

```
MPU6050 --I2C--> sensor bus --> attitude filter --> attitude snapshot --> MSP_ATTITUDE
QMC5883L ---^
BMP180 -----+

CRSF --UART0--> rcSource --> rcChannels_t
                                 |
                     +-----------+-----------+
                     |                       |
             output (MANUAL)          control (STAB/NAV)
                     |                       |
                     |                     mixer
                     |                       |
                     +----------> output <---+
                                    |
                                   PWM

GNSS --UART1--> gnss --> position --> nav --> control setpoints (STAB/NAV)
```

Single-writer rule: the attitude task owns the attitude state; the control
task reads a snapshot published under a sequence counter (seqlock). No module
writes another module's state.

### 3.5 Module contracts

| Module | Path | Contract |
|---|---|---|
| FC entry | `main/fc_main.c` | boot sequence; initialises the bridge subset P3/P4, never the IBUS master |
| Fixed-point math | `main/math/fixed.h` | Q15/Q30/Q16.16 types and saturating ops; no libm |
| Quaternion | `main/attitude/quat.c` | Q30 unit quaternion, rotate vector, normalise |
| Attitude filter | `main/attitude/mahony.c` | `update(gyro, accel, dt)` -> quaternion |
| Attitude service | `main/attitude/attitude.c` | 500 Hz orchestration, publishes snapshot |
| Sensor bus | `main/sensors/sensor_bus.c` | probe, read burst, health counters |
| MPU6050 | `main/sensors/mpu6050.c` | init, burst read 14 B, bias apply |
| QMC5883L | `main/sensors/qmc5883l.c` | init, burst read 6 B, ACK probe on 0x0D |
| BMP180 | `main/sensors/bmp180.c` | non-blocking conversion state machine |
| Parameters | `main/config/param.c` | typed table, get/set by name, defaults |
| Storage | `main/config/storage.c` | load/save, NVS on C6, file backend on host |
| Calibration | `main/calibration/calib.c` | gyro bias, accel 6-face, mag when present |
| PID | `main/control/pid.c` | Q16.16 PI with anti-windup and clamping |
| Mixer | `main/control/mixer.c` | free per-channel mapping: source, rate, offset, reverse, neutral |
| Control service | `main/control/control.c` | rate/angle loop at 100 Hz |
| Output layer | `main/rc/rc_output.c` | single PWM output: MANUAL passthrough, STAB/NAV mixer, ARM, failsafe |
| GNSS | `main/nav/gnss.c`, `main/nav/gnss_ubx.c` | NMEA 0183 parser and UBX auto-configuration |
| Position | `main/nav/position.c` | int32 cm local frame, Q16.16 velocity |
| Waypoint | `main/nav/waypoint.c` | bearing, distance, cross-track |
| Navigation | `main/nav/nav.c` | state machine: manual, RTH, WP |
| CLI | `main/cli/cli.c` | line-oriented console commands |
| Console router | `main/cli/console.c` | MSP-vs-CLI byte dispatch on one link |

### 3.6 Persistence boundary

Only the parameter table is persisted. Runtime state (attitude, position,
navigation state) is never persisted.

- Store: NVS namespace `fc`, one blob per parameter group.
- Version: a 16-bit `param_version`; unknown versions load defaults and log.
- Save is explicit (`save` command) and also occurs on clean disarm.
- Load runs before any task starts; a failed load is a logged default load,
  not a boot failure.

### 3.7 Failure containment

| Failure | Behaviour |
|---|---|
| I2C NACK on IMU | retry 3 times, mark sensor unhealthy, attitude holds last rate for 100 ms then failsafe |
| Barometer timeout | altitude hold degrades to zero climb command; attitude unaffected |
| GNSS loss | navigation switches to RTH-hold for 5 s, then loiter/circle per parameter |
| CRSF loss | existing failsafe: throttle zero, surfaces centre, after `TARGET_RC_FAILSAFE_MS` |
| Parameter load failure | defaults plus a console warning |
| Watchdog | task-level watchdog on attitude; reset logs a boot reason |

### 3.8 Console and MSP channel

iNav Configurator and the text CLI share one physical link: the ESP32-C6 USB
Serial/JTAG CDC port. The flight-controller target does not consume a business
UART for the ground station, so UART0 stays on CRSF and UART1 on GNSS.

Dispatch rule: a stream that starts with `$M` (MSP v1) or `$X` (MSP v2) is
routed to the MSP parser; any other printable line is routed to the CLI line
editor. Both run in the housekeeping task; MSP replies are written back on the
same link.

The console driver enters through `hw/hal_console.h`; `main/` never includes
`usb_serial_jtag.h`. The C6 implementation uses the IDF USB Serial/JTAG
driver; the STM32 implementation is a stub returning `false`.

### 3.9 Existing-code integration

The flight controller is not built beside the bridge; it reuses what already
exists and adds only the missing edges. Each row is a fact from the current
tree.

| Existing module | Current behaviour | `FC_C6_GY87` use |
|---|---|---|
| `main/rc/rc_channels.h` | `rcChannels_t`: 16 channels in us, `valid`, `lastUpdateMs`, `linkQuality` | reused as the only RC input type |
| `main/rc/rc_source.c` | CRSF 0x16 to us, `rcSourceGetChannels()` | reused unchanged (`TARGET_RC_SOURCE_CRSF 1`) |
| `main/pwm/pwm_output.c` | `pwmOutputSetChannelUs(index, us)` over `hal_pwm` | reused unchanged |
| `esp32c6/hal_pwm.c` | LEDC 0..5, MCPWM 6..8, per-channel us | FC uses LEDC 0..4 only |
| `main/rc/rc_output.c` | channel passthrough via `TARGET_PWM_CHANNEL_MAP`, ARM on channel 5 | **evolved into the single output layer** (MANUAL passthrough + STAB/NAV mixer) |
| `main/protocol/msp/msp_protocol.c` | full MSP v1/v2 parse, encode, CRC8 | reused as the Configurator transport |
| `main/protocol/msp/msp_sensor.c` | airspeed sensor, float API | kept for telemetry only |
| `main/protocol/ibus/ibus_master.c` | project-specific sensor-chain master | not bound or initialised on `FC_C6_GY87` |
| `main/bridge/msp_to_crsf.c` | airspeed to CRSF 0x0A, 2 ms pump | kept |
| `main/bridge/crsf_bridge.c` | 100 ms airspeed telemetry | kept; attitude frame added in V5 |
| `main/uart/uart_manager.c` | port 0 = UART0, port 1 = UART1, protocol-named accessors | GNSS accessors added |
| `esp32c6/platform.c` | `platformMillis()` from the 1 kHz tick | task/timer start added |
| `esp32c6/lp_core/msp_rx.c` | 256-byte ring, 8 KB LP reserve | unchanged |
| `test/CMakeLists.txt` | Unity binaries, no `add_test()` | V0 registers them |
| `sdkconfig.defaults` | sets platform defaults only, no TARGET | `sdkconfig` selects `FC_C6_GY87` |

Consequences the milestones must respect:

1. **`rc_output.c` becomes the single output layer.** It keeps the ARM and
   failsafe state machine and gains a `controlSetpoint_t *` argument and an
   `outputMode_t` (`MANUAL`, `STAB`, `NAV`). Bridge targets call it with
   `NULL` and `OUTPUT_MODE_MANUAL` and `TARGET_MANUAL_MIXER 0` as a
   passthrough path. The FC target sets
   `TARGET_MANUAL_MIXER 1`: MANUAL builds axes from RC and runs the same mixer
   as STAB, so the physical layout never changes on a mode switch. There is
   one state machine, not two. The FC target still defines
   `TARGET_PWM_CHANNEL_MAP`, `TARGET_ARM_CHANNEL`, `TARGET_THROTTLE_CHANNEL`,
   `TARGET_RC_FAILSAFE_MS` and `TARGET_PWM_FAILSAFE_US` because the MANUAL path
   and the shared state machine use them.
2. **`rcChannels_t` is the only RC type.** No second channel struct is added.
3. **MSP is already a complete parser plus encoder.** `msp_fc.c` only
   dispatches the parsed packet and replies with `mspEncodePacket()`; it does
   not re-implement framing or CRC.
4. **GNSS needs UART accessors.** `uart_manager` has no GNSS names. V0 adds
   `uartReadGNSS()` / `uartWriteGNSS()` mapped to port 1 and
   `UART_BUF_GNSS_SIZE` to `uart_config.h`.
5. **I2C and console are IDF components.** `main/CMakeLists.txt` currently
   requires `driver ulp esp_driver_ledc esp_driver_mcpwm`. V0 adds
   `esp_driver_i2c`, `esp_driver_usb_serial_jtag` and `esp_timer`
   (IDF v5.5.6).
6. **`FC_C6_GY87` is the only target.** It is selected in `sdkconfig` and
   `sdkconfig.fc_c6_gy87`; `sdkconfig.defaults` carries no TARGET choice.
7. **The LP program is not extended.** The 8 KB reserve is already full; the
   FC target consumes the existing ring through `uartReadMSP()` and adds no LP
   code.
8. **`uart_manager.c` includes `driver/uart.h` from `main/`,** which violates
   the project rule. This is pre-existing and is not fixed by this program; the
   FC target adds no new violation.
9. **IBUS master is not bound on `FC_C6_GY87`.** The target sets
   `TARGET_IBUS_PORT (-1)` and `TARGET_IBUS_MASTER 0`, so
   `ibusMasterInit()`/`ibusMasterProcess()` reduce to no-ops even though
   `fcMain()` calls them. iNav has no IBUS master either (only
   `src/main/rx/ibus.c` and the telemetry provider), so this does not diverge
   from the reference. The master code remains for other targets.

---

## 4. Cross-cutting decisions

### 4.1 Fixed-point formats

Taken from the feasibility study, repeated here as the contract:

| Quantity | Format | Range / resolution |
|---|---|---|
| Quaternion components | Q30 | -2..+2, ~1e-9 |
| Attitude angle | int32 centidegrees | +-32768 deg, 0.01 |
| Radian (trig boundary only) | int32 Q16.16 (`rad_t`) | pi = 205887 |
| Gyro / accel samples | Q15 normalized | `value / full scale`, not a physical value |
| Filter states, biquad | Q15 with 64-bit accumulator | per-stage |
| Position (local) | int32 centimetres | +-21 000 km |
| Velocity | Q16.16 m/s | +-32 768 m/s, 1.5e-5 |
| Distance squared | int64 | no overflow inside 1000 km |
| Heading | int32 centidegrees | 0..35999 |
| PID gains / integrators | Q16.16, Q20.12 for tiny gains | per gain |
| Altitude | int32 millimetres | +-21 000 km |

No `float` or `double` in the attitude, control and navigation paths. A build
check greps those directories for `float`/`double` and fails on a hit.

Transcendental functions (`sqrt`, `atan2`, `sin`, `cos`) come from the vendored
libfixmath (MIT); Q15/Q30/Q16.16 primitives are hand-written and exhaustively
tested. No other module implements fixed-point arithmetic. F1
(`docs/fc/components/f1-fixed-point-core.md`) is the single entry point.

### 4.2 Attitude estimation

Mahony-style complementary filter in fixed point:

- gyro integration at 500 Hz,
- accelerometer correction on roll/pitch only,
- magnetometer correction on yaw when enabled,
- no Kalman filter in V1 (revisit only if SIL shows drift beyond the
  acceptance threshold).

Rationale: lowest operation count, no matrix inversion, matches the measured
budget in the feasibility study.

### 4.3 Control law

- Inner loop: rate PID at 100 Hz.
- Outer loop: angle PID at 100 Hz, cascade on roll/pitch.
- Yaw: rate damping only; no heading hold in V4.
- Integrator clamp and anti-windup are mandatory and unit-tested.
- Mixer: free per-channel mapping, not a fixed airframe table. Each output
  channel has parameters `mixer_src` (none/roll/pitch/yaw/throttle),
  `mixer_rate` (Q16.16, microseconds at full deflection, signed), `mixer_offset` (microseconds),
  `mixer_reverse` (bool) and `mixer_neutral` (microseconds). The output is
  `clamp(neutral + effective_rate * axis + offset, min, max)`, where
  `effective_rate = mixer_reverse ? -mixer_rate : mixer_rate`.
  A conventional fixed-wing table ships as parameter defaults; any other
  airframe is a parameter change, not a code change.

Default table (shipped as parameter defaults):

| PWM | Function | `mixer_src` | `mixer_rate` | `mixer_offset` | `mixer_reverse` | `neutral` |
|---|---|---|---|---|---|---|
| 0 | aileron L | roll | +500 | 0 | false | 1500 |
| 1 | aileron R | roll | -500 | 0 | false | 1500 |
| 2 | throttle | throttle | +1000 | 0 | false | 1000 |
| 3 | elevator | pitch | +500 | 0 | false | 1500 |
| 4 | rudder | yaw | +500 | 0 | false | 1500 |

Sign convention: a positive axis value adds `effective_rate` to the output, so
a positive rate moves the channel toward 2000 us. Servo direction is a
parameter, not a code assumption; reversing a servo means negating the rate or
setting `mixer_reverse`. `neutral` is per channel, not a global constant: the
default is 1500 us for surfaces and 1000 us for throttle, matching
`TARGET_THROTTLE_ZERO_US`.

### 4.4 Failsafe

Three levels, extending the existing `rc_output` policy:

1. RC loss: surfaces centre, throttle zero, after `TARGET_RC_FAILSAFE_MS`.
2. IMU unhealthy: same as RC loss.
3. Navigation fault: RTH-hold, then loiter; never silently continue a mission.

Failsafe is a pure function of inputs and time, unit-tested without hardware.

### 4.5 Licensing

The project is GPL-3.0 (`COPYING`), the same licence as iNav 8.0.0. Porting
iNav code, parameter tables and behaviour is permitted and is the intended
method. The clean-room constraint of earlier drafts is withdrawn; the reason
and its consequences are recorded in `docs/fc/port-fidelity-findings.md` §0.

What remains required:

- behaviour is specified before implementation: inputs, outputs, units, gain
  source, effect of every parameter, boundaries, iNav reference, test criterion;
- ported code keeps its iNav reference `path:line` in the file header;
- every deviation is recorded with its reason and its effect on behaviour;
- provenance tables are kept in the component documents.

### 4.6 Compatibility contract

Priority order for iNav Configurator compatibility, from the feasibility study:

| Priority | Surface | Milestone |
|---|---|---|
| P0 | `MSP_API_VERSION`, `MSP_FC_VARIANT`, `MSP_ATTITUDE`, `MSP_RAW_IMU`, `MSP_STATUS` | V1 |
| P1 | CLI command names and responses | V2 |
| P2 | Parameter names | V2 |
| P3 | Mode names | V4 |
| P4 | Calibration commands | V3 |
| P5 | Telemetry frames | V5 |

A surface is "compatible" when Configurator parses it without error; semantic
differences are documented in `docs/`.

---

## 5. Verification strategy

### 5.1 Unit tests (host)

- Framework: existing Unity harness under `test/`.
- Build: `cmake -S test -B test/build && cmake --build test/build`.
- Run today: execute each binary in `test/build/` and require exit 0.
- From V0 on: `test/CMakeLists.txt` registers the binaries with
  `enable_testing()` and `add_test()`, after which
  `ctest --test-dir test/build --output-on-failure` is the gate command.
- Coverage target for new modules: every public function has at least one
  normal and one boundary case.

### 5.2 SIL (host simulation)

A host binary replays recorded or synthetic IMU/GNSS samples through the
attitude, control and navigation modules with a fixed-step clock.

- Attitude: compare against a floating-point reference implementation.
- Control: step response, overshoot, settling time.
- Navigation: waypoint convergence, RTH geometry, GNSS loss.

SIL lives in `test/sil/` and runs in CI-like fashion with a single command.

### 5.3 HIL (bench)

Board + GY-87 + servo tester + GNSS simulator (or recorded UART stream).

- IMU: static and rotated fixtures.
- PWM: oscilloscope, 50 Hz and 1000-2000 us.
- Failsafe: pull the RC link, measure time to safe output.
- GNSS: feed NMEA from a host at 5 Hz.

### 5.4 Flight test

Progressive: bench -> ground run -> glide/cruise with stabilisation ->
waypoint mission -> RTH. Each flight has a pre-flight checklist recorded in
the test log.

### 5.5 Gates

Every milestone closes only when all four gates pass:

| Gate | Evidence |
|---|---|
| G-F1a | F1 numerical, property and dependency gate, host, before L0 (`f1` §7) |
| G-F1b | F1 cycle budget, board, before V1 (`f1` §7) |
| G1 build | `idf.py build` exit 0; STM32 build still exit 0 |
| G2 host tests | every host test binary exits 0 (ctest once V0 registers them); no skipped new tests |
| G3 static checks | no `float`/`double` in attitude/control/nav; `main/` has no platform includes |
| G4 acceptance | the milestone's own acceptance list, with captured output |

### 5.6 Increment and stop policy

The program is a sequence of shippable increments, not a single delivery.

- Every checkpoint is a commit-sized unit: it builds, its host tests pass, and
  its own verification succeeds before the next checkpoint starts.
- Every milestone is a release-sized unit: a board flashed at that milestone
  performs a coherent function and can be handed to another person.
- Any milestone can be the last one. Stopping after V1 yields an attitude
  sensor, after V4 a stabilised aircraft, after V5 a navigation aircraft.
- Later milestones never break earlier ones: `FC_C6_GY87` is a new binding over
  the same base, the existing bridge targets keep their bindings and
  behaviour, and every increment keeps `idf.py build` and the host tests
  green.
- A checkpoint that cannot be verified on its own is split further instead of
  being carried forward.

---

## 6. Milestones

Implementation-level schemes, one per milestone:

| Milestone | Document |
|---|---|
| V0 | `docs/fc/v0-bringup.md` |
| V1 | `docs/fc/v1-attitude.md` |
| V2 | `docs/fc/v2-params.md` |
| V3 | `docs/fc/v3-calibration.md` |
| V4 | `docs/fc/v4-control.md` |
| V5 | `docs/fc/v5-navigation.md` |
| V6 | section below; implementation document written at kickoff |

The sections below are the program-level summary. The linked document is the
implementation contract: interface signatures, units, work breakdown to file
level, gates, resource budget, failure modes and open questions. Where the two
disagree, the milestone document wins and this summary is corrected.

Component breakdown and parallel tracks: `docs/fc/01-component-plan.md`.
Foundation bootstrap (L-1, before contracts): `docs/fc/04-foundation-bootstrap.md`.
Coordinate, sign and unit conventions: `docs/fc/02-coordinate-and-units.md`.
Interface index, acceptance matrix and decisions:
`docs/fc/03-interface-and-acceptance.md`.
Component design documents: `docs/fc/components/` (README index plus 39
component documents).
Single-session generation protocol:
`docs/fc/05-single-session-generation.md`.
Parallel dispatch runbook: `docs/fc/06-generation-runbook.md`.
Plan convergence checker: `docs/fc/07-plan-convergence.md`
(`bash tools/check_plan.sh`; zero gaps to enter L0).
Evidence store: `docs/fc/evidence/README.md`.
Milestones are delivery checkpoints; components are work units and may finish
early behind frozen headers.

### V0 — Board bring-up and sensor observability

**Goal:** the new target builds, boots, detects all three GY-87 devices and
exposes raw samples on the console.

**Prerequisites:** none.

**Runnable increment:** the board boots as `FC_C6_GY87`, lists all three sensor
addresses, and prints live raw samples from a console command. Nothing flies;
this is the first snapshot that can be handed to someone else.

**Checkpoints:**

| ID | Increment | Verification | Can stop here |
|---|---|---|---|
| V0.0 | Build-time binding: Kconfig, target_config, platform_def, CMake, FC entry | `idf.py build`; `idf.py menuconfig` lists the target | yes |
| V0.1 | FC boot path prints target, reset reason and console banner | flash + host serial terminal | yes |
| V0.2 | I2C bus scans and reports addresses | `i2c scan` command | yes |
| V0.3 | MPU6050 `WHO_AM_I` and 14-byte burst read | `sensors` shows raw gyro/accel | yes |
| V0.4 | BMP180 ID, calibration read, non-blocking conversion | `sensors` shows temperature/pressure | yes |
| V0.5 | Magnetometer detected by ACK | `sensors` shows mag present/absent | yes |
| V0.6 | 500 Hz sampling counters and error counters | `sensors` counters stable for 1 min | yes |
| V0.7 | 10-minute stability run | acceptance item 4 | yes |
| V0.8 | Bridge regression: CRSF channels, MSP airspeed, CRSF 0x0A, PWM safe output | side by side with the bridge target | yes |

**Scope:**

- new TARGET instance and pin binding,
- FC application entry (`main/fc_main.c`) that runs the bridge base plus the
  sensor stack,
- bridge regression on the FC target: CRSF receive, MSP airspeed, CRSF
  telemetry and safe PWM output,
- `hw/hal_i2c.h` and `esp32c6/hal_i2c.c` (ESP-IDF `i2c_master`),
- MPU6050, QMC5883L/HMC5883L and BMP180 drivers,
- sensor bus probe and health counters,
- line-oriented CLI on USB Serial/JTAG,
- periodic scheduler abstraction in `hw/platform.h`,
- GNSS UART accessors (`uartReadGNSS` / `uartWriteGNSS`) and buffer size,
- component requirements for `esp_driver_i2c`, `esp_driver_usb_serial_jtag`
  and `esp_timer`,
- reuse of the existing `main/pwm/pwm_output.c` and `esp32c6/hal_pwm.c`; V0
  only adds the target binding and a `pwm` test command.

**Deliverables:**

| Item | Path |
|---|---|
| I2C HAL | `hw/hal_i2c.h`, `esp32c6/hal_i2c.c` |
| Sensor drivers | `main/sensors/*.c`, `main/sensors/*.h` |
| CLI core | `main/cli/cli.c`, `main/cli/cli.h` |
| Scheduler | `hw/platform.h`, `esp32c6/platform.c` |
| Console router | `main/cli/console.c`, `hw/hal_console.h`, `esp32c6/hal_console.c` |
| UART accessors | `main/uart/uart_manager.c`, `main/uart/uart_manager.h`, `main/uart/uart_config.h` |
| FC entry | `main/fc_main.c`, `main/fc_main.h`, `main/main.c` |
| Output layer | `main/rc/rc_output.c`, `main/rc/rc_output.h` (extended signature) |
| Target binding | `main/target_config.h`, `main/Kconfig.projbuild`, `main/platform_def.h`, `main/CMakeLists.txt`, `sdkconfig.defaults` |
| Test registration | `test/CMakeLists.txt` (`enable_testing`, `add_test`, new sources) |
| Host tests | `test/spec/test_mpu6050.c`, `test_bmp180.c`, `test_sensor_bus.c` |

**Not in scope:** attitude, control, persistence.

**Acceptance:**

1. `idf.py menuconfig` lists `FC_C6_GY87`; the flashed board prints
   `TARGET: FC_C6_GY87`, the reset reason and a console banner on the USB
   Serial/JTAG port.
2. Startup log shows MPU6050 `WHO_AM_I=0x68`, BMP180 `ID=0x55`, magnetometer
   detected by ACK (0x0D or 0x1E).
3. `sensors` command prints sample counters and error counters.
4. 10-minute run: gyro sample count within 1% of 500 Hz * 600 s, zero I2C
   timeouts outside BMP180 conversion windows.
5. `pwm` command drives a known channel to 1000/1500/2000 us, verified with a
   servo tester or scope.
6. Bridge regression: CRSF channel values arrive, MSP airspeed parses, CRSF
   0x0A is transmitted at 10 Hz, and PWM outputs stay at safe values before
   ARM. Behaviour matches the existing bridge target.

**Test design:** drivers are tested against a mock I2C read/write function;
BMP180 state machine is tested for all four oversampling settings and for a
timeout; the bus probe test covers missing-device and NACK cases.

**Risks / rollback:** I2C pin choice may conflict with the board layout. Any
fallback must be taken from the board header table in
`docs/crsf_pwm_target_design.md` §2.2, where GPIO14/18 remain free; GPIO10/11/12
are not present on this board and GPIO21/22/23 are pads without header pins. The
HAL and drivers are unaffected.

**Estimate:** 800-1200 lines including tests.

---

### V1 — Fixed-point attitude and MSP attitude

**Goal:** a stable 500 Hz attitude estimate that iNav Configurator displays
correctly.

**Prerequisites:** V0.

**Runnable increment:** a working attitude sensor. The board reports roll,
pitch and yaw to iNav Configurator at 500 Hz; no control output exists yet.

**Checkpoints:**

| ID | Increment | Verification | Can stop here |
|---|---|---|---|
| V1.1 | F1 gate passed; attitude math helpers | G-F1 report; `test_attitude_math` | yes |
| V1.2 | Quaternion normalise and rotate | `test_quat` passes | yes |
| V1.3 | Mahony converges on synthetic static data | `test_mahony` + SIL | yes |
| V1.4 | 500 Hz attitude task wired to the IMU | console attitude at 500 Hz | yes |
| V1.5 | MSP API_VERSION, FC_VARIANT, ATTITUDE, RAW_IMU, STATUS | Configurator shows orientation | yes |
| V1.6 | SIL replay against the float reference | acceptance item 3 | yes |

**Scope:**

- fixed-point math library (Q15/Q30/Q16.16, sqrt, atan2, sin/cos),
- quaternion and Mahony filter,
- attitude task at 500 Hz,
- MSP v1 `API_VERSION`, `FC_VARIANT`, `ATTITUDE`, `RAW_IMU`, `STATUS`,
- command dispatch on top of the existing `msp_protocol.c` parser and encoder,
- seqlock snapshot publication.

**Deliverables:**

| Item | Path |
|---|---|
| Fixed-point core (F1) | `third_party/libfixmath/`, `main/math/fixed.c/.h` |
| Attitude math helpers | `main/math/attitude_math.c/.h` |
| Quaternion | `main/attitude/quat.c`, `quat.h` |
| Filter | `main/attitude/mahony.c`, `mahony.h` |
| Service | `main/attitude/attitude.c`, `attitude.h` |
| MSP handlers | `main/protocol/msp/msp_fc.c`, `msp_fc.h` |
| SIL reference | `test/sil/attitude_ref.c` |
| Tests | `test/spec/test_fixed.c` (F1), `test_attitude_math.c`, `test_quat.c`, `test_mahony.c`, `test_msp_fc.c` |

**Not in scope:** magnetometer yaw correction (deferred to V3), calibration
beyond a fixed zero-bias constant.

**Acceptance:**

1. Static, level board: roll and pitch within +-2 deg over a 10 s average.
2. Rotate +-90 deg about each axis and return: attitude returns within 3 deg.
3. SIL replay of a recorded flight: attitude error vs float reference
   < 5 deg peak, < 2 deg RMS.
4. Attitude task CPU time < 10% at 500 Hz, measured with `esp_timer`.
5. iNav Configurator connects, shows the correct 3D orientation, no MSP
   timeouts for 10 minutes.
6. No `float`/`double` in `main/attitude/` or `main/math/` (G3).

**Test design:** fixed-point primitives are tested against exact integer
expectations at saturation boundaries; the quaternion test covers
normalisation, rotation composition and drift; Mahony is tested with synthetic
gyro/accel streams including a bias step; the MSP test asserts byte-exact
frames against known values.

**Risks / rollback:** the 500 Hz I2C burst may collide with BMP180
conversions; if the deadline is missed, move barometer reads to the
housekeeping task and keep the attitude loop IMU-only. If fixed-point
precision is insufficient, widen the quaternion to Q31 with int64 helpers;
the module contract does not change.

**Estimate:** 800-1200 lines including tests.

---

### V2 — Parameters, persistence and CLI

**Goal:** every tunable lives in a typed table, survives power loss, and is
editable with iNav-compatible command names.

**Prerequisites:** V1 for any V2 item that stores V1 state (filter gains,
attitude parameters). The CLI parser, command dispatch and the host storage
backend are independent of V1 and may be built during V1; they are listed as V2
deliverables but consume no V1 output.

**Runnable increment:** every tunable survives power cycles and is editable
from the console under iNav-compatible names.

**Checkpoints:**

| ID | Increment | Verification | Can stop here |
|---|---|---|---|
| V2.1 | Parameter table with types and defaults | `test_param` passes | yes |
| V2.2 | CLI get/set/dump | console round-trip | yes |
| V2.3 | NVS save/load on C6, file backend on host | `test_storage` passes | yes |
| V2.4 | `defaults` and version-mismatch fallback | `test_storage` + console | yes |
| V2.5 | Power-cycle persistence | acceptance item 1 | yes |

**Scope:**

- parameter table with types and defaults,
- NVS storage on C6, file backend on host,
- CLI: `get`, `set`, `dump`, `save`, `defaults`, `version`,
- parameter names aligned with the iNav subset in feasibility study §12.2.

**Deliverables:**

| Item | Path |
|---|---|
| Parameter table | `main/config/param.c`, `param.h` |
| Storage | `main/config/storage.c`, `storage.h` |
| CLI commands | `main/cli/cli.c` extension |
| Tests | `test/spec/test_param.c`, `test_storage.c` |

**Not in scope:** parameter groups for navigation tuning (added with V5), CLI
`diff`/`batch` features.

**Acceptance:**

1. `set <name> <value>` then `save`, power cycle, `get <name>` returns the
   saved value.
2. `defaults` restores every default and is idempotent.
3. Unknown name returns an error line, not a crash.
4. Out-of-range value is rejected with the allowed range in the message.
5. Version mismatch on load logs a warning and loads defaults.
6. Host test: save/load round-trip for every parameter type, including
   negative and boundary values.

**Test design:** the storage backend is an in-memory/file shim on host; the
test enumerates the table and round-trips each entry; corruption is simulated
by truncating the blob.

**Risks / rollback:** NVS wear from frequent saves. Mitigation: save only on
explicit command and on clean disarm, and debounce repeated saves.

**Estimate:** 400-600 lines including tests.

---

### V3 — Calibration

**Goal:** gyro bias, accelerometer orientation and (optionally) magnetometer
are calibrated on the bench, with results stored.

**Prerequisites:** V2.

**Runnable increment:** a calibrated sensor set; the board can be power-cycled
without re-calibrating, and reports its calibration status.

**Checkpoints:**

| ID | Increment | Verification | Can stop here |
|---|---|---|---|
| V3.1 | L1 boot gyro bias | console bias values | yes |
| V3.2 | L2 runtime bias tracking while disarmed | drift measurement | yes |
| V3.3 | Six-face accelerometer calibration | `test_calib` + bench | yes |
| V3.4 | Magnetometer fit when present | field magnitude check | yes |
| V3.5 | Results persisted and reloaded | power cycle | yes |

**Scope:**

- L1: stationary gyro bias at boot,
- L2: runtime bias tracking while disarmed,
- L3: six-face accelerometer calibration,
- magnetometer: hard/soft-iron offset, enabled automatically when the device
  is detected and a parameter is not disabling it,
- calibration state machine and CLI trigger.

**Deliverables:**

| Item | Path |
|---|---|
| Calibration | `main/calibration/calib.c`, `calib.h` |
| Mag fit | `main/calibration/mag_calib.c`, `mag_calib.h` |
| CLI | `calibrate gyro|accel|mag`, `calibration status` |
| Tests | `test/spec/test_calib.c` |

**Not in scope:** in-flight calibration, temperature compensation.

**Acceptance:**

1. After L1, stationary gyro rate magnitude < 0.5 deg/s over 60 s.
2. Six-face accel calibration: each face residual < 0.05 g, scale factors
   within 2% of nominal.
3. Calibration results survive a power cycle.
4. Mag calibration: field magnitude within 10% after the fit when a
   magnetometer is present.
5. CLI reports progress and refuses to start when the board is moving.

**Test design:** synthetic six-face data with known bias and scale; mag fit
tested with a synthetic ellipsoid; the state machine is tested for abort and
timeout.

**Risks / rollback:** magnetometer is noisy near the power train. If the
field magnitude check fails on the airframe, disable it by parameter, keep yaw
from gyro integration, and let navigation use GNSS course.

**Estimate:** 500-800 lines including tests.

---

### V4 — Control output, mixer and failsafe

**Goal:** the aircraft can be flown in rate and angle stabilisation, with
correct PWM output and predictable failsafe.

**Prerequisites:** V1, V2, V3.

**Runnable increment:** a flyable stabilised aircraft in rate and angle mode,
with a failsafe that has been demonstrated on the bench.

**Checkpoints:**

| ID | Increment | Verification | Can stop here |
|---|---|---|---|
| V4.1 | PID with clamping and anti-windup | `test_pid` passes | yes |
| V4.2 | Free mixer with the default table | `test_mixer` passes | yes |
| V4.3 | 100 Hz control task drives PWM | scope: 50 Hz, 1000-2000 us | yes |
| V4.4 | ARM gating and mode selection | console + PWM outputs | yes |
| V4.5 | Failsafe on RC loss and IMU failure | `test_failsafe` + bench | yes |
| V4.6 | Bench and ground stabilised flight | acceptance item 6 | yes |

**Scope:**

- rate PID and angle PID at 100 Hz,
- free per-channel mixer (source, rate, offset, reverse, neutral) with a
  conventional fixed-wing default table,
- ARM gating and mode selection from `rcChannels_t`,
- extend the single output layer (`main/rc/rc_output.c`) with
  `controlSetpoint_t` and `outputMode_t`; MANUAL keeps the bridge behaviour,
- `failsafe.c` aggregates IMU/GNSS/RC health into a request; the output layer
  is the only module that writes PWM and drives ARM,
- PWM update from the mixer through the output layer.

**Deliverables:**

| Item | Path |
|---|---|
| PID | `main/control/pid.c`, `pid.h` |
| Mixer | `main/control/mixer.c`, `mixer.h` |
| Control service | `main/control/control.c`, `control.h` |
| Output layer | `main/rc/rc_output.c`, `rc_output.h` (extended) |
| Failsafe | `main/control/failsafe.c`, `failsafe.h` |
| Mode mapping | `main/control/modes.c`, `modes.h` |
| Tests | `test/spec/test_pid.c`, `test_mixer.c`, `test_failsafe.c` |

**Not in scope:** navigation, altitude hold, launch/landing aids.

**Acceptance:**

1. SIL step response: rise time and overshoot recorded per axis; no
   integrator windup at saturation.
2. Mixer: any channel can be mapped to any of the four axes; full-deflection
   input produces the configured rate and offset, clamped to 1000-2000 us.
   The default table in §4.3 reproduces aileron L/R, elevator, rudder and
   throttle.
3. ARM off: throttle stays at `TARGET_THROTTLE_ZERO_US`.
4. RC loss: all surfaces centre and throttle goes to zero within
   `TARGET_RC_FAILSAFE_MS` + 20 ms.
5. IMU failure injection: same failsafe within 100 ms.
6. Bench flight: stabilised manual flight in rate mode, then angle mode.
7. MANUAL mode on `FC_C6_GY87` produces the same PWM values as the bridge target
   for the same RC input, so the output-layer change is a no-op for the bridge.

**Test design:** PID tests cover clamping, anti-windup and reset; mixer tests
enumerate every source x channel combination, both signs of `mixer_rate`, and
clamp limits; failsafe tests are pure time/input functions; the existing
`rc_output_tests` keep the MANUAL path fixed while new cases cover STAB/NAV.

**Risks / rollback:** control gains are airframe-specific; the defaults are
conservative and the first flight is rate-mode only. If oscillation appears,
reduce P and raise the filter cutoff before touching the mixer.

**Estimate:** 600-900 lines including tests.

---

### V5 — Navigation

**Goal:** waypoint navigation, RTH and barometric altitude hold.

**Prerequisites:** V4.

**Runnable increment:** a navigation-capable aircraft: a waypoint mission and
RTH completed from the console-configured waypoint list.

**Checkpoints:**

| ID | Increment | Verification | Can stop here |
|---|---|---|---|
| V5.1 | NMEA parser (GGA, RMC, VTG) | `test_gnss` passes | yes |
| V5.2 | UBX auto-config with NAK fallback | u-blox module output | yes |
| V5.3 | Local position and velocity | `test_position` passes | yes |
| V5.4 | Waypoint bearing, distance, cross-track | `test_waypoint` passes | yes |
| V5.5 | Navigation FSM: manual, WP, RTH, loiter | `test_nav` passes | yes |
| V5.6 | Altitude hold from BMP180 | `test_altitude` passes | yes |
| V5.7 | SIL mission and RTH | acceptance items 4-6 | yes |
| V5.8 | Flight mission and RTH | acceptance item 8 | yes |

**Scope:**

- GNSS on UART1, 9600 8N1 by default, NMEA 0183 (GGA, RMC, VTG),
- u-blox auto-configuration: version poll, CFG-PRT, CFG-RATE, CFG-NAV5
  (airborne 2g), CFG-MSG (NAV-PVT on, NMEA off), with NAK fallback to NMEA,
- local position frame (int32 cm) and velocity (Q16.16),
- waypoint list (fixed capacity), bearing/distance/cross-track,
- navigation state machine: manual, WP, RTH, loiter,
- altitude hold from BMP180,
- navigation parameters and CLI.

**Deliverables:**

| Item | Path |
|---|---|
| GNSS parser | `main/nav/gnss.c`, `gnss.h` |
| UBX auto-config | `main/nav/gnss_ubx.c`, `gnss_ubx.h` |
| Position | `main/nav/position.c`, `position.h` |
| Waypoint | `main/nav/waypoint.c`, `waypoint.h` |
| Navigation FSM | `main/nav/nav.c`, `nav.h` |
| Altitude hold | `main/nav/altitude.c`, `altitude.h` |
| Tests | `test/spec/test_gnss.c`, `test_position.c`, `test_waypoint.c`, `test_nav.c`, `test_altitude.c` |
| SIL scenarios | `test/sil/nav_*.c` |

**Not in scope:** mission upload over MSP, geofence, terrain following,
automatic landing.

**Acceptance:**

1. GNSS parser: all three sentence types, checksum failures rejected, 5 Hz
   input sustained for 30 minutes without a parse error.
2. UBX auto-config: against a u-blox module at 9600, the sequence completes
   with ACKs and NAV-PVT arrives at 5 Hz; a NAK falls back to NMEA without a
   reboot.
3. Position: 1 km straight-line track reconstructed within 2 m of the
   injected track.
4. SIL waypoint mission (4 waypoints, 2 km legs): cross-track error < 10 m,
   arrival radius respected.
5. RTH from 500 m: returns within 15 m of home, enters loiter.
6. GNSS loss in WP mode: switches to RTH-hold within 1 s, then loiter after
   the configured timeout.
7. Altitude hold: +-5 m in calm air on the bench simulation; barometer
   timeout degrades to zero climb.
8. Flight test: waypoint mission and RTH completed.

**Test design:** GNSS sentences are fed from recorded logs and from a
synthetic generator with injected noise and dropouts; waypoint math is tested
against known geodesic distances; the FSM is tested for every transition and
timeout.

**Risks / rollback:** GNSS course at low speed is unreliable; navigation uses
course over ground only above a speed threshold and falls back to bearing to
the waypoint. If barometric altitude drifts, altitude hold is disabled by
parameter and the mission runs at fixed throttle.

**Estimate:** 1500-2200 lines including tests.

---

### V6 — Autonomous touchdown

**Goal:** a GNSS waypoint approach ends on the ground. The last mission item
carries landing semantics, so the aircraft descends along a glide slope, flares
and cuts throttle instead of flying past the final waypoint.

**Prerequisites:** V5 accepted (V5-1 through V5-7 at their achievable evidence
levels); a T3 approach scenario replayed in SIL before any bench attempt.

**Runnable increment:** a three-item mission (waypoint, descending leg, land)
is loaded through the console, flown in SIL, and ends with the throttle cut at
touchdown.

**Checkpoints:**

| ID | Increment | Verification | Can stop here |
|---|---|---|---|
| V6.0 | `waypoint_t` carries an action (`WP`, `LOITER`, `LAND`); mission load rejects unknown actions | host UT; SIL mission replay | yes |
| V6.1 | Descending leg tracks a glide slope from leg-entry altitude to flare height | SIL trace: height error against distance | yes |
| V6.2 | Flare and touchdown: throttle cut latched until disarm | SIL, HIL | yes |
| V6.3 | Minimum-airspeed guard aborts the approach and commands go-around | SIL | yes |

**Acceptance:**

1. Action semantics survive mission load and dispatch; a `LAND` item is never
   flown as a fly-through waypoint.
2. Glide-slope tracking holds the height error inside the band fixed by the V6
   implementation document over the whole descent leg.
3. Throttle is cut within one control period of the touchdown criterion and
   stays cut until disarm.
4. A minimum-airspeed violation, or a ground-speed floor violation when no
   airspeed estimate is valid, ends the approach and climbs away instead of
   continuing to descend.

**Test design:** the approach is replayed from a recorded descent in SIL with
injected GNSS vertical noise and a barometer drift ramp; touchdown and
go-around are exercised at the band edges, not only at the nominal case.

**Risks / rollback:** GNSS vertical error and barometer drift disagree near the
ground. If the two cannot be fused with a bounded error, the approach is
disabled by parameter and the mission stops at the last waypoint. The
go-around guard takes airspeed in this order: the pitot source already parsed
by `msp_sensor.c`, which is also the field the HIL frame carries; the
GPS-and-attitude wind estimate used by iNav's `wind_estimator.c`, which needs
no pitot but needs manoeuvring excitation; and a ground-speed floor as the last
resort. A straight approach provides little excitation, so the wind estimate is
frozen at leg entry rather than tracked through the descent.

---

## 7. Dependency graph

```
V0 --+--> V1 --+--> V2 --> V3 --+
      |        |                |
      |        +----------------+--> V4 --> V5 --> V6
      |                             |
      +-----------------------------+
```

- V1 depends on V0's I2C and scheduler.
- V2 depends on V1 only because it stores filter gains; the CLI parser,
  dispatch and host storage backend are independent and may be built during
  V1. This is the only allowed overlap.
- V3 depends on V2 for persistence.
- V4 depends on V1 (attitude), V2 (gains) and V3 (calibration quality).
- V5 depends on V4 for control setpoints.
- V6 depends on V5 for position, waypoint legs and altitude hold. It adds
  airspeed as a required input for the go-around guard, which V5 deliberately
  leaves out of the control loop.

No milestone may start its *dependent* work before its predecessor's G1-G4
gates pass. The V2/V1 CLI overlap above is the only exception, and it must not
consume V1 output.

---

## 8. Risk register

| # | Risk | Impact | Mitigation | Owner milestone |
|---|---|---|---|---|
| 1 | 500 Hz I2C starves the bus when BMP180 converts | attitude deadline misses | barometer moved to housekeeping; IMU burst first | V0/V1 |
| 2 | Fixed-point precision insufficient for yaw | heading drift | Q31 quaternion option; mag correction | V1 |
| 3 | ESP-IDF `esp_timer` jitter | attitude loop jitter | measure, use task notification if needed | V0 |
| 4 | PWM/CRSF timing conflict on the same core | control jitter | control at 100 Hz, PWM updated from control task | V4 |
| 5 | u-blox config sequence differs by generation | wrong rate or no UBX output | version poll, NAK fallback to NMEA 9600 | V5 |
| 6 | Magnetometer disturbed by power train | bad yaw | disable by parameter; GNSS course used | V3/V5 |
| 7 | Airframe-specific gains | oscillation on first flight | conservative defaults, rate mode first | V4 |
| 8 | Licensing ambiguity | distribution blocked | resolved 2026-11: GPL-3.0, same licence as iNav; porting permitted, clean-room withdrawn | all |
| 9 | Flash/RAM growth | build overflow | `SINGLE_APP_LARGE`, WiFi/BT off, size gate per milestone | all |
| 10 | I2C pin conflict on the board | V0 blocked | fallback taken from the header table in `docs/crsf_pwm_target_design.md` §2.2 (GPIO14/18 free) | V0 |
| 11 | Output-layer change regresses the bridge targets | existing behaviour broken | bridge callers pass `NULL` / `MANUAL`; `rc_output_tests` pins the old path | V4 |

---

## 9. Open items

These are explicitly deferred. None blocks V0 or V1.

| # | Item | Needed by | Default if unresolved |
|---|---|---|---|
| 1 | Whether barometric altitude hold is required for the first mission | V5 | enabled, disabled by parameter if noisy |
| 2 | Parameter name list beyond the P0/P1 subset | V2 | only parameters used by V1-V2 |

---

## 10. Decision record

- This scheme is derived from `docs/esp32c6_fixed_point_fc_feasibility.md`
  and the session consensus; it introduces no requirement that the
  feasibility study did not justify.
- Once approved, the plan stage does not re-ask these decisions; it executes
  this document.
- If implementation meets a situation this document does not cover, the
  simplest path consistent with the constraints in §3 and §4 is taken, and the
  gap is recorded for the next scheme revision.
- Open items in §9 are closed by the milestone that needs them; they are not
  prerequisites for V0.
- Output layer (decision A): `rc_output.c` is evolved into the single output
  layer with `controlSetpoint_t` and `outputMode_t`. Bridge targets call it
  with `NULL` / `MANUAL`, so their behaviour is unchanged. This was chosen
  over a parallel output module to keep one ARM/failsafe state machine.
- Phase split (decision B): V5 delivers basic waypoint navigation only.
  Autonomous touchdown is V6, because it needs an action field on the mission
  data model (`waypoint_t`), a glide-slope guidance law and an airspeed-referenced
  go-around guard. None of those are V5 acceptance items, and V5-8 must not be
  read as evidence of landing capability.
