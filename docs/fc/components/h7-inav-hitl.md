# H7 — iNav HITL Target (X-Plane plugin)

Status: revised after gap review
Layer: L3/L4
Milestone: V4 (manual and control tracks)
Depends on: P2 (console router), P1 (MSP FC handlers), M4 (attitude service),
O1 (PID), O2 (mixer), O3 (output layer), O5 (control service), H2 (console HAL),
H5 (PWM HAL), S4 (sensor bus)

## 0. Provenance

The external counterpart is the X-Plane plugin
`https://github.com/RomanLut/INAV-X-Plane-HITL`, commit `09d835f9` (read
2026-10-27). Its wire contract is referenced as `HITL-plugin/...`; it is a
vendor interface, not an iNav symbol, and it is not copied into this tree.

| Public symbol | iNav reference (path:line) | Difference |
|---|---|---|
| `MSP_SIMULATOR` (0x201F) | `tools/reference/inav/src/main/msp/msp_protocol_v2_inav.h:60` | same id |
| `SIMULATOR_MSP_VERSION` (2) | `tools/reference/inav/src/main/fc/runtime_config.h:179` | same value |
| `SIMULATOR_MODE_HITL` | `tools/reference/inav/src/main/fc/runtime_config.h:24` | same bit (1 << 4) |
| `HITL_ENABLE` … `HITL_EXTENDED_FLAGS` | `tools/reference/inav/src/main/fc/runtime_config.h:184-196` | same bit positions |
| `simulatorData_t` | `tools/reference/inav/src/main/fc/runtime_config.h:198-204` | reshape: only `flags` and `input[4]` are stored |
| `INPUT_STABILIZED_ROLL/PITCH/YAW/THROTTLE` | `tools/reference/inav/src/main/flight/servos.h:27-30` | same index order |
| request payload order | `tools/reference/inav/src/main/fc/fc_msp.c:3941-4080` | same field order and scale |
| reply payload order | `tools/reference/inav/src/main/fc/fc_msp.c:4088-4112` | same field order |
| `mspWriteSimulatorOSD` RLE grammar | `tools/reference/inav/src/main/fc/fc_msp.c:3697-3830` | same byte grammar; stage 2 only |
| `isOSDTypeSupportedBySimulator` | `tools/reference/inav/src/main/fc/fc_msp.c:3687-3697` | reshape: a local "canvas has data" predicate |
| HITL suppresses servo/motor writes | `tools/reference/inav/src/main/fc/fc_core.c:961-974` | same intent; this project suppresses the PWM HAL call, not `writeServos()` |
| `attitude.values` deci-degree scale | `tools/reference/inav/src/main/fc/fc_msp.c:4108-4110` | same unit in the simulator reply |

Plugin facts that constrain this design:

| External behaviour | Reference |
|---|---|
| connect handshake: one `MSP_FC_VERSION`, 3-byte reply, contents not validated | `HITL-plugin/src/msp.cpp:486-499` |
| every later request is `MSP_SIMULATOR` | `HITL-plugin/src/simData.cpp:372` |
| request frame: `$X<`, 8-byte header + 58-byte payload + CRC = 67 | `HITL-plugin/src/msp.cpp:290-315`; `src/msp.h:103-141` |
| reply shorter than 14 bytes disconnects as unsupported firmware | `HITL-plugin/src/main.cpp:61-67` |
| reply longer than 424 bytes is silently dropped | `HITL-plugin/src/main.cpp:71-74`; `src/msp.h:146-188` |
| `FIF_IS_AIRPLANE` (0x80) clear disconnects with "UNSUPPORTED AIRCRAFT TYPE" | `HITL-plugin/src/main.cpp:77-83` |
| control scale is -500..500; pitch and yaw are negated before X-Plane | `HITL-plugin/src/simData.cpp:160-166` |
| angles on the wire are deci-degrees: 1 deg = 10, roll/pitch ±1800, yaw 0..3600 | `HITL-plugin/src/simData.cpp:318-321` |
| accel is 1 g = 1000; gyro is dps × 16 | `HITL-plugin/src/simData.cpp:325-341` |
| OSD drawn only when `signature == 255` and rows != 0 | `HITL-plugin/src/osd.cpp:425-465` |
| default attitude source is the injected angle | `HITL-plugin/src/simData.cpp:86,556` |
| only flags=0 frame is the disconnect frame, and it carries version=1 | `HITL-plugin/src/simData.cpp:459-464` |
| no RC is injected by the plugin | `HITL-plugin/src/msp.h:103-141` |

Resolved facts that remove former open questions:

| Fact | Value | Evidence |
|---|---|---|
| axis sign | internal flight pitch is iNav **nose-down positive**; raw `quatToEuler()` remains nose-up; roll + = right wing down, yaw + = clockwise from above | `docs/fc/02-coordinate-and-units.md` §2.1; iNav `flight/imu.c:555-568` |
| plugin iNav-facing sign | plugin truth pitch is positive nose-down (`data.pitch = -theta * 10`), gyro y/z are negated, and control pitch/yaw are negated again before X-Plane | `HITL-plugin/src/simData.cpp:160-166,318-320,335-337` |
| gyro wire → raw counts | `raw = wire * 32768 / (2000 * 16) = wire * 1.024`, because `controlGyroToQ16` treats raw as Q15 over 2000 dps | `main/control/control.c:115-118`; `main/sensors/calibration.h:8-12` |
| OSD canvas sizes | PAL 30×16; plugin internal max 60×22 | `HITL-plugin/src/osd.h:13-14,29-33` |
| OSD character code | 0..511; font atlas is 16 columns; digits and letters are ASCII ('0'..'9', 'A'..'Z') | `HITL-plugin/src/fontanalog.cpp:90-104`; `tools/reference/inav/src/main/io/osd.c:740`; `tools/reference/inav/src/main/io/osd_utils.c:90` |
| OSD special symbols | `osd_symbols.h` codes, e.g. blank 0x20, degree 0x0B | `tools/reference/inav/src/main/drivers/osd_symbols.h:36,124` |
| OSD framing | each reply carries one RLE run of at most ~85 bytes; a static cursor advances across replies | `tools/reference/inav/src/main/fc/fc_msp.c:3697-3830` |
| USB RX overflow | the IDF ring drops new bytes when full; the visible symptom is a truncated frame and a CRC failure | `tools/reference/esp-idf/components/esp_driver_usb_serial_jtag/src/usb_serial_jtag.c:147-151` |
| ROM log port on C6 | `ESP_ROM_USB_SERIAL_DEVICE_NUM = 3`, and `CONFIG_ESP_CONSOLE_ROM_SERIAL_PORT_NUM = 3`, so `esp_rom_printf` shares USB with MSP | `tools/reference/esp-idf/components/esp_rom/esp32c6/esp_rom_caps.h:13`; `sdkconfig:1338` |

## 1. Purpose

Make this firmware a valid target for the ready-made X-Plane HITL plugin, so a
bench session can exercise:

1. attitude control: the plugin feeds airframe state, the FC runs its own
   mode/PID path, and the plugin drives the X-Plane model with the returned
   control values;
2. PID work: gains can be changed and take effect without rebooting the FC;
3. OSD (stage 2, optional): the plugin draws an FC canvas inside X-Plane.

Stage 1 is items 1 and 2. Item 3 is a separate stage with its own dependency
(character table) and is not a gate for items 1 and 2.

## 2. Responsibilities

In scope:

- accept `MSP_SIMULATOR` over the existing MSP/CLI console channel;
- hold the session state and leave every path unchanged while it is clear;
- inject attitude truth from the request and inject the angular rate from the
  same request, because the control loop reads the gyro directly;
- take ownership of the attitude snapshot while the session is active;
- build the iNav reply: four control values, the flags byte, one debug word and
  the estimated attitude, with a minimum of 21 bytes;
- suppress the physical PWM write while keeping the software pulse shadow;
- force and hold disarm through an O3-owned interface;
- mute the FC log output while the session is active, because the ROM console
  shares the USB channel with MSP;
- exit on timeout or on the plugin's disconnect frame;
- reload PID gains from the parameter table on demand;
- stage 2 only: keep an OSD canvas and emit one RLE segment per reply.

Out of scope:

- RC injection. The plugin does not send RC; a real receiver stays attached.
- Barometer and magnetometer injection. GPS is injected for the navigation
  health path; see §4.2a.
- full-sensor mode (`HITL_USE_IMU`). Stage 2; see §9.
- ADS-B, waypoint download, TCP/SITL transport.
- any change to `acceptance.yaml` or to the meaning of the `HIL` evidence type.
  HITL session records are integration notes, not ledger checkpoints (§8).
- persistent parameters. The session state is not stored, so
  `PARAM_TABLE_VERSION` is not bumped.

## 3. Interface

Headers: `main/hil/hil.h`, plus the extension hooks listed below in their owning
modules. Implementation: `main/hil/hil.c`.

```c
/* main/hil/hil.h */
bool hilActive(void);
void hilEnter(uint32_t nowMs);
void hilExit(void);
bool hilHandleSimulator(const mspPacket_t *request);
int  hilBuildReply(uint8_t *out, int outSize);
void hilTick(uint32_t nowMs);
void hilInject(const mspPacket_t *request, uint32_t nowMs);

/* main/attitude/attitude.h */
void attitudeHilTakeOver(bool active);
void attitudeHilSetTruth(int32_t rollCdeg, int32_t pitchCdeg,
                         int32_t yawCdeg, uint32_t nowMs);

/* main/sensors/sensor_bus.h */
void sensorBusHilSetImu(int16_t gxRaw, int16_t gyRaw, int16_t gzRaw,
                        uint32_t nowMs);

/* main/rc/rc_output.h */
void rcOutputHilSetActive(bool active);   /* O3 owns s_armed */

/* main/pwm/pwm_output.h */
void pwmOutputHilSuppress(bool active);   /* shadow still updates */

/* main/control/control.h */
void controlReloadGains(void);
void controlSetImuMaxAgeMs(uint32_t maxAgeMs);   /* default 20, HIL 30 */

/* main/control/mixer.h */
bool mixerGetAxes(const controlSetpoint_t *ctl, q15_t out[4]);

/* main/hal console extension (hw/hal_console.h + esp32c6/hal_console.c) */
int  halConsoleTryWrite(const uint8_t *data, int len);

/* main/fc_log.h */
void fcLogSetMuted(bool muted);

/* main/hil/hil.h, stage 2 only */
void hilOsdClear(void);
void hilOsdWrite(uint8_t row, uint8_t col, uint8_t code);
```

Rules:

- `hilHandleSimulator` and `hilInject` write HIL state and the injection
  surfaces only. They never write PWM and never touch parameters.
- The MSP command row declares `0x201F`, inbound, dynamic reply length.
- `msp_fc` remains the only dispatcher.
- `attitudeHilTakeOver(true)` makes `attitudeUpdate()` return before reading the
  sensor bus; `false` restores the hardware path exactly.
- `sensorBusHilSetImu` keeps the raw-count convention of `imuSample_t`; it does
  not apply calibration or the mount matrix, because the plugin already sends
  body-frame rates.
- `rcOutputHilSetActive(true)` sets `s_armed = false` and
  `s_rearmRequired = true` and makes the ARM state machine skip arming until it
  is cleared and a fresh low-to-high ARM edge arrives.
- `pwmOutputHilSuppress(true)` keeps updating the pulse shadow and skips only
  `halPwmSetPulseUs`.
- `mixerGetAxes` exposes the same normalization `mixerApply` uses, so the reply
  cannot drift from the mixer.

### 3.1 Numeric ranges

| Field | Type | Unit / range | Handling |
|---|---|---|---|
| `version` | u8 | 2 = live frame; 1 = plugin disconnect frame | 2 accepted; 1 + flags 0 exits; else ignored |
| `flags` | u8 | bit 0 `HITL_ENABLE` … bit 7 | bit 0 gates the session |
| `flags2` | u8 | bit 8..9 | ignored |
| `roll`, `pitch` | i16 | **deci-deg**, -1800..1800 | ×10 to the internal centideg |
| `yaw` | i16 | **deci-deg**, 0..3600 | ×10; 3600 normalizes to 0 |
| `accel_*` | i16 | 1 g = 1000 | stage 2 only |
| `gyro_*` | i16 | dps × 16 | `raw = wire * 32768 / (2000 * 16)` = ×1.024 |
| GPS block (offset 2) | 24 B: `fix u8, numSat u8, lat i32, lon i32, altCm i32, speedCms i16, courseDdeg i16, velNED[3] i16` | — | parsed and published through `gnssSolutionWriteHil()` / `gnssSolutionPublishHil()` when `FEATURE_GPS` and `HITL_HAS_NEW_GPS_DATA` are set; see §4.2a |
| `baro`, `mag_*`, `vbat`, `airspeed` | — | — | injected through `hilInjectBaro`/`hilInjectMag`/`hilInjectVbat`/`hilInjectAirspeed` |
| reply `roll`..`throttle` | i16 | -500..500 | clamped |
| reply `debugIndex` | u8 | low 3 bits rotate 0..7; 0x80 airplane, 0x40 armed, 0x20 OSD disabled, 0x10 OSD missing | 0x80 always set |
| reply `debugValue` | i32 | CUSTOM slot map over iNav `debug[8]`: 0 `STATE(AUTO_TUNE)`, 1..3 accepted Auto Tune samples r/p/y, 4..6 PIFF FF wire r/p/y, 7 `(outputMode << 8) \| bits` (bit 0 attitude valid, bit 1 IMU fresh, bit 2 failsafe, bit 3 rearm required) | diagnosis only |
| reply attitude | i16 ×3 | **deci-deg** | `snapshot × 10`, iNav scale |
| reply minimum | bytes | **21** | 8 + 1 + 4 + 6 + 2 (`255, 0`) |
| reply maximum | bytes | **424** hard cap; ~104 in practice | 19 + one RLE segment of ≤ 85 bytes |
| OSD canvas | cells | 30×16 (PAL) | plugin cap is 60×22 |
| OSD character | u8/u16 | 0..511, digits/letters are ASCII, specials per `osd_symbols.h` | 16-column atlas |
| request payload | bytes | 58 fixed | packed plugin struct |
| request frame | bytes | **67** | 8 header + 58 + CRC |
| console read batch | bytes | ≥ 128 per pump | one 67-byte frame per FPS tick |

## 4. Behaviour

### 4.1 Session lifecycle

- Boot: session clear; every path behaves as today.
- The plugin connects with `MSP_FC_VERSION`; P1 already answers three bytes.
- A live frame (version 2) with bit 0 set enters or refreshes the session.
- Exit paths:
  1. a version-1 frame with flags 0 (the plugin's disconnect frame), and
  2. `HIL_TIMEOUT_MS` (explicit disconnect) without a live frame.
  A version-2 frame with bit 0 clear does not occur in the plugin and is treated
  as an invalid frame, not as an exit.
- Initial entry calls `rcOutputHilSetActive(true)` before the first injection.
  An explicit disconnect calls it with false and forces disarm. A timeout exit
  does not call the hook, so a transient frame gap preserves the arm state; the
  next live frame resumes without driving the hook again. Exit is idempotent.

Preconditions before connecting the plugin: the default activation table binds
only ARM (`docs/fc/components/rc-modes.md:175-181`), so `rcModesDeriveOutputMode`
can never select STAB at power-on. An ANGLE slot must be configured first with
`MSP_SET_MODE_RANGE` (already implemented in P1) or the `aux` CLI command. This
must happen before the plugin takes the port, because the plugin owns the CDC
channel for the whole session (§4.9).

### 4.2 Request parsing

The payload is the packed 58-byte iNav order. Parsing is positional and
bounded. A short payload is ignored in full. A version other than 1 or 2 is
ignored in full and does not refresh the session.

### 4.2a HIL GPS block

After `version` and `flags`, the payload carries a 24-byte GPS block at offset
2. It is parsed and published only when `FEATURE_GPS` is enabled and
`HITL_HAS_NEW_GPS_DATA` (bit 4) is set; the fix is written through
`gnssSolutionWriteHil()` and published with `gnssSolutionPublishHil(false)`.
Without that flag the GNSS state is left untouched.

Source ownership: HIL is an alternate GNSS source, not a second writer to the
real driver buffer. Once a HIL GPS block is written, `gnssSolutionWriteDriver()`
and `gnssSolutionPublish()` are ignored for the rest of the session, so a HIL
position and a real no-fix/position cannot alternate. HIL entry, explicit
disconnect and `hilTick()` timeout call the weak `gnssSolutionHilReset()` hook.
If HIL actually owned the published solution, it invalidates that solution and
restores the real source; a HIL entry without a GPS sample leaves a live real
solution untouched. A HIL `fix == 0` frame publishes a complete zeroed no-fix
and never inherits the real lat/lon/velocity.

Field layout (little-endian, packed):

| Field | Type | Mapping |
|---|---|---|
| `fix` | u8 | `gnssFix_t.fixType`; `valid = fixType >= 2` |
| `numSat` | u8 | `satellites` |
| `lat` | i32 | `latE7` |
| `lon` | i32 | `lonE7` |
| `altCm` | i32 | `altMm = altCm * 10`, clamped to `int32` |
| `speedCms` | i16 | `speedCms` |
| `courseDdeg` | i16 | `courseCdeg = courseDdeg * 10`, normalized to 0..35999 |
| `velNED[3]` | i16 ×3 | `velNE_cms[0]`, `velNE_cms[1]`, `velD_cms`; `validVelNE = validVelD = valid` |

`hdop` is 100 when `fix` is non-zero and 9999 when `fix == 0`.

`HITL_GPS_TIMEOUT` (extended bit 8) is not new GPS data: it never triggers an
injection by itself. A frame without `HITL_HAS_NEW_GPS_DATA` therefore does not
publish a new fix; only the normal `gnssGetFix()` age window can invalidate the
previous one.

The injected fix reaches `navigationPositionEstimateIsHealthy()` and therefore
the pre-arm navigation gate, so an RTH/waypoint arming precondition can be
satisfied from the HIL GPS block.

Evidence for this path is host tests plus one synthetic board check: a
`MSP_SIMULATOR` v2 frame with `HITL_HAS_NEW_GPS_DATA` sent to `/dev/ttyACM0`
made `MSP_RAW_GPS` return `fix=3`, `satellites=11` and the injected
latitude/longitude, confirming the parse ->
`gnssSolutionWriteHil()`/`gnssSolutionPublishHil()` -> `gnssGetFix()` path on
the board. A >1 h X-Plane 12 HIL session on 2026-11-08 then confirmed
the live path: HIL navigation health no longer blocked, launch assist and RTH
worked, the attitude loop stayed normal, and the run had no false HIL timeout.
Real GNSS hardware and real flight are still pending.

### 4.3 Injection

Two surfaces, one request:

1. attitude truth: `roll/pitch/yaw` (deci-deg) → centideg →
   `hilInjectAttitudeTruth()`; this is the angle the plugin asserts, so Mahony
   is not run. The plugin and the internal snapshot both use iNav signs, so the
   pitch is stored **directly** (iNav nose-down positive). `publishTruthSnapshot()`
   rebuilds the project quaternion with `quatFromEuler(-truthPitch)` because the
   quaternion helper keeps the project nose-up Euler convention;
2. angular rate: `gyro_x/y/z` (dps × 16) → raw counts →
   `sensorBusHilSetImu`. The exact conversion follows the control stack:
   `controlGyroToQ16` treats a raw count as Q15 over 2000 dps
   (`main/control/control.c:115-118`), so
   `raw = wire * 32768 / (2000 * 16)` = `wire * 1.024`;
   the control loop's rate feedback reads this value. The plugin negates gyro y
   (pitch-up) and gyro z (yaw-clockwise) for iNav, so the parser negates
   `hitlGyroToLsb()` for those two axes back to the unchanged project frame;
   gyro x is unchanged;
3. accelerometer (only when `HITL_USE_IMU` is set): iNav HIL accel Y is
   right-negative (`simData.cpp:325-337`) while the project Mahony frame is
   right-positive, so the parser negates only `ay`. Accel X forward and Z up
   match the project frame (`fc_msp.c:4040-4043`).

The rate is required, not optional: `controlRunAttitudeLoop` reads
`sensorBusGetImu()` and returns without a valid, fresh sample
(`main/control/control.c:265-268`). Stage 1 without the rate injection cannot
reach a working STAB loop.

### 4.4 Snapshot ownership

While the session is active:

- `attitudeUpdate()` returns immediately and does not overwrite the snapshot;
- `s_q`, `s_seq` and `s_lastGoodMs` are written only by
  `attitudeHilSetTruth`;
- `prepareSample()` and the mount matrix are not applied to the injected Euler
  values. The plugin sends body-frame truth already; applying the mount twice
  would invert axes.

On exit the hardware path resumes with the next real sample. The first
`attitudeUpdate()` after HIL -> hardware resets the quaternion to identity,
clears the sample timestamps, calls `mahonyReset()`, refreshes IMU presence and
publishes an invalid snapshot, so the HIL truth quaternion never enters the
hardware Mahony integration.

While the session is active every consumer of the snapshot reports the injected
attitude: `MSP_ATTITUDE`, the CRSF telemetry path and the navigation service all
read the same snapshot. This is intended for a simulated session and must be
stated in the record; it is one more reason such a record is not hardware
evidence.

### 4.5 Freshness

Hardware thresholds are unchanged. HITL uses `HIL_ATTITUDE_MAX_AGE_MS = 30` and
`HIL_IMU_MAX_AGE_MS = 30`, because the plugin frame period is 10..25 ms and
X-Plane can drop to 40 FPS. Entry calls `controlSetImuMaxAgeMs(30)`; exit
restores 20. The hardware default is never changed at build time.

If X-Plane pauses, the plugin stops sending. After explicit disconnect the session exits,
the injected samples are dropped, and the arm state is left untouched. A
transient USB/console stall therefore does not disarm an in-air aircraft. When
frames resume the session re-enters without driving the O3 disarm hook, so the
armed state survives the gap. An explicit plugin disconnect still forces
disarm and sets the rearm latch, so a new session requires a low-to-high ARM
edge.

### 4.6 Reply

Built in the iNav order:

1. four `int16` control values from `mixerGetAxes`: MANUAL uses the RC axes,
   STAB/NAV the normalized angle/rate fields; ×500, clamped to -500..500;
   throttle is -500 while disarmed;
2. one `u8`: `debugIndex & 7` rotating 0..7, plus 0x80 (airplane, always), 0x40
   (armed), 0x20 (OSD disabled), 0x10 (OSD canvas missing);
3. one `int32` debug value from the rotating slot: 0 `STATE(AUTO_TUNE)`,
   1..3 accepted Auto Tune samples r/p/y, 4..6 PIFF FF wire r/p/y, 7 the
   CUSTOM status word `(outputMode << 8) | bits` (bit 0 attitude valid, bit 1
   IMU fresh, bit 2 failsafe, bit 3 rearm required).  iNav fills `debug[]` from
   `debug_mode`; this slot map is a declared CUSTOM diagnosis, using the same
   transport so the plugin's `debug[8]` graph shows it without a CLI session;
4. three `int16` estimated attitude values in deci-degrees from the snapshot;
5. OSD segment: stage 1 writes `255, 0` (2 bytes, draws nothing).

Minimum 21 bytes. A buffer smaller than the reply is an error, not a truncated
frame. A reply larger than 424 bytes is never built; the canvas size must keep
it below that limit.

Sign convention: the plugin's truth input speaks iNav. Its truth pitch is
positive nose-down, its gyro y/z are negated, and its control pitch/yaw are
negated before X-Plane (`HITL-plugin/src/simData.cpp:160-166,318-320,335-337`).
The FC internal flight pitch is now iNav nose-down too
(`docs/fc/02-coordinate-and-units.md` §2.1), so:

- HIL **truth pitch** and HIL **control pitch** (`INPUT_STABILIZED_PITCH`) are
  both direct iNav, with no boundary inversion. MSP/OSD/CRSF export the same
  snapshot directly;
- HIL **accel Y** is negated from iNav right-negative to the project
  right-positive Mahony frame; accel X and Z are unchanged;
- HIL **gyro Y/Z** are negated from iNav pitch-up/clockwise-negative back to the
  project positive frame; gyro X is unchanged;
- the raw quaternion helper still keeps the project nose-up Euler sign; only
  `publishSnapshot()` and the HIL truth quaternion rebuild convert it.

HIL bypasses the servo mixer and PWM: the reply reads
`INPUT_STABILIZED_PITCH` directly, so setting `servoParams[].rate = -100`
cannot reverse the HIL elevator. That observation is recorded in `OPEN-036`.

`USER_FACT`: before the migration, engaging RTH in X-Plane HIL commanded
nose-down instead of climbing. The plugin's nose-up truth was stored as internal
nose-down, producing positive feedback. A first fix converted the HIL truth
pitch but also inverted the control reply; `USER_FACT` then showed the manual
elevator reversed. With the A2 migration the control reply is direct iNav and
the manual elevator direction is correct. Both facts are recorded as
`OPEN-036` in `docs/fc/fix-list.md`.

During failsafe O3 emits MANUAL passthrough with `ctl = NULL`
(`main/rc/rc_output.c:261-264`); the reply therefore carries the RC axes and the
armed bit is clear. The record must state that in this state the X-Plane model is
driven by the RC link, not by the FC's control loop.

### 4.7 Output suppression and disarm

`rc_output` keeps computing the mixer result and calls
`pwmOutputSetChannelUs` as before. That function always updates `s_pulseUs` and
skips `halPwmSetPulseUs` while suppression is active. This covers the normal
path and both failsafe writes (`main/rc/rc_output.c:213-220`).

`rcOutputHilSetActive(true)` forces disarm inside O3's single state machine and
sets the rearm latch. An explicit disconnect calls it with false and forces
disarm. A timeout exit and the following resume do not call the hook, so a
short frame gap cannot disarm the aircraft. HIL never writes `s_armed`.

### 4.8 PID gains reload

`controlReloadGains()` re-reads `pid_<axis>_p/i/d/ff`, the angle gain and the
rate/angle limits without resetting the integrators. It is called after a CLI
`set` of a `pid_*` or `angle_*` name, using the same hook style as the existing
`mix_` reload.

A "session" for SIM-4 means one firmware run, not one plugin connection. The
plugin owns the USB port while connected, so the sequence is: disconnect the
plugin, change the gains, reconnect. The gains stay loaded because the FC did
not reboot.

### 4.9 Channel ownership

The plugin holds the USB serial port for the whole session. CLI and Configurator
cannot share it. No firmware change is required; it is a property of a single
CDC port.

### 4.10 Non-blocking reply write

The MSP pump runs in the 100 Hz `serial` task, not in the control slot. The
console HAL write blocks up to 5 ms when the USB FIFO is full
(`esp32c6/hal_console.c:33`), which would stretch the 10 ms serial tick. The
reply uses `halConsoleTryWrite`: it writes
what fits, and an incomplete frame is dropped whole and counted. The pump never
waits.

### 4.11 Log muting

On the C6 the ROM console device is USB (`ESP_ROM_USB_SERIAL_DEVICE_NUM = 3`,
`CONFIG_ESP_CONSOLE_ROM_SERIAL_PORT_NUM = 3`), so `fcLogPrintf` writes into the
same byte stream the plugin uses. A log line inside an MSP frame corrupts it.

Entry calls `fcLogSetMuted(true)`; exit restores the previous state. The HIL
diagnostic channel is the reply's `debugValue` status word, not the log. The
mute covers the hardware I2C driver messages as well; they can occur while the
session is active even though the sensor path is not used.  The diagnostic
channel is the rotating `debug[8]` reply slot, not the log and not the CLI
(entering CLI is an exclusive session and drops the MSP stream).

### 4.12 OSD segment (stage 2)

The canvas is 30×16 PAL cells, codes 0..511. Digits and letters use ASCII; the
remaining symbols use the codes in
`tools/reference/inav/src/main/drivers/osd_symbols.h` (blank 0x20, degree 0x0B).

A reply carries one run, not a whole screen. Starting at the saved cursor, scan
rows and encode runs with the iNav grammar: `255` marker, `0` command with
count/flags, literal bytes, run length ≤ 63, and stop after 80 encoded bytes.
Advance the cursor across rows and wrap at the bottom. A full screen is covered
over several replies, exactly as iNav does.

With no canvas content the segment is `255, 0`, which the plugin accepts and
draws as nothing.

## 5. Error handling

| Condition | Behaviour |
|---|---|
| payload shorter than 58 bytes | ignore the request; no state change |
| `version` not 1 or 2 | ignore the request; no reply |
| version 1 with flags 0 | exit the session |
| version 2 with bit 0 clear | ignore as invalid; the session stays until timeout |
| unknown MSP command | unchanged P1 behaviour: no reply |
| CRC failure | discarded by the MSP layer before dispatch |
| entry while already active | idempotent; refresh the timestamp only |
| exit while disarmed | idempotent |
| timeout while armed | drop injected samples; keep the arm state; do not drive the O3 disarm hook |
| explicit disconnect while armed | disarm through O3, set the rearm latch |
| frames resume after timeout | re-enter without driving the O3 disarm hook; the arm state is preserved |
| `out`/`request` NULL | return false/0; never dereference |
| reply buffer smaller than the payload | return 0; send nothing |
| reply would exceed 424 bytes | return 0; send nothing |
| USB FIFO full | drop the frame whole, count it, do not block |
| injected attitude older than 30 ms | snapshot invalid; O5 falls back per its existing path |
| injected IMU older than 30 ms | `controlRunAttitudeLoop` returns; no zero-rate PID |
| control value outside -500..500 | clamp, never overflow the int16 cast |
| `mixerGetAxes` receives NULL | fill zeros and return false |
| missing snapshot during entry | enter succeeds; valid stays false until the first injection |
| USB RX ring overflow | IDF drops the new bytes; the frame fails CRC and is discarded, counted as a link error |
| log line emitted during the session | prevented by the mute; if one slips through, the frame is rejected by CRC and the request is retried by the plugin |
| OSD run would exceed 80 encoded bytes | stop the run, advance the cursor, continue next reply |

## 6. Resource budget

| Item | Budget | Basis |
|---|---|---|
| RAM, session state | < 64 B | flags, timestamps, last sample |
| RAM, reply buffer | reuse `MSP_PORT_OUTBUF_SIZE` (512 B) | already allocated by P1 |
| Flash, stage 1 | < 2.5 KB | parser, reply builder, hooks |
| Flash, stage 2 OSD | < 4 KB plus a rows×cols canvas (≤ 480 B) | RLE encoder |
| CPU per request | < 100 us at 100 Hz | positional parse, no allocation |
| Console read batch | ≥ 128 B per pump | 67-byte request at 60..100 FPS |
| RX ring | IDF drops new bytes when full (256 B ring) | visible as CRC failure, counted |
| Reply size | 21..104 B typical, 424 B hard cap | one OSD run per reply |
| Reply write | zero wait | `halConsoleTryWrite`; incomplete frame dropped |
| Timing | no new periodic task | runs inside the existing console pump |

The console batch is part of this component: 32 B per 10 ms is 3.2 KB/s, below
the 4.0 KB/s a 60 FPS link needs.

## 7. Tests

Unit tests (`test/spec/test_hil.c`) use hand-built frames defined in the test
itself, not an external capture. The frame layout is fully specified in §3.1, so
the test constructs the 67 bytes and asserts each field.

- parse a 67-byte frame and assert every field, including deci-degree scaling;
- parse a frame with `version = 3` and assert it is ignored;
- parse a version-1, flags-0 frame and assert the session exits;
- parse a frame shorter than 58 bytes and assert it is ignored;
- assert the HIL GPS block is parsed and published through
  `gnssSolutionWriteHil()` / `gnssSolutionPublishHil()` only when `FEATURE_GPS`
  and `HITL_HAS_NEW_GPS_DATA` are set, and that a frame without the flag
  leaves the GNSS state untouched;
- reject a bad CRC at the MSP layer and assert no dispatch;
- assert `hilActive()` is false at boot and true only after `HITL_ENABLE`;
- assert timeout exit at 501 ms and no exit at 499 ms;
- assert a timeout exit does not call `rcOutputHilSetActive(false)`;
- assert re-entry after timeout preserves the armed state and does not call the
  disarm hook again;
- assert an explicit disconnect still disarms and sets the rearm latch;
- assert HIL -> hardware `attitudeUpdate()` clears the truth quaternion and
  Mahony state before a fresh hardware sample produces a level attitude;
- build a reply and assert it is at least 21 bytes and at most 424;
- assert the four control values are clamped at both ends;
- assert the flags byte for armed and OSD-disabled combinations and that 0x80 is
  always set;
- assert `debugIndex` rotates 0..7 across eight consecutive replies;
- assert slot 7 reports the current output mode and the attitude/failsafe bits,
  so a silent STAB-to-MANUAL fallback is observable;
- assert slot 0 reports `STATE(AUTO_TUNE)` and slots 1..6 the accepted sample
  counts and PIFF FF wire values;
- assert the reply carries the RC axes and a clear armed bit during failsafe;
- assert `NULL` request and `NULL` output are rejected without a crash;
- assert a 20-byte buffer is rejected rather than truncated;
- assert zero-length payload is invalid and leaves the state unchanged;
- assert the reply attitude equals the snapshot in deci-degrees;
- assert `attitudeUpdate()` does not overwrite the snapshot while HIL is active;
- assert `sensorBusHilSetImu` values reach `controlRunAttitudeLoop` as rate
  feedback;
- assert `pwmOutputSetChannelUs` updates the shadow but skips the HAL while
  suppression is active;
- reload gains and assert a changed `pid_roll_p` is visible and the integrator
  is preserved;
- assert `halConsoleTryWrite` drops a full FIFO frame without blocking;
- assert a gyro wire value of 160 becomes a raw count of 164 (×1.024) and the
  control loop reads 160 dps back;
- assert an injected roll of +100 (wire, deci-deg) produces a positive reply
  roll;
- assert `fcLogSetMuted(true)` prevents any `fcLogPrintf` byte from reaching the
  console HAL;
- stage 2: assert two consecutive replies cover a full 30×16 canvas, each reply
  carries at most one 80-byte run, and the total stays below 104 bytes;
- assert a frame truncated by a simulated ring overflow is rejected by CRC and
  does not enter the session.

Contract tests:

- replay a fixed 67-byte request and compare the reply byte-for-byte;
- assert `mixerGetAxes` matches the axes `mixerApply` uses for the same setpoint.

Bench:

- connect the real plugin and confirm the link stays up for 10 minutes;
- toggle ARM and assert throttle is -500 while disarmed;
- verify the recorded sign convention on the plugin's "Attitude, output" graph;
- change a PID between connections and assert the response changes without a
  reboot.

## 8. Acceptance evidence

HITL produces **integration session records**, not ledger checkpoints.
`docs/fc/03-interface-and-acceptance.md:82` defines `HIL` as a bench capture;
a simulated flight is not a capture of the physical sensor path. These records
must not close `V1-1b`, `V1-1c`, `V1-2b`, `V4-4b` or any hardware-half item,
and they are not counted by `tools/progress.sh`.

`acceptance.yaml` is not modified in this stage. If SIM evidence is to become a
ledger type later, that is a separate schema change with its own review.

A record lives under `docs/fc/evidence/integration/` and contains:

- plugin commit and X-Plane version; firmware commit;
- the session transcript: connect, enter, timeout/exit times, dropped replies;
- the returned control values or the plugin graphs;
- the PID values before and after a reload, with the observed change;
- the sign table measured on the bench.

Record items (not ledger ids):

- `R1`: STAB is active and the returned control values respond to an injected
  attitude step with the recorded signs;
- `R2`: ARM gates throttle in the reply (disarmed = -500);
- `R3`: the reply is ≥ 21 bytes, ≤ 424 bytes, and the link stays up;
- `R4`: a PID change is visible after reconnect without a reboot;
- `R5` (stage 2): the plugin draws OSD characters from the FC canvas.

## 9. Open questions

| # | Question | Impact | Default |
|---|---|---|---|
| 1 | full mode (`HITL_USE_IMU`) uses acc/gyro for the attitude itself; the injection layer and the mount matrix interaction are not defined. | A wrong layer bypasses calibration and mounting. | Stage 2 only; keep the injected truth angle in stage 1. |

Resolved during this revision and no longer open:

- the 14-byte lower bound (the real minimum is 21 bytes);
- the `FIF_IS_AIRPLANE` flag (0x80 is a hard connection condition);
- the axis sign (internal flight pitch, HIL truth and HIL control reply are iNav nose-down; the raw quaternion helper stays nose-up; HIL accel Y and gyro Y/Z negate at the parser to the unchanged project sensor frame);
- the OSD canvas bound and reply cap (one ≤ 85-byte run per reply, 424 hard cap);
- the OSD code source (`osd_symbols.h` plus ASCII; table generated in H7d);
- the gyro unit conversion (`×1.024`);
- the log/USB collision (mute for the session);
- the O5 document drift (tracked as a prerequisite in §11).

## 10. Generation segments

One session implements the component; the rows below are review checkpoints
inside that session, in order. They are not separate subagent sessions.

| Segment | Content | Gate |
|---|---|---|
| H7a | state machine, request parser, timeout/exit, console batch, non-blocking reply write | unit tests green; inactive path unchanged |
| H7b | attitude takeover, injected truth, injected gyro, HIL freshness windows | STAB reaches a working rate loop without a hardware IMU |
| H7c | reply builder via `mixerGetAxes`, flags, debug index, control clamping | reply 21..424 bytes; link stays up for 10 minutes |
| H7d (stage 2) | memory canvas, iNav character table, RLE | plugin draws OSD |
| H7e | `controlReloadGains` and the CLI hook | gain change visible after reconnect without a reboot |

## 11. Prerequisite contract updates

The H7 interface extends modules whose component documents are normative
(`docs/fc/components/README.md:96`). H7 must not be implemented until each row
below is added to the owning document; otherwise the implementation would
violate the published contract.

| Owner document | Addition required |
|---|---|
| `docs/fc/components/p1-msp-fc.md` | §3 command table: `MSP_SIMULATOR` (0x201F), inbound, dynamic reply. §2 note that the handler is still a dispatch, not a control path. |
| `docs/fc/components/p2-console-router.md` | §3: ≥128-byte read batch; `halConsoleTryWrite` reply path; a partial frame is dropped, never truncated. |
| `docs/fc/components/m4-attitude-service.md` | §3: `attitudeHilTakeOver(bool)`, `attitudeHilSetTruth(...)`; while taken over, `attitudeUpdate()` is a no-op and the snapshot sequence is owned by H7. |
| `docs/fc/components/s4-sensor-bus.md` | §3: `sensorBusHilSetImu(...)`; raw-count convention; no calibration or mount application. |
| `docs/fc/components/o2-mixer.md` | §3: `mixerGetAxes(...)`, defined as the same normalization `mixerApply` uses. |
| `docs/fc/components/o3-output-layer.md` | §3: `rcOutputHilSetActive(bool)`; correct §4: STAB/NAV with an invalid setpoint falls back to MANUAL passthrough, not failsafe (matches `main/rc/rc_output.c:261-264`). |
| `docs/fc/components/o5-control-service.md` | §3: `controlReloadGains(void)`, `controlSetImuMaxAgeMs(uint32_t)`; reconcile the signature and setpoint fields with `main/control/control.h`. |
| `main/fc_log.h` (no component doc) | `fcLogSetMuted(bool)`; record the ROM console/USB collision in the owning doc or in `docs/fc/03-interface-and-acceptance.md` §4. |
| `main/pwm/pwm_output.c` (no component doc) | `pwmOutputHilSuppress(bool)` belongs to the output layer's PWM writer; add it to the O3 §3 boundary note. |
