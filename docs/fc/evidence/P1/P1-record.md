# P1 / 1

Input revision: `docs/fc/components/p1-msp-fc.md` (status: draft, doc date 2026-10-22)
Produced:
- `main/protocol/msp/msp_fc.h`
- `main/protocol/msp/msp_fc.c`
- `test/spec/test_msp_fc.c`
- `test/CMakeLists.txt` (added `test_msp_fc` target and ctest entry)

Build: `cmake -S test -B test/build && cmake --build test/build -j` -> exit 0
Tests: `cd test/build && ctest --output-on-failure` -> 10/10 passed, 0 failed
(`test_msp_fc`: 15 Unity tests, 0 failures)

Deviations:
- Added MSP_FC_VERSION (3), MSP_BOARD_INFO (4), MSP_BUILD_INFO (5) as required by
  the iNav Configurator; payloads: {0,1,0}; "GY87" + uint16 hw rev 1 (LE);
  "Oct 22 2026" + "15:00:00" + "local01".
- `MSP_ATTITUDE` and `MSP_RAW_IMU` read weak hooks `mspFcSnapshotAttitude` and
  `mspFcSnapshotImu`, declared in `msp_fc.h` with weak defaults returning false
  in `msp_fc.c`. Invalid/absent attitude snapshots replay the last accepted
  centidegree values (zeros before the first valid snapshot).
- `imuSample_t` has no magnetometer fields, so MSP_RAW_IMU mx/my/mz are always 0.
- MSP_STATUS flightModeFlags is 0; the document's open question about exposing
  ARM state is not implemented (no consumer yet).
- `msp_fc.c/.h` are not yet referenced by `main/CMakeLists.txt` (forbidden by
  the task); firmware linkage is pending an integration change.

Next: component complete

Open questions:
- Whether MSP_STATUS should carry an ARM/failsafe mode flag (document §9 #2);
  deferred until the control layer exists.

## Extension — sensor-free manual path (2026-10-23)

Input revision: `docs/fc/components/p1-msp-fc.md` (unchanged) plus the
sensor-free manual-path extension request.

Commands added to `main/protocol/msp/msp_fc.c/.h`:

| Command | Value | Payload bytes | Layout |
|---|---|---|---|
| `MSP_STATUS` | 101 | 11 | cycleTime u16, i2cErrors u16, sensorMask u16, flightModeFlags u32, profile u8 |
| `MSP_RAW_IMU` | 102 | 18 | accx..accz, gyrx..gyrz (Q15 int16), magx..magz = 0 |
| `MSP_SERVO` | 103 | 2 * outputCount | one uint16 pulse per output (FC_GY87: 5) |
| `MSP_RC` | 105 | 33 | 16 uint16 channels (1000..2000 us, 0 absent), RSSI u8 |
| `MSP_ANALOG` | 110 | 6 | vbat u8 (0.1 V), mAh u16, rssi u8, amps u16 (0.01 A) |

Weak hooks added in `msp_fc.h` with zero-returning defaults in `msp_fc.c`:
`mspFcSnapshotRc`, `mspFcSnapshotServo`, `mspFcSnapshotStatusFlags`,
`mspFcSnapshotAnalog`. `fc_main.c` provides the RC (fresh bridge frame,
16 channels), servo (live PWM shadow), status (ARM + STAB/NAV mode bits) and
IMU/attitude hooks. Analog has no FC_GY87 source, so the weak default reports
zeros. Missing or stale sources report zero/neutral values.

Support change: `main/pwm/pwm_output.c/.h` now keeps the last commanded pulse
per channel and exports `pwmOutputGetPulses()` for the servo snapshot. No PWM
behaviour changed.

Build: `cmake -S test -B test/build && cmake --build test/build -j` -> exit 0
Tests: `cd test/build && ctest --output-on-failure` -> 44/44 passed
(`test_msp_fc`: 26 Unity tests, 0 failures; new cases cover exact lengths and
byte order, absent/zero sources, RC clamp, servo count 5 and count clamping,
status flags and analog clamp)
FC build: `idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build` -> exit 0
(`sensor_converter.bin` 0x50850 bytes)

Deviations:
- `MSP_ANALOG` follows the MultiWii/iNav 6-byte vbat/mAh/rssi/amps layout.
- `MSP_STATUS` exposes ARM as bit 0, STAB as ANGLE (bit 1) and NAV as NAV RTH
  (bit 14); sensor mask claims the IMU only when the IMU snapshot is valid.
- `MSP_SERVO` reply length follows the live output count, clamped to
  `MSP_FC_MAX_SERVO_CHANNELS` (12).

Next: component complete for the P1 extension
Open questions: none.

## Extension — Configurator read-only commands (2026-10-23)

Commands added to `main/protocol/msp/msp_fc.c/.h`; no `fc_main.c`, config,
CLI or CMake change.

| Command | Value | Payload bytes | Layout |
|---|---|---|---|
| `MSP_MIXER` | 42 | 1 | mixer type u8, 24 = legacy `MIXER_CUSTOM_AIRPLANE` (fixed-wing custom mixer) |
| `MSP_MOTOR` | 104 | 16 | 8 x uint16 LE motor outputs; absent motors stay zero |
| `MSP_BOXNAMES` | 117 | 25 | `"ARM;ANGLE;NAV RTH;NAV WP;"` (semicolon-separated names and trailing suffix, as Configurator parses) |
| `MSP_BOXIDS` | 119 | 4 | one permanent id per box in BOXNAMES order: 0, 1, 10, 28 |
| `MSP_UID` | 160 | 12 | 3 x uint32 LE; all zero when no source |

Box names and permanent ids follow the iNav table (`fc_msp_box.c`): `ARM` 0,
`ANGLE` 1, `NAV RTH` 10, `NAV WP` 28. The FC exposes both NAV modes
(`main/nav/nav.c`), so both boxes are reported; unsupported boxes such as
`HORIZON`, `NAV POSHOLD` and `NAV ALTHOLD` are absent.

Weak hooks added in `msp_fc.h` with zero-returning defaults in `msp_fc.c`:
`mspFcSnapshotUid` (false -> 12 zero bytes) and `mspFcSnapshotMotors`
(count 0 -> 16 zero bytes). FC_GY87 has no motor outputs, so `MSP_MOTOR` is
sixteen zero bytes and `MSP_UID` is twelve zero bytes.

Note: iNav 7.1.0-RC1 defines `MSP_BOXNAMES` as 116 and `MSP_PIDNAMES` as 117. The
task specified 117 for `MSP_BOXNAMES`; this implementation follows the task
number and leaves `MSP_PIDNAMES` unimplemented.

Build: `cmake -S test -B test/build && cmake --build test/build -j` -> exit 0
Tests: `cd test/build && ctest --output-on-failure` -> 49/49 passed
(`test_msp_fc`: 36 Unity tests, 0 failures; 10 new cases cover exact UID,
motor, mixer, BOXNAMES and BOXIDS lengths and byte order, absent sources,
count clamping, unknown-box absence and BOXNAMES/BOXIDS order consistency)
FC build: `idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build` -> exit 0
(`sensor_converter.bin` 0x51740 bytes)

Deviation: `MSP_BOXNAMES` payload uses `;` separators with a trailing `;`,
matching the iNav serializer, rather than NUL separators.

Next: component complete for this extension
Open questions: which command number Configurator builds use for BOXNAMES
(116 in iNav 7.1.0-RC1 versus the 117 requested here).
