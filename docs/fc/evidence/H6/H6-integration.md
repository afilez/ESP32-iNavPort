# H6 / Onboard WS2812 Status LED Integration

Input: H6 component record `docs/fc/evidence/H6/H6-record.md` (state -> colour
driver already written, not built). Integration brief: register the driver,
add C1 parameters, drive it from FC state, cover it with host tests.

Work copy: `/home/felix/Downloads/sensor_converter/.work/r2-h6`.
No git command was run. `docs/fc/TASKS.md` was not edited.

## Produced / edited

| File | Change |
|---|---|
| `main/CMakeLists.txt` | add `led/status_led.c`; add `esp_driver_rmt` to `REQUIRES` |
| `test/CMakeLists.txt` | add `main/led` include dir; add `test_status_led`; link `status_led.c` + `mock_ws2812.c` into `sil_core` |
| `main/config/param_defaults.c` | add `led_enable`, `led_brightness` |
| `main/config/param.c` | table version 6 -> 7 |
| `main/fc_main.c` | LED init after parameter load; 100 Hz state service |
| `test/spec/mocks/mock_ws2812.c/.h` | new HAL mock used by the status LED test and SIL |
| `test/spec/test_status_led.c` | use the shared mock instead of local HAL definitions |
| `test/spec/test_param.c` | count 85 -> 87, version 6 -> 7, LED parameter test |
| `test/spec/test_param_defaults.c` | count 85 -> 87, LED default table test |
| `test/spec/test_port_config.c` | parameter count expression accounts for two LED entries |
| `docs/fc/evidence/H6/H6-integration.md` | this record |

`esp32c6/hal_ws2812.c` needs no CMake line: `file(GLOB_RECURSE
PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/esp32c6/*.c")` already adds it for every
ESP32-C6 target. It is not listed a second time. `driver` in ESP-IDF 5.5.6
already depends publicly on `esp_driver_rmt`; the explicit dependency is kept
so the RMT headers do not rely on that umbrella.

## Parameters

| Name | C1 type | Default | Range | Unit |
|---|---|---|---|---|
| `led_enable` | `PARAM_DEF_U8` | 1 | 0..1 | `-` |
| `led_brightness` | `PARAM_DEF_U8` | 64 | 0..255 | `-` |

C2 persists both automatically because it serialises every entry in table
order as one int32. `PARAM_TABLE_VERSION` is bumped to 7, so a blob written
with version 6 is rejected and replaced by compiled defaults; older blobs are
still accepted as a prefix of the current table.

The LED entries sit inside the existing `#ifndef PARAM_DEFAULTS_NO_MIXER`
block, matching the file's stated convention that later module additions share
that fixture guard. Production and `test_param`/`test_param_defaults` define
no such macro, so both parameters are present there.

## FC behaviour

- `fcStatusLedInit()` runs in `fcMain()` immediately after `paramInit()`,
  `storageInit()` and `storageLoad()`. It applies `led_enable` and
  `led_brightness` (clamped to 0..255 for safety), initialises the HAL, sets
  `STATUS_LED_BOOT` and writes one frame. A failed HAL init logs an error and
  leaves later updates as no-ops.
- `fcStatusLedService()` runs once per 100 Hz control slot after
  `controlProcess()`. Precedence: active calibration (GYRO/ACCEL/MAG) ->
  `CALIBRATING`; `FAILSAFE_STATE_FAILSAFE` -> `FAILSAFE`; `rcOutputIsArmed()`
  -> `ARMED`; otherwise `DISARMED`.
- No delay, wait loop or allocation is added to the control slot.
  `statusLedUpdate()` writes only when the scaled GRB value changes; the ESP32
  backend's transfer is bounded (nominal ~330 us, 10 ms timeout) and is
  documented as such in `hw/hal_ws2812.h`.

## Host verification

```bash
cd /home/felix/Downloads/sensor_converter/.work/r2-h6
cmake -S test -B test/build
cmake --build test/build -j
ctest --test-dir test/build --output-on-failure
```

Result: configure exit 0, build exit 0, `100% tests passed, 0 tests failed out
of 51`. This includes the SIL targets (`sil_core`, `sil_runner`,
`sil_self_test`), which compile `fc_main.c` and link `status_led.c` against
`mock_ws2812.c`.

| Target | Result |
|---|---|
| `test_status_led` | 11 passed, 0 failed |
| `test_param` | 17 passed, 0 failed |
| `test_param_defaults` | 8 passed, 0 failed |
| `test_console` (`PARAM_DEFAULTS_NO_MIXER`) | 53 passed, 0 failed |
| `test_port_config_*` (5 targets) | 21 passed each, 0 failed |

The first run after adding the parameter assertions failed as expected
(count 85 vs 87, version 6 vs 7, missing LED defaults) before the parameter
implementation was added; the final run above is after the implementation.

## Not verified

- The ESP-IDF application was **not built**. The brief forbids an IDF build in
  this copy, and this environment has no configured IDF project for the copy.
  Therefore `esp32c6/hal_ws2812.c`, the `main/CMakeLists.txt` registration and
  the `esp_driver_rmt` dependency are verified only by inspection and by the
  H6 component's previous standalone toolchain compile; they are not proven by
  a project link.
- No hardware observation of the LED: colour, brightness linearity, GPIO8
  strapping behaviour and the RMT waveform remain untested.
- `NO_FIX` and `ERROR` states are implemented in the driver and colour table
  but are not driven by `fc_main.c`; the brief only asked for BOOT, DISARMED,
  ARMED, FAILSAFE and CALIBRATING.
- The STM32F401 build has no WS2812 backend, so `status_led.c` is not linked
  there; this was outside the H6 scope.
