# H5 / HAL PWM

Input revision: `docs/fc/components/h5-hal-pwm.md` (draft),
`docs/crsf_pwm_target_design.md` §2.2, `main/target_config.h`,
`hw/platform.h`.

## Produced

- `hw/hal_pwm.h` (audited, unchanged; platform-free)
- `esp32c6/hal_pwm.c` (audited, unchanged; LEDC 0..5 + MCPWM 0..2)
- `test/spec/mocks/esp_idf_stub/esp_err.h`
- `test/spec/mocks/esp_idf_stub/driver/gpio.h`
- `test/spec/mocks/esp_idf_stub/driver/ledc.h`
- `test/spec/mocks/esp_idf_stub/driver/mcpwm_prelude.h`
- `test/spec/mocks/mock_pwm.h`
- `test/spec/mocks/mock_pwm.c`
- `test/spec/test_hal_pwm.c`
- `test/CMakeLists.txt` (`test_hal_pwm`)
- `docs/fc/evidence/H5/H5-record.md`

No production file changed. `main/CMakeLists.txt` already includes
`esp32c6/hal_pwm.c` through `file(GLOB_RECURSE PLATFORM_SOURCES
"${CMAKE_SOURCE_DIR}/esp32c6/*.c")`; the object file is present in
`build_fc` (`__idf_main.dir/__/esp32c6/hal_pwm.c.obj`).

## Interface

`hw/hal_pwm.h` matches §3 exactly:

```c
typedef struct {
    uint8_t channels;
    uint32_t frequencyHz;
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    const int8_t *pins;
} hal_pwm_config_t;

bool halPwmInit(const hal_pwm_config_t *cfg);
void halPwmSetPulseUs(uint8_t channel, uint16_t pulseUs);
void halPwmDeinit(void);
```

The header includes only `<stdbool.h>` and `<stdint.h>`; no `driver/*`
include is reachable from `hw/`.

## Behaviour

- Channels 0..5 are LEDC (50 Hz, 16-bit duty, low-speed mode).
- Channels 6..8 are MCPWM (1 MHz tick, 20 ms period, compare value equals
  pulse width in microseconds).
- `halPwmInit` clamps nothing; it rejects NULL config, NULL pins, zero
  channels, channels above `HAL_PWM_MAX_CHANNELS` (12), zero frequency,
  `minPulseUs > maxPulseUs`, and `maxPulseUs` above the frame period.
- `halPwmSetPulseUs` clamps to `[minPulseUs, maxPulseUs]`, never rejects.
  A channel at or above `channels`, a channel with pin `-1`, or any call
  after deinit is a no-op.
- `halPwmDeinit` stops LEDC channels, tears down MCPWM timers/operators/
  comparators/generators, and resets every configured pin.
- All state is static; there is no allocation after init.

## Pin map and FC_GY87 conflict check

The 9-output map from `docs/crsf_pwm_target_design.md` §2.2 is:

| PWM | GPIO | Peripheral |
|---|---|---|
| 0 | 0 | LEDC |
| 1 | 1 | LEDC |
| 2 | 2 | LEDC |
| 3 | 3 | LEDC |
| 4 | 5 | LEDC |
| 5 | 14 | LEDC |
| 6 | 18 | MCPWM |
| 7 | 19 | MCPWM |
| 8 | 20 | MCPWM |

The HAL does not hardcode pins; it copies `cfg->pins`. The 9-output targets
(`ESP32C6_LP_MSP_CRSF2_PWM`, `ESP32C6_LP_MSP_CRSF_IBUS_PWM`,
`ESP32C6_LP_MSP_IBUS2_PWM`) bind exactly this map in `target_config.h`.

**Conflict reported, not worked around:** target `FC_GY87` binds only five
PWM channels (`GPIO0,1,2,3,5`) and owns I2C0 on SDA GPIO20 / SCL GPIO19
(`TARGET_I2C_SDA 20`, `TARGET_I2C_SCL 19`). Using the full 9-output map on
`FC_GY87` would collide with I2C on GPIO19 and GPIO20. Per the task, no pin
or target binding was changed. `FC_GY87` therefore remains a 5-channel
LEDC target; the generic HAL still supports 9 outputs for the 9-output
targets.

## Tests

The ESP-IDF backend cannot link against the host libc directly, so the test
build compiles the real `esp32c6/hal_pwm.c` against minimal driver shims in
`test/spec/mocks/esp_idf_stub/`. `mock_pwm.c` implements those shims and
records LEDC pins/duties, MCPWM pins/compare values/running state, GPIO
resets and injected failures. This exercises the production backend logic,
not a reimplementation of it.

`test_hal_pwm` (10 tests):

- invalid init: NULL config, NULL pins, channels 0, channels 13, frequency 0,
  frequency 501 / 1000 with `maxPulseUs = 2000`, `minPulseUs > maxPulseUs`,
  `maxPulseUs = 20001`;
- nine-channel init binds six LEDC pins and three MCPWM pins, MCPWM starts at
  `minPulseUs`;
- pulse clamp below and above the range for LEDC and MCPWM, middle value
  unchanged;
- channel index 9 and 255 are no-ops; a channel whose pin is `-1` is a no-op;
- set before init is a no-op;
- LEDC timer failure and first MCPWM timer failure make init return `false`
  and leave all channels deinitialised (LEDC stopped, pins reset);
- deinit stops six LEDC channels, resets all nine pins and disables MCPWM;
- `pwm_output` applies `TARGET_PWM_SAFE_US` (1000 us) to all nine channels on
  init, maps channel 8 to MCPWM index 2, and deinitialises cleanly.

## Build and test evidence

Host:

```text
$ cmake .. && make -j4 test_hal_pwm
[100%] Built target test_hal_pwm

$ ./test_hal_pwm
10 Tests 0 Failures 0 Ignored
OK

$ ctest --output-on-failure
22/22 Test #22: test_hal_pwm .....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 22
Total Test time (real) =   1.93 sec
```

Baseline before this session was 21 tests; the new `test_hal_pwm` is the
22nd.

FC build:

```text
$ . tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
sensor_converter.bin binary size 0x3a6f0 bytes. Smallest app partition is 0x100000 bytes. 0xc5910 bytes (77%) free.
Project build complete.
BUILD_EXIT=0
```

## Deviations

1. The component document describes H5 as existing/contract-only and says no
   file change is required. The production header and backend already match
   §3/§4/§5 and were left unchanged. This session added host contract tests
   and the handoff record, as required by the generation task.
2. The generation task asks for 9 outputs while §4 says `FC_GY87` uses only
   channels 0..4. Both are satisfied: the HAL supports 9 outputs via config,
   and `FC_GY87` still binds its documented 5 LEDC channels.
3. Host testing required ESP-IDF driver shims; these are test-only headers
   under `test/spec/mocks/esp_idf_stub/`, not production platform code.

## Open questions

- Scope/HIL evidence for this session is not available: no capture of the
  nine outputs and no bench run of `FC_GY87` were performed.
- `FC_GY87` cannot expand to the full 9-output map while GPIO19/20 are I2C.
  A future 9-output FC variant needs a pin-budget decision before changing
  `target_config.h`.
