# H6 / Onboard WS2812 Status LED

Input: task brief (one LED on GPIO8, state -> colour API), component doc
`docs/fc/components/h6-ws2812-status-led.md`, pin budget in
`docs/crsf_pwm_target_design.md` §2.2 and `README.md` (GPIO8 reserved for the
onboard WS2812).

## Produced

- `hw/hal_ws2812.h`
- `esp32c6/hal_ws2812.c`
- `main/led/status_led.h`
- `main/led/status_led.c`
- `test/spec/test_status_led.c`
- `docs/fc/components/h6-ws2812-status-led.md`
- `docs/fc/evidence/H6/H6-record.md`

No existing file was edited. No CMake file was touched and no git command was
run, per the task constraints.

## Interface

```c
bool halWs2812Init(uint8_t gpio);
bool halWs2812WriteGrb(uint8_t r, uint8_t g, uint8_t b);
void halWs2812Deinit(void);

bool statusLedInit(void);
void statusLedSetState(statusLedState_t state);
void statusLedSetBrightness(uint8_t brightness);
void statusLedSetEnabled(bool enabled);
void statusLedUpdate(void);
```

`hw/hal_ws2812.h` includes only `<stdbool.h>` and `<stdint.h>`; no
`driver/*` header is reachable from `hw/`. `main/led/status_led.c` includes
only `status_led.h` and `hal_ws2812.h`, so it stays platform-free.

`STATUS_LED_GPIO` defaults to 8 and is `#ifndef`-guarded for build-time
override. The target pin table does not export a WS2812 macro today, and
`main/target_config.h` was outside this task's file ownership.

## Colour table

| State | Colour | R | G | B |
|---|---|---|---|---|
| `STATUS_LED_BOOT` | blue | 0 | 0 | 255 |
| `STATUS_LED_DISARMED` | green | 0 | 255 | 0 |
| `STATUS_LED_ARMED` | red | 255 | 0 | 0 |
| `STATUS_LED_FAILSAFE` | yellow | 255 | 255 | 0 |
| `STATUS_LED_CALIBRATING` | cyan | 0 | 255 | 255 |
| `STATUS_LED_NO_FIX` | magenta | 255 | 0 | 255 |
| `STATUS_LED_ERROR` | white | 255 | 255 | 255 |

Brightness scaling is `(channel * brightness + 127) / 255` in 16-bit integer
arithmetic. Defaults are BOOT, brightness 255, enabled true.

## Behaviour

- `statusLedInit()` initialises the HAL for `STATUS_LED_GPIO` and does not
  write a frame. A failed init leaves output disabled until a successful
  retry.
- `statusLedUpdate()` recomputes the scaled GRB value and writes only when it
  differs from the last **successfully written** value. This satisfies both
  "writes only when colour changed" and retry-after-failure.
- Disabled resolves to `0,0,0`.
- Out-of-range state values are ignored.
- The brightness parameter is `uint8_t`, so values above 255 cannot be
  expressed; the 16-bit intermediate is what prevents 255x255 overflow. There
  is no separate clamp branch to test.
- No floating point. `status_led.c` performs no heap allocation; the IDF RMT
  driver allocates its channel/encoder objects during `halWs2812Init()` and
  frees them in `halWs2812Deinit()`. Static application state is 12 B.

## ESP32-C6 backend

Raw RMT symbols through `rmt_new_copy_encoder`; no managed LED-strip
component and no new vendored dependency.

| Item | Value |
|---|---|
| Resolution | 10 MHz |
| T0H / T0L | 3 / 9 ticks (300 / 900 ns) |
| T1H / T1L | 9 / 3 ticks (900 / 300 ns) |
| Reset low | 3000 ticks (300 us) |
| Frame | 24 bit symbols + 1 reset symbol, GRB |
| Memory block | 48 symbols (even, >= SOC_RMT_MEM_WORDS_PER_CHANNEL = 48) |
| Transfer | `rmt_transmit` + `rmt_tx_wait_all_done(10 ms)` |

`halWs2812WriteGrb()` is **bounded blocking**: nominal 24 x 1.2 us + 300 us
~= 329 us, worst case 10 ms on timeout. It returns `false` when not
initialised, when the transmit queue rejects the job, or when the wait times
out; a failed frame is not recorded, so `statusLedUpdate()` retries it.

## Hardware facts applied

- One LED, DIN on GPIO8.
- DOUT is not routed to a pad or header. No strip length, offset or chaining
  parameter exists in the HAL or the application layer. An external strip
  needs a different GPIO or a flywire from the LED DOUT pad (plus shared
  ground and level shifting for a 5 V strip).
- GPIO8 is disjoint from PWM 0/1/2/3/5, I2C 19/20, UART0 16/17, UART1 6/7 and
  LP UART 4.

## Tests (manual, no CMake)

`test/spec/test_status_led.c` defines the mock `halWs2812Init` /
`halWs2812WriteGrb` in the test translation unit, so the binary links only
`main/led/status_led.c`; the RMT backend is not part of it.

```text
$ gcc -std=c11 -Wall -Wextra -Werror \
    -I main/led -I hw -I test/vendor/unity/src \
    test/spec/test_status_led.c main/led/status_led.c \
    test/vendor/unity/src/unity.c -o build/test_status_led
$ build/test_status_led
test/spec/test_status_led.c:243:test_init_passes_status_led_gpio_to_hal:PASS
test/spec/test_status_led.c:244:test_init_failure_disables_writes:PASS
test/spec/test_status_led.c:245:test_state_colour_table:PASS
test/spec/test_status_led.c:246:test_brightness_scales_rgb:PASS
test/spec/test_status_led.c:247:test_brightness_255_saturates_without_overflow:PASS
test/spec/test_status_led.c:248:test_disabled_forces_led_off:PASS
test/spec/test_status_led.c:249:test_unchanged_colour_is_not_rewritten:PASS
test/spec/test_status_led.c:250:test_changed_state_and_brightness_rewrite:PASS
test/spec/test_status_led.c:251:test_invalid_state_is_ignored:PASS
test/spec/test_status_led.c:252:test_update_before_init_is_noop:PASS
test/spec/test_status_led.c:253:test_failed_write_is_retried:PASS

-----------------------
11 Tests 0 Failures 0 Ignored
OK
```

The first run exposed order-dependent test state (brightness leaked between
cases because the module has no reset API), which produced 3 failures. The
test file was corrected to set state/brightness/enabled explicitly in a
`initWithDefaults()` helper per case; the production code was not changed for
that. The output above is the final run.

Backend compile check with the ESP-IDF 5.5.6 riscv32 toolchain (syntax and
codegen, no link, since the component is not registered):

```text
$ riscv32-esp-elf-gcc -std=c11 -Wall -Wextra -Werror -c \
    -march=rv32imac_zicsr_zifencei -mabi=ilp32 \
    -I hw -I esp32c6 -I build_fc/config \
    -I $IDF_PATH/components/esp_driver_rmt/include ... \
    esp32c6/hal_ws2812.c -o build/hal_ws2812.o
$ ls -l build/hal_ws2812.o
-rw-rw-r-- 1 user user 4452 Oct 23 05:08 build/hal_ws2812.o
```

No `idf.py build` was run: the component is intentionally not registered yet,
and `esp_driver_rmt` is not in the current `REQUIRES` list, so the project
would fail at link time until the CMake lines below are applied by their
owner.

## CMake lines to add (not applied)

`main/CMakeLists.txt` — inside `idf_component_register(SRCS ...)` add one
line (position is not significant):

```cmake
        "led/status_led.c"
```

`main/CMakeLists.txt` — extend the existing `REQUIRES` line:

```cmake
    REQUIRES driver ulp esp_driver_ledc esp_driver_mcpwm esp_timer esp_driver_i2c esp_driver_usb_serial_jtag nvs_flash esp_driver_rmt
```

`esp32c6/hal_ws2812.c` needs no new line: the existing
`file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/esp32c6/*.c")`
picks it up.

`test/CMakeLists.txt` — add:

```cmake
add_executable(test_status_led
    spec/test_status_led.c
    ${CMAKE_SOURCE_DIR}/../main/led/status_led.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_include_directories(test_status_led PRIVATE ${CMAKE_SOURCE_DIR}/../main/led)
add_test(NAME test_status_led COMMAND test_status_led)
```

The global `include_directories` block does not contain `../main/led`, hence
the target-scoped include line instead of editing that block.

## Deviations

1. `halWs2812WriteGrb()` returns `bool`. The brief only named the function;
   the return value is needed to distinguish a timed-out/queued frame so the
   application can retry instead of caching an unwritten colour.
2. `hal_ws2812.h` also exposes `halWs2812Deinit()`, matching the existing
   `halPwmDeinit` / `halI2cDeinit` patterns. It is unused by `status_led.c`
   (no shutdown path was requested) but keeps the HAL lifecycle complete.
3. GPIO8 is not taken from `main/target_config.h`. That file is owned by
   another agent for this session and contains no WS2812 macro. The default
   lives in `status_led.h` behind `#ifndef STATUS_LED_GPIO`; moving it into
   the target table later is a one-line change.
4. The RMT copy-encoder config is an empty struct in ESP-IDF 5.5, so it is
   declared without `= {0}` (C rejects excess initializers for an empty
   struct under `-Werror`). The pointer must be non-NULL; the driver does not
   read its contents.

## Open questions / not verified

- No scope capture of the 24-bit frame, T0H/T0L/T1H/T1L or the 300 us reset
  gap; timing values are datasheet-class values, not measured.
- No real LED observation (colour order, brightness linearity).
- GPIO8 is an ESP32-C6 strapping pin. The RMT channel is created after boot,
  but the first frame's effect on the boot strap window has not been measured.
- `FC_GY87` and the STM32F401 project do not compile this backend. STM32 would
  need its own `hal_ws2812` implementation (timer/PWM + DMA) before
  `main/led/status_led.c` can be shared there.
