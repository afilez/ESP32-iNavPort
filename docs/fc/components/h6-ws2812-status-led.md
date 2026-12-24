# H6 — Status LED and WS2812 Strip

Status: implemented; current contract
Layer: L1
Milestone: V0
Depends on: B1, H3

## 1. Purpose

Split the board's two LED resources (H1). GPIO8 drives the WS2812 DIN net: the
onboard pixel is one pixel of a valid 1..128 pixel strip, and an external strip
can share that net in parallel. GPIO15 drives a discrete single-colour status
LED through a plain GPIO output, so the runtime flight-controller state no
longer borrows the WS2812 channel. Both LEDs are indicators only; neither is an
actuator and neither carries protocol data.

## 2. Responsibilities

- Map one `statusLedState_t` value to one on/off time pattern on a millisecond
  base (the caller supplies the clock).
- Treat brightness as a boolean threshold: 0 turns the LED off, any non-zero
  value restores the pattern. There is no duty-cycle backend for GPIO15.
- Force the LED off when disabled.
- Write the GPIO only when the desired level changes compared to the last one
  written, so a 10 Hz call site does not rewrite the pin.
- Own the shared WS2812 strip driver: encode all active pixels into one RMT
  frame and terminate it with the reset low.
- Expose a length-bounded strip buffer (1..128) without heap allocation,
  floating point or a whole-frame stack buffer.
- Do not implement animations, chaining through the onboard LED, or MSP and
  parameter handling; r65b owns the Configurator-facing strip configuration.

## 3. Interface

`hw/hal_ws2812.h` (platform-free):

```c
#define HAL_WS2812_GPIO_MAX 30
#define HAL_WS2812_MAX_PIXELS 128

bool halWs2812Init(uint8_t gpio);
bool halWs2812WriteFrame(const uint8_t *grb, uint16_t count);
bool halWs2812WriteGrb(uint8_t r, uint8_t g, uint8_t b);
void halWs2812Deinit(void);
```

`main/led/led_strip.h`:

```c
#define LED_STRIP_MAX_PIXELS 128

bool ledStripInit(uint8_t gpio, uint16_t length);
uint16_t ledStripLength(void);
bool ledStripSetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b);
void ledStripSetAll(uint8_t r, uint8_t g, uint8_t b);
bool ledStripWrite(void);
```

`halWs2812WriteFrame()` takes `count * 3` bytes in wire order (green, red,
blue), rejects `count` 0 or above 128, and appends the reset low.
`halWs2812WriteGrb()` is a one-pixel wrapper over it, which keeps the status
LED path unchanged.

`hw/hal_gpio_led.h` (platform-free):

```c
bool halGpioLedInit(int8_t pin);
void halGpioLedWrite(bool on);
```

`main/led/status_led.h`:

```c
typedef enum {
    STATUS_LED_BOOT = 0,
    STATUS_LED_DISARMED,
    STATUS_LED_ARMED,
    STATUS_LED_FAILSAFE,
    STATUS_LED_CALIBRATING,
    STATUS_LED_NO_FIX,
    STATUS_LED_ERROR,
    STATUS_LED_STATE_COUNT
} statusLedState_t;

bool statusLedInit(int8_t pin);
void statusLedSetState(statusLedState_t state);
void statusLedSetBrightness(uint8_t brightness);
void statusLedSetEnabled(bool enabled);
void statusLedTick(uint32_t nowMs);
```

There is no `STATUS_LED_GPIO` macro and `status_led.c` does not include
`target_config.h`: the target passes the pin to `statusLedInit()`, or `-1` when
it has no status LED. Defaults: state `STATUS_LED_BOOT`, brightness 255,
enabled true.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Overflow behaviour |
|---|---|---|---|---|
| `gpio` | `uint8` | 0 | 30 | Above `HAL_WS2812_GPIO_MAX` makes init return `false` |
| `count` | `uint16` | 1 | 128 | 0 or above `HAL_WS2812_MAX_PIXELS` returns `false` |
| `length` | `uint16` | 1 | 128 | 0 or above `LED_STRIP_MAX_PIXELS` makes init return `false` |
| `index` | `uint16` | 0 | `length - 1` | At or above the active length returns `false` |
| `state` | enum | `STATUS_LED_BOOT` | `STATUS_LED_ERROR` | Out-of-range values are ignored |
| `pin` | `int8` | -1 | 30 | Negative disables the LED permanently; the plain GPIO backend rejects a pin above 30 |
| `brightness` | `uint8` | 0 | 255 | Compared against 0 only; values are not scaled into a duty cycle |
| `nowMs` | `uint32` | 0 | `UINT32_MAX` | Unsigned subtraction, so wrap-around is safe |

Brightness is a boolean threshold, not an amplitude: 0 means off and any
non-zero value replays the state's on/off pattern.

### 3.2 Pattern table

| State | Pattern |
|---|---|
| `STATUS_LED_BOOT` | 200 ms on, then off |
| `STATUS_LED_DISARMED` | off |
| `STATUS_LED_ARMED` | steady on |
| `STATUS_LED_FAILSAFE` | 100 ms on / 100 ms off |
| `STATUS_LED_CALIBRATING` | 500 ms on / 500 ms off |
| `STATUS_LED_NO_FIX` | two 100 ms pulses, 500 ms off between pulses |
| `STATUS_LED_ERROR` | three 100 ms pulses, 500 ms off between pulses |

A state change restarts its pattern at the tick that observed the change.

## 4. Behaviour

- `statusLedInit(pin)` calls `halGpioLedInit(pin)`. It does not write a level;
  the first `statusLedTick()` does.
- A negative pin means the target has no status LED: init returns `false` and
  every later write is a no-op. A backend failure for a non-negative pin is
  retried by `statusLedTick()` on its next call, so a transient init error is
  not sticky.
- `statusLedTick(nowMs)` compares the pattern's desired level with the last
  level written and calls `halGpioLedWrite()` only on a change. The write is
  unconditional (the HAL returns void) and the cached level is updated after
  the call, so a level the platform dropped is not recorded as delivered.
- Disabled and brightness 0 both force the LED off at the next tick.
- Before a successful init, setters may be called but `statusLedTick()` is a
  no-op.
- `statusLedTick()` is driven from the existing 10 Hz housekeeping slot, so
  the finest table interval (100 ms) is exactly one tick. No scheduler slot is
  added.
- No dynamic allocation after init; all state is static.

### 4.1 Strip driver

- The frame buffer is `128 x 3` bytes of static storage. Active length defaults
  to 1, so one LED is a normal strip.
- `ledStripInit(gpio, length)` validates the length first, then calls
  `halWs2812Init()`. An invalid length returns `false` without changing the
  previous state; a HAL failure leaves the driver uninitialised.
- `ledStripSetPixel()` stores G, R, B at the active index; an index at or above
  the active length returns `false`. `ledStripSetAll()` writes every active
  pixel.
- `ledStripWrite()` forwards the static buffer as one frame. It returns `false`
  before a successful init, or when the HAL rejects or times out the transfer.
- Two strip writers share the WS2812 HAL channel; the driver does not add a
  queue or a second RMT channel. The status LED is a separate plain GPIO, so
  it no longer competes for that channel.

## 5. ESP32-C6 backend

`esp32c6/hal_ws2812.c` uses RMT TX with the raw symbol copy encoder; no LED
strip component is required.

| Parameter | Value |
|---|---|
| RMT resolution | 10 MHz (100 ns/tick) |
| Bit rate class | 800 kHz, 1.2 us per bit |
| T0H / T0L | 300 ns / 900 ns (3 / 9 ticks) |
| T1H / T1L | 900 ns / 300 ns (9 / 3 ticks) |
| Reset low | 300 us (3000 ticks) |
| Frame | 24 symbols per pixel plus 1 reset symbol, GRB order |
| RMT memory block | 48 symbols |
| Symbol buffer | 3073 x 4 B static (12,292 B) for 128 pixels |
| TX timeout | 10 ms + 30 us per pixel, rounded up to ms (14 ms at 128) |
| Blocking bound | nominal 30 us/pixel plus the 300 us reset |

`esp_driver_rmt` must be present in the component `REQUIRES`.

`esp32c6/hal_gpio_led.c` configures the status-LED pin as a push-pull output
with `gpio_config()` and drives it with `gpio_set_level()`; no LEDC/PWM
channel is allocated, so there is no dimming path. The file is picked up by the
`${CMAKE_SOURCE_DIR}/esp32c6/*.c` glob, so no CMake edit is needed.
`stm32f401/hal_gpio_led.c` is a false-returning stub that
`stm32f401/CMakeLists.txt` does not list in `ALL_SRCS`, so it is not compiled.

## 6. Hardware note

GPIO8 carries the WS2812 DIN net and is exposed on the right header next to
GPIO9. The onboard LED is one pixel on that net.

- An external WS2812 strip can be driven from the same DIN net in parallel
  with the onboard LED; no second GPIO is required. The strip shares DATA and
  GND with the board, and a 5 V strip needs level shifting if its DIN high
  level is not compatible with 3.3 V.
- **DOUT is not routed to any pad or header.** That only blocks chaining an
  external strip *through* the onboard LED. It does not block driving a strip
  from GPIO8 and it does not make a one-LED strip invalid.
- A strip of one LED is a valid configuration and is the default.

GPIO8 does not conflict with the PWM candidates (20/19/18/14/9/0/1/6/7), I2C (2/3), UART0 (16/17), UART1 (6/7) or LP UART (4/5). It is a strapping pin, so the LED must
not be driven during reset; the RMT channel is created after boot.

GPIO15 drives the discrete status LED and conflicts with none of those nets
either. It is configured as an output after boot, so it does not affect a
strapping level.

### 6.1 MSP LED page

r65b restores the page against `main/led/led_config.c`:

- `feature_led_strip` (C1 U8, default ON) replaces iNav's feature bit 16, so
  `MSP_FEATURE` reports it set unless the parameter is cleared.
- `ledstrip_length` (C1 U8, 1..128, default 1) is the project strip length.
  `ledConfigSetStripLength()` validates the range and re-inits the driver with
  `ledStripInit(s_stripPin, length)` when the feature is enabled and the
  board is not armed (`rcOutputIsArmed()` is weak; unlinked test binaries count
  as unarmed). The strip pin comes from `ledConfigSetStripPin()`, default 8;
  `fc_main.c` sets it to `TARGET_LED_STRIP_GPIO`, so the strip never
  initialises on the status-LED pin. A length change while armed is stored but
  not applied.
- `ledstrip_visual_beeper` (C1 U8, default OFF) is the one
  `PG_LED_STRIP_CONFIG` setting iNav 8.0.0 still exposes.
- The 128 configs, 16 HSV colours and 45 mode-colour indexes live in the
  version-12 C2 LED block, not in the parameter table.

MSP 46/47/48/49/127/221/0x2048/0x2049 read and write that store; 48 uses the
legacy `uint32` view and 0x2048 the packed 5-byte view. `ledConfigStripWrite()`
refuses to call the driver when the feature is off. There is still no effect
engine that paints the configured pixels, and no production caller of
`ledConfigStripWrite()` yet; the driver-level behaviour remains r65a's. The
shared-DIN consequence is unchanged: the onboard LED is pixel 0 of the same
net, so a length-1 strip is valid.

## 7. Error handling

- `halWs2812Init()` returns `false` on invalid GPIO or a driver error;
  partially created resources are released.
- `halWs2812WriteFrame()` returns `false` when not initialised, when `grb` is
  null, when `count` is outside 1..128, when the queue rejects the transfer,
  or when the wait times out.
- `halWs2812WriteGrb()` forwards to `halWs2812WriteFrame()` and keeps the
  single-pixel error contract.
- `ledStripInit()` returns `false` for an invalid length or HAL failure;
  invalid lengths leave the previous state untouched.
- `ledStripSetPixel()` returns `false` for an out-of-range index.
- `ledStripWrite()` returns `false` before init or on a HAL failure.
- `halWs2812Deinit()` is safe on an uninitialised channel.

## 8. Resource budget

| Item | Value |
|---|---|
| RAM (status LED state) | ~12 B static |
| RAM (strip frame) | 128 x 3 B = 384 B static |
| RAM (RMT symbols) | 3073 x 4 B = 12,292 B static |
| Stack per write | small fixed locals only; the frame is not on the stack |
| RMT channels | 1 TX |
| CPU hold time | 30 us/pixel nominal; ~4.1 ms for 128 pixels plus reset |

## 9. Tests

`test/spec/test_status_led.c` mocks `hw/hal_gpio_led.h` through
`test/spec/mocks/mock_gpio_led.c` and links only `main/led/status_led.c`.
Cases:

- init forwards the pin and performs no write;
- a negative pin disables all later writes;
- init failure leaves writes dark until a later tick retries the init;
- brightness is a boolean threshold (0 off, 1 and 255 on);
- disabled forces the LED off;
- an unchanged (state, level) tick does not rewrite the GPIO;
- a state change rewrites;
- out-of-range state values are ignored;
- a tick before init is a no-op;
- a failed init is retried by the next tick;
- one case per pattern (BOOT, DISARMED, ARMED, FAILSAFE, CALIBRATING, NO_FIX,
  ERROR) with injected milliseconds;
- a state change restarts the pattern clock.

`test/spec/test_led_strip.c` drives `main/led/led_strip.c` against the same
mock, which records one frame per write, the pixel count, the GRB payload and
whether the reset contract was applied. Cases:

- default length is 1 and writing before init is a no-op;
- init forwards GPIO and length;
- invalid length 0 / 129 is rejected without touching the previous state;
- HAL init failure disables writes;
- 1-pixel frame: count 1, G/R/B order, reset applied;
- 8-pixel frame: count 8, per-pixel order preserved;
- 128-pixel frame: one frame, count 128, first and last pixel;
- set-all covers exactly the active length;
- index at or above the active length is rejected;
- a failed HAL write is reported and the reset flag is not set;
- re-init changes the active length of later frames;
- invalid re-init keeps the previous length.

## 10. Acceptance evidence

- Host: C11 build plus 18/18 status LED and 12/12 strip Unity tests; the full
  72-test host ctest suite stays green.
- Target: the RMT backend change builds with the ESP-IDF riscv32 toolchain
  (see the round report for the exact build result).
- Not yet verified: scope capture of multi-pixel frames and the reset gap, a
  real 8/128-LED strip, real LED colours, the GPIO8 strapping effect on the
  first milliseconds after reset, and any timing claim beyond the host mock.

## 11. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Should the LED blink for FAILSAFE/ERROR instead of a solid colour? | yes: 100 ms blink / three 100 ms pulses (H1) |
| 2 | Should brightness be a persisted C1 parameter? | yes, but it is a boolean threshold on a single-colour part |
| 3 | Should GPIO8/GPIO15 be exported from the target pin table? | no; `TARGET_LED_STRIP_GPIO` and `TARGET_STATUS_LED_GPIO` own them |
| 4 | Should the strip length become a parameter? | yes: `ledstrip_length` (1..128, default 1), implemented in r65b |

## 12. Indicator LED feature (r70, project extension)

`feature_status_led` (C1 U8, default 1) gates the **discrete indicator LED**
resource. On `FC_C6_GY87` that
resource is GPIO15 (`TARGET_STATUS_LED_GPIO`), which now drives the plain-GPIO
status LED through `statusLedInit()` / `statusLedTick()`, `led_enable` and
`led_brightness`. GPIO8 and the r65b strip block are independent; turning
`feature_status_led` off does not touch the strip path.

The feature is a project extension: iNav 8.0.0 has no `FEATURE_STATUS_LED` bit in
`featureConfig_e` (`src/main/fc/config.h:40-71`); the indicator pin is a target
constant (`LED0`, for example `src/main/target/AIKONF4/target.h:26`). Making it
runtime-configurable is what lets the pin return to the PWM pool.

Behaviour:

- `feature_status_led` on: GPIO15 is owned by `PIN_RESOURCE_STATUS_LED` and is
  not offered as PWM.
- off: the r69 table marks GPIO15 reclaimable, so it appears in the computed
  pool while the pool is below the 12-output C6 cap (with every UART bound the
  count rises from 6 to 7). At the default 12-output cap it is the last
  reclaimable entry and stays unassigned.
- Only while disarmed: a change is rejected at save while armed,
  `featureConfigService()` restores the parameter, and the pool is recomputed
  at boot/save through `rcOutputReconfigurePwm()`.
- No GPIO driver is added, so no output waveform or LED brightness is claimed.
  The resource ownership, the parameter round trip and the pool arithmetic are
  host-tested in `test_features`.
