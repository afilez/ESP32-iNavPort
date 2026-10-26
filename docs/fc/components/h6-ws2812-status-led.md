# H6 — Onboard WS2812 Status LED

Status: draft
Layer: L1
Milestone: V0
Depends on: B1, H3

## 1. Purpose

Drive the single onboard WS2812 LED from a runtime flight-controller state.
The LED is an indicator only; it is not an actuator and carries no protocol
data.

## 2. Responsibilities

- Map one `statusLedState_t` value to one RGB colour at full brightness.
- Scale each RGB channel by a global brightness setting (0..255).
- Force the LED off when disabled.
- Write the WS2812 frame only when the scaled GRB value changes compared to
  the last successful write.
- Do not allocate, do not use floating point, do not implement strips,
  chaining, animations or CLI parameters.

## 3. Interface

`hw/hal_ws2812.h` (platform-free):

```c
#define HAL_WS2812_GPIO_MAX 30

bool halWs2812Init(uint8_t gpio);
bool halWs2812WriteGrb(uint8_t r, uint8_t g, uint8_t b);
void halWs2812Deinit(void);
```

`main/led/status_led.h`:

```c
#ifndef STATUS_LED_GPIO
#define STATUS_LED_GPIO 8
#endif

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

bool statusLedInit(void);
void statusLedSetState(statusLedState_t state);
void statusLedSetBrightness(uint8_t brightness);
void statusLedSetEnabled(bool enabled);
void statusLedUpdate(void);
```

Defaults: state `STATUS_LED_BOOT`, brightness 255, enabled true.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Overflow behaviour |
|---|---|---|---|---|
| `gpio` | `uint8` | 0 | 30 | Above `HAL_WS2812_GPIO_MAX` makes init return `false` |
| `state` | enum | `STATUS_LED_BOOT` | `STATUS_LED_ERROR` | Out-of-range values are ignored |
| `brightness` | `uint8` | 0 | 255 | Type cannot express more; the 16-bit intermediate prevents 255x255 wrap |
| `r`, `g`, `b` | `uint8` | 0 | 255 | Passed through unchanged |

Brightness is rounded per channel:
`out = (channel * brightness + 127) / 255`, all integer arithmetic.

### 3.2 Colour table

| State | Colour | R | G | B |
|---|---|---|---|---|
| `STATUS_LED_BOOT` | blue | 0 | 0 | 255 |
| `STATUS_LED_DISARMED` | green | 0 | 255 | 0 |
| `STATUS_LED_ARMED` | red | 255 | 0 | 0 |
| `STATUS_LED_FAILSAFE` | yellow | 255 | 255 | 0 |
| `STATUS_LED_CALIBRATING` | cyan | 0 | 255 | 255 |
| `STATUS_LED_NO_FIX` | magenta | 255 | 0 | 255 |
| `STATUS_LED_ERROR` | white | 255 | 255 | 255 |

## 4. Behaviour

- `statusLedInit()` calls `halWs2812Init(STATUS_LED_GPIO)`. It does not write
  a colour; the first `statusLedUpdate()` does.
- `statusLedUpdate()` computes the scaled GRB value and calls
  `halWs2812WriteGrb()` only when it differs from the last successfully
  written value. A failed write is not recorded, so the next update retries.
- Disabled produces `0,0,0` and therefore turns the LED off at the next
  update.
- Before a successful init, setters may be called but `statusLedUpdate()` is
  a no-op.
- `statusLedUpdate()` is intended for a low-rate call site (1..50 Hz); the
  backend blocks for at most 10 ms per actual write.
- No dynamic allocation after init; all state is static.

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
| Frame | 24 symbols + 1 reset symbol, GRB order |
| RMT memory block | 48 symbols |
| Blocking bound | nominal ~330 us; 10 ms timeout |

`esp_driver_rmt` must be present in the component `REQUIRES`.

## 6. Hardware note

The board routes only the LED DIN pad to GPIO8. **DOUT is not routed to any
pad or header.** Consequences:

- The onboard LED cannot feed an external WS2812 strip.
- Driving an external strip needs either a different GPIO reserved for that
  purpose, or a flywire soldered to the LED's DOUT pad; the ground reference
  must be shared and a 5 V strip needs level shifting.
- This component intentionally exposes no length or chaining parameter.

GPIO8 does not conflict with the PWM pins (0/1/2/3/5), I2C (19/20), UART0
(16/17), UART1 (6/7) or LP UART (4). It is a strapping pin, so the LED must
not be driven during reset; the RMT channel is created after boot.

## 7. Error handling

- `halWs2812Init()` returns `false` on invalid GPIO or a driver error;
  partially created resources are released.
- `statusLedInit()` returns `false` and disables output on that failure.
- `halWs2812WriteGrb()` returns `false` when not initialised, when the queue
  rejects the transfer, or when the wait times out.
- `halWs2812Deinit()` is safe on an uninitialised channel.

## 8. Resource budget

| Item | Value |
|---|---|
| RAM (application state) | ~12 B static |
| RAM (RMT symbols on stack) | 25 x 4 B = 100 B per write |
| RMT channels | 1 TX |
| CPU hold time | ~330 us per actual colour change |

## 9. Tests

`test/spec/test_status_led.c` mocks the WS2812 HAL and links only
`main/led/status_led.c`. Cases:

- init forwards `STATUS_LED_GPIO` and performs no write;
- init failure disables all later writes;
- complete state-to-GRB table;
- brightness 255 / 128 / 0 scaling on white;
- 255x255 does not overflow a channel;
- disabled writes `0,0,0`;
- an unchanged colour is not rewritten;
- state and brightness changes do rewrite;
- out-of-range state values are ignored;
- update before init is a no-op;
- a failed write is retried by the next update.

## 10. Acceptance evidence

- Host: `gcc -std=c11 -Wall -Wextra -Werror` build plus 11/11 Unity tests.
- Target: RMT backend compiles with the ESP-IDF 5.5.6 riscv32 toolchain.
- Not yet verified: scope capture of the 24-bit frame and the reset gap,
  real LED colours, and the effect of the GPIO8 strapping function on the
  first milliseconds after reset.

## 11. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Should the LED blink for FAILSAFE/ERROR instead of a solid colour? | no, solid colour only |
| 2 | Should brightness be a persisted C1 parameter? | not yet |
| 3 | Should GPIO8 be exported from the target pin table? | no; `STATUS_LED_GPIO` is overridable at build time |
