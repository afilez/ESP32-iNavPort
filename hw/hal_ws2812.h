/*
 * WS2812 Hardware Abstraction Layer.
 *
 * Platform-independent driver for a WS2812-style strip on one data pin.
 * The GPIO drives the strip DIN net; the onboard LED is simply the first
 * pixel of that net, so the same pin can also feed an external strip in
 * parallel. Frame length is explicit (1..HAL_WS2812_MAX_PIXELS).
 *
 * `halWs2812WriteFrame()` is documented as bounded blocking by each backend.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Maximum GPIO number accepted by halWs2812Init() on ESP32-C6. */
#define HAL_WS2812_GPIO_MAX 30

/* Largest frame accepted by halWs2812WriteFrame(), in pixels. */
#define HAL_WS2812_MAX_PIXELS 128

/* Initialise the RMT/PWM backend for the LED data pin. Idempotent only for
 * the same pin: a second call with the already initialised pin returns true,
 * a different pin returns false (call halWs2812Deinit() first). */
bool halWs2812Init(uint8_t gpio);

/* Send `count` pixels as one frame. `grb` holds three bytes per pixel in wire
 * order (green, red, blue), so the buffer must be at least `count * 3` bytes.
 * A reset low is appended after the last pixel. `count` must be 1..128;
 * anything else returns false. Blocking for at most ~14 ms at 128 pixels;
 * nominal busy time is 30 us per pixel plus the reset gap. Returns false when
 * the channel is not initialised, the frame is invalid, the queue rejects the
 * transfer, or the wait times out. No heap allocation; the symbol buffer is
 * static, so only one caller may transmit at a time. */
bool halWs2812WriteFrame(const uint8_t *grb, uint16_t count);

/* Send one 24-bit GRB frame through halWs2812WriteFrame(). The caller supplies
 * the WS2812 wire order (green, red, blue). Kept as the single-pixel wrapper
 * used by the onboard status LED. */
bool halWs2812WriteGrb(uint8_t r, uint8_t g, uint8_t b);

/* Release the channel and encoder. Safe to call when not initialised. */
void halWs2812Deinit(void);
