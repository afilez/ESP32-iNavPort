/*
 * WS2812 Hardware Abstraction Layer.
 *
 * Platform-independent driver for exactly one onboard WS2812-style LED.
 * The interface carries no strip, length or chaining parameter: the board
 * routes only the LED DIN pad, DOUT is not connected to a header, so a
 * multi-LED chain cannot be driven from this pin.
 *
 * `halWs2812WriteGrb()` is documented as bounded blocking by each backend.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Maximum GPIO number accepted by halWs2812Init() on ESP32-C6. */
#define HAL_WS2812_GPIO_MAX 30

/* Initialise the RMT/PWM backend for the LED data pin. Idempotent: a second
 * call with an already initialised channel returns true. */
bool halWs2812Init(uint8_t gpio);

/* Send one 24-bit GRB frame. The caller supplies the WS2812 wire order
 * (green, red, blue). Blocking for at most 10 ms; nominal busy time is about
 * 330 us (24 bit symbols plus the reset gap). Returns false when the channel
 * is not initialised or the transfer times out. */
bool halWs2812WriteGrb(uint8_t r, uint8_t g, uint8_t b);

/* Release the channel and encoder. Safe to call when not initialised. */
void halWs2812Deinit(void);
