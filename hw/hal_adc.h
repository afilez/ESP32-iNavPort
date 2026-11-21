/*
 * Platform-neutral ADC HAL.
 *
 * The shared sensor layer owns the logical ADC channel model and the battery
 * business formulas; this interface only exposes one physical ESP32 ADC unit
 * and channel.  `unit` is 0 for ADC unit 1 (ADC1).  The current ESP32 targets
 * map their ADC pins to ADC1 only; ADC2 has no confirmed board pin in this
 * project and must not be assumed.
 *
 * Values are uncalibrated 12-bit raw samples (0..4095), matching iNav's
 * ADCVREF/0xFFF model.  No per-chip calibration curve is applied.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Configure one physical ADC channel on `unit` (0 = ADC1). */
bool halAdcInit(uint8_t unit, uint8_t channel);

/* Release every configured channel and the unit handle. */
void halAdcDeinit(void);

/*
 * Read one raw 12-bit sample from a configured channel.  Returns 0 for an
 * unconfigured channel, an unsupported unit or an ESP-IDF error; a stale value
 * is never returned.
 */
uint16_t halAdcReadRaw(uint8_t unit, uint8_t channel);
