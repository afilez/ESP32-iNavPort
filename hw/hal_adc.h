/*
 * Platform-neutral ADC HAL.
 *
 * The shared sensor layer owns the logical ADC channel model and the battery
 * business formulas; this interface only exposes one physical ESP32 ADC unit
 * and channel.  `unit` is 0 for ADC unit 1 (ADC1).  The current ESP32 targets
 * map their ADC pins to ADC1 only; ADC2 has no confirmed board pin in this
 * project and must not be assumed.
 *
 * Raw 12-bit samples (0..4095) stay available for diagnostics.  The
 * business-facing value is calibrated millivolts: the ESP32 implementations
 * convert raw counts through the per-chip factory calibration curve
 * (adc_cali_raw_to_voltage), so the shared battery formulas consume the
 * calibrated pin voltage and keep vbat_scale as the divider ratio.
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

/*
 * Read one calibrated sample from a configured channel in millivolts.
 * Returns 0 for an unconfigured channel, an unsupported unit, a missing
 * calibration handle or an ESP-IDF error; a stale value is never returned.
 */
uint32_t halAdcReadMillivolts(uint8_t unit, uint8_t channel);

/* Convert an already-sampled raw 12-bit value to calibrated millivolts
 * without starting another conversion.  Callers that average several raw
 * samples should calibrate once here instead of paying the curve-fit cost per
 * conversion. */
uint32_t halAdcRawToMillivolts(uint8_t unit, uint8_t channel, uint16_t raw);
