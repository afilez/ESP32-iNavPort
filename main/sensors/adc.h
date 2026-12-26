/*
 * Logical ADC channels used by the battery monitor.
 *
 * ADC_CHN_n is a logical slot, not a GPIO.  target_config.h maps the slot to a
 * physical pin and ESP32 ADC1 channel via ADC_CHANNEL_n_PIN / _UNIT /
 * _ADC_CHANNEL.  The value numbers follow iNav 8.0 drivers/adc.h:22-41 so the
 * configuration surface keeps the same meaning.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config/feature_map.h"
#include "sensors/battery.h"
#include "target_config.h"

typedef enum {
    ADC_CHN_NONE = 0,
    ADC_CHN_1 = 1,
    ADC_CHN_2 = 2,
    ADC_CHN_COUNT = 3
} adcChannel_e;

#define ADC_CHN_MAX ADC_CHN_2

static inline bool adcVbatMeterUsesAdc(uint32_t featureMask, int32_t meterType)
{
    return (featureMask & FEATURE_VBAT) != 0u &&
           meterType == (int32_t)VOLTAGE_SENSOR_ADC;
}

static inline bool adcCurrentMeterUsesAdc(uint32_t featureMask,
                                          int32_t meterType)
{
    if ((featureMask & FEATURE_CURRENT_METER) == 0u) {
        return false;
    }
    return meterType == (int32_t)CURRENT_SENSOR_ADC ||
           meterType == (int32_t)CURRENT_SENSOR_HALL_ADC;
}

/*
 * Physical pin for a logical channel, or -1 when the board does not define
 * that channel.  Shared with pin_plan.c and battery.c through a static inline
 * definition so no new pin_plan dependency is introduced.
 */
static inline int8_t adcChannelPin(uint8_t channel)
{
    switch (channel) {
#if defined(ADC_CHANNEL_1_PIN)
    case ADC_CHN_1:
        return (int8_t)ADC_CHANNEL_1_PIN;
#endif
#if defined(ADC_CHANNEL_2_PIN)
    case ADC_CHN_2:
        return (int8_t)ADC_CHANNEL_2_PIN;
#endif
    default:
        return -1;
    }
}

/* ESP32 ADC unit index understood by hal_adc.h: 0 = ADC unit 1. */
static inline uint8_t adcChannelUnit(uint8_t channel)
{
    switch (channel) {
#if defined(ADC_CHANNEL_1_UNIT)
    case ADC_CHN_1:
        return ADC_CHANNEL_1_UNIT;
#endif
#if defined(ADC_CHANNEL_2_UNIT)
    case ADC_CHN_2:
        return ADC_CHANNEL_2_UNIT;
#endif
    default:
        return 0;
    }
}

/* Hardware channel index within the unit (for C6: ADC1_CH0/CH1). */
static inline uint8_t adcChannelHardwareChannel(uint8_t channel)
{
    switch (channel) {
#if defined(ADC_CHANNEL_1_ADC_CHANNEL)
    case ADC_CHN_1:
        return ADC_CHANNEL_1_ADC_CHANNEL;
#endif
#if defined(ADC_CHANNEL_2_ADC_CHANNEL)
    case ADC_CHN_2:
        return ADC_CHANNEL_2_ADC_CHANNEL;
#endif
    default:
        return 0;
    }
}

/*
 * Configure the effective ADC channels selected by the battery meters and
 * features; iNav 8.0 fc_init.c:1035-1050 gates VBAT on FEATURE_VBAT and
 * current on FEATURE_CURRENT_METER with an ADC-capable meter type.
 * Only channels whose pin is owned by PIN_OWNER_ADC in the current pin plan
 * are initialised; a higher-priority UART block leaves the channel unavailable
 * (reads return 0) instead of failing the whole firmware.  Returns false if a
 * requested channel could not be initialised.
 */
bool adcInit(void);

/* Boot/test hook: capture the selected config-view ADC channels into the
 * immutable active snapshot used by adcInit() and runtime consumers. */
void adcBootSnapshotCapture(void);
uint8_t adcActiveVbatChannel(void);
uint8_t adcActiveCurrentChannel(void);

/* Release the ADC unit and forget the configured channels. */
void adcDeinit(void);

/*
 * Averaged 12-bit raw sample for a logical ADC channel (0..4095), or 0 when
 * the channel is disabled, unavailable or no longer owned by ADC.  Retained
 * for diagnostics; business formulas use adcGetMillivolts().
 */
uint16_t adcGetChannel(uint8_t channel);

/*
 * Averaged calibrated pin voltage for a logical ADC channel in millivolts,
 * or 0 when the channel is disabled, unavailable or no longer owned by ADC.
 */
uint32_t adcGetMillivolts(uint8_t channel);
