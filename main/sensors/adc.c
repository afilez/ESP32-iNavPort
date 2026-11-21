/*
 * Shared ADC channel model.
 *
 * Mirrors iNav 8.0 drivers/adc.c:132-235 semantics: only channels selected by
 * the battery monitor are configured, ADC_CHN_NONE reads 0, and a channel whose
 * pin is blocked by a higher-priority request reads 0.  The business-facing
 * sample is the calibrated pin voltage in millivolts; the raw 12-bit value is
 * retained for diagnostics.  Business formulas live in battery.c.
 */
#include "sensors/adc.h"

#include "config/param.h"
#include "config/pin_plan.h"
#include "hal_adc.h"

#include <stddef.h>

#define ADC_AVERAGE_N_SAMPLES 20u

typedef struct {
    bool enabled;
    uint8_t unit;
    uint8_t hardwareChannel;
} adcRuntimeChannel_t;

static adcRuntimeChannel_t s_channels[ADC_CHN_COUNT];
static bool s_initialized;

extern bool paramGet(const char *name, int32_t *out) __attribute__((weak));

static uint8_t selectedChannel(const char *name)
{
    int32_t value = ADC_CHN_NONE;

    if (paramGet == NULL || !paramGet(name, &value)) {
        return ADC_CHN_NONE;
    }
    if (value <= ADC_CHN_NONE || value > ADC_CHN_MAX) {
        return ADC_CHN_NONE;
    }
    return (uint8_t)value;
}

static bool channelOwnedByAdc(uint8_t channel)
{
    const pinPlan_t *plan = pinPlanGet();
    int8_t pin = adcChannelPin(channel);

    if (plan == NULL || !plan->valid || pin < 0) {
        return false;
    }
    return plan->owner[(size_t)pin] == PIN_OWNER_ADC &&
           pinPlanAdcPin(channel) == pin;
}

static bool initChannel(uint8_t channel)
{
    uint8_t unit;
    uint8_t hardwareChannel;

    if (channel == ADC_CHN_NONE) {
        return true;
    }
    if (channel >= ADC_CHN_COUNT) {
        return false;
    }
    if (s_channels[channel].enabled) {
        return true;
    }
    if (!channelOwnedByAdc(channel)) {
        return false;
    }

    unit = adcChannelUnit(channel);
    hardwareChannel = adcChannelHardwareChannel(channel);
    if (!halAdcInit(unit, hardwareChannel)) {
        return false;
    }

    s_channels[channel].enabled = true;
    s_channels[channel].unit = unit;
    s_channels[channel].hardwareChannel = hardwareChannel;
    return true;
}

bool adcInit(void)
{
    uint8_t vbatChannel;
    uint8_t currentChannel;
    bool ok = true;

    adcDeinit();
    s_initialized = true;

    vbatChannel = selectedChannel("vbat_adc_channel");
    currentChannel = selectedChannel("current_adc_channel");

    if (!initChannel(vbatChannel)) {
        ok = false;
    }
    if (!initChannel(currentChannel)) {
        ok = false;
    }
    return ok;
}

void adcDeinit(void)
{
    halAdcDeinit();
    for (size_t i = 0; i < ADC_CHN_COUNT; ++i) {
        s_channels[i].enabled = false;
        s_channels[i].unit = 0;
        s_channels[i].hardwareChannel = 0;
    }
    s_initialized = false;
}

uint16_t adcGetChannel(uint8_t channel)
{
    uint32_t sum = 0;

    if (!s_initialized || channel <= ADC_CHN_NONE ||
        channel >= ADC_CHN_COUNT || !s_channels[channel].enabled) {
        return 0;
    }
    if (!channelOwnedByAdc(channel)) {
        return 0;
    }

    for (uint8_t i = 0; i < ADC_AVERAGE_N_SAMPLES; ++i) {
        sum += halAdcReadRaw(s_channels[channel].unit,
                             s_channels[channel].hardwareChannel);
    }
    return (uint16_t)(sum / ADC_AVERAGE_N_SAMPLES);
}

uint32_t adcGetMillivolts(uint8_t channel)
{
    uint64_t sum = 0;

    if (!s_initialized || channel <= ADC_CHN_NONE ||
        channel >= ADC_CHN_COUNT || !s_channels[channel].enabled) {
        return 0;
    }
    if (!channelOwnedByAdc(channel)) {
        return 0;
    }

    for (uint8_t i = 0; i < ADC_AVERAGE_N_SAMPLES; ++i) {
        sum += halAdcReadMillivolts(s_channels[channel].unit,
                                    s_channels[channel].hardwareChannel);
    }
    return (uint32_t)(sum / ADC_AVERAGE_N_SAMPLES);
}
