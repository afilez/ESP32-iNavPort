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

#include "config/feature_map.h"
#include "config/param.h"
#include "config/pin_plan.h"
#include "hal_adc.h"
#include "sensors/battery.h"

#include <stddef.h>
#include <string.h>

#define ADC_AVERAGE_N_SAMPLES 20u

typedef struct {
    bool enabled;
    uint8_t unit;
    uint8_t hardwareChannel;
} adcRuntimeChannel_t;

static adcRuntimeChannel_t s_channels[ADC_CHN_COUNT];
static bool s_initialized;
static uint8_t s_bootVbatChannel = ADC_CHN_NONE;
static uint8_t s_bootCurrentChannel = ADC_CHN_NONE;
static bool s_bootAdcCaptured;

/*
 * One conversion per request, accumulated in a per-channel ring.  The old
 * path ran ADC_AVERAGE_N_SAMPLES (20) serial oneshot conversions inside every
 * adcGetMillivolts() call; at the 50 Hz battery rate with voltage and current
 * that was ~2000 conversions/s.  Spreading them across calls keeps the same
 * averaging depth without that per-call cost (iNav averages a DMA-filled
 * buffer in adcGetChannel()).
 */
static uint16_t s_rawRing[ADC_CHN_COUNT][ADC_AVERAGE_N_SAMPLES];
static uint8_t s_rawHead[ADC_CHN_COUNT];
static uint8_t s_rawCount[ADC_CHN_COUNT];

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

static uint8_t effectiveChannel(const char *channelParam, bool vbat)
{
    int32_t featureMask = 0;
    int32_t meterType = 0;

    if (paramGet == NULL ||
        !paramGet("feature_mask", &featureMask) ||
        !paramGet(vbat ? "vbat_meter_type" : "current_meter_type",
                  &meterType)) {
        return ADC_CHN_NONE;
    }
    if (vbat ? !adcVbatMeterUsesAdc((uint32_t)featureMask, meterType)
             : !adcCurrentMeterUsesAdc((uint32_t)featureMask, meterType)) {
        return ADC_CHN_NONE;
    }
    return selectedChannel(channelParam);
}

void adcBootSnapshotCapture(void)
{
    s_bootVbatChannel = effectiveChannel("vbat_adc_channel", true);
    s_bootCurrentChannel = effectiveChannel("current_adc_channel", false);
    s_bootAdcCaptured = true;
}

uint8_t adcActiveVbatChannel(void)
{
    return s_bootAdcCaptured ? s_bootVbatChannel
                             : effectiveChannel("vbat_adc_channel", true);
}

uint8_t adcActiveCurrentChannel(void)
{
    return s_bootAdcCaptured ? s_bootCurrentChannel
                             : effectiveChannel("current_adc_channel", false);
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

    vbatChannel = adcActiveVbatChannel();
    currentChannel = adcActiveCurrentChannel();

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
    memset(s_rawRing, 0, sizeof(s_rawRing));
    memset(s_rawHead, 0, sizeof(s_rawHead));
    memset(s_rawCount, 0, sizeof(s_rawCount));
    s_initialized = false;
}

static uint16_t sampleChannelRaw(uint8_t channel)
{
    uint16_t raw = halAdcReadRaw(s_channels[channel].unit,
                                 s_channels[channel].hardwareChannel);
    uint8_t head = s_rawHead[channel];
    uint32_t sum = 0;

    s_rawRing[channel][head] = raw;
    s_rawHead[channel] = (uint8_t)((head + 1u) % ADC_AVERAGE_N_SAMPLES);
    if (s_rawCount[channel] < ADC_AVERAGE_N_SAMPLES) {
        s_rawCount[channel]++;
    }
    for (uint8_t i = 0; i < s_rawCount[channel]; ++i) {
        sum += s_rawRing[channel][i];
    }
    return (uint16_t)(sum / s_rawCount[channel]);
}

uint16_t adcGetChannel(uint8_t channel)
{
    if (!s_initialized || channel <= ADC_CHN_NONE ||
        channel >= ADC_CHN_COUNT || !s_channels[channel].enabled) {
        return 0;
    }
    if (!channelOwnedByAdc(channel)) {
        return 0;
    }
    return sampleChannelRaw(channel);
}

uint32_t adcGetMillivolts(uint8_t channel)
{
    uint16_t raw;

    if (!s_initialized || channel <= ADC_CHN_NONE ||
        channel >= ADC_CHN_COUNT || !s_channels[channel].enabled) {
        return 0;
    }
    if (!channelOwnedByAdc(channel)) {
        return 0;
    }
    raw = sampleChannelRaw(channel);
    return halAdcRawToMillivolts(s_channels[channel].unit,
                                 s_channels[channel].hardwareChannel, raw);
}
