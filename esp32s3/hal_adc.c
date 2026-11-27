/*
 * ESP32-S3 ADC HAL.
 *
 * The S3 target has no confirmed ADC pin mapping: no ADC_CHANNEL_n_PIN macro is
 * defined, so no hardware channel may be initialised.  The guard keeps the
 * same implementation ready for a future board once schematic/target evidence
 * exists, and it refuses ADC unit 2 (S3 ADC2 is unavailable with WiFi).
 */
#include "hal_adc.h"

#include "target_config.h"

#include "soc/soc_caps.h"

#if defined(ADC_CHANNEL_1_PIN) || defined(ADC_CHANNEL_2_PIN)

#include "esp_adc/adc_oneshot.h"

#define HAL_ADC_UNIT_COUNT 1
#define HAL_ADC_MAX_CHANNELS 16

static adc_oneshot_unit_handle_t s_unit[HAL_ADC_UNIT_COUNT];
static bool s_channelConfigured[HAL_ADC_UNIT_COUNT][HAL_ADC_MAX_CHANNELS];

static bool unitValid(uint8_t unit)
{
    return unit < HAL_ADC_UNIT_COUNT;
}

bool halAdcInit(uint8_t unit, uint8_t channel)
{
    adc_oneshot_unit_init_cfg_t unitCfg = {0};
    adc_oneshot_chan_cfg_t chanCfg;

    if (!unitValid(unit) || channel >= HAL_ADC_MAX_CHANNELS ||
        channel >= SOC_ADC_CHANNEL_NUM(ADC_UNIT_1)) {
        return false;
    }

    if (s_unit[unit] == NULL) {
        unitCfg.unit_id = ADC_UNIT_1;
        unitCfg.ulp_mode = ADC_ULP_MODE_DISABLE;
        if (adc_oneshot_new_unit(&unitCfg, &s_unit[unit]) != ESP_OK) {
            s_unit[unit] = NULL;
            return false;
        }
    }

    chanCfg.atten = ADC_ATTEN_DB_12;
    chanCfg.bitwidth = ADC_BITWIDTH_12;
    if (adc_oneshot_config_channel(s_unit[unit], (adc_channel_t)channel,
                                   &chanCfg) != ESP_OK) {
        return false;
    }

    s_channelConfigured[unit][channel] = true;
    return true;
}

void halAdcDeinit(void)
{
    for (uint8_t unit = 0; unit < HAL_ADC_UNIT_COUNT; ++unit) {
        if (s_unit[unit] != NULL) {
            (void)adc_oneshot_del_unit(s_unit[unit]);
            s_unit[unit] = NULL;
        }
        for (uint8_t channel = 0; channel < HAL_ADC_MAX_CHANNELS; ++channel) {
            s_channelConfigured[unit][channel] = false;
        }
    }
}

uint16_t halAdcReadRaw(uint8_t unit, uint8_t channel)
{
    int raw = 0;

    if (!unitValid(unit) || channel >= HAL_ADC_MAX_CHANNELS ||
        s_unit[unit] == NULL || !s_channelConfigured[unit][channel]) {
        return 0;
    }
    if (adc_oneshot_read(s_unit[unit], (adc_channel_t)channel, &raw) != ESP_OK) {
        return 0;
    }
    if (raw < 0) {
        return 0;
    }
    if (raw > 0xFFF) {
        raw = 0xFFF;
    }
    return (uint16_t)raw;
}

uint32_t halAdcReadMillivolts(uint8_t unit, uint8_t channel)
{
    (void)unit;
    (void)channel;
    return 0;
}

uint32_t halAdcRawToMillivolts(uint8_t unit, uint8_t channel, uint16_t raw)
{
    (void)unit;
    (void)channel;
    (void)raw;
    return 0;
}

#else

/*
 * S3 ADC pin mapping is UNKNOWN.  Do not invent a GPIO: the shared layer gets
 * a valid but unavailable HAL, and every read returns 0.
 */
bool halAdcInit(uint8_t unit, uint8_t channel)
{
    (void)unit;
    (void)channel;
    return false;
}

void halAdcDeinit(void)
{
}

uint16_t halAdcReadRaw(uint8_t unit, uint8_t channel)
{
    (void)unit;
    (void)channel;
    return 0;
}

uint32_t halAdcReadMillivolts(uint8_t unit, uint8_t channel)
{
    (void)unit;
    (void)channel;
    return 0;
}

uint32_t halAdcRawToMillivolts(uint8_t unit, uint8_t channel, uint16_t raw)
{
    (void)unit;
    (void)channel;
    (void)raw;
    return 0;
}

#endif
