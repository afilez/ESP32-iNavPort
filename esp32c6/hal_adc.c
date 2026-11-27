/*
 * ESP32-C6 ADC HAL.
 *
 * Only ADC unit 1 is used: the C6 exposes one ADC controller and the target
 * maps logical ADC channels 1/2 to ADC1_CH0/ADC1_CH1.  Attenuation 12 dB and
 * 12-bit width are shared by the sample path and the curve-fitting
 * calibration handle.  Raw counts are converted to millivolts through the
 * factory calibration burned in eFuse; the raw read stays for diagnostics.
 */
#include "hal_adc.h"

#include "target_config.h"

#include "soc/soc_caps.h"

#if defined(ADC_CHANNEL_1_PIN) || defined(ADC_CHANNEL_2_PIN)

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

#define HAL_ADC_UNIT_COUNT 1
#define HAL_ADC_MAX_CHANNELS 16
#define HAL_ADC_ATTEN ADC_ATTEN_DB_12
#define HAL_ADC_BITWIDTH ADC_BITWIDTH_12

static adc_oneshot_unit_handle_t s_unit[HAL_ADC_UNIT_COUNT];
static adc_cali_handle_t s_cali[HAL_ADC_UNIT_COUNT][HAL_ADC_MAX_CHANNELS];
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

    chanCfg.atten = HAL_ADC_ATTEN;
    chanCfg.bitwidth = HAL_ADC_BITWIDTH;
    if (adc_oneshot_config_channel(s_unit[unit], (adc_channel_t)channel,
                                   &chanCfg) != ESP_OK) {
        return false;
    }

    if (s_cali[unit][channel] == NULL) {
        adc_cali_curve_fitting_config_t caliCfg = {0};

        caliCfg.unit_id = ADC_UNIT_1;
        caliCfg.chan = (adc_channel_t)channel;
        caliCfg.atten = HAL_ADC_ATTEN;
        caliCfg.bitwidth = HAL_ADC_BITWIDTH;
        if (adc_cali_create_scheme_curve_fitting(&caliCfg,
                                                 &s_cali[unit][channel]) !=
            ESP_OK) {
            s_cali[unit][channel] = NULL;
            return false;
        }
    }

    s_channelConfigured[unit][channel] = true;
    return true;
}

void halAdcDeinit(void)
{
    for (uint8_t unit = 0; unit < HAL_ADC_UNIT_COUNT; ++unit) {
        for (uint8_t channel = 0; channel < HAL_ADC_MAX_CHANNELS; ++channel) {
            if (s_cali[unit][channel] != NULL) {
                (void)adc_cali_delete_scheme_curve_fitting(
                    s_cali[unit][channel]);
                s_cali[unit][channel] = NULL;
            }
            s_channelConfigured[unit][channel] = false;
        }
        if (s_unit[unit] != NULL) {
            (void)adc_oneshot_del_unit(s_unit[unit]);
            s_unit[unit] = NULL;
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
    int raw = 0;
    int millivolts = 0;

    if (!unitValid(unit) || channel >= HAL_ADC_MAX_CHANNELS ||
        s_unit[unit] == NULL || !s_channelConfigured[unit][channel] ||
        s_cali[unit][channel] == NULL) {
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
    if (adc_cali_raw_to_voltage(s_cali[unit][channel], raw, &millivolts) !=
        ESP_OK) {
        return 0;
    }
    if (millivolts < 0) {
        return 0;
    }
    return (uint32_t)millivolts;
}

uint32_t halAdcRawToMillivolts(uint8_t unit, uint8_t channel, uint16_t raw)
{
    int millivolts = 0;

    if (!unitValid(unit) || channel >= HAL_ADC_MAX_CHANNELS ||
        s_cali[unit][channel] == NULL) {
        return 0;
    }
    if (adc_cali_raw_to_voltage(s_cali[unit][channel], (int)raw, &millivolts) !=
        ESP_OK) {
        return 0;
    }
    if (millivolts < 0) {
        return 0;
    }
    return (uint32_t)millivolts;
}

#else

/*
 * No logical ADC channel is mapped on this target.  Keep the interface
 * linkable so a shared caller still compiles, but never initialise hardware.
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
