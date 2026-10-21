/*
 * ESP32-C6 PWM HAL: LEDC channels 0..5, MCPWM channels 6..8.
 *
 * LEDC runs at 50 Hz with 16-bit duty resolution. MCPWM runs at 1 MHz
 * (1 us per tick) with a 20 ms period, so a compare value is a pulse width
 * in microseconds.
 */

#include "hal_pwm.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_prelude.h"

#include <stddef.h>
#include <string.h>

#define PWM_LEDC_CHANNELS   6
#define PWM_MCPWM_CHANNELS  3
#define PWM_LEDC_TIMER      LEDC_TIMER_0
#define PWM_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define PWM_LEDC_RESOLUTION LEDC_TIMER_16_BIT
#define PWM_MCPWM_GROUP     0
#define PWM_MCPWM_TICK_HZ   1000000

typedef struct {
    bool initialized;
    uint8_t channels;
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    uint32_t periodUs;
    int8_t pins[HAL_PWM_MAX_CHANNELS];

    bool ledcUsed[PWM_LEDC_CHANNELS];
    bool mcpwmUsed[PWM_MCPWM_CHANNELS];
    bool mcpwmEnabled[PWM_MCPWM_CHANNELS];
    mcpwm_timer_handle_t timers[PWM_MCPWM_CHANNELS];
    mcpwm_oper_handle_t operators[PWM_MCPWM_CHANNELS];
    mcpwm_cmpr_handle_t comparators[PWM_MCPWM_CHANNELS];
    mcpwm_gen_handle_t generators[PWM_MCPWM_CHANNELS];
} pwmState_t;

static pwmState_t s_pwm;

static uint32_t pulseToDuty(uint16_t pulseUs)
{
    const uint32_t maxDuty = (1UL << 16) - 1;
    uint32_t duty = (uint32_t)(((uint64_t)pulseUs * (maxDuty + 1)) / s_pwm.periodUs);
    return duty > maxDuty ? maxDuty : duty;
}

static bool initLedc(void)
{
    bool any = false;
    for (uint8_t ch = 0; ch < PWM_LEDC_CHANNELS && ch < s_pwm.channels; ch++) {
        if (s_pwm.pins[ch] >= 0) {
            any = true;
            break;
        }
    }
    if (!any) {
        return true;
    }

    ledc_timer_config_t timer = {
        .speed_mode = PWM_LEDC_MODE,
        .duty_resolution = PWM_LEDC_RESOLUTION,
        .timer_num = PWM_LEDC_TIMER,
        .freq_hz = (int)(1000000UL / s_pwm.periodUs),
        .clk_cfg = LEDC_AUTO_CLK,
    };
    if (ledc_timer_config(&timer) != ESP_OK) {
        return false;
    }

    for (uint8_t ch = 0; ch < PWM_LEDC_CHANNELS && ch < s_pwm.channels; ch++) {
        if (s_pwm.pins[ch] < 0) {
            continue;
        }
        ledc_channel_config_t channel = {
            .gpio_num = s_pwm.pins[ch],
            .speed_mode = PWM_LEDC_MODE,
            .channel = (ledc_channel_t)ch,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = PWM_LEDC_TIMER,
            .duty = 0,
            .hpoint = 0,
            .flags.output_invert = 0,
        };
        if (ledc_channel_config(&channel) != ESP_OK) {
            return false;
        }
        s_pwm.ledcUsed[ch] = true;
    }
    return true;
}

static void deinitMcpwmChannel(uint8_t index)
{
    if (s_pwm.generators[index] != NULL) {
        mcpwm_del_generator(s_pwm.generators[index]);
        s_pwm.generators[index] = NULL;
    }
    if (s_pwm.comparators[index] != NULL) {
        mcpwm_del_comparator(s_pwm.comparators[index]);
        s_pwm.comparators[index] = NULL;
    }
    if (s_pwm.operators[index] != NULL) {
        mcpwm_del_operator(s_pwm.operators[index]);
        s_pwm.operators[index] = NULL;
    }
    if (s_pwm.timers[index] != NULL) {
        if (s_pwm.mcpwmEnabled[index]) {
            mcpwm_timer_start_stop(s_pwm.timers[index], MCPWM_TIMER_STOP_EMPTY);
            mcpwm_timer_disable(s_pwm.timers[index]);
            s_pwm.mcpwmEnabled[index] = false;
        }
        mcpwm_del_timer(s_pwm.timers[index]);
        s_pwm.timers[index] = NULL;
    }
}

static bool initMcpwmChannel(uint8_t index, uint8_t channel)
{
    const uint32_t periodTicks = s_pwm.periodUs;

    mcpwm_timer_config_t timerConfig = {
        .group_id = PWM_MCPWM_GROUP,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = PWM_MCPWM_TICK_HZ,
        .period_ticks = periodTicks,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    if (mcpwm_new_timer(&timerConfig, &s_pwm.timers[index]) != ESP_OK) {
        return false;
    }

    mcpwm_operator_config_t operatorConfig = {
        .group_id = PWM_MCPWM_GROUP,
    };
    if (mcpwm_new_operator(&operatorConfig, &s_pwm.operators[index]) != ESP_OK) {
        return false;
    }
    if (mcpwm_operator_connect_timer(s_pwm.operators[index], s_pwm.timers[index]) != ESP_OK) {
        return false;
    }

    mcpwm_comparator_config_t comparatorConfig = {
        .flags.update_cmp_on_tez = true,
    };
    if (mcpwm_new_comparator(s_pwm.operators[index], &comparatorConfig,
                             &s_pwm.comparators[index]) != ESP_OK) {
        return false;
    }

    mcpwm_generator_config_t generatorConfig = {
        .gen_gpio_num = s_pwm.pins[channel],
    };
    if (mcpwm_new_generator(s_pwm.operators[index], &generatorConfig,
                            &s_pwm.generators[index]) != ESP_OK) {
        return false;
    }

    if (mcpwm_comparator_set_compare_value(s_pwm.comparators[index],
                                           (uint32_t)s_pwm.minPulseUs) != ESP_OK) {
        return false;
    }
    if (mcpwm_generator_set_action_on_timer_event(
            s_pwm.generators[index],
            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                         MCPWM_TIMER_EVENT_EMPTY,
                                         MCPWM_GEN_ACTION_HIGH)) != ESP_OK) {
        return false;
    }
    if (mcpwm_generator_set_action_on_compare_event(
            s_pwm.generators[index],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                           s_pwm.comparators[index],
                                           MCPWM_GEN_ACTION_LOW)) != ESP_OK) {
        return false;
    }
    if (mcpwm_timer_enable(s_pwm.timers[index]) != ESP_OK) {
        return false;
    }
    s_pwm.mcpwmEnabled[index] = true;
    if (mcpwm_timer_start_stop(s_pwm.timers[index],
                               MCPWM_TIMER_START_NO_STOP) != ESP_OK) {
        return false;
    }
    return true;
}

static bool initMcpwm(void)
{
    for (uint8_t ch = PWM_LEDC_CHANNELS; ch < s_pwm.channels; ch++) {
        if (s_pwm.pins[ch] < 0) {
            continue;
        }
        uint8_t index = (uint8_t)(ch - PWM_LEDC_CHANNELS);
        if (index >= PWM_MCPWM_CHANNELS) {
            return false;
        }
        if (!initMcpwmChannel(index, ch)) {
            deinitMcpwmChannel(index);
            return false;
        }
        s_pwm.mcpwmUsed[index] = true;
    }
    return true;
}

bool halPwmInit(const hal_pwm_config_t *cfg)
{
    if (cfg == NULL || cfg->pins == NULL || cfg->channels == 0 ||
        cfg->channels > HAL_PWM_MAX_CHANNELS || cfg->frequencyHz == 0 ||
        cfg->minPulseUs > cfg->maxPulseUs) {
        return false;
    }

    halPwmDeinit();

    uint32_t periodUs = 1000000UL / cfg->frequencyHz;
    if (periodUs == 0 || cfg->maxPulseUs > periodUs) {
        return false;
    }

    s_pwm.channels = cfg->channels;
    s_pwm.minPulseUs = cfg->minPulseUs;
    s_pwm.maxPulseUs = cfg->maxPulseUs;
    s_pwm.periodUs = periodUs;
    memcpy(s_pwm.pins, cfg->pins, cfg->channels);

    if (!initLedc()) {
        halPwmDeinit();
        return false;
    }
    if (!initMcpwm()) {
        halPwmDeinit();
        return false;
    }

    s_pwm.initialized = true;
    return true;
}

void halPwmSetPulseUs(uint8_t channel, uint16_t pulseUs)
{
    if (!s_pwm.initialized || channel >= s_pwm.channels) {
        return;
    }
    if (pulseUs < s_pwm.minPulseUs) {
        pulseUs = s_pwm.minPulseUs;
    }
    if (pulseUs > s_pwm.maxPulseUs) {
        pulseUs = s_pwm.maxPulseUs;
    }

    if (channel < PWM_LEDC_CHANNELS) {
        if (!s_pwm.ledcUsed[channel]) {
            return;
        }
        uint32_t duty = pulseToDuty(pulseUs);
        ledc_set_duty(PWM_LEDC_MODE, (ledc_channel_t)channel, duty);
        ledc_update_duty(PWM_LEDC_MODE, (ledc_channel_t)channel);
        return;
    }

    uint8_t index = (uint8_t)(channel - PWM_LEDC_CHANNELS);
    if (index >= PWM_MCPWM_CHANNELS || !s_pwm.mcpwmUsed[index]) {
        return;
    }
    mcpwm_comparator_set_compare_value(s_pwm.comparators[index], pulseUs);
}

void halPwmDeinit(void)
{
    for (uint8_t ch = 0; ch < PWM_LEDC_CHANNELS; ch++) {
        if (s_pwm.ledcUsed[ch]) {
            ledc_stop(PWM_LEDC_MODE, (ledc_channel_t)ch, 0);
            s_pwm.ledcUsed[ch] = false;
        }
    }
    for (uint8_t i = 0; i < PWM_MCPWM_CHANNELS; i++) {
        deinitMcpwmChannel(i);
        s_pwm.mcpwmUsed[i] = false;
    }
    for (uint8_t ch = 0; ch < s_pwm.channels; ch++) {
        if (s_pwm.pins[ch] >= 0) {
            gpio_reset_pin((gpio_num_t)s_pwm.pins[ch]);
        }
    }
    s_pwm.initialized = false;
}
