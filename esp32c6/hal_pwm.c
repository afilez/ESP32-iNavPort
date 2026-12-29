/*
 * ESP32-C6 PWM HAL: LEDC channels 0..5, MCPWM channels 6..11.
 *
 * The GPIO is output routing only and never selects a timer.  The channel
 * selects the LEDC timer / MCPWM operator; this HAL groups those channels by
 * requested base frequency.  There is no pin-to-timer mapping on C6.
 *
 * LEDC has four timers, so channels 0..5 are grouped by requested frequency:
 * the first channel of a new frequency takes the next free timer index (0..3)
 * and later channels with the same frequency reuse it.  A fifth distinct
 * frequency cannot be expressed and is rejected.  Each timer gets the largest
 * 1..14-bit duty resolution whose period still fits the 80 MHz APB clock.
 *
 * MCPWM mapping is fixed by the driver layout: six channels are three
 * operators times two generators, indexed gen * 3 + oper.  Therefore channel
 * (6 + index) always lands on operator index % 3, so channels 6/9 share
 * operator 0, 7/10 share operator 1 and 8/11 share operator 2; two channels on
 * one operator must request the same frequency.  MCPWM runs at 1 MHz (1 us per
 * tick), so a compare value is a pulse width in microseconds and does not
 * depend on the frequency; only period_ticks is 1000000 / frequencyHz.
 */

#include "hal_pwm.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_prelude.h"
#include "soc/ledc_struct.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define PWM_LEDC_CHANNELS   6
#define PWM_LEDC_TIMERS     4
#define PWM_MCPWM_OPERATORS 3
#define PWM_MCPWM_GENERATORS 2
#define PWM_MCPWM_CHANNELS  (PWM_MCPWM_OPERATORS * PWM_MCPWM_GENERATORS)
#define PWM_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define PWM_LEDC_MAX_BITS   14
#define PWM_APB_CLOCK_HZ    80000000UL
#define PWM_MCPWM_GROUP     0
#define PWM_MCPWM_TICK_HZ   1000000

typedef struct {
    bool initialized;
    bool started;
    uint8_t channels;
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    uint32_t periodUs[PWM_LEDC_TIMERS];
    uint8_t ledcBits[PWM_LEDC_TIMERS];
    /* (counter range << 32) / periodUs, computed once per timer. */
    uint64_t ledcDutyMul[PWM_LEDC_TIMERS];
    uint32_t mcpwmPeriodUs[PWM_MCPWM_OPERATORS];
    int8_t pins[HAL_PWM_MAX_CHANNELS];
    uint8_t ledcTimerOfChannel[PWM_LEDC_CHANNELS];

    bool ledcUsed[PWM_LEDC_CHANNELS];
    uint32_t ledcDuty[PWM_LEDC_CHANNELS];
    bool ledcDutyValid[PWM_LEDC_CHANNELS];
    bool mcpwmUsed[PWM_MCPWM_CHANNELS];
    bool mcpwmEnabled[PWM_MCPWM_OPERATORS];
    mcpwm_timer_handle_t timers[PWM_MCPWM_OPERATORS];
    mcpwm_oper_handle_t operators[PWM_MCPWM_OPERATORS];
    mcpwm_cmpr_handle_t comparators[PWM_MCPWM_CHANNELS];
    mcpwm_gen_handle_t generators[PWM_MCPWM_CHANNELS];
} pwmState_t;

static pwmState_t s_pwm;

static uint8_t ledcTimerBits(uint16_t frequencyHz)
{
    uint8_t bits = PWM_LEDC_MAX_BITS;

    while (bits > 1 &&
           (uint64_t)frequencyHz << bits > (uint64_t)PWM_APB_CLOCK_HZ) {
        bits--;
    }
    return bits;
}

static uint32_t pulseToDuty(uint16_t pulseUs, uint8_t timerIndex)
{
    /* LEDC compares against a (1 << duty_resolution) counter, not 16 bits.
     * Feeding a 16-bit duty to a 14-bit timer made a 1500 us pulse look like
     * 30% of the period instead of 7.5%.
     *
     * audit section 8.2: periodUs is fixed per timer, so the reciprocal
     * multiplier is precomputed at init.  The hot path is multiply+shift plus
     * one exactness correction; there is no 64-bit divide. */
    const uint32_t bits = s_pwm.ledcBits[timerIndex];
    const uint32_t periodUs = s_pwm.periodUs[timerIndex];
    const uint32_t maxDuty = (1UL << bits) - 1;
    uint64_t exact;
    uint32_t duty;

    if (periodUs == 0 || bits == 0) {
        return 0;
    }
    exact = (uint64_t)pulseUs * (maxDuty + 1);
    duty = (uint32_t)(((uint64_t)pulseUs * s_pwm.ledcDutyMul[timerIndex]) >>
                      32);
    /* The reciprocal underestimates by <1 LSB; step up when still short. */
    if ((uint64_t)(duty + 1) * periodUs <= exact) {
        duty++;
    }
    return duty > maxDuty ? maxDuty : duty;
}

static bool initLedc(void)
{
    bool any = false;
    bool configured[PWM_LEDC_TIMERS] = {false};

    for (uint8_t ch = 0; ch < PWM_LEDC_CHANNELS && ch < s_pwm.channels; ch++) {
        if (s_pwm.pins[ch] >= 0) {
            any = true;
            break;
        }
    }
    if (!any) {
        return true;
    }

    for (uint8_t ch = 0; ch < PWM_LEDC_CHANNELS && ch < s_pwm.channels; ch++) {
        uint8_t timerIndex;

        if (s_pwm.pins[ch] < 0) {
            continue;
        }
        timerIndex = s_pwm.ledcTimerOfChannel[ch];
        if (timerIndex >= PWM_LEDC_TIMERS) {
            return false;
        }

        if (!configured[timerIndex]) {
            uint32_t frequency = 1000000UL / s_pwm.periodUs[timerIndex];
            uint8_t bits = ledcTimerBits((uint16_t)frequency);
            ledc_timer_config_t timer = {
                .speed_mode = PWM_LEDC_MODE,
                .duty_resolution = (ledc_timer_bit_t)bits,
                .timer_num = (ledc_timer_t)timerIndex,
                .freq_hz = (int)frequency,
                .clk_cfg = LEDC_AUTO_CLK,
            };

            printf("hal_pwm: LEDC timer %u: %u Hz, %u-bit duty\n",
                   (unsigned)timerIndex, (unsigned)frequency,
                   (unsigned)bits);
            if (ledc_timer_config(&timer) != ESP_OK) {
                return false;
            }
            s_pwm.ledcBits[timerIndex] = bits;
            s_pwm.ledcDutyMul[timerIndex] =
                (((uint64_t)1 << bits) << 32) / s_pwm.periodUs[timerIndex];
            configured[timerIndex] = true;
        }

        ledc_channel_config_t channel = {
            .gpio_num = s_pwm.pins[ch],
            .speed_mode = PWM_LEDC_MODE,
            .channel = (ledc_channel_t)ch,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = (ledc_timer_t)timerIndex,
            .duty = 0,
            .hpoint = 0,
            .flags.output_invert = 0,
        };
        if (ledc_channel_config(&channel) != ESP_OK) {
            return false;
        }
        if (ledc_stop(PWM_LEDC_MODE, (ledc_channel_t)ch, 0) != ESP_OK) {
            return false;
        }
        s_pwm.ledcUsed[ch] = true;
    }
    for (uint8_t timer = 0; timer < PWM_LEDC_TIMERS; timer++) {
        if (s_pwm.periodUs[timer] != 0u &&
            ledc_timer_pause(PWM_LEDC_MODE, (ledc_timer_t)timer) != ESP_OK) {
            return false;
        }
    }
    return true;
}

static uint8_t mcpwmIndex(uint8_t operatorIndex, uint8_t generatorIndex)
{
    return (uint8_t)(generatorIndex * PWM_MCPWM_OPERATORS + operatorIndex);
}

static void deinitMcpwmOperator(uint8_t operatorIndex)
{
    for (uint8_t generatorIndex = 0;
         generatorIndex < PWM_MCPWM_GENERATORS; generatorIndex++) {
        uint8_t index = mcpwmIndex(operatorIndex, generatorIndex);

        if (s_pwm.generators[index] != NULL) {
            mcpwm_del_generator(s_pwm.generators[index]);
            s_pwm.generators[index] = NULL;
        }
        if (s_pwm.comparators[index] != NULL) {
            mcpwm_del_comparator(s_pwm.comparators[index]);
            s_pwm.comparators[index] = NULL;
        }
        s_pwm.mcpwmUsed[index] = false;
    }

    if (s_pwm.operators[operatorIndex] != NULL) {
        mcpwm_del_operator(s_pwm.operators[operatorIndex]);
        s_pwm.operators[operatorIndex] = NULL;
    }
    if (s_pwm.timers[operatorIndex] != NULL) {
        if (s_pwm.mcpwmEnabled[operatorIndex]) {
            mcpwm_timer_start_stop(s_pwm.timers[operatorIndex],
                                   MCPWM_TIMER_STOP_EMPTY);
            mcpwm_timer_disable(s_pwm.timers[operatorIndex]);
            s_pwm.mcpwmEnabled[operatorIndex] = false;
        }
        mcpwm_del_timer(s_pwm.timers[operatorIndex]);
        s_pwm.timers[operatorIndex] = NULL;
    }
}

static bool initMcpwmGenerator(uint8_t operatorIndex, uint8_t generatorIndex,
                               uint8_t channel)
{
    uint8_t index = mcpwmIndex(operatorIndex, generatorIndex);
    mcpwm_comparator_config_t comparatorConfig = {
        .flags.update_cmp_on_tez = true,
    };
    mcpwm_generator_config_t generatorConfig = {
        .gen_gpio_num = s_pwm.pins[channel],
    };

    if (mcpwm_new_comparator(s_pwm.operators[operatorIndex],
                             &comparatorConfig,
                             &s_pwm.comparators[index]) != ESP_OK) {
        return false;
    }
    if (mcpwm_new_generator(s_pwm.operators[operatorIndex], &generatorConfig,
                            &s_pwm.generators[index]) != ESP_OK) {
        return false;
    }
    if (mcpwm_generator_set_force_level(s_pwm.generators[index], 0, false) !=
        ESP_OK) {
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

    s_pwm.mcpwmUsed[index] = true;
    return true;
}

static bool initMcpwmOperator(uint8_t operatorIndex)
{
    const uint32_t periodTicks = s_pwm.mcpwmPeriodUs[operatorIndex];
    bool any = false;

    for (uint8_t generatorIndex = 0;
         generatorIndex < PWM_MCPWM_GENERATORS; generatorIndex++) {
        uint8_t channel = (uint8_t)(PWM_LEDC_CHANNELS +
                                    mcpwmIndex(operatorIndex, generatorIndex));

        if (channel < s_pwm.channels && s_pwm.pins[channel] >= 0) {
            any = true;
            break;
        }
    }
    if (!any) {
        return true;
    }

    mcpwm_timer_config_t timerConfig = {
        .group_id = PWM_MCPWM_GROUP,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = PWM_MCPWM_TICK_HZ,
        .period_ticks = periodTicks,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    if (mcpwm_new_timer(&timerConfig, &s_pwm.timers[operatorIndex]) != ESP_OK) {
        return false;
    }

    mcpwm_operator_config_t operatorConfig = {
        .group_id = PWM_MCPWM_GROUP,
    };
    if (mcpwm_new_operator(&operatorConfig,
                           &s_pwm.operators[operatorIndex]) != ESP_OK) {
        deinitMcpwmOperator(operatorIndex);
        return false;
    }
    if (mcpwm_operator_connect_timer(s_pwm.operators[operatorIndex],
                                     s_pwm.timers[operatorIndex]) != ESP_OK) {
        deinitMcpwmOperator(operatorIndex);
        return false;
    }

    for (uint8_t generatorIndex = 0;
         generatorIndex < PWM_MCPWM_GENERATORS; generatorIndex++) {
        uint8_t index = mcpwmIndex(operatorIndex, generatorIndex);
        uint8_t channel = (uint8_t)(PWM_LEDC_CHANNELS + index);

        if (channel >= s_pwm.channels || s_pwm.pins[channel] < 0) {
            continue;
        }
        if (!initMcpwmGenerator(operatorIndex, generatorIndex, channel)) {
            deinitMcpwmOperator(operatorIndex);
            return false;
        }
    }

    return true;
}

static bool initMcpwm(void)
{
    for (uint8_t operatorIndex = 0;
         operatorIndex < PWM_MCPWM_OPERATORS; operatorIndex++) {
        if (!initMcpwmOperator(operatorIndex)) {
            return false;
        }
    }
    return true;
}

static bool reportInvalidOutput(uint8_t slot, const char *reason)
{
    printf("hal_pwm: output slot %u: %s\n", (unsigned)slot, reason);
    return false;
}

bool halPwmInit(const hal_pwm_config_t *cfg)
{
    if (cfg == NULL || cfg->outputs == NULL || cfg->channels == 0 ||
        cfg->channels > HAL_PWM_MAX_CHANNELS ||
        cfg->minPulseUs > cfg->maxPulseUs) {
        return false;
    }

    halPwmDeinit();

    uint32_t ledcPeriodUs[PWM_LEDC_TIMERS] = {0};
    uint8_t ledcTimers = 0;
    uint8_t ledcTimerOfChannel[PWM_LEDC_CHANNELS];
    uint32_t mcpwmPeriodUs[PWM_MCPWM_OPERATORS] = {0};
    bool mcpwmOperatorUsed[PWM_MCPWM_OPERATORS] = {false};

    for (uint8_t i = 0; i < PWM_LEDC_CHANNELS; i++) {
        ledcTimerOfChannel[i] = 0xFF;
    }

    for (uint8_t slot = 0; slot < cfg->channels; slot++) {
        const hal_pwm_output_t *output = &cfg->outputs[slot];
        uint32_t periodUs;

        if (output->pin == -1) {
            continue;
        }
        if (output->frequencyHz == 0) {
            return reportInvalidOutput(slot, "frequency is zero");
        }
        periodUs = 1000000UL / output->frequencyHz;
        if (periodUs == 0) {
            return reportInvalidOutput(slot, "frequency has no period");
        }
        if (cfg->maxPulseUs > periodUs) {
            return reportInvalidOutput(slot, "pulse range exceeds period");
        }

        if (slot < PWM_LEDC_CHANNELS) {
            uint8_t timer = 0;

            while (timer < ledcTimers && ledcPeriodUs[timer] != periodUs) {
                timer++;
            }
            if (timer == ledcTimers) {
                if (ledcTimers >= PWM_LEDC_TIMERS) {
                    return reportInvalidOutput(
                        slot, "too many LEDC frequency groups");
                }
                ledcPeriodUs[ledcTimers] = periodUs;
                ledcTimers++;
            }
            ledcTimerOfChannel[slot] = timer;
        } else {
            uint8_t index = (uint8_t)(slot - PWM_LEDC_CHANNELS);
            uint8_t operatorIndex = (uint8_t)(index % PWM_MCPWM_OPERATORS);

            if (!mcpwmOperatorUsed[operatorIndex]) {
                mcpwmOperatorUsed[operatorIndex] = true;
                mcpwmPeriodUs[operatorIndex] = periodUs;
            } else if (mcpwmPeriodUs[operatorIndex] != periodUs) {
                return reportInvalidOutput(
                    slot, "frequency differs on shared MCPWM operator");
            }
        }
    }

    s_pwm.channels = cfg->channels;
    s_pwm.minPulseUs = cfg->minPulseUs;
    s_pwm.maxPulseUs = cfg->maxPulseUs;
    for (uint8_t i = 0; i < PWM_LEDC_TIMERS; i++) {
        s_pwm.periodUs[i] = ledcPeriodUs[i];
    }
    for (uint8_t i = 0; i < PWM_MCPWM_OPERATORS; i++) {
        s_pwm.mcpwmPeriodUs[i] = mcpwmPeriodUs[i];
    }
    for (uint8_t i = 0; i < PWM_LEDC_CHANNELS; i++) {
        s_pwm.ledcTimerOfChannel[i] = ledcTimerOfChannel[i];
    }
    for (uint8_t i = 0; i < cfg->channels; i++) {
        s_pwm.pins[i] = cfg->outputs[i].pin;
    }

    if (!initLedc()) {
        halPwmDeinit();
        return false;
    }
    if (!initMcpwm()) {
        halPwmDeinit();
        return false;
    }

    s_pwm.started = false;
    s_pwm.initialized = true;
    return true;
}

static bool startLedc(void)
{
    for (uint8_t timer = 0; timer < PWM_LEDC_TIMERS; timer++) {
        if (s_pwm.periodUs[timer] == 0u) {
            continue;
        }
        if (ledc_timer_pause(PWM_LEDC_MODE, (ledc_timer_t)timer) != ESP_OK ||
            ledc_timer_rst(PWM_LEDC_MODE, (ledc_timer_t)timer) != ESP_OK) {
            return false;
        }
    }
    for (uint8_t ch = 0; ch < PWM_LEDC_CHANNELS; ch++) {
        if (s_pwm.ledcUsed[ch] &&
            ledc_update_duty(PWM_LEDC_MODE, (ledc_channel_t)ch) != ESP_OK) {
            return false;
        }
    }
    for (uint8_t timer = 0; timer < PWM_LEDC_TIMERS; timer++) {
        if (s_pwm.periodUs[timer] != 0u &&
            ledc_timer_resume(PWM_LEDC_MODE, (ledc_timer_t)timer) != ESP_OK) {
            return false;
        }
    }
    return true;
}

static bool startMcpwm(void)
{
    for (uint8_t operatorIndex = 0; operatorIndex < PWM_MCPWM_OPERATORS;
         operatorIndex++) {
        if (s_pwm.timers[operatorIndex] == NULL) {
            continue;
        }
        if (!s_pwm.mcpwmEnabled[operatorIndex]) {
            if (mcpwm_timer_enable(s_pwm.timers[operatorIndex]) != ESP_OK) {
                return false;
            }
            s_pwm.mcpwmEnabled[operatorIndex] = true;
        }
        if (mcpwm_timer_start_stop(s_pwm.timers[operatorIndex],
                                   MCPWM_TIMER_START_NO_STOP) != ESP_OK) {
            return false;
        }
    }
    return true;
}

bool halPwmStart(void)
{
    if (!s_pwm.initialized) {
        return false;
    }
    if (s_pwm.started) {
        return true;
    }
    if (!startLedc() || !startMcpwm()) {
        halPwmDeinit();
        return false;
    }
    s_pwm.started = true;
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
        uint8_t timerIndex = s_pwm.ledcTimerOfChannel[channel];

        uint32_t duty = pulseToDuty(pulseUs, timerIndex);
        if (s_pwm.ledcDutyValid[channel] &&
            s_pwm.ledcDuty[channel] == duty) {
            return;
        }
        /* Platform register path, the equivalent of iNav writing servo
         * registers directly.  ledc_set_duty_and_update() needs the fade
         * service, which is not installed here.  Mirror ledc_update_duty():
         * latch the shadow duty (duty_start) before committing it (para_up),
         * otherwise the write stays in the shadow register. */
        LEDC.channel_group[PWM_LEDC_MODE].channel[channel].duty.duty =
            duty << 4;
        LEDC.channel_group[PWM_LEDC_MODE].channel[channel].conf1.duty_start = 1;
        LEDC.channel_group[PWM_LEDC_MODE].channel[channel].conf0.para_up = 1;
        s_pwm.ledcDuty[channel] = duty;
        s_pwm.ledcDutyValid[channel] = true;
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
        s_pwm.ledcDutyValid[ch] = false;
    }
    for (uint8_t ch = 0; ch < PWM_LEDC_CHANNELS; ch++) {
        if (s_pwm.ledcUsed[ch]) {
            ledc_stop(PWM_LEDC_MODE, (ledc_channel_t)ch, 0);
            s_pwm.ledcUsed[ch] = false;
        }
    }
    for (uint8_t i = 0; i < PWM_MCPWM_OPERATORS; i++) {
        deinitMcpwmOperator(i);
    }
    for (uint8_t ch = 0; ch < s_pwm.channels; ch++) {
        if (s_pwm.pins[ch] >= 0) {
            gpio_reset_pin((gpio_num_t)s_pwm.pins[ch]);
        }
    }
    s_pwm.initialized = false;
    s_pwm.started = false;
}
