#include "mock_pwm.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_prelude.h"
#include "soc/ledc_struct.h"

#include <string.h>

ledc_dev_t LEDC;

typedef struct {
    bool used;
    uint8_t index;
} mock_obj_t;

static bool s_ledcConfigured[MOCK_PWM_LEDC_CHANNELS];
static bool s_ledcEnabled[MOCK_PWM_LEDC_CHANNELS];
static int s_ledcPin[MOCK_PWM_LEDC_CHANNELS];
static uint32_t s_ledcDuty[MOCK_PWM_LEDC_CHANNELS];
static int s_ledcTimerOfChannel[MOCK_PWM_LEDC_CHANNELS];

static bool s_ledcTimerConfigured[MOCK_PWM_LEDC_TIMERS];
static bool s_ledcTimerPaused[MOCK_PWM_LEDC_TIMERS];
static uint32_t s_ledcFrequency[MOCK_PWM_LEDC_TIMERS];
static uint8_t s_ledcResolution[MOCK_PWM_LEDC_TIMERS];

static bool s_mcpwmConfigured[MOCK_PWM_MCPWM_CHANNELS];
static int s_mcpwmPin[MOCK_PWM_MCPWM_CHANNELS];
static uint32_t s_mcpwmCompare[MOCK_PWM_MCPWM_CHANNELS];
static int s_mcpwmOperatorOfChannel[MOCK_PWM_MCPWM_CHANNELS];

static bool s_mcpwmRunning[MOCK_PWM_MCPWM_CHANNELS];
static uint32_t s_mcpwmPeriodOfTimer[MOCK_PWM_MCPWM_CHANNELS];
static int s_mcpwmTimerOfOperator[MOCK_PWM_MCPWM_OPERATORS];

static mock_obj_t s_timers[MOCK_PWM_MCPWM_CHANNELS];
static mock_obj_t s_operators[MOCK_PWM_MCPWM_CHANNELS];
static mock_obj_t s_comparators[MOCK_PWM_MCPWM_CHANNELS];
static mock_obj_t s_generators[MOCK_PWM_MCPWM_CHANNELS];

static int s_ledcStops;
static int s_gpioResets;
static int s_pulseWrites;
static uint32_t s_ledcDutySnapshot[MOCK_PWM_LEDC_CHANNELS];
static bool s_gpioSeen[32];

static bool s_failLedcTimer;
static uint8_t s_failLedcChannels;
static bool s_failMcpwm;
static bool s_failMcpwmUsed;

static int objectIndex(const mock_obj_t *objects, int count, const void *handle)
{
    for (int i = 0; i < count; i++) {
        if (&objects[i] == handle) {
            return objects[i].index;
        }
    }
    return -1;
}

static mock_obj_t *freeObject(mock_obj_t *objects, int count)
{
    for (int i = 0; i < count; i++) {
        if (!objects[i].used) {
            objects[i].used = true;
            return &objects[i];
        }
    }
    return NULL;
}

void mockPwmReset(void)
{
    memset(s_ledcConfigured, 0, sizeof(s_ledcConfigured));
    memset(s_ledcEnabled, 0, sizeof(s_ledcEnabled));
    memset(s_ledcPin, 0, sizeof(s_ledcPin));
    memset(s_ledcDuty, 0, sizeof(s_ledcDuty));
    memset(s_ledcTimerOfChannel, 0xFF, sizeof(s_ledcTimerOfChannel));
    memset(s_ledcTimerConfigured, 0, sizeof(s_ledcTimerConfigured));
    memset(s_ledcTimerPaused, 0, sizeof(s_ledcTimerPaused));
    memset(s_ledcFrequency, 0, sizeof(s_ledcFrequency));
    memset(s_ledcResolution, 0, sizeof(s_ledcResolution));
    memset(s_mcpwmConfigured, 0, sizeof(s_mcpwmConfigured));
    memset(s_mcpwmPin, 0, sizeof(s_mcpwmPin));
    memset(s_mcpwmCompare, 0, sizeof(s_mcpwmCompare));
    memset(s_mcpwmOperatorOfChannel, 0xFF, sizeof(s_mcpwmOperatorOfChannel));
    memset(s_mcpwmRunning, 0, sizeof(s_mcpwmRunning));
    memset(s_mcpwmPeriodOfTimer, 0, sizeof(s_mcpwmPeriodOfTimer));
    memset(s_mcpwmTimerOfOperator, 0xFF, sizeof(s_mcpwmTimerOfOperator));
    memset(s_timers, 0, sizeof(s_timers));
    memset(s_operators, 0, sizeof(s_operators));
    memset(s_comparators, 0, sizeof(s_comparators));
    memset(s_generators, 0, sizeof(s_generators));
    memset(s_gpioSeen, 0, sizeof(s_gpioSeen));
    memset(&LEDC, 0, sizeof(LEDC));
    memset(s_ledcDutySnapshot, 0, sizeof(s_ledcDutySnapshot));
    s_ledcStops = 0;
    s_gpioResets = 0;
    s_pulseWrites = 0;
    s_failLedcTimer = false;
    s_failLedcChannels = 0;
    s_failMcpwm = false;
    s_failMcpwmUsed = false;
}

void mockPwmFailLedcTimer(void)
{
    s_failLedcTimer = true;
}

void mockPwmFailLedcChannel(uint8_t channel)
{
    if (channel < MOCK_PWM_LEDC_CHANNELS) {
        s_failLedcChannels |= (uint8_t)(1U << channel);
    }
}

void mockPwmFailMcpwm(void)
{
    s_failMcpwm = true;
}

bool mockPwmConfiguredLedc(uint8_t channel)
{
    return channel < MOCK_PWM_LEDC_CHANNELS && s_ledcConfigured[channel];
}

bool mockPwmLedcEnabled(uint8_t channel)
{
    return channel < MOCK_PWM_LEDC_CHANNELS && s_ledcEnabled[channel];
}

bool mockPwmLedcTimerPaused(uint8_t timer)
{
    return timer < MOCK_PWM_LEDC_TIMERS && s_ledcTimerPaused[timer];
}

int mockPwmLedcPin(uint8_t channel)
{
    return channel < MOCK_PWM_LEDC_CHANNELS ? s_ledcPin[channel] : -1;
}

uint32_t mockPwmLedcDuty(uint8_t channel)
{
    if (channel >= MOCK_PWM_LEDC_CHANNELS) {
        return 0;
    }
    return LEDC.channel_group[0].channel[channel].duty.duty >> 4;
}

int mockPwmLedcTimerIndex(uint8_t channel)
{
    return channel < MOCK_PWM_LEDC_CHANNELS ? s_ledcTimerOfChannel[channel] : -1;
}

bool mockPwmLedcTimerConfigured(uint8_t timer)
{
    return timer < MOCK_PWM_LEDC_TIMERS && s_ledcTimerConfigured[timer];
}

uint32_t mockPwmLedcFrequency(uint8_t timer)
{
    return mockPwmLedcTimerConfigured(timer) ? s_ledcFrequency[timer] : 0;
}

uint8_t mockPwmLedcResolution(uint8_t timer)
{
    return mockPwmLedcTimerConfigured(timer) ? s_ledcResolution[timer] : 0;
}

bool mockPwmConfiguredMcpwm(uint8_t index)
{
    return index < MOCK_PWM_MCPWM_CHANNELS && s_mcpwmConfigured[index];
}

int mockPwmMcpwmPin(uint8_t index)
{
    return index < MOCK_PWM_MCPWM_CHANNELS ? s_mcpwmPin[index] : -1;
}

uint32_t mockPwmMcpwmCompare(uint8_t index)
{
    return index < MOCK_PWM_MCPWM_CHANNELS ? s_mcpwmCompare[index] : 0;
}

bool mockPwmMcpwmRunning(uint8_t index)
{
    int operatorIndex;
    int timerIndex;

    if (index >= MOCK_PWM_MCPWM_CHANNELS) {
        return false;
    }
    operatorIndex = s_mcpwmOperatorOfChannel[index];
    if (operatorIndex < 0 || operatorIndex >= MOCK_PWM_MCPWM_OPERATORS) {
        return false;
    }
    timerIndex = s_mcpwmTimerOfOperator[operatorIndex];
    return timerIndex >= 0 && s_mcpwmRunning[timerIndex];
}

int mockPwmMcpwmTimerIndex(uint8_t index)
{
    return index < MOCK_PWM_MCPWM_CHANNELS ? s_mcpwmOperatorOfChannel[index]
                                           : -1;
}

uint32_t mockPwmMcpwmPeriodTicks(uint8_t index)
{
    int operatorIndex;
    int timerIndex;

    if (index >= MOCK_PWM_MCPWM_CHANNELS) {
        return 0;
    }
    operatorIndex = s_mcpwmOperatorOfChannel[index];
    if (operatorIndex < 0 || operatorIndex >= MOCK_PWM_MCPWM_OPERATORS) {
        return 0;
    }
    timerIndex = s_mcpwmTimerOfOperator[operatorIndex];
    return timerIndex >= 0 ? s_mcpwmPeriodOfTimer[timerIndex] : 0;
}

int mockPwmPulseWrites(void)
{
    int writes = s_pulseWrites;

    for (uint8_t ch = 0; ch < MOCK_PWM_LEDC_CHANNELS; ch++) {
        if (mockPwmLedcDuty(ch) != s_ledcDutySnapshot[ch]) {
            writes++;
        }
    }
    return writes;
}

void mockPwmResetPulseWrites(void)
{
    s_pulseWrites = 0;
    for (uint8_t ch = 0; ch < MOCK_PWM_LEDC_CHANNELS; ch++) {
        s_ledcDutySnapshot[ch] = mockPwmLedcDuty(ch);
    }
}

int mockPwmLedcStops(void)
{
    return s_ledcStops;
}

int mockPwmGpioResets(void)
{
    return s_gpioResets;
}

bool mockPwmGpioResetSeen(int pin)
{
    return pin >= 0 && pin < 32 && s_gpioSeen[pin];
}

esp_err_t gpio_reset_pin(gpio_num_t pin)
{
    if (pin >= 0 && pin < 32) {
        s_gpioSeen[pin] = true;
    }
    for (uint8_t ch = 0; ch < MOCK_PWM_LEDC_CHANNELS; ch++) {
        if (s_ledcConfigured[ch] && s_ledcPin[ch] == (int)pin) {
            s_ledcConfigured[ch] = false;
            s_ledcEnabled[ch] = false;
            s_ledcPin[ch] = 0;
            s_ledcDuty[ch] = 0;
            LEDC.channel_group[0].channel[ch].duty.duty = 0;
        }
    }
    s_gpioResets++;
    return ESP_OK;
}

esp_err_t ledc_timer_config(const ledc_timer_config_t *config)
{
    if (s_failLedcTimer) {
        return ESP_FAIL;
    }
    if (config->timer_num >= 0 && config->timer_num < MOCK_PWM_LEDC_TIMERS) {
        uint8_t timer = (uint8_t)config->timer_num;

        s_ledcTimerConfigured[timer] = true;
        s_ledcTimerPaused[timer] = false;
        s_ledcFrequency[timer] = config->freq_hz;
        s_ledcResolution[timer] = (uint8_t)config->duty_resolution;
    }
    return ESP_OK;
}

esp_err_t ledc_timer_pause(ledc_mode_t speed_mode, ledc_timer_t timer_sel)
{
    (void)speed_mode;
    if (timer_sel >= 0 && timer_sel < MOCK_PWM_LEDC_TIMERS) {
        s_ledcTimerPaused[timer_sel] = true;
    }
    return ESP_OK;
}

esp_err_t ledc_timer_resume(ledc_mode_t speed_mode, ledc_timer_t timer_sel)
{
    (void)speed_mode;
    if (timer_sel >= 0 && timer_sel < MOCK_PWM_LEDC_TIMERS) {
        s_ledcTimerPaused[timer_sel] = false;
    }
    return ESP_OK;
}

esp_err_t ledc_timer_rst(ledc_mode_t speed_mode, ledc_timer_t timer_sel)
{
    (void)speed_mode;
    (void)timer_sel;
    return ESP_OK;
}

esp_err_t ledc_channel_config(const ledc_channel_config_t *config)
{
    if (config->channel >= 0 && config->channel < MOCK_PWM_LEDC_CHANNELS) {
        uint8_t channel = (uint8_t)config->channel;
        if ((s_failLedcChannels & (1U << channel)) != 0) {
            return ESP_FAIL;
        }
        s_ledcConfigured[channel] = true;
        s_ledcEnabled[channel] = true;
        s_ledcPin[channel] = config->gpio_num;
        s_ledcDuty[channel] = config->duty;
        LEDC.channel_group[0].channel[channel].duty.duty =
            config->duty << 4;
        s_ledcTimerOfChannel[channel] = (int)config->timer_sel;
    }
    return ESP_OK;
}

esp_err_t ledc_set_duty(ledc_mode_t speed_mode, ledc_channel_t channel, uint32_t duty)
{
    (void)speed_mode;
    s_pulseWrites++;
    if (channel >= 0 && channel < MOCK_PWM_LEDC_CHANNELS) {
        s_ledcDuty[channel] = duty;
        LEDC.channel_group[0].channel[channel].duty.duty = duty << 4;
    }
    return ESP_OK;
}

esp_err_t ledc_update_duty(ledc_mode_t speed_mode, ledc_channel_t channel)
{
    (void)speed_mode;
    if (channel >= 0 && channel < MOCK_PWM_LEDC_CHANNELS) {
        s_ledcEnabled[channel] = true;
    }
    return ESP_OK;
}

esp_err_t ledc_stop(ledc_mode_t speed_mode, ledc_channel_t channel, uint32_t idle_level)
{
    (void)speed_mode;
    (void)idle_level;
    if (channel >= 0 && channel < MOCK_PWM_LEDC_CHANNELS) {
        s_ledcEnabled[channel] = false;
        s_ledcDuty[channel] = 0;
        LEDC.channel_group[0].channel[channel].duty.duty = 0;
        s_ledcStops++;
    }
    return ESP_OK;
}

esp_err_t mcpwm_new_timer(const mcpwm_timer_config_t *config,
                          mcpwm_timer_handle_t *ret_timer)
{
    if (s_failMcpwm && !s_failMcpwmUsed) {
        s_failMcpwmUsed = true;
        return ESP_FAIL;
    }
    mock_obj_t *object = freeObject(s_timers, MOCK_PWM_MCPWM_CHANNELS);
    if (object == NULL) {
        return ESP_FAIL;
    }
    object->index = (uint8_t)(object - s_timers);
    s_mcpwmPeriodOfTimer[object->index] = config->period_ticks;
    *ret_timer = object;
    return ESP_OK;
}

esp_err_t mcpwm_del_timer(mcpwm_timer_handle_t timer)
{
    for (int i = 0; i < MOCK_PWM_MCPWM_CHANNELS; i++) {
        if (&s_timers[i] == timer) {
            s_mcpwmRunning[i] = false;
            s_timers[i].used = false;
        }
    }
    return ESP_OK;
}

esp_err_t mcpwm_timer_enable(mcpwm_timer_handle_t timer)
{
    (void)timer;
    return ESP_OK;
}

esp_err_t mcpwm_timer_disable(mcpwm_timer_handle_t timer)
{
    int index = objectIndex(s_timers, MOCK_PWM_MCPWM_CHANNELS, timer);
    if (index >= 0) {
        s_mcpwmRunning[index] = false;
    }
    return ESP_OK;
}

esp_err_t mcpwm_timer_start_stop(mcpwm_timer_handle_t timer,
                                mcpwm_timer_start_stop_cmd_t command)
{
    int index = objectIndex(s_timers, MOCK_PWM_MCPWM_CHANNELS, timer);
    if (index >= 0) {
        s_mcpwmRunning[index] = command == MCPWM_TIMER_START_NO_STOP;
    }
    return ESP_OK;
}

esp_err_t mcpwm_new_operator(const mcpwm_operator_config_t *config,
                            mcpwm_oper_handle_t *ret_oper)
{
    (void)config;
    mock_obj_t *object = freeObject(s_operators, MOCK_PWM_MCPWM_CHANNELS);
    if (object == NULL) {
        return ESP_FAIL;
    }
    object->index = (uint8_t)(object - s_operators);
    *ret_oper = object;
    return ESP_OK;
}

esp_err_t mcpwm_del_operator(mcpwm_oper_handle_t oper)
{
    for (int i = 0; i < MOCK_PWM_MCPWM_CHANNELS; i++) {
        if (&s_operators[i] == oper) {
            s_operators[i].used = false;
        }
    }
    return ESP_OK;
}

esp_err_t mcpwm_operator_connect_timer(mcpwm_oper_handle_t oper,
                                       mcpwm_timer_handle_t timer)
{
    int operatorIndex = objectIndex(s_operators, MOCK_PWM_MCPWM_CHANNELS, oper);
    int timerIndex = objectIndex(s_timers, MOCK_PWM_MCPWM_CHANNELS, timer);

    if (operatorIndex >= 0 && operatorIndex < MOCK_PWM_MCPWM_OPERATORS &&
        timerIndex >= 0) {
        s_mcpwmTimerOfOperator[operatorIndex] = timerIndex;
    }
    return ESP_OK;
}

/*
 * The generator/comparator slot inside an operator is derived from the
 * objects currently alive on that operator (not from a monotonic counter), so
 * a deinit/re-init cycle maps back onto channel indices 0..5.
 */
static uint8_t objectSlotOfOperator(const mock_obj_t *objects,
                                    uint8_t operatorIndex)
{
    uint8_t slot = 0;

    for (int i = 0; i < MOCK_PWM_MCPWM_CHANNELS; i++) {
        if (objects[i].used &&
            objects[i].index % MOCK_PWM_MCPWM_OPERATORS == operatorIndex) {
            slot++;
        }
    }
    return slot;
}

esp_err_t mcpwm_new_comparator(mcpwm_oper_handle_t oper,
                               const mcpwm_comparator_config_t *config,
                               mcpwm_cmpr_handle_t *ret_cmpr)
{
    (void)config;
    int operatorIndex = objectIndex(s_operators, MOCK_PWM_MCPWM_CHANNELS, oper);
    uint8_t channel = 0;
    mock_obj_t *object;

    if (operatorIndex >= 0 && operatorIndex < MOCK_PWM_MCPWM_OPERATORS) {
        uint8_t slot = objectSlotOfOperator(s_comparators,
                                            (uint8_t)operatorIndex);

        channel = (uint8_t)(slot * MOCK_PWM_MCPWM_OPERATORS +
                            (uint8_t)operatorIndex);
        channel = channel < MOCK_PWM_MCPWM_CHANNELS ? channel : 0;
    }
    object = freeObject(s_comparators, MOCK_PWM_MCPWM_CHANNELS);
    if (object == NULL) {
        return ESP_FAIL;
    }
    object->index = channel;
    if (operatorIndex >= 0 && operatorIndex < MOCK_PWM_MCPWM_OPERATORS) {
        s_mcpwmOperatorOfChannel[channel] = operatorIndex;
    }
    *ret_cmpr = object;
    return ESP_OK;
}

esp_err_t mcpwm_del_comparator(mcpwm_cmpr_handle_t cmpr)
{
    for (int i = 0; i < MOCK_PWM_MCPWM_CHANNELS; i++) {
        if (&s_comparators[i] == cmpr) {
            s_comparators[i].used = false;
        }
    }
    return ESP_OK;
}

esp_err_t mcpwm_comparator_set_compare_value(mcpwm_cmpr_handle_t cmpr,
                                             uint32_t cmp_ticks)
{
    int index = objectIndex(s_comparators, MOCK_PWM_MCPWM_CHANNELS, cmpr);
    s_pulseWrites++;
    if (index >= 0) {
        s_mcpwmCompare[index] = cmp_ticks;
    }
    return ESP_OK;
}

esp_err_t mcpwm_new_generator(mcpwm_oper_handle_t oper,
                              const mcpwm_generator_config_t *config,
                              mcpwm_gen_handle_t *ret_gen)
{
    int operatorIndex = objectIndex(s_operators, MOCK_PWM_MCPWM_CHANNELS, oper);
    uint8_t channel = 0;
    mock_obj_t *object;

    if (operatorIndex >= 0 && operatorIndex < MOCK_PWM_MCPWM_OPERATORS) {
        uint8_t slot = objectSlotOfOperator(s_generators,
                                            (uint8_t)operatorIndex);

        channel = (uint8_t)(slot * MOCK_PWM_MCPWM_OPERATORS +
                            (uint8_t)operatorIndex);
        channel = channel < MOCK_PWM_MCPWM_CHANNELS ? channel : 0;
    }
    object = freeObject(s_generators, MOCK_PWM_MCPWM_CHANNELS);
    if (object == NULL) {
        return ESP_FAIL;
    }
    object->index = channel;
    if (operatorIndex >= 0 && operatorIndex < MOCK_PWM_MCPWM_OPERATORS) {
        s_mcpwmOperatorOfChannel[channel] = operatorIndex;
        s_mcpwmConfigured[channel] = true;
        s_mcpwmPin[channel] = config->gen_gpio_num;
    }
    *ret_gen = object;
    return ESP_OK;
}

esp_err_t mcpwm_del_generator(mcpwm_gen_handle_t gen)
{
    for (int i = 0; i < MOCK_PWM_MCPWM_CHANNELS; i++) {
        if (&s_generators[i] == gen) {
            s_mcpwmConfigured[s_generators[i].index] = false;
            s_generators[i].used = false;
        }
    }
    return ESP_OK;
}

esp_err_t mcpwm_generator_set_action_on_timer_event(
    mcpwm_gen_handle_t gen, int action)
{
    (void)gen;
    (void)action;
    return ESP_OK;
}

esp_err_t mcpwm_generator_set_action_on_compare_event(
    mcpwm_gen_handle_t gen, int action)
{
    (void)gen;
    (void)action;
    return ESP_OK;
}

esp_err_t mcpwm_generator_set_force_level(mcpwm_gen_handle_t gen,
                                          int level, bool hold_on)
{
    (void)gen;
    (void)level;
    (void)hold_on;
    return ESP_OK;
}
