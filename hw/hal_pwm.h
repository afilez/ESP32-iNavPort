/*
 * PWM Hardware Abstraction Layer.
 *
 * Platform-independent servo/ESC pulse output. Channel numbering is fixed by
 * the caller; the HAL decides which peripheral drives each channel.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define HAL_PWM_MAX_CHANNELS 12

/*
 * One output slot: the pin and the frame frequency requested for that output.
 * The current ESP32-C6 backend groups LEDC slots by frequency, one timer per
 * distinct frequency (four timers, so at most four groups, shared by channels
 * 0..5); MCPWM slots are pinned to operator (channel - 6) % 3, one period per
 * operator, so at most three distinct frequencies over channels 6..11.  A
 * group that cannot be expressed is rejected by halPwmInit.
 */
typedef struct {
    int8_t pin;
    uint16_t frequencyHz;
} hal_pwm_output_t;

_Static_assert(sizeof(hal_pwm_output_t) == 4,
               "hal_pwm_output_t must stay 4 bytes");

typedef struct {
    uint8_t channels;              /* number of valid entries in outputs */
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    const hal_pwm_output_t *outputs;
} hal_pwm_config_t;

/*
 * Configure channels and pins with PWM generation held inactive. Pulses set
 * before halPwmStart() are preloaded and are not emitted until that call.
 */
bool halPwmInit(const hal_pwm_config_t *cfg);
void halPwmSetPulseUs(uint8_t channel, uint16_t pulseUs);
bool halPwmStart(void);
void halPwmDeinit(void);
