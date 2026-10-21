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

typedef struct {
    uint8_t channels;
    uint32_t frequencyHz;
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    const int8_t *pins;
} hal_pwm_config_t;

bool halPwmInit(const hal_pwm_config_t *cfg);
void halPwmSetPulseUs(uint8_t channel, uint16_t pulseUs);
void halPwmDeinit(void);
