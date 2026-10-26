#pragma once

#include <stdbool.h>
#include <stdint.h>

bool pwmOutputInit(void);
void pwmOutputSetAllUs(uint16_t pulseUs);
void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs);
void pwmOutputDeinit(void);

/* Runtime pulse range. Defaults to TARGET_PWM_MIN_US/TARGET_PWM_MAX_US.
 * Accepted when 500 <= minUs < maxUs <= 2500; otherwise the previous range is
 * kept and false is returned. Safe to call before or after pwmOutputInit().
 * pwmOutputInit() applies pwm_min_us/pwm_max_us (C1) through this function and
 * falls back to 1000..2000 us when the stored pair is invalid. */
bool pwmOutputSetRange(uint16_t minUs, uint16_t maxUs);

/* Copy the active pulse range; NULL pointers are ignored. */
void pwmOutputGetRange(uint16_t *minUs, uint16_t *maxUs);

/* Copy the most recently commanded pulses into out (<= maxChannels) and
 * return the copied count. Targets without PWM outputs return 0. */
uint8_t pwmOutputGetPulses(uint16_t *out, uint8_t maxChannels);
