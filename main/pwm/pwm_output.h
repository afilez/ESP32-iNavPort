#pragma once

#include <stdbool.h>
#include <stdint.h>

bool pwmOutputInit(void);
/*
 * Start hardware PWM generation after the output layer has preloaded its
 * disarmed pulses. pwmOutputInit() alone leaves all channels inactive.
 */
bool pwmOutputStart(void);
void pwmOutputSetAllUs(uint16_t pulseUs);
void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs);
void pwmOutputSetSlotUs(uint8_t slot, uint16_t pulseUs);
void pwmOutputDeinit(void);

/* Runtime pulse range. Defaults to TARGET_PWM_MIN_US/TARGET_PWM_MAX_US.
 * Accepted when 500 <= minUs < maxUs <= 2500; otherwise the previous range is
 * kept and false is returned. Safe to call before or after pwmOutputInit().
 * pwmOutputInit() applies pwm_min_us/pwm_max_us (C1) through this function and
 * falls back to 1000..2000 us when the stored pair is invalid. */
bool pwmOutputSetRange(uint16_t minUs, uint16_t maxUs);

/* Copy the active pulse range; NULL pointers are ignored. */
void pwmOutputGetRange(uint16_t *minUs, uint16_t *maxUs);

/* Resolve the motor protocol of one output slot.  An explicit non-zero slot
 * protocol wins; a motor slot with 0 inherits the motor_pwm_protocol parameter;
 * a servo slot is always STANDARD (0).  This is the only caller of
 * outputSlotProtocol().  Anything but STANDARD is refused by pwmOutputInit()
 * and by the per-slot write, with one log line per slot. */
uint8_t pwmOutputResolveProtocol(uint8_t slot);

/* Resolve the frame frequency of one output slot.  A non-zero slot frequency
 * wins; 0 follows the domain rate parameter (servo_pwm_rate / motor_pwm_rate,
 * E5), with 50 Hz / 400 Hz fallbacks when the parameter table is absent. */
uint16_t pwmOutputResolveFrequency(uint8_t slot);

/* Copy the most recently commanded pulses into out (<= maxChannels) and
 * return the copied count. Targets without PWM outputs return 0. */
uint8_t pwmOutputGetPulses(uint16_t *out, uint8_t maxChannels);
