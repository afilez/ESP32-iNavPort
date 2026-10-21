#include "pwm_output.h"

#include "hal_pwm.h"
#include "target_config.h"

#if defined(TARGET_PWM_CHANNELS)

static const int8_t s_pins[TARGET_PWM_CHANNELS] = TARGET_PWM_PINS;

bool pwmOutputInit(void)
{
    hal_pwm_config_t config = {
        .channels = TARGET_PWM_CHANNELS,
        .frequencyHz = TARGET_PWM_FREQ_HZ,
        .minPulseUs = TARGET_PWM_MIN_US,
        .maxPulseUs = TARGET_PWM_MAX_US,
        .pins = s_pins,
    };
    if (!halPwmInit(&config)) {
        return false;
    }
    pwmOutputSetAllUs(TARGET_PWM_SAFE_US);
    return true;
}

void pwmOutputSetAllUs(uint16_t pulseUs)
{
    for (uint8_t ch = 0; ch < TARGET_PWM_CHANNELS; ch++) {
        halPwmSetPulseUs(ch, pulseUs);
    }
}

void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs)
{
    halPwmSetPulseUs(channel, pulseUs);
}

void pwmOutputDeinit(void)
{
    halPwmDeinit();
}

#else

bool pwmOutputInit(void) { return true; }
void pwmOutputSetAllUs(uint16_t pulseUs) { (void)pulseUs; }
void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs)
{
    (void)channel;
    (void)pulseUs;
}
void pwmOutputDeinit(void) {}

#endif
