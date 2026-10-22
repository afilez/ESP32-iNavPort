#include "rc_output.h"

#include "target_config.h"
#include "platform.h"

#include <stddef.h>

#if defined(TARGET_PWM_CHANNELS)

#include "pwm/pwm_output.h"

static const uint8_t s_channelMap[TARGET_PWM_CHANNELS] = TARGET_PWM_CHANNEL_MAP;
static bool s_armed;
static bool s_rearmRequired;
static bool s_failsafe;

static int pwmIndexForChannel(uint8_t channel)
{
    for (uint8_t i = 0; i < TARGET_PWM_CHANNELS; i++) {
        if (s_channelMap[i] == channel) {
            return (int)i;
        }
    }
    return -1;
}

static void setThrottleZero(void)
{
    int index = pwmIndexForChannel(TARGET_THROTTLE_CHANNEL);
    if (index >= 0) {
        pwmOutputSetChannelUs((uint8_t)index, TARGET_THROTTLE_ZERO_US);
    }
}

static void enterFailsafe(void)
{
    pwmOutputSetAllUs(TARGET_PWM_FAILSAFE_US);
    setThrottleZero();
    s_armed = false;
    s_rearmRequired = true;
    s_failsafe = true;
}

bool rcOutputInit(void)
{
    if (!pwmOutputInit()) {
        return false;
    }
    enterFailsafe();
    return true;
}

void rcOutputProcess(const rcChannels_t *channels)
{
    uint32_t now = platformMillis();
    bool linkValid = channels != NULL &&
                     channels->valid &&
                     (uint32_t)(now - channels->lastUpdateMs) <= TARGET_RC_FAILSAFE_MS;

    if (!linkValid) {
        if (!s_failsafe) {
            enterFailsafe();
        }
        return;
    }

    if (s_failsafe) {
        s_failsafe = false;
        s_armed = false;
        s_rearmRequired = true;
    }

    uint16_t armUs = channels->us[TARGET_ARM_CHANNEL - 1];
    if (s_rearmRequired) {
        if (armUs <= TARGET_ARM_THRESHOLD_US) {
            s_rearmRequired = false;
        }
        s_armed = false;
    } else {
        s_armed = armUs > TARGET_ARM_THRESHOLD_US;
    }

    int throttleIndex = pwmIndexForChannel(TARGET_THROTTLE_CHANNEL);
    for (uint8_t i = 0; i < TARGET_PWM_CHANNELS; i++) {
        uint8_t channel = s_channelMap[i];
        uint16_t pulseUs = RC_CHANNEL_CENTER_US;
        if (channel >= 1 && channel <= channels->count) {
            pulseUs = channels->us[channel - 1];
        }
        if ((int)i == throttleIndex && !s_armed) {
            pulseUs = TARGET_THROTTLE_ZERO_US;
        }
        pwmOutputSetChannelUs(i, pulseUs);
    }
}

bool rcOutputIsArmed(void)
{
    return s_armed;
}

#else

bool rcOutputInit(void) { return true; }
void rcOutputProcess(const rcChannels_t *channels) { (void)channels; }
bool rcOutputIsArmed(void) { return false; }

#endif
