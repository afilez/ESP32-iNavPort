#include "pwm_output.h"

#include <stddef.h>

#include "hal_pwm.h"
#include "target_config.h"

#define PWM_OUTPUT_RANGE_MIN_US 500u
#define PWM_OUTPUT_RANGE_MAX_US 2500u
#define PWM_OUTPUT_FALLBACK_MIN_US 1000u
#define PWM_OUTPUT_FALLBACK_MAX_US 2000u

/*
 * C1 and the logger are optional link dependencies: the PWM unit test target
 * links this module without the parameter table.  Weak references keep that
 * link valid; production images provide both symbols.
 */
extern bool paramGet(const char *name, int32_t *out) __attribute__((weak));
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

#if defined(TARGET_PWM_MIN_US)
#define PWM_OUTPUT_DEFAULT_MIN_US TARGET_PWM_MIN_US
#else
#define PWM_OUTPUT_DEFAULT_MIN_US 1000u
#endif

#if defined(TARGET_PWM_MAX_US)
#define PWM_OUTPUT_DEFAULT_MAX_US TARGET_PWM_MAX_US
#else
#define PWM_OUTPUT_DEFAULT_MAX_US 2000u
#endif

static uint16_t s_rangeMinUs = PWM_OUTPUT_DEFAULT_MIN_US;
static uint16_t s_rangeMaxUs = PWM_OUTPUT_DEFAULT_MAX_US;

static bool rangeValid(uint16_t minUs, uint16_t maxUs)
{
    return minUs >= PWM_OUTPUT_RANGE_MIN_US &&
           maxUs <= PWM_OUTPUT_RANGE_MAX_US &&
           minUs < maxUs;
}

static uint16_t clampToRange(uint16_t pulseUs)
{
    if (pulseUs < s_rangeMinUs) {
        return s_rangeMinUs;
    }
    if (pulseUs > s_rangeMaxUs) {
        return s_rangeMaxUs;
    }
    return pulseUs;
}

void pwmOutputGetRange(uint16_t *minUs, uint16_t *maxUs)
{
    if (minUs != NULL) {
        *minUs = s_rangeMinUs;
    }
    if (maxUs != NULL) {
        *maxUs = s_rangeMaxUs;
    }
}

#if defined(TARGET_PWM_CHANNELS)

static const int8_t s_pins[TARGET_PWM_CHANNELS] = TARGET_PWM_PINS;
static uint16_t s_pulseUs[TARGET_PWM_CHANNELS];
static bool s_initialized;
static bool s_rangeFallbackLogged;

static bool readParamRange(uint16_t *minUs, uint16_t *maxUs)
{
    int32_t minValue = 0;
    int32_t maxValue = 0;

    if (!paramGet("pwm_min_us", &minValue) ||
        !paramGet("pwm_max_us", &maxValue)) {
        return false;
    }
    if (minValue < (int32_t)PWM_OUTPUT_RANGE_MIN_US ||
        minValue > (int32_t)PWM_OUTPUT_RANGE_MAX_US ||
        maxValue < (int32_t)PWM_OUTPUT_RANGE_MIN_US ||
        maxValue > (int32_t)PWM_OUTPUT_RANGE_MAX_US ||
        minValue >= maxValue) {
        return false;
    }
    *minUs = (uint16_t)minValue;
    *maxUs = (uint16_t)maxValue;
    return true;
}

static void applyParamRange(void)
{
    uint16_t minUs = 0;
    uint16_t maxUs = 0;

    if (paramGet == NULL) {
        return;
    }
    if (readParamRange(&minUs, &maxUs)) {
        (void)pwmOutputSetRange(minUs, maxUs);
        return;
    }

    (void)pwmOutputSetRange(PWM_OUTPUT_FALLBACK_MIN_US,
                            PWM_OUTPUT_FALLBACK_MAX_US);
    if (!s_rangeFallbackLogged && fcLogPrintf != NULL) {
        s_rangeFallbackLogged = true;
        fcLogPrintf("pwm: invalid pwm_min_us/pwm_max_us, using 1000..2000 us\n");
    }
}


static bool startHal(void)
{
    hal_pwm_config_t config = {
        .channels = TARGET_PWM_CHANNELS,
        .frequencyHz = TARGET_PWM_FREQ_HZ,
        .minPulseUs = s_rangeMinUs,
        .maxPulseUs = s_rangeMaxUs,
        .pins = s_pins,
    };

    if (!halPwmInit(&config)) {
        s_initialized = false;
        return false;
    }
    s_initialized = true;
    return true;
}

bool pwmOutputSetRange(uint16_t minUs, uint16_t maxUs)
{
    uint16_t previousMinUs = s_rangeMinUs;
    uint16_t previousMaxUs = s_rangeMaxUs;

    if (!rangeValid(minUs, maxUs)) {
        return false;
    }

    s_rangeMinUs = minUs;
    s_rangeMaxUs = maxUs;

    if (s_initialized) {
        for (uint8_t ch = 0; ch < TARGET_PWM_CHANNELS; ch++) {
            s_pulseUs[ch] = clampToRange(s_pulseUs[ch]);
        }
        if (!startHal()) {
            s_rangeMinUs = previousMinUs;
            s_rangeMaxUs = previousMaxUs;
            return false;
        }
        for (uint8_t ch = 0; ch < TARGET_PWM_CHANNELS; ch++) {
            halPwmSetPulseUs(ch, s_pulseUs[ch]);
        }
    }

    return true;
}

bool pwmOutputInit(void)
{
    applyParamRange();
    if (!startHal()) {
        return false;
    }
    pwmOutputSetAllUs(TARGET_PWM_SAFE_US);
    return true;
}

void pwmOutputSetAllUs(uint16_t pulseUs)
{
    for (uint8_t ch = 0; ch < TARGET_PWM_CHANNELS; ch++) {
        pwmOutputSetChannelUs(ch, pulseUs);
    }
}

void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs)
{
    pulseUs = clampToRange(pulseUs);
    if (channel < TARGET_PWM_CHANNELS) {
        s_pulseUs[channel] = pulseUs;
    }
    halPwmSetPulseUs(channel, pulseUs);
}

void pwmOutputDeinit(void)
{
    halPwmDeinit();
    s_initialized = false;
}

uint8_t pwmOutputGetPulses(uint16_t *out, uint8_t maxChannels)
{
    uint8_t count = 0;

    if (out == NULL) {
        return 0;
    }
    while (count < TARGET_PWM_CHANNELS && count < maxChannels) {
        out[count] = s_pulseUs[count];
        count++;
    }
    return count;
}

#else

bool pwmOutputSetRange(uint16_t minUs, uint16_t maxUs)
{
    if (!rangeValid(minUs, maxUs)) {
        return false;
    }
    s_rangeMinUs = minUs;
    s_rangeMaxUs = maxUs;
    return true;
}

bool pwmOutputInit(void) { return true; }
void pwmOutputSetAllUs(uint16_t pulseUs) { (void)pulseUs; }
void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs)
{
    (void)channel;
    (void)pulseUs;
}
void pwmOutputDeinit(void) {}
uint8_t pwmOutputGetPulses(uint16_t *out, uint8_t maxChannels)
{
    (void)out;
    (void)maxChannels;
    return 0;
}

#endif
