#include "status_led.h"

#include "hal_gpio_led.h"

#if defined(ESP_PLATFORM) || defined(CONFIG_TARGET_FC_C6_GY87) ||          \
    defined(CONFIG_TARGET_FC_S3_GY87) || defined(CONFIG_TARGET_FC_C6_NOGYRO)
#include "target_config.h"
#endif

#if defined(TARGET_OUTPUT_MODEL_CANDIDATE_S) && TARGET_OUTPUT_MODEL_CANDIDATE_S
#include "config/param.h"
#include "pwm/output_candidate.h"

#ifndef TARGET_FEATURE_STATUS_LED_DEFAULT
#define TARGET_FEATURE_STATUS_LED_DEFAULT 1
#endif

extern bool outputModelRefresh(void) __attribute__((weak));
extern bool outputModelCandidatePinClaimedBy(int8_t pin, uint8_t claim)
    __attribute__((weak));
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern bool rcOutputReconfigurePwm(void) __attribute__((weak));
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));
#endif

#define STATUS_LED_BOOT_MS          200u
#define STATUS_LED_BLINK_HALF_MS    100u
#define STATUS_LED_SLOW_HALF_MS     500u
#define STATUS_LED_PULSE_MS         100u
#define STATUS_LED_PULSE_GAP_MS     500u
#define STATUS_LED_PULSE_STEP_MS    (STATUS_LED_PULSE_MS + STATUS_LED_PULSE_GAP_MS)
#define STATUS_LED_NO_FIX_PULSES    2u
#define STATUS_LED_ERROR_PULSES     3u

static statusLedState_t s_state = STATUS_LED_BOOT;
static uint8_t s_brightness = 255u;
static bool s_enabled = true;
static int8_t s_pin = -1;
static bool s_initialized;
static bool s_levelValid;
static bool s_levelOn;

static statusLedState_t s_patternState = STATUS_LED_STATE_COUNT;
static uint32_t s_patternSinceMs;
static bool s_patternValid;

static bool pulseBurst(uint32_t elapsed, uint32_t pulses)
{
    uint32_t period = pulses * STATUS_LED_PULSE_STEP_MS;
    uint32_t phase = elapsed % period;

    return (phase % STATUS_LED_PULSE_STEP_MS) < STATUS_LED_PULSE_MS;
}

static bool patternLevel(statusLedState_t state, uint32_t elapsed)
{
    switch (state) {
    case STATUS_LED_BOOT:
        return elapsed < STATUS_LED_BOOT_MS;
    case STATUS_LED_DISARMED:
        return false;
    case STATUS_LED_ARMED:
        return true;
    case STATUS_LED_FAILSAFE:
        return (elapsed % (2u * STATUS_LED_BLINK_HALF_MS)) <
               STATUS_LED_BLINK_HALF_MS;
    case STATUS_LED_CALIBRATING:
        return (elapsed % (2u * STATUS_LED_SLOW_HALF_MS)) <
               STATUS_LED_SLOW_HALF_MS;
    case STATUS_LED_NO_FIX:
        return pulseBurst(elapsed, STATUS_LED_NO_FIX_PULSES);
    case STATUS_LED_ERROR:
        return pulseBurst(elapsed, STATUS_LED_ERROR_PULSES);
    case STATUS_LED_STATE_COUNT:
    default:
        return false;
    }
}

bool statusLedInit(int8_t pin)
{
    s_pin = pin;
    s_initialized = false;
    s_levelValid = false;
    s_patternValid = false;

    if (!halGpioLedInit(pin)) {
        if (pin < 0) {
            s_enabled = false;
        }
        return false;
    }

    s_initialized = true;
    return true;
}

void statusLedDeinit(void)
{
    halGpioLedDeinit();
    s_initialized = false;
    s_levelValid = false;
    s_patternValid = false;
    s_pin = -1;
}

#if defined(TARGET_OUTPUT_MODEL_CANDIDATE_S) && TARGET_OUTPUT_MODEL_CANDIDATE_S
static bool candidateFeatureRequested(void)
{
    int32_t value = 0;

    if (paramGet("feature_status_led", &value)) {
        return value != 0;
    }
    return TARGET_FEATURE_STATUS_LED_DEFAULT != 0;
}

static bool candidateArmed(void)
{
    return rcOutputIsArmed != NULL && rcOutputIsArmed();
}

static void candidateLog(const char *text)
{
    if (fcLogPrintf != NULL) {
        fcLogPrintf("%s\n", text);
    }
}

bool statusLedApplyCandidateFeature(void)
{
    if (!candidateFeatureRequested()) {
        if (s_initialized || s_pin >= 0) {
            if (candidateArmed()) {
                return false;
            }
            statusLedDeinit();
            if (outputModelRefresh == NULL || !outputModelRefresh()) {
                candidateLog("status LED release: candidate plan invalid");
                return false;
            }
            if (rcOutputReconfigurePwm != NULL) {
                (void)rcOutputReconfigurePwm();
            }
        }
        statusLedSetEnabled(false);
        return true;
    }

    if (s_initialized) {
        return true;
    }
    if (candidateArmed()) {
        return false;
    }
    if (outputModelRefresh == NULL || !outputModelRefresh() ||
        outputModelCandidatePinClaimedBy == NULL ||
        !outputModelCandidatePinClaimedBy(
            TARGET_STATUS_LED_GPIO,
            OUTPUT_CANDIDATE_CLAIM_STATUS_LED)) {
        candidateLog("status LED init refused: GPIO15 unavailable");
        statusLedSetEnabled(false);
        return false;
    }
    if (rcOutputReconfigurePwm != NULL) {
        (void)rcOutputReconfigurePwm();
    }
    if (!statusLedInit(TARGET_STATUS_LED_GPIO)) {
        statusLedDeinit();
        candidateLog("status LED init failed");
        return false;
    }
    return true;
}

bool statusLedSetFeatureEnabled(bool enabled)
{
    bool current = candidateFeatureRequested();

    if (current == enabled) {
        return statusLedApplyCandidateFeature();
    }
    if (candidateArmed()) {
        return false;
    }
    if (!paramSet("feature_status_led", enabled ? 1 : 0, NULL)) {
        return false;
    }
    if (enabled) {
        int32_t ledEnable = 0;

        if (paramGet("led_enable", &ledEnable)) {
            statusLedSetEnabled(ledEnable != 0);
        }
    }
    if (statusLedApplyCandidateFeature()) {
        return true;
    }
    (void)paramSet("feature_status_led", current ? 1 : 0, NULL);
    if (outputModelRefresh != NULL) {
        (void)outputModelRefresh();
    }
    if (current) {
        int32_t ledEnable = 0;

        if (paramGet("led_enable", &ledEnable)) {
            statusLedSetEnabled(ledEnable != 0);
        }
        (void)statusLedApplyCandidateFeature();
    } else {
        statusLedSetEnabled(false);
    }
    return false;
}
#endif

void statusLedSetState(statusLedState_t state)
{
    if ((unsigned)state >= (unsigned)STATUS_LED_STATE_COUNT) {
        return;
    }

    s_state = state;
}

void statusLedSetBrightness(uint8_t brightness)
{
    s_brightness = brightness;
}

void statusLedSetEnabled(bool enabled)
{
    s_enabled = enabled;
}

void statusLedTick(uint32_t nowMs)
{
    bool on = false;
    uint32_t elapsed;

    if (!s_initialized) {
        if (s_pin < 0 || !halGpioLedInit(s_pin)) {
            return;
        }
        s_initialized = true;
        s_levelValid = false;
        s_patternValid = false;
    }

    if (!s_patternValid || s_patternState != s_state) {
        s_patternState = s_state;
        s_patternSinceMs = nowMs;
        s_patternValid = true;
    }

    elapsed = nowMs - s_patternSinceMs;
    if (s_enabled && s_brightness != 0u) {
        on = patternLevel(s_state, elapsed);
    }

    if (s_levelValid && s_levelOn == on) {
        return;
    }

    halGpioLedWrite(on);
    s_levelOn = on;
    s_levelValid = true;
}
