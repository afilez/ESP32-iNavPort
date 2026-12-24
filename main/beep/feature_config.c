#include "beep/feature_config.h"

#include "config/param.h"
#include "config/port_config.h"

#include <stdio.h>

extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));
extern bool rcOutputReconfigurePwm(void) __attribute__((weak));

#define FEATURE_PIN_UNBOUND 255
#define FEATURE_BEEPER_PARAM     "feature_beeper"
#define FEATURE_BEEPER_PIN_PARAM "beeper_pin"
#define FEATURE_STATUS_LED_PARAM "feature_status_led"

static bool s_beeperEnabled;
static int16_t s_beeperPin = FEATURE_PIN_UNBOUND;
static bool s_statusLedEnabled = true;
static bool s_initialized;
/* Live typed mirrors of the three requested parameters. */
static uint8_t s_requestedBeeper;
static uint8_t s_requestedBeeperPin = FEATURE_PIN_UNBOUND;
static uint8_t s_requestedStatusLed = 1u;

static void logError(const char *text)
{
    if (fcLogPrintf != NULL) {
        fcLogPrintf("%s\n", text);
    }
}

static void bindParams(void)
{
    (void)paramBind(FEATURE_BEEPER_PARAM, &s_requestedBeeper);
    (void)paramBind(FEATURE_BEEPER_PIN_PARAM, &s_requestedBeeperPin);
    (void)paramBind(FEATURE_STATUS_LED_PARAM, &s_requestedStatusLed);
}

static bool fail(char *err, size_t errLen, const char *text)
{
    if (err != NULL && errLen > 0u) {
        (void)snprintf(err, errLen, "%s", text);
    }
    return false;
}

static void readRequested(bool *beeper, int16_t *pin, bool *statusLed)
{
    *beeper = s_requestedBeeper != 0u;
    *pin = (int16_t)s_requestedBeeperPin;
    *statusLed = s_requestedStatusLed != 0u;
}

bool featureConfigInit(void)
{
    bool beeper = false;
    bool statusLed = true;
    int16_t pin = FEATURE_PIN_UNBOUND;

    bindParams();
    readRequested(&beeper, &pin, &statusLed);
    s_initialized = true;
    s_statusLedEnabled = statusLed;

    if (beeper && pin == FEATURE_PIN_UNBOUND) {
        s_beeperEnabled = false;
        s_beeperPin = FEATURE_PIN_UNBOUND;
        logError("No beeper hardware: beeper_pin is unbound");
        return false;
    }

    s_beeperEnabled = beeper;
    s_beeperPin = pin;
    return true;
}

bool featureConfigPrepareSave(bool armed, char *err, size_t errLen)
{
    bool beeper = false;
    bool statusLed = true;
    bool changed;
    bool oldBeeper;
    bool oldStatusLed;
    int16_t pin = FEATURE_PIN_UNBOUND;
    int16_t oldPin;

    if (!s_initialized) {
        (void)featureConfigInit();
    }

    readRequested(&beeper, &pin, &statusLed);
    changed = beeper != s_beeperEnabled || pin != s_beeperPin ||
              statusLed != s_statusLedEnabled;
    if (!changed) {
        return true;
    }
    if (armed) {
        return fail(err, errLen, "Features are locked while armed");
    }
    if (beeper && pin == FEATURE_PIN_UNBOUND) {
        return fail(err, errLen,
                    "No beeper hardware: beeper_pin is unbound");
    }
    if (beeper) {
        pinResourceUsage_t usage;

        pinResourceCaptureUsage(&usage);
        if (!pinResourcePinAvailable(&usage, pin)) {
            return fail(err, errLen, "beeper_pin is owned by another resource");
        }
    }

    oldBeeper = s_beeperEnabled;
    oldPin = s_beeperPin;
    oldStatusLed = s_statusLedEnabled;

    s_beeperEnabled = beeper;
    s_beeperPin = pin;
    s_statusLedEnabled = statusLed;

    if (rcOutputReconfigurePwm != NULL && !rcOutputReconfigurePwm()) {
        s_beeperEnabled = oldBeeper;
        s_beeperPin = oldPin;
        s_statusLedEnabled = oldStatusLed;
        return fail(err, errLen, "PWM pool recompute was refused");
    }
    return true;
}

void featureConfigService(bool armed)
{
    bool beeper = false;
    bool statusLed = true;
    bool rejected = false;
    int16_t pin = FEATURE_PIN_UNBOUND;

    if (!s_initialized || !armed) {
        return;
    }

    readRequested(&beeper, &pin, &statusLed);
    if (beeper != s_beeperEnabled) {
        (void)paramSet(FEATURE_BEEPER_PARAM, s_beeperEnabled ? 1 : 0, NULL);
        rejected = true;
    }
    if (pin != s_beeperPin) {
        (void)paramSet(FEATURE_BEEPER_PIN_PARAM, s_beeperPin, NULL);
        rejected = true;
    }
    if (statusLed != s_statusLedEnabled) {
        (void)paramSet(FEATURE_STATUS_LED_PARAM, s_statusLedEnabled ? 1 : 0,
                       NULL);
        rejected = true;
    }
    if (rejected) {
        logError("Feature change rejected while armed");
    }
}

bool featureBeeperEnabled(void)
{
    return s_beeperEnabled;
}

bool featureBeeperBound(void)
{
    return s_beeperPin != FEATURE_PIN_UNBOUND;
}

int16_t featureBeeperPin(void)
{
    return s_beeperPin;
}

bool featureStatusLedEnabled(void)
{
    return s_statusLedEnabled;
}
