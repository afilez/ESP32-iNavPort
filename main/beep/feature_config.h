/*
 * r70 annunciation configuration features.
 *
 * feature_beeper / beeper_pin and feature_status_led are PROJECT EXTENSIONS:
 * iNav 7.1.0-RC1 keeps the beeper and the indicator LED as TARGET features
 * (src/main/fc/config.h:40-71 has no FEATURE_BEEPER / FEATURE_STATUS_LED;
 * targets own the pins through BEEPER / BEEPER_PIN and LED0).  Here they are
 * runtime parameters so the pins can be released to the PWM pool.
 *
 * The module keeps the applied state and is the only place that enforces the
 * disarmed-only rule.  It does not drive a beeper: the board has none, so a
 * beeper enabled while beeper_pin is 255 is reported as an error.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Read the three parameters into the applied state.  Called once at boot,
 * before the PWM pool is computed.  Returns false when the stored
 * configuration asks for a beeper that is not bound. */
bool featureConfigInit(void);

/* Apply changed feature parameters before a save.  Rejects any change while
 * armed, an enabled beeper with an unbound or busy pin, and a refused PWM
 * pool recompute.  A rejected call leaves the applied state and parameters
 * untouched. */
bool featureConfigPrepareSave(bool armed, char *err, size_t errLen);

/* Low-rate guard: while armed, restore the feature parameters to the applied
 * state so a `set` during flight cannot take effect. */
void featureConfigService(bool armed);

bool featureBeeperEnabled(void);
bool featureBeeperBound(void);
int16_t featureBeeperPin(void);
bool featureStatusLedEnabled(void);
