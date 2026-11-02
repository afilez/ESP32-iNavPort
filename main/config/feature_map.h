/*
 * iNav feature mask mapping over the project feature_* parameters.
 *
 * iNav keeps one featureConfig bitfield (fc/config.h:50-68); this project
 * persists each feature as its own parameter instead.  This module is the
 * single owner of the mask <-> parameter mapping, shared by MSP_SET_FEATURE
 * and the CLI `feature` command.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* iNav 6.0 src/main/fc/config.h:56. */
#define FEATURE_LED_STRIP (1u << 16)

/*
 * Clear and set only the parameters the mask can represent (feature_led_strip
 * today), leaving extension-only parameters untouched.  feature_beeper and
 * feature_status_led are CLI-only project extensions with no iNav mask bit, so
 * a mask round-trip must not destroy them.
 * Unknown bits are logged once and discarded, never fatal.
 */
bool featureApplyMask(uint32_t mask);

/* Mask built from the feature_* parameters; unknown bits are never reported. */
uint32_t featureCurrentMask(void);
