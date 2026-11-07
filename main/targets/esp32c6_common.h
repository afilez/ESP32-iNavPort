/*
 * Macros shared by the ESP32-C6 target(s).
 *
 * Pins, ports, output slots and channel maps stay in the individual headers
 * under main/targets/.  Nothing is given a default here, so this header must
 * only be included by targets that define every macro below - a macro that is
 * absent from a branch must stay absent.
 */

#pragma once

#define TARGET_ARM_CHANNEL      5
#define TARGET_ARM_THRESHOLD_US 1500
#define TARGET_THROTTLE_CHANNEL 3

/* Build-time ESC type. 0 = unidirectional (zero 1000 us),
 * 1 = bidirectional (zero/neutral 1500 us). */
#define TARGET_ESC_BIDIRECTIONAL 0
#define TARGET_THROTTLE_ZERO_US  (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
#define TARGET_PWM_SAFE_US       TARGET_THROTTLE_ZERO_US

#define TARGET_PWM_MIN_US       1000
#define TARGET_PWM_MAX_US       2000

#define TARGET_RC_FAILSAFE_MS   100
#define TARGET_PWM_FAILSAFE_US  1500

#define TARGET_PWM_CHANNELS     TARGET_OUTPUT_SLOT_COUNT
