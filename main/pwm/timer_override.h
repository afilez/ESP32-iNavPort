/*
 * Virtual timer output purpose overrides.
 *
 * Mirrors iNav 8.0 outputMode_e (flight/mixer.h:44-51): AUTO keeps the
 * candidate table capability, MOTORS/SERVOS restrict the group's S slots to
 * one domain, and LED reserves the group for the WS2812 output.  Virtual
 * timers are grouped by output-model conflict class rather than STM32
 * hardware timer identity; see TARGET_OUTPUT_CANDIDATES.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TIMER_OUTPUT_OVERRIDE_COUNT 7u

typedef enum {
    TIMER_OUTPUT_MODE_AUTO = 0,
    TIMER_OUTPUT_MODE_MOTORS,
    TIMER_OUTPUT_MODE_SERVOS,
    TIMER_OUTPUT_MODE_LED,
    TIMER_OUTPUT_MODE_COUNT
} timerOutputMode_t;

static inline bool timerOutputModeIsValid(int32_t value)
{
    return value >= (int32_t)TIMER_OUTPUT_MODE_AUTO &&
           value < (int32_t)TIMER_OUTPUT_MODE_COUNT;
}

static inline const char *timerOutputModeName(int32_t value)
{
    switch (value) {
    case TIMER_OUTPUT_MODE_AUTO:
        return "AUTO";
    case TIMER_OUTPUT_MODE_MOTORS:
        return "MOTORS";
    case TIMER_OUTPUT_MODE_SERVOS:
        return "SERVOS";
    case TIMER_OUTPUT_MODE_LED:
        return "LED";
    default:
        return "AUTO";
    }
}

static inline bool timerOutputModeFromName(const char *text,
                                           timerOutputMode_t *out)
{
    static const char *const names[TIMER_OUTPUT_MODE_COUNT] = {
        "AUTO", "MOTORS", "SERVOS", "LED"
    };
    char upper[8];
    uint8_t i;

    if (text == NULL || out == NULL) {
        return false;
    }
    for (i = 0u; i < sizeof(upper) - 1u && text[i] != '\0'; ++i) {
        char c = text[i];

        if (c >= 'a' && c <= 'z') {
            c = (char)(c - 'a' + 'A');
        }
        upper[i] = c;
    }
    if (text[i] != '\0') {
        return false;
    }
    upper[i] = '\0';
    for (i = 0u; i < (uint8_t)TIMER_OUTPUT_MODE_COUNT; ++i) {
        const char *name = names[i];
        uint8_t j = 0u;

        while (name[j] != '\0' && upper[j] == name[j]) {
            ++j;
        }
        if (name[j] == '\0' && upper[j] == '\0') {
            *out = (timerOutputMode_t)i;
            return true;
        }
    }
    return false;
}
