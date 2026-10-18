/*
 * ESP32-C6 platform configuration implementation.
 *
 * Initializes system timers and platform-specific services.
 */

#include <stdio.h>
#include "../hw/platform.h"

void platformInit(void) {
    /* Platform-specific init (e.g., crystal setup, PLL config) */
    printf("Platform: " PLATFORM_ID "\n");
}
