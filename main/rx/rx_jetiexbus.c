/*
 * JETI EX Bus receiver provider.
 *
 * Configuration and dispatch shell only until the EX Bus parser lands.
 */

#include "rx/rx_jetiexbus.h"

bool jetiExbusRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime)
{
    (void)cfg;
    if (runtime != NULL) {
        runtime->frameData = NULL;
        runtime->channelCount = 0u;
    }
    return false;
}
