/*
 * Runtime serial-port usage table implementation.
 */
#include "serial_port.h"

#include <stddef.h>

static serialPortUsage_t s_usage[PORT_CONFIG_PORT_COUNT];
static bool s_initialized;

static bool sharedPair(portFunction_t a, portFunction_t b)
{
    /* iNav's allowed sharing for this port model: MSP with the IBUS telemetry
     * function.  TELEMETRY_IBUS maps to PORT_FUNCTION_IBUS_ESC, so the pair is
     * expressed with the local function enum. */
    return (a == PORT_FUNCTION_MSP && b == PORT_FUNCTION_IBUS_ESC) ||
           (a == PORT_FUNCTION_IBUS_ESC && b == PORT_FUNCTION_MSP);
}

void serialInit(void)
{
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        s_usage[i].identifier = i;
        s_usage[i].function = PORT_FUNCTION_NONE;
        s_usage[i].handle = SERIAL_PORT_NONE;
    }
    s_initialized = true;
}

serialPortUsage_t *serialFindUsage(uint8_t identifier)
{
    if (identifier >= PORT_CONFIG_PORT_COUNT) {
        return NULL;
    }
    return &s_usage[identifier];
}

bool serialOpen(uint8_t identifier, portFunction_t function, uint32_t baud,
                uartFrameFormat_t frame, bool rxInvert, bool txInvert,
                serialPortUsage_t **usageOut)
{
    serialPortUsage_t *slot;
    int handle = SERIAL_PORT_NONE;

    if (!s_initialized) {
        serialInit();
    }
    if (identifier >= PORT_CONFIG_PORT_COUNT ||
        function == PORT_FUNCTION_NONE ||
        (uint32_t)function >= (uint32_t)PORT_FUNCTION_COUNT) {
        return false;
    }

    slot = &s_usage[identifier];
    if (slot->function != PORT_FUNCTION_NONE) {
        if (slot->function == function || sharedPair(slot->function, function)) {
            if (usageOut != NULL) {
                *usageOut = slot;
            }
            return true;
        }
        return false;
    }

    if (!serialPlatformOpen(identifier, baud, &frame, rxInvert, txInvert,
                            &handle)) {
        slot->function = PORT_FUNCTION_NONE;
        slot->handle = SERIAL_PORT_NONE;
        return false;
    }

    slot->function = function;
    slot->handle = handle;
    if (usageOut != NULL) {
        *usageOut = slot;
    }
    return true;
}

void serialClose(uint8_t identifier)
{
    if (!s_initialized || identifier >= PORT_CONFIG_PORT_COUNT) {
        return;
    }

    serialPortUsage_t *slot = &s_usage[identifier];

    if (slot->function == PORT_FUNCTION_NONE && slot->handle == SERIAL_PORT_NONE) {
        return;
    }
    if (slot->handle != SERIAL_PORT_NONE) {
        serialPlatformClose(identifier, slot->handle);
    }
    slot->function = PORT_FUNCTION_NONE;
    slot->handle = SERIAL_PORT_NONE;
}

int serialRead(uint8_t identifier, uint8_t *buf, int maxLen, int timeoutMs)
{
    serialPortUsage_t *slot = serialFindUsage(identifier);

    if (slot == NULL || slot->function == PORT_FUNCTION_NONE ||
        slot->handle == SERIAL_PORT_NONE) {
        return 0;
    }
    return serialPlatformRead(identifier, slot->handle, buf, maxLen, timeoutMs);
}

int serialWrite(uint8_t identifier, const uint8_t *data, int len)
{
    serialPortUsage_t *slot = serialFindUsage(identifier);

    if (slot == NULL || slot->function == PORT_FUNCTION_NONE ||
        slot->handle == SERIAL_PORT_NONE) {
        return 0;
    }
    return serialPlatformWrite(identifier, slot->handle, data, len);
}
