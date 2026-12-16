/*
 * Runtime serial-port usage table implementation.
 */
#include "serial_port.h"

#include <stddef.h>

static serialPortUsage_t s_usage[SERIAL_PORT_COUNT];
static bool s_initialized;

void serialInit(void)
{
    for (uint8_t i = 0; i < SERIAL_PORT_COUNT; ++i) {
        if ((i == SERIAL_PORT_USB || i == SERIAL_PORT_BLE) &&
            s_usage[i].function != PORT_FUNCTION_NONE) {
            continue;
        }
        s_usage[i].identifier = i;
        s_usage[i].function = PORT_FUNCTION_NONE;
        s_usage[i].handle = SERIAL_PORT_NONE;
        s_usage[i].baud = 0u;
        s_usage[i].frame.dataBits = 0u;
        s_usage[i].frame.parity = 0u;
        s_usage[i].frame.stopBits = 0u;
        s_usage[i].rxInvert = false;
        s_usage[i].txInvert = false;
        s_usage[i].commMode = SERIAL_COMM_FULL_DUPLEX;
    }
    s_initialized = true;
}

serialPortUsage_t *serialFindUsage(uint8_t identifier)
{
    if (identifier >= SERIAL_PORT_COUNT) {
        return NULL;
    }
    return &s_usage[identifier];
}

static serialPortUsage_t *findByFunctionFrom(portFunction_t function,
                                             uint16_t first)
{
    if (function == PORT_FUNCTION_NONE ||
        (uint32_t)function >= (uint32_t)PORT_FUNCTION_COUNT) {
        return NULL;
    }
    if (!s_initialized) {
        serialInit();
    }
    for (uint16_t i = first; i < (uint16_t)PORT_CONFIG_PORT_COUNT; ++i) {
        if (s_usage[i].function == function &&
            s_usage[i].handle != SERIAL_PORT_NONE) {
            return &s_usage[i];
        }
    }
    return NULL;
}

serialPortUsage_t *serialFindFirstByFunction(portFunction_t function)
{
    return findByFunctionFrom(function, 0u);
}

serialPortUsage_t *serialFindNextByFunction(portFunction_t function,
                                            uint8_t afterIdentifier)
{
    if (afterIdentifier >= PORT_CONFIG_PORT_COUNT) {
        return NULL;
    }
    return findByFunctionFrom(function, (uint16_t)afterIdentifier + 1u);
}

bool serialOpen(uint8_t identifier, portFunction_t function, uint32_t baud,
                uartFrameFormat_t frame, bool rxInvert, bool txInvert,
                serialCommMode_t commMode, serialPortUsage_t **usageOut)
{
    serialPortUsage_t *slot;
    int handle = SERIAL_PORT_NONE;

    if (!s_initialized) {
        serialInit();
    }
    if (identifier >= SERIAL_PORT_COUNT ||
        function == PORT_FUNCTION_NONE ||
        (uint32_t)function >= (uint32_t)PORT_FUNCTION_COUNT) {
        return false;
    }

    slot = &s_usage[identifier];
    if (slot->function != PORT_FUNCTION_NONE) {
        if (slot->function == function) {
            if (usageOut != NULL) {
                *usageOut = slot;
            }
            return true;
        }
        return false;
    }

    if (!serialPlatformOpen(identifier, baud, &frame, rxInvert, txInvert,
                            commMode, &handle)) {
        slot->function = PORT_FUNCTION_NONE;
        slot->handle = SERIAL_PORT_NONE;
        return false;
    }

    slot->function = function;
    slot->handle = handle;
    slot->baud = baud;
    slot->frame = frame;
    slot->rxInvert = rxInvert;
    slot->txInvert = txInvert;
    slot->commMode = commMode;
    if (usageOut != NULL) {
        *usageOut = slot;
    }
    return true;
}

void serialClose(uint8_t identifier)
{
    if (!s_initialized || identifier >= SERIAL_PORT_COUNT) {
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
    slot->baud = 0u;
    slot->frame.dataBits = 0u;
    slot->frame.parity = 0u;
    slot->frame.stopBits = 0u;
    slot->rxInvert = false;
    slot->txInvert = false;
    slot->commMode = SERIAL_COMM_FULL_DUPLEX;
}

bool serialSetBaudRate(uint8_t identifier, uint32_t baud)
{
    serialPortUsage_t *usage = serialFindUsage(identifier);

    if (usage == NULL || usage->handle == SERIAL_PORT_NONE ||
        baud == 0u) {
        return false;
    }
    if (!serialPlatformSetBaudRate(identifier, usage->handle, baud)) {
        return false;
    }
    usage->baud = baud;
    return true;
}

int serialRead(uint8_t identifier, uint8_t *buf, int maxLen, int timeoutMs)
{
    serialPortUsage_t *slot = serialFindUsage(identifier);

    if (slot == NULL || slot->function == PORT_FUNCTION_NONE ||
        slot->handle == SERIAL_PORT_NONE ||
        slot->commMode == SERIAL_COMM_SIMPLEX_TX) {
        return 0;
    }
    return serialPlatformRead(identifier, slot->handle, buf, maxLen, timeoutMs);
}

int serialWrite(uint8_t identifier, const uint8_t *data, int len)
{
    serialPortUsage_t *slot = serialFindUsage(identifier);

    if (slot == NULL || slot->function == PORT_FUNCTION_NONE ||
        slot->handle == SERIAL_PORT_NONE ||
        slot->commMode == SERIAL_COMM_SIMPLEX_RX) {
        return 0;
    }
    return serialPlatformWrite(identifier, slot->handle, data, len);
}

int serialTryWrite(uint8_t identifier, const uint8_t *data, int len)
{
    serialPortUsage_t *slot = serialFindUsage(identifier);

    if (slot == NULL || slot->function == PORT_FUNCTION_NONE ||
        slot->handle == SERIAL_PORT_NONE ||
        slot->commMode == SERIAL_COMM_SIMPLEX_RX || data == NULL || len <= 0) {
        return 0;
    }
    return serialPlatformTryWrite(identifier, slot->handle, data, len);
}

bool serialWaitTxDone(uint8_t identifier, uint32_t timeoutMs)
{
    serialPortUsage_t *slot = serialFindUsage(identifier);

    if (slot == NULL || slot->function == PORT_FUNCTION_NONE ||
        slot->handle == SERIAL_PORT_NONE) {
        return false;
    }
    return serialPlatformWaitTxDone(identifier, slot->handle, timeoutMs);
}

void serialRxPause(uint8_t identifier)
{
    serialPortUsage_t *slot = serialFindUsage(identifier);

    if (slot == NULL || slot->function == PORT_FUNCTION_NONE ||
        slot->handle == SERIAL_PORT_NONE) {
        return;
    }
    serialPlatformRxPause(identifier, slot->handle);
}

void serialRxResume(uint8_t identifier)
{
    serialPortUsage_t *slot = serialFindUsage(identifier);

    if (slot == NULL || slot->function == PORT_FUNCTION_NONE ||
        slot->handle == SERIAL_PORT_NONE) {
        return;
    }
    serialPlatformRxResume(identifier, slot->handle);
}

static bool sameFrame(uartFrameFormat_t a, uartFrameFormat_t b)
{
    return a.dataBits == b.dataBits && a.parity == b.parity &&
           a.stopBits == b.stopBits;
}

bool serialApplyConfig(const portConfig_t *view)
{
    bool allOpened = true;

    if (view == NULL) {
        return false;
    }
    if (!s_initialized) {
        serialInit();
    }

    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        const portConfigPort_t *want = &view->ports[i];
        portFunction_t function = want->function;
        serialPortUsage_t *slot = &s_usage[i];
        uartFrameFormat_t frame;
        bool unchanged;

        if (function == PORT_FUNCTION_SERIAL_RX &&
            (want->functionMask & SERIAL_FUNCTION_SERVO_SERIAL) == 0u) {
            /*
             * RX owns its slots: rxInit() reopens them because each instance
             * can use a different provider (serialrx_provider_rx2).  Only
             * release a slot still bound to another function.
             */
            if (slot->function != PORT_FUNCTION_NONE &&
                (slot->function != PORT_FUNCTION_SERIAL_RX ||
                 slot->commMode != want->commMode ||
                 slot->txInvert != want->txInvert)) {
                serialClose(i);
            }
            continue;
        }

        if (function == PORT_FUNCTION_NONE ||
            (uint32_t)function >= (uint32_t)PORT_FUNCTION_COUNT ||
            want->baud == 0u) {
            if (slot->function != PORT_FUNCTION_NONE ||
                slot->handle != SERIAL_PORT_NONE) {
                serialClose(i);
            }
            continue;
        }

        frame = uartFrameFormatForProvider(want->provider);
        unchanged = slot->function == function &&
                    slot->handle != SERIAL_PORT_NONE &&
                    slot->baud == want->baud &&
                    slot->rxInvert == want->rxInvert &&
                    slot->txInvert == want->txInvert &&
                    slot->commMode == want->commMode &&
                    sameFrame(slot->frame, frame);
        if (unchanged) {
            continue;
        }

        if (slot->function != PORT_FUNCTION_NONE ||
            slot->handle != SERIAL_PORT_NONE) {
            serialClose(i);
        }
        if (!serialOpen(i, function, want->baud, frame, want->rxInvert,
                        want->txInvert, want->commMode, NULL)) {
            allOpened = false;
        }
    }
    return allOpened;
}
