#include "uart/serial_port.h"

#include <string.h>

static bool s_open[PORT_CONFIG_PORT_COUNT];
static uint32_t s_baud[PORT_CONFIG_PORT_COUNT];
static bool s_rxInvert[PORT_CONFIG_PORT_COUNT];
static uartFrameFormat_t s_frame[PORT_CONFIG_PORT_COUNT];
static bool s_failOpen;

void mockSerialPlatformReset(void)
{
    memset(s_open, 0, sizeof(s_open));
    memset(s_baud, 0, sizeof(s_baud));
    memset(s_rxInvert, 0, sizeof(s_rxInvert));
    memset(s_frame, 0, sizeof(s_frame));
    s_failOpen = false;
}

void mockSerialPlatformSetOpenFailure(bool fail)
{
    s_failOpen = fail;
}

bool mockSerialPlatformIsOpen(uint8_t identifier)
{
    return identifier < PORT_CONFIG_PORT_COUNT && s_open[identifier];
}

uint32_t mockSerialPlatformBaud(uint8_t identifier)
{
    return identifier < PORT_CONFIG_PORT_COUNT ? s_baud[identifier] : 0u;
}

bool mockSerialPlatformRxInvert(uint8_t identifier)
{
    return identifier < PORT_CONFIG_PORT_COUNT && s_rxInvert[identifier];
}

uartFrameFormat_t mockSerialPlatformFrame(uint8_t identifier)
{
    uartFrameFormat_t empty = { 0, 0, 0 };

    return identifier < PORT_CONFIG_PORT_COUNT ? s_frame[identifier] : empty;
}

bool serialPlatformOpen(uint8_t identifier, uint32_t baud,
                        const uartFrameFormat_t *frame, bool rxInvert,
                        bool txInvert, int *handle)
{
    (void)txInvert;
    if (s_failOpen || identifier >= PORT_CONFIG_PORT_COUNT || handle == NULL ||
        frame == NULL) {
        return false;
    }
    s_open[identifier] = true;
    s_baud[identifier] = baud;
    s_rxInvert[identifier] = rxInvert;
    s_frame[identifier] = *frame;
    *handle = (int)identifier;
    return true;
}

void serialPlatformClose(uint8_t identifier, int handle)
{
    (void)handle;
    if (identifier < PORT_CONFIG_PORT_COUNT) {
        s_open[identifier] = false;
    }
}

int serialPlatformRead(uint8_t identifier, int handle, uint8_t *buf,
                       int maxLen, int timeoutMs)
{
    (void)handle;
    (void)timeoutMs;
    if (identifier >= PORT_CONFIG_PORT_COUNT || !s_open[identifier]) {
        return 0;
    }
    (void)buf;
    (void)maxLen;
    return 0;
}

int serialPlatformWrite(uint8_t identifier, int handle, const uint8_t *data,
                        int len)
{
    (void)handle;
    (void)data;
    if (identifier >= PORT_CONFIG_PORT_COUNT || !s_open[identifier]) {
        return 0;
    }
    return len;
}
