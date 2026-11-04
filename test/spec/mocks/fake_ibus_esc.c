#include "fake_ibus_esc.h"

#include <stddef.h>

#include "protocol/ibus/ibus_esc.h"

static uint16_t s_voltage01V;
static uint32_t s_lastUpdateMs;
static bool s_valid;

void fakeIbusEscReset(void)
{
    s_voltage01V = 0;
    s_lastUpdateMs = 0;
    s_valid = false;
}

void fakeIbusEscSetVoltage(uint16_t voltage01V, uint32_t lastUpdateMs)
{
    s_voltage01V = voltage01V;
    s_lastUpdateMs = lastUpdateMs;
    s_valid = true;
}

bool ibusEscGetVoltage(ibusEscVoltage_t *out)
{
    if (out == NULL || !s_valid) {
        return false;
    }
    out->voltage01V = s_voltage01V;
    out->valid = true;
    out->lastUpdateMs = s_lastUpdateMs;
    return true;
}
