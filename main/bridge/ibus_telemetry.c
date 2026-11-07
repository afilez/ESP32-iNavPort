/*
 * IBUS telemetry policy.
 *
 * The receiver polls the slave for pack voltage and airspeed.  This module
 * converts the ESC master EXTV reading and the MSP airspeed bridge reading
 * into that measurement set, applying staleness and range rules.  Both links
 * stay non-blocking: the getters are pure lookups.
 */

#include "ibus_telemetry.h"

#include <stdint.h>

#if !defined(TEST_MODE)
#include "target_config.h"
#endif

#if defined(TARGET_RC_SOURCE_IBUS) && TARGET_RC_SOURCE_IBUS

#include "bridge/msp_to_crsf.h"
#include "platform.h"
#include "protocol/ibus/ibus_esc.h"
#include "protocol/ibus/ibus_slave.h"

#ifndef TARGET_IBUS_ESC_TIMEOUT_MS
#define TARGET_IBUS_ESC_TIMEOUT_MS 500
#endif

#define IBUS_TELEMETRY_VOLTAGE_INVALID 0x8000u
#define IBUS_TELEMETRY_AIRSPEED_MAX    65535.0f

bool ibusTelemetryInit(void)
{
    return true;
}

void ibusTelemetryProcess(void)
{
    uint16_t voltage01V = IBUS_TELEMETRY_VOLTAGE_INVALID;
    bool voltageValid = false;
    ibusEscVoltage_t esc;

    if (ibusEscGetVoltage(&esc) &&
        (uint32_t)(platformMillis() - esc.lastUpdateMs) <=
            TARGET_IBUS_ESC_TIMEOUT_MS) {
        voltage01V = esc.voltage01V;
        voltageValid = true;
    }

    uint16_t airspeedKmh = 0;
    bool airspeedValid = false;

    if (bridgeHasValidReading()) {
        float kmh = bridgeGetAirspeedKmh();
        if (kmh < 0.0f) {
            kmh = 0.0f;
        }
        if (kmh > IBUS_TELEMETRY_AIRSPEED_MAX) {
            kmh = IBUS_TELEMETRY_AIRSPEED_MAX;
        }
        airspeedKmh = (uint16_t)(kmh + 0.5f);
        airspeedValid = true;
    }

    ibusSlaveSetMeasurementsState(ibusSlaveDefaultState(), voltage01V,
                                  voltageValid, airspeedKmh, airspeedValid);
}

#else

bool ibusTelemetryInit(void) { return true; }
void ibusTelemetryProcess(void) {}

#endif
