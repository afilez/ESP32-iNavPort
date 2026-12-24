/*
 * Standalone iBus telemetry port service (iNav FUNCTION_TELEMETRY_IBUS).
 *
 * iNav telemetry/ibus.c opens the port with openSerialPort(FUNCTION_TELEMETRY_IBUS,
 * 115200, MODE_RXTX) when it is not shared with FUNCTION_RX_SERIAL, and
 * handleIbusTelemetry() polls that port for the receiver's 4-byte requests.
 * The frame parser and response encoding stay in ibus_slave.c; this module only
 * owns the port's ibusSlaveState_t and its service tick.
 */
#include "protocol/ibus/ibus_telemetry_port.h"

#include "bridge/ibus_telemetry.h"
#include "config/param.h"
#include "protocol/ibus/ibus_slave.h"
#include "uart/serial_port.h"

static ibusSlaveState_t s_state;
static bool s_bound;
static uint32_t s_paramStamp;

static void ibusTelemetryPortRefresh(ibusSlaveState_t *state)
{
    ibusTelemetryProcessState(state);
}

bool ibusTelemetryPortInit(void)
{
    serialPortUsage_t *usage =
        serialFindFirstByFunction(PORT_FUNCTION_TELEMETRY_IBUS);

    if (usage == NULL || usage->handle == SERIAL_PORT_NONE) {
        s_bound = false;
        return false;
    }
    if (!ibusSlaveInitState(&s_state, usage->identifier)) {
        s_bound = false;
        return false;
    }
    ibusSlaveSetMeasurementRefreshState(&s_state, ibusTelemetryPortRefresh);
    s_bound = true;
    ibusTelemetryProcessState(&s_state);
    s_paramStamp = paramChangeCount();
    return true;
}

void ibusTelemetryPortService(void)
{
    if (!s_bound) {
        return;
    }
    if (paramChangeCount() != s_paramStamp) {
        ibusTelemetryProcessState(&s_state);
        s_paramStamp = paramChangeCount();
    }
    ibusSlaveProcessState(&s_state);
}
