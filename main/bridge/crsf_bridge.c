#include "crsf_bridge.h"

#include "target_config.h"

#if defined(TARGET_CRSF_TELEMETRY)

#include "platform.h"
#include "protocol/crsf/crsf_protocol.h"
#include "rx/rx.h"
#include "uart/serial_port.h"

#define CRSF_RX_CHUNK_SIZE       64

/*
 * iNav serialPortFunction_e has no CRSF-ESC telemetry bit, so this link keeps
 * the TARGET-provided port as a documented bridge default.  It is still read
 * through the runtime usage table; a target without the link leaves the slot
 * closed and the parser idle.  Do not reuse SERIAL_FUNCTION_UNUSED_1 for it:
 * that bit names the IBUS accessory master, not a CRSF ESC.
 */
#if defined(TARGET_CRSF_ESC_PORT) && (TARGET_CRSF_ESC_PORT >= 0)
#define CRSF_BRIDGE_ESC_PORT ((uint8_t)TARGET_CRSF_ESC_PORT)
#else
#define CRSF_BRIDGE_ESC_PORT 0xFFu
#endif

static crsfParser_t s_escParser;
static bool s_initialized;

static void pumpEscParser(void)
{
    uint8_t buffer[CRSF_RX_CHUNK_SIZE];
    serialPortUsage_t *usage = serialFindUsage(CRSF_BRIDGE_ESC_PORT);
    int len;

    if (usage == NULL || usage->handle == SERIAL_PORT_NONE) {
        return;
    }

    while ((len = serialRead(usage->identifier, buffer, (int)sizeof(buffer),
                             0)) > 0) {
        for (int i = 0; i < len; i++) {
            if (crsfParserProcessByte(&s_escParser, buffer[i])) {
                crsfParserClearFrame(&s_escParser);
            }
        }
    }
}

bool crsfBridgeInit(void)
{
    crsfParserInit(&s_escParser, 0);
    s_initialized = true;
    return true;
}

void crsfBridgeProcess(void)
{
    if (!s_initialized) {
        return;
    }

    pumpEscParser();
}

#else

bool crsfBridgeInit(void) { return true; }
void crsfBridgeProcess(void) {}

#endif
