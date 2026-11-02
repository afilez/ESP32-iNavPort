#include "crsf_bridge.h"

#include "target_config.h"

#if defined(TARGET_CRSF_TELEMETRY)

#include "platform.h"
#include "protocol/crsf/crsf_protocol.h"
#include "rx/rx.h"
#include "uart/uart_manager.h"

#define CRSF_RX_CHUNK_SIZE       64

static crsfParser_t s_escParser;
static bool s_initialized;

static void pumpEscParser(void)
{
    uint8_t buffer[CRSF_RX_CHUNK_SIZE];
    int len;

    while ((len = uartReadCRSFEsc(buffer, sizeof(buffer), 0)) > 0) {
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
