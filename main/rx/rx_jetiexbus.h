/*
 * JETI EX Bus receiver provider.
 *
 * The provider follows iNav 8.0 src/main/rx/jetiexbus.c and shares the
 * 125000-baud 8N1 half-duplex EX Bus link with the Ex Telemetry responder.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "protocol/jeti/jeti_exbus_protocol.h"
#include "rx/rx.h"

typedef struct jetiExBusRxContext jetiExBusRxContext_t; /* opaque; one per RX instance */

bool jetiExbusRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime);
int jetiExbusPortId(void);
bool jetiExbusTakeRequest(uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE],
                          uint32_t *timeUs);
void jetiExbusMarkProcessed(void);
void jetiExbusResetRequest(void);

#ifdef TEST_MODE
/*
 * Test-only parser seam for injecting the strict >1000 us gap decision
 * directly (D25); production bytes are fed through rxServiceJeti().
 */
void jetiExbusParserInput(jetiExBusRxContext_t *ctx, uint8_t byte,
                          bool gapBefore, uint32_t gapUs, uint32_t nowUs);
#endif
