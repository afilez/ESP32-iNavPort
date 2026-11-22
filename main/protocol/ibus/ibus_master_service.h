/*
 * IBUS accessory-master gating.
 *
 * The accessory side (FlySky sensor/ESC chain) is a project extension on its
 * own UART usage, PORT_FUNCTION_IBUS_MASTER; it is independent of the IBUS
 * receiver.  iNav has only the receiver/telemetry side and returns before
 * touching the UART while the service is disabled (telemetry/ibus.c:266-269);
 * the same gate is used here.  This module must not reference RX state.
 *
 * IBUS measurement refresh is not part of this gate: it is owned by the
 * rx-ibus service while an IBUS RX provider is active.
 */
#pragma once

#include <stdbool.h>

/* Recomputed from the resolved port table at boot and on every
 * serialRuntimeApply(). */
void ibusMasterServiceConfigure(bool active);
bool ibusMasterServiceActive(void);

/* ibusMasterInit() when active. */
void ibusMasterServiceInit(void);

/* ibusMasterProcess() and ibusEscProcess() when active; the 1 kHz
 * "ibus-master" slot body. */
void ibusMasterServiceProcess(void);