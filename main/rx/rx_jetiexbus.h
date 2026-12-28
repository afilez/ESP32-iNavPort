/*
 * JETI EX Bus receiver provider.
 *
 * The provider follows iNav 8.0 src/main/rx/jetiexbus.c and shares the
 * 125000-baud 8N1 half-duplex EX Bus link with the Ex Telemetry responder.
 */

#pragma once

#include <stdbool.h>

#include "rx/rx.h"

bool jetiExbusRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime);
