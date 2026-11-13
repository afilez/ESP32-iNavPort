/*
 * Platform task seam.
 *
 * main/ must never include FreeRTOS headers; this is the only way a shared
 * module asks a platform to run a dedicated task.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef void (*halTaskFn_t)(void *);

bool halTaskStart(halTaskFn_t fn, const char *name, uint32_t stack,
                  uint8_t priority, void *arg);
