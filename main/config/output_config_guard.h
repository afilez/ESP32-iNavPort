/*
 * Shared runtime write guard for output-mapping configuration.
 *
 * Boot captures an immutable active view and freezes it before CLI/MSP
 * service.  While frozen, mapping-affecting writes are rejected while armed
 * and accepted only as config-view changes while disarmed; a reboot rebuilds
 * the active view from the persisted config view.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool outputConfigRuntimeAllowed(bool affectsMapping, bool armed,
                                const char **reason);

/* Wraps the weak rcOutputIsArmed(); false when the output layer is absent. */
bool outputConfigIsArmed(void);

bool outputConfigIsBootFrozen(void);

/* Boot init only: freeze the active view after snapshot capture/rcOutputInit. */
void outputConfigMarkBootFrozen(void);

#if defined(OUTPUT_MODEL_TEST_HOOKS)
/* Reboot simulation/tests. */
void outputConfigTestSetBootFrozen(bool frozen);
#endif

#ifdef __cplusplus
}
#endif
