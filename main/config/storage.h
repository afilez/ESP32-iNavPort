/*
 * C2 parameter storage: versioned, CRC-protected persistence of the C1 table.
 * Contract: docs/fc/components/c2-storage.md sections 3, 4 and 5.
 *
 * The platform backend is hw/hal_storage.h; this layer owns the blob format,
 * validation, debounce and application of values through paramSet().
 *
 * Contract extension: storageErrorCount() exposes the failure counter required
 * by the generation task (diagnostics are counters, not printf).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Initialise the backend and reset the debounce and error counter. */
bool storageInit(void);

/*
 * Load the persisted blob.
 *
 * Applies defaults when the blob is absent (returns true, no error counted) or
 * invalid (returns false and counts the error).  Applied values go through
 * paramSet(), so C1 clamping is never bypassed.
 */
bool storageLoad(void);

/* Serialise the current table and persist it.  Saves within 1 s are debounced. */
bool storageSave(void);

/* Remove the persisted blob.  Does not change the live RAM values. */
bool storageErase(void);

/* CRC32 of the current parameter payload. */
uint32_t storageCrc(void);

/* Number of rejected loads and failed backend operations since storageInit(). */
uint32_t storageErrorCount(void);
