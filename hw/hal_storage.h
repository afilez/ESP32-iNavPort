/*
 * Persistent storage HAL.
 *
 * Platform-neutral boundary for the C2 parameter store.  The application
 * layer (main/config/storage.c) owns the blob format, validation and
 * parameter application; a backend only moves opaque bytes.
 *
 * Contract: docs/fc/components/c2-storage.md section 4.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Initialise the backend.  Safe to call more than once; the NVS backend keeps
 * nvs_flash initialisation idempotent.
 */
bool halStorageInit(void);

/*
 * Read the whole stored blob.
 *
 * Returns the number of bytes placed in buf, 0 when no blob exists, or -1 on a
 * backend error (including a stored blob larger than bufSize).  I/O follows the
 * project byte-count convention; 0 is "absent" because the C2 blob is never
 * empty.
 */
int halStorageRead(uint8_t *buf, size_t bufSize, size_t *outLen);

/* Replace the stored blob with exactly len bytes.  false on any backend error. */
bool halStorageWrite(const uint8_t *buf, size_t len);

/* Remove the stored blob.  Removing an absent blob succeeds. */
bool halStorageErase(void);
