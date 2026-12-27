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
#include <stddef.h>
#include <stdint.h>

#include "config/pg.h"
#include "fc/legacy_config.h"
#include "fc/logic_conditions.h"
#include "led/led_config.h"

/*
 * Version policy: only STORAGE_VERSION (38) is accepted.  Every other container
 * version, and every structurally invalid current-version blob, is rejected
 * wholesale through rejectLoad(): the parameter table, every PG block and the
 * receiver input block return to their compiled defaults and no stored value is
 * carried over.  A current container whose embedded parameter row count differs
 * resets that legacy unit while independent PG blocks still load, mirroring
 * iNav's per-PG version reset.  There is no migration path.
 *
 * The container is the version 16 payload wrapped as the legacy segment
 * (parameter values, logic conditions, LED strip, serialConfig, rx2 and the
 * legacy MSP config), followed by the PG block region.  Version 16 remains the
 * internal layout of the current blob; it is not an accepted container
 * version.  The legacy version words below are kept because test fixtures
 * still spell them to build "must be rejected" blobs. */
#define STORAGE_VERSION              38u
#define STORAGE_VERSION_V32          32u
#define STORAGE_VERSION_V31          31u
#define STORAGE_VERSION_V30          30u
#define STORAGE_VERSION_V29          29u
#define STORAGE_VERSION_V28          28u
#define STORAGE_VERSION_V27          27u
#define STORAGE_VERSION_V26          26u
#define STORAGE_VERSION_V25          25u
#define STORAGE_VERSION_V24          24u
#define STORAGE_VERSION_V23          23u
#define STORAGE_VERSION_V22          22u
#define STORAGE_VERSION_V21          21u
#define STORAGE_VERSION_OSD_LAYOUTS  20u
#define STORAGE_VERSION_V19          19u
#define STORAGE_VERSION_V18          18u
#define STORAGE_VERSION_V17          17u
#define STORAGE_VERSION_V16          16u
#define STORAGE_VERSION_LEGACY_CONFIG 15u
#define STORAGE_VERSION_PRE_LEGACY   14u
#define STORAGE_VERSION_RX2_PARAMS   13u
#define STORAGE_VERSION_SERIAL_BLOCK 12u
#define STORAGE_VERSION_LED_PARAMS   11u
#define STORAGE_VERSION_LOGIC_BLOCK  10u
#define STORAGE_VERSION_PARAMS_ONLY  9u

/* Parameter count of the version-10 layout, before the r60 append. */
#define STORAGE_V10_PARAM_COUNT 177u
/* Parameter count of the version-11 layout, before the r65b LED scalars. */
#define STORAGE_V11_PARAM_COUNT 188u
/* Parameter counts of the version-12 and version-13 layouts, before r73. */
#define STORAGE_V12_PARAM_COUNT 191u
#define STORAGE_V13_PARAM_COUNT 191u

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

/* Persist the current table even when a save happened inside the debounce
 * window.  The explicit save command uses this; periodic saves keep the
 * debounce.  Returns false only for a backend or serialisation failure. */
bool storageSaveForce(void);

/* Remove the persisted blob.  Does not change the live RAM values. */
bool storageErase(void);

/* Widths of the fixed segments inside the embedded version-16 payload. */
#define STORAGE_SERIAL_BLOCK_SIZE 32u
#define STORAGE_RX2_BLOCK_SIZE    (3u * 4u)
#define STORAGE_V16_BLOB_LENGTH(params)                                       \
    ((size_t)(params) * 4u + LOGIC_CONDITION_BLOB_SIZE +                      \
     LED_CONFIG_BLOB_SIZE + STORAGE_SERIAL_BLOCK_SIZE + STORAGE_RX2_BLOCK_SIZE + \
     MSP_LEGACY_CONFIG_BLOB_SIZE)

/*
 * The container wraps the v16 payload as a legacy segment and appends the PG
 * blocks: a 2-byte legacyLen, the legacy bytes, a 4-byte CRC of that segment,
 * then one {id u8, ver u8, len u16, crc32 u32} + data per block.  The current
 * block set is 20 blocks (4600 payload bytes) and grows only by registering
 * another block in storage.c; there is no compatibility path for a smaller
 * set.
 */
#define STORAGE_MAX_PARAMS 400u
/* One 8-byte header per PG block; the count also sizes s_pgBlocks[]. */
#define STORAGE_PG_BLOCK_COUNT 20u
#define STORAGE_PG_HEADER_SIZE 8u
/*
 * Largest payload the current container can produce (the parameter table caps
 * at STORAGE_MAX_PARAMS) plus the header.  It is a compile-time bound: the
 * table itself is a function call the loader must not place in a static
 * assert.
 */
#define STORAGE_WORST_CASE_PAYLOAD_MAX                                        \
    (2u + STORAGE_V16_BLOB_LENGTH(STORAGE_MAX_PARAMS) + 4u +                   \
     (PG_BLOCK_BLOB_SIZE_TOTAL + STORAGE_PG_BLOCK_COUNT * STORAGE_PG_HEADER_SIZE))
/* CRC32 of the current parameter payload. */
uint32_t storageCrc(void);

/* Number of rejected loads and failed backend operations since storageInit(). */
uint32_t storageErrorCount(void);

/* PG blocks reset because their header, length or CRC failed since init, or a
 * non-current container version was discarded. */
uint16_t storageBlockResetCount(void);

/*
 * Logic-condition block helpers.  The block is one 14-byte iNav record per
 * index in index order, appended to the parameter payload in version 10.
 * logicConditionsStorageBlob() writes LOGIC_CONDITION_BLOB_SIZE bytes and
 * returns that count, or 0 when the buffer is too small or a read fails.
 * logicConditionsStorageLoad() restores all records from an exact-size block
 * and returns false after resetting them to defaults on any mismatch.
 */
size_t logicConditionsStorageBlob(uint8_t *out, size_t capacity);
bool logicConditionsStorageLoad(const uint8_t *in, size_t length);
