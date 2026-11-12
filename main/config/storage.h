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

/* Version 14 appends the 12-byte r73 rx2 block (receiver2_type,
 * serialrx_provider_rx2, failsafe_channel_rx2 as three int32 values) after
 * the runtime serialConfig block.  Version 13 carried the 191-value parameter
 * payload, the logic block, the LED block and the 32-byte serial block;
 * version 12 carried the same 191 values without the serial block, version 11
 * carried 188 values plus the logic block, version 10 carried 177, and
 * version 9 carried parameter values only.  Loading an older blob keeps the
 * compiled LED, serial and rx2 defaults (the serial block is rebuilt from the
 * legacy mirrors, the rx2 values stay at their defaults).
 *
 * The multi-RX failsafe-window parameters (failsafe_channel, failsafe_min,
 * failsafe_max, failsafe_min_rx2, failsafe_max_rx2) are appended to the
 * parameter payload at the table tail.  They persist through that payload, so
 * the 3-field rx2 block keeps its width and that append did not bump
 * STORAGE_VERSION (it stayed 27); an older blob simply leaves the five
 * appended values at their defaults. */

/* Version 31 replaces the invented q15 MAG rows with the iNav raw
 * magzero_ and maggain_ rows at the parameter-payload tail.  A v30-or-
 * older blob's MAG values are invalidated because their meaning changed (q15
 * gauss/scale versus raw chip counts); only mag_declination, align_board_*,
 * align_mag* and every non-MAG parameter survive.  The removed six MAG rows
 * sit immediately before serial_port_0_function, so a v29/v30 stored row maps
 * to itself before the run, to no parameter inside it, and to index-6 after
 * it.  The new tail rows take their compiled defaults (zero 0, gain 1024).
 *
 * Version 30 appends mag_declination at the parameter-payload tail.  A v29
 * payload is otherwise identical, so every stored row maps to the same index
 * and the new tail parameter takes its compiled default 0.
 *
 * Version 29 removes the two invented mag_axis_perm and mag_axis_sign rows
 * from the parameter payload.  A v28 payload carries that pair immediately
 * after the q15 MAG block; a v27 or v26 payload additionally carries the two
 * removed imu_axis rows after led_brightness; a v25-or-older payload also
 * carries the twelve removed pid_* rows between the mag block and the serial
 * block.  Every surviving name keeps its relative order, so an old index maps
 * to itself before a removed run, to no parameter inside it, and to the shrunk
 * index after it.  The old mount values are intentionally dropped: iNav's
 * align_mag/align_mag_roll/pitch/yaw and board alignment are the only rotation
 * layers and there is no replacement parameter.
 *
 * Version 28 removes the two invented imu_axis_perm and imu_axis_sign rows
 * from the parameter payload.  A v27 or v26 payload carries the pair at its
 * old table position immediately after led_brightness.  Every surviving name
 * keeps its relative order.
 *
 * Version 26 removes the twelve invented pid_<axis>_<term> rows from the
 * parameter payload and appends the iNav mc_ and fw_ rows.  Older parameter
 * payloads keep every surviving name: an index before the removed run maps to
 * itself and an index after it maps to index-12.  The PG 14 block changed
 * width too; a v25-or-older 168-byte record migrates its multicopter gains
 * into bank_mc and keeps the limits and pidControllerType (v24 and older take
 * AUTO for the controller type).
 *
 * Version 25 adds pidProfile_t.pidControllerType without changing the block
 * width: the byte was struct padding in version 24.  A version 24 or older
 * blob still loads; only the new field takes its AUTO default.
 *
 * Version 24 appends the waypoint mission block (PG_WAYPOINT_MISSION_STORAGE
 * 1007, 300 bytes: fifteen 20-byte records).  A version 23 blob still loads:
 * the missing mission block resets to the empty mission and every other block
 * keeps its value.
 *
 * Version 23 appends the rc controls block (PG id 25, 10 bytes).  A version 22
 * blob still loads: its legacy parameter payload stops before the appended
 * airmode/rx_min_usec parameters, the missing rc controls block resets to the
 * parameter-derived defaults, and every other block keeps its value.
 *
 * Version 22 added no block: it existed so the feature items appending a PG
 * block could extend the format without another version bump.  Its container
 * and block set are identical to version 21, so a version 21 blob still loads
 * unchanged, and a version 22 blob is accepted by the same loader.
 *
 * Version 21 appends the OSD layouts block (PG id 57, 1272 bytes).  A version
 * 20 blob still loads: it carries fourteen blocks, the missing OSD block is
 * reset to the factory layout, and every other block keeps its value.  Version
 * 20 appends six rate-dynamics bytes to the PG 12 record (20 -> 26
 * bytes per control-rate profile).  The container, every other block and the
 * legacy segment are unchanged, so a version 19 blob loads through the same
 * reader: PG 12 accepts its 60-byte record and only the new bytes take factory
 * defaults.  Versions older than 19 carry no block region and are discarded
 * wholesale, exactly as before. */
#define STORAGE_VERSION              31u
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

/* Persisted payload size of the version-14 layout and its predecessors. */
#define STORAGE_SERIAL_BLOCK_SIZE 32u
#define STORAGE_RX2_BLOCK_SIZE    (3u * 4u)
#define STORAGE_V16_BLOB_LENGTH(params)                                       \
    ((size_t)(params) * 4u + LOGIC_CONDITION_BLOB_SIZE +                      \
     LED_CONFIG_BLOB_SIZE + STORAGE_SERIAL_BLOCK_SIZE + STORAGE_RX2_BLOCK_SIZE + \
     MSP_LEGACY_CONFIG_BLOB_SIZE)
#define STORAGE_V15_BLOB_LENGTH(params)                                       \
    ((size_t)(params) * 4u + LOGIC_CONDITION_BLOB_SIZE +                      \
     LED_CONFIG_BLOB_SIZE + STORAGE_SERIAL_BLOCK_SIZE + STORAGE_RX2_BLOCK_SIZE + \
     323u)
#define STORAGE_V14_BLOB_LENGTH(params)                                       \
    ((size_t)(params) * 4u + LOGIC_CONDITION_BLOB_SIZE +                      \
     LED_CONFIG_BLOB_SIZE + STORAGE_SERIAL_BLOCK_SIZE + STORAGE_RX2_BLOCK_SIZE)
#define STORAGE_V13_BLOB_LENGTH(params)                                       \
    ((size_t)(params) * 4u + LOGIC_CONDITION_BLOB_SIZE +                      \
     LED_CONFIG_BLOB_SIZE + STORAGE_SERIAL_BLOCK_SIZE)
#define STORAGE_V12_BLOB_LENGTH(params)                                       \
    ((size_t)(params) * 4u + LOGIC_CONDITION_BLOB_SIZE + LED_CONFIG_BLOB_SIZE)

/*
 * Version 19 wraps the v16 payload as a legacy segment and appends the PG
 * blocks: a 2-byte legacyLen, the legacy bytes, a 4-byte CRC of that segment,
 * then one {id u8, ver u8, len u16, crc32 u32} + data per block.  Version 20
 * carried fourteen blocks (1667 bytes in total); version 21 added the OSD
 * layouts block, version 23 added the rc controls block and version 24 adds
 * the waypoint mission block for seventeen, and the optional FW approach
 * block makes eighteen (its absence resets only that block).
 */
#define STORAGE_MAX_PARAMS 384u
/* One 8-byte header per PG block; the count also sizes s_pgBlocks[]. */
#define STORAGE_PG_BLOCK_COUNT 18u
#define STORAGE_PG_HEADER_SIZE 8u
/* v20 wire shape, frozen so the v20 compatibility bound never moves. */
#define STORAGE_V20_PG_BLOCK_COUNT 14u
#define STORAGE_V20_BLOCK_BLOB_TOTAL 1667u
#define STORAGE_V20_PAYLOAD_MAX                                               \
    (2u + STORAGE_V16_BLOB_LENGTH(STORAGE_MAX_PARAMS) + 4u +                   \
     STORAGE_V20_BLOCK_BLOB_TOTAL +                                            \
     STORAGE_V20_PG_BLOCK_COUNT * STORAGE_PG_HEADER_SIZE)
#define STORAGE_V21_PAYLOAD_MAX                                               \
    (2u + STORAGE_V16_BLOB_LENGTH(STORAGE_MAX_PARAMS) + 4u +                   \
     PG_BLOCK_BLOB_SIZE_TOTAL + STORAGE_PG_BLOCK_COUNT * STORAGE_PG_HEADER_SIZE)

/* CRC32 of the current parameter payload. */
uint32_t storageCrc(void);

/* Number of rejected loads and failed backend operations since storageInit(). */
uint32_t storageErrorCount(void);

/* v19 blocks reset because their header, length or CRC failed since init, or a
 * blob older than v19 was discarded. */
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
