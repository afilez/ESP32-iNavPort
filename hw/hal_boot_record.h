/*
 * Persistent boot/reset record HAL (H6).
 *
 * Diagnostic evidence for a suspected HIL reset that does not depend on the
 * boot banner reaching the host: the record survives a reset in its own NVS
 * key and the CLI `boot` command reads it after the next connection.
 *
 * Semantics:
 *   - halBootRecordInit() reads the previous record, validates magic/version,
 *     increments the boot count, stores the current reset reason and writes the
 *     record back.  The previous session's on-time, stack and HIL counters are
 *     preserved.
 *   - halBootRecordUpdate() refreshes the on-time, minimum-free-stack and HIL
 *     counter snapshot of the running session.  Call it at a low rate (60 s)
 *     so NVS wear stays negligible.
 *   - After a reset, lastOnTimeS/minStackFree/hilTimeoutCount/mspDropCount are
 *     the most recent snapshot written by the session that just ended; the
 *     boot count proves that the MCU rebooted even when the banner was lost.
 *
 * The record is deliberately separate from hal_storage's parameter blob: a
 * boot-record failure must never invalidate or erase the parameters.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Blob identification.  The record is stored as a fixed-size struct; version
 * changes are rejected and replaced with a fresh count of 1 instead of being
 * interpreted with the wrong layout.
 */
#define HAL_BOOT_RECORD_MAGIC   0x544F4F42u /* bytes "BOOT" */
#define HAL_BOOT_RECORD_VERSION 1u

typedef struct {
    uint32_t magic;           /* HAL_BOOT_RECORD_MAGIC */
    uint32_t version;         /* HAL_BOOT_RECORD_VERSION */
    uint32_t resetReason;     /* raw halConsoleResetReason() value */
    uint32_t bootCount;       /* 1 on the first boot after erase */
    uint32_t lastOnTimeS;     /* last persisted session on-time, seconds */
    uint32_t minStackFree;    /* scheduler-task stack high-water mark, bytes */
    uint32_t hilTimeoutCount; /* HIL timeouts at the last snapshot */
    uint32_t mspDropCount;    /* console MSP drops at the last snapshot */
} hal_boot_record_t;

/*
 * Read the previous record, bump the boot count, store `resetReason` and write
 * the result back.  Safe to call once after the console is up.  Returns false
 * when the record backend is unavailable; a failed write leaves the previous
 * stored record untouched (and does not touch the parameter blob).
 */
bool halBootRecordInit(uint32_t resetReason);

/* Copy the in-RAM record.  false when no valid record is available. */
bool halBootRecordGet(hal_boot_record_t *out);

/*
 * Refresh the running-session snapshot.  `onTimeS` is seconds since reset;
 * `minStackFree` is the minimum free stack in bytes (0 when the platform
 * cannot report it).  Writes NVS; call at a low rate such as every 60 s.
 */
bool halBootRecordUpdate(uint32_t onTimeS, uint32_t minStackFree);

/*
 * Cache the HIL timeout / console MSP drop counters for the next update.
 * Cheap: this only touches the in-RAM record, so it can be called with the
 * same 60 s cadence as halBootRecordUpdate().
 */
void halBootRecordSetHilCounters(uint32_t hilTimeoutCount, uint32_t mspDropCount);
