/*
 * Host fake for the persistent storage HAL.
 *
 * An 8 KiB flat memory store stands in for NVS.  Tests inject write/read
 * failures, corrupt bytes and truncation, and advance the fake clock used by
 * the C2 save debounce.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void fakeStorageReset(void);

void fakeStorageSetWriteFailure(bool fail);
void fakeStorageSetReadFailure(bool fail);
void fakeStorageSetEraseFailure(bool fail);

void fakeStorageCorruptByte(size_t offset, uint8_t mask);
void fakeStorageTruncate(size_t length);

size_t fakeStorageLength(void);
int fakeStorageWriteCount(void);

void fakeStorageAdvanceMs(uint32_t ms);
