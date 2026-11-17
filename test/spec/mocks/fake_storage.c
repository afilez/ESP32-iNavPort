#include "fake_storage.h"

#include "config/storage.h"
#include "hal_storage.h"
#include "platform.h"

#include <string.h>

/* Must stay >= STORAGE_BLOB_MAX from main/config/storage.c (12288 bytes). */
#define FAKE_STORAGE_CAPACITY 12288u

static uint8_t s_store[FAKE_STORAGE_CAPACITY];
static size_t s_length;
static int s_writeCount;
static bool s_writeFailure;
static bool s_readFailure;
static bool s_eraseFailure;
static uint32_t s_nowMs;

void fakeStorageReset(void)
{
    memset(s_store, 0, sizeof(s_store));
    s_length = 0;
    s_writeCount = 0;
    s_writeFailure = false;
    s_readFailure = false;
    s_eraseFailure = false;
    s_nowMs = 0;
}

void fakeStorageSetWriteFailure(bool fail)
{
    s_writeFailure = fail;
}

void fakeStorageSetReadFailure(bool fail)
{
    s_readFailure = fail;
}

void fakeStorageSetEraseFailure(bool fail)
{
    s_eraseFailure = fail;
}

void fakeStorageCorruptByte(size_t offset, uint8_t mask)
{
    if (offset < s_length) {
        s_store[offset] ^= mask;
    }
}

void fakeStorageTruncate(size_t length)
{
    if (length < s_length) {
        s_length = length;
    }
}

size_t fakeStorageLength(void)
{
    return s_length;
}

int fakeStorageWriteCount(void)
{
    return s_writeCount;
}

void fakeStorageAdvanceMs(uint32_t ms)
{
    s_nowMs += ms;
}

bool halStorageInit(void)
{
    return true;
}

int halStorageRead(uint8_t *buf, size_t bufSize, size_t *outLen)
{
    if (buf == NULL || outLen == NULL || s_readFailure) {
        return -1;
    }
    if (s_length == 0) {
        return 0;
    }

    /*
     * The mock behaves like a file read: it fills the caller's buffer and
     * reports the copied count.  Legacy fixtures inspect the blob prefix with
     * an 8 KiB buffer, which is smaller than the current blob; the storage
     * loader itself always passes a buffer of STORAGE_BLOB_MAX, so it never
     * sees a short read.
     */
    {
        size_t copied = s_length > bufSize ? bufSize : s_length;

        memcpy(buf, s_store, copied);
        *outLen = copied;
        return (int)copied;
    }
}

bool halStorageWrite(const uint8_t *buf, size_t len)
{
    if (s_writeFailure || buf == NULL || len == 0 || len > FAKE_STORAGE_CAPACITY) {
        return false;
    }

    memcpy(s_store, buf, len);
    s_length = len;
    ++s_writeCount;
    return true;
}

bool halStorageErase(void)
{
    if (s_eraseFailure) {
        return false;
    }

    s_length = 0;
    return true;
}

#ifndef FAKE_STORAGE_EXTERNAL_MILLIS
uint32_t platformMillis(void)
{
    return s_nowMs;
}
#endif
