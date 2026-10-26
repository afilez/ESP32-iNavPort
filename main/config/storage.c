/*
 * C2 parameter storage implementation.
 *
 * Blob layout (little endian):
 *   0  magic "FCGY"
 *   4  uint16 version
 *   6  uint16 payload length in bytes
 *   8  uint32 CRC32 of the payload
 *  12  payload: one int32 per parameter, in table order
 *
 * The payload uses a fixed four-byte signed value per entry.  C1 stores every
 * supported type in an int32-sized slot and exposes it through paramGet(), so a
 * fixed width keeps the format independent of the live type enum.
 */

#include "storage.h"

#include "hal_storage.h"
#include "param.h"
#include "platform.h"

#include <stddef.h>
#include <string.h>

#define STORAGE_MAGIC          "FCGY"
#define STORAGE_MAGIC_SIZE     4u
#define STORAGE_HEADER_SIZE    12u
#define STORAGE_VALUE_SIZE     4u
#define STORAGE_BLOB_MAX       4096u
#define STORAGE_PAYLOAD_MAX    (STORAGE_BLOB_MAX - STORAGE_HEADER_SIZE)
#define STORAGE_DEBOUNCE_MS    1000u
#define STORAGE_MAX_PARAMS     160

static uint8_t s_blob[STORAGE_BLOB_MAX];
static bool s_initialized;
static bool s_haveSaved;
static uint32_t s_lastSaveMs;
static uint32_t s_errorCount;

static uint16_t readU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t readU32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void writeU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void writeU32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;

    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 1u) != 0u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }

    return crc ^ 0xFFFFFFFFu;
}

static uint16_t payloadLength(void)
{
    int count = paramCount();

    if (count <= 0 || count > STORAGE_MAX_PARAMS) {
        return 0;
    }
    return (uint16_t)((uint32_t)count * STORAGE_VALUE_SIZE);
}

static bool buildPayload(uint8_t *payload, uint16_t length)
{
    int count = paramCount();
    uint16_t expected = payloadLength();

    if (payload == NULL || expected == 0 || length != expected) {
        return false;
    }

    for (int i = 0; i < count; ++i) {
        const paramDef_t *p = paramAt(i);
        int32_t value = 0;

        if (p == NULL || p->name == NULL || !paramGet(p->name, &value)) {
            return false;
        }
        writeU32(payload + (size_t)i * STORAGE_VALUE_SIZE, (uint32_t)value);
    }

    return true;
}

static bool rejectLoad(void)
{
    ++s_errorCount;
    paramDefaults();
    return false;
}

bool storageInit(void)
{
    s_initialized = false;
    s_haveSaved = false;
    s_lastSaveMs = 0;
    s_errorCount = 0;

    s_initialized = halStorageInit();
    return s_initialized;
}

bool storageLoad(void)
{
    size_t len = 0;
    int read = 0;

    if (!s_initialized) {
        return false;
    }

    read = halStorageRead(s_blob, sizeof(s_blob), &len);
    if (read < 0) {
        return rejectLoad();
    }
    if (read == 0) {
        paramDefaults();
        return true;
    }
    if ((size_t)read != len || len < STORAGE_HEADER_SIZE) {
        return rejectLoad();
    }

    if (memcmp(s_blob, STORAGE_MAGIC, STORAGE_MAGIC_SIZE) != 0) {
        return rejectLoad();
    }

    uint16_t version = readU16(s_blob + 4);
    uint16_t storedLength = readU16(s_blob + 6);
    uint32_t storedCrc = readU32(s_blob + 8);
    uint16_t expectedLength = payloadLength();

    if (storedLength > STORAGE_PAYLOAD_MAX ||
        (size_t)STORAGE_HEADER_SIZE + storedLength != len) {
        return rejectLoad();
    }
    if (storedLength == 0 || expectedLength == 0 ||
        storedLength > expectedLength ||
        (storedLength % STORAGE_VALUE_SIZE) != 0u) {
        return rejectLoad();
    }
    if (version != paramVersion()) {
        return rejectLoad();
    }

    const uint8_t *payload = s_blob + STORAGE_HEADER_SIZE;
    if (crc32(payload, storedLength) != storedCrc) {
        return rejectLoad();
    }

    int32_t values[STORAGE_MAX_PARAMS];
    int count = paramCount();
    int storedCount = (int)(storedLength / STORAGE_VALUE_SIZE);

    for (int i = 0; i < storedCount; ++i) {
        values[i] = (int32_t)readU32(payload + (size_t)i * STORAGE_VALUE_SIZE);
    }

    /*
     * An older blob is a prefix of the current table.  Apply the compiled
     * defaults first, then overwrite the entries the blob contains, so new
     * parameters get their defaults without rewriting the user's values.
     */
    paramDefaults();
    for (int i = 0; i < storedCount; ++i) {
        const paramDef_t *p = paramAt(i);

        if (p == NULL || p->name == NULL ||
            !paramSet(p->name, values[i], NULL)) {
            return rejectLoad();
        }
    }

    return true;
}

bool storageSave(void)
{
    uint32_t now = platformMillis();
    uint16_t length = payloadLength();
    uint8_t *payload = s_blob + STORAGE_HEADER_SIZE;

    if (!s_initialized) {
        return false;
    }

    if (s_haveSaved &&
        (uint32_t)(now - s_lastSaveMs) < STORAGE_DEBOUNCE_MS) {
        return true;
    }

    if (length == 0 || !buildPayload(payload, length)) {
        ++s_errorCount;
        return false;
    }

    memcpy(s_blob, STORAGE_MAGIC, STORAGE_MAGIC_SIZE);
    writeU16(s_blob + 4, paramVersion());
    writeU16(s_blob + 6, length);
    writeU32(s_blob + 8, crc32(payload, length));

    if (!halStorageWrite(s_blob, STORAGE_HEADER_SIZE + (size_t)length)) {
        ++s_errorCount;
        return false;
    }

    s_lastSaveMs = now;
    s_haveSaved = true;
    return true;
}

bool storageErase(void)
{
    if (!s_initialized) {
        return false;
    }

    if (!halStorageErase()) {
        ++s_errorCount;
        return false;
    }

    s_haveSaved = false;
    return true;
}

uint32_t storageCrc(void)
{
    uint16_t length = payloadLength();

    if (!s_initialized || length == 0 ||
        !buildPayload(s_blob + STORAGE_HEADER_SIZE, length)) {
        return 0;
    }

    return crc32(s_blob + STORAGE_HEADER_SIZE, length);
}

uint32_t storageErrorCount(void)
{
    return s_errorCount;
}
