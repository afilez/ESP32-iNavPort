/*
 * C2 parameter storage implementation.
 *
 * Blob layout (little endian):
 *   0  magic "FCGY"
 *   4  uint16 version
 *   6  uint16 payload length in bytes
 *   8  uint32 CRC32 of the payload
 *  12  payload (version 17):
 *        u16 legacyLen, the legacy segment below, u32 CRC of that segment,
 *        then nine PG blocks as {id u8, ver u8, len u16, crc32 u32} + data
 *
 * The legacy segment is the version 16 payload: one int32 per parameter in
 * table order, the 64 logic-condition records (14 bytes each, index order),
 * the 750-byte r65b LED strip block, the 32-byte serialConfig block and the
 * 12-byte r73 rx2 block, then the 336-byte legacy MSP config block.
 *
 * Version 14 payloads always carry all five blocks: the current 194-value
 * parameter table, the logic-condition records, the LED block, the serial
 * block and the rx2 block.  Version 13 carries the first four, version 12
 * carries the parameter/logic/LED blocks, version 11 the older 188-value block
 * followed by the logic block, version 10 the 177-value block.  Version 9
 * payloads carry parameter values only.  Older payloads load as a prefix of
 * the current table, so the appended parameters keep their compiled defaults
 * and the blocks that postdate the blob reset.
 *
 * The parameter payload uses a fixed four-byte signed value per entry.  C1
 * stores every supported type in an int32-sized slot and exposes it through
 * paramGet(), so a fixed width keeps the format independent of the live type
 * enum.
 */

#include "storage.h"

#include "fc/logic_conditions.h"
#include "hal_storage.h"
#include "led/led_config.h"
#include "param.h"
#include "platform.h"
#include "port_config.h"

#include <stddef.h>
#include <string.h>

#define STORAGE_MAGIC          "FCGY"
#define STORAGE_MAGIC_SIZE     4u
#define STORAGE_HEADER_SIZE    12u
#define STORAGE_VALUE_SIZE     4u
#define STORAGE_BLOB_MAX       8192u
#define STORAGE_PAYLOAD_MAX    (STORAGE_BLOB_MAX - STORAGE_HEADER_SIZE)
#define STORAGE_DEBOUNCE_MS    1000u
#define STORAGE_PG_BLOCK_COUNT 9u
#define STORAGE_PG_HEADER_SIZE 8u
#define STORAGE_PG_WIRE_BYTES                                                 \
    (PG_BLOCK_BLOB_SIZE_TOTAL + STORAGE_PG_BLOCK_COUNT * STORAGE_PG_HEADER_SIZE)
#define STORAGE_BLOCK_VER      1u

_Static_assert(STORAGE_HEADER_SIZE + STORAGE_V17_PAYLOAD_MAX <= STORAGE_BLOB_MAX,
               "v17 payload exceeds blob");
_Static_assert(STORAGE_PG_WIRE_BYTES == 1427u,
               "nine PG blocks must occupy 1355 + 9*8 bytes");

static uint8_t s_blob[STORAGE_BLOB_MAX];
static bool s_initialized;
static bool s_haveSaved;
static uint32_t s_lastSaveMs;
static uint32_t s_errorCount;
static uint16_t s_blockResetCount;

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

static uint16_t paramPayloadLength(void)
{
    int count = paramCount();

    if (count <= 0 || count > (int)STORAGE_MAX_PARAMS) {
        return 0;
    }
    return (uint16_t)((uint32_t)count * STORAGE_VALUE_SIZE);
}

/*
 * Block table in ascending PG id order, which is also the writer order. Since
 * storage.c enumerates these explicitly it does not need the registry, and the
 * reader accepts any order as long as no id repeats.
 */
typedef struct {
    uint8_t  id;
    uint16_t size;
    size_t (*blob)(uint8_t *out, size_t capacity);
    bool (*load)(const uint8_t *in, size_t length);
    void (*reset)(void);
} storagePgBlock_t;

static const storagePgBlock_t s_pgBlocks[STORAGE_PG_BLOCK_COUNT] = {
    {11, BATTERY_PROFILES_BLOB_SIZE, batteryProfilesStorageBlob,
     batteryProfilesStorageLoad, batteryProfilesReset},
    {12, CONTROL_RATE_PROFILES_BLOB_SIZE, controlRateProfilesStorageBlob,
     controlRateProfilesStorageLoad, controlRateProfilesReset},
    {14, PID_PROFILES_BLOB_SIZE, pidProfilesStorageBlob, pidProfilesStorageLoad,
     pidProfilesReset},
    {18, SYSTEM_CONFIG_BLOB_SIZE, systemConfigStorageBlob,
     systemConfigStorageLoad, systemConfigReset},
    {20, MIXER_PROFILES_BLOB_SIZE, mixerProfilesStorageBlob,
     mixerProfilesStorageLoad, mixerProfilesReset},
    {37, ADJUSTMENT_RANGES_BLOB_SIZE, adjustmentRangesStorageBlob,
     adjustmentRangesStorageLoad, adjustmentRangesReset},
    {41, MODE_CONDITIONS_BLOB_SIZE, modeConditionsStorageBlob,
     modeConditionsStorageLoad, modeConditionsReset},
    {42, SERVO_PARAMS_BLOB_SIZE, servoParamsStorageBlob, servoParamsStorageLoad,
     servoParamsReset},
    {45, BATTERY_METERS_BLOB_SIZE, batteryMetersStorageBlob,
     batteryMetersStorageLoad, batteryMetersReset},
};

static uint16_t fullPayloadLength(void)
{
    int count = paramCount();

    if (count <= 0 || count > (int)STORAGE_MAX_PARAMS) {
        return 0;
    }
    return (uint16_t)(2u + STORAGE_V16_BLOB_LENGTH(count) + 4u +
                      STORAGE_PG_WIRE_BYTES);
}

/*
 * Append-only parameter tables make an older blob a strict prefix of the
 * current value array.  Derive the stored count from the layout instead of
 * requiring today's paramCount(): adding receiver_type must not discard a
 * valid v14/v15/v16 blob written before that append.
 */
static int storedParamCount(uint16_t storedLength, size_t blockBytes)
{
    uint16_t valueBytes;

    if (storedLength < blockBytes) {
        return -1;
    }
    valueBytes = (uint16_t)(storedLength - blockBytes);
    if ((valueBytes % STORAGE_VALUE_SIZE) != 0u) {
        return -1;
    }
    return (int)(valueBytes / STORAGE_VALUE_SIZE);
}

static bool buildPayload(uint8_t *payload, uint16_t length)
{
    int count = paramCount();
    uint16_t expected = paramPayloadLength();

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

/*
 * The rx2 block repeats the three PG 2013 values verbatim so a future layout
 * can grow PG_RX2_CONFIG without moving the parameter payload.  The C1 table
 * remains the live owner; this block is the persisted projection.
 */
#ifndef PARAM_DEFAULTS_NO_MIXER
static const char *const s_rx2ParamNames[3] = {
    "receiver2_type",
    "serialrx_provider_rx2",
    "failsafe_channel_rx2",
};
#endif

static bool buildRx2Block(uint8_t *out)
{
    if (out == NULL) {
        return false;
    }
#ifndef PARAM_DEFAULTS_NO_MIXER
    for (size_t i = 0; i < sizeof(s_rx2ParamNames) / sizeof(s_rx2ParamNames[0]);
         ++i) {
        int32_t value = 0;

        if (!paramGet(s_rx2ParamNames[i], &value)) {
            return false;
        }
        writeU32(out + i * STORAGE_VALUE_SIZE, (uint32_t)value);
    }
#else
    /* The reduced console fixture omits the PG 2013 parameters; keep the
     * block length stable and leave the three values at zero. */
    memset(out, 0, STORAGE_RX2_BLOCK_SIZE);
#endif
    return true;
}

static void loadRx2Block(const uint8_t *in)
{
#ifndef PARAM_DEFAULTS_NO_MIXER
    for (size_t i = 0; i < sizeof(s_rx2ParamNames) / sizeof(s_rx2ParamNames[0]);
         ++i) {
        (void)paramSet(s_rx2ParamNames[i],
                       (int32_t)readU32(in + i * STORAGE_VALUE_SIZE), NULL);
    }
#else
    (void)in;
#endif
}

size_t logicConditionsStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < LOGIC_CONDITION_BLOB_SIZE) {
        return 0;
    }

    for (uint8_t i = 0; i < MAX_LOGIC_CONDITIONS; i++) {
        logicCondition_t condition;
        size_t offset = (size_t)i * LOGIC_CONDITION_WIRE_SIZE;

        if (!logicConditionsGet(i, &condition) ||
            logicConditionSerialize(&condition, &out[offset],
                                    capacity - offset) !=
                LOGIC_CONDITION_WIRE_SIZE) {
            return 0;
        }
    }
    return LOGIC_CONDITION_BLOB_SIZE;
}

bool logicConditionsStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != LOGIC_CONDITION_BLOB_SIZE) {
        logicConditionsInit();
        return false;
    }

    for (uint8_t i = 0; i < MAX_LOGIC_CONDITIONS; i++) {
        logicCondition_t condition;
        size_t offset = (size_t)i * LOGIC_CONDITION_WIRE_SIZE;

        memset(&condition, 0, sizeof(condition));
        if (!logicConditionDeserialize(&condition, &in[offset],
                                       LOGIC_CONDITION_WIRE_SIZE) ||
            !logicConditionsSet(i, &condition)) {
            logicConditionsInit();
            return false;
        }
    }
    return true;
}

typedef struct {
    int  storedCount;
    bool hasLogicBlock;
    bool hasLedBlock;
    bool hasSerialBlock;
    bool hasRx2Block;
    bool hasLegacyBlock;
} legacyLayout_t;

/* Version-specific layout rules for the legacy (version < 17) segment. */
static bool decodeLegacyLayout(uint16_t version, uint16_t storedLength,
                               uint16_t expectedParams, legacyLayout_t *layout)
{
    memset(layout, 0, sizeof(*layout));

    if (version == STORAGE_VERSION_V16) {
        layout->storedCount = storedParamCount(storedLength,
                                               STORAGE_V16_BLOB_LENGTH(0));
        if (layout->storedCount < 0 ||
            layout->storedCount >
                (int)(expectedParams / STORAGE_VALUE_SIZE)) {
            return false;
        }
        layout->hasLogicBlock = true;
        layout->hasLedBlock = true;
        layout->hasSerialBlock = true;
        layout->hasRx2Block = true;
        layout->hasLegacyBlock = true;
    } else if (version == STORAGE_VERSION_LEGACY_CONFIG) {
        layout->storedCount = storedParamCount(storedLength,
                                               STORAGE_V15_BLOB_LENGTH(0));
        if (layout->storedCount < 0 ||
            layout->storedCount >
                (int)(expectedParams / STORAGE_VALUE_SIZE)) {
            return false;
        }
        layout->hasLogicBlock = true;
        layout->hasLedBlock = true;
        layout->hasSerialBlock = true;
        layout->hasRx2Block = true;
    } else if (version == STORAGE_VERSION_PRE_LEGACY) {
        layout->storedCount = storedParamCount(storedLength,
                                               STORAGE_V14_BLOB_LENGTH(0));
        if (layout->storedCount < 0 ||
            layout->storedCount >
                (int)(expectedParams / STORAGE_VALUE_SIZE)) {
            return false;
        }
        layout->hasLogicBlock = true;
        layout->hasLedBlock = true;
        layout->hasSerialBlock = true;
        layout->hasRx2Block = true;
    } else if (version == STORAGE_VERSION_RX2_PARAMS) {
        if (storedLength != STORAGE_V13_BLOB_LENGTH(STORAGE_V13_PARAM_COUNT)) {
            return false;
        }
        layout->hasLogicBlock = true;
        layout->hasLedBlock = true;
        layout->hasSerialBlock = true;
        layout->storedCount = (int)STORAGE_V13_PARAM_COUNT;
    } else if (version == STORAGE_VERSION_SERIAL_BLOCK) {
        if (storedLength != STORAGE_V12_BLOB_LENGTH(STORAGE_V12_PARAM_COUNT)) {
            return false;
        }
        layout->hasLogicBlock = true;
        layout->hasLedBlock = true;
        layout->storedCount = (int)STORAGE_V12_PARAM_COUNT;
    } else if (version == STORAGE_VERSION_LED_PARAMS) {
        if (storedLength !=
            STORAGE_V11_PARAM_COUNT * STORAGE_VALUE_SIZE +
                LOGIC_CONDITION_BLOB_SIZE) {
            return false;
        }
        layout->hasLogicBlock = true;
        layout->storedCount = (int)STORAGE_V11_PARAM_COUNT;
    } else if (version == STORAGE_VERSION_LOGIC_BLOCK) {
        if (storedLength !=
            STORAGE_V10_PARAM_COUNT * STORAGE_VALUE_SIZE +
                LOGIC_CONDITION_BLOB_SIZE) {
            return false;
        }
        layout->hasLogicBlock = true;
        layout->storedCount = (int)STORAGE_V10_PARAM_COUNT;
    } else if (version == STORAGE_VERSION_PARAMS_ONLY) {
        if (storedLength > expectedParams ||
            (storedLength % STORAGE_VALUE_SIZE) != 0u) {
            return false;
        }
        layout->storedCount = (int)(storedLength / STORAGE_VALUE_SIZE);
    } else {
        return false;
    }
    return true;
}

static bool applyLegacyPayload(const uint8_t *payload,
                               const legacyLayout_t *layout)
{
    int32_t values[STORAGE_MAX_PARAMS];
    const size_t paramBytes =
        (size_t)layout->storedCount * STORAGE_VALUE_SIZE;

    for (int i = 0; i < layout->storedCount; ++i) {
        values[i] = (int32_t)readU32(payload + (size_t)i * STORAGE_VALUE_SIZE);
    }

    paramDefaults();
    logicConditionsInit();
    ledConfigInit();
    mspLegacyConfigInit();

    for (int i = 0; i < layout->storedCount; ++i) {
        const paramDef_t *p = paramAt(i);

        if (p == NULL || p->name == NULL ||
            !paramSetFromStorage(p->name, values[i])) {
            return false;
        }
    }

    if (layout->hasLogicBlock &&
        !logicConditionsStorageLoad(payload + paramBytes,
                                    LOGIC_CONDITION_BLOB_SIZE)) {
        return false;
    }
    if (layout->hasLedBlock &&
        !ledConfigStorageLoad(payload + paramBytes + LOGIC_CONDITION_BLOB_SIZE,
                              LED_CONFIG_BLOB_SIZE)) {
        return false;
    }

    if (layout->hasSerialBlock) {
        (void)portConfigStorageLoad(
            payload + paramBytes + LOGIC_CONDITION_BLOB_SIZE +
                LED_CONFIG_BLOB_SIZE,
            STORAGE_SERIAL_BLOCK_SIZE);
    } else {
        portConfigLoadFromLegacyParams();
    }

    if (layout->hasRx2Block) {
        loadRx2Block(payload + paramBytes + LOGIC_CONDITION_BLOB_SIZE +
                     LED_CONFIG_BLOB_SIZE + STORAGE_SERIAL_BLOCK_SIZE);
    }

    if (layout->hasLegacyBlock &&
        !mspLegacyConfigStorageLoad(
            payload + paramBytes + LOGIC_CONDITION_BLOB_SIZE +
                LED_CONFIG_BLOB_SIZE + STORAGE_SERIAL_BLOCK_SIZE +
                STORAGE_RX2_BLOCK_SIZE,
            MSP_LEGACY_CONFIG_BLOB_SIZE)) {
        return false;
    }
    return true;
}

static bool buildLegacySegment(uint8_t *segment, uint16_t length)
{
    uint16_t paramLength = paramPayloadLength();
    size_t offset;

    if (segment == NULL || paramLength == 0 ||
        length != (uint16_t)STORAGE_V16_BLOB_LENGTH(paramCount())) {
        return false;
    }
    if (!buildPayload(segment, paramLength)) {
        return false;
    }

    offset = paramLength;
    if (logicConditionsStorageBlob(segment + offset, length - offset) !=
        LOGIC_CONDITION_BLOB_SIZE) {
        return false;
    }
    offset += LOGIC_CONDITION_BLOB_SIZE;
    if (ledConfigStorageBlob(segment + offset, length - offset) !=
        LED_CONFIG_BLOB_SIZE) {
        return false;
    }
    offset += LED_CONFIG_BLOB_SIZE;
    if (portConfigStorageBlob(segment + offset, length - offset) !=
        STORAGE_SERIAL_BLOCK_SIZE) {
        return false;
    }
    offset += STORAGE_SERIAL_BLOCK_SIZE;
    if (!buildRx2Block(segment + offset)) {
        return false;
    }
    offset += STORAGE_RX2_BLOCK_SIZE;
    if (mspLegacyConfigStorageBlob(segment + offset, length - offset) !=
        MSP_LEGACY_CONFIG_BLOB_SIZE) {
        return false;
    }
    return true;
}

static bool buildPGBlockRegion(uint8_t *out, size_t capacity)
{
    size_t offset = 0;

    for (size_t i = 0; i < STORAGE_PG_BLOCK_COUNT; i++) {
        const storagePgBlock_t *block = &s_pgBlocks[i];
        const size_t wire = (size_t)STORAGE_PG_HEADER_SIZE + block->size;

        if (capacity - offset < wire) {
            return false;
        }
        out[offset] = block->id;
        out[offset + 1] = STORAGE_BLOCK_VER;
        writeU16(out + offset + 2, block->size);
        if (block->blob(out + offset + STORAGE_PG_HEADER_SIZE, block->size) !=
            block->size) {
            return false;
        }
        writeU32(out + offset + 4,
                 crc32(out + offset + STORAGE_PG_HEADER_SIZE, block->size));
        offset += wire;
    }
    return offset == STORAGE_PG_WIRE_BYTES;
}

static int storagePgBlockIndex(uint8_t id)
{
    for (size_t i = 0; i < STORAGE_PG_BLOCK_COUNT; i++) {
        if (s_pgBlocks[i].id == id) {
            return (int)i;
        }
    }
    return -1;
}

/*
 * A block whose header length or CRC is wrong resets only itself; the load
 * still succeeds and storageBlockResetCount() advances.  Structural damage
 * (truncated header, duplicate or unknown id) rejects the whole blob.
 */
static bool loadPGBlockRegion(const uint8_t *in, size_t length)
{
    bool seen[STORAGE_PG_BLOCK_COUNT] = {false};
    size_t offset = 0;

    while (offset < length) {
        uint8_t id;
        uint16_t blockLength;
        uint32_t blockCrc;
        int index;
        const storagePgBlock_t *block;

        if (length - offset < STORAGE_PG_HEADER_SIZE) {
            return false;
        }
        id = in[offset];
        blockLength = readU16(in + offset + 2);
        blockCrc = readU32(in + offset + 4);
        index = storagePgBlockIndex(id);
        if (index < 0 || seen[index] ||
            (size_t)STORAGE_PG_HEADER_SIZE + blockLength > length - offset) {
            return false;
        }
        seen[index] = true;
        block = &s_pgBlocks[index];

        if (blockLength != block->size ||
            crc32(in + offset + STORAGE_PG_HEADER_SIZE, blockLength) !=
                blockCrc) {
            block->reset();
            ++s_blockResetCount;
        } else if (!block->load(in + offset + STORAGE_PG_HEADER_SIZE,
                                blockLength)) {
            ++s_blockResetCount;
        }
        offset += (size_t)STORAGE_PG_HEADER_SIZE + blockLength;
    }
    return true;
}

static bool rejectLoad(void)
{
    ++s_errorCount;
    paramDefaults();
    logicConditionsInit();
    ledConfigInit();
    mspLegacyConfigInit();
    portConfigInit();
    pgResetAll();
    return false;
}

bool storageInit(void)
{
    s_initialized = false;
    s_haveSaved = false;
    s_lastSaveMs = 0;
    s_errorCount = 0;
    s_blockResetCount = 0;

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
        logicConditionsInit();
        ledConfigInit();
        mspLegacyConfigInit();
        portConfigInit();
        pgResetAll();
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
    uint16_t expectedParams = paramPayloadLength();
    const uint8_t *payload = s_blob + STORAGE_HEADER_SIZE;

    if (storedLength > STORAGE_PAYLOAD_MAX ||
        (size_t)STORAGE_HEADER_SIZE + storedLength != len) {
        return rejectLoad();
    }
    if (storedLength == 0 || expectedParams == 0) {
        return rejectLoad();
    }

    if (version == STORAGE_VERSION) {
        uint16_t legacyLength;
        uint32_t legacyCrc;
        legacyLayout_t layout;

        if (storedLength < 2u + 4u) {
            return rejectLoad();
        }
        legacyLength = readU16(payload);
        if ((size_t)legacyLength + 2u + 4u > storedLength) {
            return rejectLoad();
        }
        if (crc32(payload, 2u + legacyLength) != storedCrc) {
            return rejectLoad();
        }
        legacyCrc = readU32(payload + 2u + legacyLength);
        if (crc32(payload + 2u, legacyLength) != legacyCrc) {
            return rejectLoad();
        }
        if (!decodeLegacyLayout(STORAGE_VERSION_V16, legacyLength,
                                expectedParams, &layout) ||
            !applyLegacyPayload(payload + 2u, &layout)) {
            return rejectLoad();
        }

        pgResetAll();
        if (!loadPGBlockRegion(payload + 2u + legacyLength + 4u,
                               (size_t)storedLength - 2u - legacyLength - 4u)) {
            return rejectLoad();
        }
        return true;
    }

    legacyLayout_t layout;

    if (!decodeLegacyLayout(version, storedLength, expectedParams, &layout)) {
        return rejectLoad();
    }
    if (crc32(payload, storedLength) != storedCrc) {
        return rejectLoad();
    }
    if (!applyLegacyPayload(payload, &layout)) {
        return rejectLoad();
    }
    pgResetAll();
    /* Version < 17 has no control-rate block; profile 0 carries the persisted
     * MSP_RC_TUNING values across the format change. */
    controlRateProfilesImportLegacy();
    return true;
}

static bool storageWrite(bool force)
{
    uint32_t now = platformMillis();
    uint16_t legacyLength = (uint16_t)STORAGE_V16_BLOB_LENGTH(paramCount());
    uint16_t length = fullPayloadLength();
    uint8_t *payload = s_blob + STORAGE_HEADER_SIZE;
    size_t blockOffset;

    if (!s_initialized) {
        return false;
    }

    if (!force && s_haveSaved &&
        (uint32_t)(now - s_lastSaveMs) < STORAGE_DEBOUNCE_MS) {
        return true;
    }

    if (length == 0 || length > STORAGE_PAYLOAD_MAX || legacyLength == 0) {
        ++s_errorCount;
        return false;
    }

    writeU16(payload, legacyLength);
    if (!buildLegacySegment(payload + 2u, legacyLength)) {
        ++s_errorCount;
        return false;
    }
    writeU32(payload + 2u + legacyLength, crc32(payload + 2u, legacyLength));

    blockOffset = 2u + (size_t)legacyLength + 4u;
    if (!buildPGBlockRegion(payload + blockOffset,
                            (size_t)length - blockOffset)) {
        ++s_errorCount;
        return false;
    }

    memcpy(s_blob, STORAGE_MAGIC, STORAGE_MAGIC_SIZE);
    writeU16(s_blob + 4, STORAGE_VERSION);
    writeU16(s_blob + 6, length);
    writeU32(s_blob + 8, crc32(payload, 2u + legacyLength));

    if (!halStorageWrite(s_blob, STORAGE_HEADER_SIZE + (size_t)length)) {
        ++s_errorCount;
        return false;
    }

    s_lastSaveMs = now;
    s_haveSaved = true;
    return true;
}

bool storageSave(void)
{
    return storageWrite(false);
}

bool storageSaveForce(void)
{
    return storageWrite(true);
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
    uint16_t legacyLength = (uint16_t)STORAGE_V16_BLOB_LENGTH(paramCount());
    uint8_t *payload = s_blob + STORAGE_HEADER_SIZE;

    if (!s_initialized || paramCount() <= 0 ||
        legacyLength > STORAGE_PAYLOAD_MAX - 2u - 4u) {
        return 0;
    }

    writeU16(payload, legacyLength);
    if (!buildLegacySegment(payload + 2u, legacyLength)) {
        return 0;
    }
    return crc32(payload, 2u + legacyLength);
}

uint32_t storageErrorCount(void)
{
    return s_errorCount;
}

uint16_t storageBlockResetCount(void)
{
    return s_blockResetCount;
}
