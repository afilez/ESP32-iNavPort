/*
 * C2 parameter storage implementation.
 *
 * Blob layout (little endian):
 *   0  magic "FCGY"
 *   4  uint16 version
 *   6  uint16 payload length in bytes
 *   8  uint32 CRC32 of the payload
 *  12  payload (version 19+):
 *        u16 legacyLen, the legacy segment below, u32 CRC of that segment,
 *        then seventeen PG blocks as {id u8, ver u8, len u16, crc32 u32} + data
 *        (version 24 adds the waypoint mission block under id 58, version 23
 *        adds the rc controls block under id 25, version 21 adds the OSD
 *        layouts block under id 57; a version 20 blob carries fourteen blocks
 *        and the absent blocks reset to factory)
 *
 * The legacy segment is the version 16 payload: one int32 per parameter in
 * table order, the 64 logic-condition records (14 bytes each, index order),
 * the 750-byte r65b LED strip block, the 32-byte serialConfig block and the
 * 12-byte r73 rx2 block, then the 336-byte legacy MSP config block.
 *
 * The loader accepts 27, 26, 25, 24, 23, 22, 21, 20 and 19.  Versions 9..18 are discarded
 * wholesale: the parameters, PG blocks and the receiver input block all reset
 * to factory defaults and the discard is counted in the error and block-reset
 * counters.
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
#include "nav/fw_autoland.h"
#include "nav/mission.h"

#include <string.h>

/*
 * Narrow storage test binaries link storage.c without the autoland service.
 * The firmware supplies the strong implementations; these weak fallbacks keep
 * the approach block shape valid (all-zero) in those fixtures.
 */
__attribute__((weak)) size_t
fwAutolandApproachStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < FW_AUTOLAND_APPROACH_BLOB_SIZE) {
        return 0;
    }
    memset(out, 0, FW_AUTOLAND_APPROACH_BLOB_SIZE);
    return FW_AUTOLAND_APPROACH_BLOB_SIZE;
}

__attribute__((weak)) bool
fwAutolandApproachStorageLoad(const uint8_t *in, size_t length)
{
    (void)in;
    return length == FW_AUTOLAND_APPROACH_BLOB_SIZE;
}

__attribute__((weak)) void fwAutolandApproachReset(void)
{
}
#include "param.h"
#include "platform.h"
#include "port_config.h"

#include <stddef.h>
#include <string.h>

#define STORAGE_MAGIC          "FCGY"
#define STORAGE_MAGIC_SIZE     4u
#define STORAGE_HEADER_SIZE    12u
#define STORAGE_VALUE_SIZE     4u
#define STORAGE_V27_IMU_COUNT  2u
#define STORAGE_V28_MAG_COUNT  8
#define STORAGE_V30_MAG_COUNT  6
#define STORAGE_V25_PID_COUNT  12
#define STORAGE_BLOB_MAX       8192u
#define STORAGE_PAYLOAD_MAX    (STORAGE_BLOB_MAX - STORAGE_HEADER_SIZE)
#define STORAGE_DEBOUNCE_MS    1000u
#define STORAGE_PG_WIRE_BYTES                                                 \
    (PG_BLOCK_BLOB_SIZE_TOTAL + STORAGE_PG_BLOCK_COUNT * STORAGE_PG_HEADER_SIZE)

_Static_assert(STORAGE_HEADER_SIZE + STORAGE_V20_PAYLOAD_MAX <= STORAGE_BLOB_MAX,
               "v20 payload exceeds blob");
_Static_assert(STORAGE_HEADER_SIZE + STORAGE_V21_PAYLOAD_MAX <= STORAGE_BLOB_MAX,
               "v21 payload exceeds blob");
_Static_assert(STORAGE_PG_WIRE_BYTES == 4560u,
               "eighteen PG blocks must occupy 4416 + 18*8 bytes");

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
    uint8_t  version;      /* per-PG layout version; must equal the wire byte */
    uint16_t size;
    uint16_t legacySize;   /* pre-v20 width a v19 blob may still carry, else 0 */
    size_t (*blob)(uint8_t *out, size_t capacity);
    bool (*load)(const uint8_t *in, size_t length);
    void (*reset)(void);
} storagePgBlock_t;

static const storagePgBlock_t s_pgBlocks[STORAGE_PG_BLOCK_COUNT] = {
    {2, 1, BOARD_ALIGNMENT_BLOB_SIZE, 0, boardAlignmentStorageBlob,
     boardAlignmentStorageLoad, boardAlignmentReset},
    {4, 1, MOTOR_MIXER_BLOB_SIZE, 0, motorProfileStorageBlob,
     motorProfileStorageLoad, motorProfileReset},
    {11, 1, BATTERY_PROFILES_BLOB_SIZE, 0, batteryProfilesStorageBlob,
     batteryProfilesStorageLoad, batteryProfilesReset},
    {12, 1, CONTROL_RATE_PROFILES_BLOB_SIZE, 60u, controlRateProfilesStorageBlob,
     controlRateProfilesStorageLoad, controlRateProfilesReset},
    {14, 1, PID_PROFILES_BLOB_SIZE, 0, pidProfilesStorageBlob, pidProfilesStorageLoad,
     pidProfilesReset},
    {18, 1, SYSTEM_CONFIG_BLOB_SIZE, 0, systemConfigStorageBlob,
     systemConfigStorageLoad, systemConfigReset},
    {20, 1, MIXER_PROFILES_BLOB_SIZE, 0, mixerProfilesStorageBlob,
     mixerProfilesStorageLoad, mixerProfilesReset},
    {25, 1, RC_CONTROLS_CONFIG_BLOB_SIZE, 0, rcControlsConfigStorageBlob,
     rcControlsConfigStorageLoad, rcControlsConfigReset},
    {30, 2, GPS_CONFIG_BLOB_SIZE, 0, gpsConfigStorageBlob, gpsConfigStorageLoad,
     gpsConfigResetToDefaults},
    {37, 1, ADJUSTMENT_RANGES_BLOB_SIZE, 0, adjustmentRangesStorageBlob,
     adjustmentRangesStorageLoad, adjustmentRangesReset},
    {40, 1, COMPASS_CONFIG_BLOB_SIZE, 0, compassConfigStorageBlob,
     compassConfigStorageLoad, compassConfigReset},
    {41, 1, MODE_CONDITIONS_BLOB_SIZE, 0, modeConditionsStorageBlob,
     modeConditionsStorageLoad, modeConditionsReset},
    {42, 1, SERVO_PARAMS_BLOB_SIZE, 0, servoParamsStorageBlob, servoParamsStorageLoad,
     servoParamsReset},
    {44, 1, RX_INPUT_CONFIG_BLOB_SIZE, 0, rxInputConfigStorageBlob,
     rxInputConfigStorageLoad, rxInputConfigReset},
    {45, 1, BATTERY_METERS_BLOB_SIZE, 0, batteryMetersStorageBlob,
     batteryMetersStorageLoad, batteryMetersReset},
    /* iNav PG_OSD_LAYOUTS_CONFIG is 1025, which cannot fit the 1-byte wire id;
     * 57 is unassigned in iNav 7.1.0-RC1 parameter_group_ids.h (56 -> 4095). */
    {57, 1, OSD_LAYOUTS_BLOB_SIZE, 0, osdLayoutsStorageBlob,
     osdLayoutsStorageLoad, osdLayoutsReset},
    /* PG_WAYPOINT_MISSION_STORAGE is 1007, which cannot fit the 1-byte wire
     * id; 58 is unassigned in iNav 8.0 parameter_group_ids.h (56 -> 1000). */
    {58, 1, WAYPOINT_MISSION_BLOB_SIZE, 0, waypointMissionStorageBlob,
     waypointMissionStorageLoad, waypointMissionReset},
    /* iNav PG_FW_AUTOLAND_APPROACH_CONFIG (1037) cannot fit the 1-byte wire
     * id; 59 is unassigned in iNav 8.0 parameter_group_ids.h. */
    {59, 1, FW_AUTOLAND_APPROACH_BLOB_SIZE, 0, fwAutolandApproachStorageBlob,
     fwAutolandApproachStorageLoad, fwAutolandApproachReset},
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
 * remains the live owner; this block is the persisted projection.  The rx2
 * failsafe window bounds (failsafe_min_rx2/failsafe_max_rx2) and the primary
 * window are appended to the parameter payload only, so this block stays at
 * three fields and the blob version does not change.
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

/* Layout rules for the version-18 legacy segment, which is a v16 payload. */
static bool decodeLegacyLayout(uint16_t version, uint16_t storedLength,
                               uint16_t expectedParams, legacyLayout_t *layout)
{
    memset(layout, 0, sizeof(*layout));

    if (version == STORAGE_VERSION_V16) {
        layout->storedCount = storedParamCount(storedLength,
                                               STORAGE_V16_BLOB_LENGTH(0));
        /* v28 carries the six q15 MAG rows plus the two mag_axis rows, and
         * v27/v26 also carry the two IMU rows removed by v28. */
        if (layout->storedCount < 0 ||
            layout->storedCount >
                (int)(expectedParams / STORAGE_VALUE_SIZE) +
                    (int)STORAGE_V28_MAG_COUNT +
                    (int)STORAGE_V27_IMU_COUNT) {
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

/*
 * Parameter-row migrations.  Each removed run is anchored by the name of the
 * first surviving row that followed it, so the mapping never depends on a
 * numeric index.
 *
 * v31 removed the six invented q15 MAG rows that sat immediately
 * before serial_port_0_function; v29 had already removed the two
 * mag_axis_perm/mag_axis_sign rows from the same block; v28 had removed the
 * two imu_axis rows that sat after led_brightness; v26 removed the twelve
 * invented pid_<axis>_<term> rows that sat between the mag block and the
 * serial block.  A v29/v30 blob has the six-row MAG run, a v28 blob has the
 * combined eight-row MAG+axis run, a v27/v26 blob also has the IMU run, and a
 * v25-or-older blob has all runs.  Removed MAG values are dropped: their
 * meaning changed from q15 to raw counts, so reinterpreting them would corrupt
 * the calibration.
 */
typedef struct {
    const char *anchorName;
    int count;
} removedParamRun_t;

static const removedParamRun_t k_v30Removed[] = {
    { "serial_port_0_function", STORAGE_V30_MAG_COUNT },
};

static const removedParamRun_t k_v28Removed[] = {
    { "serial_port_0_function", STORAGE_V28_MAG_COUNT },
};

static const removedParamRun_t k_v27Removed[] = {
    { "serial_port_0_function", STORAGE_V28_MAG_COUNT },
    { "mode_operator", STORAGE_V27_IMU_COUNT },
};

static const removedParamRun_t k_v25Removed[] = {
    { "serial_port_0_function", STORAGE_V28_MAG_COUNT },
    { "serial_port_0_function", STORAGE_V25_PID_COUNT },
    { "mode_operator", STORAGE_V27_IMU_COUNT },
};

static int tableRowNamed(const char *name)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);

        if (p != NULL && p->name != NULL && strcmp(p->name, name) == 0) {
            return i;
        }
    }
    return -1;
}

static int storedParamIndex(uint16_t version, int storedRow)
{
    const removedParamRun_t *runs;
    size_t runCount;
    int shift = 0;

    if (version >= STORAGE_VERSION) {
        return storedRow;
    }
    if (version >= STORAGE_VERSION_V29) {
        runs = k_v30Removed;
        runCount = sizeof(k_v30Removed) / sizeof(k_v30Removed[0]);
    } else if (version >= STORAGE_VERSION_V28) {
        runs = k_v28Removed;
        runCount = sizeof(k_v28Removed) / sizeof(k_v28Removed[0]);
    } else if (version >= STORAGE_VERSION_V26) {
        runs = k_v27Removed;
        runCount = sizeof(k_v27Removed) / sizeof(k_v27Removed[0]);
    } else {
        runs = k_v25Removed;
        runCount = sizeof(k_v25Removed) / sizeof(k_v25Removed[0]);
    }

    for (size_t i = 0; i < runCount; ++i) {
        int anchor = tableRowNamed(runs[i].anchorName);
        int start;

        if (anchor < 0) {
            return storedRow;
        }
        start = anchor + shift;
        if (storedRow < start) {
            break;
        }
        if (storedRow < start + runs[i].count) {
            return -1;
        }
        shift += runs[i].count;
    }
    return storedRow - shift;
}

static bool applyLegacyPayload(const uint8_t *payload,
                               const legacyLayout_t *layout,
                               uint16_t version)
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
        int row = storedParamIndex(version, i);
        const paramDef_t *p;

        if (row < 0) {
            continue;
        }
        p = paramAt(row);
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
        out[offset + 1] = block->version;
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
 * A block whose header version, length or CRC is wrong resets only itself; the load
 * still succeeds and storageBlockResetCount() advances.  Structural damage
 * (truncated header, duplicate or unknown id) rejects the whole blob.
 */
static bool loadPGBlockRegion(const uint8_t *in, size_t length,
                              uint16_t version)
{
    bool seen[STORAGE_PG_BLOCK_COUNT] = {false};
    size_t offset = 0;

    while (offset < length) {
        uint8_t id;
        uint8_t blockVersion;
        uint16_t blockLength;
        uint32_t blockCrc;
        int index;
        const storagePgBlock_t *block;

        if (length - offset < STORAGE_PG_HEADER_SIZE) {
            return false;
        }
        id = in[offset];
        blockVersion = in[offset + 1];
        blockLength = readU16(in + offset + 2);
        blockCrc = readU32(in + offset + 4);
        index = storagePgBlockIndex(id);
        if (index < 0 || seen[index] ||
            (size_t)STORAGE_PG_HEADER_SIZE + blockLength > length - offset) {
            return false;
        }
        seen[index] = true;
        block = &s_pgBlocks[index];

        bool versionOk = blockVersion == block->version;
        bool widthOk = blockLength == block->size ||
            (version == STORAGE_VERSION_V19 && block->legacySize != 0 &&
             blockLength == block->legacySize);
        bool legacyPid = block->id == 14u &&
            version <= STORAGE_VERSION_V25 &&
            blockLength == PID_PROFILES_V25_BLOB_SIZE;

        if (!versionOk) {
            block->reset();
            ++s_blockResetCount;
        } else if (legacyPid) {
            if (crc32(in + offset + STORAGE_PG_HEADER_SIZE, blockLength) !=
                    blockCrc ||
                !pidProfilesStorageLoadV25(
                    in + offset + STORAGE_PG_HEADER_SIZE, blockLength)) {
                block->reset();
                ++s_blockResetCount;
            } else if (version <= STORAGE_VERSION_V24) {
                pidProfilesMigrateControllerType();
                pidProfilesControllerTypeStoreToParam();
            }
        } else if (!widthOk ||
            crc32(in + offset + STORAGE_PG_HEADER_SIZE, blockLength) !=
                blockCrc) {
            block->reset();
            ++s_blockResetCount;
        } else if (!block->load(in + offset + STORAGE_PG_HEADER_SIZE,
                                blockLength)) {
            ++s_blockResetCount;
        } else if (block->id == 14u && version != STORAGE_VERSION) {
            pidProfilesMigrateControllerType();
        }
        offset += (size_t)STORAGE_PG_HEADER_SIZE + blockLength;
    }

    /*
     * A block the blob does not carry (a v20 blob has no OSD layouts block) is
     * reset to its factory value instead of keeping stale RAM.  A missing block
     * is not a failure, so s_blockResetCount is not incremented for it.
     */
    for (size_t i = 0; i < STORAGE_PG_BLOCK_COUNT; ++i) {
        if (!seen[i]) {
            s_pgBlocks[i].reset();
        }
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
    waypointMissionReset();
    fwAutolandApproachReset();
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
        waypointMissionReset();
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

    if (version != STORAGE_VERSION &&
        version != STORAGE_VERSION_V30 &&
        version != STORAGE_VERSION_V29 &&
        version != STORAGE_VERSION_V28 &&
        version != STORAGE_VERSION_V27 &&
        version != STORAGE_VERSION_V26 &&
        version != STORAGE_VERSION_V25 &&
        version != STORAGE_VERSION_V24 &&
        version != STORAGE_VERSION_V23 &&
        version != STORAGE_VERSION_V22 &&
        version != STORAGE_VERSION_V21 &&
        version != STORAGE_VERSION_OSD_LAYOUTS &&
        version != STORAGE_VERSION_V19) {
        /* No migration: a pre-v19 blob is discarded wholesale. */
        ++s_blockResetCount;
        return rejectLoad();
    }

    {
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
            !applyLegacyPayload(payload + 2u, &layout, version)) {
            return rejectLoad();
        }

        pgResetAll();
        if (!loadPGBlockRegion(payload + 2u + legacyLength + 4u,
                               (size_t)storedLength - 2u - legacyLength - 4u,
                               version)) {
            return rejectLoad();
        }
        pidProfilesControllerTypeStoreToParam();
        return true;
    }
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
