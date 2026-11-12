#include "unity.h"

#include "fake_storage.h"
#include "control/pid.h"
#include "fc/logic_conditions.h"
#include "hal_storage.h"
#include "nav/mission.h"
#include "nav/waypoint.h"
#include "param.h"
#include "osd/osd.h"
#include "param_defaults.h"
#include "port_config.h"
#include "storage.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define BLOB_HEADER_SIZE 12u
#define LEGACY_OFFSET    (BLOB_HEADER_SIZE + 2u)
#define BLOB_MAX         8192u

static uint8_t s_raw[5000];

void setUp(void)
{
    fakeStorageReset();
    TEST_ASSERT_TRUE(paramInit());
    logicConditionsInit();
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
}

void tearDown(void)
{
}

static void assertDefaults(void)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);
        int32_t live = 0;

        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_TRUE(paramGet(p->name, &live));
        TEST_ASSERT_EQUAL_INT32(p->defaultValue, live);
    }
}

static size_t readStored(uint8_t *buf, size_t bufSize)
{
    size_t len = 0;
    int read = halStorageRead(buf, bufSize, &len);

    TEST_ASSERT_TRUE(read > 0);
    TEST_ASSERT_EQUAL_size_t((size_t)read, len);
    return len;
}

static void writeStored(const uint8_t *buf, size_t len)
{
    TEST_ASSERT_TRUE(halStorageWrite(buf, len));
}

static uint16_t readU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void writeU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint32_t readU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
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
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

static size_t findPgBlock(const uint8_t *blob, size_t length, uint8_t id,
                          size_t *wire)
{
    uint16_t legacyLength = readU16(blob + BLOB_HEADER_SIZE);
    size_t offset = BLOB_HEADER_SIZE + 2u + legacyLength + 4u;

    while (offset + STORAGE_PG_HEADER_SIZE <= length) {
        uint16_t blockLength = readU16(blob + offset + 2u);
        size_t blockWire = STORAGE_PG_HEADER_SIZE + blockLength;

        if (offset + blockWire > length) {
            break;
        }
        if (blob[offset] == id) {
            if (wire != NULL) {
                *wire = blockWire;
            }
            return offset;
        }
        offset += blockWire;
    }
    return 0u;
}

static void removePgBlock(uint8_t *blob, size_t *length, uint8_t id)
{
    size_t wire = 0u;
    size_t offset = findPgBlock(blob, *length, id, &wire);

    TEST_ASSERT_TRUE(offset != 0u);
    memmove(blob + offset, blob + offset + wire, *length - offset - wire);
    *length -= wire;
    writeU16(blob + 6, (uint16_t)(*length - BLOB_HEADER_SIZE));
}

static void writeMissionRecord(uint8_t *dst, const waypoint_t *wp)
{
    memcpy(dst + 0, &wp->lat, 4);
    memcpy(dst + 4, &wp->lon, 4);
    memcpy(dst + 8, &wp->alt, 4);
    memcpy(dst + 12, &wp->p1, 2);
    memcpy(dst + 14, &wp->p2, 2);
    memcpy(dst + 16, &wp->p3, 2);
    dst[18] = wp->action;
    dst[19] = wp->flag;
}

static void buildThreePointMission(uint8_t *block)
{
    waypoint_t wp;

    memset(block, 0, WAYPOINT_MISSION_BLOB_SIZE);
    memset(&wp, 0, sizeof(wp));
    wp.lat = 1000000;
    wp.lon = 2000000;
    wp.alt = 3000;
    wp.action = NAV_WP_ACTION_WAYPOINT;
    writeMissionRecord(block + 0U * WAYPOINT_MISSION_RECORD_SIZE, &wp);
    wp.lat = 1100000;
    wp.lon = 2100000;
    wp.alt = 4000;
    wp.p1 = 5;
    writeMissionRecord(block + 1U * WAYPOINT_MISSION_RECORD_SIZE, &wp);
    wp.lat = 1200000;
    wp.lon = 2200000;
    wp.alt = 5000;
    wp.flag = NAV_WP_FLAG_LAST;
    writeMissionRecord(block + 2U * WAYPOINT_MISSION_RECORD_SIZE, &wp);
}

/* A true older blob lacks the appended parameters; rewrite them to their
 * compiled defaults before recomputing both CRCs. */
static void writeLegacyParam(uint8_t *blob, size_t paramCount, size_t row,
                             uint32_t value)
{
    size_t legacyOffset = BLOB_HEADER_SIZE + 2u;
    uint16_t legacyLength = readU16(blob + BLOB_HEADER_SIZE);
    uint32_t legacyCrc;

    TEST_ASSERT_TRUE(row < paramCount);
    writeU32(blob + legacyOffset + row * 4u, value);
    legacyCrc = crc32(blob + legacyOffset, legacyLength);
    writeU32(blob + legacyOffset + legacyLength, legacyCrc);
    writeU32(blob + 8, crc32(blob + BLOB_HEADER_SIZE, 2u + legacyLength));
}

static void assertMagNeutral(void)
{
    int32_t value = -1;

    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("magzero_y", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("magzero_z", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(1024, value);
    TEST_ASSERT_TRUE(paramGet("maggain_y", &value));
    TEST_ASSERT_EQUAL_INT32(1024, value);
    TEST_ASSERT_TRUE(paramGet("maggain_z", &value));
    TEST_ASSERT_EQUAL_INT32(1024, value);
    TEST_ASSERT_FALSE(paramGet("mag_scale_x", &value));
    TEST_ASSERT_FALSE(paramGet("mag_ofs_x", &value));
}

static size_t paramRow(const char *name)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);

        if (p != NULL && strcmp(p->name, name) == 0) {
            return (size_t)i;
        }
    }
    TEST_FAIL_MESSAGE("parameter not found");
    return 0;
}

static void insertLegacyValue(uint32_t *values, size_t *count, size_t at,
                              uint32_t value)
{
    TEST_ASSERT_TRUE(at <= *count);
    memmove(&values[at + 1u], &values[at],
            (*count - at) * sizeof(values[0]));
    values[at] = value;
    ++(*count);
}

/*
 * Rewrite the current v31 legacy segment as an older parameter layout.
 * baseEnd is the last v31 row copied; the six old MAG rows are inserted before
 * serial_port_0_function, the v28 axis pair after them, the v25 pid run after
 * that, and the v27 imu pair after led_brightness.
 */
static void convertBlobToLegacy(uint8_t *blob, size_t *length, size_t baseEnd,
                                bool insertAxis, bool insertPid,
                                bool insertImu)
{
    static const uint32_t magDefaults[6] = {
        12345, 12345, 12345, 12345, 12345, 12345
    };
    static const uint32_t axisDefaults[2] = { 0, 4 };
    static const uint32_t pidDefaults[12] = {
        3277, 6554, 0, 0, 3277, 6554, 0, 0, 19661, 6554, 0, 0
    };
    static const uint32_t imuDefaults[2] = { 0, 6 };
    const size_t legacyOffset = BLOB_HEADER_SIZE + 2u;
    uint16_t legacyLength = readU16(blob + BLOB_HEADER_SIZE);
    size_t oldParamBytes = (size_t)paramCount() * 4u;
    size_t count = baseEnd + 1u;
    size_t newParamBytes;
    size_t fixedBytes;
    size_t newLegacyLength;
    uint32_t values[384];
    size_t serial = paramRow("serial_port_0_function");
    size_t led = paramRow("led_brightness");

    TEST_ASSERT_TRUE(count <= sizeof(values) / sizeof(values[0]));
    TEST_ASSERT_TRUE((size_t)legacyLength >= oldParamBytes);
    for (size_t i = 0; i < count; ++i) {
        values[i] = readU32(blob + legacyOffset + i * 4u);
    }

    for (size_t i = 0; i < 6u; ++i) {
        insertLegacyValue(values, &count, serial + i, magDefaults[i]);
    }
    if (insertAxis) {
        for (size_t i = 0; i < 2u; ++i) {
            insertLegacyValue(values, &count, serial + 6u + i,
                              axisDefaults[i]);
        }
    }
    if (insertPid) {
        for (size_t i = 0; i < 12u; ++i) {
            insertLegacyValue(values, &count, serial + 8u + i,
                              pidDefaults[i]);
        }
    }
    if (insertImu) {
        size_t imuAt = led + 6u + (insertAxis ? 2u : 0u) +
                       (insertPid ? 12u : 0u) + 1u;

        for (size_t i = 0; i < 2u; ++i) {
            insertLegacyValue(values, &count, imuAt + i, imuDefaults[i]);
        }
    }

    newParamBytes = count * 4u;
    fixedBytes = (size_t)legacyLength - oldParamBytes;
    newLegacyLength = newParamBytes + fixedBytes;
    memmove(blob + legacyOffset + newParamBytes,
            blob + legacyOffset + oldParamBytes,
            *length - (legacyOffset + oldParamBytes));
    for (size_t i = 0; i < count; ++i) {
        writeU32(blob + legacyOffset + i * 4u, values[i]);
    }
    writeU16(blob + BLOB_HEADER_SIZE, (uint16_t)newLegacyLength);
    writeU32(blob + legacyOffset + newLegacyLength,
             crc32(blob + legacyOffset, newLegacyLength));
    *length += newParamBytes - oldParamBytes;
    writeU16(blob + 6, (uint16_t)(*length - BLOB_HEADER_SIZE));
    writeU32(blob + 8, crc32(blob + BLOB_HEADER_SIZE, 2u + newLegacyLength));
}

static void convertBlobToV25Params(uint8_t *blob, size_t *length)
{
    convertBlobToLegacy(blob, length,
                        paramRow("geozone_safehome_as_inclusive"),
                        true, true, true);
}

static void convertBlobToV27Params(uint8_t *blob, size_t *length)
{
    convertBlobToLegacy(blob, length,
                        paramRow("geozone_safehome_as_inclusive"),
                        true, false, true);
}

static void convertBlobToV28Params(uint8_t *blob, size_t *length)
{
    convertBlobToLegacy(blob, length,
                        paramRow("geozone_safehome_as_inclusive"),
                        true, false, false);
}

static void convertBlobToV29Params(uint8_t *blob, size_t *length)
{
    convertBlobToLegacy(blob, length, paramRow("mag_declination") - 1u,
                        false, false, false);
}

static void convertBlobToV30Params(uint8_t *blob, size_t *length)
{
    convertBlobToLegacy(blob, length, paramRow("mag_declination"),
                        false, false, false);
}

/*
 * Narrow the current 1080-byte PG 14 record to the 168-byte v25 record.  The
 * gains come from bank_mc; v24 and older leave pidControllerType as the
 * padding byte it was, v25 keeps it.
 */
static void convertPidBlockToV25(uint8_t *blob, size_t *length,
                                 bool keepControllerType)
{
    size_t wire = 0;
    size_t offset = findPgBlock(blob, *length, 14u, &wire);
    size_t newWire = STORAGE_PG_HEADER_SIZE + PID_PROFILES_V25_BLOB_SIZE;
    uint8_t legacy[PID_PROFILES_V25_BLOB_SIZE];

    TEST_ASSERT_TRUE(offset != 0u);
    TEST_ASSERT_EQUAL_UINT16(PID_PROFILES_BLOB_SIZE,
                             readU16(blob + offset + 2u));
    memset(legacy, 0, sizeof(legacy));
    for (int i = 0; i < MAX_PID_PROFILE_COUNT; i++) {
        pidProfile_t profile;
        uint8_t *dst = legacy + (size_t)i * 56u;

        memcpy(&profile,
               blob + offset + STORAGE_PG_HEADER_SIZE +
                   (size_t)i * sizeof(profile),
               sizeof(profile));
        writeU32(dst + 0u, (uint32_t)profile.bank_mc.pid[PID_ROLL].P);
        writeU32(dst + 4u, (uint32_t)profile.bank_mc.pid[PID_ROLL].I);
        writeU32(dst + 8u, (uint32_t)profile.bank_mc.pid[PID_ROLL].D);
        writeU32(dst + 12u, (uint32_t)profile.bank_mc.pid[PID_ROLL].FF);
        writeU32(dst + 16u, (uint32_t)profile.bank_mc.pid[PID_PITCH].P);
        writeU32(dst + 20u, (uint32_t)profile.bank_mc.pid[PID_PITCH].I);
        writeU32(dst + 24u, (uint32_t)profile.bank_mc.pid[PID_PITCH].D);
        writeU32(dst + 28u, (uint32_t)profile.bank_mc.pid[PID_PITCH].FF);
        writeU32(dst + 32u, (uint32_t)profile.bank_mc.pid[PID_YAW].P);
        writeU32(dst + 36u, (uint32_t)profile.bank_mc.pid[PID_YAW].I);
        writeU32(dst + 40u, (uint32_t)profile.bank_mc.pid[PID_YAW].D);
        writeU32(dst + 44u, (uint32_t)profile.bank_mc.pid[PID_YAW].FF);
        writeU16(dst + 48u, (uint16_t)profile.max_angle_inclination[0]);
        writeU16(dst + 50u, (uint16_t)profile.max_angle_inclination[1]);
        writeU16(dst + 52u, (uint16_t)profile.fixedWingReferenceAirspeed);
        dst[54] = keepControllerType ? profile.pidControllerType : 0u;
    }

    memmove(blob + offset + newWire, blob + offset + wire,
            *length - offset - wire);
    memcpy(blob + offset + STORAGE_PG_HEADER_SIZE, legacy, sizeof(legacy));
    writeU16(blob + offset + 2u, (uint16_t)PID_PROFILES_V25_BLOB_SIZE);
    writeU32(blob + offset + 4u, crc32(legacy, sizeof(legacy)));
    *length -= wire - newWire;
    writeU16(blob + 6, (uint16_t)(*length - BLOB_HEADER_SIZE));
}

static void test_empty_store_keeps_defaults(void)
{
    TEST_ASSERT_TRUE(storageLoad());
    assertDefaults();
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
}

static void test_save_load_round_trip(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 12345, &applied));
    TEST_ASSERT_EQUAL_INT32(12345, applied);
    TEST_ASSERT_TRUE(paramSet("att_accel_lpf", -1000, &applied));
    TEST_ASSERT_EQUAL_INT32(-1000, applied);

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(12345, value);
    TEST_ASSERT_TRUE(paramGet("att_accel_lpf", &value));
    TEST_ASSERT_EQUAL_INT32(-1000, value);
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
}

static void test_round_trip_every_param(void)
{
    int32_t expected[384];

    TEST_ASSERT_TRUE(paramCount() > 0);
    TEST_ASSERT_TRUE(paramCount() <= 384);

    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);
        int32_t target = 0;
        int32_t applied = 0;

        TEST_ASSERT_NOT_NULL(p);
        if (strncmp(p->name, "serial_port_", 12) == 0) {
            TEST_ASSERT_TRUE(paramGet(p->name, &expected[i]));
            continue;
        }
        target = p->defaultValue < p->max ? p->defaultValue + 1 : p->defaultValue - 1;
        TEST_ASSERT_TRUE(paramSet(p->name, target, &applied));
        expected[i] = applied;
    }

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());

    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);
        int32_t live = 0;

        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_TRUE(paramGet(p->name, &live));
        if (strncmp(p->name, "serial_port_", 12) == 0) {
            /* Read-only mirrors are rebuilt from the serial block. */
            continue;
        }
        TEST_ASSERT_EQUAL_INT32(expected[i], live);
    }
}

static void test_crc_corruption_rejected(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 12345, &applied));
    TEST_ASSERT_TRUE(storageSave());

    fakeStorageCorruptByte(BLOB_HEADER_SIZE, 0xFFu);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(32768, value);
    assertDefaults();
}

static void test_truncated_blob_rejected(void)
{
    int32_t applied = 0;
    int32_t value = 0;
    size_t length = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 12345, &applied));
    TEST_ASSERT_TRUE(storageSave());

    length = fakeStorageLength();
    TEST_ASSERT_TRUE(length > BLOB_HEADER_SIZE);
    fakeStorageTruncate(length - 1);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(32768, value);
    assertDefaults();
}

static void test_oversized_blob_rejected(void)
{
    int32_t value = 0;

    memset(s_raw, 0xA5, sizeof(s_raw));
    writeStored(s_raw, sizeof(s_raw));

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(32768, value);
    assertDefaults();
}

static void test_write_failure_reported(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 12345, &applied));
    fakeStorageSetWriteFailure(true);

    TEST_ASSERT_FALSE(storageSave());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(12345, value);
}

static void test_version_mismatch_rejected(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 12345, &applied));
    TEST_ASSERT_TRUE(storageSave());

    length = readStored(blob, sizeof(blob));
    writeU16(blob + 4, (uint16_t)(STORAGE_VERSION + 1u));
    writeStored(blob, length);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(32768, value);
    assertDefaults();
}

static void test_magic_mismatch_rejected(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 12345, &applied));
    TEST_ASSERT_TRUE(storageSave());

    length = readStored(blob, sizeof(blob));
    blob[0] = (uint8_t)~blob[0];
    writeStored(blob, length);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(32768, value);
    assertDefaults();
}

static void test_read_failure_keeps_defaults_and_counts(void)
{
    fakeStorageSetReadFailure(true);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    assertDefaults();
}

static void test_erase_then_load_defaults_silently(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 555, &applied));
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(storageErase());

    TEST_ASSERT_EQUAL_INT(0, (int)fakeStorageLength());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(32768, value);
    assertDefaults();
}

static void test_debounce_two_saves_in_window(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 111, &applied));
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());

    TEST_ASSERT_TRUE(paramSet("att_kp", 222, &applied));
    fakeStorageAdvanceMs(100);
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());

    fakeStorageAdvanceMs(900);
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_EQUAL_INT(2, fakeStorageWriteCount());

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(222, value);
}

static void test_force_save_ignores_debounce(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 123, &applied));
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());

    TEST_ASSERT_TRUE(paramSet("att_kp", 456, &applied));
    fakeStorageAdvanceMs(100);
    TEST_ASSERT_TRUE(storageSaveForce());
    TEST_ASSERT_EQUAL_INT(2, fakeStorageWriteCount());

    TEST_ASSERT_TRUE(paramSet("att_kp", 789, &applied));
    fakeStorageAdvanceMs(100);
    TEST_ASSERT_TRUE(storageSaveForce());
    TEST_ASSERT_EQUAL_INT(3, fakeStorageWriteCount());

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(789, value);
}

static void test_storage_crc_tracks_values(void)
{
    int32_t applied = 0;
    uint32_t initial = storageCrc();
    uint32_t changed = 0;
    uint32_t restored = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 999, &applied));
    changed = storageCrc();
    TEST_ASSERT_TRUE(initial != changed);

    TEST_ASSERT_TRUE(paramSet("att_kp", 32768, &applied));
    restored = storageCrc();
    TEST_ASSERT_EQUAL_UINT32(initial, restored);
}

static void test_pwm_range_round_trip(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("pwm_min_us", 1200, &applied));
    TEST_ASSERT_EQUAL_INT32(1200, applied);
    TEST_ASSERT_TRUE(paramSet("pwm_max_us", 1800, &applied));
    TEST_ASSERT_EQUAL_INT32(1800, applied);

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());

    TEST_ASSERT_TRUE(paramGet("pwm_min_us", &value));
    TEST_ASSERT_EQUAL_INT32(1200, value);
    TEST_ASSERT_TRUE(paramGet("pwm_max_us", &value));
    TEST_ASSERT_EQUAL_INT32(1800, value);
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
}

static void test_v11_blob_carries_logic_conditions(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = 0;
    logicCondition_t written;
    logicCondition_t readBack;
    size_t expectedLength;

    memset(&written, 0, sizeof(written));
    written.enabled = 1;
    written.activatorId = 4;
    written.operation = 14;
    written.operandA.type = 2;
    written.operandA.value = -1234;
    written.operandB.type = 3;
    written.operandB.value = 98765;
    written.flags = 0x02;

    TEST_ASSERT_TRUE(logicConditionsSet(12, &written));
    TEST_ASSERT_TRUE(paramSet("att_kp", 4321, &applied));
    TEST_ASSERT_TRUE(storageSave());

    length = readStored(blob, sizeof(blob));
    expectedLength = BLOB_HEADER_SIZE + 2u +
                     (size_t)paramCount() * 4u +
                     LOGIC_CONDITION_BLOB_SIZE + LED_CONFIG_BLOB_SIZE +
                     STORAGE_SERIAL_BLOCK_SIZE + STORAGE_RX2_BLOCK_SIZE +
                     MSP_LEGACY_CONFIG_BLOB_SIZE + 4u +
                     PG_BLOCK_BLOB_SIZE_TOTAL + STORAGE_PG_BLOCK_COUNT * 8u;
    TEST_ASSERT_EQUAL_size_t(expectedLength, length);
    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, (uint16_t)(blob[4] | (blob[5] << 8)));
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(expectedLength - BLOB_HEADER_SIZE),
                             (uint16_t)(blob[6] | (blob[7] << 8)));

    TEST_ASSERT_TRUE(paramDefaults());
    logicConditionsInit();
    TEST_ASSERT_TRUE(storageLoad());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4321, value);
    TEST_ASSERT_TRUE(logicConditionsGet(12, &readBack));
    TEST_ASSERT_EQUAL_MEMORY(&written, &readBack, sizeof(written));
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
}

static void test_v12_led_block_round_trip(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    ledConfig_t config;
    ledConfig_t readBack;
    ledHsv_t color = {123, 45, 67};
    const ledConfig_t *stored;

    memset(&config, 0, sizeof(config));
    config.position = 0x2A;
    config.function = 0x11;
    config.overlay = 0x05;
    config.color = 0x0D;
    config.direction = 0x21;
    config.params = 0x33;

    TEST_ASSERT_TRUE(ledConfigSet(7, &config));
    TEST_ASSERT_TRUE(ledConfigSetColor(3, &color));
    TEST_ASSERT_TRUE(ledConfigSetModeColor(2, 4, 9));
    TEST_ASSERT_TRUE(ledConfigSetSpecialColor(8, 12));
    TEST_ASSERT_TRUE(ledConfigSetVisualBeeper(true));

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));
    TEST_ASSERT_EQUAL_size_t(BLOB_HEADER_SIZE + 2u +
                                 (size_t)paramCount() * 4u +
                                 LOGIC_CONDITION_BLOB_SIZE +
                                 LED_CONFIG_BLOB_SIZE +
                                 STORAGE_SERIAL_BLOCK_SIZE +
                                 STORAGE_RX2_BLOCK_SIZE +
                                 MSP_LEGACY_CONFIG_BLOB_SIZE +
                                 4u + PG_BLOCK_BLOB_SIZE_TOTAL + STORAGE_PG_BLOCK_COUNT * 8u,
                             length);

    ledConfigInit();
    TEST_ASSERT_TRUE(ledConfigSetVisualBeeper(false));
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());

    stored = ledConfigGet(7);
    TEST_ASSERT_NOT_NULL(stored);
    TEST_ASSERT_EQUAL_UINT16(0x2A, stored->position);
    TEST_ASSERT_EQUAL_UINT16(0x11, stored->function);
    TEST_ASSERT_EQUAL_UINT16(0x05, stored->overlay);
    TEST_ASSERT_EQUAL_UINT16(0x0D, stored->color);
    TEST_ASSERT_EQUAL_UINT16(0x21, stored->direction);
    TEST_ASSERT_EQUAL_UINT16(0x33, stored->params);
    TEST_ASSERT_EQUAL_UINT16(123, ledConfigColor(3)->h);
    TEST_ASSERT_EQUAL_UINT8(45, ledConfigColor(3)->s);
    TEST_ASSERT_EQUAL_UINT8(67, ledConfigColor(3)->v);
    TEST_ASSERT_EQUAL_UINT8(9, ledConfigModeColor(2, 4));
    TEST_ASSERT_EQUAL_UINT8(12, ledConfigSpecialColor(8));
    TEST_ASSERT_TRUE(ledConfigVisualBeeper());

    (void)readBack;
}

static void test_truncated_led_block_rejected(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));
    TEST_ASSERT_TRUE(length > BLOB_HEADER_SIZE);
    writeStored(blob, length - 1u);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
}

static void test_v10_blob_without_logic_block_rejected(void)
{
    uint8_t blob[BLOB_MAX];
    uint8_t v10[BLOB_MAX];
    size_t length = 0;
    const size_t v10Payload = 177u * 4u;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 1357, &applied));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));
    TEST_ASSERT_TRUE(length > BLOB_HEADER_SIZE + v10Payload);

    memcpy(v10, blob, BLOB_HEADER_SIZE + v10Payload);
    writeU16(v10 + 4, STORAGE_VERSION_LOGIC_BLOCK);
    writeU16(v10 + 6, (uint16_t)v10Payload);
    writeU32(v10 + 8, crc32(v10 + BLOB_HEADER_SIZE, v10Payload));
    writeStored(v10, BLOB_HEADER_SIZE + v10Payload);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    assertDefaults();
}

/*
 * The 0x2023 handler validates `index` and the 14-byte record and then calls
 * exactly these two functions; this chain proves the write survives a save and
 * reload through the same PG.
 */
static void test_msp_write_then_save_load_read_back(void)
{
    static const uint8_t record[LOGIC_CONDITION_WIRE_SIZE] = {
        0x01, 0x05, 0x0E, 0x02, 0xFE, 0xFF, 0xFF,
        0xFF, 0x03, 0x44, 0x33, 0x22, 0x11, 0x06,
    };
    logicCondition_t parsed;
    logicCondition_t readBack;
    uint8_t wire[LOGIC_CONDITION_WIRE_SIZE];

    memset(&parsed, 0, sizeof(parsed));
    TEST_ASSERT_TRUE(logicConditionDeserialize(&parsed, record, sizeof(record)));
    TEST_ASSERT_TRUE(logicConditionsSet(20, &parsed));
    TEST_ASSERT_TRUE(storageSave());

    logicConditionsInit();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(logicConditionsGet(20, &readBack));
    TEST_ASSERT_EQUAL_MEMORY(&parsed, &readBack, sizeof(parsed));
    TEST_ASSERT_EQUAL_size_t(LOGIC_CONDITION_WIRE_SIZE,
                             logicConditionSerialize(&readBack, wire,
                                                     sizeof(wire)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(record, wire, LOGIC_CONDITION_WIRE_SIZE);
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
}

static void test_corrupt_serial_block_keeps_params_and_led(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    size_t serialOffset;
    ledConfig_t config;
    const ledConfig_t *stored;
    int32_t applied = 0;
    int32_t value = 0;
    serialConfig_t resolved;
    portFunction_t fn = PORT_FUNCTION_NONE;

    memset(&config, 0, sizeof(config));
    config.position = 0x5A;
    TEST_ASSERT_TRUE(ledConfigSet(9, &config));
    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));
    serialOffset = LEGACY_OFFSET + (size_t)paramCount() * 4u +
                   LOGIC_CONDITION_BLOB_SIZE + LED_CONFIG_BLOB_SIZE;
    TEST_ASSERT_EQUAL_size_t(serialOffset + STORAGE_SERIAL_BLOCK_SIZE +
                                 STORAGE_RX2_BLOCK_SIZE +
                                 MSP_LEGACY_CONFIG_BLOB_SIZE +
                                 4u + PG_BLOCK_BLOB_SIZE_TOTAL + STORAGE_PG_BLOCK_COUNT * 8u,
                             length);

    writeU32(blob + serialOffset, 0xFFFFFFFFu);
    {
        /* The serial block lives in the v17 legacy segment, which carries its
         * own CRC; re-seal both it and the header CRC (legacyLen + segment). */
        const uint16_t legacyLen = readU16(blob + BLOB_HEADER_SIZE);

        writeU32(blob + BLOB_HEADER_SIZE + 2u + legacyLen,
                 crc32(blob + BLOB_HEADER_SIZE + 2u, legacyLen));
        writeU32(blob + 8, crc32(blob + BLOB_HEADER_SIZE,
                                 2u + (size_t)legacyLen));
    }
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    ledConfigInit();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    stored = ledConfigGet(9);
    TEST_ASSERT_NOT_NULL(stored);
    TEST_ASSERT_EQUAL_UINT16(0x5A, stored->position);
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&resolved));
    TEST_ASSERT_TRUE(portFunctionFromMask(
        resolved.portConfigs[serialPortToRow(0u)].functionMask, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, fn);
}

static void test_rx2_block_round_trip(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("receiver2_type", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("serialrx_provider_rx2", PORT_PROVIDER_SBUS,
                              &applied));
    TEST_ASSERT_TRUE(paramSet("failsafe_channel_rx2", 5, &applied));

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("receiver2_type", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("serialrx_provider_rx2", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_PROVIDER_SBUS, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_channel_rx2", &value));
    TEST_ASSERT_EQUAL_INT32(5, value);
}

/*
 * The OSD layout block (PG 57) must survive save + load: the Configurator write
 * path saves, reboots, and expects the layout to come back.
 */
static void test_osd_layout_round_trip(void)
{
    osdLayoutsConfig_t *layouts;
    int32_t applied = 0;

    layouts = osdLayouts();
    TEST_ASSERT_NOT_NULL(layouts);
    layouts->item_pos[0][OSD_ALTITUDE] = OSD_POS(3, 4) | OSD_VISIBLE_FLAG;
    layouts->item_pos[0][OSD_CROSSHAIRS] = 0;          /* invisible */
    layouts->item_pos[2][OSD_ALTITUDE] = OSD_POS(7, 9); /* change detection */

    TEST_ASSERT_TRUE(storageSave());

    osdLayoutsReset();
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(1, 0) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_ALTITUDE]);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    layouts = osdLayouts();
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(3, 4) | OSD_VISIBLE_FLAG,
                             layouts->item_pos[0][OSD_ALTITUDE]);
    TEST_ASSERT_EQUAL_UINT16(0, layouts->item_pos[0][OSD_CROSSHAIRS]);
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(7, 9), layouts->item_pos[2][OSD_ALTITUDE]);
}

/*
 * A version 20 blob carries fourteen PG blocks and no OSD layout.  It must
 * still load: the other blocks keep their values and the missing layout block
 * falls back to the factory positions instead of keeping stale RAM.
 */
static void test_v20_blob_without_osd_block_loads(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    size_t v20Length;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 777, &applied));
    systemConfig.current_profile_index = 2;
    osdLayouts()->item_pos[0][OSD_ALTITUDE] = OSD_POS(5, 5) | OSD_VISIBLE_FLAG;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    /* A version 20 blob carries neither the OSD block nor the mission block. */
    convertBlobToV25Params(blob, &length);
    removePgBlock(blob, &length, 57u);
    removePgBlock(blob, &length, 58u);
    v20Length = length;
    writeU16(blob + 4, STORAGE_VERSION_OSD_LAYOUTS);
    writeU16(blob + 6, (uint16_t)(v20Length - BLOB_HEADER_SIZE));
    writeStored(blob, v20Length);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(777, value);
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(1, 0) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_ALTITUDE]);
}

/*
 * A version 21 blob shares the container and the block set with version 22.
 * It must load without any block being reset: the parameter payload, the
 * legacy logic block, a PG block carried in a PG record and the OSD layouts
 * block all keep their values.
 */
static void test_v21_blob_loads_unchanged(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = 0;
    logicCondition_t condition;
    logicCondition_t readBack;

    memset(&condition, 0, sizeof(condition));
    condition.enabled = 1;
    condition.activatorId = 4;
    condition.operation = 14;
    condition.operandA.type = 2;
    condition.operandA.value = -1234;
    condition.operandB.type = 3;
    condition.operandB.value = 98765;
    condition.flags = 0x02;

    TEST_ASSERT_TRUE(logicConditionsSet(3, &condition));
    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    systemConfig.current_profile_index = 2;
    osdLayouts()->item_pos[0][OSD_ALTITUDE] = OSD_POS(6, 7) | OSD_VISIBLE_FLAG;
    TEST_ASSERT_TRUE(storageSave());

    length = readStored(blob, sizeof(blob));
    convertBlobToV25Params(blob, &length);
    writeU16(blob + 4, STORAGE_VERSION_V21);
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    logicConditionsInit();
    pgResetAll();

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(6, 7) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_ALTITUDE]);
    TEST_ASSERT_TRUE(logicConditionsGet(3, &readBack));
    TEST_ASSERT_EQUAL_MEMORY(&condition, &readBack, sizeof(condition));
}

/* The current blob round-trips every block, including the rc controls one. */
static void test_current_blob_loads_identically(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    TEST_ASSERT_TRUE(paramSet("airmode_type", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("airmode_throttle_threshold", 1250, &applied));
    systemConfig.current_profile_index = 2;
    osdLayouts()->item_pos[0][OSD_ALTITUDE] = OSD_POS(6, 7) | OSD_VISIBLE_FLAG;
    TEST_ASSERT_TRUE(storageSave());

    length = readStored(blob, sizeof(blob));
    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(blob + 4));
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    assertMagNeutral();
    TEST_ASSERT_TRUE(paramGet("airmode_type", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("airmode_throttle_threshold", &value));
    TEST_ASSERT_EQUAL_INT32(1250, value);
    TEST_ASSERT_EQUAL_UINT8(1, rcControlsConfig.airmodeHandlingType);
    TEST_ASSERT_EQUAL_UINT16(1250, rcControlsConfig.airmodeThrottleThreshold);
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(6, 7) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_ALTITUDE]);
}

/*
 * A version 22 blob predates both the rc controls block and the three appended
 * parameters.  Removing the block and restoring their compiled values in the
 * legacy segment models that blob: every pre-existing value keeps its value,
 * the missing block loads its defaults and no block reset is counted.
 */
static void test_v22_blob_loads_with_rc_controls_defaults(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    size_t count = (size_t)paramCount();
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    TEST_ASSERT_TRUE(paramSet("airmode_type", 2, &applied));
    TEST_ASSERT_TRUE(paramSet("airmode_throttle_threshold", 1300, &applied));
    TEST_ASSERT_TRUE(paramSet("rx_min_usec", 1000, &applied));
    systemConfig.current_profile_index = 2;
    osdLayouts()->item_pos[0][OSD_ALTITUDE] = OSD_POS(6, 7) | OSD_VISIBLE_FLAG;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    writeLegacyParam(blob, count, paramRow("airmode_type"), 0u);
    writeLegacyParam(blob, count, paramRow("airmode_throttle_threshold"), 1150u);
    writeLegacyParam(blob, count, paramRow("rx_min_usec"), 885u);
    convertBlobToV25Params(blob, &length);
    removePgBlock(blob, &length, 25u);
    writeU16(blob + 4, STORAGE_VERSION_V22);
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_TRUE(paramGet("airmode_type", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("airmode_throttle_threshold", &value));
    TEST_ASSERT_EQUAL_INT32(1150, value);
    TEST_ASSERT_TRUE(paramGet("rx_min_usec", &value));
    TEST_ASSERT_EQUAL_INT32(885, value);
    TEST_ASSERT_TRUE(paramGet("servo_autotrim_rotation_limit", &value));
    TEST_ASSERT_EQUAL_INT32(15, value);
    TEST_ASSERT_EQUAL_UINT8(0, rcControlsConfig.airmodeHandlingType);
    TEST_ASSERT_EQUAL_UINT16(1150, rcControlsConfig.airmodeThrottleThreshold);
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(6, 7) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_ALTITUDE]);
}

/*
 * The rc controls block resets only itself.  deadband is block-only, so a
 * corrupted record proves the block reset while the legacy parameters, the
 * system block and the OSD block keep their values.
 */
static void test_corrupt_rc_controls_block_resets_only_that_block(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    size_t offset;
    size_t wire = 0;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    TEST_ASSERT_TRUE(paramSet("airmode_type", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("airmode_throttle_threshold", 1250, &applied));
    systemConfig.current_profile_index = 3;
    osdLayouts()->item_pos[0][OSD_ALTITUDE] = OSD_POS(8, 2) | OSD_VISIBLE_FLAG;
    rcControlsConfig.deadband = 7;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    offset = findPgBlock(blob, length, 25u, &wire);
    TEST_ASSERT_TRUE(offset != 0u);
    blob[offset + wire - 1u] ^= 0xFFu;
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_TRUE(paramGet("airmode_type", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("airmode_throttle_threshold", &value));
    TEST_ASSERT_EQUAL_INT32(1250, value);
    TEST_ASSERT_EQUAL_UINT8(2, rcControlsConfig.deadband);
    TEST_ASSERT_EQUAL_UINT8(1, rcControlsConfig.airmodeHandlingType);
    TEST_ASSERT_EQUAL_UINT16(1250, rcControlsConfig.airmodeThrottleThreshold);
    TEST_ASSERT_EQUAL_UINT8(3, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(8, 2) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_ALTITUDE]);
}

/*
 * A corrupt block resets only itself: PG 57 is the last block the writer emits,
 * so a flipped byte in its data fails that block CRC and nothing else.
 */
static void test_corrupt_osd_block_resets_only_that_block(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    systemConfig.current_profile_index = 3;
    osdLayouts()->item_pos[0][OSD_ALTITUDE] = OSD_POS(8, 2) | OSD_VISIBLE_FLAG;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    {
        size_t offset;
        size_t wire = 0;

        offset = findPgBlock(blob, length, 57u, &wire);
        TEST_ASSERT_TRUE(offset != 0u);
        blob[offset + wire - 1u] ^= 0xFFu;
    }
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(1, 0) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_ALTITUDE]);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_EQUAL_UINT8(3, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(1, 0) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_ALTITUDE]);
}

/* The current PID block round-trips pidControllerType and the active bank. */
static void test_v24_blob_defaults_pid_controller_type_to_auto(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = -1;
    int32_t value = -1;

    pidProfiles[0].bank_mc.pid[PID_ROLL].P = 12345;
    pidProfilesGainsStoreToParam();
    TEST_ASSERT_TRUE(paramSet("max_angle_inclination_rll", 600, &applied));
    TEST_ASSERT_TRUE(paramSet("angle_kp", 9999, &applied));
    TEST_ASSERT_TRUE(paramSet("pid_type", PID_TYPE_PIFF, NULL));
    pidProfilesSyncControllerTypeFromParam();

    {
        const int32_t fwDefault = pidProfiles[0].bank_fw.pid[PID_ROLL].P;

        TEST_ASSERT_TRUE(storageSave());
        length = readStored(blob, sizeof(blob));
        convertBlobToV25Params(blob, &length);
        convertPidBlockToV25(blob, &length, false);
        writeU16(blob + 4, STORAGE_VERSION_V24);
        writeStored(blob, length);

        TEST_ASSERT_TRUE(paramDefaults());
        pgResetAll();
        TEST_ASSERT_TRUE(storageLoad());
        TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
        TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

        TEST_ASSERT_EQUAL_UINT8(PID_TYPE_AUTO,
                                pidProfiles[0].pidControllerType);
        TEST_ASSERT_EQUAL_INT32(pidGainFromWire(pidGainToWire(12345)),
                                pidProfiles[0].bank_mc.pid[PID_ROLL].P);
        TEST_ASSERT_EQUAL_INT32(fwDefault,
                                pidProfiles[0].bank_fw.pid[PID_ROLL].P);
        TEST_ASSERT_EQUAL_INT16(600, pidProfiles[0].max_angle_inclination[0]);
        TEST_ASSERT_TRUE(paramGet("pid_type", &value));
        TEST_ASSERT_EQUAL_INT32(PID_TYPE_AUTO, value);
        TEST_ASSERT_TRUE(paramGet("angle_kp", &value));
        TEST_ASSERT_EQUAL_INT32(9999, value);
        assertMagNeutral();
    }
}

/*
 * A version 29 blob carries the six old q15 MAG rows but lacks the new tail
 * mag_declination parameter.  Every surviving row keeps its stored value, the
 * old MAG rows are dropped to neutral raw zero/gain, mag_declination falls back
 * to 0, and a save after the load writes v31.
 */
static void test_v29_blob_loads_with_default_declination(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = -1;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    TEST_ASSERT_TRUE(paramSet("accel_scale_z", 4242, &applied));
    TEST_ASSERT_TRUE(paramSet("align_mag", 3, &applied));
    TEST_ASSERT_TRUE(paramSet("led_brightness", 77, &applied));
    TEST_ASSERT_TRUE(paramSet("mode_operator", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("mag_declination", 1234, &applied));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    convertBlobToV29Params(blob, &length);
    writeU16(blob + 4, STORAGE_VERSION_V29);
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_TRUE(paramGet("accel_scale_z", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_TRUE(paramGet("align_mag", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(1024, value);
    TEST_ASSERT_FALSE(paramGet("mag_scale_z", &value));
    TEST_ASSERT_FALSE(paramGet("mag_ofs_x", &value));
    TEST_ASSERT_TRUE(paramGet("led_brightness", &value));
    TEST_ASSERT_EQUAL_INT32(77, value);
    TEST_ASSERT_TRUE(paramGet("mode_operator", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("mag_declination", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);

    TEST_ASSERT_TRUE(storageSaveForce());
    length = readStored(blob, sizeof(blob));
    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(blob + 4));
    TEST_ASSERT_TRUE(paramSet("mag_declination", -637, &applied));
    TEST_ASSERT_TRUE(storageSaveForce());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(paramGet("mag_declination", &value));
    TEST_ASSERT_EQUAL_INT32(-637, value);
}

/*
 * A version 28 blob carries the six old q15 MAG rows and the two removed
 * mag_axis rows.  Loading it must drop that whole run, keep every surviving
 * value (including later parameters), leave no mag_axis_* parameter behind and
 * store neutral raw magzero/maggain.  Saving the migrated result writes v31.
 */
static void test_v28_blob_maps_after_removed_mag_rows(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = -1;
    int magFirst = (int)paramRow("serial_port_0_function");
    size_t v28Count = (size_t)paramCount() - 3u + 2u;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    TEST_ASSERT_TRUE(paramSet("accel_scale_z", 4242, &applied));
    TEST_ASSERT_TRUE(paramSet("align_mag", 3, &applied));
    TEST_ASSERT_TRUE(paramSet("led_brightness", 77, &applied));
    TEST_ASSERT_TRUE(paramSet("mode_operator", 1, &applied));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    convertBlobToV28Params(blob, &length);
    writeLegacyParam(blob, v28Count, (size_t)magFirst + 6u, 5u);
    writeLegacyParam(blob, v28Count, (size_t)magFirst + 7u, 7u);
    writeU16(blob + 4, STORAGE_VERSION_V28);
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_TRUE(paramGet("accel_scale_z", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_TRUE(paramGet("align_mag", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(1024, value);
    TEST_ASSERT_FALSE(paramGet("mag_scale_z", &value));
    TEST_ASSERT_FALSE(paramGet("mag_ofs_x", &value));
    TEST_ASSERT_TRUE(paramGet("led_brightness", &value));
    TEST_ASSERT_EQUAL_INT32(77, value);
    TEST_ASSERT_TRUE(paramGet("mode_operator", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_FALSE(paramGet("mag_axis_perm", &value));
    TEST_ASSERT_FALSE(paramGet("mag_axis_sign", &value));

    TEST_ASSERT_TRUE(storageSaveForce());
    length = readStored(blob, sizeof(blob));
    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(blob + 4));
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(paramGet("align_mag", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
    TEST_ASSERT_TRUE(paramGet("mode_operator", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_FALSE(paramGet("mag_axis_perm", &value));
}

/*
 * A version 27 blob carries the six old MAG rows, the removed mag_axis rows
 * and the imu_axis rows.  Loading it must drop all three runs, keep every later
 * parameter at its stored value, leave no mount parameter behind and store
 * neutral raw magzero/maggain.
 */
static void test_v27_blob_maps_after_removed_imu_rows(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = -1;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    TEST_ASSERT_TRUE(paramSet("led_brightness", 77, &applied));
    TEST_ASSERT_TRUE(paramSet("mode_operator", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("align_board_roll", 1800, &applied));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    convertBlobToV27Params(blob, &length);
    writeU16(blob + 4, STORAGE_VERSION_V27);
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_TRUE(paramGet("led_brightness", &value));
    TEST_ASSERT_EQUAL_INT32(77, value);
    TEST_ASSERT_TRUE(paramGet("mode_operator", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("align_board_roll", &value));
    TEST_ASSERT_EQUAL_INT32(1800, value);
    assertMagNeutral();
    TEST_ASSERT_FALSE(paramGet("imu_axis_perm", &value));
    TEST_ASSERT_FALSE(paramGet("imu_axis_sign", &value));
    TEST_ASSERT_FALSE(paramGet("mag_axis_perm", &value));
    TEST_ASSERT_FALSE(paramGet("mag_axis_sign", &value));
}

/*
 * A version 25 blob is the last pre-bank layout: it carries the same 168-byte
 * PG 14 record and keeps pidControllerType.  Its multicopter gains migrate to
 * bank_mc, bank_fw takes factory values, and the parameters after the removed
 * pid_* run keep their values.
 */
static void test_v25_blob_migrates_gains_and_keeps_the_controller_type(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = -1;
    int32_t value = -1;
    int32_t fwDefault;

    pidProfiles[0].bank_mc.pid[PID_ROLL].P = 12345;
    pidProfilesGainsStoreToParam();
    fwDefault = pidProfiles[0].bank_fw.pid[PID_ROLL].P;
    TEST_ASSERT_TRUE(paramSet("max_angle_inclination_rll", 600, &applied));
    TEST_ASSERT_TRUE(paramSet("angle_kp", 9999, &applied));
    TEST_ASSERT_TRUE(paramSet("led_brightness", 99, &applied));
    TEST_ASSERT_TRUE(paramSet("pid_type", PID_TYPE_PIFF, NULL));
    pidProfilesSyncControllerTypeFromParam();

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));
    convertBlobToV25Params(blob, &length);
    convertPidBlockToV25(blob, &length, true);
    writeU16(blob + 4, STORAGE_VERSION_V25);
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_EQUAL_UINT8(PID_TYPE_PIFF, pidProfiles[0].pidControllerType);
    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(pidGainToWire(12345)),
                                pidProfiles[0].bank_mc.pid[PID_ROLL].P);
    TEST_ASSERT_EQUAL_INT32(fwDefault, pidProfiles[0].bank_fw.pid[PID_ROLL].P);
    TEST_ASSERT_EQUAL_INT16(600, pidProfiles[0].max_angle_inclination[0]);
    TEST_ASSERT_TRUE(paramGet("pid_type", &value));
    TEST_ASSERT_EQUAL_INT32(PID_TYPE_PIFF, value);
    TEST_ASSERT_TRUE(paramGet("angle_kp", &value));
    TEST_ASSERT_EQUAL_INT32(9999, value);
    TEST_ASSERT_TRUE(paramGet("led_brightness", &value));
    TEST_ASSERT_EQUAL_INT32(99, value);
    assertMagNeutral();
}

/* The factory layout is the INAV pgResetFn_osdLayoutsConfig position table. */
static void test_osd_layout_factory_defaults(void)
{
    osdLayouts()->item_pos[0][OSD_ALTITUDE] = 0;
    osdLayouts()->item_pos[0][OSD_MAIN_BATT_VOLTAGE] = 0;
    osdLayoutsReset();

    TEST_ASSERT_EQUAL_UINT16(OSD_POS(1, 0) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_ALTITUDE]);
    TEST_ASSERT_EQUAL_UINT16(OSD_POS(12, 0) | OSD_VISIBLE_FLAG,
                             osdLayouts()->item_pos[0][OSD_MAIN_BATT_VOLTAGE]);
    TEST_ASSERT_EQUAL_UINT16(0, osdLayouts()->item_pos[0][OSD_GPS_SPEED]);
}

static void assertMissionRecordsEmpty(void)
{
    uint8_t block[WAYPOINT_MISSION_BLOB_SIZE];
    const uint8_t zero[WAYPOINT_MISSION_BLOB_SIZE] = {0};

    TEST_ASSERT_EQUAL_size_t(WAYPOINT_MISSION_BLOB_SIZE,
                             waypointMissionStorageBlob(block,
                                                        sizeof(block)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(zero, block, sizeof(block));
}

/*
 * A version 24 blob round-trips the three stored mission records.  The block
 * is the only carrier: waypointMissionReset() empties the RAM copy before the
 * load, exactly like a reboot.
 */
static void test_v24_mission_block_round_trip(void)
{
    uint8_t blob[BLOB_MAX];
    uint8_t mission[WAYPOINT_MISSION_BLOB_SIZE];
    uint8_t readBack[WAYPOINT_MISSION_BLOB_SIZE];
    size_t length = 0;

    buildThreePointMission(mission);
    TEST_ASSERT_TRUE(waypointMissionStorageLoad(mission, sizeof(mission)));
    TEST_ASSERT_TRUE(storageSave());

    length = readStored(blob, sizeof(blob));
    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(blob + 4));

    waypointMissionReset();
    assertMissionRecordsEmpty();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_EQUAL_size_t(WAYPOINT_MISSION_BLOB_SIZE,
                             waypointMissionStorageBlob(readBack,
                                                        sizeof(readBack)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(mission, readBack, sizeof(mission));
}

/*
 * A version 23 blob predates the mission block.  Every pre-existing value keeps
 * its value, the missing block loads the empty mission and no block reset is
 * counted.
 */
static void test_v23_blob_loads_with_an_empty_mission(void)
{
    uint8_t blob[BLOB_MAX];
    uint8_t mission[WAYPOINT_MISSION_BLOB_SIZE];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = 0;

    buildThreePointMission(mission);
    TEST_ASSERT_TRUE(waypointMissionStorageLoad(mission, sizeof(mission)));
    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    systemConfig.current_profile_index = 2;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    removePgBlock(blob, &length, 58u);
    convertBlobToV25Params(blob, &length);
    writeU16(blob + 4, STORAGE_VERSION_V23);
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    waypointMissionReset();

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    assertMissionRecordsEmpty();
}

/*
 * A corrupt mission block resets only itself: a sentinel mission in RAM must
 * be replaced by the empty block, while the parameter and the system block
 * keep their persisted values.
 */
static void test_corrupt_mission_block_resets_only_that_block(void)
{
    uint8_t blob[BLOB_MAX];
    uint8_t mission[WAYPOINT_MISSION_BLOB_SIZE];
    size_t length = 0;
    size_t offset;
    size_t wire = 0;
    int32_t applied = 0;
    int32_t value = 0;

    buildThreePointMission(mission);
    TEST_ASSERT_TRUE(waypointMissionStorageLoad(mission, sizeof(mission)));
    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    systemConfig.current_profile_index = 3;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    offset = findPgBlock(blob, length, 58u, &wire);
    TEST_ASSERT_TRUE(offset != 0u);
    blob[offset + wire - 1u] ^= 0xFFu;
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    memset(mission, 0xFF, sizeof(mission));
    TEST_ASSERT_TRUE(waypointMissionStorageLoad(mission, sizeof(mission)));

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_EQUAL_UINT8(3, systemConfig.current_profile_index);
    assertMissionRecordsEmpty();
}

/*
 * T9: every accepted older layout drops the removed MAG run, never
 * reinterprets the old q15 values as raw counts, keeps the sentinels before and
 * after the run, and preserves mag_declination only from v30 onward.  A save
 * after the load writes a v31 blob that reloads identically.
 */
static void test_t9_mag_neutral_across_v19_to_v30(void)
{
    static const uint16_t versions[] = {
        STORAGE_VERSION_V19, STORAGE_VERSION_OSD_LAYOUTS, STORAGE_VERSION_V21,
        STORAGE_VERSION_V22, STORAGE_VERSION_V23, STORAGE_VERSION_V24,
        STORAGE_VERSION_V25, STORAGE_VERSION_V26, STORAGE_VERSION_V27,
        STORAGE_VERSION_V28, STORAGE_VERSION_V29, STORAGE_VERSION_V30,
    };

    for (size_t i = 0; i < sizeof(versions) / sizeof(versions[0]); ++i) {
        uint8_t blob[BLOB_MAX];
        size_t length;
        int32_t value = -1;
        int32_t applied = 0;
        uint16_t version = versions[i];

        TEST_ASSERT_TRUE(paramDefaults());
        pgResetAll();
        TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
        TEST_ASSERT_TRUE(paramSet("accel_scale_z", 4242, &applied));
        TEST_ASSERT_TRUE(paramSet("align_mag", 3, &applied));
        TEST_ASSERT_TRUE(paramSet("mag_declination", 1234, &applied));
        TEST_ASSERT_TRUE(storageSaveForce());
        length = readStored(blob, sizeof(blob));

        if (version <= STORAGE_VERSION_V25) {
            convertBlobToV25Params(blob, &length);
        } else if (version <= STORAGE_VERSION_V27) {
            convertBlobToV27Params(blob, &length);
        } else if (version == STORAGE_VERSION_V28) {
            convertBlobToV28Params(blob, &length);
        } else if (version == STORAGE_VERSION_V29) {
            convertBlobToV29Params(blob, &length);
        } else {
            convertBlobToV30Params(blob, &length);
        }
        writeU16(blob + 4, version);
        writeStored(blob, length);

        TEST_ASSERT_TRUE(paramDefaults());
        pgResetAll();
        TEST_ASSERT_TRUE(storageLoad());
        TEST_ASSERT_TRUE(paramGet("att_kp", &value));
        TEST_ASSERT_EQUAL_INT32(4242, value);
        TEST_ASSERT_TRUE(paramGet("accel_scale_z", &value));
        TEST_ASSERT_EQUAL_INT32(4242, value);
        TEST_ASSERT_TRUE(paramGet("align_mag", &value));
        TEST_ASSERT_EQUAL_INT32(3, value);
        assertMagNeutral();
        TEST_ASSERT_TRUE(paramGet("mag_declination", &value));
        if (version >= STORAGE_VERSION_V30) {
            TEST_ASSERT_EQUAL_INT32(1234, value);
        } else {
            TEST_ASSERT_EQUAL_INT32(0, value);
        }

        TEST_ASSERT_TRUE(storageSaveForce());
        length = readStored(blob, sizeof(blob));
        TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(blob + 4));
        TEST_ASSERT_TRUE(paramDefaults());
        TEST_ASSERT_TRUE(storageLoad());
        TEST_ASSERT_TRUE(paramGet("att_kp", &value));
        TEST_ASSERT_EQUAL_INT32(4242, value);
        TEST_ASSERT_TRUE(paramGet("accel_scale_z", &value));
        TEST_ASSERT_EQUAL_INT32(4242, value);
        TEST_ASSERT_TRUE(paramGet("align_mag", &value));
        TEST_ASSERT_EQUAL_INT32(3, value);
        assertMagNeutral();
    }
}

static void assertGpsParamsDefault(void)
{
    static const struct { const char *name; int32_t value; } expected[] = {
        {"gps_provider", 0}, {"gps_sbas_mode", 6},
        {"gps_auto_config", 1}, {"gps_auto_baud", 1},
        {"gps_dyn_model", 3}, {"gps_ublox_use_galileo", 0},
        {"gps_ublox_use_beidou", 0}, {"gps_ublox_use_glonass", 0},
        {"gps_min_sats", 6}, {"gps_ublox_nav_hz", 10},
        {"gps_auto_baud_max_supported", 5},
    };

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); ++i) {
        int32_t value = -1;
        TEST_ASSERT_TRUE(paramGet(expected[i].name, &value));
        TEST_ASSERT_EQUAL_INT32(expected[i].value, value);
    }
}

static void setNonDefaultGpsParams(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("gps_provider", 3, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 2, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_dyn_model", 5, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_min_sats", 8, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_auto_baud_max_supported", 7, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_ublox_nav_hz", 25, &applied));
}

static void test_pg_block_versions_written(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length;
    size_t wire = 0;

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    size_t gps = findPgBlock(blob, length, 30u, &wire);
    TEST_ASSERT_TRUE(gps != 0u);
    TEST_ASSERT_EQUAL_UINT8(2u, blob[gps + 1u]);

    size_t align = findPgBlock(blob, length, 2u, &wire);
    TEST_ASSERT_TRUE(align != 0u);
    TEST_ASSERT_EQUAL_UINT8(1u, blob[align + 1u]);
}

static void test_gps_block_version_mismatch_resets_params(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length;
    size_t wire = 0;
    int32_t applied = 0;
    int32_t value = 0;

    setNonDefaultGpsParams();
    TEST_ASSERT_TRUE(paramSet("align_board_roll", 900, &applied));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    size_t gps = findPgBlock(blob, length, 30u, &wire);
    TEST_ASSERT_TRUE(gps != 0u);
    TEST_ASSERT_EQUAL_UINT8(2u, blob[gps + 1u]);
    blob[gps + 1u] = 1u;
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());

    assertGpsParamsDefault();
    TEST_ASSERT_TRUE(paramGet("align_board_roll", &value));
    TEST_ASSERT_EQUAL_INT32(900, value);
}

static void test_gps_block_version_two_preserves_params(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length;
    int32_t value = 0;

    setNonDefaultGpsParams();
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));
    writeStored(blob, length);

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_TRUE(paramGet("gps_provider", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
    TEST_ASSERT_TRUE(paramGet("gps_sbas_mode", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_TRUE(paramGet("gps_dyn_model", &value));
    TEST_ASSERT_EQUAL_INT32(5, value);
    TEST_ASSERT_TRUE(paramGet("gps_min_sats", &value));
    TEST_ASSERT_EQUAL_INT32(8, value);
    TEST_ASSERT_TRUE(paramGet("gps_auto_baud_max_supported", &value));
    TEST_ASSERT_EQUAL_INT32(7, value);
    TEST_ASSERT_TRUE(paramGet("gps_ublox_nav_hz", &value));
    TEST_ASSERT_EQUAL_INT32(25, value);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_empty_store_keeps_defaults);
    RUN_TEST(test_save_load_round_trip);
    RUN_TEST(test_round_trip_every_param);
    RUN_TEST(test_crc_corruption_rejected);
    RUN_TEST(test_truncated_blob_rejected);
    RUN_TEST(test_oversized_blob_rejected);
    RUN_TEST(test_write_failure_reported);
    RUN_TEST(test_version_mismatch_rejected);
    RUN_TEST(test_magic_mismatch_rejected);
    RUN_TEST(test_read_failure_keeps_defaults_and_counts);
    RUN_TEST(test_erase_then_load_defaults_silently);
    RUN_TEST(test_debounce_two_saves_in_window);
    RUN_TEST(test_force_save_ignores_debounce);
    RUN_TEST(test_storage_crc_tracks_values);
    RUN_TEST(test_pwm_range_round_trip);
    RUN_TEST(test_v12_led_block_round_trip);
    RUN_TEST(test_rx2_block_round_trip);
    RUN_TEST(test_corrupt_serial_block_keeps_params_and_led);
    RUN_TEST(test_truncated_led_block_rejected);
    RUN_TEST(test_v11_blob_carries_logic_conditions);
    RUN_TEST(test_v10_blob_without_logic_block_rejected);
    RUN_TEST(test_msp_write_then_save_load_read_back);
    RUN_TEST(test_osd_layout_round_trip);
    RUN_TEST(test_v20_blob_without_osd_block_loads);
    RUN_TEST(test_v21_blob_loads_unchanged);
    RUN_TEST(test_current_blob_loads_identically);
    RUN_TEST(test_v22_blob_loads_with_rc_controls_defaults);
    RUN_TEST(test_corrupt_rc_controls_block_resets_only_that_block);
    RUN_TEST(test_corrupt_osd_block_resets_only_that_block);
    RUN_TEST(test_osd_layout_factory_defaults);
    RUN_TEST(test_v24_mission_block_round_trip);
    RUN_TEST(test_v24_blob_defaults_pid_controller_type_to_auto);
    RUN_TEST(test_v25_blob_migrates_gains_and_keeps_the_controller_type);
    RUN_TEST(test_v29_blob_loads_with_default_declination);
    RUN_TEST(test_v28_blob_maps_after_removed_mag_rows);
    RUN_TEST(test_pg_block_versions_written);
    RUN_TEST(test_gps_block_version_mismatch_resets_params);
    RUN_TEST(test_gps_block_version_two_preserves_params);
    RUN_TEST(test_v27_blob_maps_after_removed_imu_rows);
    RUN_TEST(test_t9_mag_neutral_across_v19_to_v30);
    RUN_TEST(test_v23_blob_loads_with_an_empty_mission);
    RUN_TEST(test_corrupt_mission_block_resets_only_that_block);
    return UNITY_END();
}
