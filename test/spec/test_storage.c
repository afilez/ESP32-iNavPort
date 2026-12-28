#include "unity.h"

#include "fake_storage.h"
#include "control/pid.h"
#include "fc/logic_conditions.h"
#include "hal_storage.h"
#include "nav/mission.h"
#include "nav/safehome.h"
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
#define BLOB_MAX         12288u

static uint8_t s_raw[BLOB_MAX];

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

static void test_ibus_telemetry_type_persists(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("ibus_telemetry_type", 0x87, &applied));
    TEST_ASSERT_EQUAL_INT32(0x87, applied);
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(paramGet("ibus_telemetry_type", &value));
    TEST_ASSERT_EQUAL_INT32(0x87, value);
}

static void test_round_trip_every_param(void)
{
    int32_t expected[387];

    TEST_ASSERT_TRUE(paramCount() > 0);
    TEST_ASSERT_EQUAL_INT(387, paramCount());
    TEST_ASSERT_TRUE(paramCount() <= 387);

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
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, value);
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
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, value);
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
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, value);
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
    TEST_ASSERT_EQUAL_UINT32(1, storageBlockResetCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, value);
    assertDefaults();
}

static void test_craft_name_round_trip(void)
{
    memcpy(systemConfig.craftName, "MY PLANE", 9);

    TEST_ASSERT_TRUE(storageSave());
    systemConfigReset();

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_STRING("MY PLANE", systemConfig.craftName);
}

static void test_old_container_version_rejected(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;

    memcpy(systemConfig.craftName, "OLD", 4);
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    writeU16(blob + 4, 33u);
    writeStored(blob, length);

    memcpy(systemConfig.craftName, "LIVE", 5);
    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT32(1, storageBlockResetCount());
    TEST_ASSERT_EQUAL_STRING("", systemConfig.craftName);
}

static void test_previous_version_35_blob_rejected(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 12345, &applied));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    writeU16(blob + 4, 35u);
    writeStored(blob, length);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT32(1, storageBlockResetCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(13107, value);
    assertDefaults();
}

static void test_previous_version_38_blob_rejected(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 12345, &applied));
    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 1, &applied));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    writeU16(blob + 4, 38u);
    writeStored(blob, length);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT32(1, storageBlockResetCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(13107, value);
    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    assertDefaults();
}

static void test_motor_poles_persists(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("motor_poles", 6, &applied));
    TEST_ASSERT_EQUAL_INT32(6, applied);
    TEST_ASSERT_TRUE(storageSave());

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("motor_poles", &value));
    TEST_ASSERT_EQUAL_INT32(14, value);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("motor_poles", &value));
    TEST_ASSERT_EQUAL_INT32(6, value);
}

static void test_report_cell_voltage_round_trip(void)
{
    int32_t applied = 0;
    int32_t value = -1;

    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 1, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(storageSaveForce());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);

    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(storageSaveForce());
    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 1, &applied));
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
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
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, value);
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
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, value);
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

    TEST_ASSERT_TRUE(paramSet("att_kp", 13107, &applied));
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
 * A blob that still claims the current version but carries a different row
 * count resets the parameter/legacy unit, like iNav resetting one PG; the
 * independent PG block region still loads.  The fixture uses 390 rows, more
 * than the current table.
 */
static void test_pre_change_blob_invalid(void)
{
    static const size_t preChangeRows = 390u;
    uint8_t blob[BLOB_MAX];
    size_t length;
    const size_t legacyOffset = BLOB_HEADER_SIZE + 2u;
    uint16_t oldLegacyLength;
    size_t oldParamBytes;
    size_t newParamBytes;
    size_t delta;
    uint16_t newLegacyLength;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 12345, &applied));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    oldLegacyLength = readU16(blob + BLOB_HEADER_SIZE);
    oldParamBytes = (size_t)paramCount() * 4u;
    newParamBytes = preChangeRows * 4u;
    TEST_ASSERT_TRUE(oldLegacyLength > oldParamBytes);
    TEST_ASSERT_TRUE(newParamBytes > oldParamBytes);
    delta = newParamBytes - oldParamBytes;

    memmove(blob + legacyOffset + newParamBytes,
            blob + legacyOffset + oldParamBytes,
            length - (legacyOffset + oldParamBytes));
    memset(blob + legacyOffset + oldParamBytes, 0, delta);

    newLegacyLength = (uint16_t)(oldLegacyLength + delta);
    writeU16(blob + BLOB_HEADER_SIZE, newLegacyLength);
    writeU32(blob + legacyOffset + newLegacyLength,
             crc32(blob + legacyOffset, newLegacyLength));

    length += delta;
    writeU16(blob + 6, (uint16_t)(length - BLOB_HEADER_SIZE));
    writeU32(blob + 8, crc32(blob + BLOB_HEADER_SIZE, 2u + newLegacyLength));
    writeStored(blob, length);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT32(1, storageBlockResetCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, value);
}

/*
 * The previous 386-row parameter payload at the current container version
 * resets the legacy parameter unit while the independent PG blocks still
 * load.
 */
static void test_previous_row_count_386_resets_legacy_unit(void)
{
    static const size_t previousRows = 386u;
    uint8_t blob[BLOB_MAX];
    size_t length;
    size_t oldParamBytes;
    size_t newParamBytes;
    const size_t legacyOffset = BLOB_HEADER_SIZE + 2u;
    uint16_t oldLegacyLength;
    uint16_t newLegacyLength;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("motor_poles", 6, &applied));
    TEST_ASSERT_EQUAL_INT32(6, applied);
    systemConfig.current_profile_index = 2;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    oldLegacyLength = readU16(blob + BLOB_HEADER_SIZE);
    oldParamBytes = (size_t)paramCount() * 4u;
    newParamBytes = previousRows * 4u;
    TEST_ASSERT_TRUE(oldParamBytes > newParamBytes);
    TEST_ASSERT_EQUAL_size_t(4u, oldParamBytes - newParamBytes);

    memmove(blob + legacyOffset + newParamBytes,
            blob + legacyOffset + oldParamBytes,
            length - (legacyOffset + oldParamBytes));
    length -= oldParamBytes - newParamBytes;
    newLegacyLength = (uint16_t)(oldLegacyLength - (oldParamBytes - newParamBytes));
    writeU16(blob + BLOB_HEADER_SIZE, newLegacyLength);
    writeU32(blob + legacyOffset + newLegacyLength,
             crc32(blob + legacyOffset, newLegacyLength));
    writeU16(blob + 6, (uint16_t)(length - BLOB_HEADER_SIZE));
    writeU32(blob + 8, crc32(blob + BLOB_HEADER_SIZE, 2u + newLegacyLength));
    writeStored(blob, length);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT32(1, storageBlockResetCount());
    TEST_ASSERT_TRUE(paramGet("motor_poles", &value));
    TEST_ASSERT_EQUAL_INT32(14, value);
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
}

/*
 * The current container must round-trip the full safehome store: 8 records.
 */
static void test_current_safehome_round_trip(void)
{
    for (uint8_t i = 0; i < MAX_SAFE_HOMES; ++i) {
        navSafeHome_t *home = &safeHomeConfig[i];

        home->enabled = (uint8_t)(i & 1u);
        home->lat = 3000000 + (int32_t)i;
        home->lon = 4000000 + (int32_t)i;
    }

    TEST_ASSERT_TRUE(storageSave());

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    safehomeReset();
    TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfig[1].enabled);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    for (uint8_t i = 0; i < MAX_SAFE_HOMES; ++i) {
        const navSafeHome_t *home = &safeHomeConfig[i];

        TEST_ASSERT_EQUAL_UINT8((uint8_t)(i & 1u), home->enabled);
        TEST_ASSERT_EQUAL_INT32(3000000 + (int32_t)i, home->lat);
        TEST_ASSERT_EQUAL_INT32(4000000 + (int32_t)i, home->lon);
    }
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
    TEST_ASSERT_EQUAL_INT(167, (int)OSD_ITEM_COUNT);
    TEST_ASSERT_EQUAL_UINT32(1336u, OSD_LAYOUTS_BLOB_SIZE);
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
    (void)length;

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
    TEST_ASSERT_EQUAL_UINT8(0, gpsConfig.provider);
    TEST_ASSERT_EQUAL_UINT8(6, gpsConfig.sbasMode);
    TEST_ASSERT_EQUAL_UINT8(3, gpsConfig.dynModel);
    TEST_ASSERT_EQUAL_UINT8(6, gpsConfig.gpsMinSats);
    TEST_ASSERT_EQUAL_UINT8(10, gpsConfig.ubloxNavHz);
    TEST_ASSERT_EQUAL_UINT8(5, gpsConfig.autoBaudMax);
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
    static const struct {
        uint8_t id;
        uint16_t size;
    } expected[] = {
        {63u, SAFEHOME_BLOB_SIZE},
    };
    uint8_t blob[BLOB_MAX];
    size_t length;
    size_t wire = 0;
    size_t offset;
    size_t blocks = 0;

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));

    TEST_ASSERT_EQUAL_UINT32(39u, STORAGE_VERSION);
    TEST_ASSERT_EQUAL_UINT32(20u, STORAGE_PG_BLOCK_COUNT);
    TEST_ASSERT_EQUAL_UINT32(4600u, PG_BLOCK_BLOB_SIZE_TOTAL);
    TEST_ASSERT_EQUAL_INT(387, paramCount());
    offset = BLOB_HEADER_SIZE + 2u + (size_t)readU16(blob + BLOB_HEADER_SIZE) +
             4u;
    while (offset + STORAGE_PG_HEADER_SIZE <= length) {
        uint16_t blockLength = readU16(blob + offset + 2u);

        if (offset + STORAGE_PG_HEADER_SIZE + blockLength > length) {
            break;
        }
        ++blocks;
        offset += STORAGE_PG_HEADER_SIZE + blockLength;
    }
    TEST_ASSERT_EQUAL_size_t(STORAGE_PG_BLOCK_COUNT, blocks);

    size_t gps = findPgBlock(blob, length, 30u, &wire);
    TEST_ASSERT_TRUE(gps != 0u);
    TEST_ASSERT_EQUAL_UINT8(2u, blob[gps + 1u]);

    size_t align = findPgBlock(blob, length, 2u, &wire);
    TEST_ASSERT_TRUE(align != 0u);
    TEST_ASSERT_EQUAL_UINT8(1u, blob[align + 1u]);

    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); ++i) {
        size_t block = findPgBlock(blob, length, expected[i].id, &wire);

        TEST_ASSERT_TRUE(block != 0u);
        TEST_ASSERT_EQUAL_UINT8(1u, blob[block + 1u]);
        TEST_ASSERT_EQUAL_UINT16(expected[i].size,
                                 readU16(blob + block + 2u));
        TEST_ASSERT_EQUAL_size_t((size_t)STORAGE_PG_HEADER_SIZE +
                                     expected[i].size,
                                 wire);
    }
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
    TEST_ASSERT_EQUAL_UINT8(3, gpsConfig.provider);
    TEST_ASSERT_EQUAL_UINT8(2, gpsConfig.sbasMode);
    TEST_ASSERT_EQUAL_UINT8(5, gpsConfig.dynModel);
    TEST_ASSERT_EQUAL_UINT8(8, gpsConfig.gpsMinSats);
    TEST_ASSERT_EQUAL_UINT8(7, gpsConfig.autoBaudMax);
    TEST_ASSERT_EQUAL_UINT8(25, gpsConfig.ubloxNavHz);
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
    RUN_TEST(test_craft_name_round_trip);
    RUN_TEST(test_old_container_version_rejected);
    RUN_TEST(test_previous_version_35_blob_rejected);
    RUN_TEST(test_previous_version_38_blob_rejected);
    RUN_TEST(test_motor_poles_persists);
    RUN_TEST(test_report_cell_voltage_round_trip);
    RUN_TEST(test_magic_mismatch_rejected);
    RUN_TEST(test_read_failure_keeps_defaults_and_counts);
    RUN_TEST(test_erase_then_load_defaults_silently);
    RUN_TEST(test_debounce_two_saves_in_window);
    RUN_TEST(test_force_save_ignores_debounce);
    RUN_TEST(test_storage_crc_tracks_values);
    RUN_TEST(test_pwm_range_round_trip);
    RUN_TEST(test_ibus_telemetry_type_persists);
    RUN_TEST(test_rx2_block_round_trip);
    RUN_TEST(test_corrupt_serial_block_keeps_params_and_led);
    RUN_TEST(test_truncated_led_block_rejected);
    RUN_TEST(test_msp_write_then_save_load_read_back);
    RUN_TEST(test_osd_layout_round_trip);
    RUN_TEST(test_current_blob_loads_identically);
    RUN_TEST(test_current_safehome_round_trip);
    RUN_TEST(test_pre_change_blob_invalid);
    RUN_TEST(test_previous_row_count_386_resets_legacy_unit);
    RUN_TEST(test_corrupt_rc_controls_block_resets_only_that_block);
    RUN_TEST(test_corrupt_osd_block_resets_only_that_block);
    RUN_TEST(test_osd_layout_factory_defaults);
    RUN_TEST(test_v24_mission_block_round_trip);
    RUN_TEST(test_pg_block_versions_written);
    RUN_TEST(test_gps_block_version_mismatch_resets_params);
    RUN_TEST(test_gps_block_version_two_preserves_params);
    RUN_TEST(test_corrupt_mission_block_resets_only_that_block);
    return UNITY_END();
}
