#include "unity.h"

#include "fake_storage.h"
#include "hal_storage.h"
#include "param.h"
#include "storage.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define BLOB_HEADER_SIZE 12u
#define BLOB_MAX         4096u

static uint8_t s_raw[5000];

void setUp(void)
{
    fakeStorageReset();
    TEST_ASSERT_TRUE(paramInit());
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
    int32_t expected[160];

    TEST_ASSERT_TRUE(paramCount() > 0);
    TEST_ASSERT_TRUE(paramCount() <= 160);

    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);
        int32_t target = 0;
        int32_t applied = 0;

        TEST_ASSERT_NOT_NULL(p);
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
    writeU16(blob + 4, (uint16_t)(paramVersion() + 1u));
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

static void test_prefix_blob_keeps_stored_values(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length = 0;
    int32_t applied = 0;
    int32_t value = 0;
    const uint16_t oldPayload = 2u * 4u;

    TEST_ASSERT_TRUE(paramSet("att_kp", 111, &applied));
    TEST_ASSERT_TRUE(paramSet("att_ki", 222, &applied));
    TEST_ASSERT_TRUE(storageSave());

    length = readStored(blob, sizeof(blob));
    TEST_ASSERT_TRUE(length > BLOB_HEADER_SIZE + oldPayload);
    writeU16(blob + 6, oldPayload);
    writeU32(blob + 12, 111);
    writeU32(blob + 16, 222);
    writeU32(blob + 8, crc32(blob + BLOB_HEADER_SIZE, oldPayload));
    writeStored(blob, BLOB_HEADER_SIZE + oldPayload);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(111, value);
    TEST_ASSERT_TRUE(paramGet("att_ki", &value));
    TEST_ASSERT_EQUAL_INT32(222, value);
    TEST_ASSERT_TRUE(paramGet("att_accel_lpf", &value));
    TEST_ASSERT_EQUAL_INT32(7282, value);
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
    RUN_TEST(test_storage_crc_tracks_values);
    RUN_TEST(test_prefix_blob_keeps_stored_values);
    RUN_TEST(test_pwm_range_round_trip);
    return UNITY_END();
}
