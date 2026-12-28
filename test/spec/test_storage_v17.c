#include "unity.h"

#include "config/param.h"
#include "config/pg.h"
#include "config/storage.h"
#include "control/mixer.h"
#include "control/pid.h"
#include "fake_storage.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "fc/logic_conditions.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "hal_storage.h"
#include "led/led_config.h"
#include "sensors/battery.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BLOB_HEADER_SIZE 12u
#define BLOCK_HEADER_SIZE 8u
#define BLOCK_COUNT STORAGE_PG_BLOCK_COUNT
#define BLOCK_WIRE_BYTES (PG_BLOCK_BLOB_SIZE_TOTAL + BLOCK_COUNT * BLOCK_HEADER_SIZE)

static uint8_t s_raw[12288];

void setUp(void)
{
    fakeStorageReset();
    TEST_ASSERT_TRUE(paramInit());
    logicConditionsInit();
    ledConfigInit();
    mspLegacyConfigInit();
    pgResetAll();
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());
}

void tearDown(void)
{
}

static uint16_t readU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t readU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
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

static size_t readStored(uint8_t *buf, size_t bufSize)
{
    size_t len = 0;
    int read = halStorageRead(buf, bufSize, &len);

    TEST_ASSERT_TRUE(read > 0);
    TEST_ASSERT_EQUAL_size_t((size_t)read, len);
    return len;
}

static size_t blockRegionStart(const uint8_t *blob)
{
    return BLOB_HEADER_SIZE + 2u + (size_t)readU16(blob + BLOB_HEADER_SIZE) +
           4u;
}

static size_t findBlockData(const uint8_t *blob, size_t blobLen, uint8_t id,
                            uint16_t *size)
{
    size_t offset = blockRegionStart(blob);

    while (offset + BLOCK_HEADER_SIZE <= blobLen) {
        uint16_t length = readU16(blob + offset + 2u);

        if (blob[offset] == id) {
            if (size != NULL) {
                *size = length;
            }
            return offset + BLOCK_HEADER_SIZE;
        }
        offset += BLOCK_HEADER_SIZE + length;
    }
    TEST_FAIL_MESSAGE("block id not found");
    return 0;
}

static void assertAllParamsDefault(void)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);
        int32_t value = 0;

        TEST_ASSERT_NOT_NULL(p);
        TEST_ASSERT_TRUE(paramGet(p->name, &value));
        TEST_ASSERT_EQUAL_INT32(p->defaultValue, value);
    }
}

static void assertRxInputDefault(void)
{
    static const uint8_t expectedMap[RX_MAP_COUNT] = {
        1u, 2u, 4u, 3u, 5u, 6u, 7u, 8u
    };

    for (uint8_t i = 0; i < RX_MAP_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT8(expectedMap[i],
                                rxInputConfig.channelMap[i]);
    }
    for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT16(1000, rxInputConfig.rxrangeMin[i]);
        TEST_ASSERT_EQUAL_UINT16(2000, rxInputConfig.rxrangeMax[i]);
    }
}

static void test_current_round_trip_field_by_field(void)
{
    size_t length;

    systemConfig.current_profile_index = 2;
    mixerProfiles[0].ServoMixers[4].rate = 55;
    mixerProfiles[0].ServoMixers[4].conditionId = 9;
    pidProfiles[1].bank_mc.pid[PID_PITCH].D = 777;
    controlRateProfiles[2].misc.fpvCamAngleDegrees = 7;
    batteryProfiles[1].capacity.value = 123456;
    batteryMetersConfig.current.scale = -42;
    modeActivationConditions[13].modeId = BOXANGLE;
    modeActivationConditions[13].auxChannelIndex = 2;
    modeActivationConditions[13].range.startStep = 1;
    modeActivationConditions[13].range.endStep = 2;
    servoParams[9].min = 900;
    adjustmentRanges[4].range_endStep = 30;
    rxInputConfig.channelMap[0] = 2;
    rxInputConfig.channelMap[1] = 1;
    rxInputConfig.rxrangeMin[3] = 1100;
    rxInputConfig.rxrangeMax[3] = 1900;

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(s_raw + 4));
    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(s_raw + 4));

    pgResetAll();
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[0].ServoMixers[4].rate);
    assertRxInputDefault();

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_INT16(55, mixerProfiles[0].ServoMixers[4].rate);
    TEST_ASSERT_EQUAL_INT8(9, mixerProfiles[0].ServoMixers[4].conditionId);
    TEST_ASSERT_EQUAL_INT32(777, pidProfiles[1].bank_mc.pid[PID_PITCH].D);
    TEST_ASSERT_EQUAL_UINT8(7, controlRateProfiles[2].misc.fpvCamAngleDegrees);
    TEST_ASSERT_EQUAL_UINT32(123456, batteryProfiles[1].capacity.value);
    TEST_ASSERT_EQUAL_INT16(-42, batteryMetersConfig.current.scale);
    TEST_ASSERT_EQUAL_UINT8(BOXANGLE,
                            (uint8_t)modeActivationConditions[13].modeId);
    TEST_ASSERT_EQUAL_UINT8(2, modeActivationConditions[13].auxChannelIndex);
    TEST_ASSERT_EQUAL_UINT8(2, modeActivationConditions[13].range.endStep);
    TEST_ASSERT_EQUAL_INT16(900, servoParams[9].min);
    TEST_ASSERT_EQUAL_UINT8(30, adjustmentRanges[4].range_endStep);
    TEST_ASSERT_EQUAL_UINT8(2, rxInputConfig.channelMap[0]);
    TEST_ASSERT_EQUAL_UINT8(1, rxInputConfig.channelMap[1]);
    TEST_ASSERT_EQUAL_UINT16(1100, rxInputConfig.rxrangeMin[3]);
    TEST_ASSERT_EQUAL_UINT16(1900, rxInputConfig.rxrangeMax[3]);
    (void)length;
}

static void test_current_payload_sizes(void)
{
    size_t length;
    uint16_t payloadLength;
    uint16_t legacyLength;
    uint16_t blockSize = 0;

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    payloadLength = readU16(s_raw + 6);
    legacyLength = readU16(s_raw + BLOB_HEADER_SIZE);

    printf("current payload=%u blob=%zu legacy=%u blocks=%u\n",
           (unsigned)payloadLength, length, (unsigned)legacyLength,
           (unsigned)(payloadLength - 2u - legacyLength - 4u));

    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(s_raw + 4));
    TEST_ASSERT_EQUAL_UINT16((uint16_t)STORAGE_V16_BLOB_LENGTH(paramCount()),
                             legacyLength);
    TEST_ASSERT_EQUAL_UINT16(BLOCK_WIRE_BYTES,
                             payloadLength - 2u - legacyLength - 4u);
    TEST_ASSERT_EQUAL_size_t(BLOB_HEADER_SIZE + (size_t)payloadLength,
                             length);
    TEST_ASSERT_EQUAL_UINT32(crc32(s_raw + BLOB_HEADER_SIZE,
                                   2u + legacyLength),
                             readU32(s_raw + 8));

    (void)findBlockData(s_raw, length, 44u, &blockSize);
    TEST_ASSERT_EQUAL_UINT16(RX_INPUT_CONFIG_BLOB_SIZE, blockSize);
}

static void test_v17_blob_is_discarded(void)
{
    size_t length;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 555, NULL));
    TEST_ASSERT_TRUE(paramSet("att_ki", 666, &applied));
    mixerProfiles[0].ServoMixers[3].rate = 55;
    logicConditionsInit();
    rxInputConfig.channelMap[0] = 5;
    rxInputConfig.rxrangeMin[0] = 1200;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));

    writeU16(s_raw + 4, STORAGE_VERSION_V17);
    TEST_ASSERT_TRUE(halStorageWrite(s_raw, length));

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());

    assertAllParamsDefault();
    TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[0].ServoMixers[3].rate);
    assertRxInputDefault();

    logicCondition_t condition;
    TEST_ASSERT_TRUE(logicConditionsGet(0, &condition));
    TEST_ASSERT_EQUAL_UINT8(0, condition.enabled);
}

static void test_v18_blob_is_discarded(void)
{
    size_t length;

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));

    writeU16(s_raw + 4, STORAGE_VERSION_V18);
    TEST_ASSERT_TRUE(halStorageWrite(s_raw, length));

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());
    assertAllParamsDefault();
    assertRxInputDefault();
}

static void test_v19_blob_is_discarded(void)
{
    size_t length;

    TEST_ASSERT_TRUE(paramSet("att_kp", 555, NULL));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));

    writeU16(s_raw + 4, STORAGE_VERSION_V19);
    TEST_ASSERT_TRUE(halStorageWrite(s_raw, length));

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());
    assertAllParamsDefault();
    assertRxInputDefault();
}

static void test_v9_blob_is_discarded(void)
{
    size_t length;
    const uint16_t paramPayload = 4u;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4321, NULL));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    TEST_ASSERT_TRUE(length > BLOB_HEADER_SIZE + paramPayload);

    writeU16(s_raw + 4, STORAGE_VERSION_PARAMS_ONLY);
    writeU16(s_raw + 6, paramPayload);
    writeU32(s_raw + BLOB_HEADER_SIZE, 4321);
    writeU32(s_raw + 8, crc32(s_raw + BLOB_HEADER_SIZE, paramPayload));
    TEST_ASSERT_TRUE(halStorageWrite(s_raw, BLOB_HEADER_SIZE + paramPayload));

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    assertAllParamsDefault();
}

/*
 * A version 19 container written by the previous firmware still loads: the
 * version gate accepts it and PG 12 accepts its 60-byte record.  The width path
 * itself is covered by test_pg's controlRateProfilesStorageLoad(60).
 */
static void test_current_container_still_loads(void)
{
    size_t length;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, NULL));
    mixerProfiles[0].ServoMixers[2].rate = 66;
    controlRateProfiles[0].stabilized.rates[1] = 33;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));

    writeU16(s_raw + 4, STORAGE_VERSION);
    TEST_ASSERT_TRUE(halStorageWrite(s_raw, length));

    pgResetAll();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());
    {
        int32_t value = 0;

        TEST_ASSERT_TRUE(paramGet("att_kp", &value));
        TEST_ASSERT_EQUAL_INT32(4242, value);
    }
    TEST_ASSERT_EQUAL_INT16(66, mixerProfiles[0].ServoMixers[2].rate);
    TEST_ASSERT_EQUAL_UINT8(33, controlRateProfiles[0].stabilized.rates[1]);
}

static void test_corrupt_legacy_crc_rejects_everything(void)
{
    size_t length;
    size_t legacyCrcOffset;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 555, NULL));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    legacyCrcOffset = BLOB_HEADER_SIZE + 2u +
                      (size_t)readU16(s_raw + BLOB_HEADER_SIZE);

    s_raw[legacyCrcOffset] ^= 0xFFu;
    TEST_ASSERT_TRUE(halStorageWrite(s_raw, length));

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, value);
    TEST_ASSERT_EQUAL_INT16(450, pidProfiles[0].max_angle_inclination[0]);
    TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[0].ServoMixers[0].rate);
}

static void test_corrupt_block_resets_only_that_block(void)
{
    size_t length;
    uint16_t size = 0;
    size_t data;

    mixerProfiles[0].ServoMixers[3].rate = 55;
    pidProfiles[2].bank_mc.pid[PID_ROLL].P = 999;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    data = findBlockData(s_raw, length, 20u, &size);
    TEST_ASSERT_EQUAL_UINT16(400u, size);

    s_raw[data] ^= 0xFFu;
    TEST_ASSERT_TRUE(halStorageWrite(s_raw, length));

    pgResetAll();
    TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[0].ServoMixers[3].rate);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());
    TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[0].ServoMixers[3].rate);
    TEST_ASSERT_EQUAL_INT32(999, pidProfiles[2].bank_mc.pid[PID_ROLL].P);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_current_round_trip_field_by_field);
    RUN_TEST(test_current_payload_sizes);
    RUN_TEST(test_v17_blob_is_discarded);
    RUN_TEST(test_v18_blob_is_discarded);
    RUN_TEST(test_v19_blob_is_discarded);
    RUN_TEST(test_v9_blob_is_discarded);
    RUN_TEST(test_current_container_still_loads);
    RUN_TEST(test_corrupt_legacy_crc_rejects_everything);
    RUN_TEST(test_corrupt_block_resets_only_that_block);
    return UNITY_END();
}
