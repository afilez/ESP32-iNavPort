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
#define V17_FULL_PAYLOAD 4287u
#define V17_FULL_BLOB    4299u
#define V17_LEGACY_LEN   2854u
#define V17_BLOCK_BYTES  1427u

static uint8_t s_raw[V17_FULL_BLOB];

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

static void writeStored(const uint8_t *buf, size_t len)
{
    TEST_ASSERT_TRUE(halStorageWrite(buf, len));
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

    while (offset + 8u <= blobLen) {
        uint16_t length = readU16(blob + offset + 2u);

        if (blob[offset] == id) {
            if (size != NULL) {
                *size = length;
            }
            return offset + 8u;
        }
        offset += 8u + length;
    }
    TEST_FAIL_MESSAGE("block id not found");
    return 0;
}

/*
 * Re-wrap the legacy segment of a freshly saved v17 blob as a v16 blob whose
 * parameter count may be smaller than the live table; the trailing blocks are
 * preserved so the version rules still see a complete v16 layout.
 */
static void storeV16FromV17(const uint8_t *v17, size_t v17Len, size_t params,
                            uint8_t *out)
{
    const size_t legacyStart = BLOB_HEADER_SIZE + 2u;
    const uint16_t legacyLen = readU16(v17 + BLOB_HEADER_SIZE);
    const size_t currentParams = (size_t)paramCount();
    const size_t tail = (size_t)legacyLen - currentParams * 4u;
    const size_t payload = params * 4u + tail;

    TEST_ASSERT_TRUE(legacyStart + legacyLen <= v17Len);
    memcpy(out, v17, BLOB_HEADER_SIZE);
    memcpy(out + BLOB_HEADER_SIZE, v17 + legacyStart, params * 4u);
    memcpy(out + BLOB_HEADER_SIZE + params * 4u,
           v17 + legacyStart + currentParams * 4u, tail);
    writeU16(out + 4, STORAGE_VERSION_V16);
    writeU16(out + 6, (uint16_t)payload);
    writeU32(out + 8, crc32(out + BLOB_HEADER_SIZE, payload));
    writeStored(out, BLOB_HEADER_SIZE + payload);
}

static void test_v16_198_migrates_into_blocks(void)
{
    size_t length;
    int32_t value = 0;

    TEST_ASSERT_TRUE(
        paramSet("mix_0_neutral", 1600, NULL));
    TEST_ASSERT_TRUE(paramSet("mix_2_neutral", 1100, NULL));
    TEST_ASSERT_TRUE(paramSet("mix_2_reverse", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("mix_3_rate", 250L << 16, NULL));
    TEST_ASSERT_TRUE(paramSet("pid_roll_p", 1111, NULL));
    TEST_ASSERT_TRUE(paramSet("mode_activation_1_aux", 3, NULL));
    /* Non-default legacy expo must survive the v16 -> v17 migration. */
    mspLegacyConfig()->rcExpo8 = 42;

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    storeV16FromV17(s_raw, length, 198u, s_raw);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());

    TEST_ASSERT_TRUE(paramGet("mix_0_neutral", &value));
    TEST_ASSERT_EQUAL_INT32(1600, value);

    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[0].ServoMixers[0].targetChannel);
    TEST_ASSERT_EQUAL_INT16(100, mixerProfiles[0].ServoMixers[0].rate);
    TEST_ASSERT_EQUAL_INT16(-100, mixerProfiles[0].ServoMixers[2].rate);
    TEST_ASSERT_EQUAL_INT16(50, mixerProfiles[0].ServoMixers[3].rate);
    TEST_ASSERT_EQUAL_INT8(-1, mixerProfiles[0].ServoMixers[4].conditionId);

    TEST_ASSERT_EQUAL_INT16(1600, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT16(1600, servoParams[2].middle);

    TEST_ASSERT_EQUAL_INT32(1111, pidProfiles[0].pid[PID_ROLL][0]);
    TEST_ASSERT_EQUAL_INT32(3277, pidProfiles[1].pid[PID_ROLL][0]);

    TEST_ASSERT_EQUAL_UINT8(3, modeActivationConditions[0].auxChannelIndex);
    TEST_ASSERT_EQUAL_UINT8(BOXARM,
                            (uint8_t)modeActivationConditions[0].modeId);

    /*
     * A v16 blob has no modeConditions block: the twelve parameters fill slots
     * 0..11 and the remaining PG slots must stay empty.
     */
    for (uint8_t slot = RC_MODES_PARAM_CONDITION_COUNT;
         slot < MAX_MODE_ACTIVATION_CONDITION_COUNT; slot++) {
        TEST_ASSERT_EQUAL(BOXID_NONE, modeActivationConditions[slot].modeId);
        TEST_ASSERT_EQUAL_UINT8(0,
                                modeActivationConditions[slot].auxChannelIndex);
        TEST_ASSERT_EQUAL_UINT8(0,
                                modeActivationConditions[slot].range.startStep);
        TEST_ASSERT_EQUAL_UINT8(0,
                                modeActivationConditions[slot].range.endStep);
    }

    TEST_ASSERT_EQUAL_UINT8(42, controlRateProfiles[0].stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[0]);
}

static void test_v16_207_round_trip(void)
{
    size_t length;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4321, NULL));
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    storeV16FromV17(s_raw, length, 207u, s_raw);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4321, value);
    TEST_ASSERT_EQUAL_INT16(450, pidProfiles[0].max_angle_inclination[0]);
    TEST_ASSERT_EQUAL_INT16(100, mixerProfiles[0].ServoMixers[0].rate);
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[2].middle);
}

static void test_v17_round_trip_field_by_field(void)
{
    size_t length;

    systemConfig.current_profile_index = 2;
    mixerProfiles[0].ServoMixers[4].rate = 55;
    mixerProfiles[0].ServoMixers[4].conditionId = 9;
    pidProfiles[1].pid[PID_PITCH][2] = 777;
    controlRateProfiles[2].misc.fpvCamAngleDegrees = 7;
    batteryProfiles[1].capacity.value = 123456;
    batteryMetersConfig.current.scale = -42;
    modeActivationConditions[13].modeId = BOXANGLE;
    modeActivationConditions[13].auxChannelIndex = 2;
    modeActivationConditions[13].range.startStep = 1;
    modeActivationConditions[13].range.endStep = 2;
    servoParams[9].min = 900;
    adjustmentRanges[4].range_endStep = 30;

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    TEST_ASSERT_EQUAL_size_t(V17_FULL_BLOB, length);

    pgResetAll();
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[0].ServoMixers[4].rate);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0, storageBlockResetCount());

    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_INT16(55, mixerProfiles[0].ServoMixers[4].rate);
    TEST_ASSERT_EQUAL_INT8(9, mixerProfiles[0].ServoMixers[4].conditionId);
    TEST_ASSERT_EQUAL_INT32(777, pidProfiles[1].pid[PID_PITCH][2]);
    TEST_ASSERT_EQUAL_UINT8(7, controlRateProfiles[2].misc.fpvCamAngleDegrees);
    TEST_ASSERT_EQUAL_UINT32(123456, batteryProfiles[1].capacity.value);
    TEST_ASSERT_EQUAL_INT16(-42, batteryMetersConfig.current.scale);
    TEST_ASSERT_EQUAL_UINT8(BOXANGLE,
                            (uint8_t)modeActivationConditions[13].modeId);
    TEST_ASSERT_EQUAL_UINT8(2, modeActivationConditions[13].auxChannelIndex);
    TEST_ASSERT_EQUAL_UINT8(2, modeActivationConditions[13].range.endStep);
    TEST_ASSERT_EQUAL_INT16(900, servoParams[9].min);
    TEST_ASSERT_EQUAL_UINT8(30, adjustmentRanges[4].range_endStep);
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
    writeStored(s_raw, length);

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(32768, value);
    TEST_ASSERT_EQUAL_INT16(450, pidProfiles[0].max_angle_inclination[0]);
    TEST_ASSERT_EQUAL_INT16(100, mixerProfiles[0].ServoMixers[0].rate);
}

static void test_corrupt_block_resets_only_that_block(void)
{
    size_t length;
    uint16_t size = 0;
    size_t data;

    mixerProfiles[0].ServoMixers[3].rate = 55;
    pidProfiles[2].pid[PID_ROLL][0] = 999;
    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    data = findBlockData(s_raw, length, 20u, &size);
    TEST_ASSERT_EQUAL_UINT16(400u, size);

    s_raw[data] ^= 0xFFu;
    writeStored(s_raw, length);

    pgResetAll();
    TEST_ASSERT_EQUAL_INT16(100, mixerProfiles[0].ServoMixers[3].rate);

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());
    /* The mixer block header is intact but its CRC fails: reset to the
     * parameter-derived table, i.e. rule 3 is back to rate 100. */
    TEST_ASSERT_EQUAL_INT16(100, mixerProfiles[0].ServoMixers[3].rate);
    TEST_ASSERT_EQUAL_INT32(999, pidProfiles[2].pid[PID_ROLL][0]);
}

static void test_save_reports_v17_sizes(void)
{
    size_t length;
    uint16_t payloadLength;
    uint16_t legacyLength;

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(s_raw, sizeof(s_raw));
    TEST_ASSERT_EQUAL_size_t(V17_FULL_BLOB, length);
    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(s_raw + 4));
    payloadLength = readU16(s_raw + 6);
    legacyLength = readU16(s_raw + BLOB_HEADER_SIZE);

    printf("v17 payload=%u blob=%zu legacy=%u blocks=%u\n",
           (unsigned)payloadLength, length, (unsigned)legacyLength,
           (unsigned)(payloadLength - 2u - legacyLength - 4u));
    TEST_ASSERT_EQUAL_UINT16(V17_FULL_PAYLOAD, payloadLength);
    TEST_ASSERT_EQUAL_UINT16(V17_LEGACY_LEN, legacyLength);
    TEST_ASSERT_EQUAL_UINT32(V17_BLOCK_BYTES,
                             payloadLength - 2u - legacyLength - 4u);
    TEST_ASSERT_EQUAL_UINT32(crc32(s_raw + BLOB_HEADER_SIZE,
                                   2u + legacyLength),
                             readU32(s_raw + 8));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_v16_198_migrates_into_blocks);
    RUN_TEST(test_v16_207_round_trip);
    RUN_TEST(test_v17_round_trip_field_by_field);
    RUN_TEST(test_corrupt_legacy_crc_rejects_everything);
    RUN_TEST(test_corrupt_block_resets_only_that_block);
    RUN_TEST(test_save_reports_v17_sizes);
    return UNITY_END();
}
