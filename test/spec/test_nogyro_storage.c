/*
 * FC_C6_NOGYRO v39 storage compatibility test (Task 7 C1, C3, C4, C5).
 *
 * C1: a v39 blob built from legacy-style LED/ADC/UART/mixer values loads
 *     under the NOGYRO default set with no storage error and retains every
 *     stored parameter and PG field; STORAGE_VERSION must stay 39.
 * C2: legacy target compatibility is covered by the existing legacy
 *     test_storage/test_storage_v17/test_param_defaults/test_msp_fc/
 *     test_console targets plus the Task 7 golden diff; this NOGYRO binary
 *     does not rebuild legacy fixtures.
 * C3: the loaded v39 configuration deterministically derives the candidate
 *     S claims and active plan from the existing fields without a silent
 *     reset or parameter write: LED strip S8 (GPIO8), vbat S6 (GPIO0),
 *     current S7 (GPIO1), UART1 S11/S12 (GPIO6/7), LP UART port2 S9/S10
 *     (GPIO4/5, RX then TX).
 * C4: the saved blob keeps the fixed v39 payload layout, fixed 32-byte
 *     serial slots and 20 PG blocks with no candidate allocation bytes;
 *     deriving a plan does not change or persist anything.  The storage
 *     format is target-independent in main/config/storage.c and the legacy
 *     test_storage target loads the same schema; no cross-binary load is
 *     executed in this test (documented honestly in the Task 7 evidence).
 * C5: STORAGE_VERSION stays 39, the parameter count/order hash equals the
 *     current table (387 rows), the PG registry now has 64 groups and
 *     the persisted PG block set is the fixed 20-block list.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "NOGYRO test must not inherit FC_C6_GY87"
#endif
#if defined(CONFIG_TARGET_FC_S3_GY87)
#error "NOGYRO test must not inherit FC_S3_GY87"
#endif
#if !defined(CONFIG_TARGET_FC_C6_NOGYRO) || !CONFIG_TARGET_FC_C6_NOGYRO
#error "NOGYRO test requires CONFIG_TARGET_FC_C6_NOGYRO=1"
#endif

#include "config/feature_map.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/param_defaults.h"
#include "config/pg.h"
#include "config/pg_registry.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "fake_storage.h"
#include "fc/logic_conditions.h"
#include "hal_storage.h"
#include "pwm/output_candidate.h"
#include "pwm/output_model.h"
#include "storage.h"
#include "target_config.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define BLOB_HEADER_SIZE 12u
#define LEGACY_OFFSET    (BLOB_HEADER_SIZE + 2u)
#define BLOB_MAX         12288u

void setUp(void)
{
    fakeStorageReset();
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    portConfigInit();
    logicConditionsInit();
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_EQUAL_UINT32(0u, storageErrorCount());
}

void tearDown(void)
{
}

static size_t readStored(uint8_t *buf, size_t bufSize)
{
    size_t len = 0;
    int read = halStorageRead(buf, bufSize, &len);

    TEST_ASSERT_TRUE(read > 0);
    TEST_ASSERT_EQUAL_size_t((size_t)read, len);
    return len;
}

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

typedef struct {
    uint8_t id;
    uint8_t version;
    uint16_t size;
} expectedPgBlock_t;

static const expectedPgBlock_t s_expectedPgBlocks[] = {
    {2u, 1u, BOARD_ALIGNMENT_BLOB_SIZE},
    {4u, 1u, MOTOR_MIXER_BLOB_SIZE},
    {11u, 1u, BATTERY_PROFILES_BLOB_SIZE},
    {12u, 1u, CONTROL_RATE_PROFILES_BLOB_SIZE},
    {14u, 1u, PID_PROFILES_BLOB_SIZE},
    {18u, 1u, SYSTEM_CONFIG_BLOB_SIZE},
    {20u, 1u, MIXER_PROFILES_BLOB_SIZE},
    {25u, 1u, RC_CONTROLS_CONFIG_BLOB_SIZE},
    {30u, 2u, GPS_CONFIG_BLOB_SIZE},
    {37u, 1u, ADJUSTMENT_RANGES_BLOB_SIZE},
    {40u, 1u, COMPASS_CONFIG_BLOB_SIZE},
    {41u, 1u, MODE_CONDITIONS_BLOB_SIZE},
    {42u, 1u, SERVO_PARAMS_BLOB_SIZE},
    {44u, 1u, RX_INPUT_CONFIG_BLOB_SIZE},
    {45u, 1u, BATTERY_METERS_BLOB_SIZE},
    {57u, 1u, OSD_LAYOUTS_BLOB_SIZE},
    {58u, 1u, WAYPOINT_MISSION_STORAGE_BLOB_SIZE},
    {59u, 1u, FW_APPROACH_STORAGE_BLOB_SIZE},
    {60u, 1u, TIMER_OVERRIDES_BLOB_SIZE},
    {63u, 1u, SAFEHOME_BLOB_SIZE},
};

/*
 * Validate the fixed v39 container shape: header, legacy segment CRCs,
 * embedded v16 payload length (387 parameter rows + fixed blocks), and the
 * fixed 20-block PG region with no trailing bytes.
 */
static void assertV36BlobLayout(const uint8_t *blob, size_t length)
{
    uint16_t payloadLength;
    uint16_t legacyLength;
    uint16_t rows;
    size_t fixedTail;
    size_t offset;
    const size_t expectedBlockCount =
        sizeof(s_expectedPgBlocks) / sizeof(s_expectedPgBlocks[0]);

    TEST_ASSERT_EQUAL_size_t(STORAGE_PG_BLOCK_COUNT, expectedBlockCount);
    TEST_ASSERT_TRUE(length >= LEGACY_OFFSET + 4u);

    TEST_ASSERT_EQUAL_MEMORY("FCGY", blob, 4u);
    TEST_ASSERT_EQUAL_UINT16(STORAGE_VERSION, readU16(blob + 4u));
    TEST_ASSERT_EQUAL_UINT16(39u, readU16(blob + 4u));

    payloadLength = readU16(blob + 6u);
    TEST_ASSERT_EQUAL_size_t(length, (size_t)BLOB_HEADER_SIZE + payloadLength);

    legacyLength = readU16(blob + BLOB_HEADER_SIZE);
    TEST_ASSERT_EQUAL_UINT16(
        (uint16_t)STORAGE_V16_BLOB_LENGTH(paramCount()), legacyLength);
    TEST_ASSERT_EQUAL_size_t(
        2u + (size_t)legacyLength + 4u + PG_BLOCK_BLOB_SIZE_TOTAL +
            (size_t)STORAGE_PG_BLOCK_COUNT * STORAGE_PG_HEADER_SIZE,
        payloadLength);

    TEST_ASSERT_EQUAL_UINT32(
        crc32(blob + BLOB_HEADER_SIZE, 2u + legacyLength),
        readU32(blob + 8u));
    TEST_ASSERT_EQUAL_UINT32(
        crc32(blob + LEGACY_OFFSET, legacyLength),
        readU32(blob + LEGACY_OFFSET + legacyLength));

    fixedTail = LOGIC_CONDITION_BLOB_SIZE + LED_CONFIG_BLOB_SIZE +
                STORAGE_SERIAL_BLOCK_SIZE + STORAGE_RX2_BLOCK_SIZE +
                MSP_LEGACY_CONFIG_BLOB_SIZE;
    TEST_ASSERT_TRUE(legacyLength > fixedTail);
    rows = (uint16_t)((legacyLength - fixedTail) / 4u);
    TEST_ASSERT_EQUAL_UINT16(0u, (uint16_t)((legacyLength - fixedTail) % 4u));
    TEST_ASSERT_EQUAL_UINT16(387u, rows);

    offset = LEGACY_OFFSET + (size_t)legacyLength + 4u;
    for (size_t i = 0; i < expectedBlockCount; ++i) {
        uint16_t blockLength;
        uint32_t blockCrc;

        TEST_ASSERT_TRUE(offset + STORAGE_PG_HEADER_SIZE <= length);
        TEST_ASSERT_EQUAL_UINT8(s_expectedPgBlocks[i].id, blob[offset]);
        TEST_ASSERT_EQUAL_UINT8(s_expectedPgBlocks[i].version,
                                blob[offset + 1u]);
        blockLength = readU16(blob + offset + 2u);
        blockCrc = readU32(blob + offset + 4u);
        TEST_ASSERT_EQUAL_UINT16(s_expectedPgBlocks[i].size, blockLength);
        TEST_ASSERT_TRUE(offset + STORAGE_PG_HEADER_SIZE + blockLength <=
                         length);
        TEST_ASSERT_EQUAL_UINT32(
            crc32(blob + offset + STORAGE_PG_HEADER_SIZE, blockLength),
            blockCrc);
        offset += STORAGE_PG_HEADER_SIZE + blockLength;
    }
    TEST_ASSERT_EQUAL_size_t(length, offset);
}

static void setMotorRules(uint8_t count)
{
    motorMixer_t motor = { 65536, 0, 0, 0 };

    motorProfileReset();
    for (uint8_t i = 0; i < count; ++i) {
        TEST_ASSERT_TRUE(motorMixerSet(i, &motor));
    }
}

static void setServoRulesSequential(uint8_t firstTarget, uint8_t count)
{
    for (uint8_t i = 0; i < count; ++i) {
        servoMixer_t rule = {
            (uint8_t)(firstTarget + i), INPUT_RC_ROLL, 100, 0, -1
        };

        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
}

/*
 * Seed a v36 blob with the legacy-style values that the old target used:
 * LED strip enabled, VBAT/current ADC channels 1/2, receiver on port0, GNSS
 * on port1, MSP on the LP UART port2, one motor and eight servo targets.
 */
static void seedLegacyV36Config(void)
{
    char err[96] = "";
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("att_kp", 4242, &applied));
    TEST_ASSERT_EQUAL_INT32(4242, applied);
    TEST_ASSERT_TRUE(paramSet("motor_poles", 6, &applied));
    TEST_ASSERT_EQUAL_INT32(6, applied);
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, &applied));
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 1, &applied));
    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() | FEATURE_VBAT |
                                   FEATURE_CURRENT_METER)));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, &applied));
    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_CRSF,
                              &applied));

    memcpy(systemConfig.craftName, "NOGYRO36", 9u);
    systemConfig.current_profile_index = 2u;

    TEST_ASSERT_TRUE(portConfigApplyPort(0u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));

    setMotorRules(1u);
    setServoRulesSequential(0u, 8u);
}

static size_t saveAndReadBlob(uint8_t *blob, size_t capacity)
{
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(fakeStorageLength() > 0u);
    return readStored(blob, capacity);
}

static void powerCycleDefaults(void)
{
    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    portConfigInit();
    logicConditionsInit();
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_EQUAL_UINT32(0u, storageErrorCount());
}

static void assertPortMask(uint8_t port, uint32_t expectedMask)
{
    const int row = serialPortToRow(port);

    TEST_ASSERT_TRUE(row >= 0);
    TEST_ASSERT_EQUAL_UINT32(expectedMask, serialConfig.portConfigs[row].functionMask);
}

static void assertStoredConfigRetained(void)
{
    int32_t value = 0;
    serialConfig_t serial;

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(4242, value);
    TEST_ASSERT_TRUE(paramGet("motor_poles", &value));
    TEST_ASSERT_EQUAL_INT32(6, value);
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("feature_status_led", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("vbat_adc_channel", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("current_adc_channel", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_PROVIDER_CRSF, value);

    TEST_ASSERT_EQUAL_UINT8(2u, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_STRING("NOGYRO36", systemConfig.craftName);

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serial));
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_CRSF, serial.serialRxProvider);
    assertPortMask(0u, SERIAL_FUNCTION_RX_SERIAL);
    assertPortMask(1u, SERIAL_FUNCTION_GPS);
    assertPortMask(2u, SERIAL_FUNCTION_MSP);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             serial.portConfigs[SERIAL_ROW_USB_VCP].functionMask);

    TEST_ASSERT_EQUAL_UINT8(1u, motorMixerRuleCount());
    TEST_ASSERT_EQUAL_UINT8(8u, mixerLoadTable());
}

static void test_c1_v36_blob_loads_under_nogyro(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length;
    int32_t value = 0;
    serialConfig_t serial;

    TEST_ASSERT_EQUAL_UINT32(39u, STORAGE_VERSION);
    TEST_ASSERT_EQUAL_INT(1, TARGET_OUTPUT_MODEL_CANDIDATE_S);

    seedLegacyV36Config();
    length = saveAndReadBlob(blob, sizeof(blob));
    assertV36BlobLayout(blob, length);

    powerCycleDefaults();
    /* Prove the reload is what restores the values, not leftover RAM. */
    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(13107, value);
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serial));
    assertPortMask(1u, 0u);
    assertPortMask(2u, 0u);
    TEST_ASSERT_EQUAL_UINT8(0u, motorMixerRuleCount());
    TEST_ASSERT_EQUAL_UINT8(0u, mixerLoadTable());

    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0u, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0u, storageBlockResetCount());
    assertStoredConfigRetained();

    TEST_ASSERT_EQUAL_INT(387, paramCount());
    TEST_ASSERT_EQUAL_INT(64, pgRegistryCount());
    TEST_ASSERT_EQUAL_UINT32(39u, STORAGE_VERSION);
}

static void test_c3_old_v36_config_derives_candidate_plan_without_reset(void)
{
    static const int8_t candidatePins[TARGET_OUTPUT_CANDIDATE_COUNT] = {
        20, 19, 18, 14, 9, 0, 1, 8, 4, 5, 6, 7, 2, 3,
    };
    uint8_t blob[BLOB_MAX];
    size_t length;
    const outputCandidatePlan_t *plan;
    outputCandidatePlan_t planSnapshot;
    uint8_t claimsSnapshot[TARGET_OUTPUT_CANDIDATE_COUNT];
    uint8_t savedMask;
    int32_t savedAttKp = 0;
    int32_t savedLed = 0;
    int writesBefore;
    serialConfig_t serialBefore;
    serialConfig_t serialAfter;

    seedLegacyV36Config();
    length = saveAndReadBlob(blob, sizeof(blob));
    assertV36BlobLayout(blob, length);

    powerCycleDefaults();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0u, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0u, storageBlockResetCount());
    assertStoredConfigRetained();

    writesBefore = fakeStorageWriteCount();
    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "servo"));
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorRequested);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(8u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(6u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, plan->unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(7u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootServoMin);
    TEST_ASSERT_EQUAL_UINT8(7u, outputModelBootSnapshot()->bootServoMax);
    TEST_ASSERT_EQUAL_UINT8(8u, outputModelBootSnapshot()->bootServoSpan);
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootMotorCount);
    TEST_ASSERT_EQUAL_UINT32(50u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_TRUE(outputModelBootSnapshot()->bootLedStripEnabled);
    TEST_ASSERT_EQUAL_INT8(TARGET_LED_STRIP_GPIO,
                           outputModelBootSnapshot()->bootLedStripPin);

    /* Candidate claims derived from the persisted fields. */
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        8, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        0, OUTPUT_CANDIDATE_CLAIM_ADC));
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        1, OUTPUT_CANDIDATE_CLAIM_ADC));
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        6, OUTPUT_CANDIDATE_CLAIM_UART_TX));
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        7, OUTPUT_CANDIDATE_CLAIM_UART_RX));
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        4, OUTPUT_CANDIDATE_CLAIM_UART_RX));
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        5, OUTPUT_CANDIDATE_CLAIM_UART_TX));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(15));
    TEST_ASSERT_FALSE(outputModelCandidatePinFree(15));
    TEST_ASSERT_TRUE(outputModelCandidatePinClaim(20) ==
                     OUTPUT_CANDIDATE_CLAIM_FREE);
    TEST_ASSERT_TRUE(outputModelCandidatePinClaim(2) ==
                     OUTPUT_CANDIDATE_CLAIM_FREE);
    TEST_ASSERT_TRUE(outputModelCandidatePinClaim(3) ==
                     OUTPUT_CANDIDATE_CLAIM_FREE);

    /* Claimed pins are excluded from the active plan. */
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(8));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(0));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(1));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(6));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(7));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(4));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(5));
    TEST_ASSERT_TRUE(outputModelCandidatePinActive(2));
    TEST_ASSERT_TRUE(outputModelCandidatePinActive(3));

    {
        static const struct {
            uint8_t sourceS;
            int8_t pin;
            uint8_t domain;
            uint8_t targetChannel;
            uint32_t frequencyHz;
        } expected[] = {
            {0u, 20, OUTPUT_CANDIDATE_DOMAIN_MOTOR,
             OUTPUT_CANDIDATE_NO_TARGET_CHANNEL, 333u},
            {1u, 19, OUTPUT_CANDIDATE_DOMAIN_SERVO, 0u, 50u},
            {2u, 18, OUTPUT_CANDIDATE_DOMAIN_SERVO, 1u, 50u},
            {3u, 14, OUTPUT_CANDIDATE_DOMAIN_SERVO, 2u, 50u},
            {4u, 9, OUTPUT_CANDIDATE_DOMAIN_SERVO, 3u, 50u},
            {12u, 2, OUTPUT_CANDIDATE_DOMAIN_SERVO, 4u, 50u},
            {13u, 3, OUTPUT_CANDIDATE_DOMAIN_SERVO, 5u, 50u},
        };
        static const int8_t expectedServoSourceS[
            OUTPUT_CANDIDATE_MAX_SERVO_TARGETS] = {
            1, 2, 3, 4, 12, 13, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
        };

        TEST_ASSERT_EQUAL_size_t(7u,
                                 sizeof(expected) / sizeof(expected[0]));
        for (uint8_t i = 0; i < plan->activeCount; ++i) {
            const outputCandidateOutput_t *output = &plan->outputs[i];

            TEST_ASSERT_EQUAL_UINT8(expected[i].sourceS, output->sourceS);
            TEST_ASSERT_EQUAL_INT8(expected[i].pin, output->pin);
            TEST_ASSERT_EQUAL_UINT8(expected[i].domain, output->domain);
            TEST_ASSERT_EQUAL_UINT8(expected[i].targetChannel,
                                    output->targetChannel);
            TEST_ASSERT_EQUAL_UINT32(expected[i].frequencyHz,
                                     output->frequencyHz);
            TEST_ASSERT_EQUAL_UINT8(i, output->hardwareChannel);
        }
        TEST_ASSERT_EQUAL_INT8_ARRAY(expectedServoSourceS,
                                     plan->servoSourceS,
                                     OUTPUT_CANDIDATE_MAX_SERVO_TARGETS);
    }

    /* Determinism: a second refresh yields the same plan and claims. */
    planSnapshot = *plan;
    for (uint8_t i = 0; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        claimsSnapshot[i] = outputModelCandidatePinClaim(candidatePins[i]);
    }
    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(planSnapshot.activeCount, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(planSnapshot.motorRequested, plan->motorRequested);
    TEST_ASSERT_EQUAL_UINT8(planSnapshot.motorAssigned, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(planSnapshot.servoRequested, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(planSnapshot.servoAssigned, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(planSnapshot.unassignedServoCount,
                            plan->unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(planSnapshot.motorMissing, plan->motorMissing);
    TEST_ASSERT_EQUAL_UINT8(planSnapshot.frequencyValid, plan->frequencyValid);
    TEST_ASSERT_EQUAL_STRING(planSnapshot.error, plan->error);
    TEST_ASSERT_EQUAL_MEMORY(planSnapshot.outputs, plan->outputs,
                             (size_t)planSnapshot.activeCount *
                                 sizeof(planSnapshot.outputs[0]));
    TEST_ASSERT_EQUAL_MEMORY(planSnapshot.servoSourceS, plan->servoSourceS,
                             sizeof(planSnapshot.servoSourceS));
    for (uint8_t i = 0; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_EQUAL_UINT8(claimsSnapshot[i],
                                outputModelCandidatePinClaim(
                                    candidatePins[i]));
    }

    /* No silent reset, no persisted mutation from plan derivation. */
    TEST_ASSERT_TRUE(paramGet("att_kp", &savedAttKp));
    TEST_ASSERT_EQUAL_INT32(4242, savedAttKp);
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &savedLed));
    TEST_ASSERT_EQUAL_INT32(1, savedLed);
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serialBefore));
    assertPortMask(1u, SERIAL_FUNCTION_GPS);
    assertPortMask(2u, SERIAL_FUNCTION_MSP);
    savedMask = serialBefore.portConfigs[serialPortToRow(1u)].functionMask;
    TEST_ASSERT_EQUAL_UINT8(SERIAL_FUNCTION_GPS, savedMask);
    TEST_ASSERT_EQUAL_UINT8(8u, mixerLoadTable());
    TEST_ASSERT_EQUAL_INT(writesBefore, fakeStorageWriteCount());

    TEST_ASSERT_TRUE(storageSaveForce());
    TEST_ASSERT_EQUAL_INT(writesBefore + 1, fakeStorageWriteCount());
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serialAfter));
    TEST_ASSERT_EQUAL_MEMORY(&serialBefore, &serialAfter, sizeof(serialBefore));
}

static void test_c4_saved_blob_uses_fixed_v36_schema(void)
{
    uint8_t blob[BLOB_MAX];
    uint8_t resaved[BLOB_MAX];
    size_t length;
    size_t resavedLength;
    size_t serialOffset;
    int writesBefore;

    seedLegacyV36Config();
    length = saveAndReadBlob(blob, sizeof(blob));
    assertV36BlobLayout(blob, length);

    /*
     * Fixed 32-byte serial block: slot 0 port0, slot 1 port1, slot 2
     * reserved/zero, slot 3 port2.  This is the pre-existing layout; no
     * candidate assignment is persisted.
     */
    serialOffset = LEGACY_OFFSET + (size_t)paramCount() * 4u +
                   LOGIC_CONDITION_BLOB_SIZE + LED_CONFIG_BLOB_SIZE;
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             readU32(blob + serialOffset + 0u * 8u));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS,
                             readU32(blob + serialOffset + 1u * 8u));
    {
        static const uint8_t zero[8] = {0};

        TEST_ASSERT_EQUAL_HEX8_ARRAY(zero, blob + serialOffset + 2u * 8u,
                                     sizeof(zero));
    }
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             readU32(blob + serialOffset + 3u * 8u));

    /* A round trip under NOGYRO restores the same state. */
    powerCycleDefaults();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0u, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(0u, storageBlockResetCount());
    assertStoredConfigRetained();

    /*
     * Plan derivation is runtime-only: it performs no storage write, and
     * re-serialising the loaded state reproduces the exact same v39 bytes
     * (same length, same fixed slots, 20 PG blocks, no candidate fields).
     */
    writesBefore = fakeStorageWriteCount();
    TEST_ASSERT_FALSE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_INT(writesBefore, fakeStorageWriteCount());

    TEST_ASSERT_TRUE(storageSaveForce());
    resavedLength = readStored(resaved, sizeof(resaved));
    TEST_ASSERT_EQUAL_size_t(length, resavedLength);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(blob, resaved, length);
    assertV36BlobLayout(resaved, resavedLength);
}

static void test_c5_storage_version_and_table_invariants(void)
{
    uint32_t namesHash = 2166136261u;
    uint16_t lastId = 0u;
    uint8_t blob[BLOB_MAX];
    size_t length;

    TEST_ASSERT_EQUAL_UINT32(39u, STORAGE_VERSION);
    TEST_ASSERT_EQUAL_UINT32(20u, STORAGE_PG_BLOCK_COUNT);
    TEST_ASSERT_EQUAL_UINT32(400u, STORAGE_MAX_PARAMS);
    TEST_ASSERT_EQUAL_UINT32(4600u, PG_BLOCK_BLOB_SIZE_TOTAL);

    TEST_ASSERT_EQUAL_INT(387, g_paramDefaultCount);
    TEST_ASSERT_EQUAL_INT(387, paramCount());
    TEST_ASSERT_EQUAL_INT(64, pgRegistryCount());

    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *def = paramAt(i);
        const char *name;

        TEST_ASSERT_NOT_NULL(def);
        TEST_ASSERT_NOT_NULL(def->name);
        TEST_ASSERT_EQUAL_STRING(g_paramDefaults[i].name, def->name);
        name = def->name;
        for (size_t c = 0; name[c] != '\0'; ++c) {
            namesHash ^= (uint8_t)name[c];
            namesHash *= 16777619u;
        }
        namesHash ^= 0x1Fu;
        namesHash *= 16777619u;
        TEST_ASSERT_NOT_NULL(pgRegistryFindByParam(name));
    }
    /* Same ordered parameter names as baseline commit 6ace0f5 plus the
     * appended report_cell_voltage row. */
    TEST_ASSERT_EQUAL_HEX32(0xdcc6fe26u, namesHash);
    TEST_ASSERT_EQUAL_STRING("att_kp", paramAt(0)->name);
    TEST_ASSERT_EQUAL_STRING("report_cell_voltage",
                             paramAt(paramCount() - 1)->name);

    for (int i = 0; i < pgRegistryCount(); ++i) {
        const pgRegistryEntry_t *entry = pgRegistryAt(i);

        TEST_ASSERT_NOT_NULL(entry);
        TEST_ASSERT_TRUE(entry->id > lastId);
        lastId = entry->id;
        TEST_ASSERT_TRUE(entry->version >= 1u);
        TEST_ASSERT_NOT_NULL(entry->name);
    }

    TEST_ASSERT_TRUE(storageSave());
    length = readStored(blob, sizeof(blob));
    /* Also pins the exact 20-block wire list and total length. */
    assertV36BlobLayout(blob, length);
}

static void test_storage_load_bypasses_runtime_guard(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length;

    seedLegacyV36Config();
    length = saveAndReadBlob(blob, sizeof(blob));
    powerCycleDefaults();
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0u, storageErrorCount());
    assertStoredConfigRetained();
    TEST_ASSERT_EQUAL_UINT32(39u, STORAGE_VERSION);
    TEST_ASSERT_TRUE(length > 0u);
    outputConfigTestSetBootFrozen(false);
}

static void test_timer_overrides_persist_through_storage(void)
{
    uint8_t blob[BLOB_MAX];
    size_t length;

    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                            timerOutputModeConfigGet(1u));
    TEST_ASSERT_TRUE(timerOutputModeConfigSet(1u, TIMER_OUTPUT_MODE_MOTORS));
    TEST_ASSERT_TRUE(timerOutputModeConfigSet(3u, TIMER_OUTPUT_MODE_LED));

    length = saveAndReadBlob(blob, sizeof(blob));
    assertV36BlobLayout(blob, length);

    powerCycleDefaults();
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                            timerOutputModeConfigGet(1u));
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(0u, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS,
                            timerOutputModeConfigGet(1u));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_LED,
                            timerOutputModeConfigGet(3u));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                            timerOutputModeConfigGet(0u));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_c1_v36_blob_loads_under_nogyro);
    RUN_TEST(test_c3_old_v36_config_derives_candidate_plan_without_reset);
    RUN_TEST(test_c4_saved_blob_uses_fixed_v36_schema);
    RUN_TEST(test_c5_storage_version_and_table_invariants);
    RUN_TEST(test_storage_load_bypasses_runtime_guard);
    RUN_TEST(test_timer_overrides_persist_through_storage);
    return UNITY_END();
}
