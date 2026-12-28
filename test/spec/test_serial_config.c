/*
 * serialConfig table tests: mask mapping, baud slots, atomic apply and the
 * appended storage block.
 */
#include "unity.h"

#include "config/output_config_guard.h"
#include "param.h"
#include "port_config.h"

#include <string.h>

static bool s_testArmed;
static int s_applyCalls;

bool rcOutputIsArmed(void)
{
    return s_testArmed;
}

static void runtimeApplyCount(const serialConfig_t *config)
{
    (void)config;
    ++s_applyCalls;
}

void setUp(void)
{
    outputConfigTestSetBootFrozen(false);
    s_testArmed = false;
    s_applyCalls = 0;
    portConfigSetRuntimeApply(NULL);
    TEST_ASSERT_TRUE(paramInit());
    portConfigInit();
}

void tearDown(void)
{
    portConfigSetRuntimeApply(NULL);
    outputConfigTestSetBootFrozen(false);
}

static bool functionsOf(uint8_t row, portFunction_t *fn)
{
    serialConfig_t snapshot;

    if (!portConfigGetSerialConfig(&snapshot)) {
        return false;
    }
    return portFunctionFromMask(snapshot.portConfigs[row].functionMask, fn);
}

void test_defaults_have_four_port_rows(void)
{
    serialConfig_t snapshot;

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&snapshot));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             snapshot.portConfigs[SERIAL_ROW_USB_VCP]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             snapshot.portConfigs[SERIAL_ROW_UART0]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS,
                             snapshot.portConfigs[SERIAL_ROW_UART1]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             snapshot.portConfigs[SERIAL_ROW_LP_UART]
                                 .functionMask);
}

void test_apply_updates_only_the_target_row(void)
{
    serialConfig_t before;
    serialConfig_t after;
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 8u, 4u, 8u, 8u };

    int row = serialPortToRow(1u);

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_MSP |
                                             SERIAL_FUNCTION_TELEMETRY_IBUS,
                                         slots, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP |
                                 SERIAL_FUNCTION_TELEMETRY_IBUS,
                             after.portConfigs[row].functionMask);
    TEST_ASSERT_EQUAL_MEMORY(&before.portConfigs[SERIAL_ROW_USB_VCP],
                             &after.portConfigs[SERIAL_ROW_USB_VCP],
                             sizeof(before.portConfigs[SERIAL_ROW_USB_VCP]));
    TEST_ASSERT_EQUAL_UINT8(8u, after.portConfigs[row].baudIndex[3]);
}

void test_atomic_reject_keeps_table(void)
{
    serialConfig_t before;
    serialConfig_t after;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
    TEST_ASSERT_FALSE(portConfigApplyPort(1u, 1u << 28, NULL, err,
                                          sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_MEMORY(&before, &after, sizeof(before));
}

void test_lp_row_is_runtime_configurable(void)
{
    serialConfig_t snapshot;
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 0u, 4u, 0u, 0u };

    TEST_ASSERT_TRUE(portConfigApplyPort(1u, 0u, NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_GPS, slots, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&snapshot));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS,
                             snapshot.portConfigs[SERIAL_ROW_LP_UART]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT8(4u, snapshot.portConfigs[SERIAL_ROW_LP_UART]
                                .baudIndex[1]);
}

void test_storage_blob_round_trip(void)
{
    serialConfig_t written;
    serialConfig_t cleared;
    serialConfig_t restored;
    uint8_t blob[32];
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 0u, 4u, 0u, 8u };

    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_MSP, slots, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&written));
    TEST_ASSERT_EQUAL_size_t(sizeof(blob),
                             portConfigStorageBlob(blob, sizeof(blob)));

    TEST_ASSERT_TRUE(portConfigStorageLoad(blob, sizeof(blob)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&restored));
    TEST_ASSERT_EQUAL_MEMORY(&written, &restored, sizeof(written));

    TEST_ASSERT_FALSE(portConfigStorageLoad(blob, 31u));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cleared));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             cleared.portConfigs[SERIAL_ROW_UART0]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             cleared.portConfigs[SERIAL_ROW_LP_UART]
                                 .functionMask);
}

void test_unused_1_mask_round_trips_through_storage(void)
{
    serialConfig_t written;
    serialConfig_t restored;
    uint8_t blob[32];
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 0u, 0u, 0u, 8u };

    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_UNUSED_1, slots,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&written));
    TEST_ASSERT_EQUAL_UINT32(0x2000u,
                             written.portConfigs[SERIAL_ROW_UART1]
                                 .functionMask);
    TEST_ASSERT_EQUAL_size_t(sizeof(blob),
                             portConfigStorageBlob(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_HEX8(0x00u, blob[8]);
    TEST_ASSERT_EQUAL_HEX8(0x20u, blob[9]);
    TEST_ASSERT_EQUAL_HEX8(0x00u, blob[10]);
    TEST_ASSERT_EQUAL_HEX8(0x00u, blob[11]);

    TEST_ASSERT_TRUE(portConfigStorageLoad(blob, sizeof(blob)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&restored));
    TEST_ASSERT_EQUAL_MEMORY(&written, &restored, sizeof(written));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_UNUSED_1,
                             restored.portConfigs[SERIAL_ROW_UART1]
                                 .functionMask);
}

void test_mirrors_follow_commit(void)
{
    int32_t value = 0;
    char err[96] = "";
    portFunction_t fn = PORT_FUNCTION_NONE;

    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(paramGet("serial_port_2_function", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_MSP, value);
    TEST_ASSERT_TRUE(paramGet("serial_port_2_baud", &value));
    TEST_ASSERT_EQUAL_INT32(115200, value);
    TEST_ASSERT_TRUE(functionsOf(SERIAL_ROW_LP_UART, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, fn);
}

void test_storage_legacy_physical_slots_migrate(void)
{
    uint8_t blob[32] = { 0 };
    serialConfig_t restored;

    blob[0] = (uint8_t)SERIAL_FUNCTION_RX_SERIAL;
    blob[8] = (uint8_t)SERIAL_FUNCTION_GPS;
    blob[24] = (uint8_t)SERIAL_FUNCTION_MSP;
    blob[28] = 8u;

    TEST_ASSERT_TRUE(portConfigStorageLoad(blob, sizeof(blob)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&restored));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             restored.portConfigs[SERIAL_ROW_USB_VCP]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             restored.portConfigs[SERIAL_ROW_UART0]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS,
                             restored.portConfigs[SERIAL_ROW_UART1]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             restored.portConfigs[SERIAL_ROW_LP_UART]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT8(8u, restored.portConfigs[SERIAL_ROW_LP_UART]
                                .baudIndex[SERIAL_BAUD_SLOT_MSP]);
}

void test_jetiexbus_provider_resolves_half_duplex_and_name(void)
{
    portConfig_t cfg;
    portProvider_t parsed = PORT_PROVIDER_CRSF;
    char err[96] = "";

    TEST_ASSERT_EQUAL_INT(3, PORT_PROVIDER_JETIEXBUS);
    TEST_ASSERT_EQUAL_STRING("JETIEXBUS",
                             portProviderName(PORT_PROVIDER_JETIEXBUS));
    TEST_ASSERT_TRUE(portProviderFromName("jetiexbus", &parsed));
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_JETIEXBUS, parsed);

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_JETIEXBUS,
                              NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_JETIEXBUS, cfg.ports[1].provider);
    TEST_ASSERT_EQUAL_UINT32(125000u, cfg.ports[1].baud);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX, cfg.ports[1].commMode);
    TEST_ASSERT_FALSE(cfg.ports[1].rxInvert);
}

static void test_frozen_serial_armed_rejects_mapping_change(void)
{
    serialConfig_t before;
    serialConfig_t after;
    char err[96] = "";

    portConfigBootSnapshotCapture(NULL);
    portConfigSetRuntimeApply(runtimeApplyCount);
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));

    s_testArmed = true;
    TEST_ASSERT_FALSE(portConfigApplyPort(1u, 0u, NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(err[0] != '\0');
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_MEMORY(&before, &after, sizeof(before));
    TEST_ASSERT_TRUE(portConfigActive() != NULL);
    TEST_ASSERT_EQUAL_UINT32(
        SERIAL_FUNCTION_GPS,
        portConfigActive()->ports[1].functionMask);
    TEST_ASSERT_EQUAL_INT(0, s_applyCalls);
    s_testArmed = false;
}

static void test_frozen_serial_disarmed_mapping_change_config_only(void)
{
    serialConfig_t after;
    char err[96] = "";

    portConfigBootSnapshotCapture(NULL);
    portConfigSetRuntimeApply(runtimeApplyCount);
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, 0u, NULL, err, sizeof(err)));

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_UINT32(0u,
        after.portConfigs[serialPortToRow(1u)].functionMask);
    TEST_ASSERT_EQUAL_UINT32(
        SERIAL_FUNCTION_GPS,
        serialConfigActive()->portConfigs[serialPortToRow(1u)].functionMask);
    TEST_ASSERT_EQUAL_UINT32(
        SERIAL_FUNCTION_GPS,
        portConfigActive()->ports[1].functionMask);
    TEST_ASSERT_EQUAL_INT(0, s_applyCalls);
}

static void test_frozen_serial_mapping_neutral_updates_active_and_applies(void)
{
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 8u, 4u, 8u, 8u };
    serialConfig_t after;

    portConfigBootSnapshotCapture(NULL);
    portConfigSetRuntimeApply(runtimeApplyCount);
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, slots,
                                         NULL, 0));

    TEST_ASSERT_EQUAL_INT(1, s_applyCalls);
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_UINT8(8u,
        after.portConfigs[serialPortToRow(1u)].baudIndex[0]);
    TEST_ASSERT_EQUAL_UINT8(8u,
        serialConfigActive()->portConfigs[serialPortToRow(1u)].baudIndex[0]);
    TEST_ASSERT_TRUE(portConfigActive() != NULL);
}

static void test_frozen_serial_storage_load_bypasses_guard(void)
{
    uint8_t blob[32];
    serialConfig_t before;

    portConfigBootSnapshotCapture(NULL);
    outputConfigMarkBootFrozen();
    s_testArmed = true;
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
    TEST_ASSERT_EQUAL_size_t(sizeof(blob),
                             portConfigStorageBlob(blob, sizeof(blob)));
    memset(&serialConfig, 0, sizeof(serialConfig));
    TEST_ASSERT_TRUE(portConfigStorageLoad(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_MEMORY(
        &before,
        serialConfigActive(),
        sizeof(before));
    s_testArmed = false;
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults_have_four_port_rows);
    RUN_TEST(test_apply_updates_only_the_target_row);
    RUN_TEST(test_atomic_reject_keeps_table);
    RUN_TEST(test_lp_row_is_runtime_configurable);
    RUN_TEST(test_storage_blob_round_trip);
    RUN_TEST(test_unused_1_mask_round_trips_through_storage);
    RUN_TEST(test_storage_legacy_physical_slots_migrate);
    RUN_TEST(test_mirrors_follow_commit);
    RUN_TEST(test_jetiexbus_provider_resolves_half_duplex_and_name);
    RUN_TEST(test_frozen_serial_armed_rejects_mapping_change);
    RUN_TEST(test_frozen_serial_disarmed_mapping_change_config_only);
    RUN_TEST(test_frozen_serial_mapping_neutral_updates_active_and_applies);
    RUN_TEST(test_frozen_serial_storage_load_bypasses_guard);
    return UNITY_END();
}
