/*
 * serialConfig table tests: mask mapping, baud slots, atomic apply and the
 * appended storage block.
 */
#include "unity.h"

#include "param.h"
#include "port_config.h"

#include <string.h>

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    portConfigInit();
}

void tearDown(void)
{
}

static bool functionsOf(uint8_t port, portFunction_t *fn)
{
    serialConfig_t snapshot;

    if (!portConfigGetSerialConfig(&snapshot)) {
        return false;
    }
    return portFunctionFromMask(snapshot.portConfigs[port].functionMask, fn);
}

void test_defaults_have_four_port_rows(void)
{
    serialConfig_t snapshot;

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&snapshot));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             snapshot.portConfigs[0].functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             snapshot.portConfigs[3].functionMask);
}

void test_apply_updates_only_the_target_row(void)
{
    serialConfig_t before;
    serialConfig_t after;
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 8u, 4u, 8u, 8u };

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
    TEST_ASSERT_TRUE(portConfigApplyPort(2, SERIAL_FUNCTION_MSP | 
                                         SERIAL_FUNCTION_TELEMETRY_IBUS,
                                         slots, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP |
                                 SERIAL_FUNCTION_TELEMETRY_IBUS,
                             after.portConfigs[2].functionMask);
    TEST_ASSERT_EQUAL_MEMORY(&before.portConfigs[0],
                             &after.portConfigs[0],
                             sizeof(before.portConfigs[0]));
    TEST_ASSERT_EQUAL_UINT8(8u, after.portConfigs[2].baudIndex[3]);
}

void test_atomic_reject_keeps_table(void)
{
    serialConfig_t before;
    serialConfig_t after;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
    TEST_ASSERT_FALSE(portConfigApplyPort(2, 1u << 12, NULL, err,
                                          sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_MEMORY(&before, &after, sizeof(before));
}

void test_lp_row_is_read_only(void)
{
    char err[96] = "";

    TEST_ASSERT_FALSE(portConfigApplyPort(3, 0u, NULL, err,
                                          sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "fixed"));
}

void test_storage_blob_round_trip(void)
{
    serialConfig_t written;
    serialConfig_t cleared;
    serialConfig_t restored;
    uint8_t blob[32];
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 0u, 4u, 0u, 8u };

    TEST_ASSERT_TRUE(portConfigApplyPort(2, SERIAL_FUNCTION_MSP, slots, err,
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
                             cleared.portConfigs[0].functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             cleared.portConfigs[2].functionMask);
}

void test_mirrors_follow_commit(void)
{
    int32_t value = 0;
    char err[96] = "";
    portFunction_t fn = PORT_FUNCTION_NONE;

    TEST_ASSERT_TRUE(portConfigApplyPort(2, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(paramGet("serial_port_2_function", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_MSP, value);
    TEST_ASSERT_TRUE(paramGet("serial_port_2_baud", &value));
    TEST_ASSERT_EQUAL_INT32(115200, value);
    TEST_ASSERT_TRUE(functionsOf(2u, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, fn);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults_have_four_port_rows);
    RUN_TEST(test_apply_updates_only_the_target_row);
    RUN_TEST(test_atomic_reject_keeps_table);
    RUN_TEST(test_lp_row_is_read_only);
    RUN_TEST(test_storage_blob_round_trip);
    RUN_TEST(test_mirrors_follow_commit);
    return UNITY_END();
}
