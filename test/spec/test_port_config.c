/*
 * Runtime serial-port configuration tests.
 *
 * One executable is built per TARGET; the expected defaults are conditioned on
 * the target macro so the same assertions cover every supported build.  The
 * persisted shape is the iNav 6.0 serialConfig_t (function mask plus four baud
 * indices).  Contract: docs/fc/components/b1-target-binding.md.
 */
#include "unity.h"

#include "bridge/fc_bridge.h"
#include "console.h"
#include "control/mixer.h"
#include "msp_fc.h"
#include "port_config.h"
#include "target_config.h"
#include "uart/uart_config.h"

#include "fake_storage.h"
#include "fc_console_stub.h"
#include "hal_storage.h"
#include "mock_msp_serial_platform.h"
#include "param.h"
#include "param_defaults.h"
#include "pg_registry.h"
#include "pwm/output_slot.h"
#include "storage.h"
#include "uart/serial_port.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    portFunction_t function;
    portProvider_t provider;
    uint32_t mask;
    uint32_t baud;
} expectedPort_t;

typedef struct {
    expectedPort_t ports[PORT_CONFIG_PORT_COUNT];
    portProvider_t serialRxProvider;
    uint8_t serialRxUart;
} expectedConfig_t;

#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "NOGYRO test must not inherit FC_C6_GY87"
#endif
#endif
#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && defined(CONFIG_TARGET_FC_C6_GY87)
#error "test_port_config must select exactly one TARGET"
#endif

#if defined(CONFIG_TARGET_FC_C6_GY87) && CONFIG_TARGET_FC_C6_GY87
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_RX_SERIAL, 420000 },
      { PORT_FUNCTION_GNSS, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_GPS, 9600 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_MSP, 115200 } },
    PORT_PROVIDER_CRSF, 0
};
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_SBUS, SERIAL_FUNCTION_RX_SERIAL, 100000 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 } },
    PORT_PROVIDER_SBUS, 0
};
#else
#error "test_port_config needs one CONFIG_TARGET_* definition"
#endif

static char s_expectedText[4096];
static int s_expectedLen;

static void feedText(const char *text)
{
    fcConsoleStubFeed(text, (int)strlen(text));
}

static void processAll(void)
{
    while (fcConsoleStubPending() > 0) {
        consoleProcess();
    }
}

static void enterCli(void)
{
    feedText("#");
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI_PENDING, consoleMode());
    fcConsoleStubAdvanceMillis(100);
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
}

static void expectedReset(void)
{
    s_expectedLen = 0;
    s_expectedText[0] = '\0';
}

static void expectedAppend(const char *text)
{
    int len = (int)strlen(text);

    memcpy(&s_expectedText[s_expectedLen], text, (size_t)len);
    s_expectedLen += len;
    s_expectedText[s_expectedLen] = '\0';
}

static void assertExpected(void)
{
    TEST_ASSERT_EQUAL_INT(s_expectedLen, fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_HEX8_ARRAY((const uint8_t *)s_expectedText,
                                 fcConsoleStubCapture(),
                                 (size_t)s_expectedLen);
}

static const paramDef_t *findParam(const char *name)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);

        if (p != NULL && p->name != NULL && strcmp(p->name, name) == 0) {
            return p;
        }
    }
    return NULL;
}

static void assertParamValue(const char *name, int32_t expected)
{
    int32_t value = 0;

    TEST_ASSERT_NOT_NULL(findParam(name));
    TEST_ASSERT_TRUE(paramGet(name, &value));
    TEST_ASSERT_EQUAL_INT32(expected, value);
}

static void assertDefaultsMatchExpected(const portConfig_t *cfg)
{
    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        TEST_ASSERT_EQUAL_INT(s_expected.ports[port].function,
                              cfg->ports[port].function);
        TEST_ASSERT_EQUAL_INT(s_expected.ports[port].provider,
                              cfg->ports[port].provider);
        TEST_ASSERT_EQUAL_UINT32(s_expected.ports[port].mask,
                                 cfg->ports[port].functionMask);
        TEST_ASSERT_EQUAL_UINT32(s_expected.ports[port].baud,
                                 cfg->ports[port].baud);
        TEST_ASSERT_TRUE(cfg->ports[port].invertSupported);
        TEST_ASSERT_FALSE(cfg->ports[port].txInvert);
    }
    TEST_ASSERT_EQUAL_INT(s_expected.serialRxProvider, cfg->serialRxProvider);
    TEST_ASSERT_EQUAL_UINT8(s_expected.serialRxUart, cfg->serialRxUart);
}

void setUp(void)
{
    fcConsoleStubReset();
    fakeStorageReset();
    expectedReset();
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(consoleInit());
}

void tearDown(void)
{
}


static uint32_t s_applyHookCount;
static serialConfig_t s_applyHookConfig;
static bool s_applyHookSawConfig;

static void applyHook(const serialConfig_t *config)
{
    ++s_applyHookCount;
    s_applyHookSawConfig = (config != NULL);
    if (config != NULL) {
        s_applyHookConfig = *config;
    }
}

static void test_runtime_apply_hook_runs_once_on_commit(void)
{
    serialConfig_t candidate;
    serialConfig_t bad;
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 8u, 0u, 0u, 0u };

    s_applyHookCount = 0u;
    s_applyHookSawConfig = false;
    memset(&s_applyHookConfig, 0, sizeof(s_applyHookConfig));
    portConfigSetRuntimeApply(applyHook);

    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_MSP, slots, err,
                                         sizeof(err)));
    TEST_ASSERT_EQUAL_UINT32(1u, s_applyHookCount);
    TEST_ASSERT_TRUE(s_applyHookSawConfig);
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&candidate));
    TEST_ASSERT_EQUAL_MEMORY(&candidate, &s_applyHookConfig, sizeof(candidate));

    bad = candidate;
    bad.portConfigs[serialPortToRow(1u)].baudIndex[0] = 99u;
    TEST_ASSERT_FALSE(portConfigApplySerialConfig(&bad, err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT32(1u, s_applyHookCount);

    portConfigSetRuntimeApply(NULL);
}

static void test_defaults(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("", err);
    assertDefaultsMatchExpected(&cfg);
#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_RX, cfg.ports[0].commMode);
    TEST_ASSERT_TRUE(cfg.ports[0].rxInvert);
    TEST_ASSERT_FALSE(cfg.ports[0].txInvert);
    TEST_ASSERT_TRUE(cfg.serialRxInvert);
#endif
}

static void test_parameter_defaults(void)
{
    TEST_ASSERT_EQUAL_INT32(g_paramDefaultCount, paramCount());
    assertParamValue("serial_port_0_function", s_expected.ports[0].function);
    assertParamValue("serial_port_1_function", s_expected.ports[1].function);
    assertParamValue("serial_port_2_function", s_expected.ports[2].function);
    assertParamValue("serial_port_3_function", s_expected.ports[2].function);
    assertParamValue("serial_port_0_baud", (int32_t)s_expected.ports[0].baud);
    assertParamValue("serial_port_1_baud", (int32_t)s_expected.ports[1].baud);
    assertParamValue("serial_port_2_baud", (int32_t)s_expected.ports[2].baud);
    assertParamValue("serial_port_3_baud", (int32_t)s_expected.ports[2].baud);
    assertParamValue("serialrx_provider", s_expected.serialRxProvider);
    assertParamValue("serialrx_uart", s_expected.serialRxUart);
    TEST_ASSERT_NOT_NULL(findParam("serial_port_3_function"));
    TEST_ASSERT_NOT_NULL(findParam("serial_port_3_baud"));
}

static void test_baud_table_is_inav(void)
{
    TEST_ASSERT_EQUAL_UINT8(17u, serialBaudCount());
    TEST_ASSERT_EQUAL_UINT32(0u, serialBaudRate(0u));
    TEST_ASSERT_EQUAL_UINT32(115200u, serialBaudRate(8u));
    TEST_ASSERT_EQUAL_UINT32(2470000u, serialBaudRate(16u));
    TEST_ASSERT_EQUAL_UINT8(8u, serialBaudIndex(115200u));
    TEST_ASSERT_EQUAL_UINT8(0u, serialBaudIndex(420000u));
    TEST_ASSERT_EQUAL_UINT8(0u, serialBaudIndex(100000u));
    TEST_ASSERT_EQUAL_UINT32(0u, serialBaudRate(99u));
}

static void test_mask_map(void)
{
    portFunction_t fn = PORT_FUNCTION_COUNT;

    TEST_ASSERT_TRUE(portFunctionFromMask(0u, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_MSP, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_GPS, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_GNSS, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_RX_SERIAL, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_UNUSED_1, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_IBUS_MASTER, fn);
    TEST_ASSERT_EQUAL_STRING("IBUS_MASTER",
                             portFunctionName(PORT_FUNCTION_IBUS_MASTER));
    TEST_ASSERT_TRUE(portFunctionFromName("ibus_master", &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_IBUS_MASTER, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_TELEMETRY_IBUS, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_TELEMETRY_IBUS, fn);
    TEST_ASSERT_EQUAL_STRING("TELEMETRY_IBUS",
                             portFunctionName(PORT_FUNCTION_TELEMETRY_IBUS));
    TEST_ASSERT_TRUE(portFunctionFromName("telemetry_ibus", &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_TELEMETRY_IBUS, fn);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_TELEMETRY_IBUS,
                             portFunctionMask(PORT_FUNCTION_TELEMETRY_IBUS));
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_ESCSERIAL, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_ESC_SENSOR, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_SERVO_SERIAL, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SBUS_OUTPUT, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, fn);
    TEST_ASSERT_EQUAL_STRING("SBUS_OUTPUT",
                             portFunctionName(PORT_FUNCTION_SBUS_OUTPUT));
    TEST_ASSERT_TRUE(portFunctionFromName("sbus_output", &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SBUS_OUTPUT, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(
        SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_TELEMETRY_IBUS, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_TELEMETRY_LTM,
                                          &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(
        SERIAL_FUNCTION_TELEMETRY_FRSKY, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_BLACKBOX, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_LTM, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, fn);
    TEST_ASSERT_FALSE(portFunctionFromMask(1u << 30, &fn));
    TEST_ASSERT_FALSE(portFunctionFromMask(
        SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_GPS, &fn));
    TEST_ASSERT_FALSE(portFunctionFromMask(
        SERIAL_FUNCTION_UNUSED_1 | SERIAL_FUNCTION_RX_SERIAL, &fn));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             portFunctionMask(PORT_FUNCTION_SERIAL_RX));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_UNUSED_1,
                             portFunctionMask(PORT_FUNCTION_IBUS_MASTER));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_ESCSERIAL,
                             portFunctionMask(PORT_FUNCTION_ESC_SENSOR));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_SERVO_SERIAL,
                             portFunctionMask(PORT_FUNCTION_SBUS_OUTPUT));
}

static void test_apply_port_updates_mirrors(void)
{
    serialConfig_t before;
    serialConfig_t after;
    portConfig_t cfg;
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 8u, 0u, 0u, 0u };

    int row = serialPortToRow(1u);

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_MSP, slots, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             after.portConfigs[row].functionMask);
    TEST_ASSERT_EQUAL_UINT8(8u, after.portConfigs[row].baudIndex[0]);
    TEST_ASSERT_EQUAL_UINT32(before.portConfigs[serialPortToRow(0u)].functionMask,
                             after.portConfigs[serialPortToRow(0u)].functionMask);

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[1].baud);
    assertParamValue("serial_port_1_function", PORT_FUNCTION_MSP);
    assertParamValue("serial_port_1_baud", 115200);
}

static void test_apply_duplicate_rejected_atomically(void)
{
    serialConfig_t before;
    serialConfig_t after;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigApplyPort(1, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
    TEST_ASSERT_FALSE(portConfigApplyPort(2, SERIAL_FUNCTION_GPS, NULL, err,
                                          sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "Duplicate"));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_MEMORY(&before, &after, sizeof(before));
    assertParamValue("serial_port_2_function",
                     s_expected.ports[2].function);
}

static void test_lp_port_is_runtime_configurable(void)
{
    portConfig_t cfg;
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 0u, 4u, 0u, 0u };

    TEST_ASSERT_TRUE(portConfigApplyPort(1u, 0u, NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_GPS, slots, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_GNSS, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_UINT32(9600u, cfg.ports[2].baud);
    assertParamValue("serial_port_2_function", PORT_FUNCTION_GNSS);
    assertParamValue("serial_port_2_baud", 9600);
    assertParamValue("serial_port_3_function", PORT_FUNCTION_GNSS);
    assertParamValue("serial_port_3_baud", 9600);

    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[2].baud);
}

static void test_lp_port_accepts_runtime_functions(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[2].function);

    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_UNUSED_1,
                                         NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_IBUS_MASTER, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[2].baud);
}

static void test_invalid_baud_index_rejected_atomically(void)
{
    serialConfig_t before;
    serialConfig_t candidate;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
    candidate = before;
    candidate.portConfigs[2].functionMask = SERIAL_FUNCTION_MSP;
    candidate.portConfigs[2].baudIndex[0] = 99u;
    TEST_ASSERT_FALSE(portConfigApplySerialConfig(&candidate, err,
                                                  sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "baud index"));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&candidate));
    TEST_ASSERT_EQUAL_MEMORY(&before, &candidate, sizeof(before));
}

static void test_unknown_and_disallowed_masks_rejected(void)
{
    char err[96] = "";

    TEST_ASSERT_FALSE(portConfigApplyPort(1, 1u << 30, NULL, err,
                                          sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "mask"));

    TEST_ASSERT_FALSE(portConfigApplyPort(
        1, SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_GPS, NULL, err,
        sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "mask"));

    TEST_ASSERT_FALSE(portConfigApplyPort(
        1, SERIAL_FUNCTION_UNUSED_1 | SERIAL_FUNCTION_RX_SERIAL, NULL, err,
        sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "mask"));

    TEST_ASSERT_FALSE(portConfigApplyPort(
        1, SERIAL_FUNCTION_GPS | SERIAL_FUNCTION_TELEMETRY_LTM, NULL, err,
        sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "mask"));

    TEST_ASSERT_FALSE(portConfigApplyPort(
        1, SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_TELEMETRY_LTM |
               SERIAL_FUNCTION_LOG, NULL, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "two"));

    /* iNav allows the RX_SERIAL + telemetry share. */
    TEST_ASSERT_TRUE(portConfigApplyPort(
        1, SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS, NULL,
        err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(
        1, SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_LTM, NULL,
        err, sizeof(err)));

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_SBUS, NULL));
    TEST_ASSERT_TRUE(portConfigMaskAllowed(
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL, err,
        sizeof(err), 1u));
    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_CRSF, NULL));
    TEST_ASSERT_FALSE(portConfigMaskAllowed(
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL, err,
        sizeof(err), 1u));
    TEST_ASSERT_NOT_NULL(strstr(err, "SBUS"));
}

static void test_wire_only_functions_are_stored_and_inert(void)
{
    static const uint32_t masks[] = {
        SERIAL_FUNCTION_TELEMETRY_FRSKY,
        SERIAL_FUNCTION_TELEMETRY_HOTT,
        SERIAL_FUNCTION_TELEMETRY_LTM,
        SERIAL_FUNCTION_TELEMETRY_SMARTPORT,
        SERIAL_FUNCTION_BLACKBOX,
        SERIAL_FUNCTION_TELEMETRY_MAVLINK,
        SERIAL_FUNCTION_RANGEFINDER,
        SERIAL_FUNCTION_DJI_HD_OSD,
        SERIAL_FUNCTION_GIMBAL,
    };
    serialConfig_t stored;
    portConfig_t cfg;
    char err[96] = "";
    int row = serialPortToRow(1u);

    for (size_t i = 0; i < sizeof(masks) / sizeof(masks[0]); ++i) {
        TEST_ASSERT_TRUE(portConfigApplyPort(1u, masks[i], NULL, err,
                                             sizeof(err)));
        TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
        TEST_ASSERT_EQUAL_UINT32(masks[i],
                                 stored.portConfigs[row].functionMask);
        TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
        TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, cfg.ports[1].function);
        TEST_ASSERT_EQUAL_UINT32(0u, cfg.ports[1].baud);
        TEST_ASSERT_EQUAL_UINT32(masks[i], cfg.ports[1].functionMask);
        assertParamValue("serial_port_1_function", PORT_FUNCTION_NONE);
    }
}

static void test_wire_only_function_has_no_consumer(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_TELEMETRY_LTM,
                                         NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_UINT32(0u, cfg.ports[1].baud);

    mockMspSerialReset();
    serialInit();
    TEST_ASSERT_TRUE(serialApplyConfig(&cfg));
    TEST_ASSERT_FALSE(mockMspSerialIsOpen(1u));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, serialFindUsage(1u)->function);
#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
    TEST_ASSERT_FALSE(mockMspSerialIsOpen(2u));
#else
    TEST_ASSERT_TRUE(mockMspSerialIsOpen(2u));
#endif
}

static void test_supported_shares_keep_their_consumer(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigApplyPort(
        1u, SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_LTM, NULL,
        err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL |
                                 SERIAL_FUNCTION_TELEMETRY_LTM,
                             cfg.ports[1].functionMask);

    TEST_ASSERT_TRUE(portConfigApplyPort(
        1u, SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_TELEMETRY_HOTT, NULL, err,
        sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[1].baud);
}

static void test_msp_port_count_rule(void)
{
    serialConfig_t candidate;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&candidate));
    candidate.portConfigs[serialPortToRow(0u)].functionMask = 0u;
    candidate.portConfigs[serialPortToRow(1u)].functionMask = 0u;
    candidate.portConfigs[serialPortToRow(2u)].functionMask = 0u;
    /* The fixed USB VCP row is the single MSP port. */
    TEST_ASSERT_TRUE(portConfigApplySerialConfig(&candidate, err,
                                                 sizeof(err)));

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&candidate));
    candidate.portConfigs[serialPortToRow(0u)].functionMask =
        SERIAL_FUNCTION_MSP;
    candidate.portConfigs[serialPortToRow(1u)].functionMask =
        SERIAL_FUNCTION_MSP;
    candidate.portConfigs[serialPortToRow(2u)].functionMask =
        SERIAL_FUNCTION_MSP;
    TEST_ASSERT_TRUE(portConfigApplySerialConfig(&candidate, err,
                                                 sizeof(err)));
}

static void test_escserial_selects_esc_sensor(void)
{
    portConfig_t cfg;
    char err[96] = "";
    uint8_t port = 2u;

    TEST_ASSERT_TRUE(portConfigApplyPort(port, SERIAL_FUNCTION_ESCSERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_ESC_SENSOR, cfg.ports[port].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_CRSF, cfg.ports[port].provider);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[port].baud);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_RX, cfg.ports[port].commMode);
    assertParamValue("serial_port_2_function", PORT_FUNCTION_ESC_SENSOR);
    assertParamValue("serial_port_2_baud", 115200);
}

static void test_telemetry_ibus_alone_selects_standalone_port(void)
{
    portConfig_t cfg;
    char err[96] = "";
    uint8_t port = 2u;

    TEST_ASSERT_TRUE(portConfigApplyPort(port, SERIAL_FUNCTION_TELEMETRY_IBUS,
                                         NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_TELEMETRY_IBUS,
                          cfg.ports[port].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_IBUS, cfg.ports[port].provider);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[port].baud);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX, cfg.ports[port].commMode);
}

static void test_unused_1_selects_ibus_master(void)
{
    portConfig_t cfg;
    char err[96] = "";
    uint8_t port = 2u;

    TEST_ASSERT_TRUE(portConfigApplyPort(port, SERIAL_FUNCTION_UNUSED_1, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_IBUS_MASTER, cfg.ports[port].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_IBUS, cfg.ports[port].provider);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[port].baud);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX, cfg.ports[port].commMode);
}

static void test_sbus_output_config_resolution(void)
{
    portConfig_t cfg;
    serialConfig_t stored;
    char err[96] = "";
    int row = serialPortToRow(2u);

    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_SERVO_SERIAL,
                                         NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SBUS_OUTPUT, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_SBUS, cfg.ports[2].provider);
    TEST_ASSERT_EQUAL_UINT32(100000u, cfg.ports[2].baud);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_TX, cfg.ports[2].commMode);
    TEST_ASSERT_TRUE(cfg.ports[2].txInvert);
    TEST_ASSERT_FALSE(cfg.ports[2].rxInvert);
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_SERVO_SERIAL,
                             stored.portConfigs[row].functionMask);
    {
        uartRuntimeConfig_t view;
        uartFrameFormat_t frame;

        TEST_ASSERT_TRUE(uartRuntimeConfigFromPorts(&view, &cfg));
        frame = uartRuntimePortFrameFormat(
            &view, 2u,
            (uartFrameFormat_t){ HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                 HAL_UART_STOP_BITS_1 });
        TEST_ASSERT_EQUAL_UINT8(HAL_UART_PARITY_EVEN, frame.parity);
        TEST_ASSERT_EQUAL_UINT8(HAL_UART_STOP_BITS_2, frame.stopBits);
        TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_TX,
                              uartRuntimePortCommMode(&view, 2u));
        TEST_ASSERT_TRUE(uartRuntimePortTxInvert(&view, 2u, false));
    }
}

static void test_rx_plus_sbus_output_rejects_non_sbus_provider(void)
{
    static const portProvider_t providers[] = {
        PORT_PROVIDER_CRSF,
        PORT_PROVIDER_IBUS,
        PORT_PROVIDER_JETIEXBUS,
    };
    uint32_t mask =
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL;

    for (size_t i = 0; i < sizeof(providers) / sizeof(providers[0]); ++i) {
        serialConfig_t before;
        serialConfig_t after;
        char err[96] = "";

        TEST_ASSERT_TRUE(paramSet("serialrx_provider", providers[i], NULL));
        TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
        TEST_ASSERT_FALSE(portConfigApplyPort(1u, mask, NULL, err,
                                              sizeof(err)));
        TEST_ASSERT_NOT_NULL(strstr(err, "SBUS"));
        TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
        TEST_ASSERT_EQUAL_MEMORY(&before, &after, sizeof(before));
    }
}

static void test_rx_plus_sbus_comm_mode_requires_sbus_provider(void)
{
    static const portProvider_t rejected[] = {
        PORT_PROVIDER_CRSF,
        PORT_PROVIDER_IBUS,
        PORT_PROVIDER_JETIEXBUS,
    };
    uint32_t mask =
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL;

    for (size_t i = 0; i < sizeof(rejected) / sizeof(rejected[0]); ++i) {
        serialCommMode_t mode = SERIAL_COMM_FULL_DUPLEX;
        char err[96] = "";

        TEST_ASSERT_FALSE(portConfigCommMode(mask, rejected[i], &mode, err,
                                             sizeof(err)));
        TEST_ASSERT_NOT_NULL(strstr(err, "SBUS"));
    }
    {
        serialCommMode_t mode = SERIAL_COMM_SIMPLEX_RX;
        char err[96] = "";

        TEST_ASSERT_TRUE(portConfigCommMode(mask, PORT_PROVIDER_SBUS, &mode,
                                            err, sizeof(err)));
        TEST_ASSERT_EQUAL_INT(SERIAL_COMM_FULL_DUPLEX, mode);
    }
}

static void test_rx_plus_sbus_output_same_uart_with_sbus_provider(void)
{
    portConfig_t cfg;
    serialConfig_t stored;
    char err[96] = "";
    uint32_t mask =
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL;
    int row = serialPortToRow(1u);

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_SBUS, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, mask, NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_SBUS, cfg.ports[1].provider);
    TEST_ASSERT_EQUAL_UINT32(100000u, cfg.ports[1].baud);
    TEST_ASSERT_TRUE(cfg.ports[1].rxInvert);
    TEST_ASSERT_TRUE(cfg.ports[1].txInvert);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_FULL_DUPLEX, cfg.ports[1].commMode);
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
    TEST_ASSERT_EQUAL_UINT32(mask, stored.portConfigs[row].functionMask);
}

static void test_ibus_rx_is_half_duplex(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_IBUS, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(
        1u, SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS, NULL,
        err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX, cfg.ports[1].commMode);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[1].baud);
}

static void test_ibus_rx_without_telemetry_is_simplex_rx(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_IBUS, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_RX, cfg.ports[1].commMode);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[1].baud);
}

static void test_lp_uart_half_duplex_is_accepted(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_IBUS, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(
        2u, SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS, NULL,
        err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX, cfg.ports[2].commMode);
}

static void test_sbus_rx_is_simplex_rx(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_SBUS, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_RX, cfg.ports[1].commMode);
    TEST_ASSERT_EQUAL_UINT32(100000u, cfg.ports[1].baud);
    TEST_ASSERT_TRUE(cfg.ports[1].rxInvert);
    TEST_ASSERT_FALSE(cfg.ports[1].txInvert);
}

static void test_crsf_rx_is_full_duplex(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_RX, cfg.ports[0].commMode);
#else
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_FULL_DUPLEX, cfg.ports[0].commMode);
#endif
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_FULL_DUPLEX, cfg.ports[1].commMode);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_FULL_DUPLEX, cfg.ports[2].commMode);
}

static void test_provider_table_names_and_order(void)
{
    static const char *const names[] = {
        "CRSF", "IBUS", "SBUS", "JETIEXBUS",
    };

    TEST_ASSERT_EQUAL_INT(0, PORT_PROVIDER_CRSF);
    TEST_ASSERT_EQUAL_INT(1, PORT_PROVIDER_IBUS);
    TEST_ASSERT_EQUAL_INT(2, PORT_PROVIDER_SBUS);
    TEST_ASSERT_EQUAL_INT(3, PORT_PROVIDER_JETIEXBUS);
    TEST_ASSERT_EQUAL_INT(4, PORT_PROVIDER_COUNT);

    for (int i = 0; i < 4; ++i) {
        portProvider_t parsed = PORT_PROVIDER_CRSF;

        TEST_ASSERT_EQUAL_STRING(names[i], portProviderName((portProvider_t)i));
        TEST_ASSERT_TRUE(portProviderFromName(names[i], &parsed));
        TEST_ASSERT_EQUAL_INT(i, parsed);
    }

    {
        portProvider_t parsed = PORT_PROVIDER_CRSF;

        TEST_ASSERT_TRUE(portProviderFromName("jetiexbus", &parsed));
        TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_JETIEXBUS, parsed);
        TEST_ASSERT_TRUE(portProviderFromName("3", &parsed));
        TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_JETIEXBUS, parsed);
        TEST_ASSERT_FALSE(portProviderFromName("BOGUS", &parsed));
        TEST_ASSERT_EQUAL_STRING("UNKNOWN",
                                 portProviderName(PORT_PROVIDER_COUNT));
    }
}

static void test_jetiexbus_rx_is_half_duplex_125000(void)
{
    portConfig_t cfg;
    uartFrameFormat_t frame;
    serialCommMode_t mode = SERIAL_COMM_SIMPLEX_RX;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_JETIEXBUS,
                              NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_JETIEXBUS, cfg.ports[1].provider);
    TEST_ASSERT_EQUAL_UINT32(125000u, cfg.ports[1].baud);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX, cfg.ports[1].commMode);
    TEST_ASSERT_FALSE(cfg.ports[1].rxInvert);
    TEST_ASSERT_FALSE(cfg.ports[1].txInvert);

    TEST_ASSERT_EQUAL_INT(
        PORT_PROVIDER_JETIEXBUS,
        portConfigMaskProvider(SERIAL_FUNCTION_RX_SERIAL,
                               PORT_PROVIDER_JETIEXBUS));
    TEST_ASSERT_TRUE(portConfigCommMode(SERIAL_FUNCTION_RX_SERIAL,
                                        PORT_PROVIDER_JETIEXBUS, &mode, err,
                                        sizeof(err)));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX, mode);
    mode = SERIAL_COMM_SIMPLEX_RX;
    TEST_ASSERT_TRUE(portConfigCommMode(
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS,
        PORT_PROVIDER_JETIEXBUS, &mode, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX, mode);

    frame = uartFrameFormatForProvider(PORT_PROVIDER_JETIEXBUS);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_DATA_BITS_8, frame.dataBits);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_PARITY_NONE, frame.parity);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_STOP_BITS_1, frame.stopBits);
}

static void test_shared_bus_open_drain_predicate(void)
{
    TEST_ASSERT_TRUE(uartProviderUsesSharedBus(PORT_PROVIDER_IBUS));
    TEST_ASSERT_TRUE(uartProviderUsesSharedBus(PORT_PROVIDER_JETIEXBUS));
    TEST_ASSERT_FALSE(uartProviderUsesSharedBus(PORT_PROVIDER_CRSF));
    TEST_ASSERT_FALSE(uartProviderUsesSharedBus(PORT_PROVIDER_SBUS));
}

static void test_describe_uses_rates(void)
{
    portConfig_t cfg;
    char err[96] = "";
    char line[96];
    char expected[96];

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigDescribe(&cfg, 0, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("20 0x1 115200 0 0 0", line);

    snprintf(expected, sizeof(expected), "0 0x%lx 0 0 0 0",
             (unsigned long)s_expected.ports[0].mask);
    TEST_ASSERT_TRUE(portConfigDescribe(&cfg, 1, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING(expected, line);

    snprintf(expected, sizeof(expected), "1 0x%lx 0 %lu 0 0",
             (unsigned long)s_expected.ports[1].mask,
             (unsigned long)s_expected.ports[1].baud);
    TEST_ASSERT_TRUE(portConfigDescribe(&cfg, 2, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING(expected, line);

    TEST_ASSERT_TRUE(portConfigDescribe(&cfg, 3, line, sizeof(line)));
#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
    TEST_ASSERT_EQUAL_STRING("2 0x0 0 0 0 0", line);
#else
    TEST_ASSERT_EQUAL_STRING("2 0x1 115200 0 0 0", line);
#endif
}

static void test_storage_round_trip(void)
{
    serialConfig_t written;
    serialConfig_t readBack;
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 4u, 0u, 3u, 8u };

    TEST_ASSERT_TRUE(portConfigApplyPort(2, SERIAL_FUNCTION_MSP, slots, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&written));
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&readBack));
    TEST_ASSERT_EQUAL_MEMORY(&written, &readBack, sizeof(written));
}

static void test_storage_v12_blob_is_discarded(void)
{
    uint8_t blob[8192];
    uint8_t v12[8192];
    size_t length = 0;
    size_t v12Length;
    int32_t applied = 0;
    serialConfig_t resolved;
    portFunction_t fn = PORT_FUNCTION_NONE;
    portFunction_t lpFn = PORT_FUNCTION_NONE;

    int32_t attKp = 0;

    TEST_ASSERT_TRUE(paramSet("serial_port_1_function", PORT_FUNCTION_GNSS,
                              &applied));
    TEST_ASSERT_TRUE(paramSet("serial_port_1_baud", 9600, &applied));
    TEST_ASSERT_TRUE(paramSet("att_kp", 4321, &applied));
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(halStorageRead(blob, sizeof(blob), &length) > 0);

    v12Length = 12u + STORAGE_V12_PARAM_COUNT * 4u +
                LOGIC_CONDITION_BLOB_SIZE + LED_CONFIG_BLOB_SIZE;
    memcpy(v12, blob, 12u);
    memcpy(v12 + 12u, blob + 14u, STORAGE_V12_PARAM_COUNT * 4u);
    memmove(v12 + 12u + STORAGE_V12_PARAM_COUNT * 4u,
            blob + 14u + (size_t)paramCount() * 4u,
            LOGIC_CONDITION_BLOB_SIZE + LED_CONFIG_BLOB_SIZE);
    v12[4] = STORAGE_VERSION_SERIAL_BLOCK;
    v12[5] = 0;
    v12[6] = (uint8_t)((v12Length - 12u) & 0xFFu);
    v12[7] = (uint8_t)(((v12Length - 12u) >> 8) & 0xFFu);
    {
        uint32_t crc = 0xFFFFFFFFu;

        for (size_t i = 12u; i < v12Length; ++i) {
            crc ^= v12[i];
            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
            }
        }
        crc ^= 0xFFFFFFFFu;
        v12[8] = (uint8_t)(crc & 0xFFu);
        v12[9] = (uint8_t)((crc >> 8) & 0xFFu);
        v12[10] = (uint8_t)((crc >> 16) & 0xFFu);
        v12[11] = (uint8_t)((crc >> 24) & 0xFFu);
    }
    TEST_ASSERT_TRUE(halStorageWrite(v12, v12Length));

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());
    TEST_ASSERT_TRUE(paramGet("att_kp", &attKp));
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    TEST_ASSERT_EQUAL_INT32(13107, attKp);
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&resolved));
    TEST_ASSERT_TRUE(portFunctionFromMask(
        resolved.portConfigs[serialPortToRow(1u)].functionMask, &fn));
    TEST_ASSERT_TRUE(portFunctionFromMask(
        resolved.portConfigs[SERIAL_ROW_LP_UART].functionMask, &lpFn));
#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, lpFn);
#else
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, lpFn);
#endif
    {
        int32_t defaultFunction = 0;

        TEST_ASSERT_TRUE(paramGet("serial_port_1_function", &defaultFunction));
        TEST_ASSERT_EQUAL_INT((int)defaultFunction, (int)fn);
    }
}

static void appendExpectedSerialRows(void)
{
    static const expectedPort_t vcp = {
        PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_MSP, 115200
    };
    char line[96];

    for (uint8_t row = 0; row < SERIAL_CONFIG_ROW_COUNT; ++row) {
        uint32_t msp = 0;
        uint32_t gps = 0;
        uint32_t telemetry = 0;
        uint32_t peripheral = 0;
        const expectedPort_t *e = &vcp;

        if (row != SERIAL_ROW_USB_VCP) {
            e = &s_expected.ports[serialRowToPort(row)];
        }

        switch (e->function) {
        case PORT_FUNCTION_MSP:
            msp = e->baud;
            break;
        case PORT_FUNCTION_GNSS:
            gps = e->baud;
            break;
        case PORT_FUNCTION_IBUS_MASTER:
        case PORT_FUNCTION_ESC_SENSOR:
            peripheral = e->baud;
            break;
        default:
            break;
        }
        snprintf(line, sizeof(line), "serial %u 0x%lx %lu %lu %lu %lu\r\n",
                 (unsigned)serialRowIdentifier(row), (unsigned long)e->mask,
                 (unsigned long)msp, (unsigned long)gps,
                 (unsigned long)telemetry, (unsigned long)peripheral);
        expectedAppend(line);
    }
}

static void test_cli_serial_output(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("serial\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial\r\n");
    appendExpectedSerialRows();
    expectedAppend("\r\n# ");
    assertExpected();
}

static void test_cli_serial_set_and_save(void)
{
    portConfig_t cfg;
    char err[96] = "";

    enterCli();
    fcConsoleStubClearCapture();

    feedText("serial 1 0x1 115200 0 0 0\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial 1 0x1 115200 0 0 0\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    assertParamValue("serial_port_1_function", PORT_FUNCTION_MSP);
    assertParamValue("serial_port_1_baud", 115200);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[1].function);

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    assertParamValue("serial_port_1_function", PORT_FUNCTION_MSP);
}

static void test_cli_serial_accepts_wire_only_function(void)
{
    serialConfig_t stored;
    portConfig_t cfg;
    char err[96] = "";

    enterCli();
    fcConsoleStubClearCapture();

    feedText("serial 1 0x10 0 0 0 0\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial 1 0x10 0 0 0 0\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_TELEMETRY_LTM,
                             stored.portConfigs[serialPortToRow(1u)]
                                 .functionMask);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_UINT32(0u, cfg.ports[1].baud);
}

static void test_cli_serial_accepts_accessory_mask(void)
{
    serialConfig_t stored;
    portConfig_t cfg;
    char err[96] = "";
    int row = serialPortToRow(2u);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("serial 2 0x2000 115200\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial 2 0x2000 115200\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_UNUSED_1,
                             stored.portConfigs[row].functionMask);
    /* The numeric form writes the baud to the first slot, as before; the
     * resolver falls back to the IBUS baud for the peripheral slot. */
    TEST_ASSERT_EQUAL_UINT8(8u, stored.portConfigs[row]
                                   .baudIndex[SERIAL_BAUD_SLOT_MSP]);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_IBUS_MASTER, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_IBUS, cfg.ports[2].provider);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[2].baud);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX, cfg.ports[2].commMode);
}

static void test_cli_serial_rejects_invalid_input(void)
{
    int32_t before = 0;
    int32_t after = 0;

    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &before));
    enterCli();

    struct {
        const char *command;
        const char *error;
    } cases[] = {
        { "serial 9 0x40\r\n", "### ERROR: Invalid port ID 9\r\n" },
#if !defined(CONFIG_TARGET_FC_C6_NOGYRO) || !CONFIG_TARGET_FC_C6_NOGYRO
        { "serial 2 0x2\r\n",
          "### ERROR: Duplicate GNSS on ports 1 and 2\r\n" },
#endif
        { "serial 20 0x1 115200 0 0 0\r\n",
          "### ERROR: USB VCP row is read-only\r\n" },
        { "serial 1 BOGUS\r\n", "### ERROR: Invalid/unknown mask\r\n" },
        { "serial 1 0x40000000\r\n", "### ERROR: Invalid/unknown mask\r\n" },
        { "serial 1 0x41\r\n",
          "### ERROR: Invalid mask: disallowed sharing\r\n" },
        { "serial 1 0x40000500\r\n", "### ERROR: Invalid/unknown mask\r\n" },
        { "serial 1 0x40 12345\r\n", "### ERROR: Baud 12345 not in table\r\n" },
        { "serial 1\r\n", "### ERROR: Parse error\r\n" },
        { "serial 1 0x40 0 0 0 0 extra\r\n", "### ERROR: Parse error\r\n" },
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        fcConsoleStubClearCapture();
        feedText(cases[i].command);
        processAll();
        expectedReset();
        expectedAppend(cases[i].command);
        expectedAppend(cases[i].error);
        expectedAppend("\r\n# ");
        assertExpected();
    }

    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &after));
    TEST_ASSERT_EQUAL_INT32(before, after);
}

static void test_cli_serial_set_is_read_only(void)
{
    int32_t before = 0;
    int32_t after = 0;

    enterCli();
    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &before));
    fcConsoleStubClearCapture();

    feedText("set serial_port_0_function=3\r\n");
    processAll();

    expectedReset();
    expectedAppend("set serial_port_0_function=3\r\n");
    expectedAppend("### ERROR: serial_port_0_function is read-only, use "
                   "'serial'\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &after));
    TEST_ASSERT_EQUAL_INT32(before, after);
}

static uint32_t expectedSerialMask(portFunction_t fn)
{
    return portFunctionMask(fn);
}

static int expectedSerialBaudSlot(portFunction_t fn)
{
    switch (fn) {
    case PORT_FUNCTION_MSP:
        return SERIAL_BAUD_SLOT_MSP;
    case PORT_FUNCTION_GNSS:
        return SERIAL_BAUD_SLOT_GPS;
    case PORT_FUNCTION_IBUS_MASTER:
    case PORT_FUNCTION_ESC_SENSOR:
        return SERIAL_BAUD_SLOT_PERIPHERAL;
    default:
        return -1;
    }
}

static bool handleSerialRequest(uint16_t cmd, const uint8_t *payload,
                                uint16_t dataSize, uint8_t *reply,
                                int replySize, int *replyLen)
{
    mspPacket_t request;

    memset(&request, 0, sizeof(request));
    request.cmd = cmd;
    request.dataSize = dataSize;
    if (payload != NULL && dataSize > 0) {
        memcpy(request.payload, payload, dataSize);
    }
    return mspFcHandle(&request, reply, replySize, replyLen);
}

static void test_serial_config_payload_matches_expected(void)
{
    static const expectedPort_t vcp = {
        PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_MSP, 115200
    };
    uint8_t expected[SERIAL_CONFIG_ROW_COUNT * 9];
    uint8_t reply[256];
    int replyLen = -1;

    memset(expected, 0, sizeof(expected));
    for (uint8_t row = 0; row < SERIAL_CONFIG_ROW_COUNT; ++row) {
        uint8_t *entry = &expected[row * 9];
        const expectedPort_t *e = row == SERIAL_ROW_USB_VCP
                                      ? &vcp
                                      : &s_expected.ports[serialRowToPort(row)];
        uint32_t mask = expectedSerialMask(e->function);
        int slot = expectedSerialBaudSlot(e->function);

        entry[0] = serialRowIdentifier(row);
        entry[1] = (uint8_t)(mask & 0xFFu);
        entry[2] = (uint8_t)((mask >> 8) & 0xFFu);
        entry[3] = (uint8_t)((mask >> 16) & 0xFFu);
        entry[4] = (uint8_t)((mask >> 24) & 0xFFu);
        if (slot >= 0) {
            entry[5 + slot] = serialBaudIndex(e->baud);
        }
    }

    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SERIAL_CONFIG, NULL, 0,
                                         reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, sizeof(expected));

    replyLen = -1;
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG,
                                         expected,
                                         (uint16_t)sizeof(expected), reply,
                                         (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
}

static void test_serial_config_write_round_trip(void)
{
    uint8_t entry[9];
    uint8_t reply[256];
    int replyLen = -1;
    serialConfig_t resolved;
    int32_t value = 0;

    memset(entry, 0, sizeof(entry));
    entry[0] = 1;
    entry[1] = (uint8_t)(SERIAL_FUNCTION_MSP & 0xFFu);
    entry[5] = 8;
    entry[6] = 4;
    entry[7] = 7;
    entry[8] = 8;
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                         9, reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(paramGet("serial_port_1_function", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_MSP, value);
    TEST_ASSERT_TRUE(paramGet("serial_port_1_baud", &value));
    TEST_ASSERT_EQUAL_INT32(115200, value);

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&resolved));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             resolved.portConfigs[serialPortToRow(1u)]
                                 .functionMask);
    /* baud slots are rebuilt from the parameters on the next resolve */

    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SERIAL_CONFIG, NULL, 0,
                                         reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(SERIAL_CONFIG_ROW_COUNT * 9, replyLen);
    TEST_ASSERT_EQUAL_HEX8(SERIAL_IDENTIFIER_USART2, reply[18]);
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[19]);
    TEST_ASSERT_EQUAL_HEX8(SERIAL_IDENTIFIER_USART3, reply[27]);
#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[28]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[32]);
#else
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[28]);
    TEST_ASSERT_EQUAL_HEX8(8, reply[32]);
#endif
}

static void test_serial_config_write_rolls_back_incoherent_table(void)
{
    static const char *const names[3] = {
        "serial_port_0_function",
        "serial_port_1_function",
        "serial_port_2_function",
    };
    uint8_t payload[2u * 9u];
    uint8_t reply[256];
    int replyLen = -1;
    int32_t functionsBefore[3];
    int32_t functionsAfter[3];

    memset(payload, 0, sizeof(payload));
    payload[0] = (uint8_t)SERIAL_IDENTIFIER_USART1;
    payload[1] = (uint8_t)SERIAL_FUNCTION_GPS;
    payload[9] = (uint8_t)SERIAL_IDENTIFIER_USART2;
    payload[10] = (uint8_t)SERIAL_FUNCTION_GPS;
    for (uint8_t i = 0; i < 3u; ++i) {
        TEST_ASSERT_TRUE(paramGet(names[i], &functionsBefore[i]));
    }

    TEST_ASSERT_FALSE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, payload,
                                          sizeof(payload), reply,
                                          (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    for (uint8_t i = 0; i < 3u; ++i) {
        TEST_ASSERT_TRUE(paramGet(names[i], &functionsAfter[i]));
        TEST_ASSERT_EQUAL_INT32(functionsBefore[i], functionsAfter[i]);
    }
}

static void test_battery_param_groups(void)
{
    const pgRegistryEntry_t *meters = pgRegistryFind(45);
    const pgRegistryEntry_t *profiles = pgRegistryFind(11);
    uint16_t start = 0;
    uint16_t end = 0;

    TEST_ASSERT_NOT_NULL(meters);
    TEST_ASSERT_NOT_NULL(profiles);
    TEST_ASSERT_EQUAL_PTR(meters, pgRegistryFindByParam("vbat_scale"));
    TEST_ASSERT_EQUAL_PTR(meters, pgRegistryFindByParam("current_meter_scale"));
    TEST_ASSERT_EQUAL_PTR(profiles, pgRegistryFindByParam("bat_cells"));
    TEST_ASSERT_EQUAL_PTR(profiles, pgRegistryFindByParam("battery_capacity"));
    TEST_ASSERT_TRUE(pgRegistryParamRange(meters, &start, &end));
    TEST_ASSERT_EQUAL_UINT16(6, (uint16_t)(end - start + 1));
    TEST_ASSERT_TRUE(pgRegistryParamRange(profiles, &start, &end));
    TEST_ASSERT_EQUAL_UINT16(9, (uint16_t)(end - start + 1));
}

static void test_bridge_roles_from_resolution(void)
{
    portConfig_t cfg;
    char err[96] = "";
    uint8_t port = 0xFFu;

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_TRUE(fcBridgeFindRolePort(&cfg, FC_BRIDGE_ROLE_CHANNELS,
                                          &port));
    TEST_ASSERT_EQUAL_UINT8(s_expected.serialRxUart, port);
    TEST_ASSERT_TRUE(fcBridgeFindRolePort(&cfg, FC_BRIDGE_ROLE_TELEMETRY,
                                          &port));
    TEST_ASSERT_EQUAL_UINT8(s_expected.serialRxUart, port);
#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
    TEST_ASSERT_FALSE(fcBridgeFindRolePort(&cfg, FC_BRIDGE_ROLE_SENSOR, &port));
#else
    TEST_ASSERT_TRUE(fcBridgeFindRolePort(&cfg, FC_BRIDGE_ROLE_SENSOR, &port));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[port].function);
#endif
}

static void test_uart_runtime_view(void)
{
    uartRuntimeConfig_t view;
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.ports[0].function = PORT_FUNCTION_NONE;
    cfg.ports[1].function = PORT_FUNCTION_SERIAL_RX;
    cfg.ports[1].provider = PORT_PROVIDER_SBUS;
    cfg.ports[1].baud = 100000;
    cfg.ports[1].rxInvert = true;
    cfg.ports[2].function = PORT_FUNCTION_MSP;
    cfg.ports[2].baud = 0;
    cfg.ports[2].rxInvert = true;
    cfg.serialRxUart = 1u;

    TEST_ASSERT_TRUE(uartRuntimeConfigFromPorts(&view, &cfg));
    TEST_ASSERT_FALSE(uartRuntimePortEnabled(&view, 0, true));
    TEST_ASSERT_TRUE(uartRuntimePortEnabled(&view, 1, false));
    TEST_ASSERT_EQUAL_UINT32(100000, uartRuntimePortBaud(&view, 1, 420000));
    TEST_ASSERT_EQUAL_UINT32(420000, uartRuntimePortBaud(&view, 2, 420000));
    TEST_ASSERT_TRUE(uartRuntimePortRxInvert(&view, 1, false));
    TEST_ASSERT_TRUE(uartRuntimePortRxInvert(&view, UART_PORT_LP, false));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX,
                          uartRuntimePortFunction(&view, 1));
    TEST_ASSERT_EQUAL_UINT8(1u, uartRuntimeSerialRxPort(&view));
}

static void test_lp_uart_tx_capability_and_default_request(void)
{
#if defined(TARGET_LP_UART) && TARGET_LP_UART
    TEST_ASSERT_EQUAL_INT(5, TARGET_LP_UART_TX);
    TEST_ASSERT_EQUAL_INT(1, TARGET_LP_UART_TX_ENABLE);
#else
    TEST_IGNORE_MESSAGE("target has no LP UART");
#endif
}

static void test_port_map_has_four_ports(void)
{
    TEST_ASSERT_EQUAL_UINT32(3u, (uint32_t)PORT_CONFIG_PORT_COUNT);
    TEST_ASSERT_EQUAL_UINT32(3u, (uint32_t)UART_PORT_COUNT);
    TEST_ASSERT_EQUAL_UINT32(3u, (uint32_t)PORT_CONFIG_RUNTIME_PORT_COUNT);
    TEST_ASSERT_EQUAL_UINT32(4u, (uint32_t)SERIAL_CONFIG_ROW_COUNT);
    TEST_ASSERT_EQUAL_UINT32(2u, (uint32_t)UART_PORT_LP);
}

static void test_row_identifier_mapping(void)
{
    TEST_ASSERT_EQUAL_UINT8(SERIAL_IDENTIFIER_USB_VCP,
                            serialRowIdentifier(SERIAL_ROW_USB_VCP));
    TEST_ASSERT_EQUAL_UINT8(SERIAL_IDENTIFIER_USART1,
                            serialRowIdentifier(SERIAL_ROW_UART0));
    TEST_ASSERT_EQUAL_UINT8(SERIAL_IDENTIFIER_USART2,
                            serialRowIdentifier(SERIAL_ROW_UART1));
    TEST_ASSERT_EQUAL_UINT8(SERIAL_IDENTIFIER_USART3,
                            serialRowIdentifier(SERIAL_ROW_LP_UART));
    TEST_ASSERT_TRUE(serialRowIsVcp(SERIAL_ROW_USB_VCP));
    TEST_ASSERT_FALSE(serialRowIsVcp(SERIAL_ROW_UART0));

    TEST_ASSERT_EQUAL_INT(0, serialRowToPort(SERIAL_ROW_UART0));
    TEST_ASSERT_EQUAL_INT(1, serialRowToPort(SERIAL_ROW_UART1));
    TEST_ASSERT_EQUAL_INT(2, serialRowToPort(SERIAL_ROW_LP_UART));
    TEST_ASSERT_EQUAL_INT(-1, serialRowToPort(SERIAL_ROW_USB_VCP));
    TEST_ASSERT_EQUAL_INT((int)SERIAL_ROW_UART0, serialPortToRow(0u));
    TEST_ASSERT_EQUAL_INT((int)SERIAL_ROW_UART1, serialPortToRow(1u));
    TEST_ASSERT_EQUAL_INT((int)SERIAL_ROW_LP_UART, serialPortToRow(2u));
    TEST_ASSERT_EQUAL_INT(-1, serialPortToRow(3u));

    TEST_ASSERT_EQUAL_INT((int)SERIAL_ROW_USB_VCP,
                          serialRowFromIdentifier(SERIAL_IDENTIFIER_USB_VCP));
    TEST_ASSERT_EQUAL_INT((int)SERIAL_ROW_UART0,
                          serialRowFromIdentifier(SERIAL_IDENTIFIER_USART1));
    TEST_ASSERT_EQUAL_INT((int)SERIAL_ROW_UART1,
                          serialRowFromIdentifier(SERIAL_IDENTIFIER_USART2));
    TEST_ASSERT_EQUAL_INT((int)SERIAL_ROW_LP_UART,
                          serialRowFromIdentifier(SERIAL_IDENTIFIER_USART3));
    TEST_ASSERT_EQUAL_INT(-1, serialRowFromIdentifier(3u));
}

static void test_vcp_row_is_fixed(void)
{
    serialConfig_t snapshot;
    serialConfig_t candidate;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&snapshot));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             snapshot.portConfigs[SERIAL_ROW_USB_VCP]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT8(serialBaudIndex(115200),
                            snapshot.portConfigs[SERIAL_ROW_USB_VCP]
                                .baudIndex[SERIAL_BAUD_SLOT_MSP]);

    candidate = snapshot;
    candidate.portConfigs[SERIAL_ROW_USB_VCP].functionMask =
        SERIAL_FUNCTION_GPS;
    TEST_ASSERT_FALSE(portConfigApplySerialConfig(&candidate, err,
                                                  sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "USB VCP"));
}

static void test_sbus_frame_is_8e2(void)
{
    uartFrameFormat_t fmt = uartFrameFormatForProvider(PORT_PROVIDER_SBUS);

    TEST_ASSERT_EQUAL_UINT8(HAL_UART_DATA_BITS_8, fmt.dataBits);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_PARITY_EVEN, fmt.parity);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_STOP_BITS_2, fmt.stopBits);

    fmt = uartFrameFormatForProvider(PORT_PROVIDER_CRSF);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_PARITY_NONE, fmt.parity);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_STOP_BITS_1, fmt.stopBits);
}

static void test_storage_block_size(void)
{
    uint8_t blob[32];

    TEST_ASSERT_EQUAL_size_t(32u, portConfigStorageSize());
    TEST_ASSERT_EQUAL_size_t(32u, portConfigStorageBlob(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_size_t(0u, portConfigStorageBlob(blob, 31u));
}

static void test_multiple_msp_ports_are_allowed(void)
{
    portConfig_t cfg;
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 8u, 0u, 0u, 0u };

    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_MSP, slots, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_MSP, slots, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[1].baud);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[2].baud);
}

static void test_two_serial_rx_ports_are_allowed(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_UINT8(0u, cfg.serialRxUart);
}

static void test_two_serial_rx_ports_accept_a_different_provider(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_CRSF, NULL));
    TEST_ASSERT_TRUE(paramSet("serialrx_provider_rx2", PORT_PROVIDER_SBUS,
                              NULL));
    TEST_ASSERT_TRUE(paramSet("receiver2_type", 1, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[1].function);
}

static void test_config_without_receiver_is_valid_and_persists(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("receiver_type", 0, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(0u, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)PORT_CONFIG_PORT_COUNT, cfg.serialRxUart);

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)PORT_CONFIG_PORT_COUNT, cfg.serialRxUart);
}

static void test_serial_receiver_without_port_is_accepted(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("receiver_type", 1, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(0u, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)PORT_CONFIG_PORT_COUNT, cfg.serialRxUart);
    TEST_ASSERT_FALSE(cfg.serialRxInvert);

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)PORT_CONFIG_PORT_COUNT, cfg.serialRxUart);
}

static void test_rx_port_can_be_assigned_after_removal(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("receiver_type", 1, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(0u, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(0u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_UINT8(0u, cfg.serialRxUart);
}

static void writeSerialEntry(uint8_t *entry, uint8_t identifier,
                             uint32_t mask)
{
    memset(entry, 0, 9u);
    entry[0] = identifier;
    entry[1] = (uint8_t)(mask & 0xFFu);
    entry[2] = (uint8_t)((mask >> 8) & 0xFFu);
    entry[3] = (uint8_t)((mask >> 16) & 0xFFu);
    entry[4] = (uint8_t)((mask >> 24) & 0xFFu);
    entry[5] = 8u;
}

bool mspFcSaveConfig(void)
{
    return storageSave();
}

static void test_serial_config_write_requires_sbus_provider_for_rx_sbus_share(void)
{
    static const portProvider_t rejected[] = {
        PORT_PROVIDER_CRSF,
        PORT_PROVIDER_IBUS,
        PORT_PROVIDER_JETIEXBUS,
    };
    uint8_t entry[9];
    uint8_t reply[256];
    int replyLen = -1;
    serialConfig_t before;
    serialConfig_t stored;
    portConfig_t cfg;
    char err[96] = "";
    uint32_t mask =
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL;
    int row = serialPortToRow(1u);

    writeSerialEntry(entry, SERIAL_IDENTIFIER_USART2, mask);
    for (size_t i = 0; i < sizeof(rejected) / sizeof(rejected[0]); ++i) {
        TEST_ASSERT_TRUE(paramSet("serialrx_provider", rejected[i], NULL));
        TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
        replyLen = -1;
        TEST_ASSERT_FALSE(handleSerialRequest(
            MSP2_COMMON_SET_SERIAL_CONFIG, entry, (uint16_t)sizeof(entry),
            reply, (int)sizeof(reply), &replyLen));
        TEST_ASSERT_EQUAL_INT(0, replyLen);
        TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
        TEST_ASSERT_EQUAL_MEMORY(&before, &stored, sizeof(before));
    }

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_SBUS, NULL));
    replyLen = -1;
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                         (uint16_t)sizeof(entry), reply,
                                         (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
    TEST_ASSERT_EQUAL_UINT32(mask, stored.portConfigs[row].functionMask);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_SBUS, cfg.ports[1].provider);
    TEST_ASSERT_EQUAL_UINT32(100000u, cfg.ports[1].baud);
    TEST_ASSERT_TRUE(cfg.ports[1].rxInvert);
    TEST_ASSERT_TRUE(cfg.ports[1].txInvert);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_FULL_DUPLEX, cfg.ports[1].commMode);

    replyLen = -1;
    TEST_ASSERT_TRUE(handleSerialRequest(250u, NULL, 0, reply,
                                         (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
    TEST_ASSERT_EQUAL_UINT32(mask, stored.portConfigs[row].functionMask);
}

static void test_serial_config_write_accepts_two_rx_ports(void)
{
    uint8_t payload[2u * 9u];
    uint8_t reply[256];
    int replyLen = -1;
    portConfig_t cfg;
    char err[96] = "";

    writeSerialEntry(&payload[0], 0u, SERIAL_FUNCTION_RX_SERIAL);
    writeSerialEntry(&payload[9], 1u, SERIAL_FUNCTION_RX_SERIAL);
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG,
                                         payload, (uint16_t)sizeof(payload),
                                         reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[1].function);
}

static void test_serial_config_write_accepts_duplicate_msp_ports(void)
{
    uint8_t payload[2u * 9u];
    uint8_t reply[256];
    int replyLen = -1;
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("receiver_type", 0, NULL));
    writeSerialEntry(&payload[0], 0u, SERIAL_FUNCTION_MSP);
    writeSerialEntry(&payload[9], 1u, SERIAL_FUNCTION_MSP);
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG,
                                         payload, (uint16_t)sizeof(payload),
                                         reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[1].function);
}

static void test_duplicate_gnss_and_esc_are_still_rejected(void)
{
    char err[96] = "";

#if defined(CONFIG_TARGET_FC_C6_NOGYRO) && CONFIG_TARGET_FC_C6_NOGYRO
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
#endif
    TEST_ASSERT_FALSE(portConfigApplyPort(2u, SERIAL_FUNCTION_GPS, NULL, err,
                                          sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "Duplicate"));

    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_ESCSERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_FALSE(portConfigApplyPort(2u, SERIAL_FUNCTION_ESCSERIAL, NULL,
                                          err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "Duplicate"));
}

static void test_cli_serial_accepts_sbus_output(void)
{
    serialConfig_t stored;
    portConfig_t cfg;
    char err[96] = "";

    enterCli();
    fcConsoleStubClearCapture();

    feedText("serial 2 0x400000\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial 2 0x400000\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_SERVO_SERIAL,
                             stored.portConfigs[SERIAL_ROW_LP_UART]
                                 .functionMask);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SBUS_OUTPUT, cfg.ports[2].function);
}

static void test_cli_serial_accepts_rx_plus_sbus_output(void)
{
    serialConfig_t stored;
    portConfig_t cfg;
    char err[96] = "";
    uint32_t mask =
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL;

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_SBUS, NULL));
    enterCli();
    fcConsoleStubClearCapture();

    feedText("serial 0 0x400040\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial 0 0x400040\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&stored));
    TEST_ASSERT_EQUAL_UINT32(mask,
                             stored.portConfigs[SERIAL_ROW_UART0].functionMask);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_SBUS, cfg.ports[0].provider);
    TEST_ASSERT_EQUAL_UINT32(100000u, cfg.ports[0].baud);
    TEST_ASSERT_TRUE(cfg.ports[0].rxInvert);
    TEST_ASSERT_TRUE(cfg.ports[0].txInvert);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_FULL_DUPLEX, cfg.ports[0].commMode);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults);
    RUN_TEST(test_runtime_apply_hook_runs_once_on_commit);
    RUN_TEST(test_parameter_defaults);
    RUN_TEST(test_baud_table_is_inav);
    RUN_TEST(test_mask_map);
    RUN_TEST(test_apply_port_updates_mirrors);
    RUN_TEST(test_apply_duplicate_rejected_atomically);
    RUN_TEST(test_lp_port_is_runtime_configurable);
    RUN_TEST(test_lp_port_accepts_runtime_functions);
    RUN_TEST(test_invalid_baud_index_rejected_atomically);
    RUN_TEST(test_unknown_and_disallowed_masks_rejected);
    RUN_TEST(test_wire_only_functions_are_stored_and_inert);
    RUN_TEST(test_wire_only_function_has_no_consumer);
    RUN_TEST(test_supported_shares_keep_their_consumer);
    RUN_TEST(test_msp_port_count_rule);
    RUN_TEST(test_escserial_selects_esc_sensor);
    RUN_TEST(test_telemetry_ibus_alone_selects_standalone_port);
    RUN_TEST(test_unused_1_selects_ibus_master);
    RUN_TEST(test_describe_uses_rates);
    RUN_TEST(test_storage_round_trip);
    RUN_TEST(test_storage_v12_blob_is_discarded);
    RUN_TEST(test_cli_serial_output);
    RUN_TEST(test_cli_serial_set_and_save);
    RUN_TEST(test_cli_serial_accepts_wire_only_function);
    RUN_TEST(test_cli_serial_accepts_accessory_mask);
    RUN_TEST(test_cli_serial_rejects_invalid_input);
    RUN_TEST(test_cli_serial_set_is_read_only);
    RUN_TEST(test_serial_config_payload_matches_expected);
    RUN_TEST(test_serial_config_write_round_trip);
    RUN_TEST(test_serial_config_write_rolls_back_incoherent_table);
    RUN_TEST(test_battery_param_groups);
    RUN_TEST(test_bridge_roles_from_resolution);
    RUN_TEST(test_uart_runtime_view);
    RUN_TEST(test_lp_uart_tx_capability_and_default_request);
    RUN_TEST(test_port_map_has_four_ports);
    RUN_TEST(test_row_identifier_mapping);
    RUN_TEST(test_vcp_row_is_fixed);
    RUN_TEST(test_sbus_frame_is_8e2);
    RUN_TEST(test_storage_block_size);
    RUN_TEST(test_multiple_msp_ports_are_allowed);
    RUN_TEST(test_two_serial_rx_ports_are_allowed);
    RUN_TEST(test_two_serial_rx_ports_accept_a_different_provider);
    RUN_TEST(test_config_without_receiver_is_valid_and_persists);
    RUN_TEST(test_serial_receiver_without_port_is_accepted);
    RUN_TEST(test_rx_port_can_be_assigned_after_removal);
    RUN_TEST(test_serial_config_write_requires_sbus_provider_for_rx_sbus_share);
    RUN_TEST(test_serial_config_write_accepts_two_rx_ports);
    RUN_TEST(test_serial_config_write_accepts_duplicate_msp_ports);
    RUN_TEST(test_duplicate_gnss_and_esc_are_still_rejected);
    RUN_TEST(test_cli_serial_accepts_sbus_output);
    RUN_TEST(test_sbus_output_config_resolution);
    RUN_TEST(test_rx_plus_sbus_output_rejects_non_sbus_provider);
    RUN_TEST(test_rx_plus_sbus_comm_mode_requires_sbus_provider);
    RUN_TEST(test_rx_plus_sbus_output_same_uart_with_sbus_provider);
    RUN_TEST(test_cli_serial_accepts_rx_plus_sbus_output);
    RUN_TEST(test_ibus_rx_is_half_duplex);
    RUN_TEST(test_ibus_rx_without_telemetry_is_simplex_rx);
    RUN_TEST(test_lp_uart_half_duplex_is_accepted);
    RUN_TEST(test_sbus_rx_is_simplex_rx);
    RUN_TEST(test_crsf_rx_is_full_duplex);
    RUN_TEST(test_provider_table_names_and_order);
    RUN_TEST(test_jetiexbus_rx_is_half_duplex_125000);
    RUN_TEST(test_shared_bus_open_drain_predicate);
    return UNITY_END();
}
