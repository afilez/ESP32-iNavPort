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
#include "param.h"
#include "param_defaults.h"
#include "pg_registry.h"
#include "storage.h"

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

#if defined(CONFIG_TARGET_ESP32C6_4UART) && CONFIG_TARGET_ESP32C6_4UART
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_SBUS, SERIAL_FUNCTION_RX_SERIAL, 100000 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_MSP, 115200 } },
    PORT_PROVIDER_SBUS, 0
};
#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM) && CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_IBUS, SERIAL_FUNCTION_RX_SERIAL, 115200 },
      { PORT_FUNCTION_IBUS_ESC, PORT_PROVIDER_IBUS, SERIAL_FUNCTION_ESCSERIAL, 115200 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_MSP, 115200 } },
    PORT_PROVIDER_IBUS, 0
};
#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM) && CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_RX_SERIAL, 420000 },
      { PORT_FUNCTION_IBUS_ESC, PORT_PROVIDER_IBUS, SERIAL_FUNCTION_ESCSERIAL, 115200 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_MSP, 115200 } },
    PORT_PROVIDER_CRSF, 0
};
#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_CRSF2_PWM) && CONFIG_TARGET_ESP32C6_LP_MSP_CRSF2_PWM
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_RX_SERIAL, 420000 },
      { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_RX_SERIAL, 420000 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_MSP, 115200 } },
    PORT_PROVIDER_CRSF, 0
};
#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS) && CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_IBUS, SERIAL_FUNCTION_RX_SERIAL, 115200 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_MSP, 115200 } },
    PORT_PROVIDER_IBUS, 0
};
#elif defined(CONFIG_TARGET_FC_GY87) && CONFIG_TARGET_FC_GY87
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_RX_SERIAL, 420000 },
      { PORT_FUNCTION_GNSS, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_GPS, 9600 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0, 0 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, SERIAL_FUNCTION_MSP, 115200 } },
    PORT_PROVIDER_CRSF, 0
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

static void test_defaults(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("", err);
    assertDefaultsMatchExpected(&cfg);
}

static void test_parameter_defaults(void)
{
    TEST_ASSERT_EQUAL_INT32(g_paramDefaultCount, paramCount());
    assertParamValue("serial_port_0_function", s_expected.ports[0].function);
    assertParamValue("serial_port_1_function", s_expected.ports[1].function);
    assertParamValue("serial_port_2_function", s_expected.ports[2].function);
    assertParamValue("serial_port_0_baud", (int32_t)s_expected.ports[0].baud);
    assertParamValue("serial_port_1_baud", (int32_t)s_expected.ports[1].baud);
    assertParamValue("serial_port_2_baud", (int32_t)s_expected.ports[2].baud);
    assertParamValue("serialrx_provider", s_expected.serialRxProvider);
    assertParamValue("serialrx_uart", s_expected.serialRxUart);
    TEST_ASSERT_NULL(findParam("serial_port_3_function"));
    TEST_ASSERT_NULL(findParam("serial_port_3_baud"));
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
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_TELEMETRY_IBUS, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_IBUS_ESC, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(SERIAL_FUNCTION_ESCSERIAL, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_IBUS_ESC, fn);
    TEST_ASSERT_TRUE(portFunctionFromMask(
        SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_TELEMETRY_IBUS, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, fn);
    TEST_ASSERT_FALSE(portFunctionFromMask(1u << 30, &fn));
    TEST_ASSERT_FALSE(portFunctionFromMask(
        SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_GPS, &fn));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             portFunctionMask(PORT_FUNCTION_SERIAL_RX));
}

static void test_apply_port_updates_mirrors(void)
{
    serialConfig_t before;
    serialConfig_t after;
    portConfig_t cfg;
    char err[96] = "";
    uint8_t slots[SERIAL_BAUD_SLOT_COUNT] = { 8u, 0u, 0u, 0u };

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&before));
    TEST_ASSERT_TRUE(portConfigApplyPort(2, SERIAL_FUNCTION_MSP, slots, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             after.portConfigs[2].functionMask);
    TEST_ASSERT_EQUAL_UINT8(8u, after.portConfigs[2].baudIndex[0]);
    TEST_ASSERT_EQUAL_UINT32(before.portConfigs[1].functionMask,
                             after.portConfigs[1].functionMask);

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[2].baud);
    assertParamValue("serial_port_2_function", PORT_FUNCTION_MSP);
    assertParamValue("serial_port_2_baud", 115200);
    (void)before;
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

static void test_lp_port_is_immutable(void)
{
    char err[96] = "";

    TEST_ASSERT_FALSE(portConfigApplyPort(3, SERIAL_FUNCTION_MSP, NULL, err,
                                          sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "fixed"));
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

static void test_unknown_and_multi_primary_masks_rejected(void)
{
    char err[96] = "";

    TEST_ASSERT_FALSE(portConfigApplyPort(2, 1u << 30, NULL, err,
                                          sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "mask"));

    TEST_ASSERT_FALSE(portConfigApplyPort(
        2, SERIAL_FUNCTION_MSP | SERIAL_FUNCTION_GPS, NULL, err,
        sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "mask"));

    TEST_ASSERT_FALSE(portConfigApplyPort(
        2, SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS, NULL,
        err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "share"));
}

static void test_escs_erial_uses_ibus_provider(void)
{
    portConfig_t cfg;
    char err[96] = "";
    uint8_t port = PORT_CONFIG_RUNTIME_PORT_COUNT;

    for (uint8_t i = 0; i < PORT_CONFIG_RUNTIME_PORT_COUNT; ++i) {
        if (s_expected.ports[i].function == PORT_FUNCTION_IBUS_ESC) {
            port = i;
            break;
        }
    }
    if (port == PORT_CONFIG_RUNTIME_PORT_COUNT) {
        port = 2u;
    }

    TEST_ASSERT_TRUE(portConfigApplyPort(port, SERIAL_FUNCTION_ESCSERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_IBUS_ESC, cfg.ports[port].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_IBUS, cfg.ports[port].provider);
    TEST_ASSERT_EQUAL_UINT32(115200u, cfg.ports[port].baud);
}

static void test_describe_uses_rates(void)
{
    portConfig_t cfg;
    char err[96] = "";
    char line[96];
    char expected[96];

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    snprintf(expected, sizeof(expected), "0 0x%lx 0 0 0 0",
             (unsigned long)s_expected.ports[0].mask);
    TEST_ASSERT_TRUE(portConfigDescribe(&cfg, 0, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING(expected, line);

    TEST_ASSERT_TRUE(portConfigDescribe(&cfg, 3, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("3 0x1 115200 0 0 0", line);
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

static void test_storage_v12_migration(void)
{
    uint8_t blob[8192];
    uint8_t v12[8192];
    size_t length = 0;
    size_t v12Length;
    int32_t applied = 0;
    serialConfig_t resolved;
    portFunction_t fn = PORT_FUNCTION_NONE;

    TEST_ASSERT_TRUE(paramSet("serial_port_1_function", PORT_FUNCTION_GNSS,
                              &applied));
    TEST_ASSERT_TRUE(paramSet("serial_port_1_baud", 9600, &applied));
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
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&resolved));
    TEST_ASSERT_TRUE(portFunctionFromMask(
        resolved.portConfigs[1].functionMask, &fn));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_GNSS, fn);
    TEST_ASSERT_EQUAL_UINT8(serialBaudIndex(9600),
                            resolved.portConfigs[1]
                                .baudIndex[SERIAL_BAUD_SLOT_GPS]);
}

static void appendExpectedSerialRows(void)
{
    char line[96];

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        uint32_t msp = 0;
        uint32_t gps = 0;
        uint32_t telemetry = 0;
        uint32_t peripheral = 0;
        const expectedPort_t *e = &s_expected.ports[port];

        switch (e->function) {
        case PORT_FUNCTION_MSP:
            msp = e->baud;
            break;
        case PORT_FUNCTION_GNSS:
            gps = e->baud;
            break;
        case PORT_FUNCTION_IBUS_ESC:
            peripheral = e->baud;
            break;
        default:
            break;
        }
        snprintf(line, sizeof(line), "serial %u 0x%lx %lu %lu %lu %lu\r\n",
                 (unsigned)port, (unsigned long)e->mask,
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

    feedText("serial 2 0x1 115200 0 0 0\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial 2 0x1 115200 0 0 0\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    assertParamValue("serial_port_2_function", PORT_FUNCTION_MSP);
    assertParamValue("serial_port_2_baud", 115200);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[2].function);

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    assertParamValue("serial_port_2_function", PORT_FUNCTION_MSP);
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
        { "serial 3 0x1\r\n", "### ERROR: Port 3 is fixed by the TARGET\r\n" },
        { "serial 0 BOGUS\r\n", "### ERROR: Invalid/unknown mask\r\n" },
        { "serial 0 0x40000000\r\n", "### ERROR: Invalid/unknown mask\r\n" },
        { "serial 0 0x41\r\n",
          "### ERROR: Invalid mask: multiple primary functions\r\n" },
        { "serial 0 0x40000500\r\n", "### ERROR: Invalid/unknown mask\r\n" },
        { "serial 0 0x40 12345\r\n", "### ERROR: Baud 12345 not in table\r\n" },
        { "serial 0\r\n", "### ERROR: Parse error\r\n" },
        { "serial 0 0x40 0 0 0 0 extra\r\n", "### ERROR: Parse error\r\n" },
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
    case PORT_FUNCTION_IBUS_ESC:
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
    uint8_t expected[PORT_CONFIG_PORT_COUNT * 9];
    uint8_t reply[256];
    int replyLen = -1;

    memset(expected, 0, sizeof(expected));
    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        uint8_t *entry = &expected[port * 9];
        uint32_t mask = expectedSerialMask(s_expected.ports[port].function);
        int slot = expectedSerialBaudSlot(s_expected.ports[port].function);

        entry[0] = port;
        entry[1] = (uint8_t)(mask & 0xFFu);
        entry[2] = (uint8_t)((mask >> 8) & 0xFFu);
        entry[3] = (uint8_t)((mask >> 16) & 0xFFu);
        entry[4] = (uint8_t)((mask >> 24) & 0xFFu);
        if (slot >= 0) {
            entry[5 + slot] =
                serialBaudIndex(s_expected.ports[port].baud);
        }
    }

    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SERIAL_CONFIG, NULL, 0,
                                         reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, sizeof(expected));
}

static void test_serial_config_write_round_trip(void)
{
    uint8_t entry[9];
    uint8_t reply[256];
    int replyLen = -1;
    serialConfig_t resolved;
    int32_t value = 0;

    memset(entry, 0, sizeof(entry));
    entry[0] = 2;
    entry[1] = (uint8_t)(SERIAL_FUNCTION_MSP & 0xFFu);
    entry[5] = 8;
    entry[6] = 4;
    entry[7] = 7;
    entry[8] = 8;
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                         9, reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(paramGet("serial_port_2_function", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_MSP, value);
    TEST_ASSERT_TRUE(paramGet("serial_port_2_baud", &value));
    TEST_ASSERT_EQUAL_INT32(115200, value);

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&resolved));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             resolved.portConfigs[2].functionMask);
    TEST_ASSERT_EQUAL_UINT8(8u, resolved.portConfigs[2].baudIndex[0]);
    TEST_ASSERT_EQUAL_UINT8(4u, resolved.portConfigs[2].baudIndex[1]);
    TEST_ASSERT_EQUAL_UINT8(7u, resolved.portConfigs[2].baudIndex[2]);
    TEST_ASSERT_EQUAL_UINT8(8u, resolved.portConfigs[2].baudIndex[3]);

    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SERIAL_CONFIG, NULL, 0,
                                         reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(PORT_CONFIG_PORT_COUNT * 9, replyLen);
    TEST_ASSERT_EQUAL_HEX8(2, reply[18]);
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[19]);
    TEST_ASSERT_EQUAL_HEX8(8, reply[23]);
    TEST_ASSERT_EQUAL_HEX8(4, reply[24]);
}

static void test_serial_config_write_rolls_back_incoherent_table(void)
{
    static const char *const names[PORT_CONFIG_RUNTIME_PORT_COUNT] = {
        "serial_port_0_function",
        "serial_port_1_function",
        "serial_port_2_function",
    };
    uint8_t payload[PORT_CONFIG_RUNTIME_PORT_COUNT * 9];
    uint8_t reply[256];
    int replyLen = -1;
    int32_t functionsBefore[PORT_CONFIG_RUNTIME_PORT_COUNT];
    int32_t functionsAfter[PORT_CONFIG_RUNTIME_PORT_COUNT];

    memset(payload, 0, sizeof(payload));
    for (uint8_t port = 0; port < PORT_CONFIG_RUNTIME_PORT_COUNT; ++port) {
        payload[port * 9] = port;
        TEST_ASSERT_TRUE(paramGet(names[port], &functionsBefore[port]));
    }
    payload[0 * 9 + 1] = (uint8_t)(SERIAL_FUNCTION_GPS & 0xFFu);
    payload[1 * 9 + 1] = (uint8_t)(SERIAL_FUNCTION_GPS & 0xFFu);

    TEST_ASSERT_FALSE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, payload,
                                          sizeof(payload), reply,
                                          (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    for (uint8_t port = 0; port < PORT_CONFIG_RUNTIME_PORT_COUNT; ++port) {
        TEST_ASSERT_TRUE(paramGet(names[port], &functionsAfter[port]));
        TEST_ASSERT_EQUAL_INT32(functionsBefore[port], functionsAfter[port]);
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
    TEST_ASSERT_TRUE(fcBridgeFindRolePort(&cfg, FC_BRIDGE_ROLE_SENSOR, &port));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[port].function);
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
    cfg.ports[2].function = PORT_FUNCTION_GNSS;
    cfg.ports[2].baud = 0;
    cfg.ports[3].function = PORT_FUNCTION_MSP;
    cfg.ports[3].rxInvert = true;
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

static void test_port_map_has_four_ports(void)
{
    TEST_ASSERT_EQUAL_UINT32(4u, (uint32_t)PORT_CONFIG_PORT_COUNT);
    TEST_ASSERT_EQUAL_UINT32(4u, (uint32_t)UART_PORT_COUNT);
    TEST_ASSERT_EQUAL_UINT32(3u, (uint32_t)PORT_CONFIG_RUNTIME_PORT_COUNT);
    TEST_ASSERT_EQUAL_UINT32(3u, (uint32_t)UART_PORT_LP);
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

#if defined(CONFIG_TARGET_ESP32C6_4UART) && CONFIG_TARGET_ESP32C6_4UART
static void test_4uart_target_binding(void)
{
    static const int8_t pwmPins[TARGET_PWM_CHANNELS] = TARGET_PWM_PINS;
    serialConfig_t cfg;
    portConfig_t resolved;
    char err[96] = "";

    TEST_ASSERT_EQUAL_STRING("ESP32C6_4UART", TARGET_NAME);
    TEST_ASSERT_EQUAL_INT(2, TARGET_MAX_RC_COUNT);
    /* C6 has no third HP UART; port 2 must stay disabled so the LP MSP path
     * on port 3 remains usable. */
    TEST_ASSERT_EQUAL_INT(0, TARGET_PORT2_ENABLE);
    TEST_ASSERT_EQUAL_INT(16, TARGET_PORT0_TX);
    TEST_ASSERT_EQUAL_INT(17, TARGET_PORT0_RX);
    TEST_ASSERT_EQUAL_INT(0, TARGET_PORT1_TX);
    TEST_ASSERT_EQUAL_INT(1, TARGET_PORT1_RX);
    TEST_ASSERT_EQUAL_INT(2, TARGET_PORT2_TX);
    TEST_ASSERT_EQUAL_INT(3, TARGET_PORT2_RX);
    TEST_ASSERT_EQUAL_INT(4, TARGET_LP_UART_RX);
    TEST_ASSERT_EQUAL_INT(-1, TARGET_LP_UART_TX);
    TEST_ASSERT_EQUAL_INT(6, TARGET_I2C_SDA);
    TEST_ASSERT_EQUAL_INT(7, TARGET_I2C_SCL);
    TEST_ASSERT_EQUAL_UINT32(400000u, TARGET_I2C_HZ);
    TEST_ASSERT_EQUAL_INT(6, TARGET_PWM_CHANNELS);
    TEST_ASSERT_EQUAL_INT(6, (int)(sizeof(pwmPins) / sizeof(pwmPins[0])));
    TEST_ASSERT_EQUAL_INT(5, pwmPins[0]);
    TEST_ASSERT_EQUAL_INT(9, pwmPins[1]);
    TEST_ASSERT_EQUAL_INT(14, pwmPins[2]);
    TEST_ASSERT_EQUAL_INT(18, pwmPins[3]);
    TEST_ASSERT_EQUAL_INT(19, pwmPins[4]);
    TEST_ASSERT_EQUAL_INT(20, pwmPins[5]);

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             cfg.portConfigs[0].functionMask);
    for (uint8_t slot = 0; slot < SERIAL_BAUD_SLOT_COUNT; ++slot) {
        TEST_ASSERT_EQUAL_UINT8(PORT_CONFIG_BAUD_AUTO,
                                cfg.portConfigs[0].baudIndex[slot]);
        TEST_ASSERT_EQUAL_UINT8(PORT_CONFIG_BAUD_AUTO,
                                cfg.portConfigs[1].baudIndex[slot]);
        TEST_ASSERT_EQUAL_UINT8(PORT_CONFIG_BAUD_AUTO,
                                cfg.portConfigs[2].baudIndex[slot]);
    }
    TEST_ASSERT_EQUAL_UINT32(0u, cfg.portConfigs[1].functionMask);
    TEST_ASSERT_EQUAL_UINT32(0u, cfg.portConfigs[2].functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             cfg.portConfigs[3].functionMask);
    TEST_ASSERT_EQUAL_UINT8(serialBaudIndex(115200u),
                            cfg.portConfigs[3].baudIndex[SERIAL_BAUD_SLOT_MSP]);
    for (uint8_t slot = 1; slot < SERIAL_BAUD_SLOT_COUNT; ++slot) {
        TEST_ASSERT_EQUAL_UINT8(PORT_CONFIG_BAUD_AUTO,
                                cfg.portConfigs[3].baudIndex[slot]);
    }

    TEST_ASSERT_TRUE(portConfigResolve(&resolved, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_SBUS, resolved.serialRxProvider);
    TEST_ASSERT_EQUAL_UINT8(0u, resolved.serialRxUart);
    TEST_ASSERT_TRUE(resolved.serialRxInvert);
}
#endif

#if defined(CONFIG_TARGET_ESP32C6_4UART) && CONFIG_TARGET_ESP32C6_4UART
static bool poolHasPin(const int8_t *pins, uint8_t count, int8_t pin)
{
    for (uint8_t i = 0; i < count; ++i) {
        if (pins[i] == pin) {
            return true;
        }
    }
    return false;
}

static void test_pin_resource_pool_progression(void)
{
    static const int8_t baseline[6] = {5, 9, 14, 18, 19, 20};
    int8_t pool[16];
    pinResourceUsage_t usage = {
        .uartFunctionMask = {SERIAL_FUNCTION_RX_SERIAL,
                             SERIAL_FUNCTION_MSP,
                             SERIAL_FUNCTION_GPS,
                             SERIAL_FUNCTION_MSP},
        .i2cBound = true,
        .ledStripEnabled = true,
        .statusLedEnabled = true,
        .beeperEnabled = false,
        .beeperPin = 255,
    };
    size_t tableCount = 0;
    uint8_t count;

    TEST_ASSERT_NOT_NULL(targetPinResources(&tableCount));
    TEST_ASSERT_EQUAL_UINT32(13u, (uint32_t)tableCount);

    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(6, count);
    for (uint8_t i = 0; i < 6; ++i) {
        TEST_ASSERT_EQUAL_INT8(baseline[i], pool[i]);
    }

    usage.ledStripEnabled = false;
    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(7, count);
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 8));
    TEST_ASSERT_FALSE(poolHasPin(pool, count, 6));

    usage.i2cBound = false;
    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(9, count);
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 6));
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 7));
    TEST_ASSERT_FALSE(poolHasPin(pool, count, 0));

    usage.uartFunctionMask[2] = 0;
    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(11, count);
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 2));
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 3));
    TEST_ASSERT_FALSE(poolHasPin(pool, count, 0));

    usage.uartFunctionMask[1] = 0;
    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(13, count);
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 0));
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 1));
    TEST_ASSERT_FALSE(poolHasPin(pool, count, 16));

    usage.uartFunctionMask[0] = 0;
    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(15, count);
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 16));
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 17));

    /* The PWM peripheral caps the pool; the lowest-priority pins stay out. */
    usage.ledStripEnabled = true;
    count = pinResourcePwmPins(&usage, pool, PIN_RESOURCE_MAX_OUTPUTS);
    TEST_ASSERT_EQUAL_UINT8(PIN_RESOURCE_MAX_OUTPUTS, count);

    /* With every UART bound there is headroom, so the indicator LED pin
     * appears only while feature_status_led is off. */
    usage = (pinResourceUsage_t){
        .uartFunctionMask = {SERIAL_FUNCTION_RX_SERIAL, SERIAL_FUNCTION_MSP,
                             SERIAL_FUNCTION_GPS, SERIAL_FUNCTION_MSP},
        .i2cBound = true,
        .ledStripEnabled = true,
        .statusLedEnabled = true,
        .beeperEnabled = false,
        .beeperPin = 255,
    };
    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(6, count);
    TEST_ASSERT_FALSE(poolHasPin(pool, count, 15));

    usage.statusLedEnabled = false;
    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(7, count);
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 15));

    usage.statusLedEnabled = true;
    usage.beeperEnabled = true;
    usage.beeperPin = 5;
    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(5, count);
    TEST_ASSERT_FALSE(poolHasPin(pool, count, 5));
}

static void test_pin_resource_beeper_and_led_availability(void)
{
    pinResourceUsage_t usage = {
        .uartFunctionMask = {SERIAL_FUNCTION_RX_SERIAL, 0u, 0u,
                             SERIAL_FUNCTION_MSP},
        .i2cBound = false,
        .ledStripEnabled = true,
        .statusLedEnabled = true,
        .beeperEnabled = false,
        .beeperPin = 255,
    };

    TEST_ASSERT_FALSE(pinResourcePinAvailable(&usage, 255));
    TEST_ASSERT_FALSE(pinResourcePinAvailable(&usage, 16));
    TEST_ASSERT_FALSE(pinResourcePinAvailable(&usage, 15));
    TEST_ASSERT_FALSE(pinResourcePinAvailable(&usage, 8));

    usage.statusLedEnabled = false;
    TEST_ASSERT_TRUE(pinResourcePinAvailable(&usage, 15));
    TEST_ASSERT_TRUE(pinResourcePinAvailable(&usage, 6));
    TEST_ASSERT_TRUE(pinResourcePinAvailable(&usage, 21));

    usage.uartFunctionMask[0] = 0u;
    TEST_ASSERT_TRUE(pinResourcePinAvailable(&usage, 16));
}

static void test_pin_resource_capture_uses_live_config(void)
{
    int8_t pool[16];
    pinResourceUsage_t usage;
    uint8_t count;
    int32_t applied = 0;

    portConfigInit();
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, &applied));
    pinResourceCaptureUsage(&usage);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             usage.uartFunctionMask[0]);
    TEST_ASSERT_EQUAL_UINT32(0u, usage.uartFunctionMask[1]);
    TEST_ASSERT_EQUAL_UINT32(0u, usage.uartFunctionMask[2]);
    TEST_ASSERT_FALSE(usage.i2cBound);
    TEST_ASSERT_TRUE(usage.ledStripEnabled);
    TEST_ASSERT_TRUE(usage.statusLedEnabled);
    TEST_ASSERT_FALSE(usage.beeperEnabled);
    TEST_ASSERT_EQUAL_INT16(255, usage.beeperPin);

    /* Default binding: UART0 owns 16/17, UART1/2 and I2C return their pins,
     * the strip keeps GPIO8. */
    count = pinResourcePwmPins(&usage, pool, PIN_RESOURCE_MAX_OUTPUTS);
    TEST_ASSERT_EQUAL_UINT8(12, count);
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 0));
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 1));
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 2));
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 3));
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 6));
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 7));
    TEST_ASSERT_FALSE(poolHasPin(pool, count, 8));
    TEST_ASSERT_FALSE(poolHasPin(pool, count, 16));

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, &applied));
    pinResourceCaptureUsage(&usage);
    TEST_ASSERT_FALSE(usage.ledStripEnabled);
    count = pinResourcePwmPins(&usage, pool, sizeof(pool));
    TEST_ASSERT_EQUAL_UINT8(13, count);
    TEST_ASSERT_TRUE(poolHasPin(pool, count, 8));

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, &applied));

    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, &applied));
    pinResourceCaptureUsage(&usage);
    TEST_ASSERT_FALSE(usage.statusLedEnabled);
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, &applied));
    pinResourceCaptureUsage(&usage);
    TEST_ASSERT_TRUE(usage.statusLedEnabled);
}

/*
 * The MSP servo count is the logical MAX_SUPPORTED_SERVOS (16), decoupled from
 * the runtime PWM pool: the pin pool only decides how many outputs the mixer
 * writes, never how many servo slots MSP reports.
 */
static void test_msp_servo_count_is_logical_maximum(void)
{
    const uint8_t pool[] = { 8, 11, 0 };

    for (size_t i = 0; i < sizeof(pool) / sizeof(pool[0]); i++) {
        mixerSetUsableOutputs(pool[i]);
        TEST_ASSERT_EQUAL_UINT8(MAX_SUPPORTED_SERVOS, mspFcServoCount());
    }
}

/*
 * mixerUsableOutputs() keeps its physical meaning: the runtime pool overrides
 * the build-time declaration, 0 falls back to the declaration, and 0 declared
 * means "no usable output".  The old "fall back to nine rule slots" behaviour
 * is gone.
 */
static void test_usable_outputs_follow_runtime_pool(void)
{
    mixerSetUsableOutputs(8);
    TEST_ASSERT_EQUAL_UINT8(8, mixerUsableOutputs(5));

    mixerSetUsableOutputs(0);
    TEST_ASSERT_EQUAL_UINT8(5, mixerUsableOutputs(5));

    TEST_ASSERT_EQUAL_UINT8(0, mixerUsableOutputs(0));

    mixerSetUsableOutputs(0);
}
#endif

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults);
    RUN_TEST(test_parameter_defaults);
    RUN_TEST(test_baud_table_is_inav);
    RUN_TEST(test_mask_map);
    RUN_TEST(test_apply_port_updates_mirrors);
    RUN_TEST(test_apply_duplicate_rejected_atomically);
    RUN_TEST(test_lp_port_is_immutable);
    RUN_TEST(test_invalid_baud_index_rejected_atomically);
    RUN_TEST(test_unknown_and_multi_primary_masks_rejected);
    RUN_TEST(test_escs_erial_uses_ibus_provider);
    RUN_TEST(test_describe_uses_rates);
    RUN_TEST(test_storage_round_trip);
    RUN_TEST(test_storage_v12_migration);
    RUN_TEST(test_cli_serial_output);
    RUN_TEST(test_cli_serial_set_and_save);
    RUN_TEST(test_cli_serial_rejects_invalid_input);
    RUN_TEST(test_cli_serial_set_is_read_only);
    RUN_TEST(test_serial_config_payload_matches_expected);
    RUN_TEST(test_serial_config_write_round_trip);
    RUN_TEST(test_serial_config_write_rolls_back_incoherent_table);
    RUN_TEST(test_battery_param_groups);
    RUN_TEST(test_bridge_roles_from_resolution);
    RUN_TEST(test_uart_runtime_view);
    RUN_TEST(test_port_map_has_four_ports);
    RUN_TEST(test_sbus_frame_is_8e2);
    RUN_TEST(test_storage_block_size);
#if defined(CONFIG_TARGET_ESP32C6_4UART) && CONFIG_TARGET_ESP32C6_4UART
    RUN_TEST(test_4uart_target_binding);
    RUN_TEST(test_pin_resource_pool_progression);
    RUN_TEST(test_pin_resource_beeper_and_led_availability);
    RUN_TEST(test_pin_resource_capture_uses_live_config);
    RUN_TEST(test_msp_servo_count_is_logical_maximum);
    RUN_TEST(test_usable_outputs_follow_runtime_pool);
#endif
    return UNITY_END();
}
