/*
 * Runtime serial-port configuration tests.
 *
 * One executable is built per TARGET; the expected defaults below are
 * conditioned on the target macro so the same assertions cover every
 * supported build.  Contract: docs/fc/evidence/C5/C5-record.md.
 */
#include "unity.h"

#include "bridge/fc_bridge.h"
#include "console.h"
#include "port_config.h"
#include "uart/uart_config.h"

#include "fake_storage.h"
#include "fc_console_stub.h"
#include "hal_storage.h"
#include "param.h"
#include "storage.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    portFunction_t function;
    portProvider_t provider;
    uint32_t baud;
} expectedPort_t;

typedef struct {
    expectedPort_t ports[PORT_CONFIG_PORT_COUNT];
    portProvider_t serialRxProvider;
    uint8_t serialRxUart;
} expectedConfig_t;

#if defined(CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM) && CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_IBUS, 115200 },
      { PORT_FUNCTION_IBUS_ESC, PORT_PROVIDER_IBUS, 115200 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, 115200 } },
    PORT_PROVIDER_IBUS, 0
};
#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM) && CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_CRSF, 420000 },
      { PORT_FUNCTION_IBUS_ESC, PORT_PROVIDER_IBUS, 115200 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, 115200 } },
    PORT_PROVIDER_CRSF, 0
};
#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_CRSF2_PWM) && CONFIG_TARGET_ESP32C6_LP_MSP_CRSF2_PWM
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_CRSF, 420000 },
      { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_CRSF, 420000 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, 115200 } },
    PORT_PROVIDER_CRSF, 0
};
#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS) && CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_IBUS, 115200 },
      { PORT_FUNCTION_NONE, PORT_PROVIDER_CRSF, 0 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, 115200 } },
    PORT_PROVIDER_IBUS, 0
};
#elif defined(CONFIG_TARGET_FC_GY87) && CONFIG_TARGET_FC_GY87
static const expectedConfig_t s_expected = {
    { { PORT_FUNCTION_SERIAL_RX, PORT_PROVIDER_CRSF, 420000 },
      { PORT_FUNCTION_GNSS, PORT_PROVIDER_CRSF, 9600 },
      { PORT_FUNCTION_MSP, PORT_PROVIDER_CRSF, 115200 } },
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

static void assertDefaultsMatchExpected(const portConfig_t *cfg)
{
    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        TEST_ASSERT_EQUAL_INT(s_expected.ports[port].function,
                              cfg->ports[port].function);
        TEST_ASSERT_EQUAL_INT(s_expected.ports[port].provider,
                              cfg->ports[port].provider);
        TEST_ASSERT_EQUAL_UINT32(s_expected.ports[port].baud,
                                 cfg->ports[port].baud);
    }
    TEST_ASSERT_EQUAL_INT(s_expected.serialRxProvider, cfg->serialRxProvider);
    TEST_ASSERT_EQUAL_UINT8(s_expected.serialRxUart, cfg->serialRxUart);
}

static void assertParamValue(const char *name, int32_t expected)
{
    int32_t value = 0;

    TEST_ASSERT_NOT_NULL(findParam(name));
    TEST_ASSERT_TRUE(paramGet(name, &value));
    TEST_ASSERT_EQUAL_INT32(expected, value);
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

    memset(&cfg, 0, sizeof(cfg));
    portConfigDefaults(&cfg);
    assertDefaultsMatchExpected(&cfg);
}

static void test_parameter_defaults(void)
{
    TEST_ASSERT_EQUAL_INT32(154, paramCount());
    assertParamValue("serial_port_0_function", s_expected.ports[0].function);
    assertParamValue("serial_port_1_function", s_expected.ports[1].function);
    assertParamValue("serial_port_2_function", s_expected.ports[2].function);
    assertParamValue("serial_port_0_baud", (int32_t)s_expected.ports[0].baud);
    assertParamValue("serial_port_1_baud", (int32_t)s_expected.ports[1].baud);
    assertParamValue("serial_port_2_baud", (int32_t)s_expected.ports[2].baud);
    assertParamValue("serialrx_provider", s_expected.serialRxProvider);
    assertParamValue("serialrx_uart", s_expected.serialRxUart);
}

static void test_resolve_defaults(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("", err);
    assertDefaultsMatchExpected(&cfg);
}

static void test_resolve_baud_auto(void)
{
    portConfig_t cfg;
    char err[96] = "";
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("serial_port_0_baud", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT32(s_expected.ports[0].baud, cfg.ports[0].baud);
}

static void test_resolve_invalid_baud(void)
{
    portConfig_t cfg;
    char err[96] = "";
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("serial_port_0_baud", 1199, &applied));
    TEST_ASSERT_FALSE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "baud"));

    err[0] = '\0';
    TEST_ASSERT_TRUE(paramSet("serial_port_0_baud", 5000001, &applied));
    TEST_ASSERT_FALSE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "baud"));
}

static void test_resolve_invalid_enum(void)
{
    portConfig_t cfg;
    char err[96] = "";
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("serial_port_0_function", 99, &applied));
    TEST_ASSERT_EQUAL_INT32(99, applied);
    TEST_ASSERT_FALSE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "function"));

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(paramSet("serialrx_provider", 9, &applied));
    TEST_ASSERT_EQUAL_INT32(9, applied);
    err[0] = '\0';
    TEST_ASSERT_FALSE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "provider"));
}

static void test_resolve_duplicate_function(void)
{
    portConfig_t cfg;
    char err[96] = "";
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("serial_port_1_function", PORT_FUNCTION_GNSS, &applied));
    TEST_ASSERT_TRUE(paramSet("serial_port_2_function", PORT_FUNCTION_GNSS, &applied));
    TEST_ASSERT_FALSE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "Duplicate"));
}

static void test_resolve_uart_not_serial_rx(void)
{
    portConfig_t cfg;
    char err[96] = "";
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("serialrx_uart", 2, &applied));
    TEST_ASSERT_FALSE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "serialrx_uart"));
}

static void test_resolve_provider_mismatch(void)
{
    portConfig_t cfg;
    char err[96] = "";
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("serial_port_0_function", PORT_FUNCTION_IBUS_ESC, &applied));
    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_CRSF, &applied));
    TEST_ASSERT_FALSE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "provider"));
}

static void test_set_function_rejects_unknown(void)
{
    char err[96] = "";
    int32_t before = 0;
    int32_t after = 0;

    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &before));
    TEST_ASSERT_FALSE(portConfigSetFunction(0, (portFunction_t)99, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "function"));
    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &after));
    TEST_ASSERT_EQUAL_INT32(before, after);
}

static void test_set_function_rejects_bad_port(void)
{
    char err[96] = "";

    TEST_ASSERT_FALSE(portConfigSetFunction(3, PORT_FUNCTION_NONE, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "port"));
}

static void test_storage_round_trip(void)
{
    portConfig_t cfg;
    char err[96] = "";
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("serial_port_2_function", PORT_FUNCTION_NONE, &applied));
    TEST_ASSERT_TRUE(paramSet("serial_port_2_baud", 9600, &applied));
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_UINT32(9600, cfg.ports[2].baud);
}

static void test_storage_prefix_load_keeps_old_values(void)
{
    portConfig_t cfg;
    char err[96] = "";
    int32_t applied = 0;
    uint8_t blob[4096];
    size_t oldLength;
    size_t length = 0;
    static const int32_t oldValues[] = { 111, 222, 333, 444 };
    int read;

    TEST_ASSERT_TRUE(paramSet("att_kp", 111, &applied));
    TEST_ASSERT_TRUE(paramSet("att_ki", 222, &applied));
    TEST_ASSERT_TRUE(paramSet("att_accel_lpf", 333, &applied));
    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 444, &applied));
    TEST_ASSERT_TRUE(storageSave());

    read = halStorageRead(blob, sizeof(blob), &length);
    TEST_ASSERT_TRUE(read > 12);
    oldLength = 12u + sizeof(oldValues);
    TEST_ASSERT_TRUE(oldLength < length);
    blob[6] = (uint8_t)((sizeof(oldValues)) & 0xFFu);
    blob[7] = (uint8_t)(((sizeof(oldValues)) >> 8) & 0xFFu);
    for (size_t i = 0; i < sizeof(oldValues); ++i) {
        size_t base = 12u + i * 4u;
        uint32_t value = (uint32_t)oldValues[i];

        blob[base + 0u] = (uint8_t)(value & 0xFFu);
        blob[base + 1u] = (uint8_t)((value >> 8) & 0xFFu);
        blob[base + 2u] = (uint8_t)((value >> 16) & 0xFFu);
        blob[base + 3u] = (uint8_t)((value >> 24) & 0xFFu);
    }
    {
        uint32_t crc = 0xFFFFFFFFu;

        for (size_t i = 0; i < sizeof(oldValues); ++i) {
            crc ^= blob[12 + i];
            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
            }
        }
        crc ^= 0xFFFFFFFFu;
        blob[8] = (uint8_t)(crc & 0xFFu);
        blob[9] = (uint8_t)((crc >> 8) & 0xFFu);
        blob[10] = (uint8_t)((crc >> 16) & 0xFFu);
        blob[11] = (uint8_t)((crc >> 24) & 0xFFu);
    }
    TEST_ASSERT_TRUE(halStorageWrite(blob, oldLength));

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    assertDefaultsMatchExpected(&cfg);
    assertParamValue("att_kp", 111);
    assertParamValue("serial_port_0_function", s_expected.ports[0].function);
}

static void appendExpectedSerialRows(void)
{
    char line[64];

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        const char *name = portFunctionName(s_expected.ports[port].function);

        snprintf(line, sizeof(line), "serial %u %s %u\r\n",
                 (unsigned)port, name,
                 (unsigned)s_expected.ports[port].baud);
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

    feedText("serial 2 NONE\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial 2 NONE\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    assertParamValue("serial_port_2_function", PORT_FUNCTION_NONE);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, cfg.ports[2].function);
    TEST_ASSERT_TRUE(storageSave());

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_TRUE(storageLoad());
    assertParamValue("serial_port_2_function", PORT_FUNCTION_NONE);
}

static void test_cli_serial_rejects_invalid_input(void)
{
    int32_t before = 0;
    int32_t after = 0;

    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &before));
    enterCli();

    fcConsoleStubClearCapture();
    feedText("serial 9 MSP\r\n");
    processAll();
    expectedReset();
    expectedAppend("serial 9 MSP\r\n");
    expectedAppend("### ERROR: Invalid port ID 9\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("serial 0 BOGUS\r\n");
    processAll();
    expectedReset();
    expectedAppend("serial 0 BOGUS\r\n");
    expectedAppend("### ERROR: Invalid function BOGUS\r\n");
    expectedAppend("\r\n# ");
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &after));
    TEST_ASSERT_EQUAL_INT32(before, after);
}

static void test_uart_runtime_disabled_port(void)
{
    uartRuntimeConfig_t view;
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.ports[0].function = PORT_FUNCTION_NONE;
    cfg.ports[1].function = PORT_FUNCTION_GNSS;
    cfg.ports[2].function = PORT_FUNCTION_MSP;
    cfg.serialRxUart = 1u;

    TEST_ASSERT_TRUE(uartRuntimeConfigFromPorts(&view, &cfg));
    TEST_ASSERT_FALSE(uartRuntimePortEnabled(&view, 0, true));
    TEST_ASSERT_TRUE(uartRuntimePortEnabled(&view, 1, false));
    TEST_ASSERT_TRUE(uartRuntimePortEnabled(&view, 2, false));
}

static void test_uart_runtime_baud_override(void)
{
    uartRuntimeConfig_t view;
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.ports[0].function = PORT_FUNCTION_SERIAL_RX;
    cfg.ports[0].baud = 9600;
    cfg.ports[1].function = PORT_FUNCTION_GNSS;
    cfg.ports[1].baud = 0;
    cfg.serialRxUart = 0u;

    TEST_ASSERT_TRUE(uartRuntimeConfigFromPorts(&view, &cfg));
    TEST_ASSERT_EQUAL_UINT32(9600, uartRuntimePortBaud(&view, 0, 115200));
    TEST_ASSERT_EQUAL_UINT32(420000, uartRuntimePortBaud(&view, 1, 420000));
    TEST_ASSERT_EQUAL_UINT8(0, uartRuntimeSerialRxPort(&view));
}

static void test_uart_runtime_falls_back_on_invalid_config(void)
{
    uartRuntimeConfig_t view;
    portConfig_t cfg;
    char err[96] = "";
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("serial_port_0_baud", 1199, &applied));
    TEST_ASSERT_FALSE(portConfigResolve(&cfg, err, sizeof(err)));

    TEST_ASSERT_TRUE(uartRuntimeConfigFromPorts(&view, NULL));
    TEST_ASSERT_FALSE(view.configured);
    TEST_ASSERT_TRUE(uartRuntimePortEnabled(&view, 0, true));
    TEST_ASSERT_EQUAL_UINT32(s_expected.ports[0].baud,
                             uartRuntimePortBaud(&view, 0,
                                                 s_expected.ports[0].baud));
    TEST_ASSERT_EQUAL_UINT8(UART_PORT_NONE, uartRuntimeSerialRxPort(&view));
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

static void test_bridge_sensor_role_disabled(void)
{
    portConfig_t cfg;
    char err[96] = "";
    uint8_t port = 0xFFu;

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    cfg.ports[2].function = PORT_FUNCTION_NONE;

    TEST_ASSERT_FALSE(fcBridgeFindRolePort(&cfg, FC_BRIDGE_ROLE_SENSOR,
                                           &port));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults);
    RUN_TEST(test_parameter_defaults);
    RUN_TEST(test_resolve_defaults);
    RUN_TEST(test_resolve_baud_auto);
    RUN_TEST(test_resolve_invalid_baud);
    RUN_TEST(test_resolve_invalid_enum);
    RUN_TEST(test_resolve_duplicate_function);
    RUN_TEST(test_resolve_uart_not_serial_rx);
    RUN_TEST(test_resolve_provider_mismatch);
    RUN_TEST(test_set_function_rejects_unknown);
    RUN_TEST(test_set_function_rejects_bad_port);
    RUN_TEST(test_storage_round_trip);
    RUN_TEST(test_storage_prefix_load_keeps_old_values);
    RUN_TEST(test_cli_serial_output);
    RUN_TEST(test_cli_serial_set_and_save);
    RUN_TEST(test_cli_serial_rejects_invalid_input);
    RUN_TEST(test_uart_runtime_disabled_port);
    RUN_TEST(test_uart_runtime_baud_override);
    RUN_TEST(test_uart_runtime_falls_back_on_invalid_config);
    RUN_TEST(test_bridge_roles_from_resolution);
    RUN_TEST(test_bridge_sensor_role_disabled);
    return UNITY_END();
}
