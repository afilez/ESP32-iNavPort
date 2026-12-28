/*
 * Runtime serial-port usage table tests against the platform mock.
 */
#include "unity.h"

#include <string.h>

#include "mock_serial_platform.h"
#include "uart/serial_port.h"

void setUp(void)
{
    serialInit();
    mockSerialPlatformReset();
}

void tearDown(void)
{
}

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    return frame;
}

void test_open_close_and_reentrant_close(void)
{
    serialPortUsage_t *usage = NULL;

    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, &usage));
    TEST_ASSERT_NOT_NULL(usage);
    TEST_ASSERT_EQUAL_UINT8(0u, usage->identifier);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, usage->function);
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_EQUAL_UINT32(115200u, mockSerialPlatformBaud(0u));

    serialClose(0u);
    serialClose(0u);
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, serialFindUsage(0u)->function);
    TEST_ASSERT_EQUAL_INT(SERIAL_PORT_NONE, serialFindUsage(0u)->handle);
}

void test_failed_open_leaves_slot_empty(void)
{
    serialPortUsage_t *usage = NULL;

    mockSerialPlatformSetOpenFailure(true);
    TEST_ASSERT_FALSE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                 frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, &usage));
    TEST_ASSERT_NULL(usage);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, serialFindUsage(1u)->function);
    TEST_ASSERT_EQUAL_INT(SERIAL_PORT_NONE, serialFindUsage(1u)->handle);
}

void test_same_function_returns_existing_handle(void)
{
    serialPortUsage_t *first = NULL;
    serialPortUsage_t *second = NULL;

    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, &first));
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, &second));
    TEST_ASSERT_EQUAL_PTR(first, second);
}

void test_msp_and_ibus_master_do_not_share_a_port(void)
{
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_FALSE(serialOpen(0u, PORT_FUNCTION_IBUS_MASTER, 115200u,
                                 frame8n1(), false, false,
                                 SERIAL_COMM_HALF_DUPLEX, NULL));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, serialFindUsage(0u)->function);
}

void test_esc_sensor_opens_receive_only(void)
{
    serialPortUsage_t *usage = NULL;

    TEST_ASSERT_TRUE(serialOpen(2u, PORT_FUNCTION_ESC_SENSOR, 115200u,
                                frame8n1(), false, false, SERIAL_COMM_SIMPLEX_RX, &usage));
    TEST_ASSERT_NOT_NULL(usage);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_RX, usage->commMode);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_RX,
                          mockSerialPlatformCommMode(2u));

    serialClose(2u);
}

void test_other_pairs_are_rejected(void)
{
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_FALSE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                 false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX,
                          serialFindUsage(0u)->function);
}

void test_read_write_route_by_identifier(void)
{
    uint8_t data[4] = { 1u, 2u, 3u, 4u };
    uint8_t out[4];

    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 115200u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_EQUAL_INT(4, serialWrite(1u, data, 4));
    TEST_ASSERT_EQUAL_INT(0, serialRead(1u, out, 4, 1));
    TEST_ASSERT_EQUAL_INT(0, serialWrite(0u, data, 4));

    serialClose(1u);
    TEST_ASSERT_EQUAL_INT(0, serialWrite(1u, data, 4));
}

void test_port3_write_and_baud_frame_propagation(void)
{
    uint8_t data[4] = { 1u, 2u, 3u, 4u };
    uint8_t out[4];
    uartFrameFormat_t sbus = uartFrameFormatForProvider(PORT_PROVIDER_SBUS);
    uartFrameFormat_t frame;

    TEST_ASSERT_TRUE(serialOpen(3u, PORT_FUNCTION_GNSS, 9600u, sbus, false,
                                false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_EQUAL_UINT32(9600u, mockSerialPlatformBaud(3u));
    frame = mockSerialPlatformFrame(3u);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_DATA_BITS_8, frame.dataBits);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_PARITY_EVEN, frame.parity);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_STOP_BITS_2, frame.stopBits);

    TEST_ASSERT_EQUAL_INT(4, serialWrite(3u, data, 4));
    TEST_ASSERT_EQUAL_INT(4, mockSerialPlatformTakeTx(3u, out, 4));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(data, out, sizeof(data));

    serialClose(3u);
    TEST_ASSERT_EQUAL_INT(0, serialWrite(3u, data, 4));
}

void test_bad_identifier_is_rejected(void)
{
    TEST_ASSERT_FALSE(serialOpen(SERIAL_PORT_COUNT, PORT_FUNCTION_MSP,
                                 115200u, frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_FALSE(serialOpen(0u, PORT_FUNCTION_NONE, 115200u, frame8n1(),
                                 false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_NULL(serialFindUsage(SERIAL_PORT_COUNT));
}


static void viewInit(portConfig_t *view)
{
    memset(view, 0, sizeof(*view));
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        view->ports[i].function = PORT_FUNCTION_NONE;
        view->ports[i].provider = PORT_PROVIDER_CRSF;
    }
    view->serialRxProvider = PORT_PROVIDER_CRSF;
    view->serialRxUart = 1u;
}

static void viewSet(portConfig_t *view, uint8_t port, portFunction_t fn,
                    uint32_t baud)
{
    view->ports[port].function = fn;
    view->ports[port].provider = PORT_PROVIDER_CRSF;
    view->ports[port].baud = baud;
    view->ports[port].rxInvert = false;
    view->ports[port].txInvert = false;
    view->ports[port].invertSupported = true;
}

void test_function_lookup_returns_live_records(void)
{
    serialPortUsage_t *found;

    TEST_ASSERT_NULL(serialFindFirstByFunction(PORT_FUNCTION_MSP));
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(serialOpen(2u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));

    found = serialFindFirstByFunction(PORT_FUNCTION_MSP);
    TEST_ASSERT_EQUAL_PTR(serialFindUsage(0u), found);
    found = serialFindNextByFunction(PORT_FUNCTION_MSP, 0u);
    TEST_ASSERT_EQUAL_PTR(serialFindUsage(2u), found);
    TEST_ASSERT_NULL(serialFindNextByFunction(PORT_FUNCTION_MSP, 2u));
    TEST_ASSERT_NULL(serialFindFirstByFunction(PORT_FUNCTION_GNSS));

    serialClose(2u);
    TEST_ASSERT_NULL(serialFindNextByFunction(PORT_FUNCTION_MSP, 0u));
}

void test_apply_config_leaves_unchanged_ports_open(void)
{
    portConfig_t view;

    viewInit(&view);
    viewSet(&view, 0u, PORT_FUNCTION_MSP, 115200u);
    viewSet(&view, 1u, PORT_FUNCTION_SERIAL_RX, 420000u);
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));

    TEST_ASSERT_TRUE(serialApplyConfig(&view));
    TEST_ASSERT_EQUAL_UINT32(1u, mockSerialPlatformOpenCount(0u));
    TEST_ASSERT_EQUAL_UINT32(1u, mockSerialPlatformOpenCount(1u));
    TEST_ASSERT_EQUAL_UINT32(0u, mockSerialPlatformCloseCount(0u));
    TEST_ASSERT_EQUAL_UINT32(0u, mockSerialPlatformCloseCount(1u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
}

void test_apply_config_reopens_only_changed_port(void)
{
    portConfig_t view;

    viewInit(&view);
    viewSet(&view, 0u, PORT_FUNCTION_MSP, 115200u);
    viewSet(&view, 1u, PORT_FUNCTION_SERIAL_RX, 420000u);
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));

    viewSet(&view, 0u, PORT_FUNCTION_MSP, 57600u);
    TEST_ASSERT_TRUE(serialApplyConfig(&view));

    TEST_ASSERT_EQUAL_UINT32(1u, mockSerialPlatformCloseCount(0u));
    TEST_ASSERT_EQUAL_UINT32(2u, mockSerialPlatformOpenCount(0u));
    TEST_ASSERT_EQUAL_UINT32(57600u, mockSerialPlatformBaud(0u));
    TEST_ASSERT_EQUAL_UINT32(0u, mockSerialPlatformCloseCount(1u));
    TEST_ASSERT_EQUAL_UINT32(1u, mockSerialPlatformOpenCount(1u));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, serialFindUsage(0u)->function);
    TEST_ASSERT_EQUAL_UINT32(57600u, serialFindUsage(0u)->baud);
}

void test_apply_config_closes_unbound_port(void)
{
    portConfig_t view;

    viewInit(&view);
    viewSet(&view, 0u, PORT_FUNCTION_MSP, 115200u);
    viewSet(&view, 1u, PORT_FUNCTION_SERIAL_RX, 420000u);
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));

    viewSet(&view, 1u, PORT_FUNCTION_NONE, 0u);
    TEST_ASSERT_TRUE(serialApplyConfig(&view));

    TEST_ASSERT_EQUAL_UINT32(1u, mockSerialPlatformCloseCount(1u));
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, serialFindUsage(1u)->function);
    TEST_ASSERT_EQUAL_INT(SERIAL_PORT_NONE, serialFindUsage(1u)->handle);
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
}

void test_apply_config_failed_open_leaves_slot_empty(void)
{
    portConfig_t view;

    viewInit(&view);
    viewSet(&view, 0u, PORT_FUNCTION_MSP, 115200u);
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));

    viewSet(&view, 0u, PORT_FUNCTION_IBUS_MASTER, 115200u);
    mockSerialPlatformSetOpenFailure(true);
    TEST_ASSERT_FALSE(serialApplyConfig(&view));

    TEST_ASSERT_EQUAL_UINT32(1u, mockSerialPlatformCloseCount(0u));
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, serialFindUsage(0u)->function);
    TEST_ASSERT_EQUAL_INT(SERIAL_PORT_NONE, serialFindUsage(0u)->handle);
}

void test_apply_config_opens_new_binding(void)
{
    portConfig_t view;

    viewInit(&view);
    viewSet(&view, 2u, PORT_FUNCTION_GNSS, 9600u);

    TEST_ASSERT_TRUE(serialApplyConfig(&view));
    TEST_ASSERT_EQUAL_UINT32(1u, mockSerialPlatformOpenCount(2u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(2u));
    TEST_ASSERT_EQUAL_UINT32(9600u, mockSerialPlatformBaud(2u));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_GNSS, serialFindUsage(2u)->function);
}

void test_apply_config_skips_none_with_zero_baud(void)
{
    portConfig_t view;
    uint8_t port;

    viewInit(&view);
    TEST_ASSERT_TRUE(serialApplyConfig(&view));

    for (port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        TEST_ASSERT_EQUAL_UINT32(0u, mockSerialPlatformOpenCount(port));
        TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(port));
    }
}

void test_apply_config_leaves_rx_slot_to_rx_init(void)
{
    portConfig_t view;

    viewInit(&view);
    viewSet(&view, 0u, PORT_FUNCTION_MSP, 115200u);
    viewSet(&view, 1u, PORT_FUNCTION_SERIAL_RX, 420000u);

    TEST_ASSERT_TRUE(serialApplyConfig(&view));
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, serialFindUsage(1u)->function);

    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
}

void test_apply_config_rebinds_rx_slot_to_msp(void)
{
    portConfig_t view;

    viewInit(&view);
    viewSet(&view, 1u, PORT_FUNCTION_SERIAL_RX, 420000u);
    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX, NULL));

    viewSet(&view, 1u, PORT_FUNCTION_MSP, 115200u);
    TEST_ASSERT_TRUE(serialApplyConfig(&view));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, serialFindUsage(1u)->function);
    TEST_ASSERT_EQUAL_UINT32(115200u, mockSerialPlatformBaud(1u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
}

void test_simplex_tx_rejects_reads(void)
{
    uint8_t data[2] = { 0xA5u, 0x5Au };
    uint8_t out[2];

    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SBUS_OUTPUT, 100000u,
                                frame8n1(), false, true,
                                SERIAL_COMM_SIMPLEX_TX, NULL));
    mockSerialPlatformQueueRx(1u, data, 2);
    TEST_ASSERT_EQUAL_INT(0, serialRead(1u, out, sizeof(out), 1));
    TEST_ASSERT_EQUAL_INT(2, serialWrite(1u, data, 2));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_TX,
                          mockSerialPlatformCommMode(1u));
}

void test_simplex_rx_rejects_writes(void)
{
    uint8_t data[2] = { 0x11u, 0x22u };
    uint8_t out[2];

    TEST_ASSERT_TRUE(serialOpen(2u, PORT_FUNCTION_ESC_SENSOR, 115200u,
                                frame8n1(), false, false,
                                SERIAL_COMM_SIMPLEX_RX, NULL));
    mockSerialPlatformQueueRx(2u, data, 2);
    TEST_ASSERT_EQUAL_INT(2, serialRead(2u, out, sizeof(out), 1));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(data, out, sizeof(data));
    TEST_ASSERT_EQUAL_INT(0, serialWrite(2u, data, 2));
}

void test_half_duplex_allows_both_directions(void)
{
    uint8_t data[2] = { 0x33u, 0x44u };
    uint8_t out[2];

    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_IBUS_MASTER, 115200u,
                                frame8n1(), false, false,
                                SERIAL_COMM_HALF_DUPLEX, NULL));
    TEST_ASSERT_EQUAL_INT(2, serialWrite(0u, data, 2));
    mockSerialPlatformQueueRx(0u, data, 2);
    TEST_ASSERT_EQUAL_INT(2, serialRead(0u, out, sizeof(out), 1));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(data, out, sizeof(data));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX,
                          mockSerialPlatformCommMode(0u));
}

void test_queries_unopened_and_unknown_return_zero_false(void)
{
    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(0u));
    TEST_ASSERT_FALSE(serialTxIdle(0u));
    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(SERIAL_PORT_COUNT));
    TEST_ASSERT_FALSE(serialTxIdle(SERIAL_PORT_COUNT));
    TEST_ASSERT_EQUAL_UINT32(0u, serialPlatformRxPending(0u, 0));
    TEST_ASSERT_FALSE(serialPlatformTxIdle(0u, 0));

    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 115200u,
                                frame8n1(), false, false,
                                SERIAL_COMM_HALF_DUPLEX, NULL));
    serialClose(1u);
    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(1u));
    TEST_ASSERT_FALSE(serialTxIdle(1u));
}

void test_rx_pending_tracks_queue_and_reads(void)
{
    uint8_t in[3] = { 0x10u, 0x20u, 0x30u };
    uint8_t out[2];

    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 115200u,
                                frame8n1(), false, false,
                                SERIAL_COMM_HALF_DUPLEX, NULL));
    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(1u));

    mockSerialPlatformQueueRx(1u, in, (int)sizeof(in));
    TEST_ASSERT_EQUAL_UINT32(3u, serialRxPending(1u));
    TEST_ASSERT_EQUAL_INT(1, serialRead(1u, out, 1, 0));
    TEST_ASSERT_EQUAL_UINT32(2u, serialRxPending(1u));
    TEST_ASSERT_EQUAL_INT(2, serialRead(1u, out, (int)sizeof(out), 0));
    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(1u));
    serialClose(1u);
}

void test_mock_tx_idle_toggles(void)
{
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(mockSerialPlatformIsTxIdle(0u));
    TEST_ASSERT_TRUE(serialTxIdle(0u));

    mockSerialPlatformSetTxIdle(0u, false);
    TEST_ASSERT_FALSE(mockSerialPlatformIsTxIdle(0u));
    TEST_ASSERT_FALSE(serialTxIdle(0u));

    mockSerialPlatformSetTxIdle(0u, true);
    TEST_ASSERT_TRUE(serialTxIdle(0u));
    serialClose(0u);
    TEST_ASSERT_FALSE(serialTxIdle(0u));
}

void test_not_applicable_queries_return_fixed_values(void)
{
    uint8_t rx[2] = { 0xAAu, 0x55u };

    /*
     * USB/BLE mirror uart_manager's frozen not-applicable branch (RX pending 0,
     * TX idle true) even when the mock has queued RX or a programmed busy TX.
     * The STM32 legacy branch has no host target and uses the same constants;
     * it is verified by compilation, not linked into this mock test.
     */
    TEST_ASSERT_TRUE(serialOpen(SERIAL_PORT_USB, PORT_FUNCTION_MSP, 0u,
                                frame8n1(), false, false,
                                SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(serialOpen(SERIAL_PORT_BLE, PORT_FUNCTION_MSP, 0u,
                                frame8n1(), false, false,
                                SERIAL_COMM_FULL_DUPLEX, NULL));
    mockSerialPlatformQueueRx(SERIAL_PORT_USB, rx, (int)sizeof(rx));
    mockSerialPlatformQueueRx(SERIAL_PORT_BLE, rx, (int)sizeof(rx));
    mockSerialPlatformSetTxIdle(SERIAL_PORT_USB, false);
    mockSerialPlatformSetTxIdle(SERIAL_PORT_BLE, false);

    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(SERIAL_PORT_USB));
    TEST_ASSERT_TRUE(serialTxIdle(SERIAL_PORT_USB));
    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(SERIAL_PORT_BLE));
    TEST_ASSERT_TRUE(serialTxIdle(SERIAL_PORT_BLE));

    serialClose(SERIAL_PORT_USB);
    serialClose(SERIAL_PORT_BLE);
}

void test_try_write_full_or_failure_leaves_no_partial_frame(void)
{
    const uint8_t byte = 0xCCu;
    const uint8_t frame[4] = { 1u, 2u, 3u, 4u };
    uint8_t out[2048];
    int filled = 0;

    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));

    while (serialTryWrite(0u, &byte, 1) == 1) {
        ++filled;
        TEST_ASSERT_TRUE(filled <= 4096);
    }
    TEST_ASSERT_TRUE(filled > 0);
    TEST_ASSERT_EQUAL_INT(filled, mockSerialPlatformTxPending(0u));
    TEST_ASSERT_EQUAL_INT(0, serialTryWrite(0u, frame, (int)sizeof(frame)));
    TEST_ASSERT_EQUAL_INT(filled, mockSerialPlatformTxPending(0u));
    TEST_ASSERT_EQUAL_INT(filled,
                          mockSerialPlatformTakeTx(0u, out, (int)sizeof(out)));
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(0u));

    mockSerialPlatformSetTryWriteFailure(0u, true);
    TEST_ASSERT_EQUAL_INT(0, serialTryWrite(0u, frame, (int)sizeof(frame)));
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(0u));
    TEST_ASSERT_EQUAL_INT(0,
                          mockSerialPlatformTakeTx(0u, out, (int)sizeof(out)));
    serialClose(0u);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_open_close_and_reentrant_close);
    RUN_TEST(test_failed_open_leaves_slot_empty);
    RUN_TEST(test_same_function_returns_existing_handle);
    RUN_TEST(test_msp_and_ibus_master_do_not_share_a_port);
    RUN_TEST(test_esc_sensor_opens_receive_only);
    RUN_TEST(test_other_pairs_are_rejected);
    RUN_TEST(test_read_write_route_by_identifier);
    RUN_TEST(test_port3_write_and_baud_frame_propagation);
    RUN_TEST(test_bad_identifier_is_rejected);
    RUN_TEST(test_function_lookup_returns_live_records);
    RUN_TEST(test_apply_config_leaves_unchanged_ports_open);
    RUN_TEST(test_apply_config_reopens_only_changed_port);
    RUN_TEST(test_apply_config_closes_unbound_port);
    RUN_TEST(test_apply_config_failed_open_leaves_slot_empty);
    RUN_TEST(test_apply_config_opens_new_binding);
    RUN_TEST(test_apply_config_skips_none_with_zero_baud);
    RUN_TEST(test_apply_config_leaves_rx_slot_to_rx_init);
    RUN_TEST(test_apply_config_rebinds_rx_slot_to_msp);
    RUN_TEST(test_simplex_tx_rejects_reads);
    RUN_TEST(test_simplex_rx_rejects_writes);
    RUN_TEST(test_half_duplex_allows_both_directions);
    RUN_TEST(test_queries_unopened_and_unknown_return_zero_false);
    RUN_TEST(test_rx_pending_tracks_queue_and_reads);
    RUN_TEST(test_mock_tx_idle_toggles);
    RUN_TEST(test_not_applicable_queries_return_fixed_values);
    RUN_TEST(test_try_write_full_or_failure_leaves_no_partial_frame);
    return UNITY_END();
}
