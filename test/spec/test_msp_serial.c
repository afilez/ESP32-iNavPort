/*
 * MSP multi-instance tests: allocation from the runtime FUNCTION_MSP table,
 * two UART parsers without cross-talk, the USB console instance and the
 * sensor/command reply dispatch.
 */

#include "unity.h"
#include "msp_protocol.h"
#include "msp_sensor.h"
#include "msp_serial.h"
#include "msp_to_crsf.h"
#include "fc/hil.h"
#include "uart/serial_port.h"
#include "hal_uart.h"
#include "mock_msp_serial_platform.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static uint32_t s_nowMs;
static int s_handleCalls;
static uint16_t s_lastHandledCmd;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

bool mspFcHandle(const mspPacket_t *request, uint8_t *reply, int replySize,
                 int *replyLen)
{
    s_handleCalls++;
    s_lastHandledCmd = request->cmd;
    if (request->cmd == 1 || request->cmd == 0x2002 || request->cmd == 0x2009) {
        if (replySize < 2) {
            *replyLen = 0;
            return false;
        }
        reply[0] = (uint8_t)(request->cmd & 0xFF);
        reply[1] = (uint8_t)(request->cmd >> 8);
        *replyLen = 2;
        return true;
    }
    if (request->cmd == 0x201F) {
        if (replySize < 64) {
            *replyLen = 0;
            return false;
        }
        for (int i = 0; i < 64; i++) {
            reply[i] = (uint8_t)i;
        }
        *replyLen = 64;
        return true;
    }
    *replyLen = 0;
    return false;
}

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = {
        HAL_UART_DATA_BITS_8,
        HAL_UART_PARITY_NONE,
        HAL_UART_STOP_BITS_1,
    };
    return frame;
}

static bool openMspPort(uint8_t identifier)
{
    return serialOpen(identifier, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                      false, false, SERIAL_COMM_FULL_DUPLEX, NULL);
}

static int buildV2(uint8_t *out, uint8_t direction, uint16_t cmd,
                   const uint8_t *payload, uint16_t size)
{
    const uint8_t header[5] = {
        0x00,
        (uint8_t)(cmd & 0xFF),
        (uint8_t)(cmd >> 8),
        (uint8_t)(size & 0xFF),
        (uint8_t)(size >> 8),
    };
    uint8_t crc = mspCrc8DvbS2(0, header, (int)sizeof(header));
    int pos = 0;

    crc = mspCrc8DvbS2(crc, payload, (int)size);
    out[pos++] = '$';
    out[pos++] = 'X';
    out[pos++] = direction;
    memcpy(&out[pos], header, sizeof(header));
    pos += (int)sizeof(header);
    if (size > 0) {
        memcpy(&out[pos], payload, size);
        pos += (int)size;
    }
    out[pos++] = crc;
    return pos;
}

static int buildV1(uint8_t *out, uint8_t cmd, const uint8_t *payload,
                   uint8_t size)
{
    int pos = 0;

    out[pos++] = '$';
    out[pos++] = 'M';
    out[pos++] = '<';
    out[pos++] = size;
    out[pos++] = cmd;
    if (size > 0) {
        memcpy(&out[pos], payload, size);
        pos += (int)size;
    }
    out[pos] = mspChecksumXor(&out[3], pos - 3);
    pos++;
    return pos;
}

void setUp(void)
{
    s_nowMs = 0;
    s_handleCalls = 0;
    s_lastHandledCmd = 0;
    mockMspSerialReset();
    serialInit();
    mspSerialInit();
    mspSensorInit();
    hilInit();
    mspProtocolStatsReset();
}

void tearDown(void)
{
}

void test_allocate_binds_every_runtime_msp_port(void)
{
    TEST_ASSERT_TRUE(openMspPort(0u));
    TEST_ASSERT_TRUE(openMspPort(2u));
    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_GNSS, 9600u, frame8n1(),
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));

    mspSerialAllocatePorts();

    TEST_ASSERT_EQUAL_UINT8(2, mspSerialPortCount());
    TEST_ASSERT_EQUAL_INT(0, mspPorts[0].identifier);
    TEST_ASSERT_EQUAL_INT(2, mspPorts[1].identifier);
    TEST_ASSERT_EQUAL(MSP_TRANSPORT_UART, mspPorts[0].transport);
    TEST_ASSERT_EQUAL(MSP_TRANSPORT_UART, mspPorts[1].transport);
    TEST_ASSERT_EQUAL_INT(-1, mspPorts[2].identifier);
}

void test_init_after_port_open_binds_runtime_context(void)
{
    TEST_ASSERT_TRUE(openMspPort(2u));

    mspSerialInit();

    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());
    TEST_ASSERT_EQUAL_INT(2, mspPorts[0].identifier);
    TEST_ASSERT_EQUAL(MSP_TRANSPORT_UART, mspPorts[0].transport);
}

void test_reallocate_rebuilds_context_after_port_move(void)
{
    uint8_t frame[32];
    const uint8_t *tx;
    int len;
    int frameLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    mspSerialAllocatePorts();
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());
    TEST_ASSERT_EQUAL_INT(0, mspPorts[0].identifier);

    serialClose(0u);
    TEST_ASSERT_TRUE(openMspPort(1u));
    mspSerialAllocatePorts();

    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());
    TEST_ASSERT_EQUAL_INT(1, mspPorts[0].identifier);
    TEST_ASSERT_EQUAL(MSP_TRANSPORT_NONE, mspPorts[1].transport);

    frameLen = buildV2(frame, '<', 0x2009, NULL, 0);
    mockMspSerialFeed(1u, frame, frameLen);
    mspSerialProcess();

    tx = mockMspSerialWritten(1u, &len);
    TEST_ASSERT_GREATER_THAN(0, len);
    TEST_ASSERT_EQUAL_HEX8(0x09, tx[4]);
}

void test_two_uart_ports_do_not_cross_talk(void)
{
    uint8_t frameA[32];
    uint8_t frameB[32];
    const uint8_t *txA;
    const uint8_t *txB;
    int lenA;
    int lenB;
    int frameALen;
    int frameBLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    TEST_ASSERT_TRUE(openMspPort(1u));
    mspSerialAllocatePorts();

    frameALen = buildV2(frameA, '<', 0x2002, NULL, 0);
    frameBLen = buildV2(frameB, '<', 0x2009, NULL, 0);

    mockMspSerialFeed(0u, frameA, 4);
    mockMspSerialFeed(1u, frameB, frameBLen);
    mspSerialProcess();

    txA = mockMspSerialWritten(0u, &lenA);
    txB = mockMspSerialWritten(1u, &lenB);
    TEST_ASSERT_EQUAL_INT(0, lenA);
    TEST_ASSERT_GREATER_THAN(0, lenB);
    TEST_ASSERT_EQUAL_HEX8(0x09, txB[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, txB[5]);

    mockMspSerialFeed(0u, &frameA[4], frameALen - 4);
    mspSerialProcess();

    txA = mockMspSerialWritten(0u, &lenA);
    TEST_ASSERT_GREATER_THAN(0, lenA);
    TEST_ASSERT_EQUAL_HEX8(0x02, txA[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, txA[5]);
    TEST_ASSERT_EQUAL_INT(2, s_handleCalls);
}

void test_console_instance_and_uart_port_run_concurrently(void)
{
    mspPort_t consolePort;
    uint8_t consoleFrame[32];
    uint8_t uartFrame[32];
    const uint8_t *uartTx;
    int uartTxLen;
    int consoleLen;
    int uartLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    mspSerialAllocatePorts();
    mspPortInit(&consolePort, MSP_PORT_IDENTIFIER_NONE,
                MSP_TRANSPORT_CONSOLE,
                NULL);

    consoleLen = buildV2(consoleFrame, '<', 0x2002, NULL, 0);
    uartLen = buildV2(uartFrame, '<', 0x2009, NULL, 0);

    for (int i = 0; i < 4; i++) {
        mspPortProcessByte(&consolePort, consoleFrame[i]);
    }
    mockMspSerialFeed(0u, uartFrame, uartLen);
    mspSerialProcess();

    uartTx = mockMspSerialWritten(0u, &uartTxLen);
    TEST_ASSERT_GREATER_THAN(0, uartTxLen);
    TEST_ASSERT_EQUAL_HEX8(0x09, uartTx[4]);
    TEST_ASSERT_EQUAL(MSP_STATE_HEADER_V2_NATIVE, consolePort.c_state);

    for (int i = 4; i < consoleLen; i++) {
        mspPortProcessByte(&consolePort, consoleFrame[i]);
    }
    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, consolePort.c_state);
    mspSerialProcessCommand(&consolePort);
    TEST_ASSERT_EQUAL(MSP_STATE_IDLE, consolePort.c_state);
}

static int consoleCapture(const uint8_t *buf, int len)
{
    (void)buf;
    return len;
}

void test_console_transport_uses_its_own_write_callback(void)
{
    mspPort_t port;
    uint8_t frame[32];
    int len;

    mspPortInit(&port, MSP_PORT_IDENTIFIER_NONE, MSP_TRANSPORT_CONSOLE,
                consoleCapture);
    len = buildV2(frame, '<', 0x2002, NULL, 0);
    for (int i = 0; i < len; i++) {
        mspPortProcessByte(&port, frame[i]);
    }

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, port.c_state);
    mspSerialProcessCommand(&port);
    TEST_ASSERT_EQUAL(MSP_STATE_IDLE, port.c_state);
    TEST_ASSERT_EQUAL_UINT8(1, (uint8_t)s_handleCalls);
}

void test_airspeed_message_has_no_reply_and_reaches_sensor(void)
{
    mspSensorAirspeedMessage_t message;
    uint8_t frame[32];
    const uint8_t *tx;
    int len;
    int frameLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    mspSerialAllocatePorts();

    memset(&message, 0, sizeof(message));
    message.instance = 0;
    message.timeMs = 100;
    message.diffPressurePa = 90.5f;
    message.temperature = 3135;
    frameLen = buildV2(frame, '<', MSP2_SENSOR_AIRSPEED,
                       (const uint8_t *)&message, sizeof(message));
    mockMspSerialFeed(0u, frame, frameLen);
    mspSerialProcess();

    tx = mockMspSerialWritten(0u, &len);
    TEST_ASSERT_NOT_NULL(tx);
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetFrameCount());
    TEST_ASSERT_EQUAL_FLOAT(90.5f, mspSensorGetDiffPressure());
    TEST_ASSERT_EQUAL_INT(0, s_handleCalls);
}

/*
 * The airspeed sensor is a passive MSPv2 consumer: it must be accepted on any
 * runtime PORT_FUNCTION_MSP port, not only the first one.  Port 0 stays open
 * as the config port and must not receive the sensor frame or any reply.
 */
void test_airspeed_on_non_first_port_reaches_sensor(void)
{
    mspSensorAirspeedMessage_t message;
    uint8_t frame[32];
    const uint8_t *tx0;
    const uint8_t *tx2;
    int len0;
    int len2;
    int frameLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    TEST_ASSERT_TRUE(openMspPort(2u));
    mspSerialAllocatePorts();
    TEST_ASSERT_EQUAL_UINT8(2, mspSerialPortCount());

    memset(&message, 0, sizeof(message));
    message.instance = 1;
    message.timeMs = 200;
    message.diffPressurePa = 123.25f;
    message.temperature = 3100;
    frameLen = buildV2(frame, '<', MSP2_SENSOR_AIRSPEED,
                       (const uint8_t *)&message, sizeof(message));
    mockMspSerialFeed(2u, frame, frameLen);
    mspSerialProcess();

    tx0 = mockMspSerialWritten(0u, &len0);
    tx2 = mockMspSerialWritten(2u, &len2);
    TEST_ASSERT_NOT_NULL(tx2);
    TEST_ASSERT_EQUAL_INT(0, len2);
    TEST_ASSERT_EQUAL_INT(0, len0);
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetFrameCount());
    TEST_ASSERT_EQUAL_FLOAT(123.25f, mspSensorGetDiffPressure());
    TEST_ASSERT_EQUAL_INT(0, s_handleCalls);
}

/*
 * The same bidirectional port carries ordinary MSP commands and the passive
 * sensor stream.  The command gets its reply; the sensor frame must not.
 */
void test_airspeed_shares_port_with_normal_msp_command(void)
{
    mspSensorAirspeedMessage_t message;
    uint8_t command[32];
    uint8_t sensor[32];
    const uint8_t *tx;
    int len;
    int commandLen;
    int sensorLen;

    TEST_ASSERT_TRUE(openMspPort(2u));
    mspSerialAllocatePorts();

    commandLen = buildV2(command, '<', 0x2002, NULL, 0);
    mockMspSerialFeed(2u, command, commandLen);
    mspSerialProcess();
    tx = mockMspSerialWritten(2u, &len);
    TEST_ASSERT_GREATER_THAN(0, len);
    TEST_ASSERT_EQUAL_HEX8(0x02, tx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, tx[5]);
    TEST_ASSERT_EQUAL_INT(1, s_handleCalls);

    mockMspSerialClearWritten(2u);
    memset(&message, 0, sizeof(message));
    message.instance = 0;
    message.timeMs = 300;
    message.diffPressurePa = 50.0f;
    message.temperature = 3000;
    sensorLen = buildV2(sensor, '<', MSP2_SENSOR_AIRSPEED,
                        (const uint8_t *)&message, sizeof(message));
    mockMspSerialFeed(2u, sensor, sensorLen);
    mspSerialProcess();

    tx = mockMspSerialWritten(2u, &len);
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetFrameCount());
    TEST_ASSERT_EQUAL_FLOAT(50.0f, mspSensorGetDiffPressure());
    TEST_ASSERT_EQUAL_INT(1, s_handleCalls);
}

/*
 * The passive airspeed stream is port-agnostic, so its bridge cache must
 * refresh from a frame that arrived on a non-first MSP port.  Port 0 stays
 * open as the config port and receives no sensor bytes.
 */
void test_bridge_airspeed_refreshes_from_non_first_port(void)
{
    mspSensorAirspeedMessage_t message;
    uint8_t frame[32];
    const float expectedKmh = sqrtf(2.0f * 200.0f / 1.225f) * 3.6f;
    int frameLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    TEST_ASSERT_TRUE(openMspPort(2u));
    mspSerialAllocatePorts();

    memset(&message, 0, sizeof(message));
    message.temperature = 3000;
    message.diffPressurePa = 100.0f;
    s_nowMs = 0;
    frameLen = buildV2(frame, '<', MSP2_SENSOR_AIRSPEED,
                       (const uint8_t *)&message, sizeof(message));
    mockMspSerialFeed(2u, frame, frameLen);
    mspSerialProcess();

    s_nowMs = 4100;
    message.diffPressurePa = 100.0f;
    frameLen = buildV2(frame, '<', MSP2_SENSOR_AIRSPEED,
                       (const uint8_t *)&message, sizeof(message));
    mockMspSerialFeed(2u, frame, frameLen);
    mspSerialProcess();

    s_nowMs = 4200;
    for (int i = 0; i < 200; i++) {
        message.diffPressurePa = 300.0f;
        frameLen = buildV2(frame, '<', MSP2_SENSOR_AIRSPEED,
                           (const uint8_t *)&message, sizeof(message));
        mockMspSerialFeed(2u, frame, frameLen);
        mspSerialProcess();
        mspSensorUpdate();
        s_nowMs += 100;
    }

    TEST_ASSERT_FLOAT_WITHIN(0.5f, 300.0f, mspSensorGetDiffPressure());
    bridgeMspToCrsfProcess();
    TEST_ASSERT_TRUE(bridgeHasValidReading());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, expectedKmh, bridgeGetAirspeedKmh());
}

void test_unsupported_command_gets_error_frame_on_its_port(void)
{
    uint8_t frame[32];
    const uint8_t *tx;
    int len;
    int frameLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    mspSerialAllocatePorts();

    frameLen = buildV2(frame, '<', 0x00F8, NULL, 0);
    mockMspSerialFeed(0u, frame, frameLen);
    mspSerialProcess();

    tx = mockMspSerialWritten(0u, &len);
    TEST_ASSERT_EQUAL_INT(9, len);
    TEST_ASSERT_EQUAL_HEX8('$', tx[0]);
    TEST_ASSERT_EQUAL_HEX8('X', tx[1]);
    TEST_ASSERT_EQUAL_HEX8('!', tx[2]);
    TEST_ASSERT_EQUAL_HEX8(0xF8, tx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x00, tx[5]);
}

void test_v1_reply_uses_v1_framing(void)
{
    uint8_t frame[32];
    const uint8_t payload[1] = {0x00};
    const uint8_t *tx;
    int len;
    int frameLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    mspSerialAllocatePorts();

    frameLen = buildV1(frame, 1, payload, 0);
    mockMspSerialFeed(0u, frame, frameLen);
    mspSerialProcess();

    tx = mockMspSerialWritten(0u, &len);
    TEST_ASSERT_EQUAL_INT(3 + 2 + 2 + 1, len);
    TEST_ASSERT_EQUAL_HEX8('$', tx[0]);
    TEST_ASSERT_EQUAL_HEX8('M', tx[1]);
    TEST_ASSERT_EQUAL_HEX8('>', tx[2]);
    TEST_ASSERT_EQUAL_HEX8(2, tx[3]);
    TEST_ASSERT_EQUAL_HEX8(0x01, tx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x01, tx[5]);
    TEST_ASSERT_EQUAL_HEX8(0x00, tx[6]);
    TEST_ASSERT_EQUAL_HEX8(mspChecksumXor(&tx[3], 4), tx[len - 1]);
}

void test_v2_reply_uses_v2_framing(void)
{
    uint8_t frame[32];
    const uint8_t *tx;
    int len;
    int frameLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    mspSerialAllocatePorts();

    frameLen = buildV2(frame, '<', 0x2002, NULL, 0);
    mockMspSerialFeed(0u, frame, frameLen);
    mspSerialProcess();

    tx = mockMspSerialWritten(0u, &len);
    TEST_ASSERT_GREATER_THAN(0, len);
    TEST_ASSERT_EQUAL_HEX8('$', tx[0]);
    TEST_ASSERT_EQUAL_HEX8('X', tx[1]);
    TEST_ASSERT_EQUAL_HEX8('>', tx[2]);
    TEST_ASSERT_EQUAL_HEX8(0x02, tx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, tx[5]);
}

void test_uart_hil_reply_uses_try_write(void)
{
    uint8_t frame[32];
    const uint8_t payload[2] = {2, 0x01};
    const uint8_t *tx;
    int len;
    int frameLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    mspSerialAllocatePorts();

    frameLen = buildV2(frame, '<', 0x201F, payload, sizeof(payload));
    mockMspSerialFeed(0u, frame, frameLen);
    mspSerialProcess();

    TEST_ASSERT_EQUAL_UINT32(1u, mockMspSerialTryWriteCount(0u));
    TEST_ASSERT_EQUAL_UINT32(0u, mockMspSerialWriteCount(0u));

    tx = mockMspSerialWritten(0u, &len);
    TEST_ASSERT_EQUAL_INT(9 + 64, len);
    TEST_ASSERT_EQUAL_HEX8('$', tx[0]);
    TEST_ASSERT_EQUAL_HEX8('X', tx[1]);
    TEST_ASSERT_EQUAL_HEX8('>', tx[2]);
}

void test_uart_hil_try_write_failure_drops_frame(void)
{
    uint8_t frame[32];
    const uint8_t payload[2] = {2, 0x01};
    const uint8_t *tx;
    int len;
    int frameLen;

    TEST_ASSERT_TRUE(openMspPort(0u));
    mspSerialAllocatePorts();
    mockMspSerialSetTryWriteFailure(true);

    frameLen = buildV2(frame, '<', 0x201F, payload, sizeof(payload));
    mockMspSerialFeed(0u, frame, frameLen);
    mspSerialProcess();

    TEST_ASSERT_EQUAL_UINT32(1u, mockMspSerialTryWriteCount(0u));
    TEST_ASSERT_EQUAL_UINT32(0u, mockMspSerialWriteCount(0u));

    tx = mockMspSerialWritten(0u, &len);
    TEST_ASSERT_EQUAL_INT(0, len);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_allocate_binds_every_runtime_msp_port);
    RUN_TEST(test_init_after_port_open_binds_runtime_context);
    RUN_TEST(test_reallocate_rebuilds_context_after_port_move);
    RUN_TEST(test_two_uart_ports_do_not_cross_talk);
    RUN_TEST(test_console_instance_and_uart_port_run_concurrently);
    RUN_TEST(test_console_transport_uses_its_own_write_callback);
    RUN_TEST(test_airspeed_message_has_no_reply_and_reaches_sensor);
    RUN_TEST(test_airspeed_on_non_first_port_reaches_sensor);
    RUN_TEST(test_airspeed_shares_port_with_normal_msp_command);
    RUN_TEST(test_bridge_airspeed_refreshes_from_non_first_port);
    RUN_TEST(test_unsupported_command_gets_error_frame_on_its_port);
    RUN_TEST(test_v1_reply_uses_v1_framing);
    RUN_TEST(test_v2_reply_uses_v2_framing);
    RUN_TEST(test_uart_hil_reply_uses_try_write);
    RUN_TEST(test_uart_hil_try_write_failure_drops_frame);
    return UNITY_END();
}
