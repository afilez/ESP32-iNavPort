#include "unity.h"
#include "msp_protocol.h"
#include <string.h>
#include "test_msp_protocol.h"
#include "test_msp_sensor.h"
#include "test_crsf_protocol.h"
#include "test_ibus_protocol.h"
#include "test_bridge.h"

void setUp(void) {
    mspPacketReset();
    crsfFrameReset();
    bridgeMspToCrsfInitialize();
}

void tearDown(void) {
    mspPacketReset();
    crsfFrameReset();
}

int uartWriteIBUS(const uint8_t *data, int len) {
    (void)data;
    (void)len;
    return len;
}

int uartWriteCRSF(const uint8_t *data, int len) {
    (void)data;
    (void)len;
    return len;
}

int main(void) {
    UNITY_BEGIN();

    test_msp_protocol_tests();
    test_msp_sensor_tests();
    test_crsf_protocol_tests();
    test_ibus_protocol_tests();
    test_bridge_tests();

    return UNITY_END();
}
