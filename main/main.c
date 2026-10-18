/*
 * Main application file. ESP-IDF entry point.
 */

#include "uart/uart_manager.h"
#include "bridge/msp_to_crsf.h"
#include "protocol/msp/msp_protocol.h"
#include "protocol/crsf/crsf_protocol.h"
#include "protocol/ibus/ibus_protocol.h"

#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TASK_DELAY_MS 1000

void app_main(void) {
    uartInit();
    bridgeMspToCrsfInitialize();
    mspSensorInit();
    ibusInit();

    while (1) {
        bridgeMspToCrsfProcess();

        if (bridgeHasValidReading()) {
            float airspeedKmh = bridgeGetAirspeedKmh();
            printf("Airspeed: %.2f km/h\n", airspeedKmh);
        } else {
            printf("No valid sensor data\n");
        }

        ibusProcess();

        vTaskDelay(pdMS_TO_TICKS(TASK_DELAY_MS));
    }
}
