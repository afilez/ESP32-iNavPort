/*
 * Main application file. Dual-platform entry point (ESP-IDF / bare-metal STM32).
 */

#include "uart/uart_manager.h"
#include "uart/uart_config.h"
#include "target_config.h"
#include "bridge/msp_to_crsf.h"
#include "protocol/msp/msp_protocol.h"
#include "protocol/msp/msp_sensor.h"
#include "protocol/crsf/crsf_protocol.h"
#include "protocol/ibus/ibus_protocol.h"
#include "../hw/platform.h"

#include <stdio.h>

/* Declaration of SystemCoreClock defined in system_stm32f4xx.c (bare-metal only) */
#if defined(TARGET_STM32F401)
extern volatile uint32_t SystemCoreClock;
#endif

/* Keep the loop well inside the iBUS receiver's ~7 ms poll window. */
#define MSP_RX_POLL_MS        2
#define STATUS_INTERVAL_TICKS 500

static void mspRxPump(void) {
    uint8_t buf[UART_BUF_MSP_SIZE];
    int len;

    while ((len = uartReadMSP(buf, 0)) > 0) {
        for (int i = 0; i < len; i++) {
            mspProcessByte(buf[i]);
            if (mspGetState() == MSP_STATE_COMMAND_RECEIVED) {
                mspSensorProcess();
            }
        }
    }
}

#if defined(TARGET_ESP32C6)
#  include <freertos/FreeRTOS.h>
#  include <freertos/task.h>

void app_main(void) {
    if (!uartInit()) {
        printf("UART init failed\n");
    }
    printf("TARGET: %s\n", TARGET_NAME);
    bridgeMspToCrsfInitialize();
    mspSensorInit();
    ibusInit();

    uint32_t statusTicks = 0;
    while (1) {
        mspRxPump();
        bridgeMspToCrsfProcess();
        ibusProcess();

        if (++statusTicks >= STATUS_INTERVAL_TICKS) {
            statusTicks = 0;
            if (bridgeHasValidReading()) {
                printf("Airspeed: %.2f km/h\n", bridgeGetAirspeedKmh());
            } else {
                printf("No valid sensor data\n");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(MSP_RX_POLL_MS));
    }
}

#elif defined(TARGET_STM32F401)

int main(void) {
    if (!uartInit()) {
        printf("UART init failed\n");
    }
    bridgeMspToCrsfInitialize();
    mspSensorInit();
    ibusInit();

    platformInit();   /* prints via printf → redirects to SWD UART pins */

    uint32_t statusTicks = 0;
    while (1) {
        mspRxPump();
        bridgeMspToCrsfProcess();
        ibusProcess();

        if (++statusTicks >= STATUS_INTERVAL_TICKS) {
            statusTicks = 0;
            if (bridgeHasValidReading()) {
                printf("Airspeed: %.2f km/h\n", bridgeGetAirspeedKmh());
            } else {
                printf("No valid sensor data\n");
            }
        }

        platformDelayMs(MSP_RX_POLL_MS);
    }
}

#endif
