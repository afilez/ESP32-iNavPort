/*
 * Main application file. Dual-platform entry point (ESP-IDF / bare-metal STM32).
 */

#include "uart/uart_manager.h"
#include "uart/uart_config.h"
#include "beep/feature_config.h"
#include "config/param.h"
#include "config/port_config.h"
#include "config/storage.h"
#include "target_config.h"
#include "bridge/msp_to_crsf.h"
#include "bridge/crsf_bridge.h"
#include "protocol/msp/msp_protocol.h"
#include "protocol/msp/msp_sensor.h"
#include "protocol/crsf/crsf_protocol.h"
#include "protocol/ibus/ibus_protocol.h"
#include "protocol/ibus/ibus_master.h"
#include "protocol/ibus/ibus_slave.h"
#include "protocol/ibus/ibus_esc.h"
#include "bridge/ibus_telemetry.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "../hw/platform.h"

#include <stdio.h>

#if defined(TARGET_FC_APP)
void fcMain(void);
#endif

/* Declaration of SystemCoreClock defined in system_stm32f4xx.c (bare-metal only) */
#if defined(TARGET_STM32F401)
extern volatile uint32_t SystemCoreClock;
#endif

/* Keep the loop well inside the iBUS receiver's ~7 ms poll window. */
#define MSP_RX_POLL_MS 2

/* Targets with tighter IBUS deadlines override the default loop tick. */
#ifndef TARGET_LOOP_TICK_MS
#define TARGET_LOOP_TICK_MS MSP_RX_POLL_MS
#endif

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
#if defined(TARGET_FC_APP)
    fcMain();
    return;
#endif
    {
        portConfig_t portCfg;
        char portErr[96] = "";
        bool portCfgOk;

        (void)paramInit();
        (void)storageInit();
        (void)storageLoad();
        (void)featureConfigInit();

        portCfgOk = portConfigResolve(&portCfg, portErr, sizeof(portErr));
        if (!portCfgOk) {
            printf("Port config invalid: %s\n", portErr);
            printf("Using compile-time port defaults\n");
        }
        uartSetPortConfig(portCfgOk ? &portCfg : NULL);
        if (!rxApplyConfig(portCfgOk ? &portCfg : NULL)) {
            printf("RC source selection unavailable; keeping TARGET default\n");
        }
    }
    if (!uartInit()) {
        printf("UART init failed\n");
    }
    printf("TARGET: %s\n", TARGET_NAME);
#if TARGET_RC_SOURCE_CRSF || (defined(TARGET_RC_SOURCE_IBUS) && TARGET_RC_SOURCE_IBUS)
    rxInit();
#endif
#if defined(TARGET_PWM_CHANNELS)
    if (!rcOutputInit()) {
        printf("PWM init failed\n");
    }
#endif
    bridgeMspToCrsfInitialize();
    mspSensorInit();
#if defined(TARGET_RC_SOURCE_IBUS) && TARGET_RC_SOURCE_IBUS
    ibusSlaveInit();
    ibusEscInit();
    ibusTelemetryInit();
#elif TARGET_IBUS_MASTER
    ibusMasterInit();
#else
    ibusInit();
#endif
#if defined(TARGET_CRSF_TELEMETRY)
    crsfBridgeInit();
#endif

    while (1) {
        mspRxPump();
        bridgeMspToCrsfProcess();
#if defined(TARGET_RC_SOURCE_IBUS) && TARGET_RC_SOURCE_IBUS
        ibusSlaveProcess();
#endif
#if TARGET_RC_SOURCE_CRSF || (defined(TARGET_RC_SOURCE_IBUS) && TARGET_RC_SOURCE_IBUS)
        rxProcess();
#endif
#if defined(TARGET_PWM_CHANNELS)
        rcOutputProcess(rxGetChannels(), NULL, OUTPUT_MODE_MANUAL,
                        TARGET_LOOP_TICK_MS * 1000u);
#endif
#if defined(TARGET_RC_SOURCE_IBUS) && TARGET_RC_SOURCE_IBUS
        ibusEscProcess(rxGetChannels(), rcOutputIsArmed());
        ibusTelemetryProcess();
#endif
#if defined(TARGET_CRSF_TELEMETRY)
        crsfBridgeProcess();
#endif
#if TARGET_IBUS_MASTER
        ibusMasterProcess();
#elif !(defined(TARGET_RC_SOURCE_IBUS) && TARGET_RC_SOURCE_IBUS)
        ibusProcess();
#endif
        vTaskDelay(pdMS_TO_TICKS(TARGET_LOOP_TICK_MS));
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

    while (1) {
        mspRxPump();
        bridgeMspToCrsfProcess();
        ibusProcess();
        platformDelayMs(MSP_RX_POLL_MS);
    }
}

#endif
