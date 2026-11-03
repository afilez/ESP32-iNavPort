/*
 * Target BRG_C6_LP_MSP_IBUS2_PWM.
 *
 * ESP32-C6 IBUS receiver slave + IBUS ESC master + MSP airspeed + 9 PWM:
 *   LP UART  <- MSP airspeed (RX GPIO4, TX disabled)
 *   UART0    <- receiver SERVO (32-byte frames) OR SENSOR (4-byte requests)
 *               through two 1N4148 active-low OR diodes into GPIO17;
 *               UART0 TX GPIO16 (open drain) only drives the SENSOR bus
 *   UART1    <-> ESC IBUS (115200, GPIO6 TX / GPIO7 RX, open drain)
 *   LEDC 0..5 -> PWM0..5 (GPIO0,1,2,3,5,14)
 *   MCPWM 0..2 -> PWM6..8 (GPIO18,19,20)
 */

#pragma once

#define TARGET_NAME             "BRG_C6_LP_MSP_IBUS2_PWM"

#define TARGET_PORT0_BAUD       115200
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT0_RX_BUF     1024
#define TARGET_PORT0_TX_BUF     256
#define TARGET_PORT0_OPEN_DRAIN 1
#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       115200
#define TARGET_PORT1_TX         6
#define TARGET_PORT1_RX         7
#define TARGET_PORT1_RX_BUF     512
#define TARGET_PORT1_TX_BUF     256
#define TARGET_PORT1_OPEN_DRAIN 1

#define TARGET_MSP_PORT         (-1)
#define TARGET_CRSF_PORT        (-1)
#define TARGET_CRSF_ESC_PORT    (-1)
#define TARGET_IBUS_PORT        (-1)
#define TARGET_IBUS_MASTER      0
#define TARGET_IBUS_ESC         1
#define TARGET_RC_SOURCE_CRSF   0
#define TARGET_RC_SOURCE_IBUS   1

#define TARGET_IBUS_SLAVE_PORT      0
#define TARGET_IBUS_ESC_PORT        1
#define TARGET_IBUS_SLAVE_VOLTAGE_ADDR 1
#define TARGET_IBUS_SLAVE_AIRSPEED_ADDR 2

#define TARGET_IBUS_ESC_FRAME_MS         7
#define TARGET_IBUS_ESC_POLL_MS          100
#define TARGET_IBUS_ESC_TIMEOUT_MS       500
#define TARGET_IBUS_ESC_REQUEST_DELAY_MS 3
#define TARGET_IBUS_ESC_REQUEST_TIMEOUT_MS 4
#define TARGET_IBUS_ESC_RX_IDLE_US       300

#define TARGET_LOOP_TICK_MS     1

#define TARGET_LP_UART          1
#define TARGET_LP_UART_BAUD     115200
#define TARGET_LP_UART_TX       (-1)      /* RX-only; GPIO5 is PWM4 */
#define TARGET_LP_UART_RX       4

/* LEDC 0..5 then MCPWM 0..2; all on the 2.54 mm header. */
#define TARGET_OUTPUT_SLOTS { \
    { 0,  OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 1,  OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 2,  OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 3,  OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 5,  OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 14, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 18, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 19, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 20, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
}
#define TARGET_OUTPUT_SLOT_COUNT 9

#define TARGET_PWM_CHANNEL_MAP   { 1, 2, 3, 4, 6, 7, 8, 9, 10 }
