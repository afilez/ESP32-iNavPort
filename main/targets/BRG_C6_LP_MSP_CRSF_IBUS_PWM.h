/*
 * Target BRG_C6_LP_MSP_CRSF_IBUS_PWM.
 *
 * ESP32-C6 CRSF receiver + IBUS ESC master + MSP airspeed + 9 PWM:
 *   LP UART  <- MSP airspeed (RX GPIO4, TX disabled)
 *   UART0    <-> receiver CRSF (420000, GPIO16 TX / GPIO17 RX)
 *   UART1    <-> IBUS ESC chain (115200, GPIO6 TX / GPIO7 RX)
 *   LEDC 0..5 -> PWM0..5 (GPIO0,1,2,3,5,14)
 *   MCPWM 0..2 -> PWM6..8 (GPIO18,19,20)
 */

#pragma once

#define TARGET_NAME             "BRG_C6_LP_MSP_CRSF_IBUS_PWM"

#define TARGET_PORT0_BAUD       420000
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT0_RX_BUF     UART_BUF_CRSF_SIZE
#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       115200
#define TARGET_PORT1_TX         6
#define TARGET_PORT1_RX         7
#define TARGET_PORT1_RX_BUF     256

#define TARGET_MSP_PORT         (-1)      /* MSP input lives on the LP UART */
#define TARGET_CRSF_PORT        0         /* receiver link */
#define TARGET_CRSF_ESC_PORT    (-1)      /* ESC link is IBUS, not CRSF */
#define TARGET_CRSF_TELEMETRY   1
#define TARGET_IBUS_PORT        1         /* ESC IBUS master link */
#define TARGET_IBUS_MASTER      1
#define TARGET_RC_SOURCE_CRSF   1
#define TARGET_RC_SOURCE_IBUS   0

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

/* PWM index -> 1-based CRSF channel; channel 5 is ARM, not an output. */
#define TARGET_PWM_CHANNEL_MAP   { 1, 2, 3, 4, 6, 7, 8, 9, 10 }
