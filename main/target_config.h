/*
 * Build-time port bindings for each TARGET instance.
 *
 * A TARGET name encodes the platform and the protocol-to-link assignment.
 * Bindings are fixed at build time; runtime code only reads these macros.
 *
 * Port numbers are logical: 0 = HP UART0, 1 = HP UART1, 2 = HP UART2,
 * 3 = LP UART.  -1 means the protocol is not bound on this target.
 */

#pragma once

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

#include "pwm/output_slot.h"
#include "uart/uart_config.h"

#if defined(CONFIG_TARGET_FC_GY87)

/* ESP32-C6 FC_GY87, unified header layout (docs/fc/s3-platform-float-kernel-plan.md
 * §3.3.2): USB up, component side to the viewer, digital column top to bottom.
 *   pin 1/2  UART0 TX/RX   GPIO16 / GPIO17
 *   pin 3/4  UART1 TX/RX   GPIO0  / GPIO1
 *   pin 5/6  I2C SCL/SDA   GPIO2  / GPIO3   (400 kHz)
 *   pin 7/8  LP UART TX/RX GPIO4  / GPIO5
 *   pin 9    high-index PWM GPIO6
 *   pin 10   high-index PWM GPIO7
 *   right    PWM0..4        GPIO20, 19, 18, 14, 9
 *   WS2812   GPIO8, status LED GPIO15
 * Protocol is not part of the layout: any UART role is bound at runtime.
 */
#define TARGET_NAME             "FC_GY87"
#define TARGET_PORT0_BAUD       420000
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT0_RX_BUF     UART_BUF_CRSF_SIZE

#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       9600
#define TARGET_PORT1_TX         0
#define TARGET_PORT1_RX         1
#define TARGET_PORT1_RX_BUF     UART_BUF_GNSS_SIZE

#define TARGET_MSP_PORT         (-1)
#define TARGET_CRSF_PORT        0
#define TARGET_CRSF_ESC_PORT    (-1)
#define TARGET_CRSF_TELEMETRY   1
#define TARGET_IBUS_PORT        (-1)
#define TARGET_IBUS_MASTER      0
#define TARGET_RC_SOURCE_CRSF   1
#define TARGET_MANUAL_MIXER     1   /* FC: RC -> axes -> mixer; 0 = passthrough */
#define TARGET_RC_FAILSAFE_MS   100
#define TARGET_PWM_FAILSAFE_US  1500

#define TARGET_I2C_PORT         0
#define TARGET_I2C_SDA          3
#define TARGET_I2C_SCL          2
#define TARGET_I2C_HZ           400000

#define TARGET_LP_UART          1
#define TARGET_LP_UART_BAUD     115200
#define TARGET_LP_UART_TX       5         /* C6 LP UART only accepts the default TX pad */
#define TARGET_LP_UART_RX       4         /* C6 LP UART only accepts the default RX pad */

#define TARGET_OUTPUT_SLOTS { \
    { 20, OUTPUT_DOMAIN_MOTOR, 0, 0 }, \
    { 19, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 18, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 14, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  9, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  6, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  7, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
}
#define TARGET_OUTPUT_SLOT_COUNT 7
#define TARGET_MOTOR_OUTPUT_COUNT 1
#define TARGET_PWM_CHANNELS     TARGET_OUTPUT_SLOT_COUNT
#define TARGET_PWM_MIN_US       1000
#define TARGET_PWM_MAX_US       2000

#define TARGET_ARM_CHANNEL      5
#define TARGET_ARM_THRESHOLD_US 1500
#define TARGET_THROTTLE_CHANNEL 3
#define TARGET_ESC_BIDIRECTIONAL 0
#define TARGET_THROTTLE_ZERO_US (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
#define TARGET_PWM_SAFE_US      TARGET_THROTTLE_ZERO_US
/* ch5 is ARM and is skipped, as on the existing targets */
#define TARGET_PWM_CHANNEL_MAP  { 1, 2, 3, 4, 6, 7, 8 }

/* GPIO8 drives the WS2812 DIN net (strip); GPIO15 is the discrete status LED. */
#define TARGET_LED_STRIP_GPIO   8
#define TARGET_STATUS_LED_GPIO  15

#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS)

/* ESP32-C6, first instance:
 *   LP UART  <- MSP airspeed sensor (RX only, fixed pads: RX GPIO4)
 *   UART0    -> IBUS receiver telemetry (115200 8N1, GPIO16 TX / GPIO17 RX)
 */
#define TARGET_NAME             "ESP32C6_LP_MSP_0_IBUS"

#define TARGET_PORT0_BAUD       115200
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT0_RX_BUF     UART_BUF_MSP_SIZE
#define TARGET_PORT1_ENABLE     0
#define TARGET_PORT1_RX_BUF     UART_BUF_CRSF_SIZE

#define TARGET_MSP_PORT         (-1)      /* MSP input lives on the LP UART */
#define TARGET_CRSF_PORT        (-1)
#define TARGET_CRSF_ESC_PORT    (-1)
#define TARGET_IBUS_PORT        0
#define TARGET_IBUS_MASTER      0
#define TARGET_RC_SOURCE_CRSF   0
#define TARGET_RC_SOURCE_IBUS   0

#define TARGET_LP_UART          1
#define TARGET_LP_UART_BAUD     115200
#define TARGET_LP_UART_TX       5         /* fixed LP IO MUX pad, unused here */
#define TARGET_LP_UART_RX       4         /* fixed LP IO MUX pad, sensor TX */

#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_CRSF2_PWM)

/* ESP32-C6 CRSF + MSP + PWM target:
 *   LP UART  <- MSP airspeed (RX GPIO4, TX disabled)
 *   UART0    <-> receiver CRSF (420000, GPIO16 TX / GPIO17 RX)
 *   UART1    <-> ESC CRSF      (420000, GPIO6 TX / GPIO7 RX)
 *   LEDC 0..5 -> PWM0..5 (GPIO0,1,2,3,5,14)
 *   MCPWM 0..2 -> PWM6..8 (GPIO18,19,20)
 */
#define TARGET_NAME             "ESP32C6_LP_MSP_CRSF2_PWM"

#define TARGET_PORT0_BAUD       420000
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT0_RX_BUF     UART_BUF_CRSF_SIZE
#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       420000
#define TARGET_PORT1_TX         6
#define TARGET_PORT1_RX         7
#define TARGET_PORT1_RX_BUF     UART_BUF_CRSF_SIZE

#define TARGET_MSP_PORT         (-1)      /* MSP input lives on the LP UART */
#define TARGET_CRSF_PORT        0         /* receiver link */
#define TARGET_CRSF_ESC_PORT    1         /* ESC telemetry link */
#define TARGET_CRSF_TELEMETRY   1
#define TARGET_IBUS_PORT        (-1)
#define TARGET_IBUS_MASTER      0
#define TARGET_RC_SOURCE_CRSF   1
#define TARGET_RC_SOURCE_IBUS   0
#define TARGET_RC_FAILSAFE_MS   100
#define TARGET_PWM_FAILSAFE_US  1500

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
#define TARGET_PWM_CHANNELS     TARGET_OUTPUT_SLOT_COUNT
#define TARGET_PWM_MIN_US       1000
#define TARGET_PWM_MAX_US       2000

#define TARGET_ARM_CHANNEL      5         /* 1-based CRSF channel */
#define TARGET_ARM_THRESHOLD_US 1500
#define TARGET_THROTTLE_CHANNEL 3         /* 1-based CRSF channel */

/* Build-time ESC type. 0 = unidirectional (zero 1000 us),
 * 1 = bidirectional (zero/neutral 1500 us). */
#define TARGET_ESC_BIDIRECTIONAL 0
#define TARGET_THROTTLE_ZERO_US  (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
#define TARGET_PWM_SAFE_US       TARGET_THROTTLE_ZERO_US

/* PWM index -> 1-based CRSF channel; channel 5 is ARM, not an output. */
#define TARGET_PWM_CHANNEL_MAP   { 1, 2, 3, 4, 6, 7, 8, 9, 10 }

#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM)

/* ESP32-C6 CRSF receiver + IBUS ESC master + MSP airspeed + 9 PWM:
 *   LP UART  <- MSP airspeed (RX GPIO4, TX disabled)
 *   UART0    <-> receiver CRSF (420000, GPIO16 TX / GPIO17 RX)
 *   UART1    <-> IBUS ESC chain (115200, GPIO6 TX / GPIO7 RX)
 *   LEDC 0..5 -> PWM0..5 (GPIO0,1,2,3,5,14)
 *   MCPWM 0..2 -> PWM6..8 (GPIO18,19,20)
 */
#define TARGET_NAME             "ESP32C6_LP_MSP_CRSF_IBUS_PWM"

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
#define TARGET_RC_FAILSAFE_MS   100
#define TARGET_PWM_FAILSAFE_US  1500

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
#define TARGET_PWM_CHANNELS     TARGET_OUTPUT_SLOT_COUNT
#define TARGET_PWM_MIN_US       1000
#define TARGET_PWM_MAX_US       2000

#define TARGET_ARM_CHANNEL      5
#define TARGET_ARM_THRESHOLD_US 1500
#define TARGET_THROTTLE_CHANNEL 3

#define TARGET_ESC_BIDIRECTIONAL 0
#define TARGET_THROTTLE_ZERO_US  (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
#define TARGET_PWM_SAFE_US       TARGET_THROTTLE_ZERO_US

#define TARGET_PWM_CHANNEL_MAP   { 1, 2, 3, 4, 6, 7, 8, 9, 10 }

#elif defined(CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM)

/* ESP32-C6 IBUS receiver slave + IBUS ESC master + MSP airspeed + 9 PWM:
 *   LP UART  <- MSP airspeed (RX GPIO4, TX disabled)
 *   UART0    <- receiver SERVO (32-byte frames) OR SENSOR (4-byte requests)
 *               through two 1N4148 active-low OR diodes into GPIO17;
 *               UART0 TX GPIO16 (open drain) only drives the SENSOR bus
 *   UART1    <-> ESC IBUS (115200, GPIO6 TX / GPIO7 RX, open drain)
 *   LEDC 0..5 -> PWM0..5 (GPIO0,1,2,3,5,14)
 *   MCPWM 0..2 -> PWM6..8 (GPIO18,19,20)
 */
#define TARGET_NAME             "ESP32C6_LP_MSP_IBUS2_PWM"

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

#define TARGET_RC_FAILSAFE_MS   100
#define TARGET_PWM_FAILSAFE_US  1500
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
#define TARGET_PWM_CHANNELS     TARGET_OUTPUT_SLOT_COUNT
#define TARGET_PWM_MIN_US       1000
#define TARGET_PWM_MAX_US       2000
#define TARGET_ARM_CHANNEL      5
#define TARGET_ARM_THRESHOLD_US 1500
#define TARGET_THROTTLE_CHANNEL 3
#define TARGET_ESC_BIDIRECTIONAL 0
#define TARGET_THROTTLE_ZERO_US  (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
#define TARGET_PWM_SAFE_US       TARGET_THROTTLE_ZERO_US
#define TARGET_PWM_CHANNEL_MAP   { 1, 2, 3, 4, 6, 7, 8, 9, 10 }

#elif defined(CONFIG_TARGET_ESP32C6)

/* ESP32-C6 generic instance (previous default, kept for comparison):
 *   UART0 <- MSP airspeed (115200), UART1 -> CRSF/IBUS (420000)
 */
#define TARGET_NAME             "ESP32C6"

#define TARGET_PORT0_BAUD       115200
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT0_RX_BUF     UART_BUF_MSP_SIZE
#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       420000
#define TARGET_PORT1_TX         8
#define TARGET_PORT1_RX         9
#define TARGET_PORT1_RX_BUF     UART_BUF_CRSF_SIZE

#define TARGET_MSP_PORT         0
#define TARGET_CRSF_PORT        1
#define TARGET_CRSF_ESC_PORT    (-1)
#define TARGET_IBUS_PORT        1
#define TARGET_IBUS_MASTER      0
#define TARGET_RC_SOURCE_CRSF   0
#define TARGET_RC_SOURCE_IBUS   0

#define TARGET_LP_UART          0

#elif defined(TARGET_STM32F401)

/* STM32F401/F411: USART1 <- MSP (115200), USART2 -> CRSF/IBUS (420000) */
#define TARGET_NAME             "STM32F401"

#define TARGET_PORT0_BAUD       115200
#define TARGET_PORT0_TX         9         /* PA9  */
#define TARGET_PORT0_RX         10        /* PA10 */
#define TARGET_PORT0_RX_BUF     UART_BUF_MSP_SIZE
#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       420000
#define TARGET_PORT1_TX         2         /* PA2  */
#define TARGET_PORT1_RX         3         /* PA3  */
#define TARGET_PORT1_RX_BUF     UART_BUF_CRSF_SIZE

#define TARGET_MSP_PORT         0
#define TARGET_CRSF_PORT        1
#define TARGET_CRSF_ESC_PORT    (-1)
#define TARGET_IBUS_PORT        1
#define TARGET_IBUS_MASTER      0
#define TARGET_RC_SOURCE_CRSF   0
#define TARGET_RC_SOURCE_IBUS   0

#define TARGET_LP_UART          0

#else

#error "No TARGET selected (define CONFIG_TARGET_* or TARGET_STM32F401)"

#endif

/*
 * Third HP UART (logical port 2) defaults.  No target enables it: ESP32-C6
 * has two HP UART controllers (SOC_UART_HP_NUM == 2), and the third serial
 * controller is the LP UART (logical port 3).
 * The pins are unassigned; a target that enables the port must also set them.
 */
#ifndef TARGET_PORT2_ENABLE
#define TARGET_PORT2_ENABLE     0
#endif
#ifndef TARGET_PORT2_BAUD
#define TARGET_PORT2_BAUD       115200
#endif
#ifndef TARGET_PORT2_TX
#define TARGET_PORT2_TX         (-1)
#endif
#ifndef TARGET_PORT2_RX
#define TARGET_PORT2_RX         (-1)
#endif
#ifndef TARGET_PORT2_RX_BUF
#define TARGET_PORT2_RX_BUF     UART_BUF_MSP_SIZE
#endif
#ifndef TARGET_PORT2_TX_BUF
#define TARGET_PORT2_TX_BUF     0
#endif
#ifndef TARGET_PORT2_OPEN_DRAIN
#define TARGET_PORT2_OPEN_DRAIN 0
#endif

/*
 * Number of entries in TARGET_PWM_CHANNEL_MAP.  It equals the build-time PWM
 * count; no target grows its output pool at runtime.
 */
#ifdef TARGET_PWM_CHANNELS
#ifndef TARGET_PWM_CHANNEL_MAP_COUNT
#define TARGET_PWM_CHANNEL_MAP_COUNT TARGET_PWM_CHANNELS
#endif
#endif
