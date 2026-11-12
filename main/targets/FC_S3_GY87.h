/*
 * Target FC_S3_GY87.
 *
 * ESP32-S3 SuperMini role binding, equivalent in role to FC_C6_GY87:
 * CRSF receiver, GNSS, MSP airspeed, I2C IMU, PWM outputs and WS2812 strip.
 *
 * Pin choice uses the measured header order in
 * docs/esp32s3_supermini_platform.md section 1.1 and the ESP32-S3 UART0 IOMUX
 * defaults U0TXD=GPIO43 / U0RXD=GPIO44
 * (components/soc/esp32s3/include/soc/uart_pins.h:23-24): the silkscreened
 * TX/RX pads are UART0. The console runs on USB Serial/JTAG, so UART0 is free
 * for the CRSF receiver and GPIO1/GPIO2 stay in the PWM pool, giving 7 slots.
 *
 * This is the SuperMini bring-up binding, not the unified PCB layout of
 * docs/fc/s3-platform-float-kernel-plan.md section 3.3.2, which is a separate
 * design; this header does not mirror it.
 *
 *   UART0 CRSF receiver   TX GPIO43  RX GPIO44  420000
 *   UART1 GNSS            TX GPIO3   RX GPIO4   9600
 *   I2C                   SCL GPIO5  SDA GPIO6  400 kHz
 *   UART2 MSP airspeed    TX GPIO7   RX GPIO8   115200
 *   PWM0..6 (motor/servo) GPIO9, GPIO10, GPIO11, GPIO12, GPIO13, GPIO1, GPIO2
 *   WS2812 strip          GPIO48 (onboard, not on a header)
 *   Status LED            none (the board has no discrete status LED)
 *
 * GPIO48 requires HAL_WS2812_GPIO_MAX to be raised from 30 in phase 2;
 * until then the strip init returns false. No code runs yet in phase 1.
 */

#pragma once

#define TARGET_NAME             "FC_S3_GY87"

/* No target-specific MAG rotation: these are iNav's zero defaults, not a
 * measured install angle.  align_mag is the 90-degree enum; the three angles
 * are centi-degrees. */
#define TARGET_MAG_ALIGN        0
#define TARGET_MAG_ALIGN_ROLL   0
#define TARGET_MAG_ALIGN_PITCH  0
#define TARGET_MAG_ALIGN_YAW    0

#define TARGET_PORT0_BAUD       420000
#define TARGET_PORT0_TX         43
#define TARGET_PORT0_RX         44
#define TARGET_PORT0_RX_BUF     UART_BUF_CRSF_SIZE

#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       9600
#define TARGET_PORT1_TX         3
#define TARGET_PORT1_RX         4
#define TARGET_PORT1_RX_BUF     UART_BUF_GNSS_SIZE

/* Logical port 2 is the third HP UART on S3 (UART_NUM_2). */
#define TARGET_PORT2_ENABLE     1
#define TARGET_PORT2_BAUD       115200
#define TARGET_PORT2_TX         7
#define TARGET_PORT2_RX         8
#define TARGET_PORT2_RX_BUF     UART_BUF_MSP_SIZE

#define TARGET_MSP_PORT         2
#define TARGET_CRSF_PORT        0
#define TARGET_CRSF_ESC_PORT    (-1)
#define TARGET_CRSF_TELEMETRY   1
#define TARGET_IBUS_PORT        (-1)
#define TARGET_IBUS_MASTER      0
#define TARGET_RC_SOURCE_CRSF   1
#define TARGET_MANUAL_MIXER     1

#define TARGET_I2C_PORT         0
#define TARGET_I2C_SDA          6
#define TARGET_I2C_SCL          5
#define TARGET_I2C_HZ           400000

/* S3 has no LP UART peripheral. */
#define TARGET_LP_UART          0

#define TARGET_OUTPUT_SLOTS { \
    {  9, OUTPUT_DOMAIN_MOTOR, 0, 0 }, \
    { 10, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 11, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 12, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 13, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  1, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  2, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
}
#define TARGET_OUTPUT_SLOT_COUNT 7
#define TARGET_MOTOR_OUTPUT_COUNT 1

/* ch5 is ARM and is skipped. */
#define TARGET_PWM_CHANNEL_MAP  { 1, 2, 3, 4, 6, 7, 8 }

#define TARGET_LED_STRIP_GPIO   48
#define TARGET_GPIO_COUNT       49

/* Macros normally provided by targets/esp32c6_common.h, inlined here because
 * this target must not include a C6 header. */
#define TARGET_ARM_CHANNEL      5
#define TARGET_ARM_THRESHOLD_US 1500
#define TARGET_THROTTLE_CHANNEL 3
#define TARGET_ESC_BIDIRECTIONAL 0
#define TARGET_THROTTLE_ZERO_US  (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
#define TARGET_PWM_SAFE_US       TARGET_THROTTLE_ZERO_US
#define TARGET_PWM_MIN_US       1000
#define TARGET_PWM_MAX_US       2000
#define TARGET_RC_FAILSAFE_MS   100
#define TARGET_PWM_FAILSAFE_US  1500
#define TARGET_PWM_CHANNELS     TARGET_OUTPUT_SLOT_COUNT
#define TARGET_MAX_RC_COUNT     2   /* primary + back-up receiver instance */
