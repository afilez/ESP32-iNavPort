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
 * for the CRSF receiver. The digital-side 9-pin mapping follows
 * docs/fc/s3-platform-float-kernel-plan.md section 3.3.2: UART1 takes
 * GPIO1/2, I2C takes GPIO3/4, the third HP UART takes GPIO5/6, and GPIO7 is the
 * high-index PWM. The remaining six PWM slots come from the right header
 * GPIO8..GPIO13.
 *
 *   UART0 CRSF receiver   TX GPIO43  RX GPIO44  420000
 *   UART1 GNSS            TX GPIO1   RX GPIO2   9600
 *   I2C                   SCL GPIO3  SDA GPIO4   400 kHz
 *   third HP UART MSP airspeed TX GPIO5 RX GPIO6 115200
 *   PWM0..6 (motor/servo) GPIO9, GPIO10, GPIO11, GPIO12, GPIO13, GPIO8, GPIO7
 *   WS2812 strip          GPIO48 (onboard, not on a header)
 *   Status LED            none (the board has no discrete status LED)
 *
 * The digital-side 9-pin layout is the one in
 * docs/fc/s3-platform-float-kernel-plan.md section 3.3.2: UART0, UART1, I2C,
 * third HP UART, then the high-index PWM on pin 9. The remaining six PWM slots come
 * from the right-side header GPIO8..GPIO13; GPIO7 is the high-index slot.
 *
 * Back-side solder pads are reserved and are not part of this binding:
 * 34/33/21/18/17/16/15/14, 38/37/36/35, 48/47/46/45/42/41/40/39.
 * GPIO48 is the onboard WS2812 DIN; the other pads include JTAG, strapping
 * and PSRAM-related signals and must not be assigned without a board check.
 *
 * GPIO48 requires HAL_WS2812_GPIO_MAX to be raised from 30 in phase 2;
 * until then the strip init returns false.
 */

#pragma once

#define TARGET_NAME             "FC_S3_GY87"

/* iNav USE_SPD_RPM (telemetry/ibus.c:191-193, targets/FYH750, MATEKH743):
 * address 3 (sensor 4) sends ESC mechanical RPM / 100. */
#define USE_SPD_RPM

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
#define TARGET_PORT1_TX         1
#define TARGET_PORT1_RX         2
#define TARGET_PORT1_RX_BUF     UART_BUF_GNSS_SIZE

/* Logical port 2 is the third HP UART on S3 (UART_NUM_2). */
#define TARGET_PORT2_ENABLE     1
#define TARGET_PORT2_BAUD       115200
#define TARGET_PORT2_TX         5
#define TARGET_PORT2_RX         6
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
#define TARGET_I2C_SDA          4
#define TARGET_I2C_SCL          3
#define TARGET_I2C_HZ           400000

/* S3 has no LP UART peripheral. */
#define TARGET_LP_UART          0

#define TARGET_OUTPUT_SLOTS { \
    {  9, OUTPUT_DOMAIN_MOTOR, 0, 0 }, \
    { 10, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 11, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 12, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 13, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  8, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  7, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
}
#define TARGET_OUTPUT_SLOT_COUNT 7
#define TARGET_MOTOR_OUTPUT_COUNT 1

/* ch5 is ARM and is skipped. */
#define TARGET_PWM_CHANNEL_MAP  { 1, 2, 3, 4, 6, 7, 8 }

/*
 * Candidate S output model.  I2C GPIO3/4 are statically excluded and there is
 * no status LED.  LED strip GPIO48, port2 GPIO5/6, UART1 GPIO1/2 and UART0
 * GPIO43/44 stay absent until PWM output capability is confirmed.
 */
#define TARGET_OUTPUT_MODEL_CANDIDATE_S 1
#define TARGET_MOTOR_PWM_HZ 400
#define TARGET_OUTPUT_CANDIDATE_COUNT 7
/*
 * virtualTimer uses the NOGYRO grouping as a prefix for the 7 candidates
 * (reporting only; allocation order is unchanged):
 * T0={S1}, T1={S2..S5}, T2={S6,S7}.
 */
#define TARGET_OUTPUT_CANDIDATES { \
    {  9, OUTPUT_CANDIDATE_CAP_PWM, 0, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    { 10, OUTPUT_CANDIDATE_CAP_PWM, 1, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    { 11, OUTPUT_CANDIDATE_CAP_PWM, 1, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    { 12, OUTPUT_CANDIDATE_CAP_PWM, 1, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    { 13, OUTPUT_CANDIDATE_CAP_PWM, 1, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  8, OUTPUT_CANDIDATE_CAP_PWM, 2, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  7, OUTPUT_CANDIDATE_CAP_PWM, 2, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
}

/*
 * ADC capability is UNKNOWN on this board: no schematic or target evidence
 * maps a GPIO to an ADC input, so no ADC_CHANNEL_n_PIN is defined and the
 * parameter defaults stay NONE.  Do not invent a pin here.
 */
#define TARGET_VBAT_ADC_CHANNEL_DEFAULT     0
#define TARGET_CURRENT_ADC_CHANNEL_DEFAULT  0
#define TARGET_VBAT_METER_TYPE_DEFAULT      0   /* VOLTAGE_SENSOR_NONE */
#define TARGET_CURRENT_METER_TYPE_DEFAULT   0   /* CURRENT_SENSOR_NONE */

#define TARGET_LED_STRIP_GPIO   48
#define TARGET_GPIO_COUNT       49

/* Macros normally provided by targets/esp32c6_common.h, inlined here because
 * this target must not include a C6 header. */
#define TARGET_ARM_CHANNEL      5
#define TARGET_ARM_THRESHOLD_US 1500
#define TARGET_THROTTLE_CHANNEL 3
#define TARGET_ESC_BIDIRECTIONAL 0
#define TARGET_THROTTLE_ZERO_US  (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
#define TARGET_PWM_MIN_US       1000
#define TARGET_PWM_MAX_US       2000
#define TARGET_PWM_CHANNELS     TARGET_OUTPUT_SLOT_COUNT
#define TARGET_MAX_RC_COUNT     2   /* primary + back-up receiver instance */
