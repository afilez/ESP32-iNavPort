/*
 * Target FC_C6_GY87.
 *
 * ESP32-C6 FC_C6_GY87, unified header layout (docs/fc/s3-platform-float-kernel-plan.md
 * §3.3.2): USB up, component side to the viewer, digital column top to bottom.
 *   pin 1/2  UART0 TX/RX   GPIO16 / GPIO17
 *   pin 3/4  ADC1 CH0/CH1  GPIO0  / GPIO1  (logical ADC channels 1 and 2)
 *   pin 5/6  I2C SCL/SDA   GPIO2  / GPIO3   (400 kHz)
 *   pin 7/8  LP UART RX/TX GPIO4  / GPIO5  (duplex byte path; GPIO5 is not a
 *            default PWM slot here)
 *   pin 9    UART1 TX + default PWM GPIO6
 *   pin 10   UART1 RX + default PWM GPIO7
 *   right    PWM0..4        GPIO20, 19, 18, 14, 9
 *   WS2812   GPIO8, status LED GPIO15
 * Protocol is not part of the layout: any UART role is bound at runtime.
 */

#pragma once

#define TARGET_NAME             "FC_C6_GY87"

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
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT0_RX_BUF     UART_BUF_CRSF_SIZE

#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       9600
#define TARGET_PORT1_TX         6
#define TARGET_PORT1_RX         7
#define TARGET_PORT1_RX_BUF     UART_BUF_GNSS_SIZE

#define TARGET_MSP_PORT         (-1)
#define TARGET_CRSF_PORT        0
#define TARGET_CRSF_ESC_PORT    (-1)
#define TARGET_CRSF_TELEMETRY   1
#define TARGET_IBUS_PORT        (-1)
#define TARGET_IBUS_MASTER      0
#define TARGET_RC_SOURCE_CRSF   1
#define TARGET_MAX_RC_COUNT     2   /* primary + back-up receiver instance */
#define TARGET_MANUAL_MIXER     1   /* FC: RC -> axes -> mixer; 0 = passthrough */

#define TARGET_I2C_PORT         0
#define TARGET_I2C_SDA          3
#define TARGET_I2C_SCL          2
#define TARGET_I2C_HZ           400000


#define TARGET_LP_UART          1
#define TARGET_LP_UART_BAUD     115200
#define TARGET_LP_UART_TX       5         /* capability: C6 LP UART default TX pad */
#define TARGET_LP_UART_TX_ENABLE 1        /* claim the pad: LP duplex byte path */
#define TARGET_LP_UART_RX       4         /* C6 LP UART default RX pad */

/*
 * Default PWM request candidates.  Pins 0/1 and 6/7 are also ADC/UART
 * capabilities; pin_plan resolves the runtime owner by priority (UART > ADC >
 * motor > servo).  The table itself is never rewritten when ADC or UART is
 * enabled or disabled.
 */
#define TARGET_OUTPUT_SLOTS { \
    { 20, OUTPUT_DOMAIN_MOTOR, 0, 0 }, \
    { 19, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 18, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 14, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  9, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  0, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  1, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  6, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  7, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
}
#define TARGET_OUTPUT_SLOT_COUNT 9
#define TARGET_MOTOR_OUTPUT_COUNT 1

/* ch5 is ARM and is skipped, as on the existing targets.  The map follows the
 * nine default candidate slots above, not the old seven. */
#define TARGET_PWM_CHANNEL_MAP  { 1, 2, 3, 4, 6, 7, 8, 9, 10 }

/*
 * ADC capability: logical ADC channel -> physical GPIO and ESP32 ADC1
 * hardware channel.  "1"/"2" are logical inputs, not ADC unit numbers; both
 * C6 pins are ADC1 channels.  ADC2 is deliberately absent.
 */
#define ADC_CHANNEL_1_PIN          0
#define ADC_CHANNEL_1_UNIT         0   /* HAL_ADC_UNIT_1 */
#define ADC_CHANNEL_1_ADC_CHANNEL  0   /* ADC1_CH0 */
#define ADC_CHANNEL_2_PIN          1
#define ADC_CHANNEL_2_UNIT         0
#define ADC_CHANNEL_2_ADC_CHANNEL  1   /* ADC1_CH1 */

/* Parameter-table defaults (main/config/param_defaults.c). */
#define TARGET_VBAT_ADC_CHANNEL_DEFAULT     1
#define TARGET_CURRENT_ADC_CHANNEL_DEFAULT  2
#define TARGET_VBAT_METER_TYPE_DEFAULT      1   /* VOLTAGE_SENSOR_ADC */
#define TARGET_CURRENT_METER_TYPE_DEFAULT   1   /* CURRENT_SENSOR_ADC */

/* GPIO8 drives the WS2812 DIN net (strip); GPIO15 is the discrete status LED. */
#define TARGET_LED_STRIP_GPIO   8
#define TARGET_STATUS_LED_GPIO  15

/*
 * Candidate S output model.  Candidate count (12) is independent from the
 * active hardware PWM cap (12) and the frozen legacy TARGET_OUTPUT_SLOTS.
 * GPIO15 status LED and I2C GPIO2/3 are statically excluded; UART0 GPIO16/17
 * stay absent until PWM output capability is confirmed.
 */
#define TARGET_OUTPUT_MODEL_CANDIDATE_S 1
#define TARGET_MOTOR_PWM_HZ 400
#define TARGET_OUTPUT_CANDIDATE_COUNT 12
/*
 * virtualTimer groups the 12 candidates by output-resource conflict class
 * (reporting and timer-purpose scope; allocation order is unchanged):
 * T0={S1}, T1={S2..S5}, T2={S6,S7} (ADC), T3={S8} (LED), T4={S9,S10}
 * (LP UART RX/TX), T5={S11,S12} (UART1 TX/RX).
 */
#define TARGET_OUTPUT_CANDIDATES { \
    { 20, OUTPUT_CANDIDATE_CAP_PWM, 0, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    { 19, OUTPUT_CANDIDATE_CAP_PWM, 1, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    { 18, OUTPUT_CANDIDATE_CAP_PWM, 1, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    { 14, OUTPUT_CANDIDATE_CAP_PWM, 1, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  9, OUTPUT_CANDIDATE_CAP_PWM, 1, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  0, OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC, 2, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  1, OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC, 2, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  8, OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_LED_STRIP, 3, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO | \
          OUTPUT_CANDIDATE_USE_LED }, \
    {  4, OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX, 4, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  5, OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX, 4, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  6, OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX, 5, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  7, OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX, 5, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
}
