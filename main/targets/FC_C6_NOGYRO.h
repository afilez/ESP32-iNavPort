/*
 * Target FC_C6_NOGYRO.
 *
 * ESP32-C6 20-pin SuperMini layout with no physical sensors and no I2C.
 * Runtime protocol binding is unchanged; only the output model is the fixed
 * S1..S14 candidate pool.  GPIO15 (status LED) is statically excluded and
 * GPIO16/17 are UART0 and deliberately not in the baseline candidate pool.
 * The shared C6 macros are inlined here so esp32c6_common.h and the legacy
 * targets stay unchanged.
 *
 *   UART0 (SBUS RX default)  TX GPIO16 / RX GPIO17   simplex RX uses RX only
 *   UART1                    TX GPIO6  / RX GPIO7
 *   LP UART                  RX GPIO4  / TX GPIO5
 *   ADC logical 1/2          GPIO0 / GPIO1          vbat/current default NONE
 *   PWM candidates S1..S14   20,19,18,14,9,0,1,8,5,4,6,7,2,3
 */

#pragma once

#include "../config/feature_map.h"

#define TARGET_NAME             "FC_C6_NOGYRO"

/* iNav USE_SPD_RPM (telemetry/ibus.c:191-193, targets/FYH750, MATEKH743). */
#define USE_SPD_RPM

/* No target-specific MAG rotation; iNav zero defaults. */
#define TARGET_MAG_ALIGN        0
#define TARGET_MAG_ALIGN_ROLL   0
#define TARGET_MAG_ALIGN_PITCH  0
#define TARGET_MAG_ALIGN_YAW    0

/* Fixed virtual UART ports; no protocol is hard-bound at build time. */
#define TARGET_PORT0_BAUD        100000
#define TARGET_PORT0_TX          16
#define TARGET_PORT0_RX          17
#define TARGET_PORT0_RX_BUF      UART_BUF_SBUS_SIZE

#define TARGET_PORT1_ENABLE      1
#define TARGET_PORT1_BAUD        9600
#define TARGET_PORT1_TX          6
#define TARGET_PORT1_RX          7
#define TARGET_PORT1_RX_BUF      UART_BUF_GNSS_SIZE

#define TARGET_LP_UART           1
#define TARGET_LP_UART_BAUD      115200
#define TARGET_LP_UART_TX        5
#define TARGET_LP_UART_TX_ENABLE 1
#define TARGET_LP_UART_RX        4

#define TARGET_MSP_PORT          (-1)
#define TARGET_CRSF_PORT         (-1)
#define TARGET_CRSF_ESC_PORT     (-1)
#define TARGET_CRSF_TELEMETRY    1
#define TARGET_IBUS_PORT         (-1)
#define TARGET_IBUS_MASTER       0
#define TARGET_MAX_RC_COUNT      2
#define TARGET_MANUAL_MIXER      1

/* Macros normally provided by targets/esp32c6_common.h, inlined here. */
#define TARGET_ARM_CHANNEL       5
#define TARGET_ARM_THRESHOLD_US  1500
#define TARGET_THROTTLE_CHANNEL  3
#define TARGET_ESC_BIDIRECTIONAL 0
#define TARGET_THROTTLE_ZERO_US  (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
#define TARGET_PWM_MIN_US        1000
#define TARGET_PWM_MAX_US        2000

/*
 * Candidate S output model.  The candidate pool is 14 pins while the active
 * hardware PWM channel capacity is 12; the two limits are intentionally
 * separate.  GPIO15 is statically excluded; GPIO2/3 are plain PWM candidates
 * because this target has no I2C support.
 */
#define TARGET_OUTPUT_MODEL_CANDIDATE_S 1
#define TARGET_OUTPUT_CANDIDATE_COUNT   14
/*
 * virtualTimer groups the 14 candidates by output-resource conflict class
 * (reporting and timer-purpose scope; allocation order is unchanged):
 * T0={S1}, T1={S2..S5}, T2={S6,S7} (ADC), T3={S8} (LED), T4={S9,S10}
 * (LP UART RX/TX), T5={S11,S12} (UART1 TX/RX), T6={S13,S14}.
 */
#define TARGET_OUTPUT_CANDIDATES        { \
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
    {  2, OUTPUT_CANDIDATE_CAP_PWM, 6, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
    {  3, OUTPUT_CANDIDATE_CAP_PWM, 6, \
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO }, \
}
#define TARGET_PWM_CHANNELS      12
#define TARGET_MOTOR_PWM_HZ      333

/* Target capabilities: no sensors and no I2C on this TARGET. */
#define TARGET_SENSOR_SUPPORT    0
#define TARGET_I2C_SUPPORT       0

/* Runtime port default overrides (see config/port_config_defaults.h). */
#define TARGET_PORT0_FUNCTION_DEFAULT       PORT_FUNCTION_SERIAL_RX
#define TARGET_PORT0_IS_SERIAL_RX_DEFAULT   1
#define TARGET_PORT0_PROVIDER_DEFAULT       PORT_PROVIDER_SBUS
#define TARGET_PORT1_FUNCTION_DEFAULT       PORT_FUNCTION_NONE
#define TARGET_PORT1_IS_SERIAL_RX_DEFAULT   0
#define TARGET_PORT1_BAUD_DEFAULT           0
#define TARGET_PORT2_FUNCTION_DEFAULT       PORT_FUNCTION_NONE
#define TARGET_PORT2_IS_SERIAL_RX_DEFAULT   0
#define TARGET_PORT2_BAUD_DEFAULT           0
#define TARGET_SERIALRX_PROVIDER_DEFAULT    PORT_PROVIDER_SBUS

#define TARGET_VBAT_ADC_CHANNEL_DEFAULT     0
#define TARGET_CURRENT_ADC_CHANNEL_DEFAULT  0
#define TARGET_VBAT_METER_TYPE_DEFAULT      0
#define TARGET_CURRENT_METER_TYPE_DEFAULT   0

#define TARGET_FEATURE_LED_STRIP_DEFAULT    0
#define TARGET_FEATURE_STATUS_LED_DEFAULT   0
#define TARGET_FEATURE_MASK_DEFAULT \
    (FEATURE_OSD | FEATURE_PWM_OUTPUT_ENABLE | FEATURE_TELEMETRY)

#define TARGET_ACC_HARDWARE_DEFAULT         0
#define TARGET_BARO_HARDWARE_DEFAULT        0
#define TARGET_MAG_HARDWARE_DEFAULT         0
#define TARGET_PITOT_HARDWARE_DEFAULT       0
#define TARGET_RANGEFINDER_HARDWARE_DEFAULT 0
#define TARGET_OPFLOW_HARDWARE_DEFAULT      0

/* ADC capability pins are kept; I2C pins are not defined on this TARGET. */
#define ADC_CHANNEL_1_PIN          0
#define ADC_CHANNEL_1_UNIT         0
#define ADC_CHANNEL_1_ADC_CHANNEL  0
#define ADC_CHANNEL_2_PIN          1
#define ADC_CHANNEL_2_UNIT         0
#define ADC_CHANNEL_2_ADC_CHANNEL  1

#define TARGET_LED_STRIP_GPIO      8
#define TARGET_STATUS_LED_GPIO     15
