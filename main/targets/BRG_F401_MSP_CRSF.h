/*
 * Target BRG_F401_MSP_CRSF (bare-metal, not a Kconfig choice).
 *
 * STM32F401/F411: USART1 <- MSP (115200), USART2 -> CRSF/IBUS (420000)
 */

#pragma once

#define TARGET_NAME             "BRG_F401_MSP_CRSF"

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
