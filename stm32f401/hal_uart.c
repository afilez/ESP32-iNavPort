/*
 * STM32F401 UART HAL implementation using STM32 HAL drivers.
 *
 * Uses STM32F4xx HAL library for UART configuration and operations.
 * This file must be compiled with CMSIS and HAL headers available.
 */

#include "../hw/hal_uart.h"

#include <string.h>

/* STM32 HAL includes - these must be available from STM32CubeF4 package:
 *   - STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal.h
 *   - STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_uart.h
 *   - CMSIS/Device/ST/STM32F4xx/Include/system_stm32f4xx.h
 */

/* Define HAL types if not available (bare-metal fallback) */
#ifndef HAL_UART_InitTypeDef
typedef struct {
    uint32_t BaudRate;
    uint32_t WordLength;
    uint32_t StopBits;
    uint32_t Parity;
    uint32_t Mode;
    uint32_t HwFlowCtl;
    uint32_t OverSampling;
} uart_config_hal_t;
#else
typedef HAL_UART_InitTypeDef uart_config_hal_t;
#endif

/* STM32 UART handle - platform implementation pointer */
typedef struct {
    uart_config_hal_t Init;
    UART_HandleTypeDef *Handle;
} UartHandle;

static UartHandle s_handles[5]; /* Support up to 5 UART periph */

/* UART peripheral base addresses for STM32F401 */
#define UART1_BASE  0x40011000UL
#define UART2_BASE  0x40004400UL

/* STM32 peripheral enable bits */
#define RCC_APB2EN_UART1  (1U << 4)
#define RCC_APB1EN_UART2  (1U << 17)

#ifdef STM32_HAL_AVAILABLE

/* External STM32 HAL declarations */
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;

bool halUartCreate(uart_num_t num, const uart_config_t *cfg) {
    UART_HandleTypeDef *huart = NULL;
    
    switch (num) {
    case UART_NUM_0:
        huart = &huart1;
        RCC->APB2ENR |= RCC_APB2EN_UART1;
        break;
    case UART_NUM_1:
    case UART_NUM_2:
        huart = &huart2;
        RCC->APB1ENR |= RCC_APB1EN_UART2;
        break;
    default:
        return false;
    }
    
    huart->Init.BaudRate = cfg->baud_rate;
    huart->Init.WordLength = (cfg->data_bits == 8) ? UART_WORDLENGTH_8B : UART_WORDLENGTH_9B;
    huart->Init.StopBits = UART_STOPBITS_1;
    huart->Init.Parity = (cfg->parity == 0) ? UART_PARITY_DISABLE : UART_PARITY_ENABLE;
    huart->Init.Mode = UART_MODE_TX_RX;
    huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart->Init.OverSampling = UART_OVERSAMPLING_16;
    
    if (HAL_UART_Init(huart) != HAL_OK) {
        return false;
    }
    
    /* Configure pins using HAL_GPIO_Init */
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    switch (num) {
    case UART_NUM_0:
        __HAL_RCC_GPIOA_CLK_ENABLE();
        GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3; /* PA2=T1, PA3=RX */
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_PULLUP;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
        break;
    case UART_NUM_1:
    case UART_NUM_2:
        __HAL_RCC_GPIOA_CLK_ENABLE();
        GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_10; /* PA9=TX, PA10=RX */
        GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
        break;
    }
    
    return true;
}

int halUartWrite(uart_num_t num, const uint8_t *data, size_t len) {
    UART_HandleTypeDef *huart = NULL;
    
    switch (num) {
    case UART_NUM_0: huart = &huart1; break;
    case UART_NUM_1:
    case UART_NUM_2: huart = &huart2; break;
    default: return 0;
    }
    
    if (HAL_UART_Transmit(huart, (uint8_t *)data, len, 1000) != HAL_OK) {
        return 0;
    }
    
    return (int)len;
}

int halUartRead(uart_num_t num, uint8_t *buf, size_t bufLen, int timeoutMs) {
    UART_HandleTypeDef *huart = NULL;
    
    switch (num) {
    case UART_NUM_0: huart = &huart1; break;
    case UART_NUM_1:
    case UART_NUM_2: huart = &huart2; break;
    default: return 0;
    }
    
    /* HAL_UART_Receive is blocking - timeout in ms converted to ticks internally */
    if (HAL_UART_Receive(huart, buf, bufLen, timeoutMs) != HAL_OK) {
        return 0;
    }
    
    return bufLen; /* If we got here, we received bufLen bytes */
}

void halUartDeinit(uart_num_t num) {
    UART_HandleTypeDef *huart = NULL;
    
    switch (num) {
    case UART_NUM_0: huart = &huart1; HAL_UART_DeInit(huart); break;
    case UART_NUM_1:
    case UART_NUM_2: huart = &huart2; HAL_UART_DeInit(huart); break;
    default: return;
    }
}

#else /* STM32_HAL_AVAILABLE not defined - stub implementation */

/* Stub implementation for bare-metal without STM32 HAL */
bool halUartCreate(uart_num_t num, const uart_config_t *cfg) {
    (void)num; (void)cfg;
    return false;
}

int halUartWrite(uart_num_t num, const uint8_t *data, size_t len) {
    (void)num; (void)data; (void)len;
    return 0;
}

int halUartRead(uart_num_t num, uint8_t *buf, size_t bufLen, int timeoutMs) {
    (void)num; (void)buf; (void)bufLen; (void)timeoutMs;
    return 0;
}

void halUartDeinit(uart_num_t num) {
    (void)num;
}

#endif /* STM32_HAL_AVAILABLE */
