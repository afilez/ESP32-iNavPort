# UART Manager — 平台抽象层

## OVERVIEW
UART 管理层负责双平台 (ESP32-C6 / STM32F401) 的平台相关 UART 操作。
`uart_manager.c` 包含完整的双平台实现。
端口是资源，协议在构建期绑定；端口模型见 `docs/hardware_design.md`。

## STRUCTURE
```
uart/
├── uart_manager.h  # UART 操作 API 声明
├── uart_manager.c  # 双平台实现 (ESP-IDF / STM32 HAL)
└── uart_config.h   # 缓冲区大小
../target_config.h  # 构建期端口/协议绑定
```

## WHERE TO LOOK
| Task | Location |
|------|----------|
| API 声明 | `uart_manager.h` |
| 双平台实现 | `uart_manager.c` (`#ifdef TARGET_`) |
| 端口绑定 | `../target_config.h`（协议/引脚/波特率） |
| 缓冲区常量 | `uart_config.h` |

## CONVENTIONS (UART 特有)
| Pattern | Rule | Example |
|---------|-------|---------|
| ESP32-C6 | ESP-IDF driver/uart.h | `uart_param_config()`, `uart_driver_install()` |
| STM32 | `hal_uart.h` | `halUartWrite()`, `halUartRead()` |
| 端口号 | `0..2`，与协议解耦 | 绑定由构建期配置决定 |

## CRITICAL RULES
- **入口点**: `uartInit()` 按 TARGET 绑定初始化端口；未绑定的协议访问器返回 0
- **写操作**: `uartWrite*()` 返回写入字节数
- **读操作**: `uartRead*()` 返回读取字节数或 0 (错误/超时)
- **端口模型**: 0..2 均为业务口；协议绑定属构建期配置，运行期不切换
- **当前实现状态**: ESP32-C6 实例 `ESP32C6_LP_MSP_0_IBUS` 使用 UART0（IBUS）+ LP UART（MSP RX）；`ESP32C6_LP_MSP_CRSF2_PWM` 使用 UART0（接收机 CRSF）、UART1（电调 CRSF）+ LP UART（MSP RX）；`ESP32C6_LP_MSP_CRSF_IBUS_PWM` 使用 UART0（接收机 CRSF）、UART1（电调 IBUS 主站）+ LP UART（MSP RX）；STM32 使用 USART1/USART2，USART6 尚未实现
- **控制台**: 仅 debug 构建存在，不占业务端口；本实例走 USB Serial/JTAG
- **平台切换**: 通过 `#ifdef TARGET_ESP32C6` / `#elif defined(TARGET_STM32F401)` 条件编译
