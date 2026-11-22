# UART Manager — 平台抽象层

## OVERVIEW
UART 管理层负责双平台 (ESP32-C6 / STM32F401) 的平台相关 UART 操作。
`uart_manager.c` 包含完整的双平台实现。
端口是资源，协议在运行时绑定；端口模型见 `docs/hardware_design.md`。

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
| 端口级 IBUS 写/读 | `uartWriteIBUSPort()`, `uartReadIBUSPort()` |
| TX 缓冲/开漏配置 | `TARGET_PORTx_TX_BUF`；开漏由运行期 `portIsIbus(port)` 判定 |

## IBUS2 端口 API
- `uartWriteIBUSPort(port, data, len)` / `uartReadIBUSPort(port, buf, maxLen,
  timeoutMs)` 接受端口 0/1，并在 C6 上额外接受 LP UART（逻辑端口 3）；
  不存在的端口返回 0。
- 写操作非阻塞：ESP32 实现只调用 `uart_write_bytes()`，不等待 TX done，
  因此从站能在同一主循环拍内应答。
- IBUS2 的 UART0/UART1 均配置 256 字节 TX 缓冲；`initUartPort()` 新增
  `txBufSize` 与 `openDrain` 参数。
- 开漏通过 `gpio_od_enable()` 在 `uart_set_pin()` 之后启用；RX 浮空，依赖外部上拉。
  HP UART 失败只记 `ESP_LOGW`；LP UART 开漏失败则中止打开，不静默降级为推挽。
- `TARGET_PORTx_TX_BUF` 未定义时默认 0（无 TX 缓冲）；不再有 `TARGET_PORTx_OPEN_DRAIN`
  宏，开漏只由运行期 IBUS 端口判定。

## CONVENTIONS (UART 特有)
| Pattern | Rule | Example |
|---------|-------|---------|
| ESP32-C6 | ESP-IDF driver/uart.h | `uart_param_config()`, `uart_driver_install()` |
| STM32 | `hal_uart.h` | `halUartWrite()`, `halUartRead()` |
| 端口号 | `0..3`，与协议解耦 | 0/1 = HP UART；2 = 平台相关（C6 无此口，S3 为 HP UART2 且无 serial row）；3 = C6 LP UART |

## CRITICAL RULES
- **半双工**: 半双工是协议/通讯方式，不是单线物理或芯片原生模式；配置必须接受并传递，普通全双工 UART 可用软件回显/转向实现。见 `docs/fc/uart-half-duplex-design.md`
- **入口点**: `uartInit()` 按 TARGET 绑定初始化端口；未绑定的协议访问器返回 0
- **写操作**: `uartWrite*()` 返回写入字节数
- **读操作**: `uartRead*()` 返回读取字节数或 0 (错误/超时)
- **端口模型**: 逻辑端口 0..3 均为业务口（0/1 = HP UART；2 = 平台相关：C6 无此口，S3 为 HP UART2 且无 serial row；3 = C6 LP UART）；TARGET 只给默认绑定，协议绑定属运行期配置
- **当前实现状态**: `FC_C6_GY87` 使用 UART0、UART1 + LP UART（逻辑端口 3，出厂默认 MSP RX 115200，运行时可绑定任意受支持功能）；STM32 平台源码保留但没有 target selector
- **控制台**: 由 `fcMain()` 无条件初始化，走 USB Serial/JTAG，不占业务端口；与优化等级（当前 `-O2`）无关
- **平台切换**: 通过 `#ifdef TARGET_ESP32C6` / `#elif defined(TARGET_STM32F401)` 条件编译
