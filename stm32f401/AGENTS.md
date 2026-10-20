# STM32F401 平台实现

## OVERVIEW
STM32F401 平台特定代码。包含 UART HAL 实现、启动文件、链接脚本。
独立构建 (不依赖 ESP-IDF)。

## STRUCTURE
```
stm32f401/
├── CMakeLists.txt     # 独立 CMake 构建配置
├── hal_uart.c         # 裸机 UART HAL (寄存器级，无 CMSIS/HAL 依赖)
├── platform.c         # platformInit() + SysTick_Handler + platformDelayMs()
├── startup_stm32f401xc.s  # CMSIS 启动文件 (向量表)
├── system_stm32f4xx.c    # 系统初始化 (时钟/GPIO)
└── linker.ld          # 链接脚本 (64KB RAM, 256KB FLASH)
```

## WHERE TO LOOK
| Task | Location |
|------|----------|
| 构建配置 | `CMakeLists.txt` (STM32Cube HAL 路径) |
| UART HAL | `hal_uart.c` (裸机寄存器级实现) |
| 系统初始化 | `system_stm32f4xx.c` |
| 启动代码 | `startup_stm32f401xc.s` |
| 链接脚本 | `linker.ld` (MEMORY/SECTIONS) |

## CONVENTIONS (STM32 特有)
| Pattern | Rule | Example |
|---------|-------|---------|
| 启动文件 | CMSIS 向量表格式 | `.isr_vector` 段 |
| RAM 布局 | 栈顶 0x20010000 | 64KB 总容量 |
| 链接脚本 | 64KB RAM, 256KB FLASH | `MEMORIES {}` 段 |
| 内存拷贝 | Reset_Handler 手写循环 | `__etext` → `__data_start__`，`.bss` 清零 |
| UART 访问 | 直接寄存器读写 | `USART1_BASE` / `GPIOA_BASE` |

## CRITICAL RULES
- **工具链**: 仅需 `arm-none-eabi-gcc`（由 `toolchain.cmake` 指定），不依赖 CMSIS / STM32Cube HAL
- **构建命令**: `mkdir -p build && cd build && cmake .. && make`
- **输出格式**: 自动输出 `.hex`, `.bin` 文件 (CMake POST_BUILD)
- **平台切换**: 通过 `TARGET_STM32F401` 编译宏启用

## KNOWN ISSUES
- `syscalls.c` 的 `_write()` 输出到 USART2（当前端口 1），与业务端口冲突
- 无 RTT/ITM 输出通道，`printf` 调试会注入遥测链路
