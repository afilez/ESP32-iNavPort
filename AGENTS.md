# SENSOR CONVERTER — 三向协议桥（2 路传感器输入 + 1 路接收机输出）

## OVERVIEW
三向协议桥：两路传感器输入（空速计、外接传感器/电调数传链）与一路接收机遥测输出。端口与协议解耦，协议在构建期绑定；协议集合开放，不限于已实现项。双平台: ESP32-C6 (ESP-IDF) / STM32F401/F411 (bare-metal)。

## KEY STACKS
- C11, FreeRTOS (ESP32-C6), ARM Cortex-M4 (STM32F401/F411)
- 构建: ESP-IDF CMake (ESP32-C6), 独立 CMake (STM32F401/F411)
- 串口: 3 个业务端口，协议在构建期绑定；当前实现含 MSP 115200、CRSF 420000、IBUS 115200

## STRUCTURE (non-obvious only)
```
sensor_converter/              # 项目根
├── hw/                        # 硬件抽象层 (uart, platform 定义)
├── main/                      # 共享应用层 (protocol/bridge/uart/target 绑定)
├── esp32c6/                   # ESP32-C6 实现 (ESP-IDF driver + lp_core 程序)
├── stm32f401/                 # STM32F401/F411 实现 (裸机/启动代码)
└── docs/                      # 硬件设计文档
```

## WHERE TO LOOK
| Task | Location | Comments |
|------|----------|----------|
| 应用入口 | `main/main.c` | ESP-IDF `app_main()`, CRTF 循环 |
| 协议解析 | `main/protocol/` | msp/, crsf/, ibus/ 各自状态机 |
| 数据桥接 | `main/bridge/` | 按端口角色路由与转换，不绑定协议名 |
| UART管理 | `main/uart/uart_manager.*` | 平台条件编译 |
| TARGET 绑定 | `main/target_config.h`, `main/Kconfig.projbuild` | 端口/协议/引脚/波特率 |
| LP UART | `esp32c6/lp_uart_msp.*`, `esp32c6/lp_core/` | LP core 程序 + 共享环形缓冲 |
| IBUS 上位机 | `tools/ibus_host/` | 主机扫描/轮询，协议见 `ibus_protocol.py` |
| 平台抽象 | `hw/` | hal_uart.h (接口), platform.h (宏) |
| 平台实现 | `esp32c6/`, `stm32f401/` | HAL 实现分离 |

## BUILD
```bash
# ESP32-C6
. $IDF_PATH/export.sh
idf.py set-target esp32c6
idf.py build

# STM32F401
mkdir -p stm32f401/build && cd stm32f401/build
cmake ..
make
```

## FLUSH
```bash
# ESP32-C6
idf.py -p /dev/ttyUSB0 flash monitor

# STM32F401
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
  -c "program sensor_converter.elf verify reset exit"
```

## CONVENTIONS (deviations from standard C)
| Pattern | Rule | Example |
|---------|-------|---------|
| 全局/静态变量 | `s_` 前缀 | `s_state`, `s_packet`, `s_sensorData` |
| 函数 | `snake_case` | `mspProcessByte()`, `bridgeMspToCrsfInitialize()` |
| 类型 | `_t` 后缀 | `mspState_t`, `crc8_t`, `hal_uart_config_t` |
| 宏常量 | `UPPER_SNAKE_CASE` | `TARGET_PORT0_BAUD`, `UART_BUF_MSP_SIZE` |
| 枚举值 | `PREFIX_` 前缀 | `MSP_STATE_IDLE`, `CRSF_FRAMETYPE_GPS` |
| 头文件保护 | `#pragma once` | 全部 `.h` 文件 |
| 文件注释 | `/* ... */` 块注释 | 功能说明 + iNav 溯源引用 |
| 错误处理 | init → `bool`, read/write → `int` 字节数 | 失败返回 `false`/`0` |
| 平台切换 | `#ifdef TARGET_ESP32C6` / `#elif` | 各目录按平台分离 |

## PLATFORM ABSTRACTION
```
Protocol Layer (msp/crsf/ibus)
         ↓
uart_manager.c ← #ifdef TARGET_ESP32C6 / TARGET_STM32F401
         ↓
hw/hal_uart.h (接口)
         ↓
esp32c6/hal_uart.c (ESP-IDF)  ←  STM32F401/hal_uart.c (STM32 HAL)
```
`platform_def.h` 自动检测 `CONFIG_TARGET_*` 并 fallback 到 ESP32-C6。

## PORT MODEL
- 端口是资源（0..2），只有角色（传感器输入/接收机输出）与能力画像
- 协议是独立驱动模块，绑定属构建期（TARGET）配置；运行期不切换
- TARGET 名编码平台与绑定；当前实例 `ESP32C6_LP_MSP_0_IBUS`：LP UART = MSP 空速输入（仅收，GPIO4），UART0 = IBUS 传感器总线（GPIO16/17，PC 主问、设备答）
- 绑定需通过能力校验（波特率/FIFO/DMA/半双工/引脚）
- 控制台仅 debug 构建存在，不占业务端口；本实例控制台走 USB Serial/JTAG
- 协议集合开放，已实现项只是当前实例
- 详见 `docs/hardware_design.md`

## CRITICAL RULES
- **平台相关代码必须放在 `hw/`, `esp32c6/`, `stm32f401/`**; `main/` 下不可有直接 `#include "driver/uart.h"` 等平台依赖
- **协议代码不可直接调用平台 UART**; 经 `uart_manager.*` 转发
- **HAL 接口 `hw/hal_uart.h` 是平台无关的**; 所有协议层必须使用此接口
- **CMake 路径**: `main/CMakeLists.txt` 引用 `${CMAKE_SOURCE_DIR}/esp32c6/*.c`，不可省略 `${CMAKE_SOURCE_DIR}/`
- **接收缓冲区**: 各协议驱动需按自身最大帧长配置缓冲区

## REFERENCE SOURCES
| Source | Local path |
|--------|------------|
| iNav 6.0 (协议移植基准) | `/home/felix/Downloads/inav-6.0` |
| MSP v2 sensor 消息结构 | `src/main/msp/msp_protocol_v2_sensor_msg.h` |
| MSP v2 sensor 命令号 | `src/main/msp/msp_protocol_v2_sensor.h` |
| MSP sensor 命令分发 | `src/main/fc/fc_msp.c` (`mspProcessSensorCommand`) |
| 空速/气压 MSP 驱动 | `src/main/drivers/pitotmeter/pitotmeter_msp.c`, `src/main/drivers/barometer/barometer_msp.c` |

## KNOWN ISSUES
- iBUS 半双工单线所需的收发切换延时（实测约 712 µs）未实现；本实例 TX/RX 分离，不冲突
- 本实例 console 已移至 USB Serial/JTAG；STM32 仍由 `_write()` 占用 USART2（业务口）
- LP core 程序当前占满 8192 字节预留区，扩大 LP 程序需同步增大 `CONFIG_ULP_COPROC_RESERVE_MEM`
- RX 采用 10ms 轮询 + 每字节后立即消费完成帧（`mspRxPump()`）；改为中断/DMA 时必须保留“完成即消费”语义，否则会吞掉下一帧的 `$`
- CRC 函数 (`mspCrc8DvbS2`, `crcsfFrameCRC`, `calculate_crc`) 在各模块重复 — 应提取到 `hw/` 工具
- `ibus_api.h` 与 `ibus_protocol.h` 部分函数重复 — 考虑合并
