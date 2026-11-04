# SENSOR CONVERTER — 三向协议桥（2 路传感器输入 + 1 路接收机输出）

## OVERVIEW
三向协议桥：两路传感器输入（空速计、外接传感器/电调数传链）与一路接收机遥测输出。端口与协议解耦，协议在运行时配置；协议集合开放，不限于已实现项。双平台: ESP32-C6 (ESP-IDF) / STM32F401/F411 (bare-metal)。

## KEY STACKS
- C11, FreeRTOS (ESP32-C6), ARM Cortex-M4 (STM32F401/F411)
- 构建: ESP-IDF CMake (ESP32-C6), 独立 CMake (STM32F401/F411)
- 串口: 3 个 UART 资源（2 HP + 1 LP），协议运行时配置；当前实现含 MSP、CRSF、IBUS、SBUS

## HARDWARE LIMITS
Board on the bench: **ESP32-C6FH4** (QFN32), single HP RISC-V core + LP core, 160 MHz.
Verified with `esptool.py flash_id` on 2026-10-27; do not quote the bare
"4 MB / 512 KB" numbers without the qualifiers below.

| Layer | Value | Note |
|---|---|---|
| Flash (chip) | 4 MiB in-package | `ESP32-C6FH4`; `Detected flash size: 4MB` |
| Flash (declared) | 2 MiB | `sdkconfig:608`, stale; the upper 2 MiB is unreachable until raised to `FLASHSIZE_4MB` |
| Flash (allocated) | 1.0625 MiB | bootloader 32 KiB, table 4 KiB, nvs 24 KiB, phy 4 KiB, factory 1 MiB; `0x110000-0x400000` is free |
| SRAM (chip) | 512 KiB HP + 16 KiB LP | no PSRAM support |
| SRAM (app usable) | **441.5 KiB** | `0x40800000-0x4086E610`; the last 70.5 KiB serves the 2nd-stage bootloader; IRAM and DRAM share the pool |
| SRAM (LP) | 8 KiB reserved + ~8 KiB free | `CONFIG_ULP_COPROC_RESERVE_MEM=8192` is already full |
| MMU | flash-mapping only, 256 entries, 32 KiB page | `CONFIG_MMU_PAGE_SIZE=0x8000` gives an 8 MiB window; no paging/swap/PSRAM |
| Serial ports | 2 HP UART + 1 LP UART | HP FIFO 128 B, LP FIFO 16 B; UART0 is console by default but is freed by `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG` |
| UART invert | supported on HP and LP | `uart_set_line_inverse()` with `UART_SIGNAL_RXD_INV` / `UART_SIGNAL_TXD_INV`; SBUS needs no external inverter |

Planned but not active: **ESP32-S3FH4R2 SuperMini**. See
`docs/esp32s3_supermini_platform.md`. Do not add `esp32s3/`, a new `TARGET_*`
or a Kconfig choice until the board is on the bench and the C6 target passes its
own acceptance gate.

## STRUCTURE (non-obvious only)
```
sensor_converter/              # 项目根
├── hw/                        # 硬件抽象层 (uart, platform 定义)
├── main/                      # 共享应用层 (protocol/bridge/uart/target 绑定)
├── esp32c6/                   # ESP32-C6 实现 (ESP-IDF driver + lp_core 程序)
├── stm32f401/                 # STM32F401/F411 实现 (裸机/启动代码)
└── docs/                      # 硬件设计文档
```

## CODE NAVIGATION
查找符号（函数/类型/宏定义）、调用关系、影响面时，**优先使用 `codebase-memory-mcp`**（项目名 `sensor_converter`），而非全仓库 grep：
- 定义/实现定位 → `search_graph`、`get_code_snippet`
- 调用方/被调用方、数据流 → `trace_path`
- 多跳关系与复杂度 → `query_graph`
- 架构/模块划分 → `get_architecture`

索引由 `index_repository` 在本地生成，产物 `.codebase-memory/` 已 gitignore，不属仓库内容。
索引默认排除 `docs/`、`tools/`、`third_party/`、`build*/`：查这些目录仍需 `glob`/`grep`。
索引过期时（大量新提交后）重新执行 `index_repository`。

## WHERE TO LOOK
| Task | Location | Comments |
|------|----------|----------|
| 应用入口 | `main/main.c` | ESP-IDF `app_main()`, CRTF 循环 |
| 协议解析 | `main/protocol/` | msp/, crsf/, ibus/ 各自状态机 |
| 数据桥接 | `main/bridge/` | 按端口角色路由与转换，不绑定协议名 |
| 通道抽象/输出 | `main/rc/` | 协议源 → `rcChannels_t` → 9 PWM/ARM/failsafe |
| UART管理 | `main/uart/uart_manager.*` | 平台条件编译 |
| TARGET 绑定 | `main/target_config.h`, `main/targets/`, `main/Kconfig.projbuild` | 端口/协议/引脚/波特率 |
| LP UART | `esp32c6/lp_uart_msp.*`, `esp32c6/lp_core/` | LP core 程序 + 共享环形缓冲 |
| IBUS 上位机 | `tools/ibus_host/` | 主机扫描/轮询，协议见 `ibus_protocol.py` |
| CRSF 上位机 | `tools/crsf_host/` | 发送 0x16 通道帧，解析 0x0A 空速遥测 |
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

## TARGET NAME MAPPING (2026-11 rename)
TARGET 实例名带角色前缀与平台限定：`FC_C6_*` 是飞控固件，`BRG_*` 是协议桥，
`C6` / `F401` 是平台。`docs/fc/evidence/` 下的历史证据文档仍使用旧名，对照如下：

| 旧名 | 新名 |
|---|---|
| `FC_GY87` | `FC_C6_GY87` |
| `ESP32C6_LP_MSP_0_IBUS` | `BRG_C6_LP_MSP_0_IBUS` |
| `ESP32C6_LP_MSP_CRSF2_PWM` | `BRG_C6_LP_MSP_CRSF2_PWM` |
| `ESP32C6_LP_MSP_CRSF_IBUS_PWM` | `BRG_C6_LP_MSP_CRSF_IBUS_PWM` |
| `ESP32C6_LP_MSP_IBUS2_PWM` | `BRG_C6_LP_MSP_IBUS2_PWM` |
| `ESP32C6`（generic Kconfig 目标） | `BRG_C6_MSP_CRSF` |
| `STM32F401`（无 Kconfig 目标） | `BRG_F401_MSP_CRSF` |

`TARGET_ESP32C6` 与 `TARGET_STM32F401` 仍是平台宏；STM32 目标选择符是
`TARGET_BRG_F401_MSP_CRSF`，它蕴含 `TARGET_STM32F401`。配置文件改名：
`sdkconfig.fc_gy87` -> `sdkconfig.fc_c6_gy87`，`sdkconfig.ibus2` ->
`sdkconfig.brg_c6_lp_msp_ibus2_pwm`。

## PORT MODEL
- 端口是资源（0..2），只有角色（传感器输入/接收机输出）与能力画像
- 协议是独立驱动模块；TARGET 只提供引脚、能力与默认绑定，协议绑定在运行时配置
- TARGET 名编码平台与绑定；当前实例 `BRG_C6_LP_MSP_0_IBUS`：LP UART = MSP 空速输入（仅收，GPIO4），UART0 = IBUS 传感器总线（GPIO16/17，PC 主问、设备答）
- M1 目标 `BRG_C6_LP_MSP_CRSF2_PWM`：LP UART = MSP 空速输入（RX GPIO4，TX 关闭），UART0 = 接收机 CRSF（420000，GPIO16/17），UART1 = 电调 CRSF（420000，GPIO6/7），9 路 PWM 50 Hz（LEDC GPIO0/1/2/3/5/14，MCPWM GPIO18/19/20）
- 新目标 `BRG_C6_LP_MSP_CRSF_IBUS_PWM`：LP UART = MSP 空速输入（RX GPIO4，TX 关闭），UART0 = 接收机 CRSF（420000，GPIO16/17），UART1 = 电调 IBUS 主站链（115200，GPIO6/7），9 路 PWM 50 Hz 引脚同上
- 新目标 `BRG_C6_LP_MSP_IBUS2_PWM`：LP UART = MSP 空速输入（RX GPIO4，TX 关闭）；UART0 = IBUS 接收机从站（GPIO16 开漏仅驱动 SENSOR，GPIO17 经两枚 1N4148 二极管或接收 SERVO + SENSOR）；UART1 = IBUS 电调主站（115200，GPIO6/7，开漏）；9 路 PWM 50 Hz 引脚同上
- 架构 A（仅设计/实现，待台架验证）：SERVO 与 SENSOR 是接收机两个物理独立端口；GPIO17 节点用 10 kΩ 上拉到 3.3 V（禁止 5 V），共地；开漏 TX 不得上拉高驱动
- 绑定需通过能力校验（波特率/FIFO/DMA/半双工/引脚）
- 控制台仅 debug 构建存在，不占业务端口；本实例控制台走 USB Serial/JTAG
- 协议集合开放，已实现项只是当前实例
- 串口配置的持久化形态是 iNav 6.0 `serialConfig_t`：每端口一个 functionMask + 4 个波特率索引（msp/gps/telemetry/peripheral，0=AUTO），由 `main/config/port_config.c` 拥有；`serial_port_N_*` 六个旧参数只是只读镜像，写入被 CLI 与 MSP 拒绝
- `main/uart/serial_port.c` 是运行时 usage 表（identifier/function/handle）：`serialOpen`/`serialClose` 按需打开，`uart_manager` 提供平台 `serialPlatformOpen/Close`；RX 在 `rxInit()` 打开 FUNCTION_RX_SERIAL，CRSF 420000、SBUS 100000 8E2 + RX 反相、IBUS 115200
- `serial` CLI 只改 RAM；`save` 才落盘。LP 端口 3 由 TARGET 固定为 MSP，只读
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
| **iNav 8.0.0（权威基准）** | `/home/felix/Downloads/inav`（`CMakeLists.txt` `project(INAV VERSION 8.0.0)`） |
| iNav 7.1.0-RC1（旧参考，目录名有误导） | `/home/felix/Downloads/inav-6.0` |
| MSP v2 sensor 消息结构 | `src/main/msp/msp_protocol_v2_sensor_msg.h` |
| MSP v2 sensor 命令号 | `src/main/msp/msp_protocol_v2_sensor.h` |
| MSP sensor 命令分发 | `src/main/fc/fc_msp.c` (`mspProcessSensorCommand`) |
| 空速/气压 MSP 驱动 | `src/main/drivers/pitotmeter/pitotmeter_msp.c`, `src/main/drivers/barometer/barometer_msp.c` |
| **iNav Configurator 8.0.1（Outputs/Mixer 页解析基准）** | `/home/felix/Downloads/inav-configurator`（tag `8.0.1`, commit `6f3b20f`）；关键文件 `js/msp/MSPHelper.js`、`tabs/outputs.js`、`js/motorMixerRuleCollection.js`、`js/servoMixerRuleCollection.js` |

> 目录 `inav-6.0` 里的源码实际是 **iNav 7.1.0-RC1**，不是 6.0。
> 以 iNav 8.0 为基准的对照记录见 `docs/fc/msp-conformance.md`、
> `docs/fc/surface-matrix.md`、`docs/fc/inav-msp-cli-alignment.md`。

## KNOWN ISSUES
- iBUS 单线本地回显已在软件层过滤（发送后按长度读回并丢弃）；712 µs 收发切换延时仍未实现。旧实例 TX/RX 分离，不冲突；IBUS2 的 SENSOR 单线依赖立即应答与回显过滤，实际时序待台架验证
- `BRG_C6_LP_MSP_CRSF2_PWM` 已实现 CRSF 0x16 多端口解析/CRC/通道解包与 0x0A 空速遥测，上位机可读到 ASPD；通道到 9 路 PWM、ARM/failsafe 已实现（`main/rc/`），尚未接入 ESC 0x08/0x0C/0x0D 遥测
- CRSF 上位机链路使用 CH340 420k 时偶发 CRC 错误；合法帧仍解码，统计见 `tools/crsf_host` 输出
- `BRG_C6_LP_MSP_CRSF_IBUS_PWM` 的 IBUS 主站已实现地址扫描/类型/测量与链式多帧收集，但尚未在真实富斯电调链上验证；IBUS 数据尚未映射到 CRSF 遥测；CRSF 通道到 9 路 PWM 已实现（`main/rc/rc_output.c`），9 路 PWM 波形已用示波器验证
- `BRG_C6_LP_MSP_IBUS2_PWM` 已实现从站/电调主站/遥测策略/IBUS 通道源，构建通过（bin 0x375d0），7 个主机测试可执行文件全过（含 `ibus_dual_endpoint_tests` 5 项，仅定义新目标宏、不定义 `TEST_MODE`）；硬件台架尚未验证：真实接收机 14/16 通道时序、真实电调链、二极管或波形、failsafe 均待测
- 架构 A 的选择依据是用户示波器观察（接入 C6 后低脉冲多于纯发现流量），本项目未自行做 SERVO/SENSOR 双通道同时抓取；不得据此声称波形已验证
- IBUS2 从站解析 16 通道（14 个 uint16 + 通道 15/16 高半字节），17/18 不解析；收到遥测请求立即应答，无固定 500 µs 延时；ESC 调度为 7 ms 帧、3 ms 请求延时、4 ms 请求超时、100 ms 轮询、500 ms 陈旧超时、300 µs RX 空闲门限
- 本实例 console 已移至 USB Serial/JTAG；STM32 仍由 `_write()` 占用 USART2（业务口）
- LP core 程序当前占满 8192 字节预留区，扩大 LP 程序需同步增大 `CONFIG_ULP_COPROC_RESERVE_MEM`
- RX 采用 10ms 轮询 + 每字节后立即消费完成帧（`mspRxPump()`）；改为中断/DMA 时必须保留“完成即消费”语义，否则会吞掉下一帧的 `$`
- CRC 函数 (`mspCrc8DvbS2`, `crcsfFrameCRC`, `calculate_crc`) 在各模块重复 — 应提取到 `hw/` 工具
- `ibus_api.h` 与 `ibus_protocol.h` 部分函数重复 — 考虑合并
- storage v13 在 r65b LED 块之后追加 32 字节串口块；v9-v12 blob 载入时从六个旧参数一次性重建该块，串口块损坏只重置串口块（不回滚参数/逻辑/LED）
- 串口块与运行时绑定尚未在硬件台架验证；SBUS 反相依赖 C6 的 HP/LP 线路反相能力
