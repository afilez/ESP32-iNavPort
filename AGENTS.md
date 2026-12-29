# ESP32-iNavPort — ESP32-C6 飞控固件

## 首要原则（先于一切）

本项目现有代码是 AI 生成的“屎山”。旧有代码、旧有结构、旧有默认值、旧有注释全部不可信。任何问题，默认就是这些代码/发明的错，不是外部、不是用户、不是硬件、不是工具。

用户提出问题后，第一件事不是分析现有代码“哪里算错了”，而是先看 iNav 8.0（权威基准）在同一功能/结构上是怎么做的——即“iNav 如何不是屎”。先建立基准的正确形状，再回头判定项目多出了什么、改坏了什么、发明了什么，然后按基准还原。

禁止：
- 先给现有代码找补丁、找性能/存储/兼容借口；
- 先怀疑 Configurator/上位机/版本/DevTools/环境/硬件/用户配置；
- 先分析“屎的成分”而不先看基准。

## CODE NAVIGATION（符号查询强制优先）
查找任何符号（函数/类型/宏/变量定义与引用）、调用关系、数据流、影响面、架构时，**必须首先使用 `codebase-memory-mcp`**（项目名 `ESP32-iNavPort`）；`grep`/`glob` 仅用于索引未覆盖的路径或 MCP 不可用时：
- 定义/实现定位 → `search_graph`、`get_code_snippet`
- 调用方/被调用方、数据流 → `trace_path`
- 多跳关系与复杂度 → `query_graph`
- 架构/模块划分 → `get_architecture`
- 全文检索 → `search_code`

索引由 `index_repository` 在本地生成，产物 `.codebase-memory/` 已 gitignore，不属仓库内容。
索引默认排除 `docs/`、`tools/`、`third_party/`、`build*/`：查这些目录仍需 `glob`/`grep`。
索引过期时（大量新提交后；`git HEAD` 与索引 `head_sha` 不一致时）重新执行 `index_repository`。

## AI 阅读顺序
1. 本文件 `AGENTS.md`（规则、硬件事实、TARGET/端口模型、参考与工具链位置）。
2. `docs/fc/engineering-rules.md`（强制证据/行为准则，无证据不得下结论）。
3. `docs/fc/README.md`（现行 FC 文档入口与索引）。
4. `docs/fc/03-interface-and-acceptance.md`、`docs/fc/acceptance.yaml`、`docs/fc/02-coordinate-and-units.md`、`docs/fc/components/README.md`（契约、验收账本、单位、组件契约）。
5. 按任务阅读对应组件契约/设计文档与代码；`docs/archive/` 与 `docs/fc/evidence/` 是冻结历史记录，不是当前行为来源。
6. 符号查询一律先用 `codebase-memory-mcp`（见 CODE NAVIGATION）；参考实现定位用 `tools/reference/inav`（iNav 8.0.0），工具链用 `tools/reference/esp-idf`。

## OVERVIEW
ESP32-C6 飞控（FC）固件。端口与协议解耦，协议在运行时配置；协议集合开放，不限于已实现项。构建 TARGET 有三个：`FC_C6_GY87`、`FC_S3_GY87`、`FC_C6_NOGYRO`；S3 的旧结论（构建尺寸、烧录、240 MHz、100 Hz、负载）不可信，运行时状态待重验。`stm32f401/` 的平台源码保留，但已无 STM32 target selector。

## KEY STACKS
- C11, FreeRTOS (ESP32-C6 / ESP32-S3)
- 构建: ESP-IDF CMake
- 串口: C6 为 2 HP + 1 LP、S3 为 3 HP；协议运行时配置；当前实现含 MSP、CRSF、IBUS、SBUS、JETIEXBUS
- BLE: NimBLE VCP 型 serial port（`SERIAL_PORT_BLE`），CC2541+NUS，3 分钟连接窗口；阶段 1 已实现，C6 已上板验证（Android + Windows + iPhone），S3 未上板

## HARDWARE LIMITS
Board on the bench: **ESP32-C6FH4** (QFN32), single HP RISC-V core + LP core, 160 MHz.
Chip identity was read with `esptool.py flash_id`; do not quote the bare
"4 MB / 512 KB" numbers without the qualifiers below. 任何“已验证”的运行时/构建结论都不可信。

| Layer | Value | Note |
|---|---|---|
| Flash (chip) | 4 MiB in-package | `ESP32-C6FH4`; `Detected flash size: 4MB` |
| Flash (allocated) | 4 MiB, no OTA | `partitions.csv`: bootloader 32 KiB (0x0), table 4 KiB (0x8000), nvs 64 KiB (0x9000), phy 4 KiB (0x19000), factory 3968 KiB (0x20000..0x400000); see `docs/fc/partition-layout.md` |
| Flash (app) | 旧构建尺寸不可信 | 以当前构建产物为准；旧记录（C6 656080 B、S3 609840 B、84% free）只是历史，不作事实 |
| SRAM (chip) | 512 KiB HP + 16 KiB LP | no PSRAM support |
| SRAM (app usable) | **441.5 KiB** | `0x40800000-0x4086E610`; the last 70.5 KiB serves the 2nd-stage bootloader; IRAM and DRAM share the pool |
| SRAM (LP) | 8 KiB reserved | `CONFIG_ULP_COPROC_RESERVE_MEM=8192`; LP app text+data+bss ≈2.7 KiB |
| MMU | flash-mapping only, 256 entries, 32 KiB page | `CONFIG_MMU_PAGE_SIZE=0x8000` gives an 8 MiB window; no paging/swap/PSRAM |
| Serial ports | 2 HP UART + 1 LP UART | HP FIFO 128 B, LP FIFO 16 B; UART0 is console by default but is freed by `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG` |
| UART invert | supported on HP and LP | `uart_set_line_inverse()` with `UART_SIGNAL_RXD_INV` / `UART_SIGNAL_TXD_INV`; SBUS needs no external inverter |

Second active platform: **ESP32-S3FH4R2 SuperMini**, target `FC_S3_GY87`.
`esp32s3/` is wired, but all old runtime claims (build size, flash, 240 MHz,
100 Hz, load) are unverified and must not be treated as facts. See
`docs/esp32s3_supermini_platform.md` and `docs/fc/evidence/ESP32S3/bringup/`
for old records only.

## STRUCTURE (non-obvious only)
```
ESP32-iNavPort/                # 项目根
├── hw/                        # 硬件抽象层 (uart, platform 定义)
├── main/                      # 共享应用层 (protocol/bridge/uart/target 绑定)
├── esp32c6/                   # ESP32-C6 实现 (ESP-IDF driver + lp_core 程序)
├── esp32s3/                   # ESP32-S3 实现 (双分片调度 + ESP-IDF HAL)
├── stm32f401/                 # STM32F401/F411 平台源码（保留，无 target selector）
├── test/                      # 主机 CTest 测试套件 (CMake)
├── tools/                     # 构建/验证脚本、上位机工具、reference 快照与本地符号链接
├── third_party/libfixmath/    # 固定点库 (MIT, 见 THIRD_PARTY.md)
├── bench/                     # 独立台式测试工程
├── mech/                      # SuperMini 底板机械文件
└── docs/                      # 硬件与 FC 文档（入口 docs/fc/README.md）
```

`tools/reference/` 下的本地符号链接（已被 gitignore，指向本机工具链/参考仓库，见 REFERENCE SOURCES）：
`esp-idf`（ESP-IDF 工具链）、`inav`（iNav 8.0.0）、`inav-configurator`（8.0.1）、
`tools/reference/inav-7.1.0-rc1`（旧参考，iNav 7.1.0-RC1，不是 6.0）。同一目录下的
`inav-8.0.0-locations.md`、`inav-8.0.0-settings.yaml`、`project-authority-settings.yaml` 是已提交快照。

## WHERE TO LOOK
| Task | Location | Comments |
|------|----------|----------|
| 当前文档入口 | `docs/fc/README.md` | 现行契约/入口索引；归档记录在 `docs/archive/` |
| 应用入口 | `main/main.c` | ESP-IDF `app_main()` 调用 `fcMain()` |
| 协议解析 | `main/protocol/` | msp/, crsf/, ibus/ 各自状态机 |
| 数据桥接 | `main/bridge/` | 按端口角色路由与转换，不绑定协议名 |
| 通道抽象/输出 | `main/rc/` | 协议源 → `rcChannels_t`（`rcChannel_t{raw,data,expiresAt}`）→ PWM/ARM/failsafe |
| UART管理 | `main/uart/uart_manager.*` | 平台条件编译 |
| BLE 传输 | `hw/hal_ble.h`, `esp32c6/hal_ble.c`, `main/ble/` | NimBLE GATT + 3 分钟窗口；设计见 `docs/fc/ble-msp-transport-design.md` |
| TARGET 绑定 | `main/target_config.h`, `main/targets/`, `main/Kconfig.projbuild` | 端口/协议/引脚/波特率 |
| LP UART | `esp32c6/hal_lp_uart.*`, `esp32c6/lp_core/` | LP core 程序 + 共享环形缓冲 |
| IBUS 上位机 | `tools/ibus_host/` | 主机扫描/轮询，协议见 `ibus_protocol.py` |
| CRSF 上位机 | `tools/crsf_host/` | 发送 0x16 通道帧，解析 0x0A 空速遥测 |
| 平台抽象 | `hw/` | hal_uart.h (接口), platform.h (宏) |
| 平台实现 | `esp32c6/`, `esp32s3/` | ESP-IDF HAL；`stm32f401/` 仅保留源码 |
| 主机测试 | `test/` | `tools/target.sh test` 或 CMake/CTest（见 README.md） |
| 构建/验证脚本 | `tools/target.sh`, `tools/verify.sh`, `tools/verify-change.sh` | 每个 TARGET 独立构建树 `build-targets/<TARGET>/` |
| 工具链/参考仓库 | `tools/reference/esp-idf`, `tools/reference/inav`, `tools/reference/inav-configurator` | 本地符号链接，见 REFERENCE SOURCES |

## BUILD
推荐用 `tools/target.sh`（按 TARGET 生成 `build-targets/<TARGET>/`，sdkconfig 由已提交 defaults 生成）：

```bash
tools/target.sh list
tools/target.sh build FC_C6_GY87
tools/target.sh build FC_S3_GY87
tools/target.sh build FC_C6_NOGYRO
tools/target.sh test
```

直接使用 IDF 时先加载项目内工具链符号链接（或 `$IDF_PATH`）：

```bash
. tools/reference/esp-idf/export.sh
# ESP32-C6 FC_C6_GY87
idf.py -B build-targets/FC_C6_GY87 -D SDKCONFIG=sdkconfig.fc_c6_gy87 \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults" build
# ESP32-C6 FC_C6_NOGYRO
idf.py -B build-targets/FC_C6_NOGYRO -D SDKCONFIG=sdkconfig.fc_c6_nogyro \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.fc_c6_nogyro" build
# ESP32-S3 FC_S3_GY87
idf.py -B build-targets/FC_S3_GY87 -D SDKCONFIG=sdkconfig.fc_s3_gy87 \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.fc_s3_gy87" build
```

## FLUSH
```bash
idf.py -p /dev/ttyACM0 flash monitor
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
uart_manager.c / console.c / msp_serial.c
         ↓ serialRead / serialWrite / serialTryWrite
main/uart/serial_port.c usage table
   ├─ 0..2 → UART / 第三个 UART（C6 LP UART）
   └─ SERIAL_PORT_USB (4) → USB Serial/JTAG
         ↓ serialPlatform*
hw/hal_uart.h → esp32c6|esp32s3|stm32f401/hal_uart.c
hw/hal_console.h → esp32c6/hal_console.c
```
基准：iNav 只有 `serialPort_t` + 驱动（`serial_uart.c`、`serial_usb_vcp.c`、`serial_tcp.c`），MSP/CLI 不分叉。USB 是 usage 表第 4 槽，不是持久化 port-config 行；`consoleWrite` 只做 UART-CLI/USB 目标选择，不再直接调用 `halConsole*`。`platform_def.h` 自动检测 `CONFIG_TARGET_*` 并 fallback 到 ESP32-C6。

## TARGET INSTANCE
构建 TARGET 有三个：`FC_C6_GY87`、`FC_S3_GY87`、`FC_C6_NOGYRO`。选择由
`main/Kconfig.projbuild` 的 `TARGET_INSTANCE` choice 决定；
`sdkconfig.defaults` 是共享基线，`sdkconfig.defaults.fc_s3_gy87` /
`sdkconfig.defaults.fc_c6_nogyro` 是对应 overlay，`tools/target.sh` 据此生成
`build-targets/<TARGET>/` 与被 gitignore 的 `sdkconfig.<target>`。
`tools/target.sh list` 列出全部三个 TARGET。`FC_C6_NOGYRO` 是无传感器/无 I2C 的
候选 S 输出目标（14 个候选、12 路活跃硬件 PWM 上限），见
`main/targets/FC_C6_NOGYRO.h` 与 `docs/fc/candidate-output-model-design.md`
（`docs/fc/fc-c6-nogyro-design.md` 仅为已废弃历史方案）。S3 的旧运行时结论不可信，待重验。
`TARGET_ESP32C6` / `TARGET_ESP32S3` 是平台宏；`TARGET_STM32F401` 仍保留为
平台宏，但没有 target selector。

## PORT MODEL
- 端口是虚拟资源（0..2），只有角色（传感器输入/接收机输出）与能力画像；USB VCP 是标识 20
- 协议是独立驱动模块；TARGET 只提供引脚、能力与默认绑定，协议绑定在运行时配置
- `FC_C6_GY87`：UART0 = 接收机 CRSF（420000，GPIO16/17），UART1 = GNSS（9600，GPIO6/7），ADC 电压/电流 = GPIO0/1（ADC1_CH0/CH1），LP UART = 虚拟端口 2（资源；出厂默认绑定 MSP 空速，双工 RX/TX GPIO4/5，`TARGET_LP_UART_TX_ENABLE=1`；运行时任意绑定），I2C GPIO2/3（400 kHz），候选 S1..S12 = GPIO20/19/18/14/9/0/1/8/4/5/6/7（活跃硬件 PWM 上限 12；GPIO2/3/15 静态排除；旧 9 槽 `TARGET_OUTPUT_SLOTS` 仅为 legacy 表）。
- `FC_S3_GY87`：UART0 = 接收机 CRSF（420000，TX GPIO43 / RX GPIO44），UART1 = GNSS（9600，TX GPIO1 / RX GPIO2），I2C SCL GPIO3 / SDA GPIO4（400 kHz），第三个 HP UART（虚拟端口 2）= MSP 空速（115200，TX GPIO5 / RX GPIO6），7 路 PWM（GPIO9/10/11/12/13/8/7），WS2812 GPIO48，无独立状态 LED，无 LP UART
- S3 右侧排针除电源外为 GPIO13..8，其中 GPIO8..13 与左侧第 9 针 GPIO7 组成 7 路 PWM；背面预留焊盘不参与当前绑定
- `TARGET_LP_UART_TX` 表达能力：LP IO MUX TX 焊盘存在且可配置时为引脚号（C6 为 GPIO5），`-1` 仅表示板级无此焊盘或不可配置；是否默认请求由 `TARGET_LP_UART_TX_ENABLE`（0/1，默认 0）决定，本 TARGET 为 1
- 绑定需通过能力校验（波特率/FIFO/DMA/半双工/引脚）
- 控制台由 `fcMain()` 初始化，走 USB Serial/JTAG，并作为 `SERIAL_PORT_USB`（usage 表第 4 槽）接入 `serialRead/serialWrite`；它不是持久化 port-config 行，`consoleWrite` 只做 UART-CLI/USB 目标选择
- BLE 是 `SERIAL_PORT_BLE`（usage 表第 5 槽，紧随 USB）：固定 `PORT_FUNCTION_MSP`、非持久化；阶段 1 只经 CLI 可见，不进 `MSP2_COMMON_SERIAL_CONFIG`；MSP/CLI/HIL 走与 UART 相同的 `serialPlatform*` 路径
- 协议集合开放，已实现项只是当前实例
- 串口配置的持久化形态是 iNav 7.1.0-RC1 `serialConfig_t`：每端口一个 functionMask + 4 个波特率索引（msp/gps/telemetry/peripheral，0=AUTO），由 `main/config/port_config.c` 拥有；`serial_port_N_*` 八个旧参数只是只读镜像，写入被 CLI 与 MSP 拒绝
- `main/uart/serial_port.c` 是运行时 usage 表（identifier/function/handle）：`serialOpen`/`serialClose` 按需打开，`uart_manager` 提供平台 `serialPlatformOpen/Close`；RX 在 `rxInit()` 打开 FUNCTION_RX_SERIAL，CRSF 420000、SBUS 100000 8E2 + RX 反相、IBUS 115200
- `serial` CLI 只改 RAM；`save` 才落盘。CLI/Configurator 使用虚拟标识：`20`=USB VCP，`0/1/2`=三个 UART；C6 的 LP UART 是虚拟端口 2，普通运行时端口，出厂默认 MSP/115200
- 详见 `docs/hardware_design.md`

## CRITICAL RULES
- **配置读取硬规则**: `paramGet()` 等需要从 FLASH 加载并进行字符串分析/表扫描的配置读取，只允许在上电初始化和外部配置导入时使用；其余实时、周期、事件和请求响应路径必须读取已绑定或缓存的内存结构体。保存配置时要么保存后重启重新加载，要么在写入 FLASH 成功后立即同步更新内存结构体；禁止在实时系统中反复使用此类低效率配置读取代码
- **符号查询强制优先 `codebase-memory-mcp`**（项目 `ESP32-iNavPort`）；禁止先用 `grep`/`glob` 找函数/类型/宏定义与调用关系（索引排除的 `docs/`、`tools/`、`third_party/`、`build*/` 除外）
- **平台相关代码必须放在 `hw/`, `esp32c6/`, `esp32s3/`, `stm32f401/`**; `main/` 下不可有直接 `#include "driver/uart.h"` 等平台依赖
- **协议代码不可直接调用平台 UART**; 经 `uart_manager.*` 转发
- **HAL 接口 `hw/hal_uart.h` 是平台无关的**; 所有协议层必须使用此接口
- **CMake 路径**: `main/CMakeLists.txt` 引用 `${CMAKE_SOURCE_DIR}/esp32c6/*.c`，不可省略 `${CMAKE_SOURCE_DIR}/`
- **接收缓冲区**: 各协议驱动需按自身最大帧长配置缓冲区
- **证据与行为准则见 `docs/fc/engineering-rules.md`；禁止无证据的“用户未配置/硬件不支持/硬件差异/不可能”结论**
- **板子在线时必须先读实际配置（MSP/CLI）；禁止用默认值或“用户可能没配置”代替板上证据**
- **发明债与外部开脱的判定见顶部“首要原则”**；历史案例（已还原）：`rcChannels_t.us[]` 曾取代 `rcChannel_t{raw,data,expiresAt}`；target 重构丢失 `TARGET_PORT0_OPEN_DRAIN`；IBUS 32 字节帧被推挽 TX 破坏。

## REFERENCE SOURCES
参考仓库与工具链通过项目内符号链接访问（`tools/reference/*` 已被 gitignore，均为指向本机外部 checkout 的符号链接）。新 checkout 重建（尖括号为占位符，替换为本机实际路径）：

```bash
ln -s <esp-idf-dir>           tools/reference/esp-idf
ln -s <inav-8.0.0-dir>        tools/reference/inav
ln -s <inav-configurator-dir> tools/reference/inav-configurator
ln -s <inav-7.1.0-rc1-dir>    tools/reference/inav-7.1.0-rc1
```

| Source | In-project path | Version / evidence |
|--------|-----------------|--------------------|
| **ESP-IDF 工具链** | `tools/reference/esp-idf` | v5.5.6 |
| **iNav 8.0.0（权威基准）** | `tools/reference/inav` | `CMakeLists.txt` `project(INAV VERSION 8.0.0)` |
| iNav 7.1.0-RC1（旧参考，目录名有误导） | `tools/reference/inav-7.1.0-rc1` | `VERSION` 文件声明 7.1.0-RC1 |
| **iNav Configurator 8.0.1（Outputs/Mixer 页解析基准）** | `tools/reference/inav-configurator` | tag `8.0.1`, commit `6f3b20f`；关键文件 `js/msp/MSPHelper.js`、`tabs/outputs.js`、`js/motorMixerRuleCollection.js`、`js/servoMixerRuleCollection.js` |

iNav 常用文件（相对 `tools/reference/inav`）：

| Subject | Path |
|---------|------|
| MSP v2 sensor 消息结构 | `src/main/msp/msp_protocol_v2_sensor_msg.h` |
| MSP v2 sensor 命令号 | `src/main/msp/msp_protocol_v2_sensor.h` |
| MSP sensor 命令分发 | `src/main/fc/fc_msp.c` (`mspProcessSensorCommand`) |
| 空速/气压 MSP 驱动 | `src/main/drivers/pitotmeter/pitotmeter_msp.c`, `src/main/drivers/barometer/barometer_msp.c` |

> `tools/reference/inav-7.1.0-rc1` 里的源码实际是 **iNav 7.1.0-RC1**，不是 6.0。
> 旧文档/历史记录中的外部绝对路径引用已统一改写为上述项目内路径；新引用统一写项目内路径。
> 以 iNav 8.0 为基准的对照记录见 `docs/fc/msp-conformance.md`、
> `docs/fc/surface-matrix.md`、`docs/fc/inav-msp-cli-alignment.md`。

## KNOWN ISSUES
- CRSF 上位机链路偶发 CRC 错误，原因未定；先查项目侧帧构造/时序，不归因 CH340；统计见 `tools/crsf_host` 输出
- LP core 程序镜像按 8192 字节预留区填充；实际 text+data+bss ≈2.7 KiB，小幅增加可直接容纳，超过 8192 需同步增大 `CONFIG_ULP_COPROC_RESERVE_MEM`
- CRC 函数 (`mspCrc8DvbS2`, `crcsfFrameCRC`, `calculate_crc`) 在各模块重复 — 应提取到 `hw/` 工具
- `ibus_api.h` 与 `ibus_protocol.h` 部分函数重复 — 考虑合并
- storage 只接受当前 `STORAGE_VERSION`（当前 39，`main/config/storage.h`；387 行参数表）；任何旧版本 blob 整体失效，参数表、PG 块与串口块回到编译默认值，没有迁移路径；旧配置用 CLI `dump` 重导入
- 串口块与运行时绑定未验证；SBUS 反相依赖 ESP32-C6 HP/LP 与 ESP32-S3 HP UART 的硬件线路反相能力（能力是 datasheet 事实，行为未验证）
- S3 `control` 100 Hz、`control late ticks`、CPU 负载/MSP 半值等旧结论不可信，待重验
- 全新 checkout 请用 `tools/target.sh build <TARGET>`：sdkconfig 由已提交的 `sdkconfig.defaults*` 生成，不依赖已有 `sdkconfig.fc_s3_gy87`；直接 `idf.py` 时需自行传 `SDKCONFIG_DEFAULTS`
- BLE Stage 1 已实现并通过主机测试/双目标构建；C6 已上板验证广播/建链/GATT（Android SpeedyBee + Windows 11 26H2/AX210 + iPhone SpeedyBee，见 `docs/fc/evidence/rf/ble-msp-c6-2026-12-03.md`）。Windows 中心端要求非空 scan response，否则发现设备但不发 `CONNECT_IND`；TX 功率用 +9 dBm（+20 dBm 偶发失败）。仍待验证：S3 板级、LP UART 共存、吞吐、HIL。Configurator 首页姿态数据卡住是既有 MSP/OSD 问题，非 BLE
- `rcChannels_t.us[]` 已还原为 iNav `rcChannel_t{raw,data,expiresAt}`；`publishInitial()`/`s_pulseHistory` 已删除
- `rcOutputCount()` 在候选 S 模型上返回启动解析的 active candidate `activeCount`；legacy fallback 才使用 `mixerGetRequiredServoOutputs()`；不再把规则条数当输出数
- 本实例 console 走 USB Serial/JTAG；STM32 平台源码保留但没有 target selector，不参与构建
