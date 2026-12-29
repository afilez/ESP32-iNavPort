# ESP32-iNavPort

中文 | [English](README.md)

面向 ESP32-C6 / ESP32-S3 的飞控（FC）固件，移植基准为 **iNav 8.0.0**。当前实现以固定翼飞控子集为主。端口是与协议解耦的运行时资源，协议在运行时绑定，因此可支持的协议集合是开放的；板级引脚、能力与默认绑定全部位于编译期 **TARGET** 中。共享飞控栈（传感器、姿态、控制、导航、OSD、日志、MSP/CRSF 遥测、PWM 输出）位于 `main/` 与 `hw/` 下，使用平台无关的 C11 实现。

本项目是“按 iNav 移植的机架”，不是与 iNav 逐字节等价的构建。固件功能与硬件实现差异（多接收机实例、舵机混控对油门通道的覆盖策略、无 FPU 定点运算、外部半双工电路等）见 [与 iNav 的实现差异](docs/fc/inav-implementation-differences.zh-CN.md)。

当前构建 TARGET：

| TARGET | 平台 | 用途 |
|---|---|---|
| `FC_C6_GY87` | ESP32-C6 | 带 GY-87 IMU/气压计/磁力计的 C6 板卡；生产目标 |
| `FC_C6_NOGYRO` | ESP32-C6 | C6 20P 无传感器/无 I2C 变体，使用候选 S 输出模型 |
| `FC_S3_GY87` | ESP32-S3 | S3 SuperMini + GY-87；已接入构建，旧运行时状态结论不可信，待重验 |

`stm32f401/` 源码仅保留作参考；当前没有 STM32 target selector，也不参与 ESP-IDF 构建。

## 硬件

台架板卡为 **ESP32-C6FH4**（QFN32）：单 HP RISC-V 核 + LP 核，160 MHz，片内 4 MiB Flash，512 KiB HP SRAM + 16 KiB LP SRAM。C6 **没有 FPU**，因此共享控制/姿态/导航关键数学路径主要采用 Q15/Q16/Q30 定点实现；更多 SRAM、MMU、串口资源约束见 `AGENTS.md` 的 `HARDWARE LIMITS`。

4 MiB Flash 使用单一定制无 OTA 分区表（`partitions.csv`）：NVS 64 KiB（`0x9000`）、`phy_init` 4 KiB（`0x19000`）、factory app `0x3E0000`（3.875 MiB，`0x20000` 起）。没有 `otadata`、OTA 槽或 coredump 分区，详见 `docs/fc/partition-layout.md`。

串口资源为 2 个 HP UART + 1 个 LP UART（仅 C6）；控制台和烧录走 USB Serial/JTAG，因此 UART0 可留给接收机。C6/S3 没有原生单线半双工 UART；IBUS/JETI EX Bus 等共享单线协议通过“普通双工 UART + 运行时开漏 TX + 外部上拉/二极管合路”实现，外部电路与固件约束见 [与 iNav 的实现差异](docs/fc/inav-implementation-differences.zh-CN.md)。

> 端口/协议命名说明：CLI 与 Configurator 使用飞控**逻辑 UART** 编号 `UART1`、`UART2`、`UART3`（虚拟端口 ID `0/1/2`）。在 C6 上它们对应的芯片外设分别是 UART0、UART1、LP UART；在 S3 上是 UART0、UART1、第三个 HP UART。标注与配置文档统一使用逻辑 UART 编号，避免与电路侧外设编号混淆。

### `FC_C6_GY87` 引脚与端口

以下为出厂默认绑定；实际可在运行时重新分配端口功能与接收机协议。

| 逻辑端口 / 功能 | 芯片外设 | 默认协议/用途 | 引脚 | 模式 / 速率 |
|---|---|---|---|---|
| 逻辑 UART1（虚拟 ID 0） | UART0 | 接收机 CRSF | TX GPIO16，RX GPIO17 | 全双工，420000 |
| 逻辑 UART2（虚拟 ID 1） | UART1 | GNSS | TX GPIO6，RX GPIO7 | 全双工，9600 |
| 逻辑 UART3（虚拟 ID 2） | LP UART | MSP 空速传感器 | TX GPIO5，RX GPIO4 | 全双工，115200 |
| I2C | I2C0 | GY-87 IMU / 气压计 / 磁力计 | SCL GPIO2，SDA GPIO3 | 400 kHz |
| ADC | ADC1 | 电池电压/电流 | 逻辑输入 1 = GPIO0（ADC1_CH0）；逻辑输入 2 = GPIO1（ADC1_CH1） | 12-bit，12 dB |

C6 的 GPIO7 不具备 ADC 能力，因此两个 ADC 通道使用 GPIO0/1，UART1 使用 GPIO6/7。GPIO0/1/6/7 同时仍是默认 PWM 候选，若其 ADC/UART 功能处于活动状态则按资源优先级被占用。

候选 S 输出（S1..S12，硬件 PWM 上限 12 路；GPIO2/3、GPIO15、GPIO16/17 不在候选池）：

| S 编号 | GPIO | 复用 / 限制 |
|---|---|---|
| S1 | GPIO20 | 纯 PWM 候选 |
| S2 | GPIO19 | 纯 PWM 候选 |
| S3 | GPIO18 | 纯 PWM 候选 |
| S4 | GPIO14 | 纯 PWM 候选 |
| S5 | GPIO9 | BOOT strapping（仅复位时）；PWM 候选 |
| S6 | GPIO0 | ADC1_CH0（ADC 逻辑输入 1）复用 |
| S7 | GPIO1 | ADC1_CH1（ADC 逻辑输入 2）复用 |
| S8 | GPIO8 | WS2812 DIN 复用 |
| S9 | GPIO4 | 逻辑 UART3 RX（LP UART RX）复用 |
| S10 | GPIO5 | 逻辑 UART3 TX（LP UART TX）复用 |
| S11 | GPIO6 | 逻辑 UART2 TX（UART1 TX）复用 |
| S12 | GPIO7 | 逻辑 UART2 RX（UART1 RX）复用 |

![FC_C6_GY87 S 端口与复用功能标注图](docs/images/C6-SuperMini-FC_C6_GY87.png)

*图：`FC_C6_GY87` 的 S 端口与复用功能标注图（S1..S12、共享外设功能与排除项）。*

GPIO2/3 为 I2C SCL/SDA，GPIO15 为状态 LED，二者不属于 S 候选。GPIO8 为 WS2812 DIN 与 S8 共用；启用 LED Strip 时由 LED 功能占用。GPIO13 为 USB D+ 预留。GPIO5 在 `FC_C6_GY87` 上被 LP UART TX 默认声明（`TARGET_LP_UART_TX_ENABLE=1`），因此 LP 通路是全双工；控制台与烧录使用 USB-Serial/JTAG，UART0 保持空闲给接收机。更多候选占用与启动快照规则见 `docs/fc/candidate-output-model-design.md`。

### `FC_S3_GY87` 引脚与端口

| 逻辑端口 / 功能 | 芯片外设 | 默认协议/用途 | 引脚 | 模式 / 速率 |
|---|---|---|---|---|
| 逻辑 UART1（虚拟 ID 0） | UART0 | 接收机 CRSF | TX GPIO43，RX GPIO44 | 全双工，420000 |
| 逻辑 UART2（虚拟 ID 1） | UART1 | GNSS | TX GPIO1，RX GPIO2 | 全双工，9600 |
| 逻辑 UART3（虚拟 ID 2） | 第三个 HP UART | MSP 空速传感器 | TX GPIO5，RX GPIO6 | 全双工，115200 |
| I2C | I2C0 | GY-87 IMU / 气压计 / 磁力计 | SCL GPIO3，SDA GPIO4 | 400 kHz |
| S 输出（S1..S7） | LEDC/MCPWM | 电机/舵机输出 | GPIO9、10、11、12、13、8、7 | 50 Hz，范围可配置 |
| WS2812 | RMT | 板载灯带 | GPIO48 | 数据 |

S3 的 9 针数字侧映射依据 `docs/fc/s3-platform-float-kernel-plan.md` §3.3.2：右侧排针 GPIO8..GPIO13 提供 7 路 PWM 中的 6 路，GPIO7 为高编号输出槽。板卡无独立状态 LED，无 LP UART，无已确认的 ADC 引脚映射（ADC 默认值保持 `NONE`）。背面预留焊盘不参与当前绑定。S3 旧运行时结论（构建尺寸、Flash、240 MHz、100 Hz、负载）均视为未验证，不能作为当前事实。

### `FC_C6_NOGYRO` 引脚与端口

20 针 SuperMini 布局，无物理传感器、无 I2C。串口固定焊盘与 `FC_C6_GY87` 相同：逻辑 UART1（UART0）GPIO16 TX / GPIO17 RX，逻辑 UART2（UART1）GPIO6 TX / GPIO7 RX，逻辑 UART3（LP UART）GPIO5 TX / GPIO4 RX；ADC 能力引脚仍为逻辑输入 1/2 = GPIO0/1（默认测量功能为 `NONE`）。

- 出厂串口默认：逻辑 UART1 = `SERIAL_RX`，SBUS 100000 8E2 反相（simplex RX，仅占 RX GPIO17，释放 GPIO16）；逻辑 UART2/3 默认为 `NONE`。
- 候选 S 输出：S1..S14 = GPIO20、19、18、14、9、0、1、8、4、5、6、7、2、3；**候选 14 路，但活跃硬件 PWM 上限为 12 路**。
- 其中 S5 GPIO9 为 BOOT strapping，S6/S7 为 ADC1_CH0/CH1，S8 GPIO8 为 WS2812 DIN，S9..S12 为逻辑 UART3/2 的 RX/TX，S13/S14 为 GPIO2/3（本 TARGET 无 I2C，因此是普通 PWM 候选）。
- GPIO15（状态 LED）静态排除；GPIO16/17（逻辑 UART1）不在候选池。详见 `main/targets/FC_C6_NOGYRO.h` 与 `docs/fc/candidate-output-model-design.md`（`docs/fc/fc-c6-nogyro-design.md` 是已废弃的历史方案记录）。

![FC_C6_NOGYRO S 端口与复用功能标注图](docs/images/C6-SuperMini-FC_C6_NOGYRO.png)

*图：`FC_C6_NOGYRO` 的 S1..S14 候选与复用标注（候选 14 路，活跃硬件 PWM 上限 12 路）。*

接收机链路通过运行时串口使用表绑定：CRSF 420000、SBUS 100000 8E2 且 RX 反相、IBUS 115200；此外支持 JETIEXBUS 125000 8N1 半双工并与 Ex Telemetry 成对使用。LP UART 由 LP core 读取，经 LP SRAM 环形缓冲交给 HP core。

## 运行时端口与协议模型

- 三个虚拟 UART 端口 `0/1/2` 对应 C6 的 UART0、UART1、LP UART；S3 对应 UART0、UART1、第三个 HP UART。
- USB VCP 使用虚拟标识 `20`，是 USB Serial/JTAG 控制台；它不是持久化的 port-config 行。BLE 是 `SERIAL_PORT_BLE`（usage 表槽位 5，紧随 USB），阶段 1 固定 `PORT_FUNCTION_MSP`、非持久化。
- 串口持久化形态沿用 iNav `serialConfig_t`：每端口一个 `functionMask` 与 4 个波特率索引（msp/gps/telemetry/peripheral，0=AUTO），由 `main/config/port_config.c` 拥有。旧的 `serial_port_N_*` 参数仅为只读镜像，写入会被 CLI/MSP 拒绝。
- CLI `serial` 只修改 RAM；`save` 才落盘。
- 候选输出模型把“候选 S 槽”和“活跃硬件 PWM 通道”分开：映射与端口占用在启动时冻结为 active snapshot；映射相关配置变更在 armed 时拒绝，disarmed 时只修改 config view，**必须重启后生效**。运行时不会重新映射或重新初始化输出。
- 协议集合开放，当前已实现 MSP、CRSF、IBUS、SBUS、JETIEXBUS 等；协议驱动不直接调用平台 UART，统一经 `serialRead/serialWrite/serialTryWrite` 与 `hw/hal_uart.h`。

## TARGET 实例与构建选择

TARGET 决定板级引脚、默认端口能力与候选输出表。选择由 `main/Kconfig.projbuild` 的 `TARGET_INSTANCE` choice 决定（`TARGET_FC_C6_GY87`、`TARGET_FC_C6_NOGYRO`、`TARGET_FC_S3_GY87`）；`tools/target.sh list` 列出全部可选目标。

`sdkconfig.defaults` 是共享基线，`sdkconfig.defaults.fc_s3_gy87` / `sdkconfig.defaults.fc_c6_nogyro` 是对应 overlay；`tools/target.sh` 据此生成 `build-targets/<TARGET>/` 与被 gitignore 的 `sdkconfig.<target>`，因此全新 checkout 可复现构建，不依赖已忽略的 sdkconfig。

`TARGET_ESP32C6` 与 `TARGET_ESP32S3` 是平台宏；`TARGET_STM32F401` 仍保留为平台宏，但没有 STM32 target selector。

## 仓库布局

```
.
├── main/        共享飞控应用层（protocol/、bridge/、uart/、rc/、sensors/、
│                attitude/、control/、nav/、osd/、config/、cli/ 等）
├── hw/          平台无关 HAL 接口（hal_uart.h 等）
├── esp32c6/     ESP-IDF HAL + LP core 程序
├── esp32s3/     ESP-IDF HAL + 双核调度
├── stm32f401/   保留的平台源码（不参与构建）
├── test/        主机 CTest 测试套件（CMake）
├── tools/       构建/验证脚本、上位机工具、reference 符号链接
├── bench/       独立台架测试工程
├── docs/        硬件文档 + FC 契约（入口 docs/fc/README.md）
├── third_party/ libfixmath（vendored，MIT；见 THIRD_PARTY.md）
└── mech/        SuperMini 底板机械文件
```

架构路径：协议驱动（`msp/crsf/ibus/sbus/jeti` 等）→ `uart_manager` / `console` / `msp_serial` → `main/uart/serial_port.c` 运行时 usage 表（槽位 0..2 UART、USB VCP、BLE）→ `hw/hal_uart.h` → `esp32c6|esp32s3|stm32f401/hal_uart.c`。飞控入口为 `main/main.c`（`app_main()`）→ `main/fc_main.c`（`fcMain()`）；端口模型详见 `docs/hardware_design.md`。

## 文档与 AI 阅读顺序

- `AGENTS.md` — 项目规则、硬件限制、端口模型、构建目标、约定、参考/工具链位置；从这里开始。
- `docs/fc/engineering-rules.md` — 强制证据/行为规则（不得发明行为；iNav 8.0.0、用户/板级事实为权威）。
- `docs/fc/README.md` — 当前 FC 文档索引（契约、组件、设计说明、归档记录）。
- `docs/fc/03-interface-and-acceptance.md`、`docs/fc/acceptance.yaml`、`docs/fc/02-coordinate-and-units.md`、`docs/fc/components/README.md` — 接口/验收契约、单位与组件契约。
- `docs/fc/inav-implementation-differences.zh-CN.md` — **中文实现差异说明**：固件功能差异与硬件差异（包含多接收机实例、舵机混控未解锁油门覆盖、无 FPU、外部半双工电路）。
- `docs/fc/inav-8.0-business-logic-differences.md`、`docs/fc/port-deviations.md`、`docs/fc/msp-conformance.md`、`docs/fc/surface-matrix.md` — iNav 对照明细。
- `docs/hardware_design.md`、`docs/esp32s3_supermini_platform.md`、`docs/fc/partition-layout.md`、`docs/fc/provisioning.md` — 板卡、平台与部署事实。
- `docs/archive/` 与 `docs/fc/evidence/` 是冻结的历史记录，不是当前契约或行为来源。

建议 AI 阅读顺序：`AGENTS.md` → `docs/fc/engineering-rules.md` → `docs/fc/README.md` → `docs/fc/03-interface-and-acceptance.md` → `docs/fc/components/README.md` → 相关组件文档/代码。符号查询按 `AGENTS.md` 要求优先使用 `codebase-memory-mcp`（项目 `ESP32-iNavPort`），再使用 `grep`/`glob`。

## 工具链与参考仓库

项目通过 `tools/reference/` 下的本机符号链接访问工具链与参考仓库；这些符号链接已被 gitignore，全新 checkout 需按本机实际路径重建：

```bash
ln -s <path-to-esp-idf>           tools/reference/esp-idf
ln -s <path-to-inav-8.0.0>        tools/reference/inav
ln -s <path-to-inav-configurator> tools/reference/inav-configurator
ln -s <path-to-inav-7.1.0-rc1>    tools/reference/inav-7.1.0-rc1
```

| 符号链接 | 来源 | 角色 |
|---|---|---|
| `tools/reference/esp-idf` | 本机 ESP-IDF v5.5.6 checkout | ESP-IDF 工具链 |
| `tools/reference/inav` | 本机 iNav 8.0.0 checkout（含本地多 RX 等 fork 扩展） | iNav 8.0.0 行为基准（权威） |
| `tools/reference/inav-configurator` | 本机 iNav Configurator 8.0.1 checkout | Configurator 8.0.1 解析基准 |
| `tools/reference/inav-7.1.0-rc1` | 本机 iNav 7.1.0-RC1 checkout | 旧参考（目录名有误导，不是 6.0） |

已提交的参考快照（无需外部 checkout）：`tools/reference/inav-8.0.0-locations.md`、`tools/reference/inav-8.0.0-settings.yaml`、`tools/reference/project-authority-settings.yaml`。

## 构建

要求 ESP-IDF v5.5.6。通过符号链接或 `$IDF_PATH` 加载工具链：

```bash
export IDF_PATH="$PWD/tools/reference/esp-idf"
. "$IDF_PATH/export.sh"
```

推荐使用 `tools/target.sh`（每个 TARGET 独立构建树，sdkconfig 由已提交 defaults 生成）：

```bash
tools/target.sh list
tools/target.sh build FC_C6_GY87
tools/target.sh build FC_C6_NOGYRO
tools/target.sh build FC_S3_GY87
```

等价直接 IDF 命令（以 C6 GY87 为例）：

```bash
. tools/reference/esp-idf/export.sh
idf.py -B build-targets/FC_C6_GY87 -D SDKCONFIG=sdkconfig.fc_c6_gy87 \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults" build
```

`tools/target.sh` 还提供 `build-all`、`test` 与 `clean <TARGET>`。

主机测试：

```bash
tools/target.sh test
```

或直接使用 CMake/CTest：

```bash
cmake -S test -B test/build
cmake --build test/build -j
(cd test/build && ctest --output-on-failure)
```

`tools/verify.sh` 运行主机测试、定点/计划检查、FC IDF 构建与默认 IDF 构建；`tools/verify-change.sh` 按 `git diff` 选择最小验证集；`tools/check_fixed.sh`、`tools/check_plan.sh`、`tools/check_deviations.sh` 是单独的闸门；`tools/sil_run.sh` 运行软件在环场景。

## 烧录

使用与构建相同的 `-B` / `-D SDKCONFIG` 参数烧录：

```bash
idf.py -B build-targets/FC_C6_GY87 -D SDKCONFIG=sdkconfig.fc_c6_gy87 \
    -p /dev/ttyACM0 flash monitor
```

使用 USB-Serial/JTAG 时无需按 BOOT：端口会自动进入下载模式。烧录后应用从 Flash 启动；如果控制台静默，按一次 RST/EN（不是 BOOT）。执行过 `erase-flash` 后，按 `docs/fc/provisioning.md` 重新配置台架。

## 上位机工具

- `tools/crsf_host/`：在接收机/遥测链路上发送 CRSF 0x16 通道帧并解析 0x0A 空速遥测。
- `tools/ibus_host/`：扫描/轮询 IBUS 传感器总线。
- `tools/msp_probe/`、`tools/msp_test_hub/`：MSP 端点探测/测试。
- `tools/tcp_serial_bridge.py`、`tools/udp_serial_bridge.py`：串口桥接，用于 Configurator/上位机测试。
- `tools/inav_import.py`、`tools/param_inav_index_check.py`、`tools/check_mag_metadata.py`：iNav 溯源/参数元数据检查。

## 状态

- `FC_C6_GY87` 是生产目标；主机测试与 ESP-IDF 构建是验收门槛。
- `FC_C6_NOGYRO` 已接入构建（Kconfig、target 头文件、defaults、候选输出测试）；板级验证项仍待完成，见 `main/targets/FC_C6_NOGYRO.h` 与 `docs/fc/candidate-output-model-design.md`。
- `FC_S3_GY87` 已接入并可构建，但旧的运行时声明（构建尺寸、Flash、240 MHz、100 Hz、负载）均未验证，不得当作事实；需重新做台架/运行时验证。见 `docs/esp32s3_supermini_platform.md` 与 `docs/fc/evidence/ESP32S3/bringup/`（历史记录）。
- BLE 串口传输（`SERIAL_PORT_BLE`）阶段 1 已实现并在 `FC_C6_GY87` 上板验证；S3 板级验证待完成，见 `docs/fc/ble-msp-transport-design.md`。
- SBUS RX 反相依赖 ESP32-C6 HP/LP 与 ESP32-S3 HP UART 的硬件线路反相能力；详细能力与限制见 `docs/fc/components/rx-sbus.md`。
- 存储只接受当前 `STORAGE_VERSION`（当前为 39，见 `main/config/storage.h`）；旧版本 blob 没有迁移路径，配置恢复使用 `dump`/重新导入或按 `docs/fc/provisioning.md` 重新配置。
- 当前固件是固定翼 iNav 子集，且存在若干已知实现差异/缺口；请先阅读 [与 iNav 的实现差异](docs/fc/inav-implementation-differences.zh-CN.md)、`docs/fc/port-deviations.md` 与 `docs/fc/inav-8.0-business-logic-differences.md`，不要把本构建当作完整 iNav 等价替代。

## 许可证

本固件包含源自 iNav（GPL-3.0）的代码，因此整体以 GPL-3.0 发布。完整许可证见 `COPYING`。
