# FC_C6_NOGYRO 候选 S 输出与 TARGET 兼容方案

Status: **SUPERSEDED HISTORICAL PROPOSAL** (written 2026-12-25; marked
historical 2026-12-29). The TARGET is implemented, but not with this document's
15/16-candidate proposal: current `main/targets/FC_C6_NOGYRO.h` uses 14
candidates S1..S14 on GPIO20,19,18,14,9,0,1,8,4,5,6,7,2,3 with a 12-channel
active PWM cap, S8=GPIO8 WS2812, S13/S14=GPIO2/3 plain PWM, no S15/S16, and
current storage is v39 (not v36). Current contract:
`docs/fc/candidate-output-model-design.md` and `main/targets/FC_C6_NOGYRO.h`.
The text below is retained as the original design record only.

基准与权威：

- iNav 8.0.0：`tools/reference/inav`
- iNav Configurator 8.0.1：`tools/reference/inav-configurator`
- 项目文档：`docs/hardware_design.md`、`docs/fc/pin-resource-architecture.md`、`docs/fc/engineering-rules.md`、`docs/fc/inav-8.0-business-logic-differences.md`

平台范围：仅 ESP32-C6 / ESP32-S3 现有目标；不包含 STM32 设计工作。

本文是方案文档，尚未实施任何代码、TARGET 头文件、配置或测试改动。文档分区：§2 为已验证硬件事实与旧目标冻结事实，§3 为当前实现现状与差距，§4–§6 为提案设计，§7 为验证计划，§8 为范围外与实现前待决策项。

## 1. 目标与范围

### 1.1 新 TARGET `FC_C6_NOGYRO`

`FC_C6_NOGYRO` 是 ESP32-C6 新增构建 TARGET，使用已验证的 20P SuperMini 排针布局。它保留完整的 FC 内部组件与行为，包括 RC 输入、mixer、failsafe、MSP、CLI、IBUS 及其他已实现协议；但不包含物理传感器、不初始化 I2C，也不使用传感器校准、水平状态或传感器硬件健康作为解锁条件。

输出资源按以下业务顺序处理：先声明 UART function，再声明 LED/ADC 等非 PWM function，最后才分配活跃 motor/servo 输出；未被非 PWM function 占用的候选引脚保持可用的 PWM 候选。

### 1.2 串口能力与固定引脚边界

- 支持运行时单接收机 UART 与多路 UART 遥测端口，沿用固定虚拟 UART 端口模型（虚拟端口 0/1/2）。
- 串口 `function` 与波特率只绑定到 TARGET 的固定端口引脚；未配置 UART 的引脚释放回候选 PWM 池。
- 明确不在范围内：任意运行时通过 GPIO matrix 重映射 UART 引脚。当前 `serialConfig` 只把 function/baud 绑定到固定 TARGET 端口引脚，不提供任意 UART GPIO 重映射能力。
- 固定板级引脚约定保持为：UART0 GPIO16/17、UART1 GPIO6/7、LP UART GPIO4/5。
- UART0 的 SBUS RX-only 是 simplex RX，只占用 RX GPIO17，释放 TX GPIO16；可选 S16 讨论见 §2.3 与 §8。

### 1.3 旧固件兼容边界

- 必须能够保存、加载既有配置文件，并保持旧固件的引脚约定。
- 不得改变旧 TARGET（`FC_C6_GY87`、`FC_S3_GY87`）的引脚映射、默认值、storage schema、CLI/MSP 行为。旧 TARGET 的冻结清单见 §2.4。

## 2. 硬件事实与候选 S 表

### 2.1 已验证的 20P SuperMini 布局

20P 排针布局已验证如下：

| 侧 | 位置（从上到下） | 标注 / GPIO | 当前板级用途 |
|---|---|---|---|
| 左（Type-C 侧起） | 1 | TX = GPIO16 | UART0 TX |
| 左 | 2 | RX = GPIO17 | UART0 RX |
| 左 | 3 | GPIO0 | ADC 逻辑输入 1 / VBAT（ADC1_CH0） |
| 左 | 4 | GPIO1 | ADC 逻辑输入 2 / CURRENT（ADC1_CH1） |
| 左 | 5 | GPIO2 | I2C SCL（NOGYRO 禁用） |
| 左 | 6 | GPIO3 | I2C SDA（NOGYRO 禁用） |
| 左 | 7 | GPIO4 | LP UART RX；MTMS strapping |
| 左 | 8 | GPIO5 | LP UART TX；MTDI strapping |
| 左 | 9 | GPIO6 | UART1 TX |
| 左 | 10 | GPIO7 | UART1 RX |

| 侧 | 位置（从上到下） | 标注 / GPIO | 当前板级用途 |
|---|---|---|---|
| 右 | 1 | 5V | 电源 |
| 右 | 2 | GND | 地 |
| 右 | 3 | 3.3V | 电源 |
| 右 | 4 | GPIO20 | PWM 候选 |
| 右 | 5 | GPIO19 | PWM 候选 |
| 右 | 6 | GPIO18 | PWM 候选 |
| 右 | 7 | GPIO15 | 状态 LED |
| 右 | 8 | GPIO14 | PWM 候选 |
| 右 | 9 | GPIO9 | PWM 候选；BOOT strapping |
| 右 | 10 | GPIO8 | WS2812 DIN |

右排针为 5V、GND、3.3V、GPIO20、GPIO19、GPIO18、GPIO15、GPIO14、GPIO9、GPIO8，合计 10P。

### 2.2 引脚预算、PWM 通道上限与频率分组

- 20P 减去 3 个电源脚，共有 17 个 GPIO。
- 排除 UART0 TX/RX（GPIO16/GPIO17）后，剩 15 个候选 GPIO；若 UART0 采用 SBUS simplex RX 释放 GPIO16，则最多 16 个候选。
- ESP32-C6 同时可用的硬件 PWM 通道上限是 12：
  - LEDC：6 通道 / 4 个 timer。
  - MCPWM：6 通道 / 3 个 operator；成对通道 6/9、7/10、8/11 共享同一个 operator/频率。
  - `HAL_PWM_MAX_CHANNELS=12`，`PIN_RESOURCE_MAX_OUTPUTS=12`。
- 15 个候选不等于 15 路同时输出。`1 ESC + 14 servo` 共 15 路同时输出在物理上不可能。
- 频率分组约束：
  - LEDC 最多 4 个不同频率。
  - MCPWM 有 3 个 operator，成对通道必须同频。
  - GPIO matrix 把物理引脚与 timer 通道解耦，引脚不决定 timer。
  - 目标示例：1 路 motor 使用 333Hz，加上最多 11 路 servo 使用 50Hz，在通道/timer 分组选择正确时可以装入 12 个通道；例如 motor 独占一个 LEDC timer 的 1 个通道，50Hz servo 使用另一个 LEDC timer 的剩余 5 个 LEDC 通道，并占用 MCPWM 的 6 个通道（3 个 operator），合计 12 通道。该组合依赖具体的通道/timer 分组，不能任意拉伸。
- 当前固件没有 333Hz 常量：`pwmOutputResolveFrequency()` 中 motor 标准固定为 400Hz，servo 默认跟随 `servo_pwm_rate`（50Hz）。`FC_C6_NOGYRO` 需要显式的 target/policy 333Hz 用于 motor 输出（见 §8 待确认项）。
- C6 的 LP UART 使用固定焊盘 GPIO4 RX / GPIO5 TX（ESP-IDF `uart_pins.h`；LP core UART 固定 IOMUX 路径），不能移动到任意引脚。
- GPIO4/GPIO5 同时是 MTMS/MTDI strapping 引脚；GPIO9 是 BOOT strapping 引脚。

### 2.3 基准候选 S 表（提案）

以下 S1..S15 是**基准提案**（proposal），实现前需确认（见 §8）。该顺序支持工作示例中的 `S6=WS2812`、`S8/S9=UART1`。

| 候选 | GPIO | 板级/外设能力 | NOGYRO 默认声明 | 运行时释放为 PWM 候选的条件 |
|---|---|---|---|---|
| S1 | GPIO20 | 普通 GPIO / PWM | 无占用 | 始终候选，按分配顺序使用 |
| S2 | GPIO19 | 普通 GPIO / PWM | 无占用 | 始终候选 |
| S3 | GPIO18 | 普通 GPIO / PWM | 无占用 | 始终候选 |
| S4 | GPIO14 | 普通 GPIO / PWM | 无占用 | 始终候选 |
| S5 | GPIO9 | 普通 GPIO / PWM；BOOT strapping | 无占用 | 始终候选 |
| S6 | GPIO8 | WS2812 DIN | `feature_led_strip` 声明 | `feature_led_strip` 关闭时释放 |
| S7 | GPIO15 | 状态 LED | `feature_status_led` 声明 | `feature_status_led` 关闭时释放 |
| S8 | GPIO6 | UART1 TX | 随 port 1 配置声明 | port 1 未配置或仅 RX 时释放 |
| S9 | GPIO7 | UART1 RX | 随 port 1 配置声明 | port 1 未配置或仅 TX 时释放 |
| S10 | GPIO4 | LP UART RX；MTMS strapping | 随 port 2 配置声明 | port 2 未配置或仅 TX 时释放 |
| S11 | GPIO5 | LP UART TX；MTDI strapping | 随 port 2 配置声明 | port 2 未配置或仅 RX 时释放 |
| S12 | GPIO0 | ADC 逻辑输入 1 / VBAT（硬件 ADC1_CH0） | `vbat_adc_channel` 非 NONE 时声明 | `vbat_adc_channel` 为 NONE 时释放 |
| S13 | GPIO1 | ADC 逻辑输入 2 / CURRENT（硬件 ADC1_CH1） | `current_adc_channel` 非 NONE 时声明 | `current_adc_channel` 为 NONE 时释放 |
| S14 | GPIO2 | I2C SCL；NOGYRO 禁用 I2C | 无占用 | 始终候选（NOGYRO 永不声明 I2C） |
| S15 | GPIO3 | I2C SDA；NOGYRO 禁用 I2C | 无占用 | 始终候选（NOGYRO 永不声明 I2C） |

说明：

- 表中 `ADC1/VBAT`、`ADC2/CURRENT` 描述的是逻辑 ADC 通道（对应现有 `vbat_adc_channel`、`current_adc_channel` 参数值 1/2），不是 ESP32 ADC 单元号；现有 C6 定义中 GPIO0、GPIO1 均为 ADC1 硬件通道。
- S1..S15 不包含 GPIO16/GPIO17。GPIO17 固定为 UART0 RX；GPIO16 仅在 UART0 采用 simplex RX（SBUS RX-only 等）时释放。可作为可选 S16，但**仅作为可选/待决策项**，不属于基准 S1..S15（见 §8）。
- 若 `port 2` 配置为 LP UART，GPIO4/GPIO5 的使用必须遵守 LP core 固定 IOMUX 路径；释放为 PWM 候选仅表示该引脚可被 PWM 分配，不改变 LP UART 的固定焊盘事实。

### 2.4 旧 TARGET 冻结清单

以下旧 TARGET 引脚与默认映射不得修改：

| 项目 | `FC_C6_GY87`（冻结） | `FC_S3_GY87`（冻结） |
|---|---|---|
| `TARGET_OUTPUT_SLOTS` 引脚顺序 | 20 / 19 / 18 / 14 / 9 / 0 / 1 / 6 / 7（slot 0 为 motor） | 9 / 10 / 11 / 12 / 13 / 8 / 7（slot 0 为 motor） |
| UART0 | TX GPIO16 / RX GPIO17 | TX GPIO43 / RX GPIO44 |
| UART1 | TX GPIO6 / RX GPIO7 | TX GPIO1 / RX GPIO2 |
| port 2 | LP UART TX GPIO5 / RX GPIO4 | 第三个 HP UART TX GPIO5 / RX GPIO6 |
| I2C | SCL GPIO2 / SDA GPIO3 | SCL GPIO3 / SDA GPIO4 |
| ADC | GPIO0 / GPIO1 | 未定义 ADC 引脚 |
| LED strip | GPIO8 | WS2812 GPIO48 |
| 状态 LED | GPIO15 | 无 |

## 3. iNav 8.0 基准与当前项目差距

### 3.1 iNav 8.0 基准

- 目标输出由不可变的 `timerHardware[]` 表描述。
- 输出用途使用 flags：`TIM_USE_OUTPUT_AUTO = TIM_USE_MOTOR | TIM_USE_SERVO`；LED 使用 `TIM_USE_LED`。
- `MSP2_INAV_OUTPUT_MAPPING_EXT2` 报告 timer id、usageFlags 与 LED label。
- Configurator 根据 output mapping 渲染 S1..SN（`tabs/mixer.js`、`js/outputMapping.js`），并支持 timer override：`AUTO` / `MOTORS` / `SERVOS` / `LED`。

### 3.2 当前项目实现差距（现状，不是目标行为）

- `TARGET_OUTPUT_SLOTS` 固定描述 pin/domain/frequency/protocol；没有 AUTO domain。
- `pin_plan` 使用固定 slot 模型。
- `rcOutputPlanSlotCount()` 把输出数量限制到 `HAL_PWM_MAX_CHANNELS`（12）；`rcOutputBuildServoMap()` 压缩可用的非 motor slot，生成 `s_servoSlots[]`。
- `MSP2_INAV_OUTPUT_MAPPING_EXT2` 当前把 slot index 当作 timer id，只返回 0x04（motor）或 0x08（servo）flags，LED label 恒为 0；该偏差记录在 `docs/fc/alignment/msp-e-result.md`。
- 当前 `pin_plan` 优先级为 `SPI > I2C > UART > ADC > MOTOR > SERVO > STATUS_LED > LED_STRIP`；LED strip 优先级最低，状态 LED 是独占保留，这不符合期望的“非 PWM feature 先于 PWM”顺序。
- `fcMain()` 当前无条件通过 `TARGET_I2C_*` 初始化 I2C，并无条件通过 `TARGET_STATUS_LED_GPIO` 初始化状态 LED；`ledConfigApplyStrip()` 会直接初始化 GPIO8 而不检查 pin plan；`ledConfigSetFeatureEnabled(false)` 缺少完整的 deinit/reconfigure。
- 当前 servo 映射依赖 `s_servoSlots[]` 与 `mixerGetRequiredServoOutputs()`（其语义为最大 `targetChannel + 1`），候选模型必须重新定义需求计算并兼容这些旧语义。

### 3.3 无传感器解锁门槛缺口

当前代码存在以下与 NOGYRO 冲突的现状：

- `fcMain()` 在 gyro 校准未完成时会启动 boot gyro，即使板上没有 IMU。
- `rcOutputComputeArmingDisableFlags()` 检查 `health != NULL && !calibGyroCalibrationComplete()`；`sensorBusHealth()` 始终返回非空指针，因此会置位 `ARMING_DISABLED_SENSORS_CALIBRATING`。
- 同一函数中 `rcOutputSmallAngleState()` 在 attitude 无效时返回 0，会置位 `ARMING_DISABLED_NOT_LEVEL`。
- `sensorBusHardwareHealthy()` 在自动选择硬件的情况下也可能造成解锁阻断。

`FC_C6_NOGYRO` 需要显式的 no-IMU/no-sensor TARGET 策略，跳过这些传感器相关门控，同时保留 RC link、failsafe、throttle、ARM 等安全解锁检查。

## 4. 策略、优先级与分配语义

### 4.1 候选 S 池与运行时可用性来源

候选 S 池在编译期固定；运行时可用性完全从既有配置推导，**不新增持久化字段**。

| 声明来源 | 声明规则 |
|---|---|
| UART（固定虚拟端口 0/1/2） | 由各自 `functionMask`、provider、comm mode 决定。simplex RX 只声明 RX 引脚；simplex TX 只声明 TX 引脚；full duplex/half duplex 声明 RX 与 TX。port function 为 NONE 时不声明引脚。SBUS RX-only 为 simplex RX，只声明 UART0 RX GPIO17，释放 UART0 TX GPIO16。LP UART 固定 GPIO4 RX / GPIO5 TX。 |
| LED strip | `feature_led_strip` 启用时声明 S6/GPIO8。 |
| 状态 LED | `feature_status_led` 启用时声明 S7/GPIO15。 |
| I2C | `FC_C6_NOGYRO` 不包含 I2C，因此 S14/S15 永不被 I2C 声明。 |
| ADC | 仅当既有 `vbat_adc_channel` / `current_adc_channel` 非 NONE 时声明对应引脚，保持与当前 `addAdcRequests` 等价的语义。NOGYRO 默认使用 NONE/0（见 §5.4）；示例：VBAT ADC 启用声明 S12，CURRENT 禁用则 S13 保持空闲。 |
| PWM 输出需求 | 活跃 motor/servo mixer 需求，不是全部候选。 |

### 4.2 候选模型优先级

候选模型优先级（高到低）：

```text
UART > LED strip / status LED > ADC（已启用通道）> MOTOR > SERVO > unused candidate
```

- LED strip 与状态 LED 均属于非 PWM feature，先于 ADC 与 PWM 分配；两者各自固定候选 S6/S7，实际是否声明由 feature 开关决定。
- ADC 只对已启用的逻辑通道声明。
- MOTOR 先于 SERVO。
- 未被任何声明占用的候选保持 unused candidate。
- 旧 TARGET 保持当前优先级与行为不变。

### 4.3 候选模型分配顺序

1. 构建空闲候选列表：使用固定 S 编号（不重新编号）。先按 §4.1 扣除所有被声明的候选。
2. 分配活跃 motor rule：按 active mixer 的 motor rule 数量与顺序，依次把每条 motor 输出分配给空闲候选中 S 编号最小者；motor 输出必须使用 333Hz 分组。
3. 分配活跃 servo 输出：取 active servo rules 中**去重后的 `targetChannel` 集合**，按 `targetChannel` 升序排列；不得只用 rule 条数代替（同一 `targetChannel` 的多条 rule 只对应一个物理输出），并注意旧 `mixerGetRequiredServoOutputs()` 的 `max targetChannel + 1` 是 legacy 语义。把每个需要输出的 targetChannel 依次分配给剩余空闲候选中 S 编号最小者。
4. 在达到 12 个活跃硬件 PWM 通道或候选耗尽时停止。多余未分配的 servo 条目被跳过/标记，不映射到其他引脚。
5. 结果规则：
   - motor 必需输出无法分配：阻止解锁并报告错误（是否以该规则最终实现，见 §8 待确认项）。
   - 可选 servo 或高 index S 短缺：不置位 `ARMING_DISABLED_PWM_OUTPUT_ERROR`，报告未分配数量；保留 RC、failsafe、throttle、ARM 等其余解锁检查。

### 4.4 计算示例（基于用户给定场景）

假设状态 LED 默认关闭，NOGYRO 无 I2C，串口/功能配置如下：

```text
15 candidate S
  -> UART1 full duplex 声明 S8/S9                 -> 13 空闲
  -> LED strip 声明 S6                            -> 12 空闲
  -> 仅 VBAT ADC 声明 S12                          -> 11 空闲
  -> 1 ESC（1 条 motor rule）占用 1 个空闲候选     -> 10 空闲
  -> 11 条独立 servo 条目
       -> 分配 10 条，跳过 1 条
       -> 活跃输出 = 1 + 10 = 11 <= 12
```

在该示例中，若按 S 顺序且 S1 为第一个空闲候选，则 motor 使用 S1；servo 使用后续 10 个空闲候选（例如 S2/S3/S4/S5/S7/S10/S11/S13/S14/S15，具体以实际扣除后的列表为准）；第 11 条 servo 被跳过。S13/S14/S15 因 CURRENT 禁用且无 I2C 而可成为 servo 候选。

补充示例：

- 没有任何非 PWM 声明时：15 个候选全部空闲；1 motor + 11 servo 达到 12 个活跃通道上限，剩余空闲候选不能再分配输出。
- `1 motor + 14 servo` 共 15 个同时输出：物理上不可能。

### 4.5 硬件通道分配与频率分组

活跃输出分配分为两层，S 引脚与硬件通道相互独立：

- 硬件通道由活跃输出的频率分组决定：按频率把输出分配到 LEDC/MCPWM 通道与 timer/operator。
- 示例：motor 的 333Hz 使用独立 LEDC timer/group；50Hz servo 共享另一个 LEDC timer 并占用 MCPWM operator。若频率分组超过 LEDC 4 个 timer、MCPWM 3 个 operator 或违反 MCPWM 成对同频约束，则拒绝该分配。
- 选定硬件通道后，通过 GPIO matrix 把该通道路由到分配到的 S 引脚。
- 候选容量（15，或可选 S16 后 16）与活跃硬件通道容量（最多 12）是两个独立上限；任何情况下活跃输出不得超过 12。

## 5. 双模型兼容架构

### 5.1 编译期输出模型选择器

新增编译期 TARGET 输出模型选择器，候选命名如下（**最终宏名由实现确定**）：

- `TARGET_OUTPUT_MODEL_LEGACY`
- `TARGET_OUTPUT_MODEL_CANDIDATE_S`

绑定关系：

- `FC_C6_GY87` 与 `FC_S3_GY87` 选择 legacy 模型，输出路径保持逐字节/逐行为等价。
- `FC_C6_NOGYRO` 选择 candidate S 模型。

模型选择是编译期决定；共享的 `serialConfig`、mixer、feature 参数与参数表格式不因模型而分叉。

### 5.2 Legacy 模型

旧 TARGET 必须继续使用：

- 精确的 `TARGET_OUTPUT_SLOTS`（固定 pin/domain/frequency/protocol）。
- 固定域语义，无 AUTO domain。
- 精确的 `TARGET_PWM_CHANNEL_MAP`。
- 现有 `pin_plan` 优先级与固定 slot 行为。
- 现有 `s_servoSlots[]`、`mixerGetRequiredServoOutputs()`、PWM 可用性/解锁错误语义。
- 现有 I2C、状态 LED、LED strip 初始化与运行行为。

旧 TARGET 不做迁移，不因新模型改变默认值或输出结果。

### 5.3 Candidate S 模型

`FC_C6_NOGYRO` 使用：

- 新的候选 S 表和 TARGET 能力声明。
- 运行时 resolver：从现有 serialConfig、feature 参数、ADC 参数与 active mixer 推导声明与需求。
- 分配器：按 §4.3 执行 motor-first、servo-next、12 通道上限与频率分组。
- 输出结果除既有字段外，暴露：pin、硬件 channel、domain、frequency、source S、未分配数量（unassigned count）。

避免复制两套策略：legacy 与 candidate 通过概念上的 adapter interface/factory 隔离（例如同一输出模型入口选择 legacy 表处理或 candidate resolver/allocator），公共的配置读取与安全逻辑保持共享。具体结构体/函数命名由实现确定。

### 5.4 存储与配置兼容

- **不得提升 `STORAGE_VERSION`（当前 36）**，不得新增参数、PG block 或改变字段顺序。当前 storage 只接受当前版本；参数行数不匹配会重置 legacy 单元；没有迁移路径。
- 所有 candidate 分配都从既有配置字段推导，不增加新的持久化字段；旧配置 blob 必须在旧 TARGET 与新 TARGET 上都原样加载。
- 旧配置在 NOGYRO 上：`serialConfig`、features、ADC channel 参数、mixer rules 保持原有含义；目标默认值在编译期确定；不得静默重置配置；额外/高 index S 分配由确定性算法推导；旧配置中的 LED/ADC 设置仍按原语义声明对应引脚。
- 新 NOGYRO 配置在旧 TARGET 上：存储格式兼容，但旧 TARGET 没有 candidate 分配器，只按固定 slots 解释，不产生候选动态分配。
- 目标默认值提案：
  - NOGYRO 需要 UART0 默认场景：`RX_SERIAL` / provider `SBUS`；simplex RX 下 TX GPIO16 不受占用影响。UART1 与 port 2 默认 `NONE`。
  - ADC/current 默认 `NONE`（`vbat_adc_channel=0`、`current_adc_channel=0`）。
  - LED feature 默认值待决策：提案为默认关闭以释放 S6/S7；但显式保存的旧值仍生效，旧 TARGET 默认不变。
  - `port_config_defaults.h` 当前缺少 SBUS provider 默认分支（现有分支只产生 CRSF/IBUS）；实现时增加目标特定的编译期默认值，不改变存储 schema。`PORT_PROVIDER_SBUS` 枚举本身已存在。

### 5.5 CLI/MSP 兼容与 Configurator 风险

- 旧 TARGET 的 CLI/MSP 响应必须完全不变：`resource` 旧输出逐行不变，旧 `MSP2_INAV_OUTPUT_MAPPING_EXT2` 等 output mapping payload 布局不变。
- 新 TARGET 的候选/未分配报告必须是**新增、只读**的输出，不得改变旧客户端行为。
- Configurator 兼容风险：标准 EXT2 是静态条目，没有表示“运行时不可用”的字段；旧 Configurator 可能把候选 S 条目直接显示为输出条目。任何扩展必须只在 candidate 模型/TARGET 上以新增方式提供；第一版实现以 CLI/`resource` 为权威报告面。
- 不改变 legacy 的既有 MSP 命令 payload 布局。

### 5.6 无传感器/I2C 门控

`FC_C6_NOGYRO` 通过目标能力声明 no-IMU/no-sensor/no-I2C：

- 跳过 `halI2cInit()` 与 `sensorBusInit()`。
- 传感器硬件默认选择为 NONE。
- 仅在 no-IMU 目标上跳过依赖 IMU/传感器的启动与解锁检查：boot gyro 启动、传感器校准（gyro/accel/mag/baro/pitot/MSP sensor）、`ARMING_DISABLED_NOT_LEVEL`、传感器硬件健康 `HARDWARE_FAILURE`。
- 保留所有非传感器解锁检查：RC link、failsafe、throttle、ARM 开关、prearm、CLI、系统过载、导航安全、landing、servo autotrim、PWM 错误等。
- 旧 TARGET 的传感器/I2C 初始化与解锁检查不变。

### 5.7 容量与模块边界

- `HAL_PWM_MAX_CHANNELS=12` 与活跃硬件输出数组容量保持 12。
- 候选池需要独立容量（基准 15，可选 S16 后 16），不得把候选数量直接当作活跃数组大小；旧 `PIN_RESOURCE_MAX_OUTPUTS` 语义对 legacy 保持 12 不变。
- 实现涉及并需保护旧路径的区域：

| 区域 | Legacy 保护要求 | Candidate 模型职责 |
|---|---|---|
| `main/pwm/output_slot.*` | 旧 `TARGET_OUTPUT_SLOTS` 与 `outputSlot*` API 结果不变 | 提供 candidate 候选表访问或由 candidate resolver 独立持有 |
| `main/config/pin_plan.*` | 旧优先级、固定 slot 与 `resource` 行为不变 | 声明扣除、候选可用性、结果映射；与旧 `pinPlanResolve` 路径隔离 |
| `main/rc/rc_output.c` | 旧 `s_servoSlots`、`mixerGetRequiredServoOutputs`、PWM 解锁语义不变 | candidate 分配、12 通道上限、未分配 servo 报告与解锁规则 |
| `main/pwm/pwm_output.c` | 旧 slot 频率解析（motor 400Hz、servo `servo_pwm_rate`）不变 | candidate motor 333Hz policy、频率分组与硬件通道映射 |
| `main/fc_main.c` | 旧 I2C/状态 LED/boot gyro 路径不变 | no-IMU/no-I2C 目标跳过门控、候选输出初始化 |
| `main/led/led_config.*`、`main/led/status_led.*` | 旧初始化和 feature 行为不变 | 按 pin plan/候选声明决定是否初始化；关闭时完整 deinit/reconfigure；不直接抢占 GPIO8/GPIO15 |

## 6. TARGET 配置、默认值与构建集成

（以下为实施说明，本文不修改任何代码或配置。）

### 6.1 `main/targets/FC_C6_NOGYRO.h`

新增 TARGET 头文件，声明：

- 候选 S 表（S1..S15，GPIO 与能力映射）。
- UART 引脚能力：UART0 GPIO16/17、UART1 GPIO6/7、LP UART 固定 GPIO4/5。
- 无 I2C 能力。
- ADC 默认值 NONE；ADC 能力引脚仍为 GPIO0/GPIO1。
- LED 引脚：strip GPIO8（S6）、状态 LED GPIO15（S7）。
- motor 333Hz 输出策略。
- no-IMU/no-sensor 能力标志。
- 选择 candidate S 输出模型。

注意：`FC_C6_NOGYRO` 的候选数量为 15（可选 16），活跃硬件 PWM 上限仍为 12；实现不得把候选数量直接赋给 `TARGET_PWM_CHANNELS` 或导致旧式活跃数组扩容到 15/16。若复用 `esp32c6_common.h`，需要确保该共享头不改变旧 TARGET 默认值，并在 TARGET 侧显式保持活跃容量为 12。

### 6.2 构建与选择集成

实施时需更新以下位置（名称按现有工程约定，最终以实现为准）：

| 文件 | 更新内容 |
|---|---|
| `main/Kconfig.projbuild` | 在 `TARGET_INSTANCE` choice 增加 `FC_C6_NOGYRO`（`CONFIG_TARGET_FC_C6_NOGYRO`） |
| `main/target_config.h` | 包含 `targets/FC_C6_NOGYRO.h`；保持旧 TARGET 分支不变 |
| `main/platform_def.h` | 将 `CONFIG_TARGET_FC_C6_NOGYRO` 映射为 `TARGET_ESP32C6` / `TARGET_FC_C6_NOGYRO` / `TARGET_FC_APP`；更新无 TARGET 错误信息 |
| `main/CMakeLists.txt` | 在 ESP32-C6 平台分支纳入 `FC_C6_NOGYRO`；如使用 LP UART，同步 LP UART 源文件/LP core 条件 |
| `tools/target.sh` | 在 `sdkconfig_defaults_for` 增加 `FC_C6_NOGYRO` 分支 |
| `sdkconfig.defaults.fc_c6_nogyro`（及对应的 `sdkconfig.fc_c6_nogyro`） | 新 TARGET 构建配置默认值；具体命名与现有 `sdkconfig.defaults.fc_*` 约定一致 |

兼容约束：

- 旧 TARGET 头文件（`FC_C6_GY87.h`、`FC_S3_GY87.h`）保持原样。
- 不修改共享 `esp32c6_common.h` 使旧 TARGET 默认值发生变化；必要的 target-specific 共享宏放在新 TARGET 专属或兼容的分支中。

## 7. 验证与验收矩阵

以下为实施后的验证计划；当前文档阶段不运行构建或测试。实施后的 host/构建验证命令按项目现有入口执行：

```bash
cmake -S test -B test/build && cmake --build test/build -j
(cd test/build && ctest --output-on-failure)
tools/target.sh build FC_C6_GY87
tools/target.sh build FC_S3_GY87
tools/target.sh build FC_C6_NOGYRO
```

### 7.1 旧目标回归

| ID | 测试/检查 | 期望结果 |
|---|---|---|
| L1 | 构建 `FC_C6_GY87` 与 `FC_S3_GY87` | 两者编译通过，目标选择与平台源不变 |
| L2 | 运行既有 host `ctest` | 既有测试全部通过 |
| L3 | 比较旧 `pin_plan` / `rc_output` / `storage` / MSP / console 输出 | 与实施前基线一致；`resource` 旧输出、旧 output mapping payload 逐字节/逐行不变 |
| L4 | 加载既有 v36 配置 blob 到旧 TARGET | 原样加载，字段值和行为不变 |
| L5 | 审查旧 TARGET 头文件与默认值 | 无任何旧 TARGET 引脚/默认/存储 schema/CLI/MSP 变化 |

### 7.2 新目标 `FC_C6_NOGYRO`

| ID | 测试/检查 | 期望结果 |
|---|---|---|
| N1 | 构建 `FC_C6_NOGYRO` | 编译通过；C6 平台与 LP UART 条件正确 |
| N2 | 候选映射检查 | S1..S15 按 §2.3 固定；S1..S15 不含 GPIO16/17；候选池编译期固定 |
| N3 | UART 声明/释放 | port 0/1/2 的 function/provider/comm mode 正确声明引脚；simplex 只占用所用方向；full duplex 占用双方；未配置 port 释放全部引脚 |
| N4 | LED/ADC 声明/释放 | `feature_led_strip` 控制 S6；`feature_status_led` 控制 S7；仅非 NONE ADC 通道声明 S12/S13；关闭时释放；NOGYRO 永不因 I2C 声明 S14/S15 |
| N5 | 工作示例计数 | 15 → UART1 S8/S9 → 13 → LED S6 → 12 → VBAT S12 → 11 → 1 ESC → 10 → 11 servo 条目分配 10、跳过 1；活跃 1+10=11 ≤ 12 |
| N6 | 12 活跃通道上限 | 无任何非 PWM 声明时，1 motor + 11 servo 达到 12 上限；第 12 个 servo 之后的条目被跳过/标记，不映射到其他引脚 |
| N7 | 多余 servo 处理 | 额外/高 index servo 被跳过并报告 unassigned；未分配失败不置位 `ARMING_DISABLED_PWM_OUTPUT_ERROR` |
| N8 | motor 缺失处理 | 必需 motor 输出无法分配时报告错误并阻止解锁（规则待 §8 最终确认） |
| N9 | 无传感器解锁 | 无 IMU 时不因 gyro 校准、attitude invalid 或传感器硬件健康置位 `ARMING_DISABLED_SENSORS_CALIBRATING`、`ARMING_DISABLED_NOT_LEVEL` 或传感器 `ARMING_DISABLED_HARDWARE_FAILURE`；不启动 boot gyro |
| N10 | 安全解锁保留 | RC link、failsafe、throttle、ARM 开关及其他非传感器解锁检查仍按原语义阻止/允许解锁 |
| N11 | 无 I2C 与 S14/S15 可用 | NOGYRO 不调用 `halI2cInit`/`sensorBusInit`；S14/S15 不被 I2C 占用，可被分配为 PWM 候选 |
| N12 | 频率分组 | motor 输出 333Hz 使用正确独立分组；servo 50Hz 可共享 LEDC timer 并占用 MCPWM operator；整体不超过 12 通道 |
| N13 | timer 分组拒绝 | 当频率分组超过 LEDC 4 timer、MCPWM 3 operator 或违反成对同频约束时，拒绝该分配并报告错误 |
| N14 | Configurator / 报告 | candidate/未分配报告为新增只读输出；CLI/`resource` 为第一版权威；Configurator 对候选/不可用标记的处理标记为 `DEFERRED`/`UNKNOWN`，待实现和实测 |

### 7.3 配置兼容

| ID | 测试/检查 | 期望结果 |
|---|---|---|
| C1 | 同一 v36 blob 分别在旧 TARGET 与新 TARGET 加载 | 两者均成功加载，无 storage 错误，字段值保持 |
| C2 | 旧 TARGET 加载后行为 | 旧 TARGET 行为完全不变 |
| C3 | 新 TARGET 加载旧配置 | 按现有 serialConfig/features/ADC/mixer 确定性推导 candidate 输出；不静默重置；旧 LED/ADC 配置仍声明对应引脚 |
| C4 | 新 TARGET 配置保存后旧 TARGET 加载 | 格式兼容；旧 TARGET 只按固定 slots 解释，无 candidate 分配 |
| C5 | 版本检查 | `STORAGE_VERSION` 保持 36；无参数表/PG block 增删或顺序变更 |

### 7.4 板上待验证项（`DEFERRED` / `UNKNOWN`）

| ID | 项目 | 当前状态 |
|---|---|---|
| B1 | C6 烧录与上电启动 | `DEFERRED`（未实施，未烧录） |
| B2 | 示波器测量 motor 333Hz 与 servo 50Hz 波形 | `DEFERRED` |
| B3 | UART0 SBUS RX-only 接收与 GPIO16 释放验证 | `DEFERRED` |
| B4 | UART1 遥测与 port 2 / LP UART 固定引脚验证 | `DEFERRED` |
| B5 | LED strip（GPIO8/S6）与状态 LED（GPIO15/S7）实际行为 | `DEFERRED` |
| B6 | ADC VBAT/CURRENT 采样与引脚声明 | `DEFERRED` |
| B7 | 12 通道同时输出与频率分组实测 | `DEFERRED` |
| B8 | GPIO4/5（MTMS/MTDI）与 GPIO9（BOOT）strapping 上电行为 | `DEFERRED` / `UNKNOWN` |
| B9 | Configurator 显示与候选/不可用条目兼容性 | `DEFERRED` / `UNKNOWN` |

## 8. 范围外与待决策事项

### 8.1 明确排除

- 15 路同时 PWM 输出：物理上不可能；本设计不包含 software PWM、RMT fallback 或外部扩展器。
- 任意运行时 UART GPIO 重映射：固定 UART 引脚，仅支持 iNav 风格 function 绑定，不在范围内。
- I2C / 传感器支持：不属于 `FC_C6_NOGYRO`。
- 存储 schema / 版本变更：不修改 `STORAGE_VERSION`；如果将来确实需要持久化逐 S 映射，必须另立迁移方案。

### 8.2 实现前待确认（决策项）

1. S1..S15 的最终映射与顺序（§2.3 为基准提案）。
2. 是否启用可选 S16=GPIO16（仅 UART0 simplex RX 释放时）。
3. LED strip 与状态 LED 的默认开关值（提案：默认关闭以释放 S6/S7；显式存储值仍生效）。
4. motor 333Hz policy 的最终定义（TARGET 固定值还是策略配置）。
5. 未分配 servo 条目的精确处理方式（跳过/标记/报告字段）。
6. Configurator/MSP 的新增只读报告格式（含是否扩展 0x210D 或使用新命令）。
7. motor 必需输出缺失时是否最终以阻止解锁并置位 `ARMING_DISABLED_PWM_OUTPUT_ERROR` 等方式实现（§4.3 按提案描述为阻止解锁并报告错误）。
