# ADC support — iNav voltage/current sampling on ESP32-C6/S3

Status: **implemented on ESP32-C6; ESP32-S3 mapping UNKNOWN; bench validation
pending.** 本文定义方案、边界与验收条件；实现已落在 ESP32 ADC HAL、battery
采样、pin_plan 与 CLI/MSP 配置面。

> Currentness note (2026-12-29): ADC pins/CLI/MSP behaviour remains current
> (C6 logical ADC 1/2 = GPIO0/1; S3 defaults `NONE`), but sections describing
> the 9-slot `TARGET_OUTPUT_SLOTS` model and `STORAGE_VERSION 34` are historical.
> Current output mapping is the candidate S model (GY87 12 candidates,
> NOGYRO 14 candidates with 12 active cap; see
> `docs/fc/candidate-output-model-design.md`), and current storage is version 39
> (`docs/fc/components/c2-storage.md`).

引脚是**能力**，不是永久功能：同一固件可以在 ADC 请求启用时把引脚用作 ADC，
在 ADC 请求关闭时恢复为 PWM。`TARGET_OUTPUT_SLOTS` 是默认 PWM 请求表，不是所有权；
`pin_plan` 按 **UART=3 > ADC=4 > motor=5 > servo=6** 解析运行时请求。

C6 默认映射：L3/GPIO0=`ADC_CHN_1`、L4/GPIO1=`ADC_CHN_2`；UART1 为
L9/GPIO6(TX)、L10/GPIO7(RX)。GPIO7 不具备 ADC 能力，因此 ADC 使用 GPIO0/1，
UART1 使用 GPIO6/7。GPIO0/GPIO1 与 GPIO6/GPIO7 仍保留在默认 PWM 请求表中：
ADC 或 UART1 活动时对应让位（槽为 `-1`），关闭后恢复 PWM。

Authority: iNav 8.0.0，源码树 `tools/reference/inav`。本文所有“iNav 行为”
均以该树的路径与行号为准；不以其它 clone、旧参考树（iNav 7.1.0-RC1）或记忆替代。

Platform scope: **ESP32-only**（ESP32-C6 / ESP32-S3）。STM32 平台源码
`stm32f401/` 只保留，不作设计约束；当前**不为 STM32 预留兼容机制**，包括
`timerHardware`/AF 定时器分配、STM32 `hal_pwm` 后端和跨平台 ADC HAL。
iNav 的 `adc_stm32f4xx.c` 只作为电压/电流业务逻辑与所有权模型的参考，不是要移植
的 STM32 target。

Scope:

- ADC 电池电压（`ADC_BATTERY`）与电流（`ADC_CURRENT`）采样；
- ESP32-C6 的能力映射及运行时 ADC/PWM/UART 请求；ESP32-S3 的待定映射；
- CLI / MSP 配置面与校准值；
- 与 `pin_plan` 的集成；
- 电池业务逻辑（公式、滤波、mAh 积分）从 iNav 的直接移植。

Non-scope:

- RSSI / 空速 ADC 消费者：只保留枚举与配置位，不实现驱动路径；
- 新的校准算法；
- 新的 MSP 命令或新的 wire 字段；
- 电压 offset：iNav 没有电压 offset，本文也不引入；
- 固件侧的输入钳位或“输入一定是 3.3 V”的假设；
- STM32 ADC/HAL 兼容层；STM32 不是当前支持目标。

Implementation status (2026-11-22):

- C6 target: UART1 on GPIO6/7; ADC logical 1/2 on GPIO0/1 (ADC1_CH0/CH1);
  output candidate slots are `20,19,18,14,9,0,1,6,7` with a 9-entry channel map.
- `vbat_adc_channel` default 1, `current_adc_channel` default 2; either can be
  set to 0 independently.  Disabled ADC channels do not create claims and their
  pins remain PWM candidates.
- Defaults: `vbat_scale=1076`, `current_meter_scale=376`,
  `current_meter_offset=1` (nearest integer mV to the measured 0.5 mV; iNav's
  wire field is int16 and this project does not invent a fractional field).
- Added `hw/hal_adc.h`, `esp32c6/hal_adc.c`, `esp32s3/hal_adc.c` and
  `main/sensors/adc.{c,h}`; C6/S3 use ESP-IDF oneshot ADC at 12 dB/12-bit.
- S3 defines no ADC pin and defaults both channels/meter types to NONE until
  board evidence exists.
- Bench validation against a known voltage/current source is still pending.

---

## 0. Provenance

### 0.1 公共符号与精确出处

| 符号 / 名称 | iNav 8.0.0 出处 | 说明 |
|---|---|---|
| `adcFunction_e`（`ADC_BATTERY`、`ADC_RSSI`、`ADC_CURRENT`、`ADC_AIRSPEED`、`ADC_CURRENT_HALL_MID`） | `src/main/drivers/adc.h:22-29` | 功能索引，顺序是 wire/配置契约 |
| `adcChannel_e`（`ADC_CHN_NONE`..`ADC_CHN_6`） | `src/main/drivers/adc.h:31-41` | 逻辑通道槽位，不是 GPIO |
| `drv_adc_config_t`、`adcInit`、`adcGetChannel`、`adcIsFunctionAssigned`、`adcGetFunctionChannelAllocation` | `src/main/drivers/adc.h:43-50`；实现 `src/main/drivers/adc.c:64-107,132-235` | 功能→通道映射与读数 API |
| `ADC_AVERAGE_N_SAMPLES` | `src/main/drivers/adc.h:52-58` | `USE_ADC_AVERAGING` 下为 20 |
| `adcChannelConfig_t`、`PG_ADC_CHANNEL_CONFIG` | `src/main/fc/config.h:100-104`；`src/main/fc/config.c:139-151` | 运行时把**功能**映射到**逻辑 ADC 通道号**；不是 GPIO，也不是运行时分配 |
| `VBAT_ADC_CHANNEL`、`CURRENT_METER_ADC_CHANNEL` 及缺省 `ADC_CHN_NONE` | `src/main/fc/config.c:89-97`；target 示例 `src/main/target/MATEKF405TE/target.h:143-164`、`src/main/target/FLYWOOH743PRO/target.h:154-161` | target 提供默认的逻辑通道号 |
| `ADC_CHANNEL_n_PIN` | 同上 target 示例 | 把逻辑通道 `ADC_CHN_n` 静态映射到物理引脚；只由 target 声明能力，实际归属由运行时请求决定 |
| `IOInit` 覆写 owner | `src/main/drivers/io.c:259-269` | 直接写 `ioRec->owner`/`resource`/`index`，**没有优先级仲裁**；iNav 的 PWM 冲突由 `pwm_mapping.c` 在运行时跳过 |
| PWM 引脚 claim | `src/main/drivers/pwm_output.c:160-182` | `IOInit(io, owner, RESOURCE_OUTPUT, ...)`；PWM 只从 target 的 timer 引脚表取脚 |
| timer 静态引脚表 | `src/main/drivers/timer.c:210-224` | `timerHardware[]` 是编译期能力表；具体输出由运行时映射决定 |
| PWM 输出运行时映射 | `src/main/drivers/pwm_mapping.c:313-374` | `pwmBuildTimerOutputList()` 遍历 `timerHardware[]`，按当前 mixer/servo 配置生成 motor/servo 输出表 |
| PWM/UART/ADC 运行时冲突 | `src/main/drivers/pwm_mapping.c:97-219` | `checkPwmTimerConflicts()`：UART 用 `doesConfigurationUsePort()` 判断；ADC 只判断 `ADC_CHANNEL_n_PIN` 是否定义 |
| PWM 输出不足错误码 | `src/main/drivers/pwm_mapping.c:62-69` | `PWM_INIT_ERROR_NOT_ENOUGH_MOTOR_OUTPUTS` / `PWM_INIT_ERROR_NOT_ENOUGH_SERVO_OUTPUTS` |
| motor/servo 数量检查 | `src/main/drivers/pwm_mapping.c:387-500` | `pwmInitMotors()` / `pwmInitServos()` 比较 mixer 需求与已分配 timer 输出；不足则设置错误 |
| PWM 输出错误 → 禁止解锁 | `src/main/fc/fc_init.c:500-508,891-903` | `pwmMotorAndServoInit()` 失败时 `ENABLE_ARMING_FLAG(ARMING_DISABLED_PWM_OUTPUT_ERROR)` |
| `ARMING_DISABLED_PWM_OUTPUT_ERROR` | `src/main/fc/runtime_config.c:46`；`src/main/fc/runtime_config.h:47` | arming flag 名 `"PWMOUT"`，位 `(1 << 27)` |
| CLI PWM 错误文本 | `src/main/fc/cli.c:4158` | `getPwmInitError()`/`getPwmInitErrorMessage()` 输出给 `status` |
| UART 是否被配置 | `src/main/io/serial.c:350-354` | `doesConfigurationUsePort()` 返回 `functionMask != 0`；未配置的 UART 不阻塞 PWM |
| `adcInit` 的通道 claim | `src/main/drivers/adc.c:132-235`；`src/main/drivers/adc_stm32f4xx.c:127-190` | 只初始化被使用的通道；`IOInit(..., OWNER_ADC, RESOURCE_ADC_CH1 + ...)` 静态 claim |
| CLI 名称 `vbat_adc_channel`、`current_adc_channel`、`rssi_adc_channel`、`airspeed_adc_channel`、`current_hall_adc_mid_channel` | `src/main/fc/settings.yaml:413-447` | 0 = disabled；范围 `ADC_CHN_NONE..ADC_CHN_MAX` |
| `vbat_meter_type`、`vbat_scale`、`current_meter_scale`、`current_meter_offset`、`current_meter_type` | `src/main/fc/settings.yaml:1124-1163` | 电压只有 scale，没有 offset；电流有 scale 与 offset |
| 电压公式 `getVBatSample()` | `src/main/sensors/battery.c:456-460` | iNav 侧 `ADCVREF=3300`、`0xFFF`、0.01 V；本树改用校准引脚 mV（§5.4） |
| 电流公式 `getAmperageSample()` | `src/main/sensors/battery.c:531-535` | 0.01 A；`scale` 单位 0.1 mV/A，`offset` 单位 mV |
| 电压源切换、PT1、justConnected | `src/main/sensors/battery.c:265-312` | `VOLTAGE_SENSOR_ADC` → `getVBatSample()`；HIL 覆盖在其后；1 Hz PT1 |
| 电流源切换、钳位、mAh 积分 | `src/main/sensors/battery.c:552-616` | `ADC`/`HALL_ADC` → `getAmperageSample()`；`MAX(0, amperage)`；`mAh = raw/(3600*100)` |
| `ADCVREF`、`AMPERAGE_LPF_FREQ` | `src/main/sensors/battery.c:66,73` | iNav 侧 3300 mV；1 Hz（本树不保留 `ADCVREF`，见 §5.4） |
| `MSP_ANALOG`（0x6E） | `src/main/fc/fc_msp.c:669-676` | 电压 /10 后以 u8 发送，电流为 int16 0.01 A |
| `MSP2_INAV_MISC`（0x2003） | `src/main/fc/fc_msp.c:820-863` | 41 字节；电池块在偏移 16..40 |
| `MSP_VOLTAGE_METER_CONFIG`（0x38）/ `MSP_SET_VOLTAGE_METER_CONFIG`（0x39） | `src/main/fc/fc_msp.c:1022-1034,2879-2894` | 4 字节；scale/10 与 cell 阈值/10；**无通道字段** |
| `MSP_CURRENT_METER_CONFIG`（0x28）/ `MSP_SET_CURRENT_METER_CONFIG`（0x29） | `src/main/fc/fc_msp.c:1036-1041,2896-2904` | 7 字节；scale、offset、type、capacity；**无通道字段** |
| `MSP2_INAV_BATTERY_CONFIG`（0x2005）/ `MSP2_INAV_SET_BATTERY_CONFIG`（0x2006） | `src/main/fc/fc_msp.c:883-909,2133-2179` | 29 字节；电压、cell、电流 offset/scale、容量；**无通道字段** |
| `resource` 中的 ADC 使用打印 | `src/main/fc/cli.c:3998-4015` | `configured` 与 `used` 两个视图，调试用 |
| STM32 平台 ADC 硬件初始化 | `src/main/drivers/adc_stm32f4xx.c:127-190` | `IOInit(...OWNER_ADC...)`、`adcHardwareInit()`；只作为平台职责参考 |

### 0.2 决策分类（MIRROR / MAP / CUSTOM）

| 条目 | 分类 | 依据 / 说明 |
|---|---|---|
| `adcFunction_e`、`adcChannel_e` 的数值与名字 | **MIRROR** | 直接照搬 `adc.h:22-41`；枚举值是配置面契约 |
| `adcInit` / `adcGetChannel` / `adcIsFunctionAssigned` / `adcGetFunctionChannelAllocation` 的语义 | **MIRROR** | 功能映射、NONE 返回 0、未分配返回 0，均照 `adc.c:64-107` |
| 电压/电流公式、PT1、mAh 积分、`MAX(0, ...)` | **MIRROR** | 照 `battery.c:265-312,456-460,531-535,552-616` |
| `vbat_adc_channel` / `current_adc_channel` 等 CLI 名称、范围、单位 | **MIRROR** | `settings.yaml:413-447` |
| `vbat_meter_type` / `vbat_scale` / `current_meter_scale` / `current_meter_offset` / `current_meter_type` | **MIRROR** | `settings.yaml:1124-1163`；电压无 offset |
| MSP 0x38/0x39、0x28/0x29、0x2005/0x2006、0x2003 的负载布局 | **MIRROR** | `fc_msp.c` 上述行；不得增加通道字段 |
| `adcChannelConfig_t` / `PG_ADC_CHANNEL_CONFIG` 的持久化承载 | **MAP** | iNav 用 PG 保存“功能→逻辑通道”；本树用参数表承载同名成员（见 §8），语义一致、入口不同 |
| `ADC_CHANNEL_n_PIN`、`VBAT_ADC_CHANNEL`、`CURRENT_METER_ADC_CHANNEL` | **MAP** | iNav 的 target 静态表：逻辑通道 → 物理引脚；本项目的实际归属由运行时请求 + `pin_plan` 优先级决定，不要求引脚永久独占 |
| `adcInit` 只 claim 被使用通道、`IOInit` 静态 claim | **MIRROR** | `adc.c:132-235`、`adc_stm32f4xx.c:127-190`、`io.c:259-269` |
| ADC 引脚在 iNav 中的运行时优先级仲裁 | **不存在** | `IOInit` 只覆写 owner；没有仲裁。项目 `pin_plan` 的优先级是**项目自己的运行时所有权解析器**，不是 iNav 行为 |
| `pin_plan` 中的 ADC 请求 | **CUSTOM（项目运行时所有权）** | 只在通道非 `NONE` 时生成；按 UART3 > ADC4 > motor5 > servo6 解析；这是项目行为，不是 iNav 分配器 |
| ADC 声明即排除 PWM（iNav） vs ADC 关闭释放 PWM（项目） | **CUSTOM / DEVIATION** | iNav `checkPwmTimerConflicts()` 只要 `ADC_CHANNEL_n_PIN` 定义就跳过该 PWM 引脚，不管 ADC 功能是否启用；项目 `pin_plan` 只在通道非 `NONE` 时 claim，这是为满足“ADC 关闭→PWM 可用”而引入的扩展 |
| PWM 输出数量 | **运行时结果，不是设计常量** | iNav 由 `pwmBuildTimerOutputList()` 计算；项目由 `pin_plan` 接受数计算；“5 路”只是特定配置的示例 |
| `hw/hal_adc.h` + `esp32c6/hal_adc.c` + `esp32s3/hal_adc.c` | **CUSTOM** | 平台实现，iNav 无对应物；行为必须与 MIRROR 层一致 |
| ESP-IDF `adc_oneshot`、`ADC_ATTEN_DB_12`、12-bit | **CUSTOM** | 平台采样手段；不改变公式与单位 |
| ESP-IDF `adc_cali` 逐芯片校准 | **CUSTOM（已采用）** | 平台层把 raw 转为引脚 mV；业务公式因此不再使用 `ADCVREF`/`0xFFF`，`vbat_scale` 仍是分压比，不吸收 ADC 增益误差（见 §5.4） |
| RSSI / AIRSPEED / HALL_ADC 的枚举与配置位 | **MAP（保留位）** | 枚举保留；消费者不实现，默认 NONE |
| 电压 offset | **不存在** | iNav 没有；禁止新增 |
| 新 MSP 命令、新 wire 字段 | **禁止** | 不登记为 MIRROR/MAP/EXT |

本表之外没有第四类；任何未登记的行为视为发明，不得进入实现。

### 0.3 iNav 静态映射与项目运行时所有权

**iNav 侧（只作为 MCU 物理映射的参考）：**

1. iNav 的 `ADC_CHN_1..6` 是**逻辑通道槽位**，不是 GPIO（`adc.h:22-50`）；本项目只实现 `ADC_CHN_1`、`ADC_CHN_2`，`ADC_CHN_3..6` 未定义。
2. target 用 `ADC_CHANNEL_n_PIN` 把逻辑槽位静态映射到物理引脚。
3. `adcChannelConfig_t`/`PG_ADC_CHANNEL_CONFIG` 只把**功能**（`ADC_BATTERY`、
   `ADC_CURRENT` 等）映射到逻辑槽位（`config.h:100-104`、`config.c:139-151`）；
   `vbat_adc_channel`/`current_adc_channel` 选择 target 已定义的逻辑通道。
4. `adcInit` 只为实际被功能使用的通道建立 `adcConfig[]`，并由
   `adcHardwareInit()` 用 `IOInit(..., OWNER_ADC, ...)` claim 对应引脚
   （`adc.c:132-235`、`adc_stm32f4xx.c:127-190`）；PWM 由
   `pwm_output.c:160-182` 以 `IOInit(..., RESOURCE_OUTPUT, ...)` claim。
5. `IOInit` 只是覆写 owner/resource/index，**不做优先级仲裁**（`io.c:259-269`）。
   iNav 没有项目 `pin_plan` 这样的通用优先级所有权记录；PWM 冲突由
   `pwm_mapping.c` 在运行时跳过。

**补充：iNav 的 PWM 输出数量是运行时结果，不是 target 常量。**
`timerHardware[]` 只是静态能力表（`timer.c:210-224`）；`pwmBuildTimerOutputList()`
（`pwm_mapping.c:313-374`）在运行时遍历它，调用 `checkPwmTimerConflicts()`
（`pwm_mapping.c:97-219`）跳过冲突，再按当前 mixer/servo 配置生成 motor/servo
输出表。UART 冲突只在 `doesConfigurationUsePort()` 为真时发生
（`serial.c:350-354`）；ADC 冲突只检查 `ADC_CHANNEL_n_PIN` 是否定义
（`pwm_mapping.c:186-214`），**不检查 `vbat_adc_channel`/`current_adc_channel`
当前是否选中**。因此 iNav 在 ADC 宏存在时就把该引脚从 PWM 排除，即使 ADC 功能
关闭。

**本项目（本设计实际采用的模型）：**

- 引脚是**能力**，不是永久绑定的功能。target 宏声明“这个引脚能做什么”
  以及“默认请求什么”；运行时配置决定当前归属。
- 本项目的 `pin_plan` 不复刻 iNav 的 `pwm_mapping`；它按运行时请求解析所有权。
  特别是：ADC 请求只在 `vbat_adc_channel`/`current_adc_channel` 非 `NONE` 时
  生成，因此 **ADC 关闭时同一引脚可以恢复 PWM**。这是对 iNav 的显式偏差/扩展
  （iNav 在 `ADC_CHANNEL_n_PIN` 定义时即排除 PWM），不是 iNav 已有行为。
- `TARGET_OUTPUT_SLOTS` 是**默认 PWM 请求表**，不是引脚所有权表
  （`docs/fc/pin-resource-architecture.md` §2.1/§2.3）。它不因 ADC 配置而静态改写。
- 运行时请求：
  - ADC：只有 `vbat_adc_channel`/`current_adc_channel` 非 `NONE` 时才生成；
  - UART：只有对应逻辑端口被配置了功能时才生成；
  - PWM：由 `TARGET_OUTPUT_SLOTS` 生成默认请求。
- `pin_plan` 按优先级解析冲突：**UART=3 > ADC=4 > motor=5 > servo=6**。
  - ADC 与 PWM 槽同脚：ADC 胜，该 PWM 槽在 ADC 请求活动期间为 `-1`；
    ADC 关闭并 refresh 后，槽恢复。
  - UART 与 PWM 槽同脚：UART 胜，该 PWM 槽在 UART 请求活动期间为 `-1`；
    UART 关闭并 refresh 后，槽恢复。
  - UART 与 ADC 同脚：UART 胜，ADC 请求被挡住；禁用 UART 或改 ADC 通道后恢复。
- 因此“ADC 关闭仍占着引脚”或“UART 关闭仍占着引脚”都不是本设计的模型；只有
  **当前活动的请求**参与所有权竞争。
- 缺失 target 引脚、非法通道号、重复的 target 映射属于硬错误；单纯的优先级重叠
  不是硬错误，而是正常的运行时所有权结果。

该运行时所有权层是**项目自有**的，不是 iNav 行为；iNav 的静态映射只说明
`ADC_CHANNEL_n_PIN` 到 MCU 引脚的物理对应关系。

---

## 1. Purpose and constraints

1. 移植的是 iNav 在 STM32 上的**电压/电流业务逻辑**，不是新的采样或校准算法。
2. 固件预定义逻辑 ADC 槽位 `ADC_CHN_1`、`ADC_CHN_2`；`ADC_CHN_3..6` 不分配、不允许选择。
   target 宏声明槽位到引脚的**能力**，CLI/运行时请求只在已定义的槽位中选择。
   C6 默认映射：`ADC_CHN_1 = GPIO0/L3`、`ADC_CHN_2 = GPIO1/L4`。
3. CLI 选择功能到通道：`vbat_adc_channel`、`current_adc_channel`。
4. CLI 与 MSP 都能读写 scale / offset；**没有电压 offset**，因为 iNav 没有。
5. 外部分压器/分流器的输出是否在 ADC 范围内由用户保证。固件不得假设输入为 3.3 V，
   也不得据此增加钳位或自动缩放。

### 1.1 输入范围

| SoC | 衰减 | 12 dB 标称可测范围 | 引脚绝对最大 | 本设计的使用条件 |
|---|---|---|---|---|
| ESP32-C6 | `ADC_ATTEN_DB_12` | 0..3300 mV | 约 3.6 V | 用户保证稳态 ≤ 3.0 V |
| ESP32-S3 | `ADC_ATTEN_DB_12` | 0..2900 mV | 约 3.6 V | 用户保证稳态 ≤ 3.0 V |

以上量程与绝对最大值为 Espressif 数据手册/TRM 的既有事实。S3 的 12 dB 标称范围低于
3.3 V，因此按 3.3 V 满量程设计的分压器在接近顶端时会进入非线性区；这是用户侧
分压比选择问题，固件不补偿、不钳位、不改变公式。

---

## 2. Architecture and layering

```
target capability:   ADC_CHANNEL_n_PIN (slot -> pin)
                     UART/I2C pad macros
                     TARGET_OUTPUT_SLOTS (default PWM request table)
runtime requests:    vbat_adc_channel / current_adc_channel (ADC only if != NONE)
                     serialConfig port function (UART only if configured)
                     TARGET_OUTPUT_SLOTS -> default PWM requests
pin plan:            UART=3 > ADC=4 > motor=5 > servo=6
consumers:           main/drivers/adc.c, main/pwm, main/uart
battery:             main/sensors/battery.c
CLI / MSP:           main/config/param.*, main/cli, main/protocol/msp
```

关键分层：

- **target 能力层**：`ADC_CHANNEL_n_PIN` 声明逻辑槽位能映射到哪个物理引脚；
  `TARGET_PORTn_TX/RX`、`TARGET_I2C_*` 声明串行能力；`TARGET_OUTPUT_SLOTS` 是
  **默认 PWM 请求表**，不是所有权。
- **配置/请求层**：`adcChannelConfig_t` 把功能映射到逻辑槽位；
  `vbat_adc_channel`/`current_adc_channel` 只有非 `NONE` 时才生成 ADC 请求。
  UART 请求只在对应逻辑端口被配置了功能时生成；PWM 请求来自默认槽表。
- **运行时所有权层**：`pin_plan` 按优先级解析。ADC 与 PWM 槽同脚时 ADC 胜，
  该槽在 ADC 请求活动期间为 `-1`；ADC 关闭并 refresh 后恢复。UART 与 PWM 槽
  同脚时 UART 胜，槽在 UART 活动期间为 `-1`，UART 关闭后恢复。UART 与 ADC
  同脚时 UART 胜。
- **平台 HAL**：只配置 plan 判定为 ADC 所有的通道；不参与优先级仲裁。

### 2.1 分层约束

- `main/` 不得包含 ESP-IDF ADC 头文件（`driver/adc.h`、`esp_adc/*`、`soc/*adc*`）。
- `hw/hal_adc.h` 必须是平台中立的：只使用 `stdint.h`/`stdbool.h`、逻辑通道号与
  `int8_t` 引脚号；不出现 `adc_oneshot_unit_handle_t`、`adc_channel_t`、
  `gpio_num_t` 或 SoC 专用头文件。
- 平台实现放在 `esp32c6/hal_adc.c` 与 `esp32s3/hal_adc.c`；共享业务逻辑放在
  `main/drivers/adc.c`。
- **引脚是能力，不是永久功能。** 同一引脚可以在 ADC 请求启用时作为 ADC，在请求
  关闭时作为 PWM/UART；`TARGET_OUTPUT_SLOTS` 不因 ADC 开关而改写。
- `PIN_PRIORITY_ADC=4` 参与项目 `pin_plan` 的运行时优先级解析：UART(3) 高于
  ADC(4)，ADC(4) 高于 motor(5)/servo(6)。ADC 请求活动时可以让 PWM 槽为 `-1`；
  这是正常结果，不是 target 缺陷。
- 使用 ESP-IDF `adc_oneshot`，`ADC_ATTEN_DB_12`，12-bit；**只使用 ADC1**。
  - C6 只有 ADC1；
  - S3 的 ADC2 在 WiFi 开启时不可用，因此即使未启用 WiFi 也不把 ADC2 作为设计选项。
- 平均采样 `ADC_AVERAGE_N_SAMPLES = 20`，在共享 ADC 层或 HAL 内完成；无论放在哪层，
  `adcGetMillivolts()` 必须返回 20 次校准采样的平均值；`adcGetChannel()` 保留 20 次
  raw 采样的平均值供诊断。
- **无 DMA 要求。** iNav 的 DMA 是 STM32 平台实现细节；本移植的契约是“校准 mV 样本 +
  20 次平均”（`adcGetChannel()` 的 raw 平均值仅供诊断）。将来若使用 DMA，结果必须
  逐位一致。

### 2.2 API 语义

```
adcInit(cfg)                        功能→通道映射；只初始化被分配的通道
adcGetChannel(function)             返回 12-bit raw 0..4095；未分配/禁用/被更高优先级挡住/失败返回 0
adcIsFunctionAssigned(function)     功能是否映射到 ADC_CHN_1..ADC_CHN_6
adcGetFunctionChannelAllocation(f)  返回功能当前映射的逻辑通道，或 ADC_CHN_NONE
```

`ADC_CHN_n` 是逻辑通道槽位，不是 GPIO。target 的 `ADC_CHANNEL_n_PIN` 负责
“槽位 → 引脚”的静态映射；共享层不认识 GPIO。选择某个槽位只改变功能使用哪个
target 映射，不改变任何引脚的归属。

---

## 3. Target capability and C6 layout

iNav 的 target 宏把逻辑 ADC 槽位静态映射到 MCU 引脚，这是**物理能力**说明。
本项目把 target 宏作为能力与默认请求的来源：`TARGET_OUTPUT_SLOTS` 是默认 PWM
请求表，不是所有权；`TARGET_PORTn_*`/`ADC_CHANNEL_n_PIN` 声明能力。实际归属由
运行时请求和 `pin_plan` 优先级决定，因此同一引脚可以在不同配置下作为 ADC、PWM
或 UART。

### 3.1 ESP32-C6（`FC_C6_GY87`）

C6 的 ADC 位于 GPIO0/1、UART1 位于 GPIO6/7：GPIO7 不是 ADC 通道，因此 GPIO0/1 是当前可用的两路 ADC 输入。

C6 数字侧布局按“能力 + 默认请求”描述，不是永久功能绑定：

| 针位 | 能力 / 默认请求 | GPIO | 说明 |
|---|---|---|---|
| L1 | UART0 TX | 16 | 控制台不占用；UART0 可绑接收机 |
| L2 | UART0 RX | 17 | 同上 |
| L3 | `ADC_CHN_1`（`ADC1_CH0`） | 0 | 非 strapping；默认 ADC 通道，也是 PWM 候选 |
| L4 | `ADC_CHN_2`（`ADC1_CH1`） | 1 | 非 strapping；默认 ADC 通道，也是 PWM 候选 |
| L5 | I2C SCL | 2 | 400 kHz |
| L6 | I2C SDA | 3 | 400 kHz |
| L7 | LP UART RX | 4 | LP IO MUX |
| L8 | LP UART TX | 5 | LP IO MUX；GPIO5 是 strapping（MTDI） |
| L9 | UART1 TX + 默认 PWM 槽 | 6 | `ADC1_CH6` capable，但本布局默认给 UART1/PWM；非 strapping；MTCK |
| L10 | UART1 RX + 默认 PWM 槽 | 7 | 非 ADC；非 strapping；MTDO |

`TARGET_OUTPUT_SLOTS` 是**默认 PWM 请求候选集**，按用户预算包含右侧 5 路与
左侧 0/1/6/7 四个可冲突复用脚：

```
#define ADC_CHANNEL_1_PIN          0     /* ADC1_CH0, L3 */
#define ADC_CHANNEL_2_PIN          1     /* ADC1_CH1, L4 */
#define VBAT_ADC_CHANNEL           ADC_CHN_1
#define CURRENT_METER_ADC_CHANNEL  ADC_CHN_2

#define TARGET_PORT1_TX            6     /* L9, capability */
#define TARGET_PORT1_RX            7     /* L10, capability */

/* 默认 PWM 候选：base 5 + 可冲突复用 0/1/6/7 = 9 个候选槽 */
TARGET_OUTPUT_SLOTS         { 20, 19, 18, 14, 9, 0, 1, 6, 7 }
TARGET_OUTPUT_SLOT_COUNT    9

/* TARGET_PWM_CHANNEL_MAP 必须按 9 个候选槽重新计算；
 * 不能盲目复制旧的 7 项映射。 */
```

实现后的 `main/targets/FC_C6_GY87.h` 为 UART1=GPIO6/GPIO7、ADC 能力
GPIO0/GPIO1，`TARGET_OUTPUT_SLOTS` 为 9 项。这是 target 能力与默认请求的修改，
不是“把引脚永久分配给 ADC/PWM”。`TARGET_OUTPUT_SLOTS` 保留全部 9 个候选，
不在设计时静态删除 0/1/6/7。

运行时结果（由 `pin_plan` 计算，不是静态表决定）：

- `TARGET_PORT1_ENABLE` 只表示逻辑端口存在；UART1 请求来自运行时端口绑定
  （`serialConfig.portConfigs` 的 functionMask），未绑定功能时不会占用 GPIO6/GPIO7。
- **全功能预算**（ADC 0/1 开启 + UART1 6/7 开启）：候选 9 项中 0/1/6/7 被更高
  优先级占用，当前候选集在运行时得到 **5** 个被接受的 PWM 槽（20、19、18、14、9）。
  这是当前候选集与当前 mixer/servo 配置的结果，不是设计时固定的“5 路”。
- **ADC 关闭**（0/1 不再有 ADC 请求）：0/1 两个候选槽可被 PWM 接受，运行时得到
  **7** 个（base 5 + 0/1）。
- **UART1 关闭**（6/7 不再有 UART 请求）：6/7 两个候选槽可被 PWM 接受，运行时
  得到 **9** 个（base 5 + 0/1 + 6/7，前提是 ADC 也关闭；若 ADC 仍开则为 7）。
- **UART1 单工只收**（只占 6/7 中一个）：只释放一个候选槽，运行时得到 **6**
  （ADC 开）或 **8**（ADC 关）。
- 当前 `PORT_CFG_PORT1_FUNCTION` 默认是 `PORT_FUNCTION_GNSS`
  （`main/config/port_config_defaults.h:59-61`），因此默认全功能场景为 5 个；
  关闭 ADC 可为 7 个，关闭 UART1 并关闭 ADC 可为 9 个。实际数量始终是
  `pin_plan` 接受的结果，不是 target 常量。
- **ADC 与 PWM 同脚**：0/1 已在候选集中；ADC 请求活动期间 ADC(4) 胜、对应 PWM
  槽为 `-1`，ADC 关闭并 refresh 后槽恢复。6/7 同理受 UART(3) 约束。
- `TARGET_PWM_CHANNEL_MAP` 必须按 9 个候选槽重新计算；`rc_output` 仍跳过当前
  plan 中为 `-1` 的槽。

其他约束：

- GPIO0/GPIO1 是 ADC1 通道，不是 strapping 脚。
- GPIO6/GPIO7 不是 strapping 脚；它们是 JTAG 的 MTCK/MTDO。UART1 使用这两个脚时
  外部 JTAG 不可用，但 USB Serial/JTAG 控制台仍然可用。
- GPIO7 不是 ADC；它是 UART1/PWM capable 的数字脚。GPIO6 虽然具备 `ADC1_CH6`
  能力，本布局默认把它用于 UART1 TX/PWM，不作为默认 ADC 通道。
- `TARGET_LP_UART_TX` 只是能力，`TARGET_LP_UART_TX_ENABLE` 是请求；LP UART
  L7/L8（GPIO4/GPIO5）保持不变，与默认 ADC 0/1 不冲突。

### 3.1.1 C6 资源预算与固定翼 PWM 基线

**输出侧 10P 预算：**

| 项目 | 针数 | 说明 |
|---|---:|---|
| 电源/地 | 3 | 5V、GND、3.3V |
| LED + LED 灯带 | 2 | 状态 LED GPIO15 + WS2812 GPIO8 |
| 基础 PWM | 5 | GPIO20、GPIO19、GPIO18、GPIO14、GPIO9 |
| LED 灯带关闭后新增 | 1 | GPIO8 可作为第 6 路 PWM；状态 LED GPIO15 不计入 |

所以**全数字功能开启时的基础 PWM 是 5 路**。这是“基线”，不是缺陷，也不是固定上限。
关闭 LED 灯带功能时，GPIO8 可作为第 6 路 PWM，但它**不在**本文的默认 9 候选集
（20/19/18/14/9/0/1/6/7）中；需要 target 显式把 GPIO8 加入候选才成立。状态 LED
GPIO15 是否也能释放属于另一个 target 决策，本文不把它算进 6 路。

**数字侧 10P 全功能预算：**

| 功能 | 引脚 |
|---|---|
| UART0 TX/RX | GPIO16 / GPIO17 |
| ADC1 / ADC2 | GPIO0 / GPIO1 |
| I2C SDA / SCL | GPIO2 / GPIO3 |
| LP UART TX/RX | GPIO5 / GPIO4 |
| UART1 TX/RX | GPIO6 / GPIO7 |

**配置性冲突复用（运行时）：**

- ADC 关闭 → GPIO0/1 归 PWM 候选 → 相对全功能预算 +2（5 → 7）。
- 单工只收的 SBUS 接收机、单工只收的 MSP 空速计、NMEA GPS RX-only → 只占一个
  TX/RX 脚，可让出另一个给 PWM。
- 某个 UART 功能完全不使用 → 两个脚都可让出给 PWM。
- 用户预算上限为 **9 路 PWM**（5 基础 + 0/1 + 6/7）。9 是数字侧复用预算的上限；
  LED 灯带关闭后的 GPIO8 是单独的 base 扩展，不属于这 9 项。实际数量以运行时
  `pin_plan` 的接受结果为准。

**固定翼闭环控制的实际需求：**

- 最小三角翼混控：1 motor + 2 aileron = **3 路 PWM**。
- 四路闭环：1 motor + 1 aileron + 1 elevator + 1 yaw = **4 路 PWM**。
- 起落架收放、襟翼、减速/制动、舱门等辅助功能可由接收机直出（例如 IA10B），
  不占飞控 PWM。
- 因此 5 路 PWM 已能覆盖绝大部分固定翼闭环场景；5 是“全数字功能开启时的基线”，
  不是“只剩 5 路”的缺陷，也不是不可突破的上限。6/7/8/9 是配置冲突复用后的
  运行时结果。

### 3.2 ESP32-S3（`FC_S3_GY87`）

**S3 的 ADC 引脚映射当前是 UNKNOWN。** 现有 target 与原理图没有给出任何
“某个 GPIO 是 ADC 输入”的证据，因此：

- `ADC_CHANNEL_n_PIN` 在 S3 target 中保持**未定义**；
- `ADC_CHN_1..2` 全部按 `NONE` 处理；
- 不提出任何 GPIO 作为 S3 ADC 引脚；
- 不声称 S3 会损失几个 servo 槽；没有 target 映射就没有可讨论的 ADC/PWM 让位。

设计仍然支持 S3：将来拿到板级证据后，在 `main/targets/FC_S3_GY87.h` 中定义
`ADC_CHANNEL_n_PIN`，并遵守与 C6 相同的**运行时请求/优先级**规则；ADC 能力可以
与默认 PWM 槽并存，不需要从 `TARGET_OUTPUT_SLOTS` 静态排除。若目标引脚是 ADC2
（S3 的 `GPIO11..GPIO20`），还必须单独证明 WiFi 共存；默认不支持 ADC2，也不把它
作为设计选项。

### 3.3 当前分配状态

- C6：目标能力映射为 `ADC_CHN_1=GPIO0`（L3）、`ADC_CHN_2=GPIO1`（L4）与
  UART1=GPIO6/GPIO7（L9/L10）。设计候选集为 9 个 `TARGET_OUTPUT_SLOTS` 项：
  20/19/18/14/9/0/1/6/7；全功能开启时运行时接受 5 个，关闭 ADC 可 7 个，关闭
  UART1 可更多，实际以 plan 为准。实现后的 target header 已改为 UART1=GPIO6/7、
  ADC 0/1、9 个候选槽；这不是永久所有权。
- S3：`ADC_CHN_1..2` 全部 `NONE`，引脚映射 UNKNOWN。
- 两平台的 `ADC_CHN_3..6` 均未定义；参数范围 0..2 会直接拒绝这些值。

---

## 4. Pin plan behavior（能力 + 运行时请求 + 优先级）

### 4.1 iNav 的 PWM 输出是运行时映射

iNav 的 target 只提供静态能力表：`timerHardware[]`（`timer.c:210-224`）列出可用
timer/引脚及其 `usageFlags`。实际 PWM 输出由 `pwmBuildTimerOutputList()`
（`pwm_mapping.c:313-374`）在运行时生成：

1. 遍历 `timerHardware[]`；
2. 对每个条目调用 `checkPwmTimerConflicts()`（`pwm_mapping.c:97-219`）：
   - UART 冲突：只有当 `doesConfigurationUsePort(SERIAL_PORT_USARTn)` 为真
     （`serial.c:350-354`，即该 UART 配置了 `functionMask`）时才跳过该引脚；
     未配置的 UART 不阻塞 PWM。
   - ADC 冲突：只要 `ADC_CHANNEL_n_PIN` 被定义且等于该 timer 引脚，就跳过
     （`pwm_mapping.c:186-214`）；它**不检查** `vbat_adc_channel` /
     `current_adc_channel` 当前是否选中。
3. 按当前 mixer/servo 配置（`getMotorCount()` 与 `TIM_IS_MOTOR`/`TIM_IS_SERVO`）
   分配 motor/servo 输出，并 claim 对应 timer/引脚（`pwm_output.c:160-182`）。

因此 iNav 的 PWM 输出数量是**运行时结果**：它等于静态能力表中通过冲突检查、并与
当前 mixer/servo 需求匹配的条目数。target 没有“固定 5 路”这种设计常量；“5 路”
只是某个具体 UART/ADC/mixer 配置下的可能结果。

**与项目的关键差异：** iNav 在 `ADC_CHANNEL_n_PIN` 定义时就排除该 PWM 引脚，
即使 ADC 功能关闭、`vbat_adc_channel`/`current_adc_channel` 为 `NONE`。本项目
`pin_plan` 改为“ADC 请求只在通道非 `NONE` 时生成”，因此 ADC 关闭后同一引脚可以
恢复 PWM。这是为满足运行时重配置而引入的**显式偏差/扩展**，不是 iNav 已有行为。

**安全后果：** 当 mixer 需要的 motor/servo 输出多于 `pwmBuildTimerOutputList()`
通过冲突检查后能提供的输出时，`pwmInitMotors()`/`pwmInitServos()` 设置
`PWM_INIT_ERROR_NOT_ENOUGH_MOTOR_OUTPUTS`/`...SERVO_OUTPUTS`
（`pwm_mapping.c:62-69,387-500`）；`fc_init.c:500-508,891-903` 随后启用
`ARMING_DISABLED_PWM_OUTPUT_ERROR`（`runtime_config.c:46`、
`runtime_config.h:47`），`status` 通过 `getPwmInitError()` 显示原因
（`cli.c:4158`）。因此输出不足是“不能解锁”的安全门，不是配置提示。

### 4.2 项目模型

`pin_plan` 是项目自有的运行时所有权解析器，不是 iNav 的静态分配器：

- target 提供**能力**（`ADC_CHANNEL_n_PIN`、`TARGET_PORTn_TX/RX`、I2C 宏）和
  **默认候选**（`TARGET_OUTPUT_SLOTS` 作为 PWM 候选表）；
- **只有 active mixer 实际需要的 motor/servo 输出才生成 PWM 请求**；未使用的
  候选槽保持 FREE，不参与 ADC/UART 冲突；
- 如果 active 输出被更高优先级请求抢走，不压缩、不多分配；有效输出不足时置
  `ARMING_DISABLED_PWM_OUTPUT_ERROR` 并禁止解锁；
- 运行时配置产生请求：
  - ADC：`vbat_adc_channel`/`current_adc_channel` 非 `NONE` 时；
  - UART：对应逻辑端口被配置了功能时；
  - PWM：active mixer 需要的 motor/servo 槽，不是全部候选槽。
- 优先级：**UART=3 > ADC=4 > motor=5 > servo=6**。
- 所有权是动态的：请求活动时高优先级占用引脚；请求关闭并 `pinPlanRefresh()` 后，
  低优先级请求恢复。没有永久绑定的功能。

### 4.3 ADC 请求

只有被功能选中的逻辑通道才生成 ADC 请求：

| 字段 | 值 |
|---|---|
| `pin` | target 的 `ADC_CHANNEL_n_PIN` |
| `owner` | `PIN_OWNER_ADC` |
| `index` | 逻辑通道号 `n`（1..2） |
| `priority` | `PIN_PRIORITY_ADC`（4） |
| `required` | `false`（被高优先级 UART 挡住时丢弃，而不是让整个 plan 失败） |
| `exclusive` | `false`（允许按优先级被 UART 挡住，也允许挡住 servo/motor） |

- `ADC_CHN_NONE`：不生成请求；`adcGetChannel()` 返回 0。
- ADC 请求由通道选择决定，不由 `vbat_meter_type`/`current_meter_type` 决定；
  meter type 为 `NONE` 只是消费者不使用该样本。
- 选中的通道没有 `ADC_CHANNEL_n_PIN`，或通道号非法：在提交前作为**硬错误**报告；
  `adcGetChannel()` 返回 0；不回退到其它通道。
- 两个功能选择同一通道：同一 `(owner, index)` 去重，硬件只初始化一次。
- 两个 ADC 通道映射到同一引脚：这是 target 能力表错误（同级冲突无法用优先级
  解决），提交/校验报错。

`pin_plan` 保持纯模块：把 `adcChannelConfig_t` 作为显式输入传入：

```
bool pinPlanBuild(const serialConfig_t *cfg,
                  const adcChannelConfig_t *adcCfg,
                  pinPlanRequest_t *requests, size_t maxRequests,
                  size_t *outCount, char *err, size_t errLen);

bool pinPlanRefresh(const serialConfig_t *cfg,
                    const adcChannelConfig_t *adcCfg);
```

`adcCfg == NULL` 表示所有功能均为 `ADC_CHN_NONE`。调用点需要同步更新：
`fc_main` 初始化、`port_config` 提交路径、CLI/MSP 的通道设置提交路径，以及
`test/spec/test_pin_plan.c`。

### 4.4 记录与查询

在 `pinPlan_t` 中增加按逻辑通道索引的 ADC 引脚表（例如
`int8_t adcPins[ADC_CHN_COUNT]`），初始化全为 `-1`：

- `applyClaim()`：`PIN_OWNER_ADC` → `plan->adcPins[req->index] = req->pin`；
- `releaseClaim()`：当该通道记录的引脚被更高优先级请求拿走时清为 `-1`；
- 新增查询 `int8_t pinPlanAdcPin(uint8_t channel)`：返回当前 plan 中该通道实际
  拥有的引脚；未请求、被 UART 挡住或 plan 无效时返回 `-1`。

不得把 ADC 引脚塞进 `pwmSlotPins[]`。ADC 消费者以 plan 的当前结果为准，而不是
直接读 target 宏；target 宏只说明能力。

### 4.5 冲突结果

| 同时活动的请求 | 胜者 | 结果 |
|---|---|---|
| UART(3) vs servo(6)/motor(5) | UART | 对应 PWM 槽在 UART 活动期间为 `-1`；UART 关闭并 refresh 后恢复 |
| ADC(4) vs servo(6)/motor(5) | ADC | 对应 PWM 槽在 ADC 活动期间为 `-1`；ADC 关闭并 refresh 后恢复 |
| UART(3) vs ADC(4) | UART | ADC 不获得引脚；`pinPlanAdcPin()` 为 `-1`，该通道读 0；UART 关闭后 ADC 可恢复 |
| ADC 关闭（`ADC_CHN_NONE`） | 无 ADC 请求 | PWM 默认请求照常生效，不因“曾经是 ADC”而保留 `-1` |
| 同一 ADC 通道被两个功能选择 | — | 同一 `(owner, index)` 去重，只初始化一次 |
| 两个 ADC 通道映射到同一引脚 | — | target 能力表错误（硬错误） |
| 选中未定义通道 / 非法通道 | — | 硬错误；读 0；不回退 |

**注意**：`-1` 是当前 plan 的运行时结果，不是对 target 表的永久修改；下一次
`pinPlanRefresh()` 会按当前请求重新计算。

### 4.6 不变量

1. `TARGET_OUTPUT_SLOTS` 是默认 PWM 请求表；ADC 启用/禁用不修改它。
2. ADC 请求只在 `vbat_adc_channel`/`current_adc_channel` 非 `NONE` 时存在。
3. UART 请求只在对应端口被配置功能时存在；未配置时 GPIO6/GPIO7 的 PWM 请求生效。
4. `-1` 只在更高优先级请求活动的期间出现；请求关闭后必须能恢复。
5. 不存在“某引脚永久属于 ADC”或“ADC 关闭仍占脚”的规则。
6. 缺失 target 引脚、非法通道、重复 target 映射是硬错误；优先级重叠是正常结果。

### 4.7 输出不足必须禁止解锁

iNav 把“PWM 输出不足”当作安全门，而不是配置提示：

- `pwm_mapping.c:62-69` 定义 `PWM_INIT_ERROR_NOT_ENOUGH_MOTOR_OUTPUTS` 与
  `PWM_INIT_ERROR_NOT_ENOUGH_SERVO_OUTPUTS`；
- `pwm_mapping.c:387-500` 中 `pwmInitMotors()`/`pwmInitServos()` 比较当前 mixer
  需求与已分配 timer 输出，不足就设置对应错误；
- `fc_init.c:500-508,891-903` 在 `pwmMotorAndServoInit()` 失败时启用
  `ARMING_DISABLED_PWM_OUTPUT_ERROR`（`runtime_config.c:46`、`runtime_config.h:47`）；
- `cli.c:4158` 通过 `getPwmInitError()` 在 `status` 中显示原因。

**本项目的缺口：** `main/fc/runtime_config.h:94` 已定义
`ARMING_DISABLED_PWM_OUTPUT_ERROR`，`main/osd/osd.c:679` 也已有 OSD 文案，但
`main/rc/rc_output.c` 的 `rcOutputComputeArmingDisableFlags()` 没有生产者；当前
不会因为 PWM 输出不足而阻止解锁。这是必须补的设计缺口。

**设计规则：**

1. 在 `pin_plan` 解析完成、active mixer 载入之后，统计当前 plan 中实际被接受的
   PWM 槽（`pwmSlotPins[i] != -1`），并按槽的 motor/servo domain 与 active mixer
   需要的 motor/servo 数量比较。
2. 需要的数量必须来自 active mixer（motor 规则与 servo 规则的有效项），不能写死
   3/4/5/7/9 等常量。
3. 任一 domain 的有效输出不足 → 置 `ARMING_DISABLED_PWM_OUTPUT_ERROR`，拒绝解锁；
   不允许在缺少控制面时静默起飞。
4. 该检查必须在运行时重新评估：UART/ADC/LED 灯带开关、端口绑定变化、mixer 配置
   变化都会改变 plan；曾经满足的配置可能变成不满足。
5. 这是安全门，不是“配置错误但允许继续”的提示；只有 plan 与 mixer 都满足后才
   清除该位。

## 5. ADC driver and sampling

### 5.1 共享类型与 API

实现位于 `main/sensors/adc.{c,h}`，对外接口：

```c
typedef enum {
    ADC_CHN_NONE = 0,
    ADC_CHN_1 = 1,
    ADC_CHN_2 = 2,
    ADC_CHN_COUNT = 3
} adcChannel_e;

#define ADC_CHN_MAX ADC_CHN_2

bool adcInit(void);
void adcDeinit(void);
uint16_t adcGetChannel(uint8_t channel);       /* raw 0..4095，诊断用 */
uint32_t adcGetMillivolts(uint8_t channel);    /* 校准后的引脚电压，mV */
```

`adcInit()` 从 `vbat_adc_channel`/`current_adc_channel` 读取选择，只初始化 pin plan
中确实由 `PIN_OWNER_ADC` 拥有的逻辑通道；HAL 初始化失败返回 `false`，未初始化或被
UART 挡住的通道读 0。两个读取函数都接收**逻辑通道号**（1/2），不是 iNav 的功能号；
电压/电流到通道的映射由 battery 层按参数完成。每次读取取 20 个样本的平均：
`adcGetChannel()` 返回 raw，`adcGetMillivolts()` 返回经 `adc_cali_raw_to_voltage`
转换后的毫伏。

### 5.2 target 宏

```
ADC_CHANNEL_1_PIN           /* C6: 0 (ADC1_CH0, L3) */
ADC_CHANNEL_1_UNIT          /* C6: 0 = ADC unit 1 */
ADC_CHANNEL_1_ADC_CHANNEL   /* C6: 0 = ADC1_CH0 */
ADC_CHANNEL_2_PIN           /* C6: 1 (ADC1_CH1, L4) */
ADC_CHANNEL_2_UNIT          /* C6: 0 = ADC unit 1 */
ADC_CHANNEL_2_ADC_CHANNEL   /* C6: 1 = ADC1_CH1 */
TARGET_VBAT_ADC_CHANNEL_DEFAULT      /* C6: 1; S3: 0 */
TARGET_CURRENT_ADC_CHANNEL_DEFAULT   /* C6: 2; S3: 0 */
TARGET_VBAT_METER_TYPE_DEFAULT       /* C6: ADC; S3: NONE */
TARGET_CURRENT_METER_TYPE_DEFAULT    /* C6: ADC; S3: NONE */
```

C6 对应的串行/UART 能力与 PWM 候选（不是 ADC 宏，但同一 target 必须一致）：

```
TARGET_PORT1_TX             6     /* L9；同时是默认 PWM 候选 */
TARGET_PORT1_RX             7     /* L10；同时是默认 PWM 候选 */
TARGET_OUTPUT_SLOTS         { 20, 19, 18, 14, 9, 0, 1, 6, 7 }
TARGET_OUTPUT_SLOT_COUNT    9
TARGET_PWM_CHANNEL_MAP      必须按 9 个候选槽重算，不能复制旧的 7 项表
```

宏只表达**能力与默认候选**；是否使用由运行时请求决定：

- 0/1/6/7 都在候选集中：全功能开启（ADC 0/1 + UART1 6/7）时运行时接受 5 个
  基础槽；ADC 关闭可到 7，UART1 关闭且 ADC 关闭可到 9；
- GPIO6/GPIO7 同时是 UART1 能力与默认 PWM 候选；UART1 配置时由优先级让位，
  未配置时恢复 PWM；
- GPIO0/GPIO1 同时是 ADC 与默认 PWM 候选；ADC 请求活动时 ADC 胜、槽为 `-1`，
  ADC 关闭后恢复；
- 5/7/9 都只是当前候选集与当前配置的运行时结果，不是 target 常量。

S3 当前没有定义任何 `ADC_CHANNEL_n_PIN`，因此 `ADC_CHN_1..2` 全为 `NONE`；实现不得
为了“先跑起来”补一个未经原理图确认的 GPIO。

### 5.3 HAL

新增平台中立的 `hw/hal_adc.h`：

```c
bool halAdcInit(uint8_t unit, uint8_t channel);
void halAdcDeinit(void);
uint16_t halAdcReadRaw(uint8_t unit, uint8_t channel);        /* 0..4095；失败返回 0 */
uint32_t halAdcReadMillivolts(uint8_t unit, uint8_t channel); /* mV；失败返回 0 */
```

平台实现：

- `esp32c6/hal_adc.c`：`unit` 只接受 0（ADC1）；用 `adc_oneshot` 配置硬件通道，
  `ADC_ATTEN_DB_12`、`ADC_BITWIDTH_12`。C6 只有一个 ADC 控制器，逻辑 ADC 输入 1/2
  对应 ADC1_CH0/CH1。每个已配置通道同时建立 curve-fitting 校准句柄
  （`adc_cali_create_scheme_curve_fitting`，`ADC_UNIT_1` / 该通道 / 12 dB / 12-bit），
  校准创建失败则 `halAdcInit()` 失败；`halAdcDeinit()` 先删校准句柄再删 ADC unit。
- `esp32s3/hal_adc.c`：同上，只接受 unit 0；当前 S3 target 未定义任何 ADC 引脚，
  所以 HAL 不初始化任何通道，`halAdcReadMillivolts()` 作为无硬件 stub 返回 0。若将来
  target 映射到 ADC2，必须先有板级证据并显式扩展该接口，不能在 WiFi 可能开启时静默
  使用 ADC2。
- `adcInit()` 只为 `vbat_adc_channel`/`current_adc_channel` 选中且
  `pinPlanAdcPin()` 确认由 ADC 拥有的通道调用 `halAdcInit()`；被 UART 挡住或未分配
  的通道不配置、不读。
- `adcGetChannel()` / `adcGetMillivolts()` 各连续读 20 个样本并取平均；单次读失败
  计 0，不保留上一次值。
- `halAdcReadMillivolts()` 先读 raw，再调用
  `adc_cali_raw_to_voltage(handle, raw, &mv)`；任一步失败返回 0。
- 无效通道号、未分配通道、HAL 未初始化 → 0。

### 5.4 raw 与校准

- `adcGetChannel()` 的契约仍是 **12-bit raw 0..4095**，只用于诊断。
- 业务逻辑使用 `adcGetMillivolts()`，即 ESP-IDF 工厂校准
  （`adc_cali_raw_to_voltage`）把 raw 转换后的引脚毫伏。
- 这是一次**显式 deviation**（MIRROR 层的 iNav 公式改用平台校准值）：CLI/MSP 的
  单位、scale 语义与 wire 布局不变，`vbat_scale` 仍是分压比，绝不用于补偿 ADC
  芯片增益误差。
- 不得把“3.3 V 满量程”写成固件假设；分压比与输入上限由用户保证。

---

## 6. Battery voltage/current business logic

### 6.1 电压

```
getVBatSample():
  (uint64_t)adcGetMillivolts(vbat_adc_channel) * vbat_scale / 1000
```

- 输出单位 0.01 V；`adcGetMillivolts()` 已是校准后的引脚 mV。
- 先乘后除，使用 64 位中间值，整数截断。
- 只使用 `vbat_scale`（分压比）；**没有电压 offset**，也不含 ADC 增益补偿。
- 在唯一 owner 规则下，本树的 `vbat_scale` 就是 iNav
  `batteryMetersConfig()->voltage.scale` 的等价值（见 §6.5）。

`updateBatteryVoltage()`：

1. `VOLTAGE_SENSOR_ADC` → `getVBatSample()`；
2. `VOLTAGE_SENSOR_ESC` → 现有 ESC 新鲜度分支不变；
3. HIL 覆盖：`hilIsActive() && (hilGetSimulatorFlags() & HIL_FLAG_SIMULATE_BATTERY)` 时
   使用模拟值并在滤波前返回；
4. `justConnected` → 重置 PT1 状态为该样本；否则 1 Hz PT1 滤波。

### 6.2 电流

```
getAmperageSample():
  microvolts = adcGetMillivolts(current_adc_channel) * 1000
               - current_meter_offset * 1000
  amperage   = microvolts / current_meter_scale      /* 0.01 A */
```

- `current_meter_scale` 单位 0.1 mV/A，`current_meter_offset` 单位 mV。
- 引脚毫伏来自校准后的 ADC 路径；raw 计数换算已由 HAL 取代。
- `current_meter_scale == 0` 时采样函数返回 0；绝不允许执行除法。
- 这两个参数分别等价于 iNav `batteryMetersConfig()->current.scale` 与
  `batteryMetersConfig()->current.offset`（见 §6.5）。

`currentMeterUpdate()`：

1. `CURRENT_SENSOR_ADC` 与 `CURRENT_SENSOR_HALL_ADC` → `getAmperageSample()`；
2. 1 Hz PT1 滤波；
3. 所有分支之后 `amperage = MAX(0, amperage)`；
4. mAh 积分公式不变：

```
mAhdrawnRaw += ((int64_t)((int32_t)amperage * timeDeltaUs)) / 1000
mAhDrawn     = mAhdrawnRaw / (3600 * 100)
```

`CURRENT_SENSOR_ESC` 分支保留现有实现；`NONE` 分支为 0。

### 6.3 枚举

电压（`voltageSensor_e`，iNav 0..3，本树不移植 FAKE）：

| 值 | 名称 | 本设计 |
|---:|---|---|
| 0 | `VOLTAGE_SENSOR_NONE` | 支持 |
| 1 | `VOLTAGE_SENSOR_ADC` | 支持 |
| 2 | `VOLTAGE_SENSOR_ESC` | 支持（现有） |
| 3 | `VOLTAGE_SENSOR_FAKE` | 不移植；范围保持 0..2 |

电流（`currentSensor_e`，iNav 0..5）：

| 值 | 名称 | 本设计 |
|---:|---|---|
| 0 | `CURRENT_SENSOR_NONE` | 支持 |
| 1 | `CURRENT_SENSOR_ADC` | 支持 |
| 2 | `CURRENT_SENSOR_VIRTUAL` | 枚举保留；无 GPS/导航电流模型，不实现 |
| 3 | `CURRENT_SENSOR_FAKE` | 枚举保留；不实现 |
| 4 | `CURRENT_SENSOR_ESC` | 支持（现有） |
| 5 | `CURRENT_SENSOR_HALL_ADC` | 与 ADC 共用采样路径（若 target 提供中值通道） |

本树目前只定义 `CURRENT_SENSOR_NONE=0`、`CURRENT_SENSOR_ESC=4`，`current_meter_type`
参数范围为 0..2。实现必须扩展到 0..5，并同步参数范围；这是一次行为与存储面变更
（见 §8），不是纯 ADC 驱动改动。`VIRTUAL`/`FAKE` 被选中时，`currentMeterUpdate()`
走默认分支输出 0，并在配置面标注 unsupported；不得用 throttle 估算冒充 iNav 的
virtual 电流模型。

### 6.4 默认值

| 参数 | 建议默认 | 与 iNav 的差异 / 说明 |
|---|---|---|
| `vbat_meter_type` | `ADC`（1） | 与 iNav 相同；若 ADC 通道为 NONE，读数为 0 |
| `vbat_scale` | target 默认，建议 `1100` | iNav 通用默认 `1100`（`battery.h:28-30`）；不是实测值，必须校准 |
| `current_meter_type` | `NONE`（0） | **偏离** iNav 的 `ADC` 默认；在分流器与 scale 未标定前，NONE 是唯一安全默认 |
| `current_meter_scale` | `0` | iNav 默认 `400`（`battery.h:32-34`）；本设计保持 0，且类型必须为 NONE |
| `current_meter_offset` | `0` | 与 iNav 默认相同 |
| `vbat_adc_channel` | `ADC_CHN_1`（C6 默认；GPIO0/L3） | C6 两个 ADC 通道都可用；GPIO0/1 同时也是 9 个 PWM 候选槽之一，ADC 活动时占据、关闭后恢复 PWM。S3 默认 `ADC_CHN_NONE` |
| `current_adc_channel` | `ADC_CHN_2`（C6 默认；GPIO1/L4） | 与 `vbat_adc_channel` 同时可用；`current_meter_type` 默认 `NONE`，所以在选择 ADC 类型前不产生电流读数。S3 默认 `ADC_CHN_NONE` |
| `rssi_adc_channel` | `ADC_CHN_NONE` | 不实现消费者 |
| `airspeed_adc_channel` | `ADC_CHN_NONE` | 不实现消费者 |
| `current_hall_adc_mid_channel` | `ADC_CHN_NONE` | 不实现消费者 |

“`current_meter_type=NONE`” 是出厂安全默认：选择 ADC 必须同时满足
`current_meter_scale != 0`，且目标通道在 target 中已定义、未被 PWM/UART 占用。

注：本树当前的 `vbat_meter_type` 编译默认是 0（NONE），`vbat_scale` 是 0；
上表的 `ADC` 与 `1100` 是本次设计要落的 target 默认，会改变出厂行为，必须与
§8 的存储重置一起记录。

### 6.5 字段所有权（现状偏差，必须显式处理）

本树当前的实际所有权与 iNav 不同，证据如下：

- `vbat_meter_type`、`vbat_scale`、`bat_cells`、四个 cell 阈值由**参数表**拥有：
  `main/sensors/battery.c:134` 读 `vbat_meter_type`；
  `main/protocol/msp/msp_fc.c:2459`、`4362-4380`、`4940-4965` 读/写这些参数。
- `batteryMetersConfig.current.{scale,offset,type}` 由 **PG** 拥有：
  `main/sensors/battery.c:163` 读 `current.type`；
  `main/protocol/msp/msp_fc.c:2780`、`3615` 读/写 PG。
- 同时参数表里还存在 `current_meter_scale`、`current_meter_offset`、
  `current_meter_type` 三行（`main/config/param_defaults.c:168-170`），但当前没有任何
  消费者，构成第二个可写面。
- `bat_voltage_src` 参数行（`param_defaults.c:171`）与
  `batteryMetersConfig.voltageSource` 同理。

本设计的选择（保留本树既有的参数所有权）：

1. **参数表是唯一可写 owner**：`current_meter_scale`、`current_meter_offset`、
   `current_meter_type` 由 CLI 与 MSP 写入同一参数行；`battery.c`、
   `isAmperageConfigured()`、`ibus_telemetry.c:250` 都读参数（或读由参数单向投影出的
   缓存）。
2. `batteryMetersConfig.current` 不得继续作为第二个可写 owner。首选从该 PG 结构中
   移除 `current` 字段并相应调整 `BATTERY_METERS_BLOB_SIZE`；若实现阶段暂不移除，
   则必须把 PG 字段声明为非权威投影：启动加载后与每次参数写入后由一个函数从参数
   刷新，MSP/CLI 不直接写 PG。
3. 迁移到 iNav 风格 `batteryMetersConfig`/`batteryProfile` 的后续任务，不得重新制造
   两个可写 owner；迁移本身不在本设计范围内。

这项清理会改变 MSP 写入路径、`isAmperageConfigured()` 与 iBUS 遥测的读取路径，
必须作为独立任务验证，不能混在“只加 ADC 驱动”的补丁里。

---

## 7. CLI / MSP / import-export

### 7.1 CLI

| 参数 | 类型 | 范围 | 默认 | 说明 |
|---|---|---|---|---|
| `vbat_adc_channel` | U8 | 0..2 | `ADC_CHN_1`（C6 默认，GPIO0/L3） | 0 = disabled；C6 两个 ADC 输入都可用；S3 无映射时 NONE |
| `current_adc_channel` | U8 | 0..2 | `ADC_CHN_2`（C6 默认，GPIO1/L4） | 0 = disabled；S3 无映射时 NONE |
| `rssi_adc_channel` | U8 | 0..2 | `ADC_CHN_NONE` | 保留，不实现消费者 |
| `airspeed_adc_channel` | U8 | 0..2 | `ADC_CHN_NONE` | 保留，不实现消费者 |
| `current_hall_adc_mid_channel` | U8 | 0..2 | `ADC_CHN_NONE` | 保留，不实现消费者 |
| `vbat_meter_type` | U8 | 0..2 | 1 (`ADC`) | iNav 枚举名 |
| `vbat_scale` | U16 | 0..65535 | target 默认 | 无量纲比例 ×100（1100 = 11:1 ×100） |
| `current_meter_scale` | I32 | -10000..10000 | 0 | 0.1 mV/A |
| `current_meter_offset` | I32 | -32768..32767 | 0 | mV |
| `current_meter_type` | U8 | 0..5 | 0 (`NONE`) | iNav `current_sensor` 枚举 |

- `set` / `get` 已存在，新行自动可用。
- `dump` / `diff` 从参数表枚举，自动包含新行；`save` 持久化；**不新增导出命令**。
- `vbat_meter_type`/`current_meter_type` 的枚举名按 iNav：
  voltage `NONE|ADC|ESC`，current `NONE|ADC|VIRTUAL|FAKE|ESC|HALL_ADC`。
- 通道写入必须经过统一提交函数（例如 `adcConfigCommit()`）：
  1. 校验 `0..2` 与通道是否存在；
  2. 按当前 ADC/PWM/UART 请求重新解析优先级并刷新 plan；
  3. 刷新成功（即使 ADC 被 UART 挡住也是合法优先级结果）后保留参数值并调用
     `adcInit()`；未获得引脚的 ADC 通道读 0；
  4. 只有硬错误（缺失 target 引脚、非法通道、重复 target 映射）才回滚旧值并输出
     错误，不静默改选其它通道。

### 7.2 MSP

| 命令 | ID | 长度 | 字段（iNav 顺序） | 通道字段 |
|---|---|---:|---|---|
| `MSP_VOLTAGE_METER_CONFIG` | 0x38 / 0x39 | 4 | `vbat_scale/10` u8、`cellMin/10` u8、`cellMax/10` u8、`cellWarning/10` u8 | **无** |
| `MSP_CURRENT_METER_CONFIG` | 0x28 / 0x29 | 7 | scale u16（线序 int16 字段）、offset u16、type u8、capacity u16 | **无** |
| `MSP2_INAV_BATTERY_CONFIG` | 0x2005 / 0x2006 | 29 | u16 voltage scale、u8 voltageSource、u8 cells、u16 cellDetect、cellMin、cellMax、cellWarning、u16 current offset、u16 current scale、u32 capacity value/warning/critical、u8 unit | **无** |
| `MSP2_INAV_MISC` | 0x2003 / 0x2004 | 41 | 电池块：偏移 16..27 与 0x2005 的 0..11 相同，偏移 28..40 与 0x2005 的 16..28 相同 | **无** |

- 不新增 MSP 命令，也不增加通道字段。iNav 通过 settings/CLI 暴露通道选择，而不是 MSP。
- `MSP2_COMMON_SETTING`（0x1003）如果按参数名通用访问，则可读写
  `vbat_adc_channel`/`current_adc_channel`；这不是新 wire 格式，只是参数访问。
  其写入路径必须与 CLI 共用同一个提交函数。
- MSP 写 handler 必须写入与 CLI 相同的唯一 owner（§6.5），不得出现
  “CLI 写参数、MSP 写 PG”的分叉。
- 校验顺序沿用项目现状：先校验长度、枚举、范围，再写入；0x2006 的
  “先验证后写”是对 iNav “先写后验证”的既有偏差，本设计不改变它。

### 7.3 导出/导入

- 导出/导入路径就是 CLI `dump`/`diff` + `save`，以及 MSP 读写；不引入新文件格式。
- 从另一块板导入的配置可能选择本板不存在的通道（例如 S3 的映射仍是 UNKNOWN，
  却导入 `ADC_CHN_1`，或导入未定义的 `ADC_CHN_3..6`）。提交层必须报错并保留旧
  配置，不得静默改写成其它通道，也不得把 GPIO7 当成 ADC。

---

## 8. Storage and configuration surface

### 8.1 参数表与存储

新增两行参数（`vbat_adc_channel`、`current_adc_channel`），并更新
`current_meter_type` 的上限为 5。参数行数因此变化。

当前存储策略（`main/config/storage.h:23-37`、`main/config/storage.c:705-760`）：

- 只接受 `STORAGE_VERSION 34`；
- 当前版本 blob 内嵌参数行数必须等于 `paramCount()`；
- 行数不匹配时：参数表、logic conditions、LED、serial、RX2、legacy MSP 配置回到
  编译默认值，独立 PG 区仍继续加载；
- 没有迁移路径。

因此：

- 这是一次**一次性配置丢失**：升级后首次启动参数表回到默认值，PG 区（若尺寸未变）
  仍可加载；用户必须重新 `save`。
- 是否把 `STORAGE_VERSION` 从 33 提升到 34 是一个显式决策。两者都没有迁移；
  提升版本会让旧 blob 整体拒绝，语义更明确。无论选哪种，都必须在 evidence 中记录
  “升级后首次启动的默认值快照”。
- 如果按 §6.5 从 `batteryMetersConfig_t` 移除 `current` 字段，PG 块尺寸会变化
  （`BATTERY_METERS_BLOB_SIZE` 从 24 调整），该 PG 块会因尺寸/CRC 不匹配而单独重置；
  这是可接受的、必须记录的一次性重置。

### 8.2 配置面

- 按 `docs/fc/config-surface-policy.md` 登记：
  - `vbat_adc_channel`、`current_adc_channel` 等 → **MAP**（iNav `PG_ADC_CHANNEL_CONFIG`
    的成员；本树用参数表承载）；
  - `vbat_meter_type`、`vbat_scale`、`current_meter_scale`、`current_meter_offset`、
    `current_meter_type` → **MIRROR**；
  - 不允许登记为 EXT。
- 该策略要求的清单文件 `docs/fc/config-surface.yaml` 目前不在树中（只有
  `config-surface-policy.md`）。实现任务需要创建该清单或按项目当时的实际清单文件
  落账；本文不虚构一个已经存在的文件。
- `param_inav_index.c` 需要为新名字补映射（若 Configurator 的
  `MSP2_COMMON_SETTING_INFO` 页面需要）。具体索引值必须从 iNav 的 settings 索引
  方案取得并在实现时核对，不在本文猜测。
- **不新增 `PG_ADC_CHANNEL_CONFIG` 的本地 PG 块。** 用参数表承载是 MAP；再建一个
  PG 块会形成两个可写 owner，并改变 blob 布局。若未来必须改成 PG，只能整体迁移
  并删除参数 owner。
- 现有 `vbat_meter_type` 范围 0..2、`current_meter_type` 范围 0..2 必须更新；
  后者至少 0..5。

---

## 9. Error handling

| 条件 | 行为 |
|---|---|
| 功能选择了通道，但 target 没有 `ADC_CHANNEL_n_PIN` | **硬错误**；配置提交失败，错误文本指明功能、通道、缺失的 target 宏；`adcGetChannel()` 返回 0；不尝试其它通道 |
| 通道号非法 / 越界 | **硬错误**；`paramSet` 与配置提交拒绝；HAL 防御性返回 0 |
| 两个 ADC 槽位映射到同一 GPIO | **target 能力表错误**（同级冲突无法用优先级解决） |
| ADC 请求与 PWM 槽同脚 | **正常优先级结果**：ADC(4) 胜，PWM 槽在 ADC 活动期间为 `-1`；ADC 关闭并 refresh 后恢复 |
| ADC 请求与 UART 请求同脚 | **正常优先级结果**：UART(3) 胜，ADC 不获得引脚、读 0；UART 关闭并 refresh 后 ADC 可恢复 |
| UART 请求与 PWM 槽同脚（如 C6 GPIO6/GPIO7） | **正常优先级结果**：UART(3) 胜，PWM 槽在 UART 活动期间为 `-1`；UART 关闭后恢复 |
| `ADC_CHN_NONE` | 不生成 ADC 请求；`adcGetChannel()` 返回 0；PWM 默认请求不受影响 |
| HAL 读失败 / 通道未初始化 | 返回 0；不使用 stale 值 |
| `current_meter_type=ADC` 且 `current_meter_scale == 0` | 采样函数返回 0 电流；绝不执行除零。用户必须设置非零 scale 才能得到读数 |
| S3 target 把通道映射到 ADC2 引脚 | `halAdcInit()` 返回 `false`；配置提交报 unsupported；不得在 WiFi 可能开启时使用 ADC2 |
| 启动时存储的通道选择不可满足（如缺失 target 引脚、非法通道） | 配置提交层不应用该选择；功能视为未分配（NONE），通过 `status`/日志报告；不得让整个 UART/PWM plan 因此失败 |
| 有效 PWM 输出不足（active mixer 需要多于 plan 能提供的 motor/servo 槽） | 置 `ARMING_DISABLED_PWM_OUTPUT_ERROR`，拒绝解锁；不静默起飞；plan/mixer 变化后重新评估 |
| 外部输入过压 | 用户责任；固件不声称保护、不钳位、不自动缩放 |

“报告”指现有日志/CLI 可见的输出；具体命令名以实现为准，不新增配置面。

## 10. Tests and acceptance

| 测试 | 必须覆盖 |
|---|---|
| `test_adc`（新增 `test/spec/test_adc.c`） | 功能→通道映射；`ADC_CHN_NONE` → 0；非法通道 → 0；raw 0 与 4095 透传；20 次平均（用 fake HAL 注入样本序列）；重复功能同通道只初始化一次；plan 未授予引脚（被 UART 挡住）时通道不初始化并返回 0 |
| `test_battery`（扩展现有） | 电压公式向量：raw=2048、scale=1076 → 1775（17.75 V）；raw=4095 → 3550（35.50 V）；电流公式向量：raw=2048、scale=376、offset=1 → 4389（43.89 A）；PT1 收敛；`justConnected` 立即置位；mAh 积分；ADC vs ESC 源选择；HIL 覆盖优先于 ADC |
| `test_pin_plan`（扩展现有） | **运行时优先级与预算**：全功能（ADC 0/1 + UART1 6/7）→ 当前 9 候选集中接受 5 个；ADC 关闭 → 0/1 恢复，接受 7 个；UART1 单工→只释放一个 TX/RX 脚，接受 6/8 个（取决于 ADC）；UART1 关闭且 ADC 关闭 → 接受 9 个；逐项验证槽被接受/`-1`/refresh 后恢复；UART vs ADC → UART 胜、ADC 读 0；缺失 `ADC_CHANNEL_n_PIN`/非法通道/两个 ADC 槽同引脚 → 硬错误；同通道去重；`pinPlanAdcPin()` 边界；确认 `TARGET_OUTPUT_SLOTS` 不因 ADC 开关而改写。**不要硬编码 5/7/8/9**：对每个配置遍历 `pwmSlotPins`，用非 `-1` 槽数计算输出数并与期望的运行时结果比较 |
| `test_rc_output` / arming gate | 用 active mixer 的需求数与 plan 的已接受 motor/servo 槽数比较：不足时 `ARMING_DISABLED_PWM_OUTPUT_ERROR` 置位且 arming 被拒绝；足够时清除；切换 UART/ADC/LED 灯带或 mixer 配置后重新评估，曾满足的配置可变为不满足。检查不得硬编码 5/7/9；3 路三角翼（1 motor + 2 ail）与 4 路闭环（motor + ail + ele + yaw）在 plan 足够时应允许解锁。 |
| `test_param` / `test_param_defaults` / `test_param_inav_index` | 新名字/类型/范围/默认值；`current_meter_type` 0..5；`dump`/`diff` 包含新行；行数变化后的重置路径 |
| `test_msp_fc` | 0x38/0x39、0x28/0x29、0x2005/0x2006 的 golden bytes（长度、字段顺序、单位）；确认没有通道字段；CLI 写入后 MSP 读到同值，MSP 写入后 CLI 读到同值（同一 owner） |
| 构建 | `FC_C6_GY87` 与 `FC_S3_GY87` 均通过；`ctest` 全绿；C6 `ADC_CHANNEL_1_PIN=0`、`ADC_CHANNEL_2_PIN=1`，UART1=6/7；`TARGET_OUTPUT_SLOTS` 为 9 个候选（20/19/18/14/9/0/1/6/7），未做任何永久移除；`TARGET_PWM_CHANNEL_MAP` 按 9 槽重新计算 |
| 台架 | 外部分压器输入已知电压（≤3 V），在 C6 L3/GPIO0 与 L4/GPIO1 上对比万用表与 `MSP_ANALOG`/`MSP2_INAV_ANALOG`；电流传感器输入已知 mV（例如 1.650 V、40 mV/A → 41.26 A）；CLI `set`/`save`/重启后仍生效；MSP 导入/导出；全功能默认配置由 plan 计算接受数（当前候选集示例为 5），关闭 ADC 后（示例 7），关闭 UART1 且关闭 ADC 后（示例 9）；单工 UART 只释放一个 TX/RX 脚（示例 6/8）；逐项确认 GPIO6/7 槽在 UART1 活动时为 `-1`、关闭后恢复，0/1 槽在 ADC 活动时为 `-1`、关闭后恢复；**5/7/8/9 只作为当前候选集的运行时示例，不作为固定验收值**；S3 不测 ADC（映射 UNKNOWN） |
| 安全 | 输入稳态 ≤ 3 V，绝不 > 3.6 V；C6 GPIO0/GPIO1 不是 strapping；GPIO6/GPIO7 不是 strapping，但它们是 JTAG MTCK/MTDO，UART1 使用后外部 JTAG 不可用（USB Serial/JTAG 控制台仍在）；S3 不使用 ADC2 |

台架记录必须写入 `docs/fc/evidence/`，否则不算闭环。

---

## 11. Implementation sequence

1. **target 能力与默认请求**：把 C6 `ADC_CHANNEL_1_PIN=0`、`ADC_CHANNEL_2_PIN=1`，
   `TARGET_PORT1_TX=6`、`TARGET_PORT1_RX=7`；`TARGET_OUTPUT_SLOTS` 扩为 9 个候选
   （20/19/18/14/9/0/1/6/7），`TARGET_OUTPUT_SLOT_COUNT=9`，并按 9 槽重算
   `TARGET_PWM_CHANNEL_MAP`。**不静态移除任何 PWM 槽**。S3 保持
   `ADC_CHANNEL_n_PIN` 未定义。
2. **共享 ADC 类型与映射**：新增 `main/drivers/adc.h/.c`，加入 iNav 枚举与
   功能→逻辑通道映射；更新 `main/CMakeLists.txt`。
3. **平台 HAL**：新增 `hw/hal_adc.h`、`esp32c6/hal_adc.c`、`esp32s3/hal_adc.c`；
   `adc_oneshot`、12-bit、12 dB、ADC1、20 次平均；只配置 plan 判定为 ADC 所有的
   通道；S3 在 target 定义前不初始化通道。
4. **pin plan 运行时所有权**：扩展 `pinPlanBuild()`/`pinPlanRefresh()` 的输入；
   ADC 请求只在通道非 `NONE` 时生成；按 UART3 > ADC4 > motor5 > servo6 解析；
   `applyClaim`/`releaseClaim` 维护 ADC 引脚表；新增 `pinPlanAdcPin()`；ADC 让
   PWM 槽为 `-1`、ADC 关闭后恢复；UART 同样在活动期间让 PWM 槽为 `-1`。更新调用点
   与 `test_pin_plan`。
5. **电池业务逻辑**：`battery.c` 增加 ADC 电压/电流分支与公式；扩展电流枚举；
   处理 scale=0；保持 PT1/mAh/HIL 语义不变。
6. **PWM 输出不足 arming gate**：在 plan/mixer 解析后按实际 `!= -1` 的 motor/servo
   槽数与 active mixer 需求比较；不足则置 `ARMING_DISABLED_PWM_OUTPUT_ERROR` 并
   禁止解锁；plan 或 mixer 变化时重新评估。当前项目只有 flag 定义/OSD 文案，没有
   生产者，这是要补的缺口。
7. **参数、CLI、MSP、存储**：追加参数行；统一提交函数；更新 `current_meter_type`
   范围；更新 MSP handler 的 owner；更新 `param_inav_index` 与配置面清单；确认存储
   版本策略。
8. **测试、构建、台架**：补齐 §10 的主机测试，两个 target 构建，`ctest`，台架记录。

每一步都必须保持“只有参数表一个可写 owner”的约束；第 6 步的 owner 清理是独立
可审查的子任务，不能与第 5 步的纯公式移植混在一起。

## 12. Open decisions

| 决策 | 选项 | 影响 | 关闭条件 |
|---|---|---|---|
| C6 数字侧布局（已定） | ADC L3/L4=GPIO0/1（`ADC_CHN_1/2`）；UART1 L9/L10=GPIO6/7；LP L7/L8=GPIO4/5；I2C L5/L6=GPIO2/3；PWM 候选 20/19/18/14/9/0/1/6/7 | 全功能开启时运行时基线 5；ADC 关闭 7；UART1 单工 6/8；UART1 关闭且 ADC 关闭 9；实际数量由 `pin_plan` 接受数决定 | 已实现：target header 为 ADC 0/1、UART1 6/7、9 候选槽；台架按 plan 计数确认 |
| C6 PWM 预算基线（已定） | 输出侧 base 5（20/19/18/14/9）；LED 灯带关闭 +1（GPIO8，单独候选，不在 9 项内）；ADC 关闭 +0/1；UART 功能让出 6/7；上限 9 | 5 是全数字功能开启时的基线，不是缺陷/上限；6/7/8/9 是运行时冲突复用结果 | 记录预算表与测试；不把 5/7/9 写成设计常量 |
| C6 候选槽与 `TARGET_PWM_CHANNEL_MAP`（已实现） | 候选 20/19/18/14/9/0/1/6/7；`TARGET_PWM_CHANNEL_MAP` 为 `{1,2,3,4,6,7,8,9,10}` | 映射错误会导致 Manual/ARM 通道错位；旧 7 项表已替换 | 台架验证 9 槽映射 |
| C6 UART1 与 GPIO6/GPIO7 PWM（已实现） | 接受 UART1 活动期间两个槽为 `-1`；关闭 UART1 后恢复；单工只占一个 | 默认 port1=GNSS → 全功能基线 5；port1=NONE 且 ADC 关 → 9；单工 → 6/8；实际以 plan 为准 | 记录这是运行时优先级结果，不做静态移除 |
| C6 `vbat_adc_channel` / `current_adc_channel` 默认值（已实现） | `ADC_CHN_1` / `ADC_CHN_2` | 两个 ADC 通道都可用于独立电压/电流采样；默认两个都请求，单路可关闭 | 台架确认 GPIO0/1 输入 |
| ADC 关闭→PWM（iNav vs 项目） | 保留项目扩展：`pin_plan` 只在 `vbat_adc_channel`/`current_adc_channel` 非 `NONE` 时 claim ADC 引脚；或严格照 iNav：只要 `ADC_CHANNEL_n_PIN` 定义就排除 PWM | 项目扩展允许 ADC 关闭后恢复 PWM；严格照 iNav 会让已声明 ADC 的引脚永久退出 PWM | 选定并记录 deviation；当前设计选择项目扩展 |
| S3 ADC 引脚映射 | 当前 **UNKNOWN**；等板级原理图/target 证据 | 在证据出现前 `ADC_CHN_1..2` 全为 `NONE`，不损失 PWM，也不产生 ADC | 拿到确定 GPIO 后定义 `ADC_CHANNEL_n_PIN`，按运行时请求/优先级模型验证与 PWM/UART/I2C 的共存 |
| `current_meter_type` 默认值（已实现） | C6 `ADC`；S3 `NONE` | C6 有明确 ADC 引脚；S3 映射 UNKNOWN，不能默认 ADC | C6 台架确认 scale/offset；S3 等证据 |
| 默认 scale 与外部器件（已实现初始值） | `vbat_scale=1076`（实测约 10.76:1）；`current_meter_scale=376`（37.6 mV/A）；`current_meter_offset=1`（整数 mV，0.5 mV 无法在 iNav int16 字段中精确表示） | 直接影响读数 | 台架校准后用实测值确认；不得引入分数 wire 字段 |
| raw 还是校准后的 mV（已定） | 业务公式使用 `adc_cali` 校准后的引脚 mV；raw 仅供诊断 | 这是相对 iNav raw+3300 的 deviation，但 CLI/MSP 单位与 `vbat_scale` 语义不变 | 已实现；台架确认校准后读数与 DMM 一致 |
| 存储重置的接受方式 | 已提升到 `STORAGE_VERSION 34`（CraftName 加入 `systemConfig`），整体拒绝旧 blob | 无迁移，旧配置一次性丢失；`dump` 重导入是恢复路径 | 记录首启默认值快照并经用户确认 |
| `ADC_CHN_3..6` | 现在不定义 | 任何选择都报错/返回未分配 | 未来 target 定义时再打开 |

以上决策未关闭前，实现不得自行选定并宣称完成。尤其注意：

- C6 默认 ADC 为 L3/GPIO0 与 L4/GPIO1；UART1 为 L9/GPIO6 与 L10/GPIO7；
  GPIO6/GPIO7 仍是默认 PWM 请求，不因 ADC 而永久移除；
- UART1 配置时 GPIO6/GPIO7 的 PWM 槽为 `-1`，UART1 关闭后恢复；这是运行时
  优先级结果，不是 target 永久冲突；
- ADC 默认在 GPIO0/GPIO1，且 0/1 已在 9 个候选槽中；ADC 活动时 ADC(4) 胜、
  槽为 `-1`，ADC 关闭后恢复；
- 不允许把“ADC 关闭仍占脚”或“UART 关闭仍占脚”写成设计规则；
- S3 不允许在没有 target/原理图证据时发明 ADC GPIO；
- ADC/PWM/UART 重叠由优先级解析；只有缺失引脚、非法通道、重复 target 映射是
  硬错误；
- 5 是全功能基线，9 是预算上限；6/7/8/9 只是运行时冲突复用结果，任何计数都必须
  由 plan 计算；
- active mixer 需要的有效 PWM 输出不足时，必须置
  `ARMING_DISABLED_PWM_OUTPUT_ERROR` 并拒绝解锁。
