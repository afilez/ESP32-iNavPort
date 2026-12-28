> Historical record. Superseded; not a current source.

# Full Alignment Plan — CLI / Kernel Output / MSP / Sensor / LED

Status: **方案，待批准执行**
Recorded: 2026-10-29
Target: `FC_C6_GY87` (primary), STM32F401/F411 (must keep building)

## 1. 范围

一次性覆盖已收集的全部需求，来源：

| 文档 | 条目 |
|---|---|
| `docs/fc/requirements-output-feature.md` | R-001 电调协议预留、R-002 电机/舵机分域、R-003 feature |
| `docs/fc/requirements-msp.md` | MSP-001..006（含 enum 元数据） |
| `docs/fc/requirements-sensor-config.md` | 传感器指定、校准、安装角、GPS、LED |
| `docs/fc/cli-issues.md` | CLI-001/002/003/005/008（可避免偏差） |
| `.sisyphus/notepads/fc-bringup/backlog.md` | **P0-2 esp_timer 栈溢出（已定位）**、P2-0 LED、P0-1 PWM 无输出 |

## 2. 现状基线

已完成（不动）：PG 内核、v17→v18 存储、输入表、`smix`、`servo`、`map`、`rxrange`、
`logic`、`gvar`、`adjrange`、`profile` 族、`pid` 只读、`resource`、dump 15 块。

未完成：
- 输出域：单一 PWM 池，全部 50 Hz，无 motor 概念
- MSP：`MSP_SERVO` 只回 5 槽；`MSP_STATUS` 常量；`MSP2_COMMON_MOTOR_MIXER` 空；
  `MSP_SET_FEATURE` 缺失；`MSP_BOARD_ALIGNMENT` 空 ACK；Modes 保存待定位
- CLI：`feature`/`led`/`mmix`/`motor` 是 stub；`aux`/`servo`/`mixer` 有格式偏差
- 传感器：typed 选择失效；无 mag 校准；安装角空壳；GPS 零参数
- LED：GPIO8 未认领，无命令

## 3. 架构设计

### 3.1 输出域模型

新增两个概念，放在 `main/pwm/`：

```c
typedef enum {
    OUTPUT_DOMAIN_SERVO = 0,
    OUTPUT_DOMAIN_MOTOR,
} outputDomain_e;

typedef struct {
    int8_t          pin;
    outputDomain_e  domain;
    uint16_t        frequencyHz;   /* 0 = 跟随域默认 */
    uint8_t         protocol;      /* motor 域：motor_pwm_protocol_e */
} outputSlotConfig_t;
```

TARGET 用一张表声明，替代现在的 `TARGET_PWM_PINS`：

```c
#define TARGET_OUTPUT_SLOTS { \
    { 0, OUTPUT_DOMAIN_SERVO, 50, 0 }, \
    { 1, OUTPUT_DOMAIN_SERVO, 50, 0 }, \
    ... \
    { 6, OUTPUT_DOMAIN_MOTOR, 400, MOTOR_PROTOCOL_STANDARD }, \
}
```

`resource` 的 `SERVOn`/`MOTORn` 直接读这张表，不再靠猜。

### 3.2 HAL 分组频率

`hw/hal_pwm.h` 的 `hal_pwm_config_t` 从单个 `frequencyHz` 改为按槽配置：

```c
typedef struct {
    uint8_t channels;
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    const hal_pwm_output_t *outputs;   /* pin + frequencyHz */
} hal_pwm_config_t;
```

ESP32-C6 实现：
- 按频率分组，每组分配一个 LEDC 定时器（最多 4 组）；超过 4 组则拒绝并报告
- 组内通道必须同频，冲突时配置失败而不是静默改频
- 每个定时器独立 `duty_resolution`：`50 Hz → 16 bit`、`400 Hz → 14 bit`
  （保证 `freq × 2^res ≤ 时钟源`，并在日志中报告实际分辨率）
- MCPWM 每 operator 一个周期，最多 3 组

STM32 实现保持现有行为（单频），配置里多组频率时返回不支持。

### 3.3 混控分域

- `smix`：现有 `servoMixer_t` 不变，只写 servo 域
- `mmix`：新增 `motorMixer_t`，12 项，字段 `throttle/roll/pitch/yaw`
- 执行顺序：`mmix` → motor 槽；`smix` → servo 槽；互不覆盖
- `motor <index> [<value>]` 直接写 motor 输出，绕过 `mmix`

**数值格式**（待定，见第 5 节）：建议 Q16.16，与 PID 一致，宽度与 iNav 的
float 相同（4 字节），PG blob 可直接对齐。

### 3.4 存储 v19

新增 PG 块（沿用现有 blob 框架，`STORAGE_VERSION = 19`，**不写迁移，v18 及更旧
一律清空**，与 v18 的处理一致）：

| 块 | 内容 | 宽度 |
|---|---|---|
| motor_mixer | `motorProfile_t` = `motorMixer_t[12]` | 192 |
| output_config | `outputSlotConfig_t[12]`（运行时可覆盖 TARGET 默认） | 72 |
| board_alignment | `align_board_roll/pitch/yaw`（int16，0.1°） | 8 |
| compass_config | `align_mag` + `align_mag_roll/pitch/yaw` | 8 |
| gps_config | `gps_provider`/baud/UBX 开关 | 16 |

预算：`PG_BLOCK_BLOB_SIZE_TOTAL` 1427 → 1723，仍远低于 `STORAGE_BLOB_MAX 8192`。

### 3.5 MSP 对齐

| ID | 修改 |
|---|---|
| MSP-001 | `MSP_SERVO` 固定 16 × u16，未用槽 0 |
| MSP-002 | `MSP_STATUS` 的 cycleTime 取调度实测，profile 取当前索引 |
| MSP-003 | `MSP2_COMMON_MOTOR_MIXER` 返回 `mmix` 表 |
| MSP-004 | `MSP_MIXER` 返回 3（iNav 已弃用该字段） |
| MSP-005 | 新增 `MSP_SET_FEATURE`，32 位掩码 → 本地映射函数 |
| 新增 | `MSP_MOTOR` 已存在，改为 motor 域数据源 |
| 修复 | `MSP_SET_MODE_RANGE` + `MSP_EEPROM_WRITE` 重启丢失（先定位，见第 6 节） |
| 修复 | `MSP_BOARD_ALIGNMENT` / `MSP_SENSOR_ALIGNMENT` 读写真实值 |

`MSP_SET_FEATURE` 与 CLI `feature` 共用同一个映射函数：

```c
bool featureApplyMask(uint32_t mask);   /* 未支撑位返回报告，不静默 */
uint32_t featureCurrentMask(void);
```

### 3.6 CLI

| 命令 | 动作 |
|---|---|
| `feature` | 实现（R-003）：`Enabled:` / `list` / `+/-NAME`；映射 3 个参数 |
| `led` | 实现：按 iNav `led <index> <config>` + `color <index> <h>,<s>,<v>`；纯色由二者组合 |
| `mmix` | 实现（iNav `cliMotorMix`）：`mmix <i> <throttle> <roll> <pitch> <yaw>` |
| `motor` | 实现（iNav `cliMotor`）：`motor <i> [<v>]` |
| `aux` | 去掉 ` idle`/` active` 与 `aux operator` 行（CLI-001/002） |
| `servo` | 校验收紧到 `[500,2500]` 与 `[-125,125]`（CLI-003） |
| `smix` | 格式串统一 `%d`（CLI-005） |
| `mixer` | 按 CLI-008 处理：pulse 用 `pulses[target]`，无真实槽打印 `-` |

`mixer` 是 iNav 不存在的命令（CLI-008）。方案默认**保留但修错位**，因为它对台架
有用；若要求严格对齐则删除。

### 3.7 传感器配置

- 强制指定：修 `sensorAccgyroInitForType()` 路径，typed 与 AUTO 共用探测
- 校准：`cmdCalib` 增加 `mag`；`calibProcess` 增加磁力计状态机；结果落 PG
- 安装角：`align_board_*` 作用于 `attitudeUpdate()`；`align_mag*` 作用于磁力计样本
- GPS：新增参数并接入现有 GNSS 驱动（provider/baud/UBX 开关）

### 3.8 LED

- FC_C6_GY87 定义 `TARGET_LED_STRIP_GPIO 8`
- `ledConfigSetFeatureEnabled(true)` + `ledConfigApplyStrip()`
- 纯色：`color` 设置 HSV + `led` 配置像素 mode，或提供等价的单像素直写路径
- `resource` 显示 `LED STRIP`

## 4. 分阶段实施

| Phase | 内容 | 关键文件 | 验收 |
|---|---|---|---|
| **-1** | **对齐审计（只读，不改代码）**：产出四张全量对照表，每条附 iNav 行号、本树现状、差异、处置 | 无（输出文档） | 四张表覆盖 100% 命令/字段，且每条差异都有 ID 或明确"无差异" |
| 0 | 调度器迁移到独立 FreeRTOS 任务（显式栈），`esp_timer` 只做 tick 通知 | `esp32c6/platform.c`, `main/sched/scheduler.c`, `sdkconfig.fc_c6_gy87` | 连续 20 次 MSP 保存无 panic；栈高水位 < 70% |
| 1 | 存储 v19 骨架 + 新 PG 块 + 清空策略 | `pg.h/.c`, `storage.h/.c`, `pg_registry.c` | 测试 + 烧录后旧数据清空 |
| 2 | HAL 分组频率 + 输出槽表 | `hw/hal_pwm.h`, `esp32c6/hal_pwm.c`, `target_config.h` | 50/400 Hz 同板共存；冲突拒绝 |
| 3 | mmix/motor + 混控分域 | `mixer.c/.h`, `rc_output.c`, `console.c` | `mmix`/`motor` 生效；smix 不受影响 |
| 4 | MSP 对齐 001..006（含 enum 元数据） | `msp_fc.c`, `param_defaults.c` | `MSP_SERVO` 32 字节；Configurator 显示枚举名 |
| 5 | CLI 对齐（feature/led/偏差） | `console.c` | `feature`/`led` 可用；偏差归零 |
| 6 | 传感器（typed/校准/安装角/GPS） | `sensor_bus.c`, `calib*`, `attitude.c`, `console.c` | typed 探测成功；安装角生效 |

### Phase -1 审计产出（四张表，缺一不可）

| 表 | 来源 | 每行内容 | 用途 |
|---|---|---|---|
| CLI 命令表 | `tools/reference/inav-7.1.0-rc1/src/main/fc/cli.c` 的 `CLI_COMMAND_DEF` 全量 | 命令名、iNav 函数、行号、格式串、校验范围、本树状态（已实现/偏差/漏项/无硬件） | 防止再出现 `resource` 这种漏项、`mixer` 这种语义自创 |
| MSP 命令表 | `msp_protocol.h` + `fc_msp.c` 全量 | 命令号、名称、请求/响应长度、字段顺序、本树状态 | 防止 `MSP_SERVO` 长度、`MSP_SET_FEATURE` 缺失这类问题 |
| 参数表 | `settings.yaml` 全量 | 名称、类型、范围、默认值、**enum 值表**、本树状态 | 防止 `acc_hardware` 这类"值对但没名称" |
| 内核状态表 | `PG_*` 块 + 混控/输出/传感器 | 块名、宽度、字段、本树现状 | 作为 v19 存储设计的输入 |

审计规则：
- 只读，不改代码
- 每条差异必须落到一个 ID（沿用现有 `CLI-xxx` / `MSP-xxx` / `R-xxx`）或明确标注"无差异"
- 审计完成后冻结，执行阶段不再新增条目；若执行中发现新差异，回到审计表补一行再改

顺序理由：P0 栈溢出先修（否则任何保存都会崩，后续验收不可信），存储次之
（一切状态），HAL 再之（输出域），混控依赖两者，MSP/CLI 是投影，传感器最后
（独立面）。

## 5. 方案决策（已定，不再征询）

| 决策点 | 结论 | 依据 |
|---|---|---|
| `mmix` 数值格式 | **Q16.16** | 与 PID/混控现有 Q16 一致；4 字节与 iNav float 同宽，PG blob 对齐 |
| `led` 范围 | **按 iNav 语法**：`led <index> <config>` + `color <index> <h>,<s>,<v>`，并支持单像素纯色 | `cli.c:1696-1731`，不自创命令形式 |
| `mixer` 命令 | **保留并移除 `pulse` 列**：pulse 是通道级最终值（`s_pulseUs[]`），贴在规则行上无参考意义；多规则叠加同一通道时会重复显示同一值。输出值统一走 `MSP_SERVO` | `mixer.c:197` 累加语义、CLI-008/009 |
| v19 迁移 | **不迁移，v18 及更旧一律清空** | 与 v18 处理一致，避免迁移面 |
| 电机协议 | **只实现 STANDARD PWM**，枚举保留 iNav 全部值，非 STANDARD 报告不可用 | R-001 |
| MSP-006 | 四张 enum 表按 iNav 顺序补齐 | `settings.yaml:6-23,85-86` |
| 调度器栈 | **迁移到独立 FreeRTOS 任务**（显式栈），`esp_timer` 只做 tick 通知 | P0-2：3584 字节栈已实证溢出 |

## 6. 已定位的根因（不再是待定位）

`MSP_SET_MODE_RANGE` + `MSP_EEPROM_WRITE` 重启丢失已被实证：**不是保存逻辑，
是 `esp_timer` 任务栈溢出导致设备 panic 重启**。证据：`build/msp_bridge.log`
中 15 次 `Guru Meditation ... Stack protection fault, task "esp_timer"`，栈指针
低于边界起点。

临时把 `CONFIG_ESP_TIMER_TASK_STACK_SIZE` 提到 8192 后，Configurator 保存
Modes 成功并跨重启保留。最终方案仍是 Phase 0 的独立任务迁移，不长期依赖
加大定时器任务栈。

## 7. 风险

- HAL 接口变更同时影响 ESP32-C6 与 STM32；STM32 只保证编译与单频行为
- 存储 v19 清空会丢失现场配置（包括已设置的 `aux` 槽）
- `mmix` 的数值语义若不与 iNav 对齐，未来 iNav dump 导入会二次换算
- 分组频率受定时器数量限制（LEDC 4 / MCPWM 3），超出必须明确拒绝

## 8. 不在本方案

- DShot / OneShot 实际发送
- 多旋翼混控语义
- OSD / blackbox / VTX
- PWM 无输出的物理定位（backlog P0，独立进行）
