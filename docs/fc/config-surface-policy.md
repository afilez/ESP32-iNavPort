# 配置面防发明规范（Config Surface Policy）

状态：**Phase 2，暂缓**。内核模型见 `docs/archive/fc/kernel-model.md`，本文件降级为内核定稿后的投影规则。
本文件只定义规则与判据，不含实现方案。
日期：2026-10-28
适用范围：`main/` 下所有对外的配置入口（参数、CLI 命令、MSP 命令与字段、持久化布局）
不适用范围：驱动实现、调度策略、缓冲与滤波算法——除非它们被配置面暴露

---

## 0. 这份文档要解决什么

本项目的功能一直"表面上在长、内核对不上"，根因不是缺代码，而是**配置面反复自发明**：

1. 格式自发明：命令实现了，wire 布局与 iNav 不同（`MSP2_INAV_SET_SERVO_MIXER` 要求 6 字节，iNav 是 7 字节）
2. 硬编码冒充状态：读命令回包，字段是常量（`writeInavServoMixer` 的 `entry[5] = 0`）
3. 空 ACK 冒充实现：命令注册了、回 0 字节（`handleSetName`、`handleTimerOutputMode`）

这三类的共同点是**伪装**：形式上合规，语义上不存在。检查器抓不到，Configurator 也看不出来。

本文档定义一套**可计数、可审查**的规则，把"发明"关在配置面之外。实现层允许差异（硬件本来就不同），但差异不得改变配置面的字段、顺序、枚举值与取值范围。

---

## 1. 唯一硬规则

> 配置面的字段名、顺序、枚举值、单位、取值范围只能来自 iNav 8.0.0。
> iNav 没有时，只能登记为扩展，且扩展必须自证（capability 可查询），
> 不得伪装成 iNav 的字段。

**权威源码树**：`/home/felix/Downloads/inav`（iNav 8.0.0）。所有配置面判断只使用该树。

**为什么不用"名字比对"作为判据**：iNav 一个概念有三个暴露面（`settings.yaml` / CLI 命令 / MSP 字段），名字互不相同。实测把本树 209 个参数名去 iNav 查，78% 查不到，其中绝大多数是同语义不同名。名字查不到既不等于发明，也不等于正确——`mix_0_src` 就是反例：名字不像发明，实际是 Betaflight 的命名习惯。

判据只能是**语义**，落账只能是**出处**。

---

## 2. 三档分类

每个配置面条目必须且只能属于一档：

| 档 | 定义 | 必须提供 | 示例 |
|---|---|---|---|
| **MIRROR** | iNav 有同语义项，字段/枚举/范围一致 | `inav_ref = 文件:行号` | `servo_protocol`、`MSP2_INAV_SERVO_MIXER` 布局 |
| **MAP** | iNav 有同语义项，暴露方式不同 | 双向映射表（iNav 入口 ↔ 本树入口） | `mix_N_*` ↔ CLI `smix`；`mode_activation_*` ↔ CLI `aux` |
| **EXT** | iNav 无同语义项 | 扩展卡片：理由、命名隔离、默认值、capability、禁用行为 | `feature_beeper`、`feature_status_led` |

**没有第四档。** 以下行为一律视为违规：

- 未归档
- 归档为 MIRROR 但字段顺序/长度/枚举值与 `inav_ref` 不符
- 归档为 MIRROR 但内部没有对应状态（用常量充数）
- 归档为 EXT 但使用了 iNav 的名字

---

## 3. 条目格式

清单文件：`docs/fc/config-surface.yaml`

```yaml
- id: mix_0_src
  kind: MAP
  inav_entry: "CLI smix (cli.c:4381) + servoMixer PG (flight/servos.h)"
  our_entry: "param mix_0_src (param_defaults.c:26 宏定义, :92 首个实例)"
  wire: [param, msp:0x2020, msp:0x2021]
  capability: none
  note: "本树以参数承载，iNav 以 PG + CLI 承载；字段语义一致"

- id: servo_protocol
  kind: MIRROR
  inav_entry: "settings.yaml:37-38,1455-1459 servo_protocol; drivers/pwm_mapping.h:51-54"
  our_entry: "param servo_protocol (param_defaults.c:829); CLI set/get; MSP2 common setting index 1133; PG tail group 2038"
  wire: [param, msp:common-setting]
  capability: none
  note: "PWM/SBUS/SBUS_PWM; pure SBUS skips servo hardware timers and sends 16-channel SBUS over the servo serial port"

- id: msp.0x2021
  kind: MIRROR
  inav_entry: "fc/fc_msp.c:2135-2150 (dataSize==7, payload[0]=rule index)"
  our_entry: "handleInavServoMixerSet (msp_fc.c:1013)"
  wire: [msp:0x2021]
  capability: none
  note: "VIOLATION: 本树按 6 字节解析且 payload[0] 当 target 通道"

- id: feature_beeper
  kind: EXT
  inav_entry: NONE
  our_entry: "param feature_beeper (param_defaults.c:361)"
  wire: [param]
  capability: "feature query returns 0 when beeper_pin==255 and enabling fails with an error"
  note: "iNav 把 beeper 作为 TARGET 特性，不是 featureConfig 位"
```

必填字段：`id`、`kind`、`inav_entry`、`our_entry`、`wire`。
`capability` 必填于 EXT，MIRROR/MAP 可填 `none`。
`note` 用于记录已知违规；带 `VIOLATION:` 前缀的条目在修复前不得关闭。

---

## 4. 六道闸门

按成本从低到高排列。每道闸门都要有可计数的基线。

### G1 配置面清单是唯一真源

新增或修改任何参数、CLI 命令、MSP 命令/字段、持久化字段，而 `config-surface.yaml` 无对应条目 → 拒绝合并。

| 当前基线 | 值 |
|---|---|
| 参数条目（字面量） | 123 |
| 参数条目（含宏生成 `MIX_CHANNEL` / `MODE_CONDITION`） | 约 209 |
| CLI 命令 | 68 |
| MSP 响应表条目 | 132 |
| `config-surface.yaml` 条目 | 0（待生成初稿） |

### G2 wire golden vector + 编译期长度断言

每个 MSP 结构在测试里存一份按 iNav 生成的字节序列作为夹具，并用 `_Static_assert` 固定长度。改结构必须同时改夹具，夹具注释必须指到 `inav_ref` 行号。

通过标准：每个 MIRROR/MAP 的 MSP 条目都有夹具；长度断言与 iNav 一致。

### G3 禁止字面量回包

handler 中对"数量 / 支持位 / 状态 / 索引"的赋值必须来自查询函数。真常量语义（版本号、能力上限）需在 `config-surface.yaml` 里登记为 EXT 并注明。

| 当前基线 | 值 |
|---|---|
| `msp_fc.c` 中 `reply[N] = 常量` 形式（粗筛） | 28 处 |

已知实例：`writeInavServoMixer` `entry[5] = 0`、`mspFcWriteInavMixer` `reply[7] = 0`、`MSP_MOTOR` 固定 `MSP_FC_MOTOR_COUNT * 2`。

### G4 stub 清零

CLI 表里 `cmdStub` 数量、以及注册却不改状态直接回 0 的 MSP handler 数量，必须为 0 才允许发版。

| 当前基线 | 值 |
|---|---|
| CLI 命令总数 | 68 |
| 其中 `cmdStub` | 43（63%） |

### G5 weak 只减不增

`main/` 下新增 `__attribute__((weak))` 一律拒绝。缺实现必须走显式 `#if` + 失败返回。

| 当前基线 | 值 |
|---|---|
| `main/` 下 weak 声明 | 45 |

已知代价：`logic_conditions.c:101` 把 iNav 的 `rxGetChannelValue`（`logic_condition.c:921`）误写成 `rcGetChannelValue`，因 weak + NULL 检查而编译链接全绿、运行恒 0。

### G6 硬件差异登记到驱动层

判据：**差异是否改变配置面**。

- 不改变 → 合法，不登记。例：STM32 定时器 PWM 与 ESP32 LEDC，配置面同为 `servo_protocol` + 500–2500 µs，差异只在 `hal_pwm` 内部。
- 改变 → 走 capability，不得改语义。例：某平台只支持 8 通道，则 `capability.channels=8`，配置面仍报真实数据。

一句话：**发明只允许发生在接口之下，绝不允许发生在接口之上。**

---

## 5. 决策树

```
iNav 有同语义项？
├─ 有 ─→ 配置面照抄 → MIRROR / MAP（实现自由）
│         └─ 本平台做不到？→ capability=false，命令返回错误，不改语义
└─ 没有
   ├─ 能用 iNav 现有机制表达？→ 是 → MAP
   │    （例：SBUS 输出用 servo_protocol，而不是造 servo_out_type）
   └─ 否 → EXT：登记 + 命名隔离 + capability + "no iNav counterpart"
```

---

## 6. 取舍的合法表达

| 情形 | 正确做法 | 禁止 |
|---|---|---|
| 支持 | 返回真实状态 | — |
| 部分支持 | 真实状态 + capability 标注范围 | 用常量冒充全支持 |
| 不支持 | 查询返回 false，命令返回错误 | 空 ACK、编造默认值、静默降级 |

**注意**：返回错误不等于观感改善。Configurator 对部分命令（如 `MSP_SET_MODE_RANGE`）失败时仍显示 `EEPROM Saved`。闸门保证的是"不误报成功"，不是"页面一定好看"。

---

## 7. 什么不算发明（避免规则变成障碍）

以下改动不需要登记，只要配置面语义不变：

- 驱动实现（LEDC / MCPWM / STM32 timer / PCA9685）
- 任务调度、缓冲策略、采样率
- 内部数据结构、定点/浮点选择
- 未在配置面暴露的滤波与限幅
- 日志、诊断、测试夹具

若某项改变了配置面能观察到的行为（字段值、单位、量程、枚举），就必须登记。

---

## 8. 现有案例裁定

| 案例 | 位置 | 裁定 |
|---|---|---|
| `handleInavServoMixerSet` 6 字节且拒绝 `condition != 0` | `msp_fc.c:1013-1066` | **伪装成 MIRROR 的 EXT**（最严重） |
| `writeInavServoMixer` 硬编码 `entry[5] = 0` | `msp_fc.c:1001-1002` | 硬编码冒充状态 |
| `MSP2_INAV_MIXER` 报 0 电机 / `MSP_MOTOR` 报 8 | `msp_fc.c:918`、`msp_fc.c:3824` | 未登记的 MAP，两处语义冲突 |
| `mix_N_*` 用 Betaflight 命名承载 iNav 概念 | `param_defaults.c:26` | MAP 被误做成 EXT |
| `mix_N_condition` 追加表尾 + 注释说明 | `param_defaults.c:373-386` | **EXT 做对了** |
| `feature_beeper` / `feature_status_led` 明写 PROJECT EXTENSION | `param_defaults.c:340-363` | **EXT 做对了** |
| `rx.c` 文件头标 iNav 行号 + 运行时 provider 校验 | `rx.c:4-10`、`rx.c:173-188` | **MIRROR 做对了** |
| LC 用 `rcGetChannelValue`（全仓库无定义） | `logic_conditions.c:101` | 移植错误被 weak 吞掉 |
| `adjrange` CLI 是 `cmdStub`，adjustment 只有存储无执行体 | `console.c:151`、`legacy_config.c:178-186` | 空 ACK 族 |

---

## 9. 度量

可计数指标，用于判断"发明"是在减少还是增加：

| 指标 | 当前 | 目标 |
|---|---|---|
| 未归档配置面条目 | 全部（清单为空） | 0 |
| `VIOLATION:` 条目 | 待清点 | 0 才允许关闭兼容轮 |
| CLI `cmdStub` | 43/68 | 0 |
| `main/` weak 声明 | 45 | 0 新增 |
| 字面量回包（粗筛） | 28 | 0（除已登记常量） |
| host 测试可构建 target | 3 个链接失败 | 全绿 |
| MSP MIRROR 条目带 golden 夹具 | 0 | 100% |

host 测试当前基线（2026-10-28 实测 `test/build`）：

```
test_mixer       undefined reference to logicConditionGetValue
test_rc_output   undefined reference to logicConditionGetValue
test_control     undefined reference to logicConditionGetValue
```

原因：三个 target 链接 `main/control/mixer.c` 但未加 `main/fc/logic_conditions.c`。
在此修复前，上述任何指标都无法回归验证。

---

## 10. 落地步骤（不含固件代码）

1. 生成 `config-surface.yaml` 初稿：脚本扫 `param_defaults.c`、`console.c` 命令表、`msp_fc.c` 响应表，输出 `id / wire / kind=?`，人工补 `inav_ref`。
2. 人工裁定 `kind`，把已确认的违规标 `VIOLATION:`。
3. 修复 host 测试构建（G5 的前置：没有回归网，指标不可信）。
4. 按 `VIOLATION:` 清单排序修复，每修一条同时补 golden 夹具。
5. 六道闸门固化为脚本（`tools/check_config_surface.py`），纳入构建。
6. 规则写入根 `AGENTS.md` 的 CRITICAL RULES 段。

---

## 11. 待讨论（需要拍板）

| # | 议题 | 选项 |
|---|---|---|
| Q1 | MIRROR 判据的严格度 | (a) 字段名+顺序+枚举值全一致才算；(b) 只要求 wire 一致，内部命名自由 |
| Q2 | `mix_N_*` 是否改名以对齐 iNav | (a) 保持现名 + 登记 MAP；(b) 改成 iNav 概念名（涉及参数表迁移） |
| Q3 | 字面量回包的边界 | 版本号/UID 这类真常量是否免检 |
| Q4 | capability 的载体 | (a) 新增 MSP 查询命令；(b) 复用现有命令的"数量"字段；(c) 仅内部 API |
| Q5 | 闸门强制性 | 仅文档约定，还是纳入 CI 硬失败 |
| Q6 | fork（`/home/felix/Downloads/inav`）的定位 | 完全排除，还是允许作为"本地改动"参考 |
| Q7 | 本规范与 `docs/archive/fc/inav-provenance-audit.md` 的关系 | 合并、还是分工（审计=存量，本规范=增量） |
