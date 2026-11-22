> Historical record. Superseded; not a current source.

# 内核模型：输入 → 状态 → 控制 → 混控 → 输出

状态：**提案，未批准**
日期：2026-10-28（2026-10-30 按 250 Hz IMU 槽实例修正 §1 调度表）
范围：只描述内核——`main/` 下的数据流、状态所有权、层间契约。
不描述 CLI 与 MSP；两者是内核的投影。
配套：`config-surface-policy.md` 为 Phase 2（内核定稿后的投影规则）。

---

## 0. 为什么先写内核

CLI 与 MSP 的不兼容是**内核缺状态的表现**，不是接口问题：

- `MSP2_INAV_SERVO_MIXER` 读回 `conditionId = 0`，因为混控的 condition 从未进入 MSP 投影
- `MSP2_COMMON_SETTING_INFO` 失败 170 次，因为内核没有同名参数
- `MSP_MOTOR` 报 8 个电机、`MSP2_INAV_MIXER` 报 0 个电机，因为内核只有一个"9 条舵机规则"的表，没有电机概念

若先讨论接口，就会把投影当成本体，继续在错误的结构上叠字段。本文只回答三个问题：

1. 现在内核有哪些状态，各自归谁所有？
2. 这些状态之间的契约是什么，哪里没有契约？
3. 与 iNav 的内核模型相比，缺的是哪几层？

---

## 1. 实测数据流

调度三档，频率写死在 `main/fc_main.c:82-84`（`0d839d4` 把 IMU 槽降到 250 Hz，
`49199c7` 把空速轮询与 bridge pump 移到控制槽）：

| 槽 | 频率 | 内容（`fc_main.c`） | 产出 |
|---|---|---|---|
| `imu+attitude` | 250 Hz | `sensorBusProcessImu` → `imuPoll` → `attitudeUpdate` | IMU 样本、姿态 |
| `sensor-slow` | 50 Hz | `sensorBusProcessSlow` | 气压计状态机、磁力计样本 |
| `control+console` | 100 Hz | 空速 MSP 泵 → `fcBridgeProcess` → 校准 → `fcBridgeGetChannels` → `failsafeUpdate` → `attitudeGetSnapshot` → `rcModesUpdateActivated` → `fcApplyModeSwitch` → `controlProcess` → `consoleProcess`（:488-552） | 模式、控制设定值、PWM 脉冲、`fc_bridge.s_channels` 副本 |
| `housekeeping` | 10 Hz | GNSS → `navUpdate` → `altitudeUpdate` → `controlSetNavSetpoint` → `crsfTelemProcess` → `sensorBusProcess10Hz`（:562-611） | 导航设定值、遥测 |

采样率与环频率的解耦结论见 `sensor-sampling-loop-decoupling.md`。接口名
`sensorBusProcess500Hz()` 是历史名，实际频率由槽决定。

三条链路的关键点：

- **RC 的快照有两份**：`rx.c` 的 `s_channels`（真源）与 `fc_bridge.c` 的 `s_channels`（100 Hz 拷贝，`fc_bridge.c:177-180`）。
- **跨频率传递只有两处显式新鲜度契约**：IMU 样本 20 ms（`control.c` 头注释）、NAV 设定值 `controlNavSetpointFresh()`（`control.c:382-384`）。其余全靠"上一个槽跑过了"。
- **空速不在控制环内**：`msp_sensor` → `bridge/msp_to_crsf.c` → 遥测。控制链、混控、逻辑条件都读不到它。

---

## 2. 状态所有权

| 状态 | 唯一真源 | 副本 / 影子 | 同步方式 | 风险 |
|---|---|---|---|---|
| RC 通道 | `rx.c s_channels` | `fc_bridge.c s_channels`（100 Hz 拷贝） | `fcBridgeProcess` 按 `lastUpdateMs` 择优 | 诊断路径（CLI `isRangeActive`）读 `rx` 直连，控制路径读 bridge，两者可短暂不一致 |
| 混控规则 | 参数表（持久） | `mixer.c s_mixer`（运行时） | 两条写路径：MSP 直写两份（`mixerRuleSet` → `s_mixer` + `paramSet`）；CLI 写参数后 `mixerReload()`（`console.c:1329-1331`） | **同一状态两个写入口，一致性靠人工保证**（裁定见 §8 Q5） |
| 模式 | `rc_modes.c s_boxMask` | `control.c s_mode` | 每周期 `fcApplyModeSwitch` 派生后缓存 | 派生源与消费点之间隔一档调度 |
| armed | `rc_output.c s_armed` | `control.c s_armedSeen` | 变化时 `controlResetState()` | 只读影子，风险低 |
| failsafe | `failsafe.c s_state` | `rc_output.c s_failsafe` | 请求锁存 `rcOutputSetFailsafeRequest` | 双份状态，靠调用顺序保证一致 |
| 逻辑条件 | `logic_conditions.c s_conditions` | — | — | 单源 |
| 全局变量 | `legacy_config.c globalVariables` | — | — | 单源 |
| 姿态 | `attitude.c` | 快照 `attitudeGetSnapshot` | 每周期取一次 | 单源 |
| PWM 输出 | HAL（`hal_pwm`） | `rc_output.c` 每周期写入 | — | 无回读 |

**结论**：内核不缺状态，缺的是**状态之间的契约**。九个状态里有四个存在副本，且四个副本的同步方式各不相同（拷贝 / 派生 / 锁存 / 人工重载）。

---

## 3. 内核的五条断裂带

| # | 断裂 | 现状（本树） | iNav 7.1.0-RC1 | 影响 |
|---|---|---|---|---|
| K1 | **输入表已存在，单位契约分散** | `main/fc/input_table.c:28` 已有 `int16_t input[INPUT_SOURCE_COUNT]`，混控经 `inputTableGet()` 读取（`mixer.c:180,203-208`）；模式仍读 aux；LC 的 `RC_CHANNEL` 操作数是唯一直接读通道的例外（`logic_condition_engine.c:102-106`） | `INPUT_*` **39 槽**（`flight/servos.h:26-66`）；混控/LC/GVAR 共用一个索引空间，单位见 §10（轴/RC ±500、GVAR ±1000、`INPUT_MAX`=500） | 索引空间已统一；单位差异只写在 §10，未在类型层强制 |
| K2 | 规则与目标绑定 | `mixerRuleSet(index)`，index == 输出（`mixer.c:332-341`） | rule 有独立 `targetChannel`，`servo[target] += input*rate/100`（`servos.c:392`） | 同一舵机不能叠两条规则 |
| K3 | 条件语义不同 | 条件为假 → 整个输出回 neutral（`mixer.c:141-144`） | 条件为假 → `inputRaw = 0`，该规则不贡献（`servos.c:372`） | 单规则等价，多规则不等价 |
| K4 | 无限速、无行程缩放 | `speed != 0` 直接拒绝；输出只 clamp | `rateLimitFilterApply4`（`servos.c:389`）+ `servoParams` rate/min/max（:400+） | 舵机只能线性直通 |
| K5 | 无 adjustment 执行体 | 只有存储（`legacy_config.c:178-186`）与 MSP 读写 | `rc_adjustments.c`：`applyAdjustmentU8/U16/Expo/PID` + `processRcAdjustments()` | 开关不可改增益、不可反轴向 |

扩展面（同样缺，但属于"源/汇"维度）：

| # | 断裂 | 现状 | iNav |
|---|---|---|---|
| K6 | 传感器无 transport 维度 | `sensor_bus.c` 只有 I2C；空速走独立 `msp_sensor` 路径 | `busDevice_t`（`drivers/bus.h:184`）+ `barometer_msp/compass_msp/pitotmeter_msp` |
| K7 | 无 HIL 源 | 无 | `MSP_SIMULATOR 0x201F` + `SIMULATOR_MODE_HITL`，驱动内 override（`gyro.c:513-518`） |
| K8 | 输出只有一个提供者 | PWM 直写（`rc_output` → `pwm_output` → `hal_pwm`） | `servo_protocol` 三元 + `servoWritePtr`（`pwm_output.c:654-672`）+ `io/servo_sbus.c` |
| K9 | 任务周期写死 | 三档硬编码（`fc_main.c:76-78`） | 每任务声明 `desiredPeriod`（`fc_tasks.c:336,366,430-586`），消费点用 `rxIsReceivingSignal()` 等判定有效性 | 扩源时需要改调度器，而不是加 task |
| K10 | rate profile 无状态 | `writeRateProfile()` 直接清零（`msp_fc.c:2342-2345`），注释承认无 expo/rate | `controlRateConfig_t` + `controlRateProfiles[]`（`fc/controlrate_profile.h:29`） | Tuning 页只能读到 0；Adjustment 无可调目标 |
| K11 | 只有一套混控表 | 9 条规则存在参数表里，无 profile 概念；`MSP2_INAV_SELECT_MIXER_PROFILE 0x2080` 未注册 | `mixerProfile_t` 数组（`flight/mixer_profile.h:23-29`）；`currentServoMixer[MAX_SERVO_RULES*MAX_MIXER_PROFILE_COUNT]`（`servos.c:110`）；`BOXMIXERPROFILE` 切换；AT 过渡相位（`mixer_profile.c:145-168`） | 无法按飞行阶段/机型切换；iNav 的 `PIDProfileLinking` 也无处落 |
| K12 | 没有电源模块 | `main/sensors/` 无 battery/power 实现；`MSP2_INAV_SELECT_BATTERY_PROFILE` 接受 0..2 后**直接回 0**（`msp_fc.c:2894-2901`） | `batteryMetersConfig_t` + `batteryProfile_t` 数组（`sensors/battery.h:49-50`，字段见 `battery_config_structs.h:55-145`）；自动检测 profile（`battery.c:372`） | 电压/电流/容量/告警/功率限制全缺；Configurator 的 Power 页无真实状态 |
| K13 | 只有一套 PID | 单个 `pidBank_t`（`msp_fc.h:248-254`） | `MAX_PROFILE_COUNT 3`（`fc/config.h:28`）+ pid profile 数组 | 与 K11 的 `PIDProfileLinking` 耦合，必须同时定义 |

---

## 4. 闭环成立性判定

逐条判定，不靠推断：

| 链路 | 判定 | 证据 |
|---|---|---|
| 姿态环（STAB/NAV）：姿态 → 角环 P → 角速率 PID → 设定值 | **成立** | `control.c:315-341`；`test_control.c` 8 项 `OUTPUT_MODE_STAB` |
| RC Modes：aux 区间 → box mask → 模式 | **成立** | `rc_modes.c:231-268`（OR/AND 两种算子）；`test_rc_modes.c` 覆盖 |
| 多源 RC 仲裁 | **结构成立，只有 1 个源** | `fc_bridge.c:139-176` 按 `lastUpdateMs` 择优；`s_defaultEndpoints` 只注册了 1 个 CHANNELS 端点 |
| LC → 混控门控 | **结构成立，输入断** | `mixer.c:141-144` 调用 `logicConditionGetValue`；但 RC 操作数恒 0 |
| 外部遥测 → 控制 | **不成立，且 iNav 也不成立** | 空速只到 `msp_to_crsf.c`。iNav 的风估计只被 `navigation.c:2267-2275`（自动降落尾风限制）和 `pitotmeter_virtual.c:67-72`（虚拟空速计）消费，`nav_fw.c` 航线驱动不读它 |
| Adjustment → 增益 | **不成立** | 无执行体 |

---

## 5. 目标模型（契约，不含实现）

只定义阶段边界与失败语义。实现层自由（LEDC / MCPTimer / STM32 timer 均可）。

| 阶段 | 输入 | 输出 | 失败语义 |
|---|---|---|---|
| S1 Source | 物理链路（UART / I2C / MSP 帧 / HIL） | 样本 + `valid` + 最后更新时间（对应 iNav 的 `rxIsReceivingSignal` 一类判定） | 单源失效不得拖垮其它源；不可用时报不可用，不回填 0 |
| S2 Input table | 所有源的最新样本 | 统一索引空间（RC 通道 / 稳定化轴 / GVAR / 传感器值） | 索引越界返回"不可用"，不返回 0 |
| S3 State | S2 的相关项 | 模式、armed、failsafe、LC 结果、GVAR 值 | 缺实现必须报不可用 |
| S4 Control | S2/S3 + 姿态 | `controlSetpoint_t` | 姿态过期 → 回 MANUAL |
| S5 Mix | S4 + S2（输入表）+ S3（LC） | 每输出通道的脉冲值 | 规则索引越界 → 拒绝整批或该条，不静默 |
| S6 Output | S5 | 物理输出（PWM / SBUS / 其他） | provider 未注册 → 查询返回不支持 |

**唯一新增的结构是 S2。** 其余五阶段都已存在，只是 S2 现在被拆成三份（混控 4 轴、模式 aux、LC 的坏函数）。

---

## 6. 边界（明确不做）

| 不做 | 理由 |
|---|---|
| LC 驱动模式切换 | iNav 7.1.0-RC1 也没有（`rc_modes.c` 零引用）；标准即"LC 只门控混控与 OSD" |
| 新状态机 | 现有 aux-range 模型与 iNav 同构，够用 |
| 多旋翼电机混控 | 本项目无此目标 |
| 动态内存 / 运行时注册 | 441.5 KiB SRAM，编译期定长 |
| 照搬 STM32 定时器实现 | 硬件差异，只保证 S6 契约 |

---

## 7. 与 iNav 的内核层对照索引

| 层 | iNav 位置 | 本树 | 关系 |
|---|---|---|---|
| 源抽象 | `bus.h:184` `busDevice_t`；`rx/rx.h:64-66` RX_TYPE | `rx.c` 有（唯一做对的一处）；sensor 无 | 部分同构 |
| 输入表 | `flight/servos.h:26-66` `INPUT_*` | `main/control/mixer.h:77-118` + `main/fc/input_table.c`（39 槽） | 已实现，单位见 §10 |
| 混控 | `flight/servos.c:340-410` | `control/mixer.c:129-308` | 形状不同 |
| 条件求值 | `programming/logic_condition.c:918-923` | `fc/logic_conditions.c:154-177` | 名字错 + 覆盖不足 |
| Adjustment | `fc/rc_adjustments.c` | 只有 `legacy_config` | **缺执行体** |
| 输出 | `drivers/pwm_output.c:654-672`；`io/servo_sbus.c` | `rc/rc_output.c` + `pwm/pwm_output.c` | 缺提供者层 |
| HIL | `fc/fc_msp.c:3755+`；`runtime_config.h:24,175-189` | 无 | **缺** |
| 模式 | `fc/rc_modes.c` | `fc/rc_modes.c` | 同构 |
| 混控 profile | `flight/mixer_profile.h:23-29`、`mixer_profile.c` | 无 | **缺** |
| PID profile | `MAX_PROFILE_COUNT 3`（`fc/config.h:28`） | 单套 | **缺** |
| 电源 | `sensors/battery_config_structs.h:55-145` | 无模块 | **缺** |

---

## 8. 已裁定（2026-10-28）

| # | 议题 | 裁定 | 依据 |
|---|---|---|---|
| Q1 | 输入表编号 | 采用 iNav `INPUT_*` **39 槽**，不自定义 | `flight/servos.h:26-66`；本树 `main/control/mixer.h:77-118` |
| Q2 | 条件语义 | 改为"不满足时贡献 0"，不是回 neutral | `flight/servos.c:372` |
| Q3 | 空速/风是否进控制环 | 不进。风估计只服务自动降落尾风限制与虚拟空速计 | `navigation.c:2267-2275`、`pitotmeter_virtual.c:67-72` |
| Q4 | 任务周期 | 不引入新概念；按 iNav 每任务 `desiredPeriod` + 消费点有效性判定 | `fc_tasks.c:336,366,430-586`、`rx.c:376` |
| Q5 | 混控写路径 | 不是"合并成一个入口"。MSP 改为写参数后调用与 `loadCustomServoMixer()` 等价的重载；CLI 保持"写参数、重启生效" | `fc_msp.c:2147`、`cli.c:2001-2042` |
| Q6 | 姿态环 rate/expo | 采用 iNav `controlRateConfig_t`（`rcRate8/rcExpo8` + 多 profile） | `fc/controlrate_profile.h:29`；本树 `msp_fc.c:2342-2345` 目前全零 |

裁定原则：**凡本树自发明、且 iNav 有对应物的，一律废弃本树形状；iNav 没有的，不做。**

---

## 9. 后续顺序（供批准）

1. 修 host 测试构建（3 个 target 缺 `logic_conditions.c`）——没有回归网，任何改动都无法验证
2. S2 输入表（iNav `INPUT_*` **39 槽**，单位见 §10）
3. S5 混控：target/input/rate/speed/condition + 求和 + 贡献 0 语义
4. K11/K13 混控 profile + PID profile（含 `PIDProfileLinking`）
5. K10 rate profile 状态
6. K12 电源模块（`batteryMetersConfig_t` + `batteryProfile_t[]`）
7. K5 adjustment 执行体
8. K1 LC 求值补全（`rxGetChannelValue` + 操作码/操作数）
9. K6/K7/K8 源与汇的扩展面（sensor transport、HIL、servo_protocol）

依赖说明：K12 的 `batteryProfile_t` 携带 `controlRateProfile` 索引，故排在 K10 之后；K13 与 K11 通过 `PIDProfileLinking` 耦合，必须同批定义。

---

## 10. 输入表规格（更正：39 槽）

> 更正（2026-10-29）：本文早前写作 "`INPUT_*` 30 项"，那是把
> `INPUT_MAX = 29` 当成了表长。最后一个枚举值是
> `INPUT_MIXER_TRANSITION = 38`，`INPUT_SOURCE_COUNT` 为 **39**。

枚举在 `main/control/mixer.h:77-118`，与 iNav `flight/servos.h:26-66`
逐值对齐；数组本体是 `main/fc/input_table.c:28` 的
`int16_t input[INPUT_SOURCE_COUNT]`，由 `inputTableBuild()`（`:165`）
在每个混控帧重建。

| 槽 | 枚举 | 单位 | 来源 |
|---|---|---|---|
| 0..3 | `INPUT_STABILIZED_{ROLL,PITCH,YAW,THROTTLE}` | **±500** | MANUAL 取归一化摇杆（Q15），STAB/NAV 取角度/角速率（Q16） |
| 4..7 | `INPUT_RC_{ROLL,PITCH,YAW,THROTTLE}` | **±500** | 微秒帧减中位 1500；本树 AETR：`us[0]`、`us[1]`、`us[3]`、`us[2]` |
| 8..11 | `INPUT_RC_CH5..CH8` | **±500** | 同上 |
| 12,13 | `INPUT_GIMBAL_{PITCH,ROLL}` | — | 恒 0（无相机增稳） |
| 14 | `INPUT_FEATURE_FLAPS` | — | 恒 0（无 flaperon） |
| 15..22 | `INPUT_RC_CH9..CH16` | **±500** | 同上 |
| 23..28 | `INPUT_STABILIZED_*_{PLUS,MINUS}` | **±500** | `constrain(x, 0, 1000)` / `constrain(x, -1000, 0)`（iNav `servos.c:292-297`） |
| 29 | `INPUT_MAX` | **恒 500** | iNav `servos.c:301` |
| 30..37 | `INPUT_GVAR_0..7` | **±1000** | `constrain(gvar, -1000, 1000)`（iNav `servos.c:303-312`） |
| 38 | `INPUT_MIXER_TRANSITION` | **0** | 无 AT 过渡（iNav `servos.c:323`） |

单位契约一句话：**轴与 RC 槽是 ±500，GVAR 是 ±1000，`INPUT_MAX` 恒 500，
`INPUT_MIXER_TRANSITION` 恒 0。** `INPUT_MAX = 500` 与 GVAR 的 ±1000
不是同尺度：前者是"舵机满行程 500 us"的常数，后者是通用变量上限，
混控规则不得假设所有槽同一量程。
