# 候选输出模型与双视图契约（Rev 3）

Status: Rev 3 设计契约（2026-12-26；由 `.sisyphus/plans/candidate-output-inav-alignment.md` 批准；Task 2–5 已实现并完成 host ctest 与三 TARGET 构建验证，见 §9 与 `.sisyphus/evidence/candidate-output-inav-alignment/final/`）
Supersedes: `.sisyphus/plans/candidate-output-all-targets.md` 中关于“动态 claims 跳过候选”“可选 servo 未分配不阻止解锁”“运行时 `rcOutputReconfigurePwm()` 重映射”的语义；以及本文早期方案（Rev 1/2）中“位置式不跳过”“唯一 targetChannel 去重”“运行时刷新输出模型”的语义。

基准与权威：

- iNav 8.0.0：`/home/felix/Downloads/inav`（`CMakeLists.txt:54` `project(INAV VERSION 8.0.0)`）
- iNav Configurator 8.0.1：`/home/felix/Downloads/inav-configurator`（tag `8.0.1`，commit `6f3b20f`）
- 项目硬件/端口事实：`docs/hardware_design.md`、`docs/esp32s3_supermini_platform.md`、`main/targets/*.h`
- 工程规则：`docs/fc/engineering-rules.md`
- 资源分层：`docs/fc/pin-resource-architecture.md`
- 批准计划：`.sisyphus/plans/candidate-output-inav-alignment.md`

平台范围：ESP32-C6 / ESP32-S3 现有三个 TARGET：`FC_C6_GY87`、`FC_C6_NOGYRO`、`FC_S3_GY87`。排除 STM32F401/F411（`stm32f401/` 保留源码，不参与构建，也不作为本模型约束）。

本文规范部分（§1–§7）是实现契约，不是实现记录；不修改代码、TARGET 头文件、配置、CMake、测试、README 或既有文档，不创建提交。实现状态与最终证据见 §9。

## 1. 权威基准、证据分类与核心不变量

### 1.1 证据分类

本文非平凡断言按以下类别标注（依据 `docs/fc/engineering-rules.md` §5）：

| 类别 | 含义 |
|---|---|
| `USER_FACT` | 用户明确给出的决策或约束 |
| `TARGET_FACT` | TARGET 头文件、板级定义、引脚/能力声明 |
| `REFERENCE_BEHAVIOR` | iNav 8.0.0 或本地 fork 源码行为 |
| `IMPLEMENTATION` | 当前项目代码实际行为（只描述现状，不定义目标行为） |
| `PROPOSAL` | 本设计提出的目标设计，未实施 |
| `UNKNOWN` | 缺少证据，禁止猜测 |

### 1.2 核心不变量（`USER_FACT`）

1. **同一次上电内，不接受运行时重新映射分配或重新初始化输出。** 运行期间任何 feature/serial/LED/ADC/mixer/PWM-rate 等变更不得改变已有 S 槽→GPIO、逻辑输出→S 槽或 PWM 初始化；映射相关变化只能在重启后生效。armed 时映射相关写入直接拒绝。
2. **配置变更 + 重启后允许映射变化。** 分配冲突或配置变化导致映射改变时，用户会在 Configurator 映射表核对物理 S-n 对应功能/GPIO，并据此调整接线。映射表必须与启动解析结果一致、可预测。
3. **不引入“锁存”状态。** 同配置同 TARGET 每次上电得到完全相同映射；映射是静态 TARGET 表 + 启动配置快照的确定性纯函数。当前周期 active snapshot 不是持久化 latch，不存储映射字段。
4. **S-n 是 TARGET 输出槽，不是逻辑混控索引。** `S1..SN` 对应 TARGET 候选表输出槽（本项目 `S-n ↔ VTimer-n` 一对一）；`Motor N`/`Servo N` 是混控逻辑输出功能标签。
5. **`servoMixer.targetChannel` 是逻辑 servo 目标索引**，不是混控条目索引；多条 rule 可共用同一目标并累加；servo span 内无 rule 的 gap 也占输出位置，不压缩；gap 无规则累加，脉宽按 iNav/现有实现的 servo middle（`middle + 0`；iNav `servos.c:452`、项目 `mixer.c:336`），不是 constrain-min/端点。
6. **VTimer 用途模型**：每个 S 槽一个虚拟 timer，允许用途为 MOTOR/SERVO/LED；用途锁定只约束该 S 槽自身，不扩散到其它 S。ESP32 不复刻 STM32 同 timer CH/AF 限制；真实 LEDC/MCPWM 通道/频率分组仍由 HAL/frequency validator 校验。
7. **iNav 用途分类**：`MOTOR|SERVO` 等价 `TIM_USE_OUTPUT_AUTO` 能力；LED 仅 LED 候选 pin；未来 SoftSerial/SoftSPI 等消费者如实现，占用其 S 槽并使其在占用期间不可作 motor/servo 输出。
8. **解锁禁止**：`ARMING_DISABLED_PWM_OUTPUT_ERROR` 在 motor 或必需 servo（含 gap）无法分配/初始化时置位，含 `unassignedServoCount > 0`、频率/HAL init 失败；纯 LED/SoftSerial 独立失败不置位，除非导致 motor/servo 可用槽不足。
9. **不复刻旧错误**：不按唯一 target 去重压缩；不把可选 servo 未分配当作可解锁；不在运行时 `nextFreeSourceS()`/重解析/重初始化；不删启动期 claims。
10. **不新增存储面/协议面**：`STORAGE_VERSION=36`、参数表/PG block/字段顺序不变；不新增持久化映射/candidate 字段、MSP 字段/命令、CLI `resource candidates`。`resource` 仍只显示启动 active 已分配功能。

### 1.3 iNav 基准事实（`REFERENCE_BEHAVIOR`）

- `servoMixer_t.targetChannel`：`/home/felix/Downloads/inav/src/main/flight/servos.h:128-136`；`servos.c:405-428` 同目标多 rule 累加。
- 起点/跨度与 gap 脉宽：`servos.c:152-176` 计算 min/max；`202-209` `getServoCount = 1 + max - min`；`252-274` `writeServos()` 从 min 到 max 顺序 `pwmWriteServo(servoIndex++, ...)`；gap 占位不压缩；`servos.c:452` 先 `servo[i] += servoParams(i)->middle`，`:459` 再 `constrain(servo[i], min, max)`，空 gap（`servo[i]==0`）输出 **middle**。项目 `mixer.c:336` `mixerConstrain(param->middle + scaled, min, max)` 同样使 gap 输出 middle；现有 `test_mixer.c:247,800` 固化此行为。
- 启动分配/过滤：`pwm_mapping.c:313-364` 按 `timerHardware[]` 顺序过滤冲突后顺序取 motor/servo；`425-484` 初始化 servo；`pwm_output.c:693-700` 绑定 `timServos[idx]` 到 `servos[idx]`。这是启动期行为，不是运行时映射。
- timer claims/使用：`pwm_mapping.c:150-175`、`260-270`；`timer.h:107-123`。
- 解锁禁止位：`runtime_config.h:47`；`fc_init.c:499-504,890-895,1557-1562`；错误枚举 `pwm_mapping.h:62-69`；失败源 `pwm_mapping.c:387-501`。
- Configurator 8.0.1 解析：`tabs/mixer.js:85-165`、`js/outputMapping.js:60-211`、`js/msp/MSPHelper.js:1431-1444`、`js/servoMixerRuleCollection.js:121-141`（`getUsedServoIndexes` 返回 min..max 全跨度，含 gap）；iNav `fc_msp.c:1588-1630` 输出映射枚举非 PPM/PWM 输入 timerHardware；`0x210D` entry = `{timerId u8, usageFlags u32, pinLabel u8}`。

## 2. Active view / Config view 双视图契约

### 2.1 双视图定义

- **Config view（可持久化配置视图）**：可被 CLI/MSP/Configurator 读取和写入的持久化配置与其内存镜像。它包括参数表值、`mixerProfiles[]`、`motorProfile`、`systemConfig.current_mixer_profile_index`、`serialConfig`、LED strip feature/pin/config、ADC 通道参数、PWM 协议/频率参数、PG settings。Config view 写入在 armed 时按 §5 被拒绝；disarmed 时按 §5 返回成功并只修改 config view。
- **Active view（本功率周期启动快照）**：启动时从 Config view 一次性冻结的不可变快照，驱动整个功率周期的映射/混控/串口/LED/ADC/PWM 运行行为。运行期任何写入都不修改 active view；只有重启从持久化 config view 重建。
- Active view 不是持久化 latch，不写入 storage；同配置同 TARGET 每次上电由同一确定性纯函数得到相同结果。

### 2.2 Config view owners 与 readback

Config view 的 owner 与读回路径：

| 配置域 | Config view owner | Readback 路径 |
|---|---|---|
| 参数表 | `main/config/param.c` (`s_table` / `paramSet` / `paramSetChecked` / `paramSetFromStorage`) | `paramGet`；CLI `get`/`dump`；MSP config 读取/回显 |
| Mixer 规则/配置 | `mixerProfiles[idx].ServoMixers`、`mixerProfiles[idx].mixer_config`、`motorProfile.mixer`、`systemConfig.current_mixer_profile_index` | `servoMixerGet`/`motorMixerGet`（config-view getters）；CLI `mixer`/`mmix`/`smix`/`mixer_profile`/`dump`；MSP `MSP2_INAV_MIXER`、`MSP2_INAV_SERVO_MIXER`、`MSP2_COMMON_MOTOR_MIXER` 等向 config view 读取 |
| 串口 | `serialConfig`（`main/config/port_config.c`） | `portConfigGetSerialConfig`；CLI `serial`；MSP `MSP2_COMMON_SERIAL_CONFIG`；`portConfigResolve`/`portConfigDescribe` 以 config view 为输入 |
| LED strip | 参数 `feature_led_strip`、strip pin/config（`main/led/led_config.c`） | `paramGet("feature_led_strip")`、MSP/CLI LED 读取、`ledConfigGet`/颜色读取；参数回读显示接受后的新值 |
| ADC 通道 | `vbat_adc_channel`/`current_adc_channel` 参数 | `paramGet`/CLI `get`/`dump`/MSP 参数读取 |
| 速率/协议 | `motor_pwm_protocol`、`servo_pwm_rate`、`motor_pwm_rate` 参数 | `paramGet`；MSP `MSP_FC_ADVANCED_CONFIG` 读取 |
| PG settings | `mixer_config` PG 字段与 battery profile 字段 | CLI `get`/`dump`/`set`；MSP PG 读取 |

Config view 读回契约：disarmed 接受的映射相关写入必须立即在 Config view readback 中显示新值（`paramGet`、CLI `get`/`dump`/`serial`/`smix`/`mmix`/`mixer_profile`、MSP config 读取/保存）；但 active view 仍为旧值。armed 拒绝的写入不改变 Config view 任何字段。

新增 config-view 计数访问器（供 CLI/显示使用，不用于运行时输出计算）：

- `uint8_t servoMixerConfigRuleCount(void)`：按 `mixerProfiles[current_mixer_profile_index].ServoMixers` 的首个 `rate == 0` 终止符统计有效规则数。
- `uint8_t motorMixerConfigRuleCount(void)`：按 `motorProfile.mixer` 的首个 `throttle == 0` 终止符统计有效规则数。

`console.c` 中 config listing/dump 计数使用 config 计数（`console.c:3504,4950,4968,5475,5483` 迁移），`listServoMix`/`mmix`/`smix` 的规则读取继续使用 config getters（`console.c:3302,3349,3377,3407,3504,3510,4950,4968,4977,5475,5483,5484`）。运行时输出逻辑不得使用 config getters/config counts。

### 2.3 Active boot snapshot 字段与消费者

启动快照（Owner 由 `outputConfigMarkBootFrozen()` 冻结前完成填充）：

**`outputBootSnapshot`**（由 `main/pwm/output_model.*` / 输出配置 owner 拥有）：

- 冻结的 `outputCandidatePlan_t` / claims（`s_claims`/`s_claimConflicts` 对应启动解析结果）；
- `bootServoMin/Max/Span/MotorCount`；
- `bootServoPwmRateHz`、`bootMotorPwmProtocol`；
- `bootAdcVbatChannel`、`bootAdcCurrentChannel`；
- `bootLedStripEnabled`、`bootLedStripPin`；
- `bootSerialConfig`；
- mixer 快照字段（`s_bootMixer`，见下）。

**Mixer 快照 `s_bootMixer`**（new static state，由 `main/control/mixer.c` 拥有）：

```text
uint8_t       profileIndex;
mixerConfig_t mixerConfig;
servoMixer_t  servoRules[MAX_SERVO_RULES];
motorMixer_t  motorRules[MAX_SUPPORTED_MOTORS];
```

字段在启动时从已加载 active profile/config 复制：`systemConfig.current_mixer_profile_index`、`mixerProfiles[idx].ServoMixers`、`mixerProfiles[idx].mixer_config`、`motorProfile.mixer`。

Active runtime readers 切换到快照：

- `mixerActiveRules()` 返回 `s_bootMixer.servoRules`；
- `mixerLoadTable()`、`mixerGetRequiredServoOutputs()`、`motorMixerRuleCount()`、`mixerGetRequiredMotorOutputs()` 使用快照规则/计数；
- `mixerApply()` 使用 `mixerActiveRules()`/`mixerLoadTable()`；
- `mmixApply()` (`mixer.c:532-783`) 读取 `s_bootMixer.motorRules` 作为电机系数（`680,736,756`）、`s_bootMixer.mixerConfig.motorstopOnLow`（`600`）、`s_bootMixer.profileIndex`（`585`）；
- `motorYawMultiplier()` (`mixer.c:472-480`) 读取 `s_bootMixer.mixerConfig.motorDirectionInverted` 与 `s_bootMixer.profileIndex`；
- `mixerRefreshConfig()` (`mixer.c:391-441`) 使用 `s_bootMixer.profileIndex`；
- `mixerUpdateStateFlags()` 读取 `s_bootMixer.mixerConfig`；新增 `mixerActivePlatformType()` 从 `s_bootMixer.mixerConfig.platformType` 读取，并在 `control.c:442-448` 使用；
- `rcOutputThrottleIndex()` (`mixer.c:871-880`)、`rc_output.c` count/need queries、启动期 `output_model.c:240,271` 均为 active-snapshot consumers；
- `servo_autotrim.c:122,427`（原读 `servoMixerGet`）切换到 `mixerActiveServoRuleGet()`；`servo_autotrim.c:226,471` 使用 `mixerLoadTable()`（现为快照）；
- `mixerApply()` 的 gap 路径保持：无规则 target 的 `scaled == 0`，`mixerConstrain(param->middle + scaled, min, max)` 输出 servo middle；不得把 gap 改为 constrain-min/端点；
- Battery profile 的 `throttleIdle`/`throttleScale`、pulse-range、servo-param 值由 `mixerRefreshConfig()` (`mixer.c:409-412`) / `legacyMinCommandUs/legacyMaxThrottleUs` 读取，属于 **non-mapping live settings**，可在运行时改变脉冲缩放但不重映射槽位、不重初始化 PWM。

Config view 读写：

- `servoMixerGet`/`motorMixerGet` 保持 **config-view getters**（读取 `mixerProfiles`/`motorProfile`）；
- `servoMixerSet`/`motorMixerSet` 写入 config view（带 §5 owner guard），不修改 `s_bootMixer`；
- `handleCommonMotorMixerSet` (`msp_fc.c:1585-1605`) 调用受 guard 的 `motorMixerSet`，不得直接写 `motorProfile.mixer[index]`；`handleInavServoMixerSet`/`handleSetServoMixRule` 调用受 guard setters；`handleSelectMixerProfile`/`handleInavMixerConfigSet` 在 config mutation 前调用 guard；
- 修订后的精确命令标识（不得使用不存在的 `0xF3` 或 `MSP2_INAV_SET_MOTOR_MIXER`）：`MSP2_COMMON_SET_MOTOR_MIXER 0x1006`、`MSP2_INAV_SET_MIXER 0x2011`、`MSP2_INAV_SELECT_MIXER_PROFILE 0x2080`、`MSP_SET_SERVO_MIX_RULE 0xF2`、`MSP2_INAV_SET_SERVO_MIXER 0x2021`；所有对应写路径均按 §6 的 owner guard/atomic 语义处理；
- Config view 的 `systemConfig.current_mixer_profile_index` 保持用于 CLI/MSP 读取（`msp_fc.c:1403,1430,1948`、`console.c:2031-2044`）与 config 写入（`mixer.c:182,484`；`msp_fc.c:1533,1549`）；active readers 使用 `s_bootMixer.profileIndex` (`mixer.c:79,89,396,474,585`)；
- `mixerConfigParamsStore()` (`mixer.c:482-494`) 只写 config view，绝不更新 active snapshot。

**Serial 快照**：

- `s_bootSerialConfig` 在 storage load 后复制；`s_bootPortCfg` 复制启动解析的 `portCfg`（`fc_main.c:1908-1914`）；
- 运行时 serial/UART/provider/bridge/rx/telemetry/port usage 读取 active accessors `portConfigActive()`/`serialConfigActive()`（返回 `s_bootSerialConfig`/`s_bootPortCfg`）；
- Config view `serialConfig` 用于 `portConfigResolve`/`portConfigDescribe`、MSP serial config 读取、CLI `serial` 读取/保存；
- `portConfigApplyPort`/`portConfigApplySerialConfig` 计算 prospective claim/mapping-impact helper `serialConfigAffectsOutputMapping(candidate)`（比较 candidate claim mask 与 active boot snapshot：按 function/provider/mode 的 UART TX/RX claims；以及 active serial snapshot 差异），并在 mutate 前调用 `outputConfigRuntimeAllowed(affectsMapping, outputConfigIsArmed(), &reason)`；
- armed + affectsMapping -> reject，不 mutate；
- disarmed + affectsMapping -> 接受 config view：validate、`serialConfig = candidate`、刷新 config-view pin plan/mirrors，返回 true；**不调用** `s_runtimeApply`，不改变 active serial snapshot/claims/output plan/HAL；CLI `serial`/MSP config read 显示新 config，runtime ports 仍为启动 active；
- `!affectsMapping` -> 允许现有 runtime 行为：更新 config view 与 `s_bootSerialConfig` active view（mapping-neutral），调用现有 `s_runtimeApply`（保留非映射 live rebind），不改变 output mapping；armed 时 mapping-neutral 现有行为保持；
- 删除 `rcOutputReconfigurePwm` call；绝不 `outputModelRefresh()`。

**LED 快照**：

- Active boot feature/pin：`s_bootLedStripEnabled`/`s_bootLedStripPin`，用于 `ledConfigFeatureEnabled()`/runtime effect/claim-owned queries；
- Config view：`feature_led_strip` 参数、strip pin/config 参数，由 `paramGet`/MSP/CLI 读取；
- `ledConfigSetFeatureEnabled`、`ledConfigSetStripPin`、`ledConfigApplyStrip` 及 rollback 路径：若 prospective 变更会改变 candidate claim/pin mapping -> 调用 guard；armed 拒绝（返回 `false`）；disarmed 更新 config view/param 并返回成功，**不得** `ledStripInit/Deinit`、改变 active mirror/claim、调用 `outputModelRefresh()` 或 `rcOutputReconfigurePwm()`；active LED hardware/plan 保持不变直到重启；
- 无 candidate-claim 影响（例如 length/effect/brightness、S3 GPIO48 non-candidate 无 claim）允许现有 live 行为；任何路径不得调用 PWM reconfigure；
- 状态 LED 引脚是静态排除，不进入 candidate claims；`feature_status_led` 与 beeper 属 non-mapping live（`feature_config.c` 删除 `rcOutputReconfigurePwm()` call）；未来 candidate 影响 guard 路径标记 `DEFERRED`。

**ADC 快照**：

- `sensors/adc.c` 的 `selectedChannel` 使用启动 active ADC 通道值；
- `console.c:6068-6070` / `port_config.c` resource usage 使用 active snapshot 的 claim-owned pins；
- Config view ADC 参数由 `paramGet`/CLI/MSP 读取；
- ADC 参数写入经 §2.5 param guard；运行时不刷新 ADC claim。

**Feature config**：

- `main/beep/feature_config.c` 删除 `rcOutputReconfigurePwm()` call at `121-126`；status/beeper 为非映射 live；若未来影响 candidate 则必须走 guard 路径（文档记录 `DEFERRED`）。

**PWM 启动初始化**：

- `pwm_output.c:249` 的 `outputModelRefresh()` 删除；`startHal()` 读取冻结 boot plan；
- `pwmOutputInit()`/`halPwmInit()` 只在启动时调用一次；
- `pwm_min_us`/`pwm_max_us` 范围 live 行为属 non-mapping，保持允许；
- `motor_pwm_protocol`/`servo_pwm_rate` 变更只在 config view 保留到重启；运行时不调用 `pwmOutputInit()`、不改变 active plan 频率。

### 2.4 启动快照捕获顺序与 boot-freeze

严格启动顺序（所有 TARGET）：

1. `storageLoad()` 及现有启动期 config 应用完成：`mixerUpdateStateFlags()`、`rcModesRebuildActiveBoxes()`、`featureConfigInit()`、LED/port init（含 `fc_main.c` 现有顺序）。
2. 在 `rcOutputInit()`/PWM init 之前，复制不可变 active 输入快照：`s_bootMixer`、serial、LED、ADC、rates、protocol；根据持久化配置计算启动 claims；调用一次启动 resolver 得到冻结 plan（含 invalid/partial 结果）。
3. `rcOutputInit()` 尝试一次 PWM HAL 初始化；失败非致命（见 §4）。
4. 此后、CLI/MSP runtime service 之前，无条件调用 `outputConfigMarkBootFrozen()`（即使 `rcOutputInit()` 返回 false）。
5. `outputModelPlan()` 返回冻结 plan；对测试暴露 boot-only resolver（无 runtime refresh API）。

`pwm_output.c:startHal()` 必须使用冻结 plan，不得调用 `outputModelRefresh()`。

### 2.5 集中写 guard 机制

新增共享模块 `main/config/output_config_guard.h/.c`，精确 API：

```c
bool outputConfigRuntimeAllowed(bool affectsMapping, bool armed, const char **reason);
bool outputConfigIsArmed(void);              // wraps weak rcOutputIsArmed(); false if absent
bool outputConfigIsBootFrozen(void);
void outputConfigMarkBootFrozen(void);       // boot init only; called after snapshot capture
#if OUTPUT_MODEL_TEST_HOOKS
void outputConfigTestSetBootFrozen(bool frozen); // reboot simulation/tests
#endif
```

规则：

- `affectsMapping == false` -> `outputConfigRuntimeAllowed` 返回 `true`（无论 armed）；
- `armed && affectsMapping` -> 返回 `false`，`reason = "Output mapping changes require disarmed configuration and reboot"`；
- `!armed && affectsMapping` -> 返回 `true`（caller 只提交 config view，不改变 active view）；
- `!outputConfigIsBootFrozen()` -> 允许（boot/storage init 绕过）；
- guard 只有在 `outputConfigMarkBootFrozen()` 之后生效（位于快照捕获之后）；测试用 `outputConfigTestSetBootFrozen()` 模拟重启。

**Param 集中 guard**（`main/config/param.c`）：

```c
typedef bool (*paramRuntimeGuard_t)(const char *name, int32_t in, const char **reason);
```

- 提供 setter；`paramSet()` 与 `paramSetChecked()` 在 validation 之后、store 之前调用 guard；
- `paramSetFromStorage()` 与 `paramSetU32Bits()` 的 storage 路径绕过 guard；
- `storeParam` 保持 low-level；仅 public runtime `paramSet`/`paramSetChecked` 调 guard；guard 在 boot frozen 后安装；
- `outputParamRuntimeGuard` 按 prospective value 精确分类以下 mapping-affecting params：`feature_led_strip`、`vbat_adc_channel`、`current_adc_channel`、`motor_pwm_protocol`、`servo_pwm_rate`、`motor_direction_inverted`；不改变 boot claim mask/protocol/rate grouping/mixer config snapshot 的值返回 `affectsMapping=false`；未来 mapping-sensitive params 必须扩展该表并加测试；
- armed + affectsMapping -> false + reason；disarmed + affectsMapping -> true 并 store config view（active snapshot 不变）；owners 不得做 live apply/refresh/init；
- `cmdSet`（`console.c:4566-4675`）走 `paramSetChecked`，因此受 guard；`cmdFeature`/`featureNameSet` LED path 走 `paramSet` 受 guard；`setParameterValue` MSP（`msp_fc.c:3194-3223`）走 `paramSet` 受 guard。

**Owner guards**：

- `servoMixerSet`/`motorMixerSet`/MSP/CLI mixer/profile/mixer config/PG mixer keys：mutate 前调用 `outputConfigRuntimeAllowed(true, outputConfigIsArmed(), &reason)`；armed 拒绝；disarmed 只写 config view（不更新 snapshot、不调用 `mixerUpdateStateFlags`/`rcModesRebuildActiveBoxes`/`loadCustomServoMixer`）；boot 通过 `!outputConfigIsBootFrozen()` 绕过；
- serial config paths：`outputConfigRuntimeAllowed(affectsMapping, ...)`；armed 在 assign 前拒绝；disarmed affected 只写 config view 并跳过 `s_runtimeApply`；unaffected 保持现有 live rebind 且更新 active serial snapshot；
- LED feature/pin paths：`outputConfigRuntimeAllowed(affectsClaim, ...)`；armed 拒绝；disarmed affected 只写 config view/无 init/deinit；unaffected 保持 live；
- ADC 参数路径经 param guard；
- PG settings：`console.c:pgSettingSetValue:2427-...` 对 mixer config keys 调用 mixer guard；armed 在 mutation 前拒绝；disarmed 只 mutate config view，不调用 `mixerUpdateStateFlags()`/state/rebuild；boot 绕过；
- boot/storage 参数写入不得被 guard 阻断（`paramSetFromStorage` 仍可加载）。

### 2.6 运行时 remap/reinit 移除

- 移除所有 `rcOutputReconfigurePwm()` callers：`port_config.c:776-778`、`led_config.c:163-165,189-191,217-219,303-307`、`feature_config.c:121-126`；
- `rcOutputReconfigurePwm()`（`rc_output.c:754-772` 及 weak stub 1251）成为 side-effect-free stub，始终返回 `false`，绝不调用 `rcOutputApplyPool`/`pwmOutputInit`/`outputModelRefresh`；
- 移除所有运行时 `outputModelRefresh()` calls（测试迁移到 boot resolver；`test_console.c:454,3562`、`test_nogyro_led.c:214..` 等）；`pwm_output.c:249` 使用冻结 plan；
- `rcOutputApplyPool()`（`rc_output.c:391-412`）只在启动期由 `rcOutputInit()` 调用；自身不得调用 `pwmOutputInit()`（单次 HAL init 在 `rcOutputInit`）；无 runtime 路径；`fc_main.c:2011-2016` halt loop 删除，boot 在 `rcOutputInit()` false 时继续；
- 运行期禁止调用 `mixerUpdateStateFlags()`、`rcModesRebuildActiveBoxes()`、`loadCustomServoMixer()` 或 `mixerConfigParamsStore()` 来更新 active snapshot；这些只在 boot/snapshot init 或显式测试 reboot hook 执行；运行期也不得调用 `pwmOutputInit()`/`halPwmInit()` 或任何 live output remap。

## 3. 启动期节点解析语义

### 3.1 候选描述符、VTimer 与 allowedUsage

`outputCandidateDescriptor_t` 新增：

```c
uint8_t  virtualTimer;  // 0-based == sourceS，S-n ↔ VTimer-n 1:1
uint16_t allowedUsage;  // OUTPUT_CANDIDATE_USE_MOTOR=1<<0, USE_SERVO=1<<1, USE_LED=1<<2
```

- `OUTPUT_CANDIDATE_USE_MOTOR = 1u << 0`、`OUTPUT_CANDIDATE_USE_SERVO = 1u << 1`、`OUTPUT_CANDIDATE_USE_LED = 1u << 2`；
- 候选顺序/数量沿用 TARGET 静态表，不新增/猜测引脚；`S-n ↔ VTimer-n` 固定 1:1，`virtualTimer == sourceS == table index`；
- TARGET 表（`TARGET_FACT` + `PROPOSAL`）：
  - `FC_C6_GY87`：12 条目，pin 顺序 `20,19,18,14,9,0,1,8,5,4,6,7`；全部 `MOTOR|SERVO`；index 7（S8 GPIO8）额外 `LED`；状态 LED GPIO15 与 I2C GPIO2/3 静态排除；UART0 GPIO16/17 不在表；
  - `FC_C6_NOGYRO`：14 条目，pin 顺序 `20,19,18,14,9,0,1,8,5,4,6,7,2,3`；全部 `MOTOR|SERVO`；index 7（S8 GPIO8）额外 `LED`；GPIO15 静态排除；GPIO2/3 为普通 PWM（`MOTOR|SERVO`）；UART0 不在表；
  - `FC_S3_GY87`：7 条目，pin 顺序 `9,10,11,12,13,8,7`；全部 `MOTOR|SERVO`；无 LED 候选（GPIO48 不在表）；I2C GPIO3/4 静态排除；无状态 LED；
- ESP32 不复刻 STM32 timer/CH/AF 限制；真实 LEDC/MCPWM 频率分组校验在 §3.6。

### 3.2 从持久化 config view 计算启动 claims

启动时根据持久化配置计算 `claims[OUTPUT_CANDIDATE_CAPACITY]`（保留在 resolver input 中）：

- UART：按每个 active port 的 function/provider/mode 计算 TX/RX claims（现有 helpers：`portFunctionFromMask`、`portConfigMaskProvider`、`portConfigCommMode`；duplex 占 TX+RX，half-duplex 占 TX+RX，simplex RX 只 RX，simplex TX 只 TX；目标引脚必须在候选表内）；
- LED strip：`feature_led_strip` 启用且 `TARGET_LED_STRIP_GPIO` 在候选表内时 claim 该 candidate pin；
- ADC：`vbat_adc_channel`/`current_adc_channel` 每个非 0 通道在相应 pin 定义时 claim 该 candidate pin；ADC 通道 out of range 或无 pin 时保留启动 adapter 错误（现有 `"ADC channel out of range"`/`"ADC channel has no pin"`）；
- 状态 LED/I2C 是静态排除，不产生额外 claims；
- Claims 只在启动期从持久化 config view 计算一次；snapshot 不可变；无 runtime refresh；`nextFreeSourceS()` 的运行时路径删除；claims filter 只在启动解析。

### 3.3 启动过滤 + 紧凑（`USER_FACT`）

- 启动期允许按 iNav `pwmBuildTimerOutputList` 语义过滤被占用（claims 非 FREE）或 `allowedUsage` 不允许的候选，并按 TARGET 顺序紧凑选槽；这就是本契约的启动 compaction；
- 运行时绝对不重算/不迁移/不重解析；运行期不得改变 S 槽→GPIO、逻辑输出→S 槽或 PWM 初始化；
- 不引入持久化 mapping/latch；配置变化或冲突导致映射变化，只能在重启后由 config view 重建，用户按 Configurator 映射表核对与改线；
- 同配置同 TARGET 每次上电必须完全相同；重跑 resolver 幂等；任何运行期写入不得影响 active plan/claims。

### 3.4 Resolver 公式、gap 与 `hasRule`

Resolver `outputCandidateResolve(input, plan)` 是纯函数（不读 TARGET/storage/GPIO）。启动 adapter 传入 `table`、`claims`、`motorRequested`、servo rules 等。

**输入校验（精确）**：

- `input == NULL` 或 `input->table == NULL` -> zero `plan`，写 `plan->error = "invalid input"`，返回 false，不部分分配；
- `input->servoRuleCount > OUTPUT_CANDIDATE_MAX_SERVO_RULES` -> zero `plan`，`"servo rule count exceeds capacity"`，返回 false；
- 任一 `servoRuleTargets[i] >= OUTPUT_CANDIDATE_MAX_SERVO_TARGETS` -> zero `plan`，`"servo targetChannel out of range"`，返回 false；
- table count > `OUTPUT_CANDIDATE_CAPACITY`/descriptors NULL 保留非法表拒绝（现有 `"candidate table exceeds capacity"`）；
- adapter 的 ADC channel 越界/无 pin 保留现有错误字符串。

**需求公式**：

- Servo 有效规则使用 first `rate == 0` terminator 语义（`mixerLoadTable()`；iNav `servos.c:158-166`）；
- 无有效 servo rules：`min = 0, max = 0, span = 0`；
- 有有效 rules：`min = min(rule.targetChannel)`，`max = max(rule.targetChannel)`；
- `servoRequested = span = 1 + max - min`；duplicate targets 合法（同 target 多 rule 累加）；gap targets 计入 span；
- `motorRequested = motorMixerRuleCount()`（first `throttle == 0` terminator，`mixer.c:120-129`）；
- 目标 `min..max` 按 ordinal `j = 0..span-1` 对应逻辑 target `min + j`。

**单次扫描分配**：

- 严格单次遍历 `sourceS = 0..table.count-1`，TARGET 顺序；
- candidate usable for domain iff `sourceS < table.count`、`claims[sourceS] == FREE`、`(allowedUsage & domainBit) != 0`；
- 取前 `motorRequested` 个 motor-usable candidates；随后在**同一扫描**继续取前 `servoRequested` 个 servo-usable candidates（不回溯、不第二遍扫描、已选槽不移位/不重排）；
- 选中槽按 sourceS 升序写入 `plan.outputs[]`；`hardwareChannel` 为 dense `0..activeCount-1`；`sourceS`/`virtualTimer` 保留固定物理 S 身份；
- 总选中数必须 `<= OUTPUT_CANDIDATE_MAX_ACTIVE`（12）；若 required total 会超过 cap，选到 cap 为止，剩余报告为缺少（`motorMissing` / `unassignedServoCount`），不重定位已选槽；
- M 个 motor 后接 servo span（含 gap）：`selectedTotal = motorAssigned + servoAssigned`。

**Span/gap 槽写入**：

- servo ordinal `j = 0..span-1` 对应 target `min + j`；每个选中 servo 槽填充 `plan.outputs[]`（domain `OUTPUT_CANDIDATE_DOMAIN_SERVO`），并写 `plan->servoSourceS[target] = sourceS`；
- 有有效 rule 的 target -> `output.hasRule = true`；
- gap（span 内无有效 rule 的 target）-> 仍占 active/output 槽，`output.hasRule = false`；`output.targetChannel = min + j`；
- 所有 consumers 必须绑定/写入所有选中的 servo 槽（含 gap）：`rcOutput` 绑定 `servoSourceS[min..max]`；gap 脉宽经现有 `mixerApply` 的 zero/no-rule 路径 `param->middle + 0` => **servo middle**（iNav `servos.c:452,459`；项目 `mixer.c:336`；保留 `test_mixer.c:247,800`）；任何 consumer 不得跳过/丢弃 `hasRule=false`；`hasRule` 仅用于诊断/测试；不得改 gap 脉宽为 constrain-min/端点；
- NOGYRO 的 S13/S14（`sourceS >= 12`）可在总 active 输出 <=12 时被选中；不特殊拒绝；
- `sourceS` 与 `hardwareChannel` 可不同（如 claims 过滤后 `hardwareChannel` dense，`sourceS` 固定物理身份）。

**结果字段与失败语义**：

- `plan->servoRequested = span`；
- `plan->servoAssigned` = 已分配 servo 位置数量（含 gap）；
- `plan->unassignedServoCount = span - servoAssigned`；
- `plan->motorMissing = motorAssigned < motorRequested`；
- plan error 报告缺少 motor/servo/active-cap/frequency 详情；短少/频率失败时仍填充 partial plan 并返回 false；
- 任何输入校验失败返回 false 且 plan 为零（不部分分配）；
- 频率校验在 dense selected `outputs[]` 上按 hardwareChannel 顺序执行，失败同样返回 false 并保留错误。

### 3.5 启动 resolver 可重复性

- Same persisted config + same TARGET => identical plan/claims/outputs/error every boot；
- Called once at boot after snapshot capture；no runtime resolver call；tests may invoke boot-only resolver multiple times to prove determinism，但不得在 runtime 通过 refresh/reconfigure 重新计算；
- No persisted mapping/latch fields；storage schema unchanged。

### 3.6 频率校验

- 保持现有 `outputCandidateValidateFrequency()`：LEDC 通道（outputs[0..5]）最多 4 个不同 period groups；MCPWM 通道（outputs[6..11]）每 3 个共享一个 operator period；零频率/非法 period 拒绝；`activeCount > 12` 拒绝；
- 频率分组失败整组拒绝（不改引脚规避）；VTimer 语义不与 LEDC/MCPWM frequency groups 混淆；不复刻 STM32 timer caps。

## 4. MSP / Configurator 映射契约

### 4.1 数量、宏与缓冲区

- 将 `MSP_FC_OUTPUT_MAPPING_COUNT` 的 candidate 分支改为 `TARGET_OUTPUT_CANDIDATE_COUNT`（`FC_C6_GY87=12`、`FC_C6_NOGYRO=14`、`FC_S3_GY87=7`）；legacy 分支保留 `TARGET_PWM_CHANNELS`；
- `outputMappingCount()` 移除 activeCount clamp，candidate target 始终返回 `TARGET_OUTPUT_CANDIDATE_COUNT`（N）；
- `MSP_PORT_OUTBUF_SIZE = 1024`，验证 `1024 > 14 * 6 = 84`；`0x210D` 最大响应 84 bytes，`0x200D` 28 bytes，`0x200A` 14 bytes。

### 4.2 Entry 字段、flags、pinLabel

每个 payload 的 entry 数 `N = TARGET_OUTPUT_CANDIDATE_COUNT`。

- `timerId = sourceS`（0-based fixed candidate index，即 S1=0）；不得泄漏 `hardwareChannel`/`activeCount`；
- `pinLabel = (candidate.pin == TARGET_LED_STRIP_GPIO) ? 1 : 0`；`FC_C6_GY87`/`FC_C6_NOGYRO` 的 S8 GPIO8 -> 1；`FC_S3_GY87` 无 candidate GPIO48 -> 全 0；
- Usage flag constants（iNav）：`MOTOR = 0x04`、`SERVO = 0x08`、`LED = 1 << 24 = 0x01000000`、`AUTO = 0x0C`；
- 分类：
  1. active assigned motor：`0x00000004`；
  2. active assigned servo（rule-backed 或 gap）：`0x00000008`；
  3. enabled LED strip claimed candidate（GY87/NOGYRO S8）：`0x01000000`（label 仍按 pin）；
  4. remaining available unassigned candidate（claims FREE、allowedUsage 可作 motor/servo、未 selected active）：`0x0000000C`；
  5. other occupied/unusable unassigned candidate（UART/ADC claim 或 allowedUsage 不含 motor/servo）：`0x00000000`；
  6. required missing output 没有 S entry；由 plan/arming error 报告；
- Gap slot 属于 active assigned servo（0x08），不是 unassigned/missing。

### 4.3 Entry 顺序

N entries 顺序：

1. active outputs 按 selection order（ascending sourceS；motor 后接 servos，来自单次扫描）；
2. remaining available unassigned candidates 按 sourceS 升序（`0x0C`）；
3. active LED strip claimed candidate（`0x01000000`）（当前 TARGET 最多一个）；
4. all other occupied/unusable candidates 按 sourceS 升序（`0x00`）。

Zero-flag group 4 放在 flagged groups 之后，使 Configurator 8.0.1 解析 N 条时先消耗 active+remaining available+LED；当存在任何 flagged entry 时 `getFirstOutputOffset() == 0`；无 zero-flag 穿插。

### 4.4 零需求 / LED / occupied 情况

- **Zero mixer demand**：仍输出完整 N entries；无 active outputs；available candidates 为 `0x0C`；若 LED strip enabled 且 candidate 存在，LED 条目 `0x01000000`；occupied candidates 为 `0x00`（排在最后）；不得返回空 0-byte payload；
- **LED enabled**：claimed candidate entry 为 `0x01000000`，在 group 3；若 LED disabled 且该 candidate free/allowed，则为 remaining available `0x0C`（若 selected active 则 motor/servo flag）；若被其它 claim 占用则为 `0x00`；
- **occupied**：UART/ADC claim 或 allowedUsage 不足的 candidate 为非 active 的 `0x00`，按 sourceS 升序放最后；
- **shortage**：缺的 required output 无额外 S entry（N 仍固定）；plan error/arming 报告缺少；
- **NOGYRO S13/S14**：若总 active <=12 可被选中为 active flag；否则仍在 N entries 中按可用/占用分类；
- **S3**：无 LED candidate，全部 pinLabel=0；N=7。

### 4.5 Payload layouts

- `MSP2_INAV_OUTPUT_MAPPING (0x200A)`：N × u8 `flags & 0xFF`（LED-only 的 low byte = `0x00`；值可为 `0x04/0x08/0x0C/0x00`）；
- `MSP2_INAV_OUTPUT_MAPPING_EXT (0x200D)`：N × `{ timerId=sourceS u8, flags low u8 }`；
- `MSP2_INAV_OUTPUT_MAPPING_EXT2 (0x210D)`：N × `{ timerId=sourceS u8, usageFlags u32 LE (LED=0x01000000), pinLabel u8 }`（6 bytes/entry）；
- 不新增 fields/commands/CLI 命令。

### 4.6 Configurator 8.0.1 JS 契约后果

依据 `/home/felix/Downloads/inav-configurator`：

- `tabs/mixer.js:85-165`、`js/outputMapping.js:60-211`、`js/msp/MSPHelper.js:1431-1444`、`js/servoMixerRuleCollection.js:121-141`（`getUsedServoIndexes` 返回 min..max 全跨度，含 gap）；
- `getOutputTable` 将 motor/servo rows 标注；`0x0C` rows 在 counts 消耗后显示为 `-`；
- LED entry 仅在其 row 时 `servosToGo > 0` 才标 `Led`，否则 `-`；header 通过 pinLabel 显示 `/LED`；
- `0x00` occupied rows 被解析但不计数/不渲染；无 zero-flag 穿插；visible S column 是 Configurator 的列序，`(Timer sourceS+1)` 是用于 GPIO 映射的固定物理 S identity；
- goldens/tests 必须覆盖：三个 TARGET 完整 N bytes（default claims、no claims、motor/servo only、duplicate/gap/multiple targets、min offset、shortage missing no entry、LED enabled/disabled、zero mixer demand、NOGYRO S13/S14 fallback、S3 no LED、occupied 0x00 tail ordering、count/first-offset）；模拟 Configurator `getOutputCount`/`getFirstOutputOffset`/`getTimerMap`/`getOutputTable`，保存实际 rows/functions/dashes；不得声称 browser/hardware 已验证。

### 4.7 `MSP2_INAV_TIMER_OUTPUT_MODE` (0x200E) no-op

- 当前行为：`dataSize == 0` -> empty ACK（返回 0）；任何非空 request -> 拒绝（`-1`）；`handleTimerOutputMode`（`msp_fc.c:3512-3518`）不应用任何 mapping；
- 明确 out of contract；timer per-timer override clicks 不 remap；保留该 no-op 行为，不新增功能；测试保持 no-op 断言。

### 4.8 `resource` 与 CLI

- `resource` 只显示启动 active 已分配功能；不暴露 candidate 列表/能力表；`resource candidates` 保持错误 `"### ERROR: resource expects a pin number"`；
- active functions 与 mapping active roles 一致（motor/servo 输出、active serial/ADC/LED/status/I2C 静态功能、beeper 等现有分配）；pending config 未重启前不得显示在 active mapping/resource；
- `resource output` 保留 active assigned-only 输出视图（例如 `OUT: S1=GPIO...`）；不新增候选行/UNASSIGNED 汇总。

## 5. 启动 PWM 失败与解锁 flag 语义

### 5.1 Boot PWM 初始化失败非致命

- 删除 `fc_main.c:2011-2016` 的 `for(;;)` halt loop；`fcMain()` 调用 `rcOutputInit()` 一次；若返回 false 记录失败，然后继续正常初始化（`controlInit`、sensor/MSP/BLE/console/scheduler），确保 CLI/MSP/BLE/Configurator 可达；
- `rcOutputInit()` 返回 `true` 仅当 `s_outputReady == true`；精确状态：
  1. 按现有方式重置状态；`s_outputReady = false`；
  2. HAL 前检查冻结 boot plan：若 `plan == NULL` 或 resolution false / `!frequencyValid` / `motorMissing` / `unassignedServoCount > 0` / `activeCount > cap`：**不**调用 `pwmOutputInit()`/`halPwmInit()`；设 `s_initialized = true`（arming/state machinery 仍运行）、`s_outputReady = false`、`s_outputCount = 0`（无 writes）、记录 error reason 供 log；返回 false；冻结 plan（含 partial active assignments）仍可供 mapping/resource/arming query；
  3. 若 plan 有效：调用 `pwmOutputInit()` 一次；若返回 false，必要时 `pwmOutputDeinit()` 清理 partial state，设 `s_initialized = true`、`s_outputReady = false`、`s_outputCount = 0`，返回 false；
  4. 若 `pwmOutputInit()` 成功，调用一次 `rcOutputApplyPool()`/build candidate map；若失败，`pwmOutputDeinit()`，设 `s_initialized = true`、`s_outputReady = false`、`s_outputCount = 0`，返回 false；
  5. 成功：`s_outputReady = true`、`s_initialized = true`、build candidate map/counts、`mixerSetUsableOutputs`、`loadCustomServoMixer`（boot only）、`rcOutputBindConfig`、写 disarmed pulses、返回 true；
- 启动路径必须只调用一次 `pwmOutputInit()`（当前 `rcOutputInit:713` 与 `rcOutputApplyPool:406` 重复调用；删除 `rcOutputApplyPool` 内的重复 init，改为 single init 后 attach-map helper）；
- `s_outputReady == false` 时：`rcOutputWriteChannel()` 及所有 HAL/SBUS output writes 均 gated no-op；`rcOutputProcess()` 仍更新 arming disable flags（通过 `!s_outputReady` 置 `ARMING_DISABLED_PWM_OUTPUT_ERROR`）、强制 disarmed、绝不 arm/write；`rcOutputPwmOutputsAvailable()` 纳入 `s_outputReady`；MSP output mapping/resource/arming queries 仍可读冻结 plan；运行时不重试 `pwmOutputInit`；
- `outputConfigMarkBootFrozen()` 在 `rcOutputInit()` 之后无条件调用（即使 false），因此失败启动状态仍可 disarmed 写 config/readback/save；重启修复配置后可重新解析并初始化成功；
- 单次 boot PWM init；boot failure 不阻塞 CLI/MSP/BLE/Configurator。

### 5.2 `ARMING_DISABLED_PWM_OUTPUT_ERROR`

`rcOutputPwmOutputsAvailable()` 返回 false 并置 `ARMING_DISABLED_PWM_OUTPUT_ERROR` 当且仅当（基于 active boot snapshot）：

- `!s_outputReady`；或
- plan == NULL / resolution failed；或
- `motorMissing`；或
- `unassignedServoCount > 0`（含 gap 未分配）；或
- `!frequencyValid`；或
- active count 超过 max（12）。

纯 LED strip / SoftSerial / 外设独立失败且未减少可用 candidate 到低于 required motor/servo 所需时，不置该 flag；若 candidate occupancy 导致 shortage，则由 motor/servo shortage 置位。SoftSerial/SoftSPI 未实现 -> `DEFERRED`；如需要可用 synthetic claims 测试覆盖。

保留现有 arming blockers、failsafe/emergency override 语义和 `assertMaskAgreesWithDecision` 约束；boot 失败 (`!s_outputReady`) 必须在固件可达 CLI/MSP 的同时报告该 flag。

## 6. 运行时写入矩阵、guard 语义与可观察性

### 6.1 写入策略矩阵

| 写入类别 / 入口 | 是否 mapping-affecting | Armed | Disarmed（boot frozen） | Active view 影响 | Config readback / 持久化 |
|---|---|---|---|---|---|
| `paramSet`/`paramSetChecked`（`param.c`） | 由 guard 按 prospective value 判断；见下 | mapping-affecting 拒绝（false + reason），不改 config | mapping-affecting 接受 config 值，不 live apply；非 mapping 正常 live | 不变（仅重启重建） | `paramGet`/CLI/MSP 显示新值；`save` 持久化 config |
| `feature_led_strip` | 若 boot claim mask/pin 变化（candidate LED 影响） | false + reason | 接受，仅 config view；不 init/deinit/claim 变化 | 不变直到重启 | 新值可读/persist |
| `vbat_adc_channel`/`current_adc_channel` | 非 0->pin claim 变化或 pin 变化 | 拒绝 | 接受，仅 config view | active ADC channel/claims 不变 | 新值可读/persist |
| `motor_pwm_protocol` | 协议对 active motor 分组/输出有影响时 | 拒绝 | 接受，仅 config view | boot protocol/frequency 不变 | 新值可读/persist |
| `servo_pwm_rate` | servo 频率分组变化 | 拒绝 | 接受，仅 config view | boot servo Hz/plan 不变 | 新值可读/persist |
| `motor_direction_inverted` | mixer config snapshot 变化 | 拒绝 | 接受 config view，`mixerConfigParamsStore()` config only | active `motorYawMultiplier` 不变 | 新值可读/persist |
| `servoMixerSet`/`motorMixerSet` + MSP/CLI `smix`/`mmix`/`mixer_profile`/mixer config/PG mixer keys | 是 | 拒绝（MSP -1 / CLI false/error） | 接受 config view；不 `mixerUpdateStateFlags`/`rcModesRebuildActiveBoxes`/`loadCustomServoMixer` | active `s_bootMixer` 不变 | CLI config listing/dump/config counts 新值；save persist |
| serial `portConfigApplyPort`/`portConfigApplySerialConfig` | `serialConfigAffectsOutputMapping(candidate)` | 拒绝（mutation 前；false + error） | affected：accept config view，跳过 `s_runtimeApply`，active serial/claims/plan/HAL 不变；unaffected：现有 live rebind + 更新 active serial snapshot | affected 不变直到重启 | CLI `serial`/MSP config read 新值；save persist |
| LED strip feature/pin/config (`ledConfigSetFeatureEnabled`/`SetStripPin`/`ApplyStrip` + rollback) | 若改变 candidate claim/pin mapping | 拒绝（false） | affected：accept config view/param，返回 success，无 init/deinit/claim/PWM change；unaffected live allowed | active LED hardware/claim 不变直到重启 | param/CLI/MSP 新值；save persist |
| ADC param writes | 见上 | 拒绝 | 接受 config view | `sensors/adc.c selectedChannel` 不变 | 新值可读 |
| PG settings (`pgSettingSetValue` mixer keys: `PLATFORM_TYPE`/`HAS_FLAPS`/`MOTORSTOP_ON_LOW`/`MODEL_PREVIEW_TYPE`/`MIXER_SWITCH_TRANS_TIMER`) | 是（mixer config） | 拒绝 mutation 前 | accept config view only；不调用 `mixerUpdateStateFlags`；`mixerConfigParamsStore` config only | active mixer config/state 不变 | `get`/`dump`/MSP 新值；save persist |
| virtual `motorstop_on_low` (`msp_fc.c:2011-2020` / `virtualSettingSet` 2552) | 是（mixer config） | 拒绝 | 接受 config view only | active `mmixApply` motorstop 不变 | config readback 新值 |
| MSP `MSP_ADVANCED_CONFIG` (`msp_fc.c:3188-3227`) | 三个 prospective fields：`motor_pwm_protocol`、`motor_pwm_rate`、`servo_pwm_rate` | armed + 任一 mapping-affecting 字段变化 -> 整包 reject (-1)，不部分写入 | disarmed 接受 config view（按字段 guard 语义），不 live PWM init/plan 变化 | boot rates/protocol/plan 不变 | paramGet/MSP read 新值；save persist |
| CLI `cmdSet` (`console.c:4535-4675`) | 经 `paramSetChecked` guard；`mix_*`/`motor_direction_inverted` 特殊路径受 guard/no active apply | armed mapping-affecting reject | config view only；不 `loadCustomServoMixer`/active mixer change | active snapshot 不变 | 新值 get/dump |
| CLI `cmdFeature`/featureNameSet LED | 经 paramSet guard | 拒绝 mapping-affecting | config view only | active LED claim/state 不变 | feature/param 新值 |
| `featureConfigPrepareSave`（beeper/status LED） | 非 candidate claim（non-mapping live） | 保留 armed 拒绝语义；若未来 candidate 影响需 guard（DEFERRED） | 现有 live mirror；删除 `rcOutputReconfigurePwm` call；不阻塞 | 现有非映射行为允许 | 参数/镜像更新 |
| Battery profile `throttleIdle`/`throttleScale`、pulse range `pwm_min_us`/`pwm_max_us`、servo params | non-mapping live | 允许（既有语义） | 允许；可改变脉冲缩放 | 不 remap/不 reinit PWM | 新值可读/persist |
| `pwmOutputInit`/`halPwmInit`/`rcOutputInit` | 启动专属 | 不适用（无 runtime 路径） | 仅 boot/测试 reboot hook；无 live reinit | 单次 boot init；失败非致命 gate | 无 config 变化 |
| `outputModelRefresh` | 移除/无 runtime API | 不适用 | 不调用（测试迁移 boot resolver） | 无 | 无 |
| `rcOutputReconfigurePwm` | 无运行时候选副作用 | 不适用 | 始终返回 false；无 side effects | 无 | 无 |
| LED strip/status/beeper 非 Boot 变更 | 见 §2.3 | 按 guard | 按 §2.3 | 按 §2.3 | 按 §2.3 |

### 6.2 Guard 位置汇总

- 共享 guard：`main/config/output_config_guard.h/.c`（§2.5 API/rules）；
- Param guard：`main/config/param.c` 的 runtime callback（`paramSet`/`paramSetChecked`；`paramSetFromStorage`/`paramSetU32Bits` bypass）；
- Owner guards：`mixer.c` setters/config write handlers、`port_config.c` serial commit、`led_config.c` LED strip paths、`console.c` PG mixer keys、`msp_fc.c` handlers/`setParameterValue`、`console.c` `cmdSet`/feature paths；
- Boot/storage bypass：guard 仅当 `outputConfigIsBootFrozen()` 为 true 生效；`outputConfigMarkBootFrozen()` 在启动快照捕获 + `rcOutputInit()` 后调用；`paramSetFromStorage` 永不阻塞；测试用 `outputConfigTestSetBootFrozen` 模拟重启。

### 6.3 可观察性契约

- Config view reads：`paramGet`、CLI `get`/`dump`/`serial`/`smix`/`mmix`/`mixer_profile`、MSP config read/save 显示 disarmed 接受的新值；
- Active view reads/effects：`outputModelPlan()`、MSP mapping、arming、`resource`、runtime mixer/serial/ADC/LED/PWM 保持启动值；无 hardware/claim/HAL 变更直到重启；
- Armed mapping write：返回 false/error；config view 不变；active 不变；
- Disarmed mapping write：返回成功（现有 save 持久化 config view）；不要求新增 log/flag；active 不变；从 config view 模拟重启（reboot hook）重新计算确定性新 active mapping；
- 无新增日志字符串/持久化字段要求。

## 7. 明确 Not-to-do、DEFERRED 与 UNKNOWN

### 7.1 Not-to-do

- 不得运行时重算 plan/claims、重新初始化 PWM、改变 active mixer/serial/ADC/LED/映射或已接线输出；不得新增 latch/持久化映射；
- 不得按唯一 target 去重、跳 gap、把 gap 脉宽改为 constrain-min/端点（gap 保持 servo middle）、把多 rule 同目标算多输出；
- 不得在 armed 接受 mapping-affecting 写入；不得 disarmed 接受后立即在 active view 中生效；
- 不得移除启动期 claims；不得让 UART/ADC/LED 占用 pin 分配给 motor/servo；
- 不得引入 STM32 CH/AF 限制到 ESP32；不得改实测 LEDC/MCPWM 频率分组校验；
- 不得让 `unassignedServoCount` 不阻止解锁；不得纯 LED/SoftSerial 独立失败误置 PWM 错误；
- 不得新增 MSP 命令/字段、CLI `resource candidates`、候选 capability 列表、软 PWM/SoftSerial/SoftSPI；不得改 `STORAGE_VERSION`36/参数表/PG/schema；不得修复无关旧问题；
- 不得修改 TARGET 固定槽默认值/legacy macros（`TARGET_OUTPUT_SLOTS` 等）；不得删静态排除；
- 不得在运行期调用 `mixerUpdateStateFlags()`、`rcModesRebuildActiveBoxes()`、`loadCustomServoMixer()`、`outputModelRefresh()`、`rcOutputReconfigurePwm()`（有副作用版本）、`pwmOutputInit()`/HAL reinit；不得把 `rcOutputApplyPool` 的重复 `pwmOutputInit` 留在启动路径。

### 7.2 DEFERRED / UNKNOWN

- 板级/HIL/飞行验证：`DEFERRED`/`UNKNOWN`；本轮只做 host tests/构建与契约，不声称硬件验证；
- `FC_C6_GY87`/`FC_C6_NOGYRO` 的 UART0 GPIO16/17 PWM 复用能力：`UNKNOWN`，不进入候选表；
- `FC_S3_GY87` 条件引脚（GPIO48、GPIO5/6、GPIO1/2、GPIO43/44）及普通 PWM 引脚能力：`UNKNOWN`，不进入候选表（GPIO48 仅 WS2812 LED strip，非 candidate）；S3 ADC pin mapping `UNKNOWN`，不新增；
- SoftSerial/SoftSPI 消费者：未实现，`DEFERRED`；未来实现必须占用 S 槽/遵守 allowedUsage/claims/guard，当前无 synthetic 实现；
- 软 PWM：未来仅作为 >12 hard channels 的后备，当前不实现，`DEFERRED`/`UNKNOWN`（64 步仅为未来目标，非现有实现）；
- 真实 Configurator/browser/硬件验证：`DEFERRED`；只做 JS 逻辑 golden 模拟，不声称已用真实浏览器/硬件验证；
- `feature_config` beeper/status LED 未来 candidate claim 影响 guard：当前非 candidate/静态排除，`DEFERRED`（若未来变更需走 central guard）；
- S3 旧运行时结论（构建尺寸、240 MHz、100 Hz、负载）不属本契约，仍 `UNKNOWN`/待重验；
- 本环境缺少构建工具时的 target build：必要时记录原始 `BLOCKED` 错误，不伪造通过。

### 7.3 存储与配置面不变量

- `STORAGE_VERSION = 36`；参数表 385 rows/order、PG registry 61 groups、19 PG blocks、固定 32-byte serial block 与 schema 不变；不新增持久化映射/candidate 字段；不迁移旧 blob；
- `TARGET_OUTPUT_SLOTS`/legacy 默认值、TARGET 静态排除不变；候选表顺序/数量按 §3.1；参数/PG/schema 变更需明确禁止。

## 8. 验收测试映射（后续任务）

- Task 2：启动 resolver/公式/span/gap/duplicate/min-offset/claims filter/NOGYRO S13/S14/>12 shortage/partial no-shift/exact zero-plan errors/frequency grouping/repeated solve determinism/VTimer identity/allowedUsage；测试旧 stale 断言按 `task1/old-assertion-audit.md` 更新。
- Task 3：双视图 config vs active、mixer/serial/LED/ADC/rate/protocol snapshots、中央 param/owner/PG guards、boot storage bypass、armed reject/disarmed config-only/no active change、无 runtime refresh/reconfigure/pwm init、reboot determinism；覆盖 `test_output_model_nogyro.c`、`test_candidate_targets.c`、`test_output_model_legacy.c`、`test_rc_output.c`、`test_features.c`、`test_led_strip.c`、`test_status_led.c`、`test_nogyro_led.c`、`test_serial_config.c`、`test_console.c`、`test_mixer.c`、`test_nogyro_storage.c`、MSP mixer/serial sections。
- Task 4：boot PWM failure non-fatal/states/readiness gating/`outputConfigMarkBootFrozen` always/reachability/reboot recovery、arming flag all conditions/pure LED no flag、exact MSP N entries/flags/order/timerId/pinLabel/layouts/zero-demand/LED/occupied/0x200E no-op、Configurator JS golden、resource active assigned-only；更新 `test_nogyro_arming.c`、`test_rc_output.c`、`test_msp_fc.c`、`test_msp_fc_nogyro.c`、`test_msp_fc_s3.c`、`test_nogyro_resource.c`、`test_s3_resource.c`。
- Task 5：跨 TARGET 回归、全量 host ctest、三 TARGET 构建（`tools/target.sh build FC_C6_GY87`、`FC_S3_GY87`、`FC_C6_NOGYRO`）、证据与文档同步；storage 36/参数/PG/schema 不变；DEFERRED/UNKNOWN 如实记录。
- 基线记录见 `.sisyphus/evidence/candidate-output-inav-alignment/task1/ctest-baseline.txt`；旧断言审计见同目录 `old-assertion-audit.md`。

## 9. 实现状态与最终证据（2026-12-26）

Status: Task 2–5 已实现；host 测试与三 TARGET 构建通过；板级/HIL/飞行验证仍 `DEFERRED`。

- 实现提交（基线 `c51d470` 之后）：
  - `6ef3f05` `feat(pwm): implement boot-only iNav output slot mapping`（Task 2）
  - `0851baf` `fix(rc): freeze output mapping after boot`（Task 3）
  - `7edbef8` `fix(output): align arming and Configurator mapping contract`（Task 4）
  - Task 5：`test(output): verify iNav-aligned boot mapping contract`（仅测试/证据/文档同步，无生产代码改动；最终哈希见 `final/README.md`）
- 验证结果：
  - host：`cmake -S test -B test/build` exit 0；`cmake --build test/build -j` exit 0；`(cd test/build && ctest --output-on-failure)` 124/124 passed，exit 0；原始输出见 `final/ctest.txt`。
  - TARGET 构建：`tools/target.sh build FC_C6_GY87` exit 0，binary `0x125750`（1202000 B）；`FC_S3_GY87` exit 0，binary `0xe9050`（954448 B）；`FC_C6_NOGYRO` exit 0，binary `0x11eff0`（1175536 B）；原始输出见 `final/builds.txt`。
  - Task 5 回归补充：注册此前未执行的 `test_msp_mixer_guard_snapshot_common`、`test_param_runtime_guard_dual_view_and_storage_bypass`、`test_msp_mixer_guards_dual_view_and_adv_config_atomic` 并覆盖三 TARGET；新增 GY87 ADC active snapshot 冻结/重启回归；新增 S3 短缺 PWM 解锁标志断言；补充 CLI PG 设置 armed/disarmed guard 回归。
  - 存储/配置不变量：`STORAGE_VERSION=36`、参数表 385 行/顺序、PG 61 groups/19 blocks、schema 与 legacy fixed macros 未变（`test_nogyro_storage.c`、`test_storage.c`、`test_param.c`、`test_pg.c`、`test_output_model_legacy.c`）。
- Configurator JS golden：`final/configurator-js-golden.md` 与 Task 4 文件字节一致（生产代码在 Task 5 未变）；仅为 JS 逻辑模拟，不构成 browser/hardware 验证。
- DEFERRED/UNKNOWN：见 §7.2 与 `final/deferred.md`；包括板级/HIL/飞行验证、UART0 与 S3 条件引脚、S3 ADC pin mapping、SoftSerial/SoftSPI、软 PWM、真实 Configurator/browser/硬件验证、`fc_main` runtime smoke/SIL。
