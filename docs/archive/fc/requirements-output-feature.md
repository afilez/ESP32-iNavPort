> Historical record. Superseded; not a current source.

# Output Domains and Runtime Features — Requirements

Status: **需求收集，未实现**
Recorded: 2026-10-29
Target: `FC_C6_GY87`

## 标准对正

本文件把「全功能」「尽力兼容」两个口号落成可验收的条件：

- **全功能**：本树有能力承载的 iNav 配置面，必须全部提供；无硬件承载的项以
  capability 报告为不可用，不能留空壳或静默丢弃。
- **尽力兼容**：字段名、顺序、枚举值、单位、取值范围只能来自 iNav 8.0.0
  （`docs/fc/config-surface-policy.md` 唯一硬规则）。硬件导致的差异必须显式
  声明，不得伪装成 iNav 的字段。

既有政策：`docs/fc/inav-cli-compat.md`（2026-10-27 已接受）与
`docs/fc/config-surface-policy.md`。本文件只补充输出域与 feature 两块。

## R-001 预留电调协议，本轮只实现 PWM

**需求**
`motor_pwm_protocol` 参数必须存在，取值来自 iNav 枚举；本轮只实现
`STANDARD`，其余值可设置但运行时必须报告不可用，不得假装生效。

**iNav 依据**
- `settings.yaml:772-776`：`motor_pwm_protocol`，默认 `ONESHOT125`
- `settings.yaml:31-32`：取值 `STANDARD / ONESHOT125 / MULTISHOT / BRUSHED /
  DSHOT150 / DSHOT300 / DSHOT600`

**本树现状**
无 motor 概念，无该参数。

**验收**
- [ ] `set motor_pwm_protocol = STANDARD` 成功，`get` 回读一致
- [ ] 设为非 STANDARD 时，`motor` 输出返回明确的 unsupported 报告（或拒绝写入），
      不产生假脉宽
- [ ] `dump` 输出该参数，且 `diff` 能识别非默认值
- [ ] 枚举值与 iNav 完全一致，不新增、不改名
- [ ] 参数默认值必须是本轮可实现的 `STANDARD`；iNav 的默认 `ONESHOT125` 在
      capability 中标注为不可用。这是本树默认，不是 iNav 默认，需在文档与
      `feature list` 一类的 capability 输出中写明

## R-002 电机与舵机输出域分离

**需求**
输出池分为 motor 域与 servo 域，各自独立刷新率（定时器组）；混控分为
`mmix`（电机）与 `smix`（舵机）；新增 `motor` 命令直接读写电机输出。

**为什么是架构必然**
不同刷新率需要不同时基，而时基是定时器级资源：

| 外设 | 独立定时器 | 输出 | 约束 |
|---|---|---|---|
| LEDC | 4 | 6 通道 | 同一 `timer_sel` 上必须同频 |
| MCPWM | 3 | 3 operator × 2 generator | 同一 operator 的两个 generator 同频 |

**iNav 依据**
- `cli.c:4339` `mmix`、`cli.c:4340` `motor`、`cli.c:4381` `smix`
- `settings.yaml:1239-1247`：`servo_pwm_rate` 默认 50，范围 50..498
- `settings.yaml:766-776`：`motor_pwm_rate` 默认 16000（仅 BRUSHED）、
  `motor_pwm_protocol` 默认 ONESHOT125

**本树现状**
- `esp32c6/hal_pwm.c`：`PWM_LEDC_TIMER = LEDC_TIMER_0` 固定，`s_pwm.periodUs`
  全局一份，`hal_pwm_config_t` 只有单个 `frequencyHz` → 所有输出强制同频。
- 混控只有一套 servo 语义（`servoMixer_t`），没有电机域。

**验收**
- [ ] `MAX_SUPPORTED_MOTORS` 与 iNav 一致：有 `TARGET_MOTOR_COUNT` 用它，否则
      **12**（`mixer.h:25-27`）。电机数量是用户配置，固件不预设单电机或双发
- [ ] `mmix <index> <throttle> <roll> <pitch> <yaw>`，index `0..MAX_SUPPORTED_MOTORS-1`，
      语法与 iNav `cliMotorMix`（`cli.c:1098`）一致；`mmix` 无参打印全部条目，
      `mmix reset` 清零
- [ ] `motor <index> [<value>]`，index `0..MAX_SUPPORTED_MOTORS-1`，直接写电机输出，
      绕过混控（iNav `cliMotor`，`cli.c:3280`）
- [ ] `hal_pwm_config_t` 支持按通道或按定时器组的频率；同组冲突被检查并拒绝
- [ ] `pulseToDuty()` 按通道所属组的周期换算，不再读全局 `periodUs`
- [ ] TARGET 声明哪些输出是 motor、哪些是 servo，以及各自频率
- [ ] `smix` 只作用于 servo 域，`mmix` 只作用于 motor 域，两者互不覆盖
- [ ] `resource` 输出能区分 `MOTORn` 与 `SERVOn`
- [ ] 分辨率约束：高频下自动降 `duty_resolution` 或拒绝配置，不得静默失真

## R-003 FEATURE 是运行时功能选择

**需求**
实现 `feature` 命令：无参显示 `Enabled:`，`list` 显示 `Available:`，
`+/-NAME` 开关。映射到本树已实现的能力；iNav 有而本树没有的位必须报告并
丢弃，不得伪造。

**iNav 依据**
- `cli.c:2905-2950`：`cliFeature`，基于 `featureMask()` 与 `featureNames[]`
- `inav-cli-compat.md:182-185`（已接受政策）：
  - `feature LED_STRIP` / `feature -LED_STRIP` → `set feature_led_strip = 1/0`
  - 其他 iNav feature 名 → 报告“无本地 feature 位”
  - `feature BEEPER` / `feature STATUS_LED` → 不转换为 r70 项目扩展

**本树现状**
`feature` 是 `cmdStub`。本树已有三个项目扩展参数：
`feature_led_strip`、`feature_status_led`、`feature_beeper`（另有 `beeper_pin`）。

**验收**
- [ ] `feature` 打印 `Enabled: <已启用项>`，与三个参数一致
- [ ] `feature list` 打印 `Available: LED_STRIP STATUS_LED BEEPER`（本树可承载项）
- [ ] `feature LED_STRIP` 等价于 `set feature_led_strip = 1`；
      `feature -LED_STRIP` 等价于 `= 0`
- [ ] `feature STATUS_LED` / `feature BEEPER` 映射到对应扩展参数，并在 help 中
      标注为项目扩展（政策要求不得伪装成 iNav 位）
- [ ] 未知名字 → `### ERROR: Invalid name`，不静默
- [ ] iNav 有而本树没有的位（如 `GPS`、`OSD`）→ 报告并丢弃，不写入任何参数
- [ ] `dump` 的 `# PROJECT-ONLY EXTENSIONS` 块仍由 `set feature_*` 承载，
      `feature` 命令不重复导出一份

## 非目标（本轮明确不做）

- 非 PWM 电调协议（ONESHOT125/42、MULTISHOT、DSHOT）的实际发送
- OSD、LED 模式、黑匣子
- 传感器校准流程与安装角（属于另一条 backlog 线）

## 与既有文档的关系

| 文档 | 作用 |
|---|---|
| `docs/fc/inav-cli-compat.md` | 导入/导出策略与 `feature` 映射，已接受 |
| `docs/fc/config-surface-policy.md` | 配置面防发明的唯一硬规则 |
| `docs/fc/cli-issues.md` | 已发现的 CLI 偏差（含 `resource` 漏项） |
| `.sisyphus/notepads/fc-bringup/backlog.md` | 台架与功能 backlog |

## 建议实施顺序

1. R-003（最小、无硬件依赖，直接修正政策违规）
2. R-001（参数与枚举，为 R-002 铺路）
3. R-002（跨 `hal_pwm.c`、TARGET、混控、CLI、存储，需要独立计划）

## Deviations

- `motor_pwm_protocol` defaults to **STANDARD** instead of iNav's `ONESHOT125`
  (`settings.yaml:772-776`). Only STANDARD transmission is implemented in this
  tree; a non-STANDARD value is stored and refused at the PWM output with a
  single log line per slot (`pwm: motor protocol %u unsupported on slot %u`).
- The motor-mixer PG block uses id **4** (`PG_MOTOR_MIXER`). iNav defines that
  id but never registers it; iNav stores the motor mixer inside
  `PG_MIXER_PROFILE 20` (`mixer_profile.c:40`). Local id 20 is already the servo
  mixer profile block, so id 4 is chosen to avoid the collision.
- `mmix` takes and prints **integer thousandths** (`1000` = `1.0`), not iNav's
  float. The conversion is `q16 = milli * 65536 / 1000` and the CLI help states
  the unit; iNav's `cliMotorMix` (`cli.c:1098`) parses floats.
- Storage v19 does **not** create the source scheme's fifth block,
  `output_config` (72 B). Domain and frequency are compile-time TARGET data
  (E3) and have no CLI or MSP write path, so persisting them would violate
  `config-surface-policy.md`. The v19 total is **1649** bytes, not 1723.
- The throttle window is the `throttle_idle = 0` case: iNav computes
  `throttleRangeMin = mincommand + (maxthrottle - mincommand) * throttleIdle / 100`
  (`mixer.c:108-112, 248`), but this tree has no `throttle_idle` parameter, so
  `throttleMinX = min_command`. This is "not implemented: no idle parameter";
  the window is not claimed to match iNav for a non-zero `throttle_idle`.
- `motor.throttleScale` is applied in the input domain:
  `inputThrottleToDomain()` (`input_table.c:65-83`) scales the throttle around
  zero before returning -500..+500, whereas iNav applies the scale in the us
  domain around `throttleRangeMin` (`mixer.c:600-610`). The two agree at
  `throttleScale = 1.0` and diverge otherwise; the F2 acceptance cases assume
  1.0.
