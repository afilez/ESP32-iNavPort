> Historical record. Superseded; not a current source.

# 扩展面规格 — 执行器输出提供者（Output Provider）

状态：**规格，未实现**。本文件只定义契约，不修改 `main/rc/`、
`main/pwm/` 或 `hw/` 下任何源码。
日期：2026-10-29
定位：`docs/fc/kernel-model.md` §5 的 S6（Output）与 §3 的 K8
（"输出只有一个提供者"）。配套的输入侧与 HIL 规格见
`docs/fc/sensor-transport.md`、`docs/fc/hil.md`。

问题只有一个：**新增一种执行器输出（例如 SBUS）时，代码接到哪里、
要声明什么能力、用什么命令验收。** 本文不批准实现，也不改变现有
PWM 行为。

---

## 0. 本树已核实的事实

| 事实 | 位置 |
|---|---|
| `MAX_SUPPORTED_SERVOS` = **16**，`MAX_SERVO_RULES` = **32**（= 2 × 16），二者是编译期常量，与目标实际接线数无关 | `main/control/mixer.h:58-63` |
| `mixerApply(rc, ctl, outUs, count, dtUs)` 对**全部 16 个逻辑槽**求值，只写前 `min(count, 16)` 个脉冲 | `main/control/mixer.h:201-202`；`main/control/mixer.c:168-219`（截断在 `:200`，写入判据 `:216`） |
| 输出层把物理池装配进混控：`mixerSetUsableOutputs(s_outputCount)` | `main/rc/rc_output.c:354-355`（init）、`:380`（reconfigure） |
| 查询端 `mixerUsableOutputs(declaredChannels)` / `MIXER_USABLE_OUTPUTS()`：运行时池非 0 时用池，否则用 `declaredChannels`，结果夹到 16 | `main/control/mixer.h:41-43`；`main/control/mixer.c:42-52` |
| PWM 目标的编译期通道数：FC_C6_GY87 = **5**；`CRSF2` / `CRSF_IBUS` / `IBUS2` = **9**；4UART = **6**（引脚池可在运行时增长到 12） | `main/target_config.h:61,141,198,271,351` |
| 引脚池上限 12；`PIN_RESOURCE_MAX_OUTPUTS == HAL_PWM_MAX_CHANNELS` | `main/config/port_config.h:180`；`hw/hal_pwm.h:13`；`main/rc/rc_output.c:114-115` |
| `RC_OUTPUT_MAX_OUTPUTS = max(TARGET_PWM_CHANNELS, HAL_PWM_MAX_CHANNELS, MAX_SUPPORTED_SERVOS)`，当前所有目标均为 **16**，因此未来 SBUS provider 可一次承载全部 16 路 | `main/rc/rc_output.c:103-105` |
| `TARGET_MANUAL_MIXER == 0` 时走 `s_channelMap` 直通（不经过 `mixerApply`）；9 输出目标未定义该宏，`RC_OUTPUT_MIXER` 为 0 | `main/rc/rc_output.c:95-98,130-131`；`main/target_config.h:47` |

两条路径不可混淆：

- **直通**：`pulses[i] = rc->us[s_channelMap[i] - 1]`（`main/rc/rc_output.c:474-476`）。
  9 输出目标（`CRSF2`、`CRSF_IBUS`、`IBUS2`）走这里，通道映射由
  `TARGET_PWM_CHANNEL_MAP` 固定。
- **混控**：`TARGET_MANUAL_MIXER == 1`（当前仅 FC_C6_GY87）走
  `mixerApply()`，输出数由 `s_outputCount` 决定。

provider 契约只作用于**最终写入**这一步，两条路径共用同一个 sink。

---

## 1. iNav 溯源

| 本树概念 | iNav 参考（path:line） | 差异 |
|---|---|---|
| 16 个逻辑舵机槽与规则表分离 | `flight/servos.h:26`（`MAX_SUPPORTED_SERVOS 16`） | same：数值与语义一致 |
| `servoProtocolType_e`（PWM / SBUS / SBUS_PWM）作为输出协议选择 | `drivers/pwm_mapping.h:50-54` | reshape：本树把同一组值放进 provider 的 `protocol` 能力字段，不引入全局 `servoConfig()` |
| `pwmServoPreconfigure()` 按协议切换写函数指针 `servoWritePtr` | `drivers/pwm_output.c:653-671`（赋值点 `:659`、`:665`、`:670`） | reshape：本树用 provider 注册/查询替代全局函数指针，策略层仍是 `rc_output.c` |
| SBUS 舵机输出：100000 baud、`SERIAL_INVERTED \| SERIAL_UNIDIR`、`FUNCTION_SERVO_SERIAL` | `io/servo_sbus.c:44-45,50-64` | 同语义；本树暂无 `FUNCTION_SERVO_SERIAL` 端口功能位，新增它属于实现前提 |
| 设备描述符 + 注册表（能力查询的既有形状） | `drivers/bus.h:184-195`（`busDevice_s`）、`:210-223`（`BUSDEV_REGISTER`） | 借"描述符 + 能力"的形状，不借字段名 |
| 逻辑槽 16 与物理接线数分离（MSP 报 16 而不报引脚数） | iNav 以 `MAX_SUPPORTED_SERVOS` 求值、报告，与接线无关 | same：本树 `main/protocol/msp/msp_fc.c:469-473` 同样报 16 |

---

## 2. 与当前 `hal_*` 接口的差异

### 2.1 今天存在的

`hw/hal_pwm.h`：

```c
#define HAL_PWM_MAX_CHANNELS 12
typedef struct {
    uint8_t channels;
    uint32_t frequencyHz;
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    const int8_t *pins;
} hal_pwm_config_t;              /* hw/hal_pwm.h:15-21 */
bool halPwmInit(const hal_pwm_config_t *cfg);   /* :23 */
void halPwmSetPulseUs(uint8_t channel, uint16_t pulseUs);
void halPwmDeinit(void);
```

`main/pwm/pwm_output.c` 是 HAL 的唯一调用者：它用
`TARGET_PWM_FREQ_HZ` 组装 `hal_pwm_config_t`（`:117-124`），校验运行时
脉宽范围（`pwmOutputSetRange`，500..2500 us，`min < max`），缓存最近
写入值（`pwmOutputGetPulses`）。`main/rc/rc_output.c` 拥有 ARM/failsafe/
模式策略，最终由 `rcOutputWriteChannel()` 逐通道调用 `pwmOutput*`。

### 2.2 缺的

| 缺项 | 现状 | 后果 |
|---|---|---|
| 协议维度 | 只有"脉冲定时器"这一种物理形态 | SBUS 是 100000 baud、8E2、反相、单向的 UART 帧，`hal_pwm.h` 无法表达 |
| provider 注册/查询 | `rc_output.c` 直接调用 `pwmOutput*` | 新增输出必须改策略文件，而不是加一个 provider |
| 能力查询 | 无 | S6 的失败语义（provider 未注册 → 查询返回不支持）无处落地 |
| 帧节拍 | 50 Hz 由 `TARGET_PWM_FREQ_HZ` 固定 | SBUS 的 14 ms（71 Hz）/7 ms（142 Hz）节拍无人负责 |
| 多路打包 | 逐通道写 | SBUS 要求 16 × 11 bit 打包 + 2 个标志位 + 帧尾，必须在 provider 内完成 |

### 2.3 要加的

1. 新头文件 `main/rc/output_provider.h`（L2，`main/` 内，不碰平台头）：

   ```c
   typedef enum {
       OUTPUT_PROTOCOL_PWM = 0,      /* = iNav SERVO_TYPE_PWM */
       OUTPUT_PROTOCOL_SBUS,         /* = iNav SERVO_TYPE_SBUS */
       OUTPUT_PROTOCOL_SBUS_PWM      /* = iNav SERVO_TYPE_SBUS_PWM */
   } outputProtocol_t;

   typedef struct {
       uint8_t  outputCount;    /* 1..16 */
       uint16_t minPulseUs;     /* 500..2500 */
       uint16_t maxPulseUs;     /* 500..2500, > minPulseUs */
       uint32_t freqHz;         /* 0 = provider owns the frame clock */
       outputProtocol_t protocol;
       bool     supportsInversion;
   } outputProviderCaps_t;

   typedef struct {
       const char *name;
       const outputProviderCaps_t *caps;
       bool (*init)(void);
       bool (*apply)(const uint16_t *pulsesUs, uint8_t count);
       void (*failsafe)(void);
   } outputProvider_t;

   bool outputProviderRegister(const outputProvider_t *provider);
   const outputProvider_t *outputProviderActive(void);
   const outputProviderCaps_t *outputProviderCapabilities(void);
   ```

2. `rc_output.c` 的写回路改为：先按现有规则填满本地
   `pulses[RC_OUTPUT_MAX_OUTPUTS]`（逐通道 clamp 与 ARM 门控保持在策略层，
   与今天一致），再调用一次 `provider->apply(pulses, s_outputCount)`。
   未注册 provider 时 `rcOutputInit()` 返回 `false`，不静默降级。
3. `mixerApply()` **不变**：provider 的数量只影响 `count` 实参，
   不影响 16 槽求值；`mixerSetUsableOutputs()` 的安装点也不变。
4. SBUS provider 自行打开 UART：复用 `main/uart/serial_port.c` 的
   `serialOpen()`，需要新增一个与 iNav `FUNCTION_SERVO_SERIAL` 对应的
   端口功能位；帧内容按 `io/servo_sbus.c` 的形状（16 通道 + flags + 帧尾）。
5. PWM provider 是现有 `pwm_output.c` 的薄包装：`caps.outputCount`
   = 运行时引脚池，`caps.freqHz` = 50，`protocol` = `OUTPUT_PROTOCOL_PWM`，
   `supportsInversion` = false。

---

## 3. 能力查询字段

`outputProviderCaps_t`，注册时校验，越界即拒绝注册（返回 `false`）。

| 字段 | 类型 | 允许值 | 说明 |
|---|---|---|---|
| `outputCount` | `uint8_t` | **1..16**；0 表示"未注册/不可用" | 上界 `MAX_SUPPORTED_SERVOS`；17 及以上拒绝 |
| `minPulseUs` | `uint16_t` | **500..2500**，且 `< maxPulseUs` | 与 `pwmOutputSetRange()` 的有效区间一致 |
| `maxPulseUs` | `uint16_t` | **500..2500** | 50 Hz 帧长 20000 us，2500 us 仍可容纳 |
| `freqHz` | `uint32_t` | PWM：**50..400**；SBUS：**71** 或 **142**；0 = provider 自定时 | 现有目标一律 50 |
| `protocol` | `outputProtocol_t` | `OUTPUT_PROTOCOL_PWM`=0 / `SBUS`=1 / `SBUS_PWM`=2 | 与 iNav `servoProtocolType_e` 同名同序 |
| `supportsInversion` | `bool` | `false` / `true` | SBUS 必须声明 `true`；ESP32-C6 的 HP/LP UART 均支持线路反相 |

不新增 `pins` 字段：引脚属于 TARGET 与 `port_config.c` 的引脚资源池，
provider 只声明它能驱动多少路、什么协议。

---

## 4. 验收方法

### 4.1 现有回归门（必须继续通过）

构建（仓库约定命令，`docs/fc/03-interface-and-acceptance.md:427-429`）：

```bash
cmake -S test -B test/build
cmake --build test/build
```

命令与期望输出：

```bash
./test/build/test_mixer
```

期望尾部：

```text
14 Tests 0 Failures 0 Ignored
OK
```

```bash
./test/build/test_rc_output
```

期望尾部：

```text
27 Tests 0 Failures 0 Ignored
OK
```

这两条证明 16 槽求值、`min(count,16)` 截断与 ARM/failsafe 未被 provider
改造破坏。

### 4.2 provider 契约测试（实现时新增）

测试文件 `test/spec/test_output_provider.c`，CMake 目标
`test_output_provider`，内容：

1. 注册一个假 provider：`outputCount = 16`、`minPulseUs = 1000`、
   `maxPulseUs = 2000`、`freqHz = 50`、`protocol = OUTPUT_PROTOCOL_PWM`。
2. 装载一组驱动全部 16 个 `targetChannel` 的规则。
3. 调用 `mixerApply(&rc, &ctl, pulses, 16, 20000)`，再走 provider sink。

断言（缺一不可）：

- `TEST_ASSERT_EQUAL_UINT8(16, providerApplyCount)` — sink 收到 16 路；
- `pulses[15]` 由第 16 槽的规则推导，不等于中性值；
- 注册 `outputCount = 17` 的 provider 返回 `false`，活动 provider 不变。

命令：

```bash
cmake --build test/build --target test_output_provider
./test/build/test_output_provider
```

期望尾部（Unity，退出码 0）：

```text
OK
```

失败时 Unity 打印 `FAIL` 并以非 0 退出。

### 4.3 硬件事实（已测，不得扩大表述）

9 路 PWM 在默认 1000–2000 us 范围内为 **50 Hz，已用示波器验证**
（历史桥目标台架记录；当前 `FC_C6_GY87` 为 7 路 PWM，该记录不自动适用于 FC）。
SBUS provider 的波形尚无任何测量，本规格不声称其可用。
