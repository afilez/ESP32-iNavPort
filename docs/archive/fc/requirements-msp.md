> Historical record. Superseded; not a current source.

# MSP Protocol Compatibility — Requirements

Status: **需求收集，未实现**
Recorded: 2026-10-29
Target: `FC_C6_GY87`
Reference: `/home/felix/Downloads/inav/src/main/msp/msp_protocol.h`,
`src/main/fc/fc_msp.c` (iNav 8.0.0)

## 目标

Configurator 必须能连接并通过 MSP 看到运行状态，尤其是**舵机输出**
（无论 MANUAL 直通还是 STAB/NAV 闭环），这样即使 PWM 引脚侧还有问题，
也能先确认控制环路在工作。

具体视图：

| Configurator 视图 | 依赖的 MSP 命令 |
|---|---|
| 连接/型号 | `MSP_API_VERSION`(1)、`MSP_FC_VARIANT`(2)、`MSP_FC_VERSION`(3)、`MSP_BOARD_INFO`(4)、`MSP_BUILD_INFO`(5) |
| 状态/模式 | `MSP_STATUS`(101)、`MSP_STATUS_EX`(150)、`MSP_ACTIVEBOXES`(151)、`MSP_BOXNAMES`(119)、`MSP_BOXIDS`(119) |
| 姿态 | `MSP_ATTITUDE`(108)、`MSP_RAW_IMU`(102)、`MSP_SENSOR_STATUS`(151) |
| RC 输入 | `MSP_RC`(105) |
| **舵机输出** | `MSP_SERVO`(103) |
| 电机输出 | `MSP_MOTOR`(104) |
| 混控配置 | `MSP2_INAV_MIXER`(0x2010)、`MSP2_INAV_SERVO_MIXER`(0x2020)、`MSP2_COMMON_MOTOR_MIXER`(0x1005) |
| 舵机配置 | `MSP_SERVO_CONFIGURATIONS`(120) |

## 现状：命令号已一致

本树 `main/protocol/msp/msp_fc.c` 的命令号与 iNav 完全一致：

| 命令 | 号 | 本树 | iNav 布局 |
|---|---|---|---|
| `MSP_MIXER` | 42 | 有 | 1 字节 |
| `MSP_STATUS` | 101 | 有 | 11 字节 |
| `MSP_SERVO` | 103 | 有 | **16 × u16** |
| `MSP_MOTOR` | 104 | 有 | 8 × u16 |
| `MSP_RC` | 105 | 有 | channelCount × u16 |
| `MSP_ATTITUDE` | 108 | 有 | 3 × u16 |
| `MSP_SERVO_CONFIGURATIONS` | 120 | 有 | 16 × 14 字节 |
| `MSP2_INAV_MIXER` | 0x2010 | 有 | 见 `MSP_FC_INAV_MIXER_SIZE` |
| `MSP2_INAV_SERVO_MIXER` | 0x2020 | 有 | 32 × 6 |
| `MSP2_COMMON_MOTOR_MIXER` | 0x1005 | 有（192 字节） | 电机混控表，两段 × 12 项 × 4 × i16 |

## 必修差距

### MSP-001 `MSP_SERVO` 响应长度 5 → 16（P0，阻塞 Configurator 舵机页）

本树：

```c
static uint8_t servoCount(void) {
    uint16_t pulses[MSP_FC_MAX_SERVO_CHANNELS];   // 12
    uint8_t count = mspFcSnapshotServo(pulses);   // = pwmOutputGetPulses() = TARGET_PWM_CHANNELS
    ...
}
static int sizeServo(void) { return (int)servoCount() * 2; }   // 5 * 2 = 10 字节
```

`TARGET_PWM_CHANNELS = 5`，所以 `MSP_SERVO` 只返回 **10 字节**。

iNav：

```c
case MSP_SERVO:
    sbufWriteData(dst, &servo, MAX_SUPPORTED_SERVOS * 2);   // 16 * 2 = 32 字节
```

**影响**：Configurator 期望 32 字节，收到 10 字节，舵机视图无法正确解析。
这是「Configurator 看不到舵机输出」的直接原因，与 PWM 引脚侧无关。

**修法**：固定返回 `MAX_SUPPORTED_SERVOS`（16）个 u16；有效槽之外填 0
（iNav 的 `servo[]` 数组本身是 16 项，未用槽为 0）。

### MSP-002 `MSP_STATUS` 的 cycleTime 与 profile 是常量（P1）

本树：

```c
#define MSP_FC_STATUS_CYCLE_TIME 2000
#define MSP_FC_STATUS_PROFILE    0
putU16(&reply[0], MSP_FC_STATUS_CYCLE_TIME);
reply[10] = MSP_FC_STATUS_PROFILE;
```

iNav 写实测 `cycleTime` 与当前 `current_profile_index`。

**影响**：Configurator 显示固定 2000 µs 的循环时间与永远 profile 0，
与实际调度和 profile 切换不符。

### MSP-003 `MSP2_COMMON_MOTOR_MIXER` 返回电机混控表（已修正，P1）

本树返回 192 字节：两段 × `MAX_SUPPORTED_MOTORS`(12) × 8 字节，每项为
4 个 i16（throttle/roll/pitch/yaw）。第一段是活动 mixer profile 的
`customMotorMixer`，第二段按设计全零（本树只有一个 motor profile）。
写方向 `MSP2_COMMON_SET_MOTOR_MIXER`(0x1006) 接受 9 字节：
1 字节电机索引 + 4 个 i16。

**影响**：无（此前记录的“空白混控页”已消除）。

### MSP-004 `MSP_MIXER` 的返回值语义（P2）
本树返回 `MSP_FC_MIXER_CUSTOM_AIRPLANE`。iNav 8.0.0：

```c
case MSP_MIXER:
    sbufWriteU8(dst, 3); // mixerMode no longer supported, send 3 (QuadX) as fallback
```

iNav 已不再使用该字段，固定回 3。本树返回自定义固定翼值属于项目差异，
需确认 Configurator 是否会据此做分支；若会，改为 3 或明确文档化差异。

### MSP-005 `MSP_SET_FEATURE` 完全缺失（P0，Configurator Features 页无法保存）

本树命令表只有读方向的 `MSP_FEATURE`(0xA1?)：

```c
{MSP_FC_FEATURE, "MSP_FEATURE", 4, NULL, writeFeature, NULL},
```

**没有 `MSP_SET_FEATURE`**。iNav 的写入路径（`fc_msp.c:2741-2748`）：

```c
case MSP_SET_FEATURE:
    if (dataSize == 4) {
        featureClearAll();
        featureSet(sbufReadU32(src));   // 32 位 feature 位掩码
    } else
        return MSP_RESULT_ERROR;
```

**影响**：Configurator 的 Features 标签页勾选后发送 `MSP_SET_FEATURE`，
本树无 handler，勾选无法落盘——这是「FEATURE 开关切换不了」的直接原因。

**修法**：实现 `MSP_SET_FEATURE`，把 32 位掩码映射到本树参数：
- bit 16（`FEATURE_LED_STRIP`）→ `feature_led_strip`
- 未支撑的位 → 报告并丢弃（`inav-cli-compat.md:183`）
- 与 CLI `feature` 命令（R-003）共用同一映射函数

### 实测记录：参数本身能保存

板上实测 `set feature_led_strip = 0` + `save` + 重启：

```
feature_led_strip = 0
```

**说明存储与参数路径是好的**，坏的是命令入口：
- `feature LED_STRIP` → `### ERROR: unavailable`（`cmdStub`）
- `led` → `### ERROR: unavailable`（`cmdStub`）
- `MSP_SET_FEATURE` → 未注册

### MSP-006 传感器与 I2C 参数缺枚举元数据（P1，Configurator 显示数字）

Configurator 的 Configuration 页把 `acc_hardware` / `baro_hardware` /
`mag_hardware` / `i2c_speed` 显示为索引值，而不是枚举名。

**根因（代码）**

`main/config/param_defaults.c:252-258`：

```c
{ "acc_hardware",  PARAM_DEF_U8, 1, 0, 255, "-" },
{ "baro_hardware", PARAM_DEF_U8, 1, 0, 255, "-" },
{ "mag_hardware",  PARAM_DEF_U8, 1, 0, 255, "-" },
{ "i2c_speed",     PARAM_DEF_U8, 0, 0, 3,   "-" },
```

没有 `enumTable`。`handleSettingInfo()`（`msp_fc.c:1522-1537`）只有
`def->enumTable != NULL` 时才回 `MSP_SETTING_MODE_LOOKUP` 和值名列表；
否则回 `min/max`，Configurator 只能渲染数字。

**数值语义本身是对的**：`acc_hardware = 11` 在 iNav 的
`accelerationSensor_e` 表里正是 `MPU6050`；`i2c_speed` 0..3 也对应
`400KHZ/800KHZ/100KHZ/200KHZ`。缺的只是值名。

**修法**
- 按 iNav `settings.yaml:6-23` 与 `:85-86` 建四张 `paramEnum_t` 表，
  顺序逐字照抄
- 挂到对应 `paramDef_t.enumTable`
- `MSP_SENSOR_CONFIG`(96) 的字节值不变，只补元数据
- 验收：Configurator 的传感器与 I2C 下拉显示名称，且选中后回读一致

### MSP-007 `MSP_SENSOR_ALIGNMENT` 的 gyro/acc/opflow 恒为 0（P2，能力缺口）

`MSP_BOARD_ALIGNMENT`(38/39) 现在读写真实的
`align_board_roll/pitch/yaw`（deci-degree，`paramSet`/`paramGet`）。
`MSP_SENSOR_ALIGNMENT`(126，4 字节，只读) 只有第 3 字节（mag）有真实来源：
`align_mag`；`gyro`、`acc`、`opflow` 恒为 0。

这不是"用 0 冒充测量值"：本树没有 gyro/accel/opflow 的 sensor alignment 参数面
（`MSP_SENSOR_ALIGNMENT` 在 iNav 里对应 `gyro_align`/`acc_align`/`opflow_align`，
本树未移植）。此三字节是**已记录的能力缺口**，Configurator 读到的 0 表示
"无该配置项"，不是"已设为 0"。若将来加入对应参数，必须同时改此表和
`msp_fc.c` 的 `writeSensorAlignment()`。

## 不适用（硬件/平台）

`MSP_SDCARD_SUMMARY`、`MSP_FLASH_*`、`MSP_BLACKBOX_CONFIG`、`MSP_OSD_*`、
`MSP_VTX_*`、`MSP_LED_*`（无对应硬件或后端）——保持报告而不是空 ACK。

## 验收

- [ ] `MSP_SERVO` 响应固定 32 字节（16 × u16），未用槽为 0
- [ ] Configurator 舵机页显示 16 个通道，且槽 0..4 随混控输出变化
- [ ] `MSP_STATUS` 的 cycleTime 来自实际调度，profile 来自当前 profile 索引
- [ ] `MSP2_COMMON_MOTOR_MIXER` 返回与 `mmix` 表一致的内容
- [ ] 所有已注册命令的响应长度与 iNav 逐字节一致，或有明确记录的差异
- [ ] 空 ACK / 常量字段不得伪装成实现（`config-surface-policy.md` 第 0 节）

## 与其它文档的关系

| 文档 | 关系 |
|---|---|
| `docs/fc/inav-cli-compat.md` | CLI 导入导出策略；MSP 是其的运行时对应面 |
| `docs/fc/config-surface-policy.md` | 禁止空 ACK 与常量冒充状态 |
| `docs/fc/requirements-output-feature.md` | 电机/舵机输出域；`MSP_MOTOR`/`mmix` 与本文件交叉 |
| `docs/fc/cli-issues.md` | CLI 侧已发现的偏差 |
