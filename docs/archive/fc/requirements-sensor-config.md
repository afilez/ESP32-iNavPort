> Historical record. Superseded; not a current source.

# Sensor / GPS / LED Configuration — Requirements

Status: **需求收集，未实现**
Recorded: 2026-10-29
Target: `FC_C6_GY87`
Reference: `/home/felix/Downloads/inav/src/main/fc/settings.yaml` (iNav 8.0.0)

这些项「明显会在本固件中用到」，当前不是缺失就是空壳。本文件只记录需求与
现状证据，不含实现方案。

## 0. 先说一个实测结果：RC Modes 保存是通的

在板上执行：

```
aux 1 1 0 1300 1700
save
```

重启后 `aux` 输出：

```
aux 0 0 0 1500 2100 idle
aux 1 1 0 1300 1700 idle
```

**CLI 写路径 + v18 存储是可用的**（PG 块 id 41 在 `storage.c` 的块表里）。
所以“RC Modes 条目表无法保存”不是 CLI 路径的问题。仍需确认：
- 是 MSP `MSP_SET_MODE_RANGE` 写入路径失败？
- 还是特定参数组合被 `rcModesSetCondition` 拒绝（例如 auxChannel ≥ 12、
  或 permanentId 不在 `s_boxes[]`）？

这一条需要用户补充复现步骤，不能猜。

## 1. 强制指定传感器型号

**需求**
`acc_hardware` / `baro_hardware` / `mag_hardware` 选择具体型号时，必须能探测并
初始化该型号，而不是只有 AUTO 才能工作。

**iNav 依据**
`settings.yaml` 的 `acc_hardware`/`baro_hardware`/`mag_hardware`，
`sensorAccgyroInitForType()` / `sensorHardwareAccSupported()`。

**本树现状（实测）**
- `acc_hardware = 11`（MPU6050）、`baro_hardware = 2`（BMP085）时，`sensors`
  三项全部 `absent`。
- 改为 `1`（AUTO）后，`save` + 重启，同两个器件 `ok`。

**验收**
- [ ] `set acc_hardware = 11` + `save` + 重启，`sensors` 显示 MPU6050 `ok`
- [ ] `set baro_hardware = 2` 同上，显示 BMP180 `ok`
- [ ] typed 与 AUTO 走同一探测路径，结果一致
- [ ] 不支持的型号返回明确拒绝，不静默回退 AUTO

## 2. 传感器校准

**需求**
至少支持加速度计、陀螺仪、磁力计三类校准，结果持久化。

**iNav 依据**
`calib accel` / `calib gyro` / `calib mag`，
`MSP_ACC_CALIBRATION` / `MSP_MAG_CALIBRATION`，
`PG_ACCELEROMETER_CONFIG` / `PG_COMPASS_CONFIG` 的 bias/scale 字段。

**本树现状（代码）**
`cmdCalib` 只识别 `accel` / `gyro` / `abort` / `status`；
**没有 `mag`**，也没有磁力计校准状态机。
`calibProcess()` 的写入路径与持久化位置需在实现时确认。

**验收**
- [ ] `calib accel` / `calib gyro` 可执行并落盘，重启后 bias 保持
- [ ] `calib mag` 存在并完成，结果落盘
- [ ] `calib status` 反映进度与失败原因
- [ ] 校准期间拒绝解锁（如已实现），失败可重试

## 3. 安装角对齐（板 / 磁力计）

**需求**
支持板安装角（roll/pitch/yaw）与磁力计安装角（预设 90° 档位 + 自定义角度），
并真正作用于姿态与磁力计数据。

**iNav 依据**
- `align_board_roll` / `align_board_pitch` / `align_board_yaw`（`PG_BOARD_ALIGNMENT`）
- `align_mag`、`align_mag_roll` / `align_mag_pitch` / `align_mag_yaw`（`PG_COMPASS_CONFIG`）
- `MSP_BOARD_ALIGNMENT`(38/39)、`MSP_SENSOR_ALIGNMENT`(126)

**本树现状（代码证据）**
```c
static void writeBoardAlignment(uint8_t *reply) {
    putU16(&reply[0], 0); putU16(&reply[2], 0); putU16(&reply[4], 0);
}
static int handleBoardAlignmentSet(...) {
    return request->dataSize == MSP_FC_BOARD_ALIGNMENT_SIZE ? 0 : -1;  // 不存储
}
static void writeSensorAlignment(uint8_t *reply) { memset(reply, 0, ...); }
```

- `writeBoardAlignment` 永远回 0,0,0
- `handleBoardAlignmentSet` 只校验长度，**不保存任何值**
- `writeSensorAlignment` 全 0
- `main/attitude/` 里没有任何 board alignment 的应用
- 没有磁力计安装角

这同时违反 `config-surface-policy.md` 第 0 节：空 ACK 冒充实现、
常量冒充状态。

**验收**
- [ ] 板安装角作为参数存在、可读写、`dump` 导出、重启保持
- [ ] 姿态解算应用板安装角（倾斜 90° 安装后 roll/pitch 读数正确）
- [ ] 磁力计安装角存在并作用于航向
- [ ] `MSP_BOARD_ALIGNMENT` / `MSP_SET_BOARD_ALIGNMENT` 回读与写入一致，
      不再返回常量

## 4. GPS 配置

**需求**
GPS 协议、波特率与 UBX 配置可配，而不是只有 serial 功能位 + 固定 9600。

**iNav 依据**
- `gps_provider`（NMEA / UBLOX / …）
- `gps_sbas_mode`、`gps_auto_config`、`gps_auto_baud`
- `gps_ublox_use_galileo` / `gps_ublox_use_beidou` / `gps_ublox_use_glonass`
- `gps_ublox_nav_hz`

**本树现状（参数已存在，消费方为 I5）**

`param_defaults.c` 已有 8 个 GPS 参数（`gps_provider`、`gps_sbas_mode`、
`gps_auto_config`、`gps_auto_baud`、`gps_ublox_use_galileo/beidou/glonass`、
`gps_ublox_nav_hz`），持久化在 v19 的 `gps_config` 块（16 字节：8 字段 +
8 字节 padding）。GNSS 端口波特率仍由 serial 端口波特率索引决定，没有独立的
`gps_baud` 参数。

iNav `gpsConfig_t` 的另外三个字段在本树**没有消费方**，因此不实现：

| iNav 字段 | 本树状态 |
|---|---|
| `dynModel`（`gps_dyn_model`） | not implemented: no local consumer |
| `gpsMinSats`（`gps_min_sats`） | not implemented: no local consumer |
| `autoBaudMax`（`gps_auto_baud_max`） | not implemented: no local consumer |

八个已存在参数的目标消费方（I5 接线）：

| 参数 | 消费方 |
|---|---|
| `gps_provider` | `gnssParserSelect()`（`fc_main.c:578`）；`MSP` / `FAKE` 在写入时拒绝 |
| `gps_auto_config` | 门控 `gnssUbxStart()`（`fc_main.c:749`）；`0` 时不发任何 UBX 字节 |
| `gps_ublox_nav_hz` | `ubxCfgBuildRate()` 生成的 CFG-RATE（`measRate = 1000 / navHz`） |
| `gps_sbas_mode` | I5 新增的 `ubxCfgBuildSbas()`（CFG-SBAS，class `0x06` / id `0x32`） |
| `gps_ublox_use_galileo/beidou/glonass` | I5 新增的 `ubxCfgBuildGnss()`（CFG-GNSS，`0x06` / `0x3E`）的三个 enable 位 |
| `gps_auto_baud` | read and reported, not implemented：GNSS 端口没有运行时换波特率 API；`= 1` 时 init 打印一次 `gps: autobaud not implemented, using the port baud`，`= 0` 不打印 |

UBX 下发序列由 I5 在原有五步之后增加 CFG-SBAS、CFG-GNSS 两个 builder，
CFG-RATE 由固定 5 Hz 改为按参数生成。

**验收**
- [ ] `gps_provider` 存在，取值来自 iNav 枚举
- [ ] GPS 波特率可配，且与 `serial` 端口波特率不冲突
- [ ] UBX 配置下发按 provider 生效（至少 Galileo/BeiDou/GLONASS 开关）
- [ ] `dump` 导出、重启保持
- [ ] 无 GPS 硬件时这些参数仍可存取（只是不生效），不报假成功

## 5. WS2812 LED 灯带配置与纯色输出

**需求**
可通过 CLI 配置灯带长度、开关与视觉蜂鸣，并**能把灯带设为指定纯色**
（用于确认板载 LED 接线完整）。

**iNav 依据**
- `feature LED_STRIP`
- `ledstrip_length`（项目扩展名）
- `ledstrip_visual_beeper`
- `led` / `color` / `mode_color` 命令
- `PG_LED_STRIP_CONFIG`

**本树现状（代码 + 板上实测）**
- `main/led/led_config.h` 已有 API：`ledConfigStripLength()`、
  `ledConfigSetStripLength()`、`ledConfigFeatureEnabled()`、
  `ledConfigSetFeatureEnabled()`、`ledConfigVisualBeeper()`、
  `ledConfigApplyStrip()`、`ledConfigSetColor()`、`ledConfigRender()`、
  `ledConfigStripWrite()`
- `led_strip.c` 有 `ledStripSetPixel(index, r, g, b)`
- `feature_led_strip`、`ledstrip_length` 参数存在，`set` + `save` + 重启
  实测能保存
- **`led` CLI 是 `cmdStub`**，板上返回 `### ERROR: unavailable`
- **没有纯色输出命令**，也没有任何 CLI 入口能设置像素颜色
- **FC_C6_GY87 没有定义 `TARGET_LED_STRIP_GPIO`**，`resource` 里 GPIO8 显示
  `FREE`；但 `docs/hardware_design.md:204` 记录 GPIO8 是板载 WS2812 DIN
  （1 像素）

**结论：该功能未实现。** 硬件存在（GPIO8），软件没有接上。

**验收**
- [ ] FC_C6_GY87 定义灯带引脚（GPIO8），`resource` 显示 `LED STRIP`
- [ ] `led` 命令存在，能设置纯色并立即刷新（颜色形式在实现前需与需求方确认，
      不得自创）
- [ ] 板载 LED 能被设为纯白，用于确认接线完整
- [ ] `feature LED_STRIP` 与 `feature_led_strip` 双向一致
- [ ] 无灯带硬件时命令报告不可用，不静默

## 优先级建议

| 项 | 影响 | 建议 |
|---|---|---|
| 安装角（板 + MAG） | 姿态正确性，且当前是空壳 | P0 |
| 传感器强制指定 | 台架无法复现固定硬件 | P0 |
| 磁力计校准 | MAG 安装角与航向的前提 | P1 |
| GPS 配置 | 导航/遥测前提 | P1 |
| LED strip | 状态显示，非飞行必需 | P2 |

## 与其它文档的关系

| 文档 | 关系 |
|---|---|
| `docs/fc/config-surface-policy.md` | 空 ACK / 常量冒充状态属违规 |
| `docs/fc/requirements-msp.md` | `MSP_BOARD_ALIGNMENT` 等命令的对齐 |
| `docs/fc/requirements-output-feature.md` | `feature` 命令与 LED_STRIP 位 |
| `.sisyphus/notepads/fc-bringup/backlog.md` | D1（传感器）、D2（0x2C） |
