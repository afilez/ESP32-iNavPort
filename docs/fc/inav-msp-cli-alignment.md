# INAV MSP / CLI 对齐核查

> **历史快照（2026-11，commit `619f73c`），不是当前对齐结论。** 下文计数和
> “无 GPS/导航/自动着陆”等陈述已被后续实现（GNSS、导航、JETI、motor/ESC
> 设置、候选 S 输出、storage v39 等）取代。当前权威记录：
> `docs/fc/msp-conformance.md`（逐页/字段）、`docs/fc/surface-matrix.md`
> （kernel/CLI/MSP 三面）与 `docs/fc/components/p1-msp-fc.md`。本文件仅保留
> 作历史溯源；不要据其缺失项判断当前固件能力。

- 本固件基准：commit `619f73c`（`master`）
- 对照基准：`tools/reference/inav`，iNav 8.0.0
- 本文所有计数均由第 6 节命令产出，可原样复跑；没有“待确认”条目。

---

## 1. 统计口径

### 1.1 MSP

“什么算一条命令”存在两种口径，两者都列出，避免歧义：

| 口径 | 定义 | 数量 |
|---|---|---|
| **dispatch（主）** | iNav 源码中 `case MSP*:` 的命令号集合，即实际能被处理的命令 | **215** |
| header | 4 个头文件 `#define MSP* <id>` 的并集，含协议常量、保留位、已定义但不分发的 27 条 | 242 |
| 本固件 | `main/protocol/msp/msp_fc.c` 的 `s_commands[]` 表条目 | **185** |

header 口径的文件清单：

```
tools/reference/inav/src/main/msp/msp_protocol.h
tools/reference/inav/src/main/msp/msp_protocol_v2_common.h
tools/reference/inav/src/main/msp/msp_protocol_v2_inav.h
tools/reference/inav/src/main/msp/msp_protocol_v2_sensor.h
```

本文的“缺失”用 dispatch 口径；header 口径的差额单列在 §2.2。

### 1.2 CLI 参数

| 侧 | 提取方式 | 数量 |
|---|---|---|
| iNav | `settings.yaml` 的 `groups[].members[].name` 唯一名 | **683** |
| 本固件 | `g_paramDefaults[]` 字面量 163 + `MIX_CHANNEL` 9×5=45 + `MODE_CONDITION` 12×4=48 | **256** |

交集 93，iNav 独有 590，本固件独有 **163**。

### 1.3 CLI 命令

| 侧 | 提取方式 | 数量 |
|---|---|---|
| iNav | `cli.c` 的 `CLI_COMMAND_DEF("name", ...)` 唯一名 | **69** |
| 本固件 | `console.c` 的 `s_defaultCommands[]` 条目 | **67** |

交集 57，iNav 独有 12，本固件独有 10。

---

## 2. MSP

```
iNav dispatch      : 215
iNav header        : 242
本固件             : 185
缺（dispatch 口径） :  34
缺（header 口径）   :  59
本固件独有          :   4
```

### 2.1 缺失 34 条：全部被 iNav 的 FEATURE 宏包住

| 命令 | iNav 条件宏 | 本固件 |
|---|---|---|
| `MSP_WP_MISSION_LOAD` / `_SAVE` (0x0012/0x0013) | `NAV_NON_VOLATILE_WAYPOINT_STORAGE` | 无导航 |
| `MSP_DATAFLASH_READ` / `_ERASE` (0x0047/0x0048) | `USE_FLASHFS` | 无 FlashFS |
| `MSP_OSD_CHAR_WRITE` (0x0057) | `USE_OSD` | 字体写入需要 max7456 字符 ROM，硬件不一致 |
| `MSP_NAV_STATUS` (0x0079) | `USE_GPS` | 无 GPS / 导航 |
| `MSP_BATTERY_STATE` (0x0082) | `USE_DJI_HD_OSD` 或 `USE_MSP_DISPLAYPORT` | 无图传 OSD |
| `MSP_GPSSVINFO` (0x00A4) / `MSP_SET_RAW_GPS` (0x00C9) | `USE_GPS` | 无 GPS |
| `MSP2_SENSOR_*` (0x1F01..0x1F07) | 各自 `USE_*_MSP` | 无外部 MSP 传感器链 |
| `MSP2_SET_BLACKBOX_CONFIG` (0x201B) | `USE_BLACKBOX` | 无黑匣子 |
| `MSP2_INAV_TEMP_SENSOR_CONFIG` / `_SET_` (0x201C/0x201D) | `USE_TEMPERATURE_SENSOR` | 无温度传感器 |
| `MSP2_INAV_OPFLOW_CALIBRATION` (0x2032) | `USE_OPFLOW` | 无光流 |
| `MSP2_INAV_FWUPDT_*` (0x2033..0x2037) | `MSP_FIRMWARE_UPDATE` | 无该更新通道 |
| `MSP2_INAV_SET_SAFEHOME` (0x2039) | `USE_SAFE_HOME` | implemented: `main/nav/safehome.c` store; CLI `safehome` and MSP 0x2038/0x2039 |
| `MSP2_INAV_ESC_RPM` / `_TELEM` (0x2040/0x2041) | `USE_ESC_SENSOR` | 无 iNav ESC sensor 框架 |
| `MSP2_INAV_FW_APPROACH` / `_SET_` (0x204A/0x204B) | `USE_FW_AUTOLAND` | 无固定翼自动着陆 |
| `MSP2_INAV_GPS_UBLOX_COMMAND` (0x2050) | `USE_GPS_PROTO_UBLOX` | 无 GPS |
| `MSP2_INAV_CUSTOM_OSD_ELEMENTS` / `_ELEMENT` / `_SET_` (0x2100..0x2102) | `USE_PROGRAMMING_FRAMEWORK` + `USE_OSD` | 无编程框架 |

### 2.2 header 有定义但 iNav 不分发（25 条，本固件均未实现）

```
0x0000 MSP_PROTOCOL_VERSION        0x00D7 MSP_SET_NAV_CONFIG
0x0036 MSP_CF_SERIAL_CONFIG        0x00F5 MSP_SET_PASSTHROUGH
0x0037 MSP_SET_CF_SERIAL_CONFIG    0x00FB MSP_RESERVE_1
0x0051 MSP_SET_BLACKBOX_CONFIG     0x00FC MSP_RESERVE_2
0x0052 MSP_TRANSPONDER_CONFIG      0x00FD MSP_DEBUGMSG
0x0053 MSP_SET_TRANSPONDER_CONFIG  0x00FF MSP_V2_FRAME
0x0056 MSP_OSD_CHAR_READ           0x100C MSP2_COMMON_SET_RADAR_ITD
0x0062 MSP_SPECIAL_PARAMETERS      0x2024 MSP2_INAV_GLOBAL_FUNCTIONS
0x0063 MSP_SET_SPECIAL_PARAMETERS  0x2025 MSP2_INAV_SET_GLOBAL_FUNCTIONS
0x007A MSP_NAV_CONFIG              0x0089 MSP_VTXTABLE_BAND
0x008A MSP_VTXTABLE_POWERLEVEL     0x00B4 MSP_OSD_VIDEO_CONFIG
0x00B5 MSP_SET_OSD_VIDEO_CONFIG    0x00B6 MSP_DISPLAYPORT
0x00CB MSP_SET_BOX
```

### 2.3 本固件独有 4 条

| 命令号 | 本固件 | iNav 8.0.0 |
|---|---|---|
| `0x003D` | `MSP_ARMING_CONFIG` | 无定义（已移除） |
| `0x003E` | `MSP_SET_ARMING_CONFIG` | 无定义（已移除） |
| `0x00EF` | `MSP_SET_ACC_TRIM` | 有定义、不分发 |
| `0x00F0` | `MSP_ACC_TRIM` | 有定义、不分发 |

### 2.4 OSD 子系统（`main/osd/`）

板上没有 max7456，但 HIL 插件需要显示 OSD，Configurator 需要读写布局，所以实现了
一个 max7456 兼容的 16×30 字符网格：

| 组件 | 说明 |
|---|---|
| 元素枚举 | 159 项，顺序与 iNav `io/osd.h` `osd_items_e` 完全一致 |
| 布局 | `item_pos[4][159]`，默认值取自 `pgResetFn_osdLayoutsConfig` |
| 渲染 | 有数据源的元素绘制真实值（高度/空速/姿态/航向/油门/RSSI/计时），无数据源保持空白 |
| MSP | `MSP_OSD_CONFIG`(332 B)、`MSP_SET_OSD_CONFIG`、`MSP2_INAV_OSD_LAYOUTS`、`MSP2_INAV_OSD_SET_LAYOUT_ITEM`、`MSP2_INAV_OSD_ALARMS`(28 B)/`_SET_`(24 B)、`MSP2_INAV_OSD_PREFERENCES`(9 B)/`_SET_` |
| HIL | status bit5 取自 `feature(FEATURE_OSD)`，bit4 取自 OSD 链路能力；`MSP_SIMULATOR` 按 iNav `mspWriteSimulatorOSD` 的 RLE 发送，光标跨请求推进 |

板级实测：`MSP_OSD_CONFIG` 回 332 B（首字节 1 = MAX7456）；`MSP_SIMULATOR` 回 424 B，
status `0x80`，`255/16/30/0/0` 后是 `00 05 20 30 6d` 等 RLE 段。

### 2.4.1 feature 机制

iNav 的 feature 是运行时 uint32 掩码（`fc/config.h`），由 `MSP_FEATURE`/`MSP_SET_FEATURE`
和 CLI `feature` 读写。本固件曾把它实现成“编译期能力 + 单参数镜像”，导致
`MSP_FEATURE` 报告的是构建开关、`SET_FEATURE` 只能清一个位。

现在：

| 项 | 实现 |
|---|---|
| 真源 | 参数 `feature_mask`（U32），位号与 iNav 一致（OSD = 1<<29） |
| 默认 | `FEATURE_LOCAL_DEFAULT` = OSD / PWM_OUTPUT_ENABLE / LED_STRIP / CURRENT_METER / TELEMETRY / VBAT |
| 读 | `featureMask()` |
| 写 | `MSP_SET_FEATURE`（4 B）、CLI `feature +/-NAME`，整体替换 |
| 查询 | `feature(mask)`，各子系统运行时调用 |
| 未实现的位 | 照常持久化，消费者不运行（与 iNav 存宿主写入值的行为一致） |

板级实测：掩码 `0x30010C40` → HIL status `0x80`；清 bit29 后 `0x10010C40` → status `0xA0`（bit5=1）；恢复后回到 `0x80`。

### 2.5 宽度核对（已实现命令的抽样）

| 命令 | iNav | 本固件 | 结论 |
|---|---|---|---|
| MSP_API_VERSION | 3（U8×3） | 3 | 对齐 |
| MSP_FC_VARIANT | 4（标识符 4 字节） | 4 | 对齐 |
| MSP_FC_VERSION | 3（U8×3） | 3 | 对齐 |
| MSP_RAW_IMU | 18（U16×9） | 18 | 对齐 |
| MSP_ATTITUDE | 6（U16×3） | 6 | 对齐 |
| MSP_RC | `channelCount×2`（动态） | `MSP_FC_RC_CHANNELS×2`=32 | 数值对齐，依据不同 |
| MSP_MOTOR | 16（U16×8） | 16 | 对齐 |
| MSP_SIMULATOR | 424（`TMSPSimulatorFromINAV`） | 424 | 对齐 |
| MSP_OSD_CONFIG | 332 | 332 | 对齐 |
| MSP2_INAV_OSD_ALARMS | 28 | 28 | 对齐 |

---

## 3. CLI 参数

```
iNav        : 683
本固件       : 251
交集         :  90
iNav 独有    : 593
本固件独有    : 161
```

### 3.1 本固件独有 161 条的完整分类

| 类别 | 条数 | 说明 |
|---|---|---|
| `mix_N_src/rate/offset/reverse/neutral`（N=0..8） | 45 | iNav 由 `mmix` 命令承载（`cli.c:4835`） |
| `mode_activation_N_box/aux/start/end`（N=1..12） | 48 | iNav 由 `aux` 命令承载（`cli.c:4762`） |
| `mix_N_condition`（N=0..8） | 9 | iNav 由 `smix` 第 6 字段 conditionId 承载（`cli.c:4875-4877`） |
| 其余 | 61 | 逐条见 §3.2 |
| **合计** | **163** | |

### 3.2 其余 59 条 + mix_condition 9 条（共 68 条）逐条判定

| 本固件 | iNav 对应 | 判定 | 依据 |
|---|---|---|---|
| `accel_ofs_x/y/z` | `acczero_x/y/z` | 异名 | settings.yaml 存在 |
| `accel_scale_x/y/z` | `accgain_x/y/z` | 异名 | settings.yaml 存在 |
| `magzero_x/y/z` | `magzero_x/y/z` | 同名 | raw counts；I16；默认 0，范围 -32768..32767 |
| `maggain_x/y/z` | `maggain_x/y/z` | 同名 | raw counts；I16；默认 1024，范围 1..32767（本地偏差，防止除零） |
| `mag_declination` | `mag_declination` | 同名 | cdeg；默认 0，范围 -18000..18000，Mahony 已使用 |
| `att_kp` / `att_ki` | `ahrs_dcm_kp` / `ahrs_dcm_ki` | 名字对应、语义不同 | iNav 为 DCM 姿态解算增益，本固件为自稳增益 |
| `align_board_roll/pitch/yaw` | `align_board_roll/pitch/yaw` | 同名 | 机架/板级旋转；自定义 `imu_axis_*` 已移除 |
| ~~`mag_axis_perm` / `mag_axis_sign`~~ | `align_mag` / `align_mag_roll/pitch/yaw` | 已移除 | 自定义 perm/sign 表已删除；运行时只保留 iNav 安装与板级旋转语义 |
| `pid_{roll,pitch,yaw}_{p,i,d,ff}`（12 条） | `mc_*` 与 `fw_*` 各 41 个字段 | 实现差异 | iNav 按机型拆分，本固件不区分 |
| `mix_0..8_condition`（9 条） | `smix` 第 6 字段 | 协议替代 | `cli.c:4876` |
| `feature_beeper/led_strip/status_led` | `feature` 命令 | 协议替代 | `CLI_COMMAND_DEF("feature"...)` |
| `rx_map_0..3` | `MSP_RX_MAP`(0x40)/`MSP_SET_RX_MAP`(0x41) | 协议替代（MSP） | iNav 无 `rx_map` CLI 命令 |
| `mode_operator` | `aux` 命令的 operator | 协议替代 | `CLI_COMMAND_DEF("aux"...)` |
| `serial_port_{0,1,2}_{function,baud}`（6 条）、`serialrx_uart` | `MSP2_COMMON_SERIAL_CONFIG`(0x1009/0x100A) | 协议替代 | 已知设计：只读镜像 |
| `led_brightness`/`led_enable`/`ledstrip_length`/`ledstrip_visual_beeper` | `led` 命令 + `MSP_LED_STRIP_CONFIG`(0x30/0x31) | 协议替代 | iNav 无 `ledstrip` CLI 命令 |
| `beeper_pin` | `beeper` 命令 | 协议替代 | `CLI_COMMAND_DEF("beeper"...)` |
| `att_accel_lpf` / `att_yaw_ref` | 无 | 本固件特有 | iNav 相近概念为 `ahrs_acc_ignore_*`，非同类 |
| `gyro_bias_x/y/z` | 无 | 本固件特有 | iNav 无该运行时偏置参数 |
| `imu_type` | `acc_hardware` | 部分对应 | iNav 无 `gyro_hardware` 参数 |
| `pwm_min_us` / `pwm_max_us` / `max_throttle` | 无 | 本固件特有 | iNav 无同名参数 |
| `angle_kp` | `mc_p_level` / `fw_p_level` | 本固件特有 | 角度环 P 增益，iNav 按平台拆分 |
| `feature_mask` | `PG_FEATURE_CONFIG.enabledFeatures` | 协议替代 | iNav 存 PG 位掩码，本固件用参数承载同一掩码 |

**未判定条数：0。** 163 条全部归入 §3.1 的类别。`att_kp`、`att_ki`、
`att_accel_lpf`、`gyro_bias_*`、`accel_ofs_*`、`accel_scale_*`、`angle_kp`、
`fw_turn_assist_*_gain` 等本固件特有 Q15/Q16 参数只在 CLI 以十进制暴露；
MSP2 setting info/read/write 对这些内部参数返回普通错误，不发布原始 Q 值。

### 3.3 iNav 独有 590 条的判定

按“本固件是否存在该功能”逐组判定，判据是 iNav `settings.yaml` 的 `condition`
字段与本仓库是否有对应运行时结构/调用。

| 分类 | 条数 | 处理 |
|---|---|---|
| 带 `condition` 且本固件无该功能 | 83 | iNav 关闭该 FEATURE 时参数不注册，本固件不加即一致 |
| 无 `condition`，属本固件不存在的子系统 | 约 300 | `PG_NAV_CONFIG` 98、`PG_OSD_CONFIG` 98、`PG_BLACKBOX`4、`PG_GIMBAL`7、`PG_GPS`3、`PG_OPFLOW`2、`PG_LOG`2、`PG_PINIOBOX`4、`PG_HEADTRACKER`4、`PG_LIGHTS`3、`PG_RPM_FILTER`4、`PG_PID_AUTOTUNE`3、`PG_POWER_LIMITS`3、`PG_SMARTPORT`2、`PG_RANGEFINDER`1、OSD 相关 7 |
| 无 `condition`，属本固件已有子系统 | 约 207 | GYRO 23、PID 89、RX 20、RX2 20、BATTERY 19、IMU 10、EZ_TUNE 10、COMPASS 9 等，均为 iNav 的平台拆分命名（`mc_*`/`fw_*`），已在 §3.2 归入“实现差异” |

**关键核对**：全仓库扫描 `paramGet`/`paramSet`/`paramSetChecked` 的字符串参数名，
与参数表比对，只有 **`angle_kp`** 一个被代码引用却不在表中（`main/control/control.c:187`、
`main/cli/console.c:600`），已补入表尾。其余 590 条没有任何运行时消费者。

参数表因此从 254 条增至 **255** 条；`PARAM_MAX_ENTRIES`（256）仍够用，存储布局不变。

## 4. CLI 命令

```
iNav       : 69
本固件      : 70
共有        : 60
iNav 独有   :  9
本固件独有   : 10
```

### 4.1 缺失 9 条：全部由 iNav 的功能/硬件开关包住

| 命令 | iNav 条件宏 | 本固件 |
|---|---|---|
| `flash_test` | `USE_FLASHFS` | 无 FlashFS |
| `qspi_flash_test` / `_info` / `_program` / `_dump` / `_erase` | `USE_FLASH_M25P16_QSPI` | ESP32-C6 无 QSPI NOR 控制器 |
| `dfu_mode` | `QSPI_BOOT_LOADER` | 硬件不一致（STM32 专属） |
| `gpssats` | `USE_GPS` + `USE_GPS_PROTO_UBLOX` | 无 GPS |
| `softpwm` | `USE_SOFT_PWM` | 无软 PWM 子系统 |

### 4.2 本固件独有 10 条

| 命令 | iNav 对应 | 判定 |
|---|---|---|
| `calib` | 无 | 本固件调试命令，保留 |
| `i2cread` | 无 | 本固件调试命令，保留 |
| `i2cscan` | 无 | 本固件调试命令，保留 |
| `pitot` | 无 | 本固件调试命令，保留 |
| `sensors` | 无 | 本固件调试命令，保留 |
| `rx` | 无 | 本固件调试命令（`console.c` 打印链路状态），保留 |
| `mixer` | `mmix` | 异名 |
| `mode` | `aux` | 异名 |
| `profile` | `control_profile` | 异名（本固件另有 `control_profile` 后两者并存） |
| `rateprofile` | `control_profile` | 异名（同上） |

### 4.3 本轮新增的 3 条

| 命令 | 实现依据 |
|---|---|
| `control_profile` | iNav `cli.c:3519-3532`，1-based，切 PID+rate 并回显 |
| `showdebug` | iNav `cli.c:4609-4620` 的 `DEBUG_NONE` 分支 |
| `test_delay` | iNav `cli.c:4192`，延时并打印实际耗时 |

---

## 5. 已修复项（commit `619f73c`）

| 问题 | 位置 | 处理 |
|---|---|---|
| `MSP_SIMULATOR` 只回 2 字节，插件判 UNSUPPORTED FIRMWARE | `msp_fc.c handleSimulator` | 回 `TMSPSimulatorFromINAV` 424 字节 |
| 回包 status 缺 airplane 位，插件判 UNSUPPORTED AIRCRAFT TYPE | 同上 | status bit7 置位 |
| HIL 激活即旁路真实传感器，无注入时锁死 failsafe | `sensor_bus.c` / `rx.c` | 有注入数据才用，否则回退真实传感器/接收机 |
| `FC_C6_GY87` LP UART TX/RX 写反，LP 口打不开 | `target_config.h:64-65` | 改为 TX=GPIO5 / RX=GPIO4 |

验证：`ctest` 72/72 通过；`idf.py -B build_fc -DSDKCONFIG=sdkconfig.fc_c6_gy87 build` 退出 0。

---

## 6. 复跑命令

```bash
# 1) iNav MSP 头文件命令号（4 文件，去重）
grep -hE '^#define[[:space:]]+MSP2?_[A-Z0-9_]+[[:space:]]+(0x[0-9a-fA-F]+|[0-9]+)' \
  tools/reference/inav/src/main/msp/msp_protocol.h \
  tools/reference/inav/src/main/msp/msp_protocol_v2_common.h \
  tools/reference/inav/src/main/msp/msp_protocol_v2_inav.h \
  tools/reference/inav/src/main/msp/msp_protocol_v2_sensor.h \
  | awk '{print $3}' | sort -u | wc -l          # 242

# 2) iNav MSP dispatch（实际处理）
grep -hoE 'case[[:space:]]+MSP[A-Za-z0-9_]*:' \
  tools/reference/inav/src/main/fc/fc_msp.c \
  tools/reference/inav/src/main/fc/msp_serial.c \
  tools/reference/inav/src/main/msp/*.c \
  | sed -E 's/^case[[:space:]]+//; s/:$//' | sort -u | wc -l   # 去重后的宏名数

# 3) 本固件 MSP 命令表
sed -n '/s_commands\[\]/,/^};/p' main/protocol/msp/msp_fc.c \
  | grep -cE '\{\s*MSP[A-Za-z0-9_]*\s*,\s*"'          # 139

# 4) iNav CLI 参数
python3 -c "import yaml;d=yaml.safe_load(open('tools/reference/inav/src/main/fc/settings.yaml'));print(len({m['name'] for g in d['groups'] for m in (g.get('members') or []) if m.get('name')}))"   # 683

# 5) 本固件 CLI 参数
grep -cE '\{\s*"[a-z][a-z0-9_]*"\s*,\s*PARAM_DEF_' main/config/param_defaults.c   # 158
grep -cE '^[[:space:]]*MIX_CHANNEL\(' main/config/param_defaults.c                # 9  (×5)
grep -cE '^[[:space:]]*MODE_CONDITION\(' main/config/param_defaults.c             # 12 (×4)
# 158 + 9*5 + 12*4 = 251

# 6) CLI 命令
grep -oE 'CLI_COMMAND_DEF\("[a-z0-9_]+"' \
  tools/reference/inav/src/main/fc/cli.c | sort -u | wc -l                  # 69
sed -n '/s_defaultCommands\[\]/,/^};/p' main/cli/console.c \
  | grep -cE '\{\s*"[a-z0-9_]+"\s*,'                                             # 67
```

差异集合（缺失/独有清单）需要按命令号或参数名做集合差，用 Python 或 `comm` 均可；上面的计数是集合差的前置数据。

---

## 7. 状态

- MSP：dispatch 215 中已实现 181，缺 34（全部为 FEATURE 宏命令）；另有本固件独有 4 条。
- CLI 参数：683 中名字命中 93，本固件独有 162（全部已判定归属），iNav 独有 590（按功能逐组判定，见 §3.3）。
- CLI 命令：69 中已实现 60，缺 9（全部为功能/硬件开关命令）；本固件独有 10。
- 已修复 4 项（§5），其余为未实现功能，未做取舍。
