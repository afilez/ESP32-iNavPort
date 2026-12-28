# GNSS 对齐需求清单（iNav 8.0 机械枚举）

状态：重新收集版。来源为 iNav 8.0.0 `/home/felix/Downloads/inav`，不是记忆或方案摘要。
本文件只定义“应有什么”和“本仓库现状”；不把计划文字当作 iNav 证据。

> **返工状态（2026-11-13，host）**：本文件 §1–§4 是返工前的机械枚举基线。
> 返工后的验收与消费面状态以 `gnss-acceptance-tests.md`、
> `gnss-consumer-acceptance.md` 和 `gnss-conformance-matrix.md` 为准。
> host 已对齐（96/96；定向 6/6）；A1、A3–A8 PASS，A2 撤回；台架
> **用户确认部分通过（2026-11-13）**：GNSS 通讯、MSP、CLI 正常；无原始捕获，其余消费面未逐项验证；S3 构建 PASS（`sensor_converter.bin` 0x90dc0 bytes，43% free），runtime 未验证。
> 证据：`docs/fc/evidence/GNSS/rework/2026-11-13-host-tests.txt`。

## 0. 枚举方法与封闭性

使用的枚举命令：

```bash
grep -n 'CLI_COMMAND_DEF.*gps\|CLI_COMMAND_DEF.*GPS\|CLI_COMMAND_DEF.*gnss\|CLI_COMMAND_DEF.*ublox' src/main/fc/cli.c
grep -rn 'MSP_RAW_GPS\|MSP_COMP_GPS\|MSP_GPSSVINFO\|MSP_GPSSTATISTICS\|MSP_SET_RAW_GPS\|MSP2_INAV_GPS_UBLOX_COMMAND\|MSP2_SENSOR_GPS\|MSP_SENSOR_STATUS' src/main/msp src/main/fc/fc_msp.c
grep -n 'gps_' src/main/fc/settings.yaml
grep -rl 'gpsSol\|GPS_FIX\|SENSOR_GPS\|gpsStats' src/main --include=*.c
```

结果：

- CLI GPS 命令：**2** 条。
- MSP GPS/状态相关命令：**8** 条（另有 MISC 的 3 个 GPS 字段）。
- GPS 参数：**11** 个。
- 引用 `gpsSol/GPS_FIX/SENSOR_GPS/gpsStats` 的 iNav C 文件：**42** 个；其中生产文件 5 个，消费文件 37 个。

状态标记：`实现` / `偏差` / `部分` / `缺失` / `N/A`。

## 1. 生产面（必须全部对齐）

| iNav 文件/函数 | 行为 | 本仓库 | 状态 |
|---|---|---|---|
| `io/gps.c` | 状态机、超时、`SENSOR_GPS`、`GPS_FIX`、统计、boot delay | `nav/gnss_solution.c` | 部分：无 3000 ms boot delay |
| `io/gps_nmea.c` | GP/GN GGA/RMC、hdop×2、RMC 时间、autobaud、不写配置 | `nav/nmea.c`、`nav/gnss_uart.c` | 偏差：autobaud 一档/超时、100 ms 阻断读取、GGA UTC、packetCount 白名单 |
| `io/gps_ublox.c` | 帧解析、版本、能力、VALSET/M8/旧配置、autobaud | `nav/ubx_parse.c`、`nav/ubx_cfg.c`、`nav/gnss_uart.c` | 偏差：`configureGNSS` 未按能力省略块；运行期 hw 未知不先 pollVersion |
| `io/gps_msp.c` | 52 B → `gpsSol` | `nav/gps_msp.c` | 实现 |
| `io/gps_fake.c` | `gpsFakeSet()` | `nav/gps_fake.c` | 偏差：`validTime`/hdop 条件与 iNav 字面不同 |
| `io/gps_private.h` | `GPS_TIMEOUT/GPS_INIT_DELAY/GPS_BOOT_DELAY` | `nav/gnss_solution.h` | 部分：缺 `GPS_BOOT_DELAY` 使用 |

## 2. 外部接口

### 2.1 CLI 命令（iNav `fc/cli.c:4822-4826`）

| 命令 | iNav 行为 | 本仓库 | 状态 |
|---|---|---|---|
| `gpspassthrough` | `cliGpsPassthrough()` → `gpsEnablePassthrough(cliPort)`，双向阻塞透传 | `console.c:284` 绑 `cmdStub` | 缺失（stub） |
| `gpssats` | `cliUbloxPrintSatelites()`，打印 UBX 卫星 | 命令表无此条 | 缺失 |

### 2.2 MSP 命令

| 命令 | iNav 行为 | 本仓库 | 状态 |
|---|---|---|---|
| `MSP_SENSOR_STATUS` 151 | 字节 5 = `getHwGPSStatus()`：0 NONE/1 OK/2 UNAVAILABLE/3 UNHEALTHY | `msp_fc.c` | 已按 iNav 修正（未提交） |
| `MSP_RAW_GPS` 106 | 当前 `gpsSol`，alt/100、course/10 | `writeRawGps()` | 实现 |
| `MSP_COMP_GPS` 107 | 距离 m、方向整度、heartbeat | `writeCompGps()` | 实现 |
| `MSP_GPSSVINFO` 164 | `1,0,0,hdop/100,hdop/100` | `writeGpsSvinfo()` | 实现 |
| `MSP_GPSSTATISTICS` 166 | 20 B 统计 | `writeGpsStatistics()` | 实现；测试用本地 stub，未证明真实集成 |
| `MSP_SET_RAW_GPS` 201 | 14 B；不写 hdop；fix/numSat/lat/lon/alt/speed；velNED=0；eph/epv=100 | `handleSetRawGps()` | 偏差/发明：写 `hdop=9999` |
| `MSP2_INAV_GPS_UBLOX_COMMAND` 0x2050 | provider=UBLOX 且端口存在时原样写 | `handleGpsUbloxCommand()` | 偏差：短写返回 ERROR（iNav 不检查） |
| `MSP2_SENSOR_GPS` 0x1F03 | 52 B → provider 解码 | `gps_msp.c` | 实现 |
| `MSP2_INAV_MISC` 0x2003 | `[10]=provider,[11]=0,[12]=sbasMode` | `writeInavMisc()` | 实现 |

### 2.3 参数（11 个）

`gps_provider, gps_sbas_mode, gps_dyn_model, gps_auto_config, gps_auto_baud,
gps_auto_baud_max_supported, gps_ublox_use_galileo, gps_ublox_use_beidou,
gps_ublox_use_glonass, gps_min_sats, gps_ublox_nav_hz`

本仓库 11 个均存在；CLI 的 `gpspassthrough/gpssats` 不属于参数面，不能互相替代。

## 3. 消费面（37 个 iNav 文件，按本仓库功能映射）

### 3.1 FC/观测

| iNav 消费者 | iNav 行为 | 本仓库 | 状态 |
|---|---|---|---|
| `fc/fc_core.c:597-601` | 解锁提示区分 GPS fix | 无对应 | 缺失 |
| `fc/fc_msp_box.c:486` | packed bit3 = `SENSOR_GPS` | `packSensorStatus()` | 已修正（未提交） |
| `fc/fc_tasks.c:170-180` | GPS 任务调度 | `fc_main.c housekeepingSlot` | 实现 |
| `fc/cli.c:4049-4116` | 解锁 blocker/GPS 状态打印 | 无对应 | 缺失/部分 |
| `sensors/diagnostics.c:178-196` | `getHwGPSStatus()` | `gpsStatusCode()` | 已修正（未提交） |

### 3.2 导航/失效

| iNav 消费者 | iNav 行为 | 本仓库 | 状态 |
|---|---|---|---|
| `navigation/navigation_pos_estimator.c:183-192` | GPS 位置进入估计器，需 `SENSOR_GPS`/fix | `nav/position.c positionUpdate` | 部分：无丢失/恢复消费测试 |
| `navigation/navigation.c:1431,1514,1651...` | `GPS_FIX_HOME`、RTH/降落/failsafe | `nav/nav.c`、`fc_main.c fcNavSolutionValid` | 部分：未逐条核对 |
| `navigation/navigation_fw_launch.c:428` | GPS 航向/地速参与发射判定 | `nav/fw_launch.c:431` | 部分 |
| `navigation/rth_trackback.c` | GPS 航向 trackback | 无对应 | N/A |
| `flight/failsafe.c:363-367` | GPS fix/home 参与 failsafe | `rc/failsafe.c` 无 GPS 专项 | 缺失 |
| `fc/fc_core.c` | GPS fix 提示 | 无 | 缺失 |

### 3.3 遥测

| iNav 消费者 | iNav 行为 | 本仓库 | 状态 |
|---|---|---|---|
| `telemetry/crsf.c:208-219,471-476` | 有 GPS feature 就发 GPS 帧；高度取估计位置 Z | `telemetry/crsf_telem.c` | 偏差：无 fix 不发帧；高度取 GPS alt |
| `telemetry/ibus_shared.c:141-149,234-242` | fix 0/2D/3D 映射、home、HDOP | `bridge/ibus_telemetry.c` | 已实现（host）：SENSOR_GPS 通信门控、fix 0/2D/3D、home 500、HDOP*10；无通信时 status 仅 mode |
| `telemetry/jetiexbus.c:366-396` | 9 个 GPS 项：Sats、Long/Lat（`calcGpsDDMMmmm`）、Speed、H-Distance/H-Direction、Heading、Altitude，以及 Trip Distance | `main/telemetry/jeti_telem.c`：GPS Sats/Lon/Lat/Speed/Heading/Altitude 由 `gnssGetFix`、H-Distance/H-Direction 由 home/position 保护、Trip Distance 按 D26 输出 0；`FEATURE_GPS` 使能与动态开关原样保留 | 已实现（host 验证）；无台架证据（bench missing），Trip Distance=0 为登记偏差 |
| `telemetry/ltm.c`、`hott.c`、`mavlink.c`、`smartport.c`、`srxl.c`、`ghst.c`、`sbus2.c`、`sim.c` | 各自 GPS 字段 | 本仓库未实现这些遥测 | N/A |

### 3.4 OSD/LED/Dashboard

| iNav 消费者 | iNav 行为 | 本仓库 | 状态 |
|---|---|---|---|
| `io/osd.c`、`osd_common.c`、`osd_grid.c`、`osd_dji_hd.c` | GPS 坐标、速度、home、fix 元素 | `main/osd/` 无 GPS 消费 | 缺失 |
| `io/ledstrip.c:644-660` | GPS 层按 sats/fix 闪灯 | `led/led_effect.c` 层显式关闭 | 缺失 |
| `io/dashboard.c` | GPS 文本 | 无 | N/A |

### 3.5 飞行数学/其他

| iNav 消费者 | iNav 行为 | 本仓库 | 状态 |
|---|---|---|---|
| `flight/wind_estimator.c:90-100` | 需要 GPS 高度/velNED flags | `nav/wind_estimator.c` | 部分：未逐条核对 |
| `flight/imu.c:333,420-434` | GPS fix/地速参与融合 | 无对应 GPS 融合 | N/A |
| `drivers/pitotmeter/pitotmeter_virtual.c` | GPS 速度作虚拟空速 | 无 pitot | N/A |
| `control/servo_autotrim` 对应 iNav 逻辑 | `isGPSHeadingValid()` = GPS_FIX + sats>=6 + speed>=300 | `servo_autotrim.c` 用 `fix.valid && fixType>=2 && sats>=6...` | 偏差：项目自造 fixType>=2 |
| `programming/logic_condition.c:659-699` | GPS 距离/卫星数/GPS 有效操作数 | 本仓库 logic conditions 无 GPS | 缺失 |
| `blackbox/blackbox.c`、`io/adsb.c`、SITL sim | GPS 记录/ADSB/仿真 | 未实现 | N/A |

## 4. 已确认的偏差/发明/过度设计

| 类型 | 项 | 证据 |
|---|---|---|
| 偏差 | NMEA autobaud 一次只推进一档 | `gps_nmea.c:292-310` vs 本仓库 tick |
| 发明 | 100 ms 内阻断端口读取 | iNav 只延时状态线程 |
| 发明 | GGA UTC 解析 | `gps_nmea.c:134-135` 注释掉 |
| 偏差 | NMEA packetCount 白名单 | `gps_nmea.c:199` 对任意合法帧计数 |
| 偏差 | `configureGNSS` 不按能力省略块 | `gps_ublox.c:323-405` |
| 缺失 | 运行期 hwVersion 未知不 pollVersion | `gps_ublox.c:1220-1240` |
| 偏差 | FAKE `validTime`/hdop 条件 | `gps_fake.c:53-97` |
| 偏差 | HITL fix=0 清 flags | `fc_msp.c:4021-4023` |
| 发明 | `SET_RAW_GPS` 写 `hdop=9999` | `fc_msp.c:2783-2810` |
| 发明 | `0x2050` 短写返回 ERROR | `fc_msp.c:3339-3347` |
| 偏差 | CRSF 无 fix 不发帧、高度源不同 | `crsf.c:208-219,471-476` |
| 缺失 | `GPS_BOOT_DELAY=3000` | `gps.c:528-536`、`gps_private.h:31` |
| 缺失 | LED GPS 层未启用 | `led_effect.c:49` |
| 缺失 | OSD GPS 元素 | `main/osd/` |
| 缺失 | `gpspassthrough`、`gpssats` | `cli.c:4822-4826` |
| 过度设计 | CLI 枚举解析全局“值名优先” | 影响所有 LOOKUP 参数 |
| 过度设计 | 硬件版本枚举改名 M7 以过 grep 门禁 | iNav 名为 UBLOX7 |

## 5. N/A 与待办边界

N/A 仅限本仓库未实现的功能：blackbox、ADSB、MAVLink/LTM/Hott/SmartPort/SRXL/GHST/SBUS2/Sim 遥测、Dashboard、RTH trackback、虚拟空速、GPS-IMU 融合、SITL 仿真。Jeti EX Telemetry 已实现（host 验证；台架未验证，见 `jeti-exbus-telemetry-design.md`）。N/A 不等于已核对；只是本仓库没有对应消费者。

未完成取证的行：导航 RTH/降落、failsafe、OSD/LED/解锁提示的具体验收，以及 UBX 配置/解析的逐字段复核。它们已列在表中，不能用“计划没写”排除。

## 6. 使用规则

1. 新增/删除任何行必须有 iNav 文件:行号。
2. 本表未列出的 iNav GPS 符号/命令，视为清单缺陷，而不是范围变化。
3. “实现”不等于“对齐”；必须同时给出偏差/发明/过度设计判定。
4. 台架未执行时不得写“已验证”。
