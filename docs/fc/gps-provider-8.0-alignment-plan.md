# 完整 GNSS 支持 — iNav 8.0 对齐方案

状态：**已实施（host 验证通过；台架未执行）**
日期：2026-11-12
基线：`/home/felix/Downloads/inav`（iNav 8.0.0）
上位机基准：iNav Configurator 8.0.1
目标：实现与 iNav 8.0 行为集合一致的完整 GNSS 支持。**NMEA 与 UBX 都必须是完整实现**，
不是二选一，也不再把差异项留作“后续”。

---

## 0. “完整”的定义

以 iNav 8.0 的行为集合为准，包含：

1. **四个 provider**：`UBLOX`、`MSP`、`FAKE`、`NMEA`（iNav 8.0 枚举顺序）。
2. **NMEA provider**：GGA/RMC 解析（只接受 GP/GN talker）、RMC 日期/时间、autobaud 逐档
   轮询、不向纯 NMEA 模块写配置；fix 非零按 iNav 置 `GPS_FIX_3D`（NMEA 不报告 fix 类型）；
   GGA hdop × `GPS_HDOP_TO_EPH_MULTIPLIER(2)` 填 eph/epv 且 `validEPE=false`；
   `validVelNE/validVelD=false`；fix 超时 `GPS_TIMEOUT=1000 ms`。不解析 VTG（iNav 不解析）。
3. **UBX provider**：autobaud（PUBX 扫描，受 `gps_auto_baud_max` 限制）、MON-VER 版本识别、
   按版本分支配置、解析 NAV-PVT / NAV-SOL / NAV-STATUS / NAV-VELNED / NAV-POSLLH /
   NAV-TIMEUTC / MON-VER。
4. **MSP provider**：解析 `mspSensorGpsDataMessage_t`（MSP2 sensor GPS）→ fix；
   fixType 2→2D、>=3→3D（iNav `gps_msp.c`）。
5. **FAKE provider**：实现 `gpsFakeSet()` 等价注入接口（iNav `gps_fake.c` 不是固定常量，
   由调用者传入 fixType/numSat/llh/velNED/time）。
6. **数据模型**：llh、velNED、groundSpeed/course、numSat、fixType（0/1/2 = NO/2D/3D）、
   hdop、eph/epv、UTC 日期时间、valid 标志。内部航向保持本仓库 cdeg；对外 MSP
   按 iNav 输出 `groundCourse = cdeg / 10`（deg×10）。
7. **参数**：provider、sbas_mode、dyn_model、auto_config、auto_baud、auto_baud_max、
   ublox_use_galileo/beidou/glonass、min_sats、ublox_nav_hz。
8. **统计与遥测**：errors / timeouts / packetCount / lastMessageDt；`MSP_GPSSVINFO`
   按 iNav 8.0 的 5 字节 stub 输出（`1, 0, 0, hdop/100, hdop/100`）；
   `MSP_RAW_GPS` / `MSP_COMP_GPS` / `MSP_GPSSTATISTICS` 使用真实数据。
9. **有效性判定**：3D fix 且 `numSat >= gps_min_sats`。
10. **MSP 与 CLI**：GPS 相关 MSP 命令的编号、长度、字段偏移、单位与 iNav 8.0 一致；
    CLI `get/set gps_*` 的输出格式、枚举名、范围与 iNav 一致。

---

## 1. iNav 8.0 基准事实

| 组件 | 文件/行 | 行为 |
|---|---|---|
| provider 枚举 | `io/gps.h:35-41` | `UBLOX=0, MSP=1, FAKE=2, NMEA=3` |
| 参数表 | `fc/settings.yaml:1845-1910` | 11 个 GPS 参数；默认 dyn_model=AIR_2G、min_sats=6、auto_baud_max=230400 |
| NMEA | `io/gps_nmea.c`（340 行） | 只接受 GP/GN talker；GGA/RMC；fix 非零 → `GPS_FIX_3D`；eph/epv = hdop×2 且 `validEPE=false`；RMC `ddmmyy` + `hhmmss.sss` → `gpsSol.time`；autobaud 逐档轮询；`GPS_TIMEOUT=1000 ms`；**不写配置** |
| UBX | `io/gps_ublox.c`（1316 行） | PUBX 扫描 autobaud；MON-VER 版本；按版本配置；解析 PVT/SOL/STATUS/VELNED/POSLLH/TIMEUTC/MON-VER；fix 映射 `fixValid && fix_type==2/3` |
| UBX 配置 | `io/gps_ublox.c:980-1060` | M9+ 用 CFG-VALSET；M8 用 CFG-MSG；更老设备用旧 CFG-MSG |
| MSP provider | `io/gps_msp.c`（114 行） | `mspSensorGpsDataMessage_t` → `gpsSol`；fixType 2→2D、>=3→3D |
| FAKE provider | `io/gps_fake.c`（100 行） | `gpsFakeSet()` 注入接口（参数由调用者传入） |
| min_sats | `io/gps.c:286,379` | `fixType == 3D && numSat >= gpsMinSats` |
| 统计 | `io/gps.c`、`gps_ublox.c:842-879`、`gps_nmea.c:199,248` | errors / packetCount / timeouts / lastMessageDt |

UBX 解析字段（`gpsParseFrameUBLOX`）：

| 消息 | 填充 |
|---|---|
| MON-VER | 硬件版本 00040005/00040007/00070000/00080000/00190000/000A0000 → UBX5/6/7/M8/M9/M10 |
| NAV-PVT | fixType、lon/lat、alt、velNED、groundSpeed、groundCourse、numSat、eph/epv、hdop、dateTime |
| NAV-SOL | fixType、numSat、hdop |
| NAV-STATUS | fixType |
| NAV-VELNED | groundSpeed、groundCourse、velNED |
| NAV-POSLLH | lon/lat、alt、eph/epv |
| NAV-TIMEUTC | dateTime |

autobaud：

- UBX：遍历 `115200, 57600, 38400, 19200, 9600, 230400, 460800, 921600`，跳过高于
  `autoBaudMax` 的档位；每档切端口并发送 `$PUBX,41,1,0003,0001,<目标>,0*CS`；
  延时 `GPS_BAUD_CHANGE_DELAY=100 ms`；最后切回端口目标波特率。
- NMEA：逐档轮询 `autoBaudrateIndex`，等待合法语句；纯 NMEA 模块不写配置。

---

## 2. 本仓库现状与差距

| 项 | 现状 | 差距 |
|---|---|---|
| provider | 5 项（含 UBLOX7），`NMEA=3` 但 `MSP_FC_GPS_PROVIDER_NMEA=4` | 改为 4 项；统一常量 |
| NMEA | GGA/RMC/VTG；任意 talker；超时 2000 ms；无日期 | 按 iNav：只 GGA/RMC、GP/GN、超时 1000 ms；补 RMC 日期 |
| NMEA fix 类型 | `applyGga` 直接存 GGA quality（1/2/4/5），`valid = quality>=2` | 按 iNav：非零 → `GPS_FIX_3D`，零 → `GPS_NO_FIX` |
| NMEA eph/epv | 未填 | hdop×2 → eph/epv，`validEPE=false`；`validVelNE/D=false` |
| NMEA provider 配置 | `fc_main` 无条件启动 UBX 配置 | iNav 的 NMEA provider 不写配置；仅在 UBLOX provider 启动 |
| NMEA autobaud | 无；固定端口波特率 | 补逐档轮询 |
| UBX 解析 | **无**，仅配置；UBLOX 下靠 NMEA 输出 | 补 7 类消息解析 |
| UBX fix 映射 | 无 | `fixValid && fix_type==2/3` → 2D/3D，否则 NO_FIX |
| UBX 配置 | 旧式 CFG-PRT/RATE/SBAS/GNSS/NAV5/CFG-MSG GGA+RMC | 补版本识别与 M9+/M8/老设备分支；dynModel 按分支写 |
| UBX autobaud | 无，仅日志 | 补 PUBX 扫描 + autoBaudMax |
| MSP provider | 无（`checkGpsProvider()` 拒绝） | 补 `mspSensorGpsDataMessage_t` 解析 |
| FAKE provider | 无（拒绝） | 补 `gpsFakeSet()` 等价注入接口，不是固定常量 |
| MSP 航向单位 | `MSP_RAW_GPS` 直接写 `courseCdeg`（deg×100） | iNav 写 `groundCourse`（deg×10），输出需 `/10` |
| MSP_RAW_GPS no-fix | 无 fix 时零帧 | 按 iNav 写当前 solution；`gpsResetSolution` 置 fixType=NO_FIX、numSat=0、hdop/eph/epv=9999、flags=false，llh 不强制清零 |
| MSP_SET_RAW_GPS | 未实现 | 按 iNav 14 字节注入 fix/numSat/lat/lon/alt/speed |
| MSP2_INAV_GPS_UBLOX_COMMAND | 未实现 | 按 iNav：≥8 字节且 provider=UBLOX 时透传 |
| MSP2_INAV_MISC 的 sbas | `reply[12]` 写 0 | 写 `gps_sbas_mode` |
| CLI gps_* | 缺 dyn_model/min_sats/auto_baud_max 的枚举/范围 | 按 `settings.yaml` 补名称/范围/默认 |
| 数据模型 | `gnssFix_t` 无 eph/epv/dateTime/validTime | 扩展字段 |
| 参数 | 8 个；缺 dyn_model/min_sats/auto_baud_max | 补 3 个 |
| min_sats | 无判定 | 加入 solution 有效性 |
| GPSSTATISTICS | 全 0，注释误称无 GPS 驱动 | 接真实计数 |
| GPSSVINFO | 命令不存在 | 加 iNav 5 字节 stub |
| 串口 | 无运行时改波特率 | 增加 `serialSetBaudRate` 等价能力 |
| 存储 | gps PG 块为 7.x 字段布局 | gps PG 块 version 1→2，按 iNav `PG_RESET_TEMPLATE` 语义重置为默认 |

---

## 3. 数据模型

扩展 `main/nav/nmea.h` 的 `gnssFix_t`，字段集合对齐 iNav `gpsSolutionData_t`；内部命名可沿用本仓库，但对外 MSP/CLI 的字段与单位严格按 iNav：

```
latE7, lonE7, altMm, speedCms, courseCdeg, fixType, satellites, hdop,
timestampMs, valid, utcMsOfDay,
velNE_cms[2], velD_cms, validVelNE, validVelD,
新增：ephCm, epvCm, validEPE,
      year, month, day, hour, minute, second, millis, validTime
```

`position.c` 与 `nav.c` 继续使用现有字段；新增字段只供 MSP / 遥测 / 日志读取。
UBX 驱动内部把 u-blox 单位转换为本仓库单位（alt → mm、速度 → cm/s、航向 → cdeg）。
`gnssFix_t.courseCdeg` 是内部 cdeg；`MSP_RAW_GPS` 输出时 `/10`，转为 iNav 的 deg×10。

---

## 4. 分阶段实施

### P1 — provider、参数、存储（基础）

| 文件 | 变更 |
|---|---|
| `main/nav/gnss_uart.h` | `gpsProvider_e` 改为 4 项 |
| `main/nav/gnss_uart.c` | 删 UBLOX7 分支；provider 选择按 4 项 |
| `main/config/param.c` | enum 表 4 项；删除 `checkGpsProvider()` 拒绝逻辑；无驱动时按 iNav 关闭 GPS 功能（`featureClear(FEATURE_GPS)` 等价）；注释改 8.0 |
| `main/config/param_defaults.c` | 范围 0..3；追加 `gps_dyn_model`、`gps_min_sats`、`gps_auto_baud_max` |
| `main/config/param_inav_index.c` | 新增 `gps_dyn_model=20`、`gps_auto_baud_max=362`、`gps_min_sats=366` |
| `main/config/pg.h` / `pg.c` | `gpsConfig_t` 按 iNav 字段顺序：provider, sbasMode, autoConfig, autoBaud, dynModel, ubloxGalileo, ubloxBeidou, ubloxGlonass, gpsMinSats, ubloxNavHz, autoBaudMax；尾部填充保持 16 B；默认 dynModel=3、minSats=6、autoBaudMax=5 |
| `main/config/storage.h` / `pg.c` | gps PG 块 version 1→2；加载时 version 不匹配按 iNav `PG_RESET_TEMPLATE` 语义重置为默认（provider=UBLOX），不做自定义值映射 |
| `main/protocol/msp/msp_fc.c` | `MSP_FC_GPS_PROVIDER_NMEA` 4→3；`MSP2_INAV_MISC` 的 gps_type 字段随之写 3 |
| `main/uart/serial_port.*`、`hw/hal_uart.h`、`esp32c6/hal_uart.c`、`esp32s3/hal_uart.c` | 增加运行时改波特率（或 close/open 等价实现） |

验收：provider 4 项；旧 NVS 迁移正确；新参数可读写；构建通过。

### P2 — NMEA 完整

| 文件 | 变更 |
|---|---|
| `main/nav/nmea.c` | RMC 解析 `ddmmyy` + `hhmmss.sss` 填入日期时间；只保留 GGA/RMC，删除 VTG；talker 仅 GP/GN；`GPS_TIMEOUT=1000 ms` |
| `main/nav/nmea.c` | no fix 按 iNav `gpsResetSolution`：fixType=NO_FIX、numSat=0、hdop/eph/epv=9999、flags=false |
| `main/nav/nmea.c` | GGA fix 非零置 `GPS_FIX_3D`、零置 `GPS_NO_FIX`；hdop×2 填 eph/epv，`validEPE=false`；`validVelNE/validVelD=false` |
| `main/nav/gnss_uart.c` | NMEA autobaud 逐档轮询（按 `gpsToSerialBaudRate` 顺序），不写配置 |
| `main/fc_main.c` | NMEA provider 不启动 UBX 配置；`gnssUbxInitFromParams()` 仅在 UBLOX provider 调用 |
| `main/nav/nmea.c` | `gnssGetFix()` 增加 `satellites >= gps_min_sats` 与 3D 判定 |

验收：真实 NMEA 接收机在非 9600 时能被轮询到；日期时间正确。

### P3 — UBX 完整

| 文件 | 变更 |
|---|---|
| `main/nav/ubx_cfg.c` | MON-VER 解析硬件版本（5/6/7/M8/M9/M10） |
| `main/nav/ubx_cfg.c` | 配置分支：M9+ CFG-VALSET；M8 CFG-MSG；老设备旧 CFG-MSG |
| UBX 解析模块（文件位置不限） | 解析 NAV-PVT/SOL/STATUS/VELNED/POSLLH/TIMEUTC/MON-VER，校验和、payload 上限 |
| UBX 解析模块 | fix 映射：`fixValid && fix_type==2/3` → 2D/3D，否则 NO_FIX |
| `main/nav/ubx_cfg.c` | dynModel：M9+ 用 VALSET `NAVSPG_DYNMODEL`；M8 及更老用 `configureNAV5` |
| `main/nav/gnss_uart.c` | autobaud：PUBX 扫描 + `gps_auto_baud_max` 上限；扫描后切回目标波特率 |
| `main/nav/gnss_uart.c` | UBLOX provider 收到字节先喂 UBX 解析器；删除 “UBX parser not implemented” |
| `main/fc_main.c` | 10 Hz GNSS 槽按 provider 分派 NMEA/UBX/MSP/FAKE |

验收：M8/M9/M10 接收机均能自动识别并配置；PVT 输出有位置/速度/精度/时间；
非目标波特率能被 autobaud 切换。

### P4 — MSP 与 FAKE provider

| 文件 | 变更 |
|---|---|
| 新增 `main/nav/gps_msp.c/.h` | 解析 `mspSensorGpsDataMessage_t`（MSP2 sensor GPS）→ `gnssFix_t`；fixType 2→2D、>=3→3D |
| 新增 `main/nav/gps_fake.c/.h` | `gpsFakeSet()` 等价接口：由调用者注入 fixType/numSat/llh/velNED/time |
| `main/config/param.c` | 放开 provider 1(MSP)、2(FAKE) 的写入校验 |

验收：MSP 注入的 fix 能驱动 position/nav；FAKE 通过注入接口产生 fix。

### P5 — 统计与遥测

| 文件 | 变更 |
|---|---|
| `main/protocol/msp/msp_fc.c` | `writeGpsStatistics()` 填真实 errors/timeouts/packetCount/lastMessageDt/hdop/eph/epv |
| `main/protocol/msp/msp_fc.c` | 新增 `MSP_GPSSVINFO`(164)，按 iNav 5 字节 stub：`1, 0, 0, hdop/100, hdop/100` |
| `main/protocol/msp/msp_fc.c` | `MSP_RAW_GPS` 的 groundCourse 写 `courseCdeg/10`（iNav deg×10） |
| `main/nav/nmea.c`/`ubx_parse.c` | 统计计数器接入（校验错、payload 超限、包计数） |
| `main/telemetry/*`、`main/bridge/*` | 检查 GPS 字段映射是否需要 eph/epv/dateTime |

验收：Configurator 的 GPS 统计页有真实计数；SVINFO 输出 iNav 5 字节 stub 且不报错。

### P6 — MSP 协议与 CLI 完全适配

#### MSP

| 命令 | 要求（iNav 8.0） |
|---|---|
| `MSP_RAW_GPS`(106) | 18 B：fixType u8、numSat u8、lat u32、lon u32、alt/100 u16(m)、groundSpeed u16、groundCourse/10 u16(deg×10)、hdop u16；无 fix 时写 iNav reset 后的 solution（hdop/eph/epv=9999） |
| `MSP_COMP_GPS`(107) | 5 B：distance(m) u16、direction(deg) u16、heartbeat u16 |
| `MSP_GPSSTATISTICS`(166) | 20 B：lastMessageDt u16、errors u32、timeouts u32、packetCount u32、hdop u16、eph u16、epv u16 |
| `MSP_GPSSVINFO`(164) | 5 B stub：`1, 0, 0, hdop/100, hdop/100` |
| `MSP_SET_RAW_GPS`(201) | 14 B 输入：fixType u8、numSat u8、lat u32、lon u32、alt u16(m)、speed u16；velNED=0、eph/epv=100，注入 solution |
| `MSP2_INAV_MISC`(0x2003) | gps_type=provider、gps_baudrate=0、gps_ubx_sbas=`gps_sbas_mode` |
| `MSP2_INAV_GPS_UBLOX_COMMAND`(0x2050) | dataSize>=8 且 provider=UBLOX：payload 原样发送；否则 ERROR |
| `MSP2_COMMON_SETTING_INFO/SETTING/SET` | gps_* 名称、类型、min/max、enum、默认值、iNav 索引与 8.0 一致 |

#### CLI

参数模式（严格按 iNav `settings.yaml`）：

| 参数 | 模式 | CLI 输出 |
|---|---|---|
| `gps_provider` | LOOKUP | `UBLOX/MSP/FAKE/NMEA` |
| `gps_sbas_mode` | LOOKUP | `AUTO/EGNOS/WAAS/MSAS/GAGAN/SPAN/NONE` |
| `gps_dyn_model` | LOOKUP | `PEDESTRIAN/AUTOMOTIVE/AIR_1G/AIR_2G/AIR_4G/SEA/MOWER` |
| `gps_auto_baud_max` | LOOKUP | `115200/57600/38400/19200/9600/230400/460800/921600` |
| `gps_auto_config` / `gps_auto_baud` / `gps_ublox_use_*` | DIRECT | `0/1`，`Allowed range: 0 - 1` |
| `gps_min_sats` | DIRECT | `Allowed range: 5 - 10` |
| `gps_ublox_nav_hz` | DIRECT | `Allowed range: 5 - 200` |

| 项 | 要求 |
|---|---|
| `get gps_*` | 与 iNav `cliGet` 一致：`name = value` + range 行；LOOKUP 输出枚举名，DIRECT 输出数值 |
| `set gps_* = ...` | 接受枚举名与数值；范围与 `settings.yaml` 一致；错误用 `### ERROR` 格式 |
| `get` / `diff` / `defaults` / `save` | gps_* 参与，行为不变 |
| 索引/顺序 | 与 iNav 8.0 索引一致：18/19/20/360/361/362/363/364/365/366/367 |

验收：MSP 响应字节级比对 iNav；CLI 文本级比对；Configurator 的 GPS/Status/统计页正常。

### P7 — 测试与文档

| 类别 | 内容 |
|---|---|
| host | provider 迁移、NMEA 日期、UBX 7 类消息、autobaud 顺序/上限、min_sats、GPSSTATISTICS、MSP/FAKE、GPSSVINFO |
| 构建 | `FC_C6_GY87`、`FC_S3_GY87` |
| 台架 | NMEA 接收机、u-blox M8/M9/M10 各一轮（接线由硬件方确认） |
| 上位机 | Configurator 8.0.1：provider 4 项、GPS 页、统计页、卫星页 |
| 文档 | `inav-provenance-audit.md` 的 “iNav 6.0” 改注为 7.1.0-RC1；`n1/n2/n3` 状态更新；本方案状态更新 |

---

## 5. 风险与回滚

| 风险 | 处理 |
|---|---|
| 旧 gps PG 块布局不同 | gps PG version 1→2，按 iNav 默认重置；不保留旧值映射 |
| M9+ VALSET 键值写错 | 逐接收机台架验证；保留 M8 旧式分支 |
| 串口运行时改波特率在 C6/S3 行为不一致 | 两 target 分别验证；必要时用 close/open |
| UBX payload 状态机内存/越界 | 固定上限、长度校验、host fuzz 用例 |
| 新字段改变 `gnssFix_t` 宽度 | 只追加字段；检查 host 测试与 MSP 拷贝路径 |
| 重置重复执行 | PG version 匹配后不再重置 |
| NMEA provider 误发 UBX 配置 | 仅在 UBLOX provider 调用配置；host 用例断言 NMEA 下无配置字节 |
| MSP groundCourse 单位 | 对外 `/10`；host 用例比对 iNav 字段 |
| MSP_SET_RAW_GPS 与 HIL 注入冲突 | 明确优先级；host 用例覆盖 |
| 0x2050 需要 UBX 发送通道 | 仅在 provider=UBLOX 时可用；未实现时返回 ERROR |

回滚：按阶段独立提交；P1 的 PG version 回退需同时恢复 1 的接受列表。

---

## 6. 验证门槛

1. host `ctest` 全绿。
2. `FC_C6_GY87`、`FC_S3_GY87` 构建通过。
3. provider 4 项，Configurator 显示与保存一致。
4. NMEA：只接受 GP/GN talker；GGA/RMC（含日期）；fix 非零为 3D；超时 1000 ms；非 9600 可 autobaud；NMEA provider 不写配置。
5. UBX：M8/M9/M10 自动识别、配置、PVT 解析；fix 映射 2D/3D；autobaud 生效。
6. MSP/FAKE provider 可选中并产生 fix。
7. `gps_dyn_model`、`gps_min_sats`、`gps_auto_baud_max` 生效。
8. `MSP_RAW_GPS` / `MSP_COMP_GPS` / `MSP_GPSSTATISTICS` 有真实数据；
   `MSP_GPSSVINFO` 输出 iNav 的 5 字节 stub。
9. 旧 gps PG 块按 version 重置为默认（provider=UBLOX）；不保留旧值映射。
10. `MSP_RAW_GPS` 的 groundCourse = cdeg/10（iNav deg×10）；CRSF/IBUS 单位不变。
11. MSP GPS 命令的长度、偏移、单位与 iNav 一致（含 `MSP_SET_RAW_GPS`、`0x2050`）。
12. CLI `get gps_provider` 输出 `gps_provider = UBLOX` + range；`set gps_provider = NMEA` 生效；
    新参数的枚举/范围与 iNav 一致。
13. no fix 时 `MSP_RAW_GPS` 的 fixType=0、numSat=0、hdop/eph/epv=9999，与 iNav `gpsResetSolution` 一致。

---

## 7. 参考

- `src/main/io/gps.h`（provider、`gpsSolutionData_t`）
- `src/main/io/gps_nmea.c`（NMEA + 日期 + autobaud 轮询）
- `src/main/io/gps_ublox.c`（autobaud、版本、配置、解析）
- `src/main/io/gps_msp.c`、`gps_fake.c`
- `src/main/io/gps_private.h:27`（`GPS_TIMEOUT = 1000 ms`）
- `src/main/io/gps_private.h:29`（`GPS_BAUD_CHANGE_DELAY`）
- `src/main/fc/settings.yaml:1845-1910`（GPS 参数）
- `src/main/fc/fc_msp.c:939-951`（SVINFO stub / GPSSTATISTICS）
- `src/main/fc/fc_msp.c:912-930,2783-2815,3339-3350`（RAW_GPS、SET_RAW_GPS、0x2050）
- `src/main/msp/msp_protocol.h:239-261,294-295`（GPS 命令号）
- `src/main/fc/cli.c:3687-3715,441-510`（`get` 输出与枚举名）
