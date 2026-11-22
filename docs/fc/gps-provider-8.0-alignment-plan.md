# 完整 GNSS 支持 — iNav 8.0 对齐方案

状态：**返工中（首轮实现的“完成”结论已撤回；台架用户确认部分通过，完整台架未完成）**
日期：2026-11-13（修订 2）
基线：`/home/felix/Downloads/inav`（iNav 8.0.0）
上位机基准：iNav Configurator 8.0.1
目标：实现与 iNav 8.0 行为集合一致的完整 GNSS 支持。**NMEA 与 UBX 都必须是完整实现**，
不是二选一，也不再把差异项留作“后续”。

---

## 0. “完整”的定义

“完整”不是“解析器能出 fix”，也不是“计划任务全部勾选”。以 iNav 8.0 的行为集合为准，
范围由机械枚举决定，见 `docs/fc/gnss-requirements-inventory.md`。必须同时满足四层：

1. **生产层**：四个 provider（UBLOX/MSP/FAKE/NMEA）的接收、解析、按版本配置、autobaud、
   单位与有效性。NMEA 只 GP/GN 的 GGA/RMC；UBX 解析 PVT/SOL/STATUS/VELNED/POSLLH/
   TIMEUTC/MON-VER；MSP 解码 52 B sensor GPS；FAKE 注入接口。
2. **消费层**：本固件已有的 GNSS 消费者必须按 iNav 使用同一数据和同一失效语义。
   包括位置估计、导航模式/RTH、failsafe、解锁提示、CRSF/IBUS/MSP 遥测、OSD、LED、
   风估计、自动配平、logic conditions。缺失的消费者不能由“计划没写”排除。
3. **可观测层**：MSP/CLI/Configurator 必须能区分
   - 未检测/无通讯；
   - 已通讯但无 fix；
   - 2D/3D fix 与卫星数不足；
   - 超时/恢复。
   `MSP_SENSOR_STATUS` 的 GPS 字节按 iNav `diagnostics.c:178-196` 输出 0/1/2；
   packed bit3 跟随 `SENSOR_GPS`，不是 `fix.valid`。
4. **失效层**：无接收机、错误波特率、无数据、超时、飞行中丢 fix、恢复、NAK、端口未开，
   都必须有 iNav 对应行为，而不是“返回零/静默”。

### 0.1 CLI 命令面与参数面

二者不是一回事，不能互相替代：

- 参数面：11 个 `gps_*` 的 `get/set`；
- 命令面：iNav `cli.c:4822-4826` 的 `gpspassthrough`、`gpssats`。
  `gpspassthrough` 进入双向透传泵；`gpssats` 打印 UBX 卫星。本仓库不得以参数面覆盖这两条。

### 0.2 验收与证据规则

1. **测试先于实现**：每条需求先有验收测试或明确的 `pending` 理由；测试不通过是证据，
   不得为通过而弱化断言或按当前实现改写测试。
2. **每条需求四维判定**：已实现 / 偏差 / 发明 / 过度设计。
3. **发明**：iNav 没有、方案也没有明确要求的行为，禁止补设计；iNav 未定义处标 `UNKNOWN`。
4. **过度设计**：CLI/MSP/参数表、字段长度、端口写入必须有“不得多”的精确断言；
   额外分支、额外 API、死代码、泛化改动走来源审计，不能靠功能测试通过来豁免。
5. **N/A 边界**：本固件没有的功能可以不做，但必须显式列出并说明理由；静默省略算缺陷。
6. **完成判定**：`docs/fc/gnss-acceptance-tests.md` 的对应测试全绿，且四维审计无未解释项；
   仅 `ctest` 全绿或计划勾完不算完成。

### 0.3 返工结果（2026-11-13，host）

状态仍为**返工中**：host 对齐已完成；S3 仅完成构建，runtime 未验证；台架由用户确认 GNSS 通讯/MSP/CLI 正常，但无原始捕获，其余消费面未逐项台架验证。

- 验收：A1、A3–A8 host PASS；A2 已撤回（见 `gnss-acceptance-tests.md`，
  保留撤回说明）；定向套件 6/6 PASS。
- 全量 host：`100% tests passed, 0 tests failed out of 96`。
- C6：`Project build complete.`；`sensor_converter.bin` 已生成。
- S3：构建 **PASS**；`sensor_converter.bin` 0x90dc0 bytes，app 分区剩余
  0x6f240 bytes（43%）。runtime 未验证。
- 参数索引：282 行，唯一、名称可识别、round-trip clean。
- `tools/verify.sh`：exit 1，仅 `check_fixed` 的非 GNSS 项（`main/sensors`
  float/double、`msp_sensor.c` pitot/MSP 的 pi outside units）；host ctest PASS。
- 台架：**用户确认部分通过（2026-11-13）** — GNSS 通讯、MSP、CLI 正常；无原始捕获；OSD/LED/arming/failsafe/CRSF/IBUS/logic 与 UBX 细节未验证。
- 消费面：位置/RTH/failsafe/解锁/CRSF/IBUS/MSP/OSD/LED/风估计/自动配平/
  logic conditions 的 host 测试见 `gnss-consumer-acceptance.md`。

证据：`docs/fc/evidence/GNSS/rework/2026-11-13-host-tests.txt`。因此本方案
不得写“返工完成”。

---

## 1. iNav 8.0 基准事实

| 组件 | 文件/行 | 行为 |
|---|---|---|
| provider 枚举 | `io/gps.h:35-41` | `UBLOX=0, MSP=1, FAKE=2, NMEA=3` |
| 参数表 | `fc/settings.yaml:1845-1910` | 11 个 GPS 参数；默认 dyn_model=AIR_2G、min_sats=6、auto_baud_max=230400 |
| NMEA | `io/gps_nmea.c:123-310` | 只接受 GP/GN talker；GGA/RMC；GGA 时间分支被注释掉；fix 非零 → `GPS_FIX_3D`；eph/epv = hdop×2 且 `validEPE=false`；RMC `ddmmyy` + `hhmmss.sss` → `gpsSol.time`；每次 protocol restart 只设一档并等待数据，超时重启推进下一档，8 档循环，每档 100 ms；`GPS_TIMEOUT=1000 ms`；**不写配置** |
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
- NMEA：`gps_nmea.c:292-310` 每次 protocol restart 只按 `baudRates[]` 取一档，
  `serialSetBaudRate` 后 `GPS_BAUD_CHANGE_DELAY=100 ms`，然后等待接收线程的合法语句；
  若 `GPS_TIMEOUT` 超时，状态机回到 INITIALIZING，下一次 restart 才推进下一档；
  8 档循环，纯 NMEA 模块不写配置。

---

## 2. 返工前基线（历史；返工后结果见 §0.3）

首轮实现/计划的历史结论不再作为完成依据。当前基线由机械枚举与失败验收测试给出：

| 面 | 已核实基数 | 当前状态 |
|---|---|---|
| CLI GPS 命令 | iNav 2 条 | `gpspassthrough`=stub；`gpssats`=缺失 |
| MSP GPS/状态命令 | iNav 8 条 + MISC 3 字段 | 均有入口；`SET_RAW_GPS` hdop、`0x2050` 短写为偏差/发明 |
| GPS 参数 | 11 个 | 均已注册；CLI 文本已对齐 |
| iNav GNSS 引用文件 | 42 个（生产 5、消费 37） | 导航/遥测/OSD/LED/解锁/failsafe 多处缺失或部分实现 |
| 驱动状态 | `MSP_SENSOR_STATUS` GPS 字节、packed bit3 | 已按 iNav 修正但未提交；原实现用 `fix.valid` |
| 启动延迟 | `GPS_BOOT_DELAY=3000` | 未实现 |
| NMEA autobaud | 每次 restart 一档，超时推进下一档，8 档循环 | 现有实现符合；不得改成一次 restart 扫 8 档 |
| NMEA 统计 | 任意合法帧计数 | 当前只计 GGA/RMC |
| GGA 时间 | iNav 注释掉 | 当前仍写入 UTC |
| UBX 配置 | 按能力省略星座块 | 当前总发 4 块；运行期 hw 未知不 pollVersion |
| CRSF | 有 GPS feature 即发帧；高度取估计 Z | 当前无 fix 不发；高度取 GPS alt |
| OSD/LED | GPS 元素/层 | OSD 无消费；LED 层关闭 |
| 解锁/failsafe | GPS fix/home 参与 | 无 GPS 专项 |
| 验收 | 8 条用例失败 | 见 `docs/fc/gnss-acceptance-tests.md` |

首轮 P1–P7 的“验收”文字只证明当时的计划执行，不再证明对齐。返工项必须逐条对照
`docs/fc/gnss-requirements-inventory.md` 与失败测试。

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

## 4. 分阶段实施（历史草案）

以下 P1–P7 保留为首轮实施记录，不代表当前完成标准；完成判定以 §0.2、需求清单和
验收测试为准。任何与本修订冲突的旧“验收”语句均失效。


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
| 文档 | `docs/archive/fc/inav-provenance-audit.md` 的旧树注为 iNav 8.0.0；`n1/n2/n3` 状态更新；本方案状态更新 |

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

1. `docs/fc/gnss-acceptance-tests.md` 中对应需求的测试全绿；测试不得按当前实现放宽。
2. 四维审计（实现/偏差/发明/过度设计）无未解释项；需求清单外的新增符号/分支必须有理由。
3. `FC_C6_GY87`、`FC_S3_GY87` 构建通过只是必要条件，不是完成条件。
4. 生产层：四 provider 行为按 iNav 行号逐条通过；NMEA/UBX/MSP/FAKE 不得互相替代。
5. 可观测层：无接收机、通讯无 fix、2D/3D、卫星不足、超时/恢复在 Configurator/MSP/CLI
   上的表现与 iNav 一致；`MSP_SENSOR_STATUS` 与 packed bit3 同源。
6. 消费层：导航、failsafe、解锁提示、CRSF/IBUS/MSP 遥测、OSD/LED 至少覆盖
   “无 fix / 超时 / 恢复”三类场景；没有 consumer-level 测试的项不算通过。
7. CLI 命令面：`gpspassthrough`、`gpssats` 有可执行验收或明确的 pending 理由。
8. 台架：无接收机或未接线时必须写“未执行”，不得写“已验证”。
9. `ctest` 全绿只能证明测试集合通过；若测试集合缺少需求行，仍判不通过。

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
- `src/main/fc/cli.c:4822-4826,3433-3438`（`gpspassthrough`、`gpssats`）
- `src/main/sensors/diagnostics.c:178-196`（`getHwGPSStatus`）
- `src/main/io/gps.c:392-395,583,528-536`（`SENSOR_GPS`、boot delay、超时）
- `src/main/fc/fc_msp_box.c:486`（packed GPS bit）
- `src/main/telemetry/crsf.c:208-219,471-476,508-511`（CRSF GPS 帧）
- `src/main/telemetry/ibus_shared.c:141-149,234-242`（IBUS GPS 字段）
- `src/main/fc/fc_core.c:597-601`（GPS fix 解锁提示）
- `flight/failsafe.c:364-399,431-435,505-511`（failsafe 消费 estimated fix；估算器归导航模块）
- `src/main/navigation/navigation.c`、`navigation_pos_estimator.c`、`flight/failsafe.c`（消费面）

本仓库审计物：

- `docs/fc/gnss-requirements-inventory.md`
- `docs/fc/gnss-acceptance-tests.md`
