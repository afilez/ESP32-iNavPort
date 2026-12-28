# Jeti EX Bus Telemetry 移植方案

Status: 已实现（host 测试与 C6/S3/NOGYRO 构建通过；台架/硬件项未验证，见 `docs/fc/evidence/jeti/2026-12-28-jeti-exbus-implementation.md`）
Date: 2026-12-28
Scope: 本仓库 FC 固件；包含使 Jeti Ex Telemetry 可工作的 JETIEXBUS 接收机链路。
Reference: `/home/felix/Downloads/inav`（iNav 8.0.0，下称 iNav）——
`src/main/rx/jetiexbus.c`、`src/main/telemetry/jetiexbus.c`、`src/main/fc/fc_tasks.c`。
规范：`AGENTS.md`、`docs/fc/engineering-rules.md`、`docs/fc/uart-port-decoupling.md`、
`docs/fc/uart-half-duplex-design.md`、`docs/fc/config-surface-policy.md`、
`docs/fc/port-fidelity-findings.md`、`docs/fc/handoff/2026-11-20-ibus-rth-analysis.md`。

## 0. 结论与范围

- 本方案已落地：仓库内实现了成对的 `JETIEXBUS` RX provider 与 Ex Telemetry 应答器（实现文件/测试映射与偏差见 §11）。
- **Jeti 数传在 iNav 中不是独立 telemetry 串口功能位**。iNav 的 `serialPortFunction_e`
  (`src/main/io/serial.h:33-56`) 没有 `FUNCTION_TELEMETRY_JETIEXBUS`；Jeti 数传与
  `JETIEXBUS` 接收机共用同一个 125000 8N1 半双工链路：
  - `rx/jetiexbus.c` 打开 `FUNCTION_RX_SERIAL`（`SERIAL_BIDIR`，125000），解析 `0x3E`
    通道帧与 `0x3D` 请求帧，记录 telemetry 请求与时间戳；
  - `telemetry/jetiexbus.c` 在 `handleJetiExBusTelemetry()` 中消费该请求并写回 Ex Telemetry 帧。
- 因此本方案的范围是**成对移植**：`JETIEXBUS` RX provider + Ex Telemetry 应答。
  只移植 `telemetry/jetiexbus.c` 会因没有请求帧来源而成为死代码；若为其新造独立串口功能位、
  独立端口模型或非 iNav 的“传感器设备”模式，属于自发明，禁止。
- 绑定方式沿用 iNav：`FUNCTION_RX_SERIAL` + `serialrx_provider = JETIEXBUS`。
  不新增 `SERIAL_FUNCTION_*` 位；不改 target 引脚表。

## 1. 基准行为提取（REFERENCE_BEHAVIOR）

### 1.1 EX Bus 接收机链路（`src/main/rx/jetiexbus.c`）

| 项目 | iNav 基准 | 证据 |
|---|---|---|
| 波特率/格式 | 125000，1 stop，无 parity（8N1）；`MODE_RXTX`；`SERIAL_BIDIR`；按 `rxConfig->serialrx_inverted` 可选反相 | `rx/jetiexbus.c:63-65,279-286` |
| 通道数 | `JETIEXBUS_CHANNEL_COUNT = 16`（无 `USE_34CHANNELS` 时） | `rx/jetiexbus.c:67-71` |
| 帧起始 | `0x3E` 通道帧；`0x3D` 请求帧；帧头长 `EXBUS_HEADER_LEN = 6` | `rx/jetiexbus.c:74-80,143-152`；`rx/jetiexbus.h:20-36` |
| 帧长上限 | 通道帧 `EXBUS_MAX_CHANNEL_FRAME_SIZE = 6 + 16*2 + 2 = 40`；请求帧 `EXBUS_MAX_REQUEST_FRAME_SIZE = 9` | `rx/jetiexbus.h:20-24` |
| 字节间隔 | 相邻字节间隔 `> JETIEXBUS_MIN_FRAME_GAP (1000 us)` 时复位帧缓冲并把通道/请求状态清零；严格 `>` | `rx/jetiexbus.c:65,155-170` |
| 通道解码 | 每通道小端 uint16，右移 3 位得到微秒值（`value >> 3`） | `rx/jetiexbus.c:116-135,255-261` |
| CRC16 | `jetiExBusCalcCRC16()` 精确算法；通道帧和请求帧都用它校验，结果为 0 表示有效 | `rx/jetiexbus.c:101-114,245,524` |
| 请求状态 | `EXBUS_STATE_ZERO/IN_PROGRESS/RECEIVED/PROCESSED`；请求帧有效长度 `<= 9`；完成时记录 `jetiTimeStampRequest = micros()` | `rx/jetiexbus.c:86-98,181-231` |
| 通道状态 | 校验通过的通道帧调用解码，`rcFrameStatusFn` 返回 `RX_FRAME_COMPLETE`；无协议 failsafe 位，由通用 RX 超时处理 | `rx/jetiexbus.c:238-253` |

**物理层落地（与 IBUS 相同模型）**：

- ESP32-C6/S3 的 UART 没有原生单线半双工能力；与 IBUS 一样，固件按**普通双工 UART**
  使用该端口：同时申请 TX 与 RX 两个 pad，`SERIAL_COMM_HALF_DUPLEX` 只是协议层
  “分时双向”的通信模式，不代表芯片原生单线或 RS485 能力。
- 物理上的单线 EX Bus 由**外部二极管合路/隔离电路**自动合成（与 IBUS 板级电路同模式；
  具体拓扑、上拉由 TARGET/外部电路决定）。固件不配置单线模式、不做方向控制 GPIO、
  不依赖原生 RS485。
- 共享线 TX 以开漏方式驱动：`main/uart/uart_manager.c` 现有 `portIsIbus()` 的运行时
  开漏条件需扩展到 JETIEXBUS（见 §2）；不得回退为推挽（`docs/fc/engineering-rules.md` 的
  IBUS 共享线损坏事故）。
- 外部二极管电路是否把本地 TX 回显到 RX 取决于板级电路；固件不假设存在或不存在 echo：
  所有 RX 字节都进入 parser，Jeti parser 忽略非 `0x3E/0x3D` 起始字节，并由严格
  `>1000 us` 帧间隔清帧；禁止按 TX 发送长度丢弃 RX 字节。

基准里存在但**不得顺手“修掉”**的行为：

- `jetiExBusDataReceive()` 对 `0x3D` 请求帧设置 `jetiExBusFrameMaxSize = EXBUS_MAX_CHANNEL_FRAME_SIZE`
  而不是 9，但帧头长度检查仍限制请求长度 `<= EXBUS_MAX_REQUEST_FRAME_SIZE (9)`；
  (`rx/jetiexbus.c:181-185,213-216`)。
- 请求帧超过上限、CRC 错误、帧间 gap 的处理按原样移植；不要增加自动重试或重同步启发式。
- `jetiExBusInit()` 在 iNav 是静态单实例；本仓库的双 RX 是 fork 扩展，JETIEXBUS 不在迁移清单内
  (`docs/fc/uart-port-decoupling.md:97-107,297-298`)。

### 1.2 Ex Telemetry（`src/main/telemetry/jetiexbus.c`）

1. **初始化**（`initJetiExBusTelemetry`，`telemetry/jetiexbus.c:235-287`）
   - 写入 Ex Bus 应答模板：`0x3B, 0x01, ..., DATA_ID 0x3A`，Ex Telemetry 头 `0x9F`、
     设备序列号字节 `0x1E, 0xA4`、LSN 计数器初值等。必须逐字节复制参考初始化。
   - 传感器表 `jetiExSensors[]` 共 **24 项（索引 0..23，2 个 `EX_TYPE_DES` 描述项 + 22 个值项）**：
     索引 0 的 `"INAV D1"` 与索引 16 的 `"INAV D2"` 是描述项，最后一项索引 23 为
     `"Trip Distance"`；数量与 iNav `JETI_EX_SENSOR_COUNT` 对齐
     (`telemetry/jetiexbus.c:124-149,184`)。标签、单位、数据类型、小数位掩码逐字复制
     (`telemetry/jetiexbus.c:122-175`)。
   - 使能位 `exSensorEnabled` 的初始化条件完全按参考：
     - 电压 / 电流 / 功率 / 容量：`isBatteryVoltageConfigured()`、`isAmperageConfigured()`；
     - 高度 / 升降率：`sensors(SENSOR_BARO)`；
     - 横滚 / 俯仰 / 三轴 G：`sensors(SENSOR_ACC)`；
     - 航向：`sensors(SENSOR_MAG)`；
     - 9 个 GPS 项：`feature(FEATURE_GPS)`（运行中再按 GPS 状态动态开关）；
     - RPM：`STATE(ESC_SENSOR_ENABLED) && getMotorCount() > 0`；
   - 初始化完成后取 `firstActiveSensor = getNextActiveSensor(0)`。

2. **帧编码**（`telemetry/jetiexbus.c:289-318,443-499`）
   - `calcCRC8()` 精确算法 (`:195-203`)；
   - 设备描述消息 `createExTelemetryTextMessage()`；
   - GPS 坐标压缩 `calcGpsDDMMmmm()`：`GPS_DEGREES_DIVIDER = 10000000`，分钟部分
     `(abs - deg*divider) * 6 / 1000`，高 16 位含经度 `0x2000` 与负号 `0x4000` 标志
     (`:305-318`；`io/gps.h:33`)；
   - 值消息 `createExTelemetryValueMessage()`：int22 低字节在前；最后字节
     `(value & 0x9F) | decimals`，`EX_TYPE_GPS` 直接使用原值；每条设备描述最多容纳 15 个
     传感器项；超过 `EXTEL_MAX_PAYLOAD` 截断；设备 ID / sensor ID nibble 编码；
   - Ex Bus 外层 `createExBusMessage()`：`SUBLEN = (type & 0x3F) + 2`，`MSG_LEN = EXBUS_OVERHEAD + SUBLEN`，
     末尾写 CRC16（小端低字节后高字节）。

3. **请求/应答状态机**（`handleJetiExBusTelemetry`，`telemetry/jetiexbus.c:501-593`）
   - 仅当 `jetiExBusRequestState == RECEIVED` 时处理；
   - `timeDiff = micros() - jetiTimeStampRequest`，`timeDiff > 3000` 则丢弃并复位；
   - 仅接受 `request[DATA_ID] == 0x3A`、`CRC16 == 0` 的请求，且要求 `serialRxBytesWaiting(port) == 0`；
   - 调 `sendJetiExBusTelemetry(request[PACKET_ID], item)` 生成并写回；iNav 使用
     `serialWriteBuf()`，本项目按 D29 冻结为 `serialTryWrite()` 非阻塞整帧事务写（只有返回完整长度才提交状态，
     否则保留编码器状态与 `RECEIVED` 待重试）；应答后把状态置 `PROCESSED`；
   - 传输状态在 `EXBUS_TRANS_IS_TX_COMPLETED` 且 `isSerialTransmitBufferEmpty(port)` 为真时回到 RX，
     请求状态清 `ZERO`；
   - `checkJetiExBusTelemetryState()` 是空函数，不应凭空造 API。
   - **描述阶段 quirk**：`requestLoop` 与 `sensorDescriptionCounter` 初值都是 `0xFF`，
     前 255 次应答按“已使能项或描述项”轮询发送设备描述，之后才发送值消息；若
     `feature(FEATURE_GPS)` 为真，在描述结束切到值阶段时先 `enableGpsTelemetry(false)`，
     等 `SENSOR_GPS`/`GPS_ESTIMATED_FIX` 出现再 `enableGpsTelemetry(true)`
     (`telemetry/jetiexbus.c:505-586`)。必须原样保留，禁止“优化”成只发少数描述。

4. **调度与门控**
   - iNav `TASK_TELEMETRY` 为 500 Hz、IDLE 优先级 (`fc_tasks.c:741-747`)；
   - `taskTelemetry()` 只在 `!cliMode && feature(FEATURE_TELEMETRY)` 时调用 `telemetryProcess()`
     (`fc_tasks.c:285-293`)；
   - `telemetryInit()` 仅在 `feature(FEATURE_TELEMETRY)` 时于 `fc_init` 调用 (`fc_init.c:1227,1853`)；
   - `telemetryInit → initJetiExBusTelemetry`，`telemetryCheckState → check...`（空），
     `telemetryProcess → handleJetiExBusTelemetry` (`telemetry/telemetry.c:121-123,188-190,232-234`)。
   - 该链路要求收到请求后最多 4 ms 内应答（代码注释 `:515-521`，窗口检查 3000 us）。

5. **边界 / UNKNOWN**
   - 若启动时一个值传感器都没启用（无电池配置、无 BARO/ACC/MAG/GPS/ESC），参考的
     `firstActiveSensor` 会是 0，进入值阶段后 `exDataTypeLen[EX_TYPE_DES(255)]` 越界，属于
     未定义行为。此项已由 D26 冻结最小安全行为（见 §10）：描述阶段仍按 255 次发送；
     值阶段先执行 GPS/`allSensorsActive` 恢复检查并计算 `hasActiveValueSensor`，无使能值项时
     不进入值阶段、不索引 `jetiExSensors[0]`、不写串口，请求状态从 `RECEIVED` 直接复归 `ZERO`；
     不得顺手编造新的传感器启用策略。
   - `framesLost` 只是参考里的未暴露调试静态计数，不产生行为/配置面；无需新增 CLI/MSP 诊断项。

## 2. 与已有设计及历史经验对齐（强制约束）

| 主题 | 既有设计 / 历史经验 | 本方案落地 |
|---|---|---|
| 端口模型 | 端口是资源；运行时 `serialConfig` 绑定；驱动不得出现 `TARGET_*` 端口宏；见 `docs/fc/uart-port-decoupling.md`、`tools/tests/test_no_target_port_bindings.py` | provider 由 `serialrx_provider` 选择；RX 用 `PORT_FUNCTION_SERIAL_RX` 运行时 usage；不新增 serial function bit；新文件通过 guard |
| 状态归属 | `docs/fc/uart-port-decoupling.md:27-29`：状态放上下文，不放目标名或第二套解析器 | RX parser 状态放每实例 context；telemetry 保持参考的单实例状态；不复用 CRSF/IBUS parser |
| 半双工 | `docs/fc/uart-half-duplex-design.md` D1-D8：通信模式独立于物理层；普通全双工 UART 可软件做半双工；不得以“无原生 RS485”拒绝；不得假设本地 echo；单线物理层由外部电路负责 | `JETIEXBUS` RX 的 `SERIAL_BIDIR` 映射为 `SERIAL_COMM_HALF_DUPLEX`，TX/RX 两 pad 都申请；ESP32 按普通双工 UART + **与 IBUS 相同的外部二极管合路电路**实现单线半双工；不配置原生单线/RS485；不假设 echo、不按 TX 长度丢 RX 字节 |
| 电气契约（开漏） | `docs/fc/engineering-rules.md:19-30`：iNav `SERIAL_BIDIR` 在 STM32 使用 `IOCFG_AF_OD_UP`；项目重构丢 `TARGET_PORT0_OPEN_DRAIN` 曾造成共享线损坏；本仓库现有 `main/uart/uart_manager.c:86-102` 只对 `PORT_PROVIDER_IBUS` 开漏 | JETIEXBUS 与 IBUS 同走共享总线外部电路：TX 必须按运行时开漏驱动，把现有 `portIsIbus()` 开漏条件扩展为共享总线 provider（IBUS 与 JETIEXBUS）；不能重演 push-pull 回归；不放 `TARGET` 宏进驱动 |
| iBUS 丢字节事故 | `docs/fc/handoff/2026-11-20-ibus-rth-analysis.md` §1a/1b：禁止按发送长度丢 RX；不得假设 echo；半双工回显/转向由外部电路和协议时序决定 | Jeti 只严格移植参考的 `serialRxBytesWaiting()`/`isSerialTransmitBufferEmpty()` 条件，不做节点丢弃/内容匹配/额外延迟；平台查询接口必须反映真实 RX pending 与 TX buffer empty |
| 弱符号与链接 | 同 handoff §1d：弱未定义符号不拉取 archive 成员；`docs/fc/config-surface-policy.md` G5：weak 只减不增 | 新增 telemetry 由 `fc_main.c` 强引用初始化/调度；不使用新 weak；host 测试用 link-time doubles 替代 weak |
| 行为先于代码 | `docs/fc/port-fidelity-findings.md` §4：先列行为需求（输入/输出/单位/边界/参数效果/iNav 行号/测试判据），再实现；不做 clean-room 重写 | 本文 §1/§3 为行为与数据源表；实现按表逐项测试；每个非平凡偏差登记 |
| 时序偏差 | 同 handoff §1c：项目是轮询式 UART，iNav 是 ISR + 500 Hz 任务；不把“看起来差不多”当等价，须计时证据 | 见 §5 调度方案；明确 iNav ISR 时间戳 vs 本项目轮询时间戳的偏差，台架计时验收 |
| 配置面 | `docs/fc/config-surface-policy.md` §1-§7：配置字段只来自 iNav；iNav 没有就登记 EXT；不伪造 MIRROR | 仅补 iNav 已有的 `report_cell_voltage`（MIRROR）；不新增 `serialrx_inverted`、`telemetry_switch` 等；不把 Jeti 做成新串口功能 |
| 既有 CLI 兼容承诺 | `docs/fc/inav-cli-compat.md:180`：`serialrx_inverted` 本地不实现（provider-fixed）；`serialrx_provider` 本地枚举顺序独立 | 见 §4.2：JETIEXBUS 非反相按参考默认；反相支持登记为范围外偏差/后续独立事项；本地 provider 枚举追加到尾部并更新导入器/文档 |
| 持久化 | `main/config/storage.h:37` 当前 `STORAGE_VERSION 38`；只接受当前版本，不迁移旧 blob；新增参数会 bump 版本 | 若加 `report_cell_voltage`，版本 38→39，按既有策略旧 blob 整体丢弃；不写迁移 |
| 已有 telemetry 模式 | `main/telemetry/crsf_telem.c` 证明：纯构造函数 + 定时/端口绑定；`main/bridge/ibus_telemetry.c` 证明：无数据源写 0，不发明 | 复用其风格但不复制其 weak/静态全局；Jeti 应答器不放入 bridge，不进入 100 Hz `telemetrySlot` |

## 3. 数据源映射表（PROJECT_IMPLEMENTATION 对照）

基准值表达式全部来自 `src/main/telemetry/jetiexbus.c:321-428`。
约定：无数据源时写 0（与 `main/bridge/ibus_telemetry.c` 的既有原则一致）；所有三角/角度
转换使用整数定点，符合 `docs/fc/02-coordinate-and-units.md` 与项目无新 float 的约束。

| Jeti 项 | iNav 表达式（行） | 本项目来源与换算 | 状态 / 备注 |
|---|---|---|---|
| Voltage | `report_cell_voltage ? getBatteryAverageCellVoltage() : getBatteryVoltage()` (`:329-331`) | `main/sensors/battery.h` 同名函数；单位均为 0.01 V（cell 为平均 cell 0.01 V） | 需要 `report_cell_voltage` 参数（§4.2） |
| Current | `getAmperage()` (`:333-335`) | `getAmperage()`；0.01 A，直接使用 | 可用 |
| Altitude | `getEstimatedActualPosition(Z)` (`:337-339`) | `positionGet()->altMm / 10`，cm，正值向上；同 `main/telemetry/crsf_telem.c:240` 对 `getEstimatedActualPosition(Z)` 的映射 | 可用；无位置时 0 |
| Capacity | `getMAhDrawn()` (`:341-343`) | `getMAhDrawn()`，mAh | 可用 |
| Power | `(getBatteryVoltage() * getAmperage() / 10000)` (`:345-347`) | 同表达式，先升 int32 相乘避免窄化 | 可用 |
| Roll angle | `attitude.values.roll`，decideg (`:349-351`) | `attitudeSnapshot.rollCentideg / 10`；符号沿用项目 `attitude.h` 的 iNav 内部 Euler 契约；同样见 `p4-crsf-attitude.md` 的 `centideg/10` 先例 | 可用；无姿态时 0 |
| Pitch angle | `attitude.values.pitch`，decideg (`:353-355`) | `attitudeSnapshot.pitchCentideg / 10` | 同上 |
| Heading | `attitude.values.yaw`，decideg (`:357-359`) | `attitudeSnapshot.yawCentideg / 10` | 同上 |
| Vario | `getEstimatedActualVelocity(Z)`，cm/s，正值向上 (`:361-363`) | `altEstimatorGet()->climbCms / Q16_ONE`（Q16.16 cm/s，正值向上；`main/nav/alt_estimator.h:34`，与 `main/bridge/ibus_telemetry.c:498` 的既有映射一致） | 可用；无估计时 0 |
| GPS Sats | `gpsSol.numSat` (`:366-368`) | `gnssGetFix(&fix)` 的 `fix.satellites`；无 fix 时 0 | 可用 |
| GPS Long | `calcGpsDDMMmmm(gpsSol.llh.lon, true)` (`:370-372`) | 原样移植 `calcGpsDDMMmmm()`，输入 `fix.lonE7`（E7）；使用 `GPS_DEGREES_DIVIDER=10000000` 与 0x2000/0x4000 标志 | 可用；须逐字节测试 |
| GPS Lat | `calcGpsDDMMmmm(gpsSol.llh.lat, false)` (`:374-376`) | 同上，输入 `fix.latE7` | 同上 |
| GPS Speed | `gpsSol.groundSpeed`，cm/s (`:378-380`) | `fix.speedCms`，cm/s，直接使用 | 可用；无 fix 时 0 |
| GPS H-Distance | `GPS_distanceToHome`，m (`:382-384`) | `waypointDistanceCm(pos, waypointHome()) / 100`（cm→m；`positionGet` valid 且 origin 存在才取值，否则 0；同 `main/bridge/ibus_telemetry.c:399-414` 的 home distance 模式） | 可用；整数除法 |
| GPS H-Direction | `GPS_directionToHome`，度 (`:386-388`) | `waypointBearingCdeg(pos, waypointHome()) / 100`（cdeg→度；`main/nav/waypoint.h` 0..35999 cdeg；guard 同 H-Distance） | 可用；整数除法 |
| GPS Heading | `gpsSol.groundCourse`，decideg (`:390-392`) | `fix.courseCdeg / 10`（`gnss_solution.h` courseCdeg 为 0.01°，iNav groundCourse 为 0.1°，`crsf.c:216` 注释可证） | 可用 |
| GPS Altitude | `getEstimatedActualPosition(Z)` (`:394-396`) | 与 Altitude 相同：`positionGet()->altMm / 10` | 可用 |
| G-Force X/Y/Z | `acc.accADCf[X/Y/Z] * 1000`，milli-g (`:399-409`) | `attitudeGetPreparedImu(&imu)` 的 `ax/ay/az`（体轴、校准+板级旋转后，对应 iNav 后期 `accADCf`）；项目 ±16 g、2048 counts/g（`main/sensors/accgyro_mpu_common.h:48-50`、`main/sensors/calibration.h:9-12`、`main/attitude/attitude.h:68-74`）；换算 `value = (int32_t)axis * 1000 / 2048` | 可用；失败/无 IMU 时 0；测试含正负与截断 |
| RPM | 新鲜 ESC 数据 `rpm`，`dataAge <= ESC_DATA_MAX_AGE`；否则 0 (`:411-420`) | `escSensorGetData()`；严格检查 `esc->dataAge <= ESC_DATA_MAX_AGE`；`rpm` 单位为 rpm | 可用；板级 ESC 遥测按 `esc_sensor.h` 为 listen-only |
| Trip Distance | `getTotalTravelDistance() / 10`，cm/10 = 0.1 m (`:422-423`) | **当前项目没有 total-travel 累加源**（全仓库无 `totalTripDistance`/`getTotalTravelDistance` 等价物；iNav 源在 `navigation.c:3258-3276,4624`，初始化清零 `navigation.c:4750-4780`） | **D26 已冻结**：本次移植输出 0 并登记单独偏差，不顺手新造导航统计子系统；若要真值，单列任务按 iNav 公式移植并测试 |

补充映射（初始化/动态使能）：

- `isBatteryVoltageConfigured()`、`isAmperageConfigured()`：项目已有同名函数（`main/sensors/battery.h`）。
- `sensors(SENSOR_BARO)` → `sensorBusBaroDetected()`（`main/sensors/sensor_bus.h` 明示 iNav 等价）。
- `sensors(SENSOR_ACC)` → `sensorBusHealth()->imuPresent`（项目 IMU 检测；`main/sensors/sensor_bus.h`）。
- `sensors(SENSOR_MAG)` → `sensorBusHealth()->magPresent`。
- `feature(FEATURE_GPS)` → `feature(FEATURE_GPS)`（`main/config/feature_map.h`）。
- `STATE(ESC_SENSOR_ENABLED) && getMotorCount() > 0` → `serialFindFirstByFunction(PORT_FUNCTION_ESC_SENSOR) != NULL`（已打开的 ESC 串口 usage；boot 时 `escSensorInit()` 成功）且 `mixerGetRequiredMotorOutputs() > 0`（`main/control/mixer.h:184`，项目活动 motor 需求等价量）。
- `sensors(SENSOR_GPS)` → `gnssSolutionHasCommunication()`（`main/nav/gnss_solution.h` 声明为 iNav SENSOR_GPS 等价）。
- `STATE(GPS_ESTIMATED_FIX)` → 同名 `STATE(GPS_ESTIMATED_FIX)`（`main/fc/runtime_config.h:49`，由 `gnss_solution.c:122-125` 维护）。
- `feature(FEATURE_TELEMETRY)`：服务/发送门控沿用参考的 `taskTelemetry()` 条件；不发明新的开关。

## 4. 配置面、端口与持久化

### 4.1 `serialrx_provider` 与 `JETIEXBUS` provider

- `main/config/port_config.h`：`portProvider_t` 追加 `PORT_PROVIDER_JETIEXBUS`（放在末尾，保持既有 CRSF=0/IBUS=1/SBUS=2 的已存储值不变；
  见该文件 `portProvider_t` 注释与 `main/config/param.c` 的本地枚举说明）。
- `main/config/param.c`：`s_portProviderNames` 追加 `"JETIEXBUS"`（本地枚举顺序成为 CRSF, IBUS, SBUS, JETIEXBUS；本地顺序与 iNav
  表顺序不同是既有合同，见 `docs/fc/inav-cli-compat.md:180` 与 `main/config/param.c:38-55`）。
- `main/config/port_config.c`：
  - `providerBaud(PORT_PROVIDER_JETIEXBUS)` 返回 `125000`；
  - `portConfigCommMode()`：`RX_SERIAL` + `JETIEXBUS` → `SERIAL_COMM_HALF_DUPLEX`（iNav `SERIAL_BIDIR`）；
  - 其它映射（mask provider、duplicate 规则、validate provider 范围）沿用现有机制；
  - 不新增串口 function bit，`SERIAL_FUNCTION_WIRE_MASK` 不变。
- `main/rx/rx.h`：`rxProvider_e` 追加 `RX_PROVIDER_JETIEXBUS`；
  `main/rx/rx.c`：`providerFromPort`/`portFromProvider`/`providerBaud`/`validateConfig`/`commModeForProvider`
  加入 JETIEXBUS；`fillInstanceConfig` 的 `invertRx` 保持 false（见 §4.3 偏差）；
  `serialRxInit()` 分派到 `jetiExbusRxInit()`；
  仅允许 primary 实例（iNav 单实例）：若 `serialrx_provider_rx2` 解析为 JETIEXBUS，按现有 `configFromPort` 的
  “back-up invalid → log error, run single RX”路径拒绝（不引入双实例 telemetry）。
- `main/protocol/msp/msp_fc.c`：新增 `MSP_FC_SERIALRX_JETIEXBUS 5`（iNav `rx.h:74-88`）；
  `inavSerialRxProvider()` 与 `handleRxConfigSet()` 增加映射（本地 3 ↔ iNav 5）。
- `tools/inav_import.py`：`LOCAL_PROVIDER_NAMES` 追加 `"JETIEXBUS"`；更新相关导入测试/文档。
- `main/config/port_config.c` 的 `providerForFunction/effectiveBaud` 等无需新 provider 特例，除 baud/commMode 外复用
  `SERIAL_RX` 路径。

### 4.2 `report_cell_voltage` 参数（iNav MIRROR）

- iNav 基准：`PG_TELEMETRY_CONFIG.report_cell_voltage`，`fc/settings.yaml:3251-3254`，默认 OFF，bool；
  Jeti 在 `telemetry/jetiexbus.c:330` 读取。
- 本项目现状：`main/config/param_defaults.c` 的 PG_TELEMETRY_CONFIG 只落了一个 `ibus_telemetry_type`（`:798-801`），
  `report_cell_voltage` 缺失。为 Jeti 正确行为必须补：
  - `param_defaults.c` **尾部追加** `report_cell_voltage`（U8/bool，默认 0，范围 0..1），不改既有参数行序；
  - `param_inav_index.c` 追加下一个空闲 key（当前最后 key 为 1133 `servo_protocol`，新行用 1134，沿用“手工追加、next free key”注释）；
  - `pg_registry.c` 为尾部新行增加新的本地 tail group（沿用现有 append-only 分组和 longest-token 规则，不能拆分中间已有 PG 组；
    参考现有 `2035 arming_calibration_tail` / `2038 servo_protocol_config` 模式）；
  - `storage.h`: `STORAGE_VERSION 38 → 39`（`storage.h:23-37` 的版本策略：只接受当前版本，旧 blob 整体拒绝，无 migration path）；
  - 读取/绑定：`jetiTelemInit()` 通过 `paramBind("report_cell_voltage", &ctx->reportCellVoltage)` 绑定到单实例
    `jetiTelemContext_t` 的 RAM 字段；运行时值消息只读该字段，热路径禁止 `paramGet()`/字符串扫描；`paramSet`/
    存储恢复等写入经绑定字段自然同步，CLI/配置导入后的下一值消息立即生效；绑定失败保持默认 0（OFF）；
  - 更新参数/CLI/MSP/storage 相关测试与文档（见 §6）。
- 注意：这一步会让现有 v38 配置整体失效（既有政策）；已由 D27 冻结采纳（§10）。

### 4.3 `serialrx_inverted`（范围外偏差）

- iNav `rx/jetiexbus.c:285` 使用 `rxConfig->serialrx_inverted` 决定是否反相；本仓库 `serialrx_inverted` 当前**未实现**，
  且 `docs/fc/inav-cli-compat.md:180` 明确记录为“nothing / provider-fixed”，`rxConfig.invertRx` 仅 SBUS 强制为真。
- 本方案**不新增** `serialrx_inverted` 参数（会增加配置面、影响所有 provider，属另行立项）；JETIEXBUS 按参考默认（OFF，非反相）
  实现，并在偏差记录/CLI 兼容表登记“JETIEXBUS 非反相；反相 EX Bus 不支持”。若用户要求反相支持，另行按 MIRROR 立项测试。

## 5. 目标代码结构、调度与平台接口

### 5.1 文件与职责（遵循既有协议分层）

参考既有 `protocol/crsf + rx/rx_crsf.c + telemetry/crsf_telem.c` 的分层；不复用一个“万能遥测框架”。

| 文件 | 职责 |
|---|---|
| `main/protocol/jeti/jeti_exbus_protocol.h/.c` | EX Bus/Ex Telemetry 线协议常量、帧偏移/长度、数据类型与 `DECIMAL_MASK`、CRC8/CRC16 单一实现（避免在 rx/telemetry 各复制一份；不做全仓库 CRC 重构） |
| `main/rx/rx_jetiexbus.h/.c` | `JETIEXBUS` RX provider：每实例解析状态（通道帧/请求帧/1000us gap/CRC16），通道输出，请求帧与时间戳交给 telemetry；对 telemetry 提供最小只读/状态迁移 API；单实例限制由 rx 层校验 |
| `main/telemetry/jeti_telem.h/.c` | Ex Telemetry 状态与编码：参考传感器表/使能掩码、描述/值消息、CRC8/帧封装、请求校验（0x3A、3ms、RX pending、TX empty）、响应写入；单实例上下文；数据源按 §3 表读取 |
| `main/uart/serial_port.h/.c` + `main/uart/uart_manager.c` | 增加最小查询：`serialRxPending(identifier)`、`serialTxIdle(identifier)` 及平台 `serialPlatformRxPending/TxIdle`；对应实现 ESP-IDF HP、LP UART、USB/BLE（不适用返回合理固定值）、STM32 旧源码分支；host mock 同步扩展 |
| `main/fc_main.c` | 启动顺序：在 `sensorBusInit()`/`attitudeInit()` 之后调用 `jetiTelemInit()`（强引用，防 archive 丢成员）；boot 时若 `serialRxProviderActive(&portCfg, PORT_PROVIDER_JETIEXBUS)` 则注册 500 Hz `rx-jeti` 调度槽（HIGH 优先级）；槽体先 `rxServiceJeti()` 读该实例字节，再 `jetiTelemProcess()` 处理请求；`serialRuntimeApply()` 增加与 IBUS 相同的“未注册槽位时运行时启用需重启”拒绝和清除/重绑定逻辑 |
| `main/config/param_defaults.c` / `param_inav_index.c` / `pg_registry.c` / `storage.h` | `report_cell_voltage` 参数与存储版本（§4.2） |
| `main/uart/uart_manager.c` | 将 `portIsIbus()` 的 runtime 开漏条件扩展为 IBUS + JETIEXBUS 共享单线 provider（§2） |
| `main/config/pin_plan.c` | 确认/测试：JETIEXBUS 为 HALF_DUPLEX，必须同时申请 TX/RX 两 pad（如现有逻辑按 provider 映射，则加 JETIEXBUS 分支） |
| `main/CMakeLists.txt` | 加入上述源文件 |
| `test/CMakeLists.txt` + `test/spec/test_rx_jeti*.c` / `test_jeti_telem.c` + mock 扩展 | 新增 host 单测与平台双桩 |

### 5.2 调度方案与时序偏差

- 新增 boot 期仅按 provider 注册的 `rx-jeti` 任务：**500 Hz、SCHEDULER_PRIORITY_HIGH**（对齐 iNav `TASK_TELEMETRY` 500 Hz；
  参考的 `handleJetiExBusTelemetry` 在 telemetry task 中运行；参考 RX 字节解析在 ISR 中完成）。
  - 若用户希望更紧的轮询余量，可改 1 kHz；但 500 Hz 与 iNav 任务频率一致，避免无证据的额外调度成本；
  - 任何提交前必须做 C6/S3 计时测量（请求到达→字节读入→请求判定→写下应答），验证 3 ms/4 ms 窗口；把测量结果写入证据文档。
    若 500 Hz 轮询实测超窗，升级到 1 kHz 并记录偏差/成本，而不是悄悄修改协议窗口。
- **明确的偏差**：iNav 在 UART ISR 中用 `microsISR()` 给请求完成时刻打时间戳；本项目是轮询式读字节，只能在服务任务读入时
  用 `platformMicros()` 记录。两者“3 ms 检查”的参照点不同（真实线上请求结束到检出最多多一个服务周期）。
  因此必须把该差异写入证据与偏差记录，并以台架逻辑分析/接收机实测为验收，不宣称与 iNav 时序等价。
- **D25 轮询 gap 适配**：`rxServiceJeti()` 批量读取 FIFO 所有可用字节，不把服务 tick 差值直接当作字节间隔；parser 保留
  严格 `>1000 us` 的 `gapBefore/gapUs` 判定入口。冻结的最小服务空闲启发式为：记录每次批量读到字节时的
  `lastByteReadUs`；仅当上一次服务调用读到 0 字节（空闲 tick）且本次调用在读到字节前距 `lastByteReadUs` 严格 `>1000 us`
  时，对本次首批字节传 `gapBefore=true`（同一批后续字节传 false）；连续服务调用都读到字节时传 `gapBefore=false`。
  落在两次服务之间且没有空闲 tick 的短间隔无法观测，属于 D25 登记的偏差；测试必须注入 500 Hz 分块到达与 1000/1001 us
  边界，台架计时另记证据，不得声称与 iNav ISR 逐字节等价。
- `rx-jeti` 仅在 provider 为 JETIEXBUS 时注册；运行时从其他 provider 切到 JETIEXBUS 若该槽未注册，按 IBUS 先例拒绝并提示
  “JETIEXBUS RX requires a reboot”；反向切走始终允许。服务槽每次 `rxServiceJeti()` 后，在 JETI provider active 时
  **始终调用** `jetiTelemProcess()`（不预先按 feature 跳过）；未激活时 `rxServiceJeti()` 直接返回，feature 门控由
  `jetiTelemProcess()` 内部按 D30 执行。
- **D28 单一服务路径**：`rxProcess()` 对 `RX_PROVIDER_JETIEXBUS` 跳过 parser 驱动（`rcProcessFrameFn`），JETI 只由
  `rxServiceJeti()` 读字节并驱动 parser；`rxProcess()` 仍执行 `rxUpdateCheck`/通道发布。唯一 telemetry 重置/初始化 API 为
  `jetiTelemInit()`；boot 在 `batteryInit()` 之后调用（且仅在 `feature(FEATURE_TELEMETRY)` 为真时，`SIL_HOST` 门控同既有
  `rxInit()`/CRSF 先例），强引用、不使用弱符号。
- `serialRuntimeApply()` 中重新打开 RX 后，仅当 JETI 仍激活且 `feature(FEATURE_TELEMETRY)` 为真且 `rxInit()` 成功时调用
  `jetiTelemInit()` 重建单实例状态，不调用第二个 reset API；feature 关闭时不调用。若运行时改动 ESC/GPS/sensor 可用性，Jeti
  使能表仍按 iNav boot 初始化语义仅在 init/feature 懒初始化时重建（记录限制）。

### 5.3 请求/应答模块接口（已冻结）

- `main/rx/rx_jetiexbus.h` 对 telemetry 暴露（D23/D28）：
  - `int jetiExbusPortId(void)`：取得当前打开的 JETIEXBUS RX 端口 identifier；无激活实例返回 `-1`；
  - `bool jetiExbusTakeRequest(uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE], uint32_t *timeUs)`：仅当请求 `RECEIVED` 时非破坏性
    复制 9 字节帧与时间戳并返回 true；反复调用在 `markProcessed`/`resetRequest` 前得到相同内容；
  - `void jetiExbusMarkProcessed(void)` / `void jetiExbusResetRequest(void)`：对应 iNav `PROCESSED` / `ZERO`；
  - `rxServiceJeti()` 声明于 `main/rx/rx.h`：从 service 槽调用，只驱动打开的 JETIEXBUS 实例 parser（批量读取 FIFO 所有字节），
    不发布通道；`rxProcess()` 跳过 JETI parser，仍按现有 control 周期负责通道发布（D28）。
- `main/telemetry/jeti_telem.h`（D28/D29/D30）：
  - `void jetiTelemInit(void)`：唯一的初始化/重置 API，重置显式单实例 `jetiTelemContext_t` 并按 §1.2 建立使能表/描述计数；
  - `void jetiTelemProcess(void)`：每次先检查 `feature(FEATURE_TELEMETRY)`；关闭时清除请求/收发状态并标记未初始化；
    开启且未初始化时在 JETI provider active 下懒调用 `jetiTelemInit()`；调用 `serialRxPending()`/`serialTxIdle()` 与
    `serialTryWrite()`，完成 `handleJetiExBusTelemetry()` 的逻辑；
  - 纯编码/转换辅助：`getSensorValue(uint8_t)`、`calcGpsDDMMmmm(int32_t, bool)`、`createExTelemetryTextMessage()`、
    `createExTelemetryValueMessage()`、`createExBusMessage()`；共享 `calcCRC8()`/`jetiExBusCalcCRC16()` 位于
    `main/protocol/jeti/jeti_exbus_protocol.[ch]`（不得在 telemetry 重复实现）；不得使用 weak。
- 写路径（D29）：参考 `serialWriteBuf()` 是入队；项目使用 `serialTryWrite()` 非阻塞整帧写入；构造/编码在状态副本上进行，
  只有返回完整帧长才提交编码器状态并 `markProcessed()`；返回 0 时丢弃临时帧、保留旧编码器状态与 `RECEIVED` 请求态，
  待下一 tick/3 ms 窗口内重试；绝不调用阻塞式 `serialWrite()` 卡住调度回调。与 iNav `serialWriteBuf` 的差异登记为安全偏差。

### 5.4 平台查询接口（新增最小 API）

参考行为直接依赖：
- `serialRxBytesWaiting(jetiExBusPort) == 0` → `serialRxPending(identifier) == 0`
- `isSerialTransmitBufferEmpty(jetiExBusPort)` → `serialTxIdle(identifier)`

注意：外部二极管合路电路可能把本地 TX 回显到 RX；`serialRxPending()` 必须反映真实待读字节数，
parser 对包括 echo 在内的所有字节照常处理（不按 TX 字节数丢弃）；TX 状态清理由 `serialTxIdle()`
判定，不做 echo 内容匹配。

**D29 TxIdle / 写语义（实现冻结）**：
- HP UART：`serialTxIdle(identifier)` 冻结为 `uart_wait_tx_done((uart_port_t)identifier, 0) == ESP_OK`（非阻塞；硬件 TX FIFO/
  发送完成即 idle）。它与 iNav `isUartTransmitBufferEmpty()`（`serial_uart.c:211-215`，软件 TX 环 head==tail）语义不同，
  作为安全偏差登记，不按 TX 环空代替；
- LP UART：`serialTxIdle()` 使用 `lpUartTxIdle()`（TX 环 `head == tail`），只表示环排空、**不保证线末位**
  （`hal_lp_uart.h:44-49`），在偏差/证据中记录；
- 未打开/未知 identifier → `0`/`false`；USB/BLE/STM32 不适用路径 → `serialPlatformRxPending` 返回 0、
  `serialPlatformTxIdle` 返回 true（仅用于非 Jeti 既有路径，组件/宿主测试注明不适用）；
- RX pending 是当前可读字节数；`serial_port` 不引入协议相关的条件；平台实现：
  - ESP-IDF HP UART RX pending 使用 `uart_get_buffered_data_len((uart_port_t)identifier, &len)`（失败/未打开→0）；
  - LP UART RX pending 使用 `lpUartRxPending()`（对共享 RX 环 head/tail 加内存屏障后返回 `lpUartRingUsed`，只覆盖已进入
    HP 共享环的字节，不含 LP UART FIFO 中尚未搬入的字节）；
  - `test/spec/mocks/mock_serial_platform`：扩展 RX pending 队列计数、可编程 TX idle 状态与必要的 `serialTryWrite` 失败注入。
- Ex Telemetry 写路径使用 `serialTryWrite()` 非阻塞整帧写入；只有返回完整长度才提交编码器/请求状态，返回 0 时保留编码器
  旧状态与 `RECEIVED` 请求态待 3 ms 超时/重试，绝不阻塞调度回调（见 §5.3、D29）。

## 6. 实施切片与验收

实现覆盖 Phase 0-5；Phase 6 的文档与主机/构建证据已记录，台架项仍为未验证（见 §11）。

### Phase 0 — 行为契约冻结
- 产出：本文档（含 §1 行为表、§3 数据源表、§2 约束表、§10 已冻结决策）；更新/保留 iNav 行号引用；
  组件契约 `docs/fc/components/r4-rx-jetiexbus.md` 与 `docs/fc/components/p5-jeti-ex-telemetry.md`。
- 验收：决策已冻结并写入 `docs/fc/03-interface-and-acceptance.md` §4 D23-D30；无代码变更。禁止先写代码再补文档。

### Phase 1 — 平台查询与 mock 扩展
- 文件：`main/uart/serial_port.[ch]`、`main/uart/uart_manager.c`、`test/spec/mocks/mock_serial_platform.[ch]`（以及仅用于 host 链接的
  其他 platform doubles 如有缺失）。
- 行为：新增 `serialRxPending`/`serialTxIdle` 及平台钩子；在 `serial_port` 和 `uart_manager` 中覆盖 iNav 语义与边界（未打开→0/false；
  LP/USB/BLE/STM32 分支明确）。
- 测试：`test_serial_port` 等增加查询语义用例；mock 可切换 TX 忙/空闲、RX 待读字节。
- 门禁：现有 host 测试全部绿；无新 weak；不改 target 宏。

### Phase 2 — 配置面与 provider 基础设施
- 文件：`main/config/port_config.[ch]`、`main/config/param.c`、`main/config/param_defaults.c`、`main/config/param_inav_index.c`、
  `main/config/pg_registry.c`、`main/config/storage.h`、`main/protocol/msp/msp_fc.c`、`main/rx/rx.[ch]`、`main/rx/rx_jetiexbus.c`（分派壳）、
  `main/uart/uart_manager.c`（开漏条件）、`main/config/pin_plan.c`（如需要）、`tools/inav_import.py`、相关文档。
- 行为：JETIEXBUS provider 值=3（本地）、baud=125000、HALF_DUPLEX、8N1、RX_SERIAL 绑定；MSP 映射 iNav 值 5；运行期 provider
  校验/单实例备份拒绝；shared-bus provider 开漏条件；`report_cell_voltage` 参数（默认 OFF，0..1）、param_inav_index key 1134、
  PG tail group、`STORAGE_VERSION 39`。
- 测试/文档：更新 `test_port_config`、`test_param`、`test_param_defaults`、`test_param_inav_index`、`test_storage`、`test_console`、
  `test_msp_fc`、`test_pin_plan`、`test_serial_config`、`tools/tests/test_inav_import.py` 等；同步 `docs/fc/inav-cli-compat.md`、
  `docs/fc/uart-port-decoupling.md`（JetiExBus 不再列为未实现）等。
- 门禁：所有既有测试通过（含存储版本测试更新）；项目构建通过；无新 `TARGET_*` 绑定（运行 `tools/tests/test_no_target_port_bindings.py`）。

### Phase 3 — JETIEXBUS RX provider
- 文件：`main/protocol/jeti/jeti_exbus_protocol.[ch]`、`main/rx/rx_jetiexbus.[ch]`、`main/rx/rx.c` 分派、CMake。
- 行为：逐行对照 `rx/jetiexbus.c` 移植 CRC16、帧同步/长度/CRC 校验、1000us 严格 gap、16 通道 `>>3` 微秒解码、请求帧保存与
  `RECEIVED` + 时间戳状态、`RX_FRAME_COMPLETE` 语义；per-instance 状态数组；无 target 宏、无文件级跨实例耦合。
- 测试：新增 `test_rx_jeti`：
  - CRC16 已知向量/算法结果；通道帧 byte-exact 解码（含 16 通道、ch15/16 高位不适用本协议——EX Bus 直接 16 通道小端>>3）；
  - 帧头/长度上限/CRC 错/坏帧后重同步；严格 `>1000us` gap 边界（1000 不重置、1001 重置）；
  - 请求帧 `[0x3D 0x01 0x08 packetID 0x3A 0x00 CRC16]` 捕获、时间戳、状态迁移；
  - 125000 + HALF_DUPLEX + 8N1 打开参数（经 `rxApplyConfig/rxInit` 与 mock platform 观测）；单实例备份拒绝会被日志记录并保持单 RX。
- 门禁：`test_rx_jeti` 全绿；既有 RX 测试不变绿。

### Phase 4 — Ex Telemetry 编码器与应答处理
- 文件：`main/telemetry/jeti_telem.[ch]`、`main/protocol/jeti/jeti_exbus_protocol.[ch]`（CRC8/常量）。
- 行为（逐条对应 §1.2）：
  - 精确复制传感器表/标签/单位/decimals/类型，`initJetiExBusTelemetry()` 初始化字节、使能位、`firstActiveSensor`；
  - 设备描述消息、值消息（小端 int22、decimals 掩码、GPS 特殊）、Ex Bus 外壳、CRC8/CRC16；
  - 请求校验（0x3A、CRC16、3000us 窗口、RX pending==0、TX idle 状态机）；
  - 255 次描述循环 quirk、GPS 动态开关、值分组（15 项/最大 payload）原样保留；
  - §3 每个数据源映射 + 无数据源写 0；§10 D1/D26 Trip Distance 按决策实现（输出 0 + 偏差记录）。
- 测试：新增 `test_jeti_telem`（与 Phase 3 mock platform 联测）：
  - CRC8/CRC16 已知向量；初始化字节/序列号/设备描述 byte-exact；
  - 255 次描述阶段行为、每设备 15 项分组、payload 截断、packet ID 回显；
  - GPS 坐标打包边界（正负/经度标志/分钟截断）、360 度角度/decideg 转换、g-force 正负与截断、home distance/direction 单位换算；
  - 请求超时（3000 vs 3001us）、错误 DATA_ID、CRC 错、RX pending 非零、TX 非空闲时不写/状态正确；
  - 无使能值传感器边界按 §10 D6/D26 决策测试；
  - 传感器使能掩码按 `sensorBusHealth`/battery config/feature/ESC/motor 配置变化；
  - `report_cell_voltage` ON/OFF 切换电压源。
- 门禁：`test_jeti_telem` 全绿；`test_crsf_telem`/`test_ibus_telemetry` 不受影响。

### Phase 5 — FC 集成与调度
- 文件：`main/fc_main.c`、`main/rx/rx.c`（`rxServiceJeti`）、`main/telemetry/jeti_telem.c`、`main/CMakeLists.txt`。
- 行为：
  - `jetiTelemInit()` 在 sensor/attitude 初始化之后调用（强引用），`rx-jeti` 500 Hz HIGH 任务仅在 `JETIEXBUS` provider boot 激活时
    注册；槽体 `rxServiceJeti()` + `jetiTelemProcess()`；门控 `feature(FEATURE_TELEMETRY)`（并沿用现有 CLI 模式检查如果项目有等价信号）；
  - `serialRuntimeApply()`：未注册槽位时禁止运行时启用 JETIEXBUS（提示重启）；切走允许；JETI 仍活跃时重开 RX 后重置/重建
    telemetry 状态；保留 `serialRuntimeApply` 既有 armed 拒绝等规则。
- 测试/门禁：host 全套 + 两个目标构建（`FC_C6_GY87`、`FC_S3_GY87`）+ `tools/verify.sh`（如适用）+ guard 脚本；
  运行 `tools/target.sh test`（按仓库命令）。

### Phase 6 — 文档、验证与证据
- 文档：更新 `docs/fc/README.md` 索引；`docs/hardware_design.md` 角色表；`docs/fc/inav-cli-compat.md`（本地 provider 表与
  `serialrx_inverted` 偏差）；`docs/fc/uart-port-decoupling.md` 放宽“JetiExBus 未实现/不计划”的旧陈述为已实现语义；
  `docs/fc/gnss-requirements-inventory.md` 中 Jeti 行的状态按实际更新（不要夸大）。
- 证据：C6（只要有条件）与 S3 台架/逻辑分析记录写入 `docs/fc/evidence/...`：125000 半双工波形、请求→应答时延、
  真实接收机/发射机或 EX Bus 请求模拟器、通道解码与 failsafe、开漏 TX + 外部二极管合路后的单线共享波形；
  未完成项明确列为未验证，不写“已验证”。
- 最终门禁：host 全绿、`FC_C6_GY87`/`FC_S3_GY87` 构建成功、guard 通过、无新增 weak/TARGET 端口宏、存储版本/参数测试更新。

## 7. 禁止项（防过度设计与自发明红线）

- **不**新增串口功能位、独立 telemetry 串口模型、或“Jeti 独立传感器设备”模式；不修改 `SERIAL_FUNCTION_WIRE_MASK`。
- **不**为 Jeti 另建一套调度框架/DMA/UART 驱动；只扩展既有 `serial_port` 查询与调度注册，不绕过 `uart_manager`/`serial_port`。
- **不**把 Jeti 放进现有 100 Hz `telemetry` slot 或 `bridge/*`；不把 EX Bus 状态塞进桥接层。
- **不**新增弱符号/弱未定义引用；不因 host 测试省略对象而让生产链接静默缺模块。
- **不**“修正”参考的 quirk（255 次描述循环、`"INAV D1"/"INAV D2"` 标签、请求最大长度/长度检查细节、GPS 分钟换算公式、
  `EMPTY` check 等）除非用户明确要求并另行以 iNav 行为证据立项。
- **不**新增与参考无关的配置参数（`serialrx_inverted`、`telemetry_switch`、`telemetry_inverted`、`jeti_*` 新参数等）；
  不实现配置迁移；不改变既有本地 `serialrx_provider` 值 0/1/2。
- **不**假设本地 echo，不按 TX 字节数丢 RX，不凭“硬件不支持”拒绝；**不**假设 ESP32 具备原生单线半双工、
  不配置单线模式或方向控制，单线 EX Bus 由与 IBUS 相同的外部二极管合路电路自动实现；开漏条件按 iNav
  `SERIAL_BIDIR` 电学证据处理，不丢 `PORT_PROVIDER_IBUS` 既有行为。
- **不**修改 target 引脚表或目标默认绑定；不把新驱动写入与任务无关的文件；不重构全仓库 CRC/参数系统。
- **不**新增文件级跨协议共享全局；RX parser 必须每实例上下文；telemetry 单实例但显式上下文/初始化。
- **不**修改 `docs/fc/uart-port-decoupling.md` 中的“禁止无 iNav 引用新增 function bit”等既有规则本身。

## 8. 验证门槛（汇总）

1. `cmake -S test -B test/build && cmake --build test/build -j && (cd test/build && ctest --output-on-failure)` 全绿。
2. 新增/更新测试覆盖 §3 全表数据源、§1 全状态机/CRC/边界、§4 provider/MSP/参数/存储。
3. `tools/verify.sh`、`tools/target.sh test`（仓库现行入口）通过。
4. `tools/tests/test_no_target_port_bindings.py` 通过；新增源码无 `TARGET_*` 端口宏、无新 weak。
5. `FC_C6_GY87` 与 `FC_S3_GY87` IDF 构建通过（按 AGENTS 基准的构建命令）。
6. 台架/逻辑分析证据：125000 8N1 半双工请求应答时延、开漏 TX + 外部二极管合路后的单线共享波形、通道与请求解析；未完成则标记未验证。
7. 文档更新、配置面/存储版本变更记录齐全。

## 9. 与既有文档的冲突处理

- `docs/fc/uart-port-decoupling.md` 原写“JetiExBus 等未实现，不计划”；已更新为“由 `FUNCTION_RX_SERIAL` provider 实现，
  单实例；无独立 telemetry function bit”，并链接本方案/组件契约。
- `docs/fc/inav-cli-compat.md` 已补充 `serialrx_provider`（本地 JETIEXBUS=3，iNav 值 5 经 MSP 映射）及
  `serialrx_inverted` 偏差（仍不支持；JETIEXBUS 非反相）。
- `docs/hardware_design.md` 已将 JETI EXBUS 更新为已支持 receiver/telemetry，并注明仅非反相、普通双工 UART +
  外部二极管合路、无独立 telemetry function bit。
- `docs/fc/gnss-requirements-inventory.md` 已将 Jeti 行按实际实现/验证状态更新（host 验证；台架未验证；Trip Distance=0 为偏差）。

## 10. 决策（已冻结）

实现计划已采纳以下全部推荐项；正式决策记录见
`docs/fc/03-interface-and-acceptance.md` §4 的 D23-D30。组件契约见
`docs/fc/components/r4-rx-jetiexbus.md` 与 `docs/fc/components/p5-jeti-ex-telemetry.md`。

- **D1 Trip Distance**（已采纳：D26）：当前项目无 total-travel 累加源。本次先保留参考表项并输出 0、在偏差表登记
  “数据源缺失”，不顺手新增导航统计子系统；若要真值，另行单列任务按 iNav `navigation.c:3258-3276,4624,4750-4780`
  移植并测试。
- **D2 依赖范围**（已采纳：D23）：同时移植 `JETIEXBUS` RX provider 与 Ex Telemetry 应答器（成对且事实上必需，否则
  telemetry 无法工作）。
- **D3 `report_cell_voltage` 参数**（已采纳：D27）：追加该 MIRROR 参数并把 `STORAGE_VERSION` 38→39（旧配置整体失效，
  无迁移）。
- **D4 `serialrx_inverted`**（已采纳：D27）：本次不支持反相 EX Bus（按 iNav 默认非反相）并在文档登记偏差；不另立项移植
  `serialrx_inverted` MIRROR。
- **D5 调度频率/时序**（已采纳：D25/D28）：接受 500 Hz `rx-jeti` 轮询 + 台架计时验收；若实测 3 ms/4 ms 窗口不满足，
  允许改为 1 kHz（逐案记录 CPU 成本与偏差）。
- **D6 无使能传感器边界**（已采纳：D26）：参考在无任何使能值传感器时存在越界未定义行为；采用最小安全行为“不进入值阶段、
  不发值消息、不索引描述项”，并在偏差记录登记。

### 10.1 实现计划冻结决议（D23-D30）

- **D23 成对移植与单实例**：成对移植 `JETIEXBUS` RX provider + Ex Telemetry 应答器；绑定仅用
  `FUNCTION_RX_SERIAL` + `serialrx_provider=JETIEXBUS`，不新增串口功能位；单实例限制
  （`serialrx_provider_rx2=JETIEXBUS` 由 `configFromPort` 按 backup-invalid 路径拒绝并记录错误，保持单 RX；
  primary=JETI 允许）。
- **D24 物理层**：ESP32 使用普通双工 UART 双 pad（TX/RX）+ 外部二极管合路/隔离电路；不配置原生单线/RS485/方向 GPIO；
  运行时 TX 开漏（共享总线条件扩展 IBUS + JETIEXBUS）；不假设本地 echo，不按 TX 长度丢 RX。
- **D25 轮询 gap**：轮询 UART 无法取得逐字节 ISR 时间戳；保留 iNav `>1000 us` gap 判定接口；`rxServiceJeti()` 只按检测到的
  服务空闲间隔置 gap（每次批量读字节时记录 `lastByteReadUs`；仅当上一次服务调用读到 0 字节且本次读到字节前距
  `lastByteReadUs` 严格 `>1000 us` 时，对本次首批字节传 `gapBefore=true`；连续有字节的服务调用传 `gapBefore=false`；
  落在两次服务之间且无空闲 tick 的短间隔不可观测）。偏差记录在案，并以 500 Hz 分块 host 测试与台架计时验证。
- **D26 Trip Distance 与无使能值传感器**：Trip Distance 输出 0（无 total-travel 数据源，单独偏差）。
  `hasActiveValueSensor` 定义为 `exSensorEnabled` 中存在索引 `i` 使 `jetiExSensors[i].exDataType != EX_TYPE_DES`
  且 bit `i` 置位（排除索引 0 与 16 的描述项；由使能位掩码计算，GPS 开关后重算）；描述阶段仍按 255 次发送；值阶段每个
  请求必须先执行 iNav `allSensorsActive`/GPS 恢复检查（`telemetry/jetiexbus.c:577-585`：GPS 通信/估计 fix 出现时重新
  `enableGpsTelemetry(true)` 并重算 `hasActiveValueSensor`）；检查后若 `hasActiveValueSensor == false`，不调用
  `createExTelemetryValueMessage`、不写任何串口字节、不索引 `jetiExSensors[0]`，请求状态从 `RECEIVED` 直接复归 `ZERO`
  且保持 RX 状态（不进入 TX），`item` 保持无值哨兵（`firstActiveSensor` 不作为有效值项索引使用）；测试断言无 UART 写、
  状态清空、无越界/崩溃且下一请求行为一致；仅 GPS 在描述结束后 fix 到达必须能重新使能并发送值消息。
- **D27 `report_cell_voltage` 与持久化**：追加 `report_cell_voltage` MIRROR（默认 OFF，范围 0..1），
  在 `jetiTelemInit()` 中通过 `paramBind()` 绑定到单实例 `jetiTelemContext_t` 的 RAM 字段 `reportCellVoltage`；
  运行时值消息只读该字段，热路径禁止 `paramGet()`/字符串扫描；`paramSet`/存储恢复/CLI/MSP 写入经绑定字段自然同步，
  下一值消息立即生效；绑定失败保持默认 0（OFF）；`STORAGE_VERSION 38 → 39`；新本地 PG 组冻结为
  `{id=2039, name="telemetry_report_cell_voltage", prefix="report_cell_voltage"}`（append-only 尾组，不拆已有组）；
  `serialrx_inverted` 本次不支持（非反相 EX Bus）。
- **D28 调度、单一服务路径与初始化 API**：`rx-jeti` 500 Hz HIGH（实测超窗可评估 1 kHz，记录 CPU/时序）；
  JETI 只由 `rxServiceJeti()` 驱动 parser，`rxProcess()` 对 JETI 跳过 parser（仍发布通道）；运行时启用需重启
  （slot 未注册时拒绝并记录 `"JETIEXBUS RX requires a reboot"`）；唯一 telemetry 重置/初始化 API 为 `jetiTelemInit()`；
  boot 在 `batteryInit()` 之后调用，`serialRuntimeApply` 在 JETI 仍激活且 `feature(FEATURE_TELEMETRY)` 为真时于
  `rxInit()` 成功后调用 `jetiTelemInit()`。
- **D29 TxIdle 与写事务**：HP `serialTxIdle` 冻结为 `uart_wait_tx_done((uart_port_t)identifier, 0) == ESP_OK`（非阻塞；
  硬件 TX FIFO/发送完成即 idle）；与 iNav `isUartTransmitBufferEmpty()` 的软件 TX 环空语义不同，作为安全偏差登记；
  LP 使用 `lpUartTxIdle()`（TX 环 head==tail，非线末位）；未打开/未知→false，USB/BLE/STM32 不适用路径→true；
  Ex Telemetry 使用 `serialTryWrite()` 非阻塞整帧写，只有返回完整长度才提交编码器/请求状态，返回 0 时保留旧编码器
  状态与 `RECEIVED` 请求态待下一 tick/窗口内重试。
- **D30 `FEATURE_TELEMETRY` 运行时切换**：`jetiTelemProcess()` 每次先检查 feature；关闭时清除请求/收发状态并标记未
  初始化；从关闭变为开启后（含 boot 时 feature 关闭、之后 CLI `feature +TELEMETRY`），在 JETI provider active 时
  懒调用 `jetiTelemInit()` 重建 enable 表/描述计数后再处理请求；1→0→1 不回复旧请求。`rx-jeti` 槽在 provider active
  时始终调用 `jetiTelemProcess()`，由函数内部按 feature 门控；boot 的 `jetiTelemInit()` 仍仅在 `batteryInit()` 之后
  且 feature 开启时调用。

## 11. 实现与验证记录（2026-12-28）

Status: 已实现（host 测试 / 目标构建通过）；台架与硬件项未验证，不声称已验证。

### 11.1 实现文件与测试映射

| 文件 / 测试 | 内容 |
|---|---|
| `main/protocol/jeti/jeti_exbus_protocol.c/.h` | EX Bus 常量、`jetiExBusCalcCRC16`、共享 `calcCRC8` |
| `main/rx/rx_jetiexbus.c/.h` | `RX_PROVIDER_JETIEXBUS`、per-instance 解析上下文、通道解码、请求 mailbox、`rxServiceJeti()` |
| `main/telemetry/jeti_telem.c/.h` | 24 项传感器表、Ex Telemetry 编码、请求/应答状态机、数据源映射 |
| `main/uart/serial_port.c/.h`、`main/uart/uart_manager.c`、`esp32c6/hal_lp_uart.c` | `serialRxPending`/`serialTxIdle` 查询与共享总线开漏条件扩展（IBUS + JETIEXBUS） |
| `main/config/port_config.c/.h`、`param.c`、`param_defaults.c`、`param_inav_index.c`、`pg_registry.c`、`storage.h` | JETIEXBUS provider（本地 3）、125000/HALF_DUPLEX、`report_cell_voltage`（key 1134、PG 2039）、`STORAGE_VERSION 39` |
| `main/protocol/msp/msp_fc.c`、`tools/inav_import.py` | MSP iNav 值 5 映射与导入器 provider 名 |
| `main/rx/rx.c/.h`、`main/fc_main.c`、`main/CMakeLists.txt` | `rxServiceJeti()` 单一服务路径、`rx-jeti` 500 Hz HIGH 槽、boot/runtime apply 门控与初始化顺序、强引用链接 |
| `test/spec/test_rx_jeti.c`、`test/spec/test_jeti_telem.c` | R4/P5 主机测试；另有 `test_rx`、`test_port_config_*`、`test_pin_plan`、`test_serial_config`、`test_msp_fc*`、`test_console`、`test_param*`、`test_storage`、`test_serial_port`、`test_scheduler` 与 `test_no_target_port_bindings.py` 集成/守卫 |
| `test/CMakeLists.txt`、`test/sil/sil_stubs.c` | 新测试目标与 `sil_core` 链接桩 |

### 11.2 偏差与用户/结构可见变更

- **D25（轮询 gap）**：轮询式 UART 不能取得逐字节 ISR 时间戳；`rxServiceJeti()` 只在“上一服务调用读到 0 字节且距
  `lastByteReadUs` 严格 >1000 us”时把本批首批字节标记为 `gapBefore=true`。两次服务之间且无空闲 tick 的短间隔不可观测；
  已用 500 Hz 分块主机测试覆盖，台架波形/时序仍未验证。
- **D29（TxIdle/写事务）**：HP `serialTxIdle` 使用非阻塞 `uart_wait_tx_done(..., 0)`（硬件 TX 完成语义，异于 iNav
  软件 TX 环空）；LP 使用 `lpUartTxIdle()`（仅 TX 环空，不保证线末位），USB/BLE/STM32 不适用路径返回 true。
  Ex Telemetry 使用 `serialTryWrite()` 非阻塞整帧写，仅完整长度返回才提交编码器与请求状态，返回 0 保留旧状态重试。
- **D30（`FEATURE_TELEMETRY` 运行时切换）**：`jetiTelemProcess()` 每次检查 feature；关闭时清除请求/收发状态并标记未初始化；
  重新开启且 JETI provider active 时懒调用 `jetiTelemInit()` 重建使能表/描述计数，1→0→1 不回复旧请求。
- 其余已冻结决策见 §10.1：D23（成对移植、单实例）、D24（普通双工 UART + 外部二极管合路，开漏 TX，不按 TX 长度丢 RX）、
  D26（Trip Distance 输出 0；无使能值传感器时不发值消息、不索引 `jetiExSensors[0]`）、D27（`report_cell_voltage`
  MIRROR、storage v39、反相 EX Bus 不支持）、D28（`rxServiceJeti()` 单一服务路径、`rx-jeti` 500 Hz HIGH、运行时启用需重启、
  唯一 `jetiTelemInit()`）。
- 用户/结构可见变更：无新增串口 function bit、无 target 引脚表改动；绑定仍为 `FUNCTION_RX_SERIAL` +
  `serialrx_provider=JETIEXBUS`（本地枚举 3，MSP/iNav 5）；新增 `report_cell_voltage` 参数；
  `STORAGE_VERSION 38 -> 39`（旧 blob 整体失效，无迁移）；新增仅 boot 时 JETIEXBUS 激活才注册的 500 Hz `rx-jeti` 任务。

### 11.3 已执行验证与台架缺口

- Host：`cmake -S test -B test/build && cmake --build test/build -j` 通过；`ctest` 127/127 通过（含 `test_rx_jeti`、
  `test_jeti_telem`）；`tools/target.sh test` 127/127 通过；`cmake --build test/build --target sil_core` 通过；
  `python3 tools/tests/test_no_target_port_bindings.py` 13 项通过；`bash tools/check_plan.sh` gaps=0；
  `bash tools/check_deviations.sh` OK。
- 目标构建：`FC_C6_GY87`、`FC_S3_GY87`、`FC_C6_NOGYRO` 均通过。`FC_S3_GY87` 仅证明构建；其运行时/台架仍未验证。
- 已知基线：`bash tools/check_fixed.sh` 因既有非 Jeti 文件失败（`main/sensors/barometer.c`、`main/sensors/calibration.c`
  的 float/double；`main/protocol/msp/msp_sensor.c:35`、`main/nav/fw_position.c:116` 的 pi 匹配）；本次未修改这些文件或检查脚本，
  故 `tools/verify.sh` 在 `check_fixed` 处停止。实际输出记录于
  `docs/fc/evidence/jeti/2026-12-28-jeti-exbus-implementation.md`。
- **台架未验证（missing / not verified）**：125000 8N1 半双工波形、开漏 TX + 外部二极管合路单线波形、500 Hz 请求→应答时延
  （3 ms/4 ms 窗口）、真实接收机/EX Bus 模拟器、真实通道解码与 failsafe。完整缺口与约束见证据文件。
