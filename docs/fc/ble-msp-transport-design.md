# BLE 串口桥 — 设计（VCP 型 serial port）

Status: **Stage 1 implemented; C6 board-validated (Android + Windows + iPhone).** 阶段 1 已落地：
CraftName 持久化（storage v34）、BLE 3 分钟连接窗口、`SERIAL_PORT_BLE`、
CC2541 + Nordic NUS GATT 均已在工作树实现；`FC_C6_GY87` 与 `FC_S3_GY87` 均构建通过。
`FC_C6_GY87` 已上板验证：Android SpeedyBee、Windows 11 26H2 / Intel AX210 与
iPhone SpeedyBee 均能建链并完成 GATT 订阅；S3 板级仍待验证。Windows 中心端要求
非空 scan response，否则会发现 `ADV_IND` 但不发 `CONNECT_IND`；发射功率用
+9 dBm。台架记录见
`docs/fc/evidence/rf/ble-msp-c6-2026-12-03.md`。本文取代归档 memo
`docs/archive/fc/ble-msp-transport-memo.md` 的「讨论结论，未实施」。归档文件按
[archive 规则](../archive/README.md)保持冻结，不再修改。

Implementation note (2026-12-03): 主机测试 105/107（2 个 `set` 列表期望待随
CraftName 同步，与 BLE 无关）；`tools/target.sh build FC_C6_GY87` 与
`FC_S3_GY87` 均 exit 0；应用大小约 C6 1.17 MB、S3 937 KB。C6 板级已验证
建链/GATT/窗口，见上述台架记录；S3 未上板，LP UART 共存与吞吐未验证。

Date: 2026-12-02.
Scope: ESP32-C6 / ESP32-S3 上，用芯片内 NimBLE 把一个 **VCP 型 serial port**
暴露给固件，作为 MSP/CLI 的字节流传输。既有协议层、MSP 命令、CLI 行为与飞行
行为不变；仅新增 BLE 运行时控制命令。分阶段交付：阶段 1 先打通串口语义与
CLI/MSP 通路，阶段 2 再做持久化与 MSP2/Configurator 暴露。
Authority: iNav 8.0.0 源码树 `/home/felix/Downloads/inav`；上位机契约以
iNav Configurator 8.0.1 源码 `/home/felix/Downloads/inav-configurator`
为准。iNav 自身没有固件内 BLE 协议栈（其板子把 BLE 模块挂在 UART 上，如
`src/main/target/SPEEDYBEEF405V4/target.h:56`），本设计是 ESP32 特有的传输
实现；MSP/CLI 行为仍以 iNav 与现有实现为准。

---

## 1. 需求

### R1. 每次启动后 3 分钟可连接窗口

固件每次启动（上电、任何复位）后立即广播，并从启动时刻起给 **180 s** 的
连接窗口。窗口内没有建立连接，则停止广播，直到下一次启动或 CLI 执行
`ble enable`。

- 窗口是常量 `BLE_CONNECT_WINDOW_MS = 180000U`，不做成 CLI/MSP 参数，不进入
  持久化配置面。
- 窗口只约束「广播/接受新连接」。

### R2. 连接成功后不再超时

一旦连接建立，连接不设超时，固件不主动断开；连接由上位机决定保持多久。
窗口在连接期间不生效。

### R3. 断开即重新计时（不监测会话内容）

任何断开（无论本次会话是否收发过数据）都立即从断开时刻起重新开始 180 s 窗口，
并恢复广播。不监测会话内容，不做「有效访问」判定。连上就保持；断开就再给
3 分钟。

### R4. 重启就是重启固件，不做监测

`MSP_REBOOT`、CLI `save`/`defaults`/`exit`、上电、异常复位都是重启固件本身；
固件重启后按 R1 自然重新开始窗口。BLE 层不检测、不特判重启，也不提供「只重置
计时器而不重启」的隐藏操作。

### R5. 串口桥就是串口桥（功能不设限）

BLE 是对固件暴露的**通用 serial port**，功能上与 UART/USB VCP 等价：

- 双向、全双工字节流；MSP v1 + v2 全部命令（含 `MSP_SIMULATOR`/HIL 回复）；
- CLI 进入/退出、命令表、回显、提示符与串口路径一致；
- 任意分片：一帧可跨多个 GATT write，一个 write 也可含多帧；
- **不对协议/功能做限制**。桥只带来性能差异（BLE 的时延/吞吐），不带来功能
  差异；能否承载某协议由其性能是否满足决定，不由白名单决定。

阶段 1 只绑定 MSP（桥的主要用途），阶段 2 再开放为可配置的通用串口。

### R6. 按原有 CLI 规则：单实例、解锁时阻止进入

- 固件只有一个 CLI 会话实例，BLE 不能新增第二个并发 CLI；行为与 UART MSP
  端口一致。
- 解锁时阻止进入 CLI（`mspCliEntryAllowed()`，`main/protocol/msp/msp_serial.c:197-206`），
  BLE 不例外。
- 但**不因解锁主动断开 BLE、不拒绝 MSP 数据**；上位机自行决定是否断开。

### R7. 连接/断开始终从干净状态开始

每次连接建立和断开都复位 BLE 的 MSP 解析状态与收发队列，避免上一会话残留字节
被当成新会话输入（类比 `consoleEnterUart()` 进入 CLI 前排空 UART 积压，
`main/cli/console.c:6259-6279`）。

### R8. 广播名 = 持久化 CraftName，未设置时用 TARGET 名

详见 §7。

### R9. 阶段划分

- **阶段 1（先做）**：BLE 是 VCP 型 serial port，固定 `PORT_FUNCTION_MSP`，
  不进 `serialConfig` 持久化行，不改 `MSP2_COMMON_SERIAL_CONFIG`；只在 CLI
  可见/管理。打通 MSP（Configurator）、CLI、HIL。
- **阶段 2（测试成熟后再做）**：把 BLE 行加入 `serialConfig_t` 并持久化，经
  MSP2/Configurator 暴露，支持配置任意协议。阶段 1 的代码结构必须为阶段 2
  留出扩展点，但不提前实现。

---

## 2. 生命周期状态机（极简）

状态变量：

- `s_bleWindowDeadlineMs`（`uint32_t`，`platformMillis()` 时间基）
- `s_bleConnected`（`bool`）

到期判断：`(int32_t)(now - s_bleWindowDeadlineMs) >= 0`（回绕安全）。

| 当前状态 | 事件 | 动作 |
|---|---|---|
| `WINDOW`（广播中） | 启动/复位 | `deadline = now + 180000`；开始广播 |
| `WINDOW` | 建立连接 | 停止广播；`connected = true`；复位队列/解析器 → `CONNECTED` |
| `WINDOW` | tick 且 `now ≥ deadline` | 停止广播 → `CLOSED` |
| `WINDOW` | CLI `ble enable`/`ble on` | `deadline = now + 180000`；保持/恢复广播 → `WINDOW` |
| `WINDOW` | CLI `ble disable`/`ble off` | 停止广播并关闭窗口 → `CLOSED` |
| `CONNECTED` | 任意断开 | 复位队列/解析器；`connected = false`；`deadline = now + 180000`；开始广播 → `WINDOW` |
| `CONNECTED` | tick | 不动作（不超时、不主动断开） |
| `CLOSED`（不广播） | tick | 不动作 |
| `CLOSED` | CLI `ble enable`/`ble on` | `deadline = now + 180000`；开始广播 → `WINDOW` |

- `CLOSED` 没有自动恢复；下一次重启或显式 CLI `ble enable` 才能离开。
- 连接期间窗口到期与否都不影响连接（R2）；断开时无条件重新计时（R3）。
  已连接时 `ble enable` 被拒绝；`ble disable` 不改变断开后自动重新计时的规则。

---

## 3. 传输模型：VCP 型 serial port

BLE 不是 console 特例，也不再引入 `MSP_TRANSPORT_BLE`；它是一个**与 UART/USB
VCP 同构的 serial port**，通过现有 `serial_port` usage 表与 `serialPlatform*`
接入。这与 iNav 的 `serialPort_t` + 驱动模型一致（iNav 的 USB VCP 就是
`SERIAL_PORT_USB_VCP = 20`，并带自己的 `functionMask`）。

### 3.1 阶段 1 的形态

```
serial_port usage 表
  ├─ 0..3  UART / LP UART
  ├─ USB   (SERIAL_PORT_USB, 固定 MSP, 非持久化)
  └─ BLE   (SERIAL_PORT_BLE, 阶段1 固定 MSP, 非持久化)
              ↓ serialPlatformOpen/Read/Write/TryWrite/WaitTxDone
          esp32c6|esp32s3 的 BLE 环形缓冲 + NimBLE
```

- 新增 `SERIAL_PORT_BLE`（紧随 `SERIAL_PORT_USB` 的额外槽位，非 port-config 行）；
  `serialInit()` 像保留 USB 槽一样保留它；`serialApplyConfig()` 不触碰它。
- 阶段 1 固定 `PORT_FUNCTION_MSP`，启动时 `serialOpen(SERIAL_PORT_BLE,
  PORT_FUNCTION_MSP, 0, frame, false, false, SERIAL_COMM_FULL_DUPLEX, NULL)`，
  与 USB VCP 的打开方式相同（`console.c:6396-6404` 是同一模式）。
- 不修改 `serialConfig_t` 的行数、32 B 存储块或 `MSP2_COMMON_SERIAL_CONFIG`
  （阶段 1 不改 MSP2 wire、不改 Configurator Ports 页）。
- 通过 CLI 暴露该端口与状态（见 §8）；不解锁、不新增第二个 CLI。

### 3.2 直接复用的现有路径（这是选 VCP 型的理由）

| 能力 | 复用点 | 说明 |
|---|---|---|
| MSP 收 | `mspSerialAllocatePorts()` → `mspPortInit(..., MSP_TRANSPORT_UART, NULL)` → `mspSerialProcessOnePort()` 用 `serialRead()` | BLE 槽被当作 UART-transport MSP 口；`serialRead` 转到 `serialPlatformRead` |
| MSP 发 | `mspPortWrite()` → `serialWrite()` | BLE 槽 `identifier >= 0`，走 `serialPlatformWrite` |
| HIL 非阻塞回复 | `mspPortWriteFrame()` 的 `MSP_SIMULATOR` 分支 → `serialTryWrite()` | BLE 实现 `serialPlatformTryWrite`（整帧入队或 0） |
| CLI | `mspEnterCli()` → `consoleEnterUart(identifier)`；`consoleWrite()` 按 `s_uartCliIdentifier` 路由 | `consoleEnterUart` 本就按 identifier 通用，BLE 无需新传输枚举 |
| 单 CLI/解锁门 | `mspCliEntryAllowed()` | 原规则不变，BLE 同样在解锁时阻止进入 |

- `mspPortHasUart()`（`msp_serial.c:32-34`）名字带 UART，但 BLE 走
  `MSP_TRANSPORT_UART` 即可复用；可选的纯改名（如 `mspPortIsSerial`）不改变行为，
  阶段 1 不做无谓改动。
- 因为 BLE 是 `MSP_TRANSPORT_UART`，`mspCliEntryAllowed()` 天然生效（R6），
  无需额外豁免。

### 3.3 阶段 2 的扩展点（本次不实现）

- 在 `serialConfig_t` 增加 BLE 行，扩展存储块与 `MSP2_COMMON_SERIAL_CONFIG`，
  经 Configurator Ports 页暴露。
- 协议不设白名单（R5）：BLE 口可绑定固件支持的任何 function；只记录性能差异，
  由使用者判断是否合适。
- 旧存储直接失效、回默认，不写迁移；旧配置用 CLI `dump` 重新导入（已定）。

---

## 4. 数据路径与并发

**NimBLE host 任务上下文（回调）只做搬运，不解析：**

- GATT write 回调：字节推入 `s_bleRxRing`（单生产者/单消费者），唤醒消费者；
  不调用 MSP/CLI、不阻塞。
- connect/disconnect 回调：只更新状态标志。

**消费点：**

- `serialSlot()`（100 Hz, LOW，`main/fc_main.c:984-993`）中：
  - `mspSerialProcess()` 经 `mspSerialProcessOnePort()` → `serialRead()` 排空
    `s_bleRxRing`，沿用 `mspPortProcessByte()` + `mspSerialProcessCommand()`；
  - `consoleProcess()` 在 CLI 会话时经 `serialRead(SERIAL_PORT_BLE)` 读取。
- 不为此新增高优先级任务。

**发送：**

- `serialPlatformWrite/TryWrite` 把整帧放入 `s_bleTxRing`，由 NimBLE host 任务
  按 MTU-3 分片 notify。
- 环形缓冲至少容纳一个最大 MSP 回复帧（`MSP_PORT_OUTBUF_SIZE` 1024 +
  `MSP_HEADER_V2_SIZE` 5 + 校验，`main/protocol/msp/msp_protocol.h:72,50`）；
  建议留 2 帧余量。
- 队列满或无订阅者：整帧丢弃并计数（类比 `consoleMspDropCount()`，
  `main/cli/console.c:6292-6306`），绝不阻塞控制槽。
- `serialPlatformWaitTxDone` 等待 TX 环清空；MSP 不需要，仅为通用串口语义保留。

**约束：**

- 同一时刻最多一个 BLE 连接。
- 连接建立/断开时复位 `s_bleRxRing`、`s_bleTxRing` 与 MSP 解析器（R7）。
- `serialPlatformOpen/Close` 只管理 usage 槽位与 handle；射频生命周期（广播、
  窗口、连接）由 BLE 层拥有，`Close` 不停止 BLE 栈。

---

## 5. GATT 服务定义（上位机契约，无扩展）

只实现两组通用服务：**CC2541 (FFE0)** 与 **Nordic NUS**。它们是上位机的连接
端点（不是固件扩展）；UUID/角色以 Configurator 8.0.1
`js/connection/connectionBle.js` 为准（已核对该源码）：

| 名称 | Service | 上位机 write 特征 | 上位机 read/notify 特征 | delay |
|---|---|---|---|---|
| CC2541 based | `0000ffe0-0000-1000-8000-00805f9b34fb` | `0000ffe1-…` | `0000ffe1-…` | 30 ms |
| Nordic NUS | `6e400001-b5a3-f393-e0a9-e50e24dcca9e` | `6e400003-…` | `6e400002-…` | 30 ms |

**SpeedyBee Type 1/2 私有服务不实现**：SpeedyBee App 可连接兼容的通用 BLE
桥接器（用户决定），私有 service 是纯冗余。

上位机行为（源码事实，必须匹配）：

- `navigator.bluetooth.requestDevice({ acceptAllDevices: true, optionalServices: [...] })`；
- `sendImplementation()` 固定按 `BLE_WRITE_BUFFER_LENGTH = 20` 分片 `writeValue()`；
- `startNotification()` 要求所选 read 特征带 `.properties.notify`；
- Electron 端有 `select-bluetooth-device` 选择窗（`js/main.js:97`）。

实现方式：

- CC2541：`FFE1` 同时具备 `Write` 与 `Notify`。
- NUS：Configurator 把 `6E400003` 当 write、`6E400002` 当 read/notify，与
  Nordic 规范相反。为了让 Configurator 与规范 NUS 客户端都能工作，两个特征
  都声明 `Write | WriteWithoutResponse | Notify`：任一特征的 write 都进同一
  字节管道，notify 同时发往两个特征（无订阅者时无副作用）。这是属性级兼容，
  不新增协议/功能。
- 不注册 SpeedyBee 私有服务、不广播 service UUID、不使用扩展广播。

---

## 6. MTU 与分片（不做特殊处理）

- 不主动协商 MTU；使用栈默认值（默认 ATT MTU 23 → payload 20）。若栈已协商出
  更大值，下行按 `MTU - 3` 分片。
- 上行恒为 20 B 分片（Configurator 源码事实），固件必须跨 write 重组。
- 不改 MSP 帧格式或命令。

---

## 7. 广播名：CraftName 持久化

### 7.1 需求

BLE 广播本地名 = 持久化 CraftName；为空时回退到 TARGET 名
（`FC_C6_GY87` / `FC_S3_GY87`）。

### 7.2 iNav 基准

- `src/main/fc/config.h:30` `MAX_NAME_LENGTH 16`
- `src/main/fc/config.h:84` `char craftName[MAX_NAME_LENGTH + 1];`（`systemConfig_t`，
  随 PG 持久化）
- `src/main/fc/config.c:125` 默认空串
- `src/main/fc/settings.yaml:4033-4038` CLI 设置 `name`（string，field `craftName`）
- `src/main/fc/cli.c:3762-3769` `set name=` 走 `VAR_STRING`，转大写，引号保留前导空格
- `src/main/fc/fc_msp.c:1512-1518` `MSP_NAME` 输出 craftName
- `src/main/fc/fc_msp.c:3107-3115` `MSP_SET_NAME` 写 ≤16 字节并 NUL 填充

### 7.3 本项目现状（核对过的缺口）

- 参数系统只有标量类型，无字符串（`main/config/param.h:16-27`）。
- 无 CraftName 存储：`MSP_NAME` 返回空、`MSP_SET_NAME` 只 ACK 不落盘
  （`main/protocol/msp/msp_fc.c:1751-1752`、`test/spec/test_msp_fc.c:6891-6904`）。
- CLI 无 `name`；`set name=foo` 报错；`OSD_CRAFT_NAME` 因无存储未实现。

### 7.4 实现要求

1. 新增持久化 `craftName[17]`（iNav `systemConfig_t` 等价物）。新字段直接提升
   存储版本；旧存储按既有策略整体失效、回默认，不写迁移；旧配置用 CLI `dump`
   重新导入。
2. CLI `name`：`get name` 打印；`set name=...` 存值（≤16 字节，iNav 大写/引号语义）。
3. MSP：`MSP_NAME` 读、`MSP_SET_NAME` 写（≤16，NUL 填充）。
4. BLE 初始化时读取；非空作为广播名，否则用 TARGET 名。
5. 不实现 `pilot_name`（除非另行要求）。

---

## 8. 广播与 CLI 暴露

**广播：**

- 启动即广播（legacy advertising，31 B 内）；只含 flags 与本地名，不携带
  service UUID，不使用扩展广播。
- 连接后停止广播；按 §2 恢复。

**CLI 暴露（阶段 1）：**

- BLE 槽位以固定 `PORT_FUNCTION_MSP` 出现在 CLI 的串口视图/状态中（只读即可），
  便于确认端口存在与窗口/连接状态。
- CLI `ble`/`ble status` 显示 `ready`、`connected`、`advertising`、
  `adv_active`、连接代次、窗口截止时间/剩余秒数、TX/RX 丢弃字节数，以及实际
  广播名（CraftName，未设置时为 TARGET 名）。`ble enable`（别名 `ble on`）
  重新开启 180 s 窗口；`ble disable`（别名 `ble off`）关闭窗口并停止广播。
  这些操作只影响运行时射频状态，不写入持久化配置。
- **不进入** `MSP2_COMMON_SERIAL_CONFIG`，Configurator 的 Ports 页不显示它；
  阶段 2 再暴露。
- CLI 会话走现有单实例路径：`#` → `mspEnterCli()` → `consoleEnterUart(SERIAL_PORT_BLE)`；
  `consoleProcess()` 读 `serialRead(SERIAL_PORT_BLE)`，`consoleWrite()` 写回；
  不改 `consoleEnterUart` 的语义，不新增传输枚举。
- 解锁时 `mspCliEntryAllowed()` 阻止进入（R6）。

---

## 9. 安全（非目标）

- 不设计 BLE 专用认证体系；默认不强制配对/绑定。
- 后续如需要，可在 USB/CLI 预设配对 PIN。
- 不实现「加密后才允许 MSP」之类的新策略。

---

## 10. 资源与共存

- 需要启用 `CONFIG_BT_ENABLED` 与 NimBLE host/controller（C6 已有
  `CONFIG_SOC_ESP_NIMBLE_CONTROLLER=y`；当前两个 sdkconfig 都是
  `# CONFIG_BT_ENABLED is not set`）。
- FC 不启用 Wi-Fi，没有 Wi-Fi/BT 共存负担。
- 开销必须实测并记录：
  - flash：应用必须放进 factory 分区（3968 KiB）；
  - DRAM/IRAM：NimBLE host 任务栈与缓冲从 441.5 KiB 共享池支出；
  - 时序：保持 `docs/fc/README.md` §3 既有验收（control < 15%、nav/control 零
    late ticks/零 overrun），在 BLE 广播中/已连接/MSP 会话中各测一次。
- S3 使用同一 NimBLE 栈；C6 先验证，S3 随后。

---

## 11. 失败处理与可观测性

- 广播到期 → 停止广播；下一次重启或 CLI `ble enable` 可重新开始窗口。
- notify 失败/无订阅者/队列满 → 整帧丢弃并计数。
- 断开 → 复位解析器与收发队列，立即重新计时（R3）。
- BLE 初始化失败 → 禁用 BLE 并记录，不得阻止启动、不得影响 UART/USB/PWM。
- 建议计数：连接次数、窗口到期次数、RX/TX 丢帧数（不作为配置参数）。

---

## 12. 非目标

- OS 级 BLE→串口桥；经典蓝牙。
- 飞控侧解锁/连接策略；空闲超时；主动断开；会话内容监测。
- BLE 专用认证/命令白名单/功能裁剪（R5：只论性能，不论功能）。
- 多 BLE 连接。
- 阶段 1：把 BLE 做成持久化 port-config 行或经 MSP2 暴露。
- MTU 主动协商、扩展广播、广播 service UUID、NUS 双角色兼容。
- 新增可配置 180 s 窗口时长的 CLI/MSP 参数。
- Wi-Fi；`pilot_name`。

---

## 13. 验收与证据计划

**主机单元测试：**

1. 窗口：启动打开、180 s 后停止；连接保持超过 180 s 不被断开；任意断开立即
   重新计时；未连接到期后可经重启或 CLI `ble enable` 恢复；`ble disable`
   关闭窗口后 `halBlePoll` 不自行恢复。
2. 串口语义：BLE 槽位通过 `serialRead/Write/TryWrite` 收发；MSP 帧跨多 write
   重组；单 write 多帧。
3. CLI：单实例；解锁时 `#` 被阻止；未解锁时 CLI 经 BLE 正常进入/退出（exit 重启）。
4. CraftName：设置后重启保留；广播名 = CraftName；清空后 = TARGET 名。

**台架（C6 优先）：**

1. Configurator 8.0.1 经 BLE 连接并通过 MSP 读写一个配置值。
2. CLI 经 BLE：`status`/`help`/`ble status`；解锁后确认 `#` 被阻止。
   在 USB CLI 执行 `ble disable`/`ble enable`，确认窗口关闭后可无需重启恢复。
3. HIL：通过 PC 侧 BLE→COM 桥接跑一次 MSP_SIMULATOR 会话，观察
   `HIL_MAX_SAMPLE_AGE_MS`/`HIL_TIMEOUT_MS` 是否稳定（台架级）。
4. 窗口：断开后 180 s 内可重连、空闲 180 s 后不可连接、重启恢复。
5. BLE 广播中/连接/MSP 会话三种状态下的 `tasks`/`status`，确认无控制/导航回归。
6. 结果写入 `docs/fc/evidence/rf/` 的新日期记录（证据不可改写；重跑新建记录）。

---

## 14. 开放问题

无未决项。服务集合已定：CC2541 + NUS；SpeedyBee Type 1/2 私有服务不实现。

---

## 15. 溯源与参考

- 归档前置讨论：`docs/archive/fc/ble-msp-transport-memo.md`（继承：CLI 必须 /
  不做飞行中策略 / 不做复杂安全 / MTU 不特殊处理；服务集合由「四服务」收敛为
  CC2541 + NUS，SpeedyBee 私有 service 不做，其 App 可走兼容通用桥）。
- 硬件通路证据：`docs/fc/evidence/rf/c6-ble-wifi-bringup-2026-11-11.md`
  （初始化/广播/扫描）。
- 台架验证：`docs/fc/evidence/rf/ble-msp-c6-2026-12-03.md`
  （C6 建链/GATT/窗口；Android + Windows + iPhone；吞吐/共存未验证）。
- 上位机：`/home/felix/Downloads/inav-configurator/js/connection/connectionBle.js`、
  `js/main.js:97`（8.0.1）。
- CraftName：iNav `config.h:30,84`、`config.c:125`、`settings.yaml:4033-4038`、
  `cli.c:3762-3769`、`fc_msp.c:1512-1518,3107-3115`。
- iNav 无固件内 BLE 栈；板级 BLE 走 UART，如
  `src/main/target/SPEEDYBEEF405V4/target.h:56`。
- 现有实现锚点：`main/uart/serial_port.h`、`main/uart/uart_manager.c`、
  `main/protocol/msp/msp_protocol.h`、`main/protocol/msp/msp_serial.c`、
  `main/cli/console.c`、`main/fc_main.c`、`main/config/port_config.h`、
  `main/config/param.h`、`main/fc/hil.h`。
