> Historical record. Superseded; not a current source.

# BLE 作为 MSP/CLI 串口桥 — 讨论结论

状态：**讨论结论，未实施**
日期：2026-11-11
范围：ESP32-C6 的 BLE 应用方式；把现有 UART 的 MSP/CLI 连接替换为芯片内 BLE 传输
前置证据：`docs/fc/evidence/rf/c6-ble-wifi-bringup-2026-11-11.md`（C6 BLE/WiFi 硬件通路已确认）

---

## 0. 结论

BLE 只作“串口桥”：MSP 配置 + CLI，与 USB VCP 同级。本质是**把 UART 传输换成
BLE 传输**，MSP 协议层、命令处理、CLI 逻辑不变。不引入额外的产品策略设计。

---

## 1. 已决定（用户）

| # | 决定 |
|---|---|
| 1 | **四个 BLE 服务全部实现**：CC2541 (FFE0)、Nordic NUS、SpeedyBee Type 1/2。Configurator 按 service UUID 匹配，并行注册互不冲突 |
| 2 | **CLI 必须支持**：有些配置 GUI 做不了 |
| 3 | **不额外设计飞行中连接策略**：SpeedyBee 已有“解锁提示断开、可强行保持”，产品层已定 |
| 4 | **不做复杂安全模型**：需要时用配对 PIN，可在 USB VCP 下通过 CLI 预设 |
| 5 | **MTU 不特殊处理**：BLE 协商自然增大；有现成案例 |

---

## 2. 上位机事实（iNav Configurator 8.0.1）

`js/connection/connectionBle.js` 内建 Web Bluetooth 通道，支持：

| 名称 | service UUID | write 特征 | read 特征 | delay |
|---|---|---|---|---|
| CC2541 based | `0000ffe0-0000-1000-8000-00805f9b34fb` | `0000ffe1-…` | `0000ffe1-…` | 30 ms |
| Nordic NUS | `6e400001-b5a3-f393-e0a9-e50e24dcca9e` | `6e400003-…` | `6e400002-…` | 30 ms |
| SpeedyBee Type 2 | `0000abf0-0000-1000-8000-00805f9b34fb` | `0000abf1-…` | `0000abf2-…` | 0 ms |
| SpeedyBee Type 1 | `00001000-0000-1000-8000-00805f9b34fb` | `00001001-…` | `00001002-…` | 0 ms |

机制：

- 发送按 **20 字节**分片 `writeValue`（`BLE_WRITE_BUFFER_LENGTH = 20`）。
- 接收对 read 特征 `startNotifications()`，用 `characteristicvaluechanged` 取字节。
- Electron 桌面端有 `select-bluetooth-device` 与自定义选择窗口（`js/main.js`）。
- 因此不需要 OS 级 BLE→串口桥；C6 无经典蓝牙也不构成障碍。

MTU 事实：上行（PC→FC）受 Configurator 固定 20 B 分片限制，协商再大仍是
20 B/包；下行（FC→PC）可用协商后的更大 MTU。读参数表的瓶颈在上行分片数，
这也是 delay 0 的 SpeedyBee 服务更顺的原因。不改变方案。

---

## 3. 固件现状与集成点

`main/protocol/msp/msp_protocol.h`：

```c
typedef enum {
    MSP_TRANSPORT_NONE = 0,
    MSP_TRANSPORT_UART,
    MSP_TRANSPORT_CONSOLE
} mspTransport_t;
```

- `mspPort_t` 已带 `write` / `tryWrite` 回调，注释明确：UART 端口把 `write`
  留空、改用 `serialWrite`；提供回调的传输自己负责发送。
- `mspSerialProcessOnePort()` 只处理 `mspPortHasUart()`（`transport == UART &&
  identifier >= 0`）。
- CLI 入口：`mspCliNonMspByte()` 的 `'#'` 依赖 `consoleEnterUart(identifier)`，
  该函数是 UART 专用。

结论：BLE 与现有 `MSP_TRANSPORT_CONSOLE` 同构，加一个 `MSP_TRANSPORT_BLE`
即可；**BLE 不进入 `serial_port.c` 的 usage 表**（没有波特率/帧/反相，且是
事件驱动而非 `serialRead(timeout)` 轮询）。

---

## 4. 实现面（三处）

1. **传输适配**
   NimBLE 写回调在 host 任务上下文，FC 的 MSP 处理在主循环。BLE 收到的字节
   投入队列，由现有 MSP 槽位消费；完整帧后调用 `mspSerialProcessCommand()`。
   这是唯一的并发点。

2. **发送**
   `mspPortInit(port, -1, MSP_TRANSPORT_BLE, bleNotify)`；回复帧经 GATT notify
   按协商 MTU 分片。

3. **CLI 路由**
   `consoleEnterUart()` / `mspPortHasUart()` 需扩展到非 UART 传输，使 console
   会话能绑定 BLE。这是“CLI 必要”带来的唯一结构性改动。

端口生命周期：GATT 连接建立时分配 `mspPort_t` 槽，断开时释放
（`mspPortInit(..., MSP_TRANSPORT_NONE, NULL)`）。MSP 无状态，无需保留。

---

## 5. 明确不做

- 不做 OS 级 BLE→虚拟串口桥（C6 无经典蓝牙；Configurator 用 Web Bluetooth）。
- 不额外设计飞行中连接/保持策略（沿用 SpeedyBee 式产品行为）。
- 不做 BLE 专用认证体系（需要时用配对 PIN，CLI 预设）。
- 不为 MTU 做特殊适配（自然协商）。

---

## 6. 未验证

- Configurator 的 BLE 实测（本机无蓝牙适配器、`bluetoothd` inactive）。
- SpeedyBee App 实测（四个服务的实际匹配情况）。
- `CLI over BLE` 的路由改动。
- NimBLE 加入 FC 固件后的 flash/RAM 开销与对 250 Hz/100 Hz 环的影响。

---

## 7. 参考

- `tools/reference/inav-configurator/js/connection/connectionBle.js`
- `tools/reference/inav-configurator/js/main.js`（Electron 蓝牙选择）
- `main/protocol/msp/msp_protocol.h`（`mspTransport_t`、`mspPort_t`）
- `main/protocol/msp/msp_serial.c`（`mspPortHasUart`、`mspSerialProcessOnePort`、
  `mspEnterCli`）
