# IBUS Protocol — FlySky iBUS 从站应答与主站链轮询

## OVERVIEW
FlySky iBUS 两套角色：
- 从站：接收机（主机）轮询，设备（传感器）应答；模块保留在固件中，供 IBUS 端口使用；
- 主站：上游主机扫描地址 1..15，发现/查询类型/轮询测量。
富斯链上每个传感器可主从合一：上游传感器会先收集下游传感器，再向上游
报告多个传感器。主站必须保存任意地址的帧，不能只保存当前轮询地址。
标准依据：Betaflight `src/main/telemetry/ibus_shared.c`、EdgeTX
`radio/src/telemetry/flysky_ibus.cpp`，与 iNav 7.1.0-RC1 `ibus.c` 交叉核对。

## STRUCTURE
```
ibus/
├── ibus_protocol.h  # 从站命令/地址/类型常量 + API
├── ibus_protocol.c  # 从站请求解析 + 应答帧生成
├── ibus_slave.h     # IBUS2 接收机从站：16 通道 + 遥测测量集
├── ibus_slave.c     # 32 字节伺服帧/4 字节请求解析，立即应答
├── ibus_esc.h       # IBUS2 电调主站：电压读取 API
├── ibus_esc.c       # 7 ms 伺服帧、地址扫描、EXTV 轮询
├── ibus_master.h    # 主站传感器描述与查询 API
├── ibus_master.c    # 主站地址扫描、类型/测量轮询、链式多帧收集
└── ibus_api.h       # 旧 API 头（未被引用，待合并）
```

## WHERE TO LOOK
| Task | Location |
|------|----------|
| 命令常量 | `ibus_protocol.h` (`IBUS_DISCOVER_SENSOR` 等) |
| 应答逻辑 | `ibus_protocol.c` (`handleRequest`) |
| 校验和 | `ibus_protocol.c` (`ibusChecksum`) |
| 字节流解析 | `ibus_protocol.c` (`ibusRxByte`) |
| 主站入口 | `ibus_master.c` (`ibusMasterProcess`) |
| 主站结果 | `ibusMasterGetSensor()` / `ibusMasterGetValue()` |
| IBUS2 从站 | `ibus_slave.c` (`ibusSlaveProcess`, `ibusSlaveGetChannels`) |
| IBUS2 电调主站 | `ibus_esc.c` (`ibusEscProcess`, `ibusEscGetVoltage`) |

## CONVENTIONS (IBUS 特有)
| Pattern | Rule | Example |
|---------|------|---------|
| 地址 | 菊花链位置；单传感器为 1，0 号保留 | `IBUS_SENSOR_ADDRESS` |
| 请求 | 4 字节 `[0x04, cmd\|addr, chk_lo, chk_hi]` | `04 A1 5A FF` |
| 应答 | 发现回显 4 字节；类型/测量 6 字节 | `06 91 7E 02 xx xx` |
| 帧长度 | **整帧字节数**（含长度字节和校验和） | 6 字节帧写 `0x06` |
| 校验和 | `0xFFFF - Σ(校验和之前的字节)`，小端 | 16 位累减和 |

## CRITICAL RULES
- **16 地址表**：从站按 iNav 8.0 `ibus_shared.c:74-91` 应答地址 0..15；0 号保留但仍应答
- **发现回显**：`0x8X` 请求原样回 4 字节
- **类型应答**：`0x9X` 回 `[0x06, 0x91|addr, type, size, chk]`，type/size 取自地址表
- **测量应答**：`0xA0|addr` 按该地址 size 回 6 字节（2 字节值）或 8 字节（4 字节值），小端
- **不再主动发送**：只有收到请求才应答
- **轮询时限**：接收机约每 7–8 ms 询问一次，主循环需在此窗口内完成应答

## HALF-DUPLEX MODEL
- Half-duplex is a protocol/communication mode, not a single-wire or native
  controller requirement. See `docs/fc/uart-half-duplex-design.md`.
- This IBUS path is the software-half-duplex reference: a normal full-duplex
  UART, TX-done before echo accounting, and count-based echo discard.
- Bus direction and turnaround are owned by the external circuit / TARGET.
  Firmware waits only for TX completion; it adds no fixed turnaround delay.
- Do not model IBUS RX + telemetry as TX-only or as requiring
  `UART_MODE_RS485_HALF_DUPLEX`.

## LOCAL ECHO (COUNT-BASED)
- 单线总线会把发送帧回灌到 RX；发现回显与请求字节完全相同，不处理会自激
- `sendFrame()` 写应答后先 `serialWaitTxDone()`（`serialWrite()` 只入队），
  再把已写长度赋给 `ignoreRxBytes`
- `ibusSlaveProcessState()` 每次 `serialRead()` 只取 1 字节：先按
  `ignoreRxBytes` 递减丢弃，减到 0 后的字节才进解析器
- 这是 iNav 8.0 `src/main/rx/ibus.c:191` 的
  `rxBytesToIgnore = respondToIbusRequest(...)` 模型；不再做内容匹配或前缀回放
- `serialWrite()` 写入不足 `len` 时不装回显计数，避免吞掉真实流量
- 回显计数不改变总线收发切换；turnaround 属外部电路/TARGET，固件不实现固定延时

## MASTER (IBUS_MASTER)
- IBUS 主站可绑定到任意业务 UART，115200，全双工；`FC_C6_GY87` 默认不绑定 IBUS 主站。
- 主站状态机：`0x8X` 发现 → `0x9X` 类型 → `0xA0|addr` 测量；扫描 1..15 后
  轮询已发现传感器。
- 链式聚合：任何地址的 type/measurement 帧都保存；上游传感器可在一个请求后
  返回下游地址 1、2... 的多帧，主站按帧内地址归档。
- 当前仅收集数据，尚未把 IBUS 电压/电流/RPM/温度映射到 CRSF 0x08/0x0C/0x0D。
- 单测：模拟“地址 1 的 RPM 传感器同时报告地址 2 电压传感器”，两个值均被收集。

## SLAVE + ESC MASTER (legacy target binding, removed)

- `ibus_slave.*`：接收机从站，端口由运行时绑定决定。解析 32 字节 `0x20 0x40` 伺服帧与 4 字节
  遥测请求；校验和后暴露 16 通道。通道 1..14 为 `uint16`，通道 15/16 取前六个
  通道高字节的高半字节（iNav `ibus.c:171-178`）；17/18 不解析（`rcChannels_t`
  只有 16 槽）。
- 应答：发现 `0x8X` 回显 4 字节；类型 `0x9X`、测量 `0xA0|addr` 按地址表 size 回 6/8 字节。
  地址表与 iNav 8.0 `ibus_shared.c:74-91` 一致：1 = EXTV 电压（0.01 V），
  2 = 温度（0.1 °C + 400 偏移），3 = STATUS（模式 + 卫星/定位/home/HDOP 打包），
  15 = SPE（GNSS 地速 km/h），其余行同 iNav。
  **收到有效请求立即在同一调用内写应答，固件不实现固定 turnaround 延时**；
  总线方向由外部电路/TARGET 负责。
- `ibus_esc.*`：电调主站，115200，端口由运行时绑定决定。每 7 ms 发 32 字节伺服帧；帧后 3 ms
  再发请求，请求超时 4 ms；扫描地址 1..15 找 EXTV（type 0x03），发现后每
  100 ms 轮询；电压 500 ms 未更新视为无效；发起交换前要求总线空闲 300 µs。
  disarmed 时油门通道强制 `TARGET_THROTTLE_ZERO_US`；无有效通道时发 failsafe
  帧（油门 1000、ARM 1000、其余 1500）。
- 接收机 SERVO 与 SENSOR 经两枚 1N4148 或到 UART0 RX；UART0 TX（开漏）只驱动
  SENSOR；UART1 只接电调。本地回显按应答长度计数丢弃，不能吞掉紧随的下一请求。
- `main/bridge/ibus_telemetry.*` 把电池/温度/姿态/电流/GNSS/导航数据写入从站 16 地址测量集
  （iNav `ibus_shared.c:151-375`）；这是唯一连接 IBUS 遥测与项目数据源的模块。

## VERIFIED
- 从站 16 地址表与 2/4 字节应答：主机单测通过（`test_rx_ibus`，含地址 2/15、4 字节覆盖、
  发现回显、越界忽略）；改造前的台架扫描（addr=1、type=0x7E）已不适用，新表未上硬件台架。
- 主站：模拟链式多传感器单测通过；真实富斯电调/传感器链尚未验证。
- IBUS2：目标构建通过（bin 0x375d0）；`ibus_slave_tests` 14 项、`ibus_esc_tests`
  15 项、`ibus_dual_endpoint_tests` 5 项全过。硬件台架尚未验证。

## KNOWN ISSUES
- 半双工单线的本地回显按计数丢弃；总线 turnaround 由外部电路/TARGET 负责，
  固件不实现固定延时。改单线时必须确认外部方向电路的释放时序。
- IBUS2 的 SENSOR 总线是开漏单线，从站依赖计数回显过滤；实际接收机请求/应答时序、
  二极管或波形、真实电调链均待台架验证。
- iNav 与 Betaflight/EdgeTX 的类型表在 0x0B 之后不一致；0x7E 三边一致。
- 主站未接入真实链；若实际传感器把多个传感器的类型/计数打包在**同一地址的单帧**内，
  需要抓取真实帧后扩展解析。
