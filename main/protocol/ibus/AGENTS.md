# IBUS Protocol — FlySky iBUS 从站应答与主站链轮询

## OVERVIEW
FlySky iBUS 两套角色：
- 从站：接收机（主机）轮询，设备（传感器）应答（旧 `ESP32C6_LP_MSP_0_IBUS`）；
- 主站：桥作为上游主机，扫描地址 1..15，发现/查询类型/轮询测量。
富斯链上每个传感器可主从合一：上游传感器会先收集下游传感器，再向上游
报告多个传感器。主站必须保存任意地址的帧，不能只保存当前轮询地址。
标准依据：Betaflight `src/main/telemetry/ibus_shared.c`、EdgeTX
`radio/src/telemetry/flysky_ibus.cpp`，与 iNav 6.0 `ibus.c` 交叉核对。

## STRUCTURE
```
ibus/
├── ibus_protocol.h  # 从站命令/地址/类型常量 + API
├── ibus_protocol.c  # 从站请求解析 + 应答帧生成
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

## CONVENTIONS (IBUS 特有)
| Pattern | Rule | Example |
|---------|------|---------|
| 地址 | 菊花链位置；单传感器为 1，0 号保留 | `IBUS_SENSOR_ADDRESS` |
| 请求 | 4 字节 `[0x04, cmd\|addr, chk_lo, chk_hi]` | `04 A1 5A FF` |
| 应答 | 发现回显 4 字节；类型/测量 6 字节 | `06 91 7E 02 xx xx` |
| 帧长度 | **整帧字节数**（含长度字节和校验和） | 6 字节帧写 `0x06` |
| 校验和 | `0xFFFF - Σ(校验和之前的字节)`，小端 | 16 位累减和 |

## CRITICAL RULES
- **仅应答自己的地址**：`IBUS_SENSOR_ADDRESS` 之外的请求一律忽略
- **发现回显**：`0x8X` 请求原样回 4 字节
- **类型应答**：`0x9X` 回 `[0x06, 0x91|addr, 0x7E, 0x02, chk]`（SPE，2 字节）
- **测量应答**：`0xA0|addr` 回 `[0x06, 0xA0|addr, km/h 低, 高, chk]`，整数 km/h
- **不再主动发送**：只有收到请求才应答
- **轮询时限**：接收机约每 7–8 ms 询问一次，主循环需在此窗口内完成应答

## SINGLE-WIRE ECHO
- 单线总线会把发送帧回灌到 RX；发现回显与请求字节完全相同，不处理会自激
- `sendFrame()` 在 `uartWriteIBUS()`（等待 TX done）之后用
  `uartReadIBUSExact()` 精确读回本次发送长度：内容一致则丢弃
- 不一致的字节存入 `s_pending`，在下一次 `ibusProcess()` 解析，
  避免全双工总线把紧随其后的下一请求吞掉
- 回显过滤不改变 712 µs 收发切换时序；单线实例仍需在应答前补该延时（当前两线实例不冲突）

## MASTER (IBUS_MASTER)
- 新目标 `ESP32C6_LP_MSP_CRSF_IBUS_PWM` 的 UART1 是主站，115200，全双工。
- 主站状态机：`0x8X` 发现 → `0x9X` 类型 → `0xA0|addr` 测量；扫描 1..15 后
  轮询已发现传感器。
- 链式聚合：任何地址的 type/measurement 帧都保存；上游传感器可在一个请求后
  返回下游地址 1、2... 的多帧，主站按帧内地址归档。
- 当前仅收集数据，尚未把 IBUS 电压/电流/RPM/温度映射到 CRSF 0x08/0x0C/0x0D。
- 单测：模拟“地址 1 的 RPM 传感器同时报告地址 2 电压传感器”，两个值均被收集。

## VERIFIED
- 从站硬件验证：PC 上位机扫描到 addr=1、type=0x7E、size=2，测量值随 MSP 空速变化，
  校验错误为 0（`tools/ibus_host/`）。
- 主站：模拟链式多传感器单测通过；真实富斯电调/传感器链尚未验证。

## KNOWN ISSUES
- 半双工单线的本地回显已过滤；712 µs 收发切换延时仍未实现。当前实例 TX/RX
  分离（全双工），不冲突；改单线时必须确认主机释放时序。
- iNav 与 Betaflight/EdgeTX 的类型表在 0x0B 之后不一致；0x7E 三边一致。
- 主站未接入真实链；若实际传感器把多个传感器的类型/计数打包在**同一地址的单帧**内，
  需要抓取真实帧后扩展解析。
