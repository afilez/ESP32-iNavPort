# IBUS Protocol — FlySky iBUS 传感器应答

## OVERVIEW
FlySky iBUS 遥测传感器端实现：接收机（主机）轮询，设备（传感器）应答。
标准依据：Betaflight `src/main/telemetry/ibus_shared.c`、EdgeTX
`radio/src/telemetry/flysky_ibus.cpp`，与 iNav 6.0 `ibus.c` 交叉核对。

## STRUCTURE
```
ibus/
├── ibus_protocol.h  # 命令/地址/类型常量 + 公共 API
├── ibus_protocol.c  # 请求解析 + 应答帧生成
└── ibus_api.h       # 旧 API 头（未被引用，待合并）
```

## WHERE TO LOOK
| Task | Location |
|------|----------|
| 命令常量 | `ibus_protocol.h` (`IBUS_DISCOVER_SENSOR` 等) |
| 应答逻辑 | `ibus_protocol.c` (`handleRequest`) |
| 校验和 | `ibus_protocol.c` (`ibusChecksum`) |
| 字节流解析 | `ibus_protocol.c` (`ibusRxByte`) |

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

## VERIFIED
- 硬件验证：PC 上位机扫描到 addr=1、type=0x7E、size=2，测量值随 MSP 空速变化，
  校验错误为 0（`tools/ibus_host/`）。

## KNOWN ISSUES
- 半双工单线总线所需的收发切换延时（实测约 712 µs）未实现；当前实例 TX/RX
  分离（全双工），不冲突。改单线半双工时必须补。
- iNav 与 Betaflight/EdgeTX 的类型表在 0x0B 之后不一致；0x7E 三边一致。
