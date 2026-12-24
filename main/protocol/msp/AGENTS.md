# MSP Protocol — 协议解析

## OVERVIEW
MSP (MultiWii Serial Protocol) 解析器，支持 v1、v2 native、v2 over v1。
基于 iNav 7.1.0-RC1 源码 (src/main/msp/)。

## OBSERVED ON-WIRE DATA (measured 2026-10-20)
115200bps 8N1, adapter RX only, no bytes transmitted:
- Sensor streams continuously: 31.2 fps total; `0x1F05` and `0x1F06` alternate
  at 15.6 Hz each and share the same timestamp per pair.
- All frames are MSP v2 native with direction byte `<` (0x3C); 100% of captured
  frames pass CRC8-DVB-S2.
- Payload is the iNav 11-byte sensor struct (do not reorder):
  `u8 instance | u32 timeMs | float value | int16 temp (centi-degrees C)`
- `0x1F05` (BAROMETER): `value` = `pressurePa`, observed 101509..101513 Pa
- `0x1F06` (AIRSPEED): `value` = `diffPressurePa`, observed ~90 Pa; airspeed is
  derived by Bernoulli, the field is NOT an airspeed
- `temp` observed 3135..3141 → 31.35..31.41 °C
- Authoritative struct: `mspSensorAirspeedDataMessage_t` in
  `src/main/msp/msp_protocol_v2_sensor_msg.h` of the iNav 7.1.0-RC1 tree listed in
  the root `AGENTS.md` REFERENCE SOURCES.

## PITOT ZERO CALIBRATION (iNav-compatible)
- 从第一帧有效 `0x1F06` 开始计时，窗口 4000 ms（iNav `CALIBRATING_PITOT_TIME_MS`）
- 时间基准为本地单调时钟 `platformMillis()`，不使用报文自带的 `timeMs`
  （传感器重启会让 `timeMs` 归零，不能用来判断链路存活）
- 零点 = 窗口内样本均值；样本标准差须 ≤ `101325 * 0.00001 Pa`（约 1.01 Pa），超限则重启窗口
- 校准完成后零点冻结；**流中断不重新校准**
- 空速包间隔 > 500 ms 只让 `mspSensorIsValid()` 返回 false（数据过期），
  校准状态与零点保留；恢复后直接使用原零点
- 校准完成前桥接层不输出空速

## MSP AIRSPEED (port-agnostic)
- `MSP2_SENSOR_AIRSPEED` 是端口无关的被动 MSPv2 流：任何运行时 `PORT_FUNCTION_MSP` 端口上的传感器消息都经 `mspSerialProcessCommand()` -> `mspSensorProcessPacket()` 接收，没有固定的 LP/RX-only 绑定；`fcBridgeProcess()` 每个控制周期刷新桥接缓存。
- **HARDWARE VERIFIED (2026-11-08)**: `TEST_EVIDENCE` — live `MSP2_COMMON_SERIAL_CONFIG` readback: virtual port 1 (identifier 1) mask `0x00000001` MSP, virtual port 2 / LP UART (identifier 2) mask `0x00000001` MSP. `USER_FACT` — iNav Configurator connects through the LP UART, the MSP airspeed sensor is wired RX-only on the other MSP port, and both work normally (normal operation only; no airspeed/pressure value claimed). This proves passive injection is port-agnostic and does not require TX: the firmware does not require the airspeed port to be RX-only or a particular fixed MSP port.

## STRUCTURE
```
msp/
├── msp_protocol.h    # 协议定义 (magic, 状态枚举, 包结构体)
├── msp_protocol.c    # 状态机解析 (14个状态) + 帧编码
├── msp_sensor.h      # 气压计传感器数据结构
└── msp_sensor.c      # 从 MSP 帧提取空速数据
```

## WHERE TO LOOK
| Task | Location |
|------|----------|
| 状态枚举 | `msp_protocol.h` (MSP_STATE_*) |
| 字节解析 | `msp_protocol.c` (mspProcessByte) |
| 数据包 | `msp_protocol.c` (mspPacket_t) |
| 帧编码 | `msp_protocol.c` (mspEncodePacket) |
| 传感器数据 | `msp_sensor.*` |

## CONVENTIONS (MSP 特有)
| Pattern | Rule | Example |
|---------|-------|---------|
| Magic | 帧头标识 | `$` / `'X'` (v2) |
| 方向字节 | `<` / `>` | 命令/响应 |
| crc v1 | XOR 逐字节 | `mspChecksumXor()` |
| crc v2 | DVB-S2 (8-bit) | `mspCrc8DvbS2()` |
| 包接收完成 | 状态跳转 | → `MSP_STATE_COMMAND_RECEIVED` |
| 状态重置 | `mspPacketReset()` | 全部清零 |

## CRITICAL RULES
- **单字节状态机**: `mspProcessByte()` 一次处理一个字节，不可缓存多字节
- **缓冲区限制**: `MSP_PORT_INBUF_SIZE` (256 bytes) 是最大帧大小
- **命令提取**: 从 `s_inbuf` 解析 cmd/size 后拷贝到 `s_packet.payload`
- **状态机跳转**: 接收完成后状态跳转至 `MSP_STATE_COMMAND_RECEIVED`，下次调用前由调用者检查包
- **v2 over v1**: 特殊处理 — v1 包头解析后进入 `MSP_STATE_HEADER_V2_OVER_V1`，继续读取 v2 数据体

## KNOWN ISSUES
- CRC 函数在多个模块重复实现
- `mspEncodePacket()` 仅实现 v2 native，未实现 v1 编码
- 静止残余约 0.2~0.5 m/s：`sqrt(2ΔP/ρ)` 在零点附近会放大压差噪声（±0.5 Pa 即约 ±0.4 m/s）
- `mspSensorCalculateAirspeedCms()` 仍按 `Pa * 10000` 定点假设取压差，与 iNav 的 float Pa 不符（无调用者）
- MSPv1 头解析把 size 拼进 cmd（`s_inbuf[1] | (s_inbuf[0] << 8)`），v1 命令号错误；本传感器只走 v2，暂未触发
