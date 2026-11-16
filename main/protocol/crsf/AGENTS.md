# CRSF Protocol — 解析与遥测编码

## OVERVIEW
CRSF (Crossfire Serial Protocol) 帧解析与遥测编码。解析器按端口实例化，
每个 CRSF 链路一个 `crsfParser_t`；CRC8/DVB-S2 校验通过后才暴露帧。
参考 iNav 7.1.0-RC1 `src/main/rx/crsf.c`、`src/main/telemetry/crsf.c`，以及
EdgeTX `radio/src/telemetry/crossfire.cpp`。

## STRUCTURE
```
crsf/
├── crsf_protocol.h  # 帧类型/地址、crsfParser_t、编码 API
└── crsf_protocol.c  # 状态机、CRC、通道解包、0x0A 编码
```

## WHERE TO LOOK
| Task | Location |
|------|----------|
| 帧类型/地址 | `crsf_protocol.h` (`CRSF_FRAMETYPE_*`, `CRSF_ADDRESS_*`) |
| 解析实例 | `crsfParserInit()` / `crsfParserProcessByte()` |
| 帧结果 | `crsfParserGetFrame()` / `crsfParserGetChannels()` |
| CRC | `crsfCrc8()` |
| 通用编码 | `crsfBuildFrame()` |
| 空速编码 | `crsfBuildAirspeedFrame()` |
| 桥接发送 | `main/bridge/crsf_bridge.c` |
| 上位机 | `tools/crsf_host/` |

## CONVENTIONS
| Pattern | Rule | Example |
|---------|------|---------|
| 帧地址 | FC/接收机链路为 0xC8 | `CRSF_ADDRESS_FLIGHT_CONTROLLER` |
| 帧长度 | type + payload + CRC | 0x16: 24；0x0A: 4 |
| CRC | DVB-S2，覆盖 type + payload | `crsfCrc8()` |
| RC 通道 | 0x16，16 × 11 bit，LSB-first | 22 字节 payload |
| 空速 | 0x0A，uint16 大端，0.1 km/h | 12.3 km/h → `00 7B` |
| 链路统计 | 0x14，RSSI/LQ/SNR | `crsfParserGetLinkQuality()` |

## CRITICAL RULES
- **每端口一个实例**: 接收机与电调链路各自 `crsfParser_t`，不可共用静态状态
- **CRC 先行**: 只有 CRC 正确的帧才置 `frameDone`/`valid`
- **长度校验**: `length-2` 为 payload 长度，不得超过 `CRSF_PAYLOAD_SIZE_MAX`
- **地址过滤**: 接收机解析器期望 0xC8；0 表示接受任意地址（电调链路）
- **通道解包**: 手工按 11 bit LSB-first 解包，不使用紧凑位域结构
- **空速来源**: 只发 0x0A；不得用 GPS 地速或电池容量字段冒充空速/RPM
- **发送时机**: 桥接层在收到有效 0x16 且空速有效后，以 10 Hz 发送 0x0A

## VERIFIED
- 硬件：CRSF 上位机以 420000 波特发送 0x16（50 Hz），桥接回 0x0A（10 Hz）。
- ASPD 跟随 MSP 空速（静止约 0.6–4.3 km/h）；CH340 在 420k 偶发 CRC 错误，合法帧仍可解码，上位机统计坏帧。
- `tools/crsf_host/main.py --once` 收到首帧后以 0 退出。

## KNOWN ISSUES
- 0x16 通道尚未映射到 9 路 PWM；ARM/failsafe 未实现。
- ESC 0x08/0x0C/0x0D 遥测未解析，也未转发到接收机。
- 遥测发送目前以“曾收到 0x16”为门控，未实现链路超时/failsafe 状态。
