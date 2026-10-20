# CRSF Protocol — 遥测协议

## OVERVIEW
CRSF (Crossfire Serial Protocol) 遥测帧解析器。
基于 iNav 6.0 (src/main/rx/crsf.c)。

## STRUCTURE
```
crsf/
├── crsf_protocol.h  # 帧类型枚举、地址定义、帧结构体
└── crsf_protocol.c  # CRC8 计算、帧解析
```

## WHERE TO LOOK
| Task | Location |
|------|----------|
| 帧类型 | `crsf_protocol.h` (CRSF_FRAMETYPE_*) |
| 地址枚举 | `crsf_protocol.h` (CRSF_ADDR_*) |
| 帧结构体 | `crsf_protocol.h` (crsfFrame_t) |
| 解析入口 | `crsf_protocol.c` |

## CONVENTIONS (CRSF 特有)
| Pattern | Rule | Example |
|---------|-------|---------|
| 帧头 | 0xC8 | CRSF_PACKET_SIZE |
| 帧长度 | 紧随帧头 | 1-64 字节 |
| CRC | DVB-S2 逐字节 | `crsfFrameCRC()` |
| RC 通道 | 0x16 类型 | 16 通道 × 11 位 = 22 字节 |

## CRITICAL RULES
- **同步帧头**: 检测 0xC8 开始新帧
- **长度优先**: 根据 frameLength 确定数据体大小
- **CRC 验证**: 帧尾 CRC 匹配后才处理帧数据
- **帧路由**: 按 cmd (frameType) 分发到不同处理函数
