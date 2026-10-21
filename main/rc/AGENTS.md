# RC Channels — 通道抽象与输出策略

## OVERVIEW
协议无关的 RC 通道层：协议源把线格式转换为 `rcChannels_t`（1000–2000 µs），
输出层只消费该结构，不感知 CRSF/IBUS 编码。

## STRUCTURE
```
rc/
├── rc_channels.h  # 统一通道结构
├── rc_source.h    # 通道源接口
├── rc_source.c    # 当前 CRSF 接收机源；无源目标为空实现
├── rc_output.h    # 9 PWM 输出策略接口
└── rc_output.c    # 通道映射、ARM、throttle gate、failsafe
```

## WHERE TO LOOK
| Task | Location |
|------|----------|
| 统一通道结构 | `rc_channels.h` |
| 源初始化/轮询 | `rc_source.c` (`rcSourceInit`, `rcSourceProcess`) |
| 原始 CRSF 通道 | `main/protocol/crsf/crsf_protocol.*` |
| PWM 映射/ARM/failsafe | `rc_output.c` (`rcOutputProcess`) |
| 低层 PWM | `main/pwm/pwm_output.*`, `esp32c6/hal_pwm.c` |

## CRITICAL RULES
- **构建期选源**: 当前 `TARGET_RC_SOURCE_CRSF`；未来 IBUS 从设备源复用同一
  `rcSourceInit/Process/GetChannels` 接口，不改输出层
- **统一单位**: `rcChannels_t.us[]` 固定 1000–2000 µs；CRSF 172–1811 在
  `rc_source.c` 内转换
- **通道 5 = ARM**: 不作为 PWM 输出
- **通道 3 = throttle**: 映射到 PWM2；disarmed/failsafe 强制
  `TARGET_THROTTLE_ZERO_US`
- **failsafe**: 无有效 0x16 超过 `TARGET_RC_FAILSAFE_MS` 时全部输出
  `TARGET_PWM_FAILSAFE_US`，throttle 归零，并保持 disarm
- **不自动 re-arm**: failsafe 恢复后要求 ARM 先低再高
- **不在此层解析协议**: CRSF/IBUS 细节留在各自 source

## VERIFIED
- `test/spec/test_rc_output.c`：disarmed/armed、failsafe、恢复后强制低-高
  re-arm 均通过。
- 新目标硬件启动无 UART/PWM 初始化错误；CRSF 空速链路正常。
- 9 路 PWM 已用示波器实测：50 Hz、1000–2000 µs 正常；ARM/failsafe 的
  硬件行为仍以单测为准，未逐项做整机 failsafe 注入。
