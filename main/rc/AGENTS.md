# RC Channels — 通道抽象与输出策略

## OVERVIEW
协议无关的 RC 通道层：协议源把线格式转换为 `rcChannels_t`（1000–2000 µs），
输出层只消费该结构，不感知 CRSF/IBUS 编码。

## STRUCTURE
```
rc/
├── rc_channels.h  # 统一通道结构
├── rc_source.h    # 通道源接口
├── rc_source.c    # CRSF 接收机源或 IBUS 从站源；无源目标为空实现
├── rc_output.h    # 9 PWM 输出策略接口（含 rcOutputIsArmed）
└── rc_output.c    # 通道映射、ARM、throttle gate、failsafe
```

## WHERE TO LOOK
| Task | Location |
|------|----------|
| 统一通道结构 | `rc_channels.h` |
| 源初始化/轮询 | `rc_source.c` (`rcSourceInit`, `rcSourceProcess`) |
| 原始 CRSF 通道 | `main/protocol/crsf/crsf_protocol.*` |
| 原始 IBUS 通道 | `main/protocol/ibus/ibus_slave.*` (`ibusSlaveGetChannels`) |
| PWM 映射/ARM/failsafe | `rc_output.c` (`rcOutputProcess`) |
| 当前 ARM 状态 | `rc_output.h` (`rcOutputIsArmed`) |
| 低层 PWM | `main/pwm/pwm_output.*`, `esp32c6/hal_pwm.c` |

## CRITICAL RULES
- **构建期选源**: `TARGET_RC_SOURCE_CRSF` 或 `TARGET_RC_SOURCE_IBUS`；IBUS 源
  复用同一 `rcSourceInit/Process/GetChannels` 接口，不改输出层
- **统一单位**: `rcChannels_t.us[]` 固定 1000–2000 µs；CRSF 172–1811 在
  `rc_source.c` 内转换，IBUS 原始 12-bit 值截断到 1000–2000 µs
- **IBUS 通道数**: `IBUS_SLAVE_CHANNEL_COUNT` 为 16；通道 5 = ARM
- **通道 5 = ARM**: 不作为 PWM 输出
- **通道 3 = throttle**: 映射到 PWM2；disarmed/failsafe 强制
  `TARGET_THROTTLE_ZERO_US`
- **ARM 状态导出**: `rcOutputIsArmed()` 供 ESC 帧构建使用；disarmed 时 ESC
  油门通道也强制 idle
- **failsafe**: 无有效通道帧超过 `TARGET_RC_FAILSAFE_MS` 时全部输出
  `TARGET_PWM_FAILSAFE_US`，throttle 归零，并保持 disarm
- **不自动 re-arm**: failsafe 恢复后要求 ARM 先低再高
- **不在此层解析协议**: CRSF/IBUS 细节留在各自 source

## VERIFIED
- `test/spec/test_rc_output.c`：disarmed/armed、failsafe、恢复后强制低-高
  re-arm 均通过。
- `test/spec/test_rc_source_ibus.c` 4 项通过：16 通道、1000–2000 µs 截断、
  `valid`/`lastUpdateMs` 透传、无效从站保持 invalid。
- `ibus_dual_endpoint_tests` 5 项通过：9 PWM 与接收机通道一致、failsafe 输出、
  ESC 断链时电压 N/A 而空速仍有效。
- 新目标硬件启动无 UART/PWM 初始化错误；CRSF 空速链路正常。
- 9 路 PWM 已用示波器实测：50 Hz、1000–2000 µs 正常；ARM/failsafe 的
  硬件行为仍以单测为准，未逐项做整机 failsafe 注入。
- IBUS2 目标的 PWM 波形与整机 ARM/failsafe **尚未在硬件上验证**。
