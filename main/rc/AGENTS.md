# RC Channels — 通道抽象与输出策略

## OVERVIEW
协议无关的 RC 通道层：协议源把线格式转换为 `rcChannels_t`（1000–2000 µs），
输出层只消费该结构，不感知 CRSF/IBUS 编码。规范通道顺序与 iNav 一致：
A、E、R、T（`rcChannels_t.us[0..3]`；yaw=2，throttle=3，
iNav `rx/rx.c:72` `rcChannelLetters[] = "AERT"`）。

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
- **throttle = `us[3]`**: 规范顺序的第四个非 aux 通道；yaw = `us[2]`。
  PWM 输出槽由 `TARGET_THROTTLE_CHANNEL` 决定，与 RC 输入索引无关；
  disarmed/failsafe 强制 `TARGET_THROTTLE_ZERO_US`
- **ARM 状态导出**: `rcOutputIsArmed()` 供 ESC 帧构建使用；disarmed 时 ESC
  油门通道也强制 idle
- **failsafe**: `main/rc/failsafe.c` 的 iNav 八相位服务拥有链路判断、procedure、
  `FAILSAFE_MODE` 和 arming latch；RX core 每 tick 调用 received/failed hook。
  输出层不再有独立 safe-pulse 策略。
- **不自动 re-arm**: `FAILSAFE_LANDED` 锁存 rearm gate；`MONITORING` 结束后仍需
  ARM 先低再高
- **不在此层解析协议**: CRSF/IBUS 细节留在各自 source

## VERIFIED
- `test/spec/test_rc_output.c`：disarmed/armed、failsafe、恢复后强制低-高
  re-arm 均通过。
- `test_rx` / `test_rx_ibus` / `test_rx_sbus`：运行时 provider 选择、通道透传与
  failsafe 数据路径通过。
- `FC_C6_GY87` 已烧录并启动；failsafe 的完整台架注入记录见
  `docs/fc/evidence/FAILSAFE/`。
