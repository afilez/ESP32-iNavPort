> Historical record. Superseded; not a current source.

# 采样率与环频率解耦 — 讨论记录

状态：**讨论结论，未实施**
日期：2026-10-30
范围：GY-87 I2C 采样、调度槽、I2C HAL。只记录结论与证据，不改代码。
相关提交：`0d839d4`（IMU 槽降到 250 Hz）、`49199c7`（空速与 bridge 移出传感器槽）
前置文档：`../esp32c6_fixed_point_fc_feasibility.md` §11、`components/s4-sensor-bus.md`、
`components/h1-hal-i2c.md`、`evidence/S4/S4-record.md`

---

## 0. 结论摘要

1. 250 Hz 采样在 400 kHz 上只占约 **10%** 总线（含驱动器开销约 13.6%），500 Hz 约 21%（含开销约 26%）。带宽不是当前瓶颈。
2. iNav 7.1.0-RC1 在 **STM32F401 上的 I2C 采样就是 250 Hz**（`TASK_GYRO_LOOPTIME 4000`）。1 kHz 是 PID 环，读的是 scratchpad 缓存，不产生 I2C 事务。因此"iNav F401 1 kHz I2C 采样"不成立。
3. 阻塞读取不是差距来源：iNav F401 的 I2C 是**忙等轮询状态机**，比 IDF 的信号量阻塞更"重"。差距来自调度模型（所有槽串行在同一个 `esp_timer` 任务）与 IDF 事务开销。
4. 提高环频率的约束是**每周期绝对耗时**，与采样率无关；当前 `control+console` 每周期约 1.68 ms，500 Hz 环需要 84%，250 Hz 需要 42%。
5. 异步 I2C 的收益是把 0.4 ms 从串行 tick 链里摘出去，不是"追上 iNav 的 1 kHz"。优先级低于"采样与消费解耦"。

---

## 1. I2C 带宽账（400 kHz）

1 bit = 2.5 µs。14 B burst 含地址相位与重复 START，约 153–156 bit ≈ 0.39 ms。

| 事务 | 每次耗时 | 250 Hz | 500 Hz |
|---|---|---|---|
| IMU 14 B burst | 0.39 ms | 97.5 ms/s → **9.8%** | 195 ms/s → **19.5%** |
| MAG 6 B @50 Hz | 0.20 ms | 10 ms/s → 1.0% | 同 1.0% |
| BMP180 写+读 @10 Hz | 0.18 ms | 1.8 ms/s → 0.2% | 同 0.2% |
| **合计（理论）** | | **~10.9%** | **~20.7%** |
| **含驱动开销** | | **~13.6%** | **~26%** |

"含驱动开销"沿用 `../esp32c6_fixed_point_fc_feasibility.md` §11.2 的 +25% 相对估算，
不是本项目实测值。实测口径见 §5。

采样率与总线占用线性相关；调度基础 tick 提高不会增加总线负载，只增加空 tick 的遍历开销。

---

## 2. 无必要读取核查

| 项 | 现状 | 判定 |
|---|---|---|
| `sensorBusProcess10Hz()` 里的 `baroService()` | 与 250 Hz 槽重复推进同一状态机 | **冗余**，housekeeping 只需 getter；无总线成本，可删 |
| MPU ODR | `MPU_SAMPLE_RATE_HZ 500`，divider 1，而读取只有 250 Hz | **一半样本从未被读**；可改 250（divider 3），需同步 S1 与 iNav 溯源注释 |
| IMU 14 B 中的 2 B 温度 | 每 4 ms 读一次 | 保留：拆开读要多一个 address phase（约 +45 µs），burst 更便宜 |
| `baroService()` 每 4 ms 调用 | 只在 100 ms 到期时启动、只在窗口内读寄存器 | 必要：BMP180 温度窗口 5–9 ms，`elapsed > 9` 会 `abandon()`；移到 100 Hz 槽会判错 |
| MAG 50 Hz | 固定翼 yaw 修正够用 | 可降到 20–25 Hz，仅省约 0.5% 总线，收益小 |
| `attitudeUpdate()` 直接读 I2C | 已在 S4 follow-up 移除，改走 `sensorBusGetImu` | 已解决，无重复事务 |

---

## 3. FIFO 与异步 I/O

### 3.1 硬件事实

- `SOC_I2C_FIFO_LEN = 32`（`tools/reference/esp-idf/components/soc/esp32c6/include/soc/soc_caps.h:248`）。14 B burst 一次装得下，事务中途不需要补数据。
- C6 有 GDMA，但 **I2C 不在 GDMA 外设集合内**，`i2c_master` 也没有 DMA 配置项。I2C 唯一的硬件缓冲是 32 B FIFO 加命令 RAM。

### 3.2 驱动事实

- `halI2cRead()` 使用 `i2c_master_transmit_receive()`，默认**同步阻塞**：调用方挂起直到完成或 20 ms 超时（`esp32c6/hal_i2c.c:90-100`）。
- 调度器运行在 `ESP_TIMER_TASK` 上下文（`esp32c6/platform.c:61`），一次 IMU 读取会让整个 tick 链挂起约 0.4–0.5 ms。
- ESP-IDF v5.5.6 提供 `i2c_master_register_event_callbacks()`：注册 `on_trans_done` 后，事务变为异步、立即返回，完成回调在 ISR 上下文（`driver/i2c_master.h:104-105,157`）。

### 3.3 收益与代价

收益：把 0.39 ms 等待从 tick 路径移走，让"启动传输 → 其他工作 → 完成通知"重叠。

代价：
1. `sensor_bus` 要拆成 start/poll 状态机，样本发布时机改变；
2. 回调在 ISR，不能直接跑 `attitudeUpdate`，需要 task notification 或队列；
3. IMU / MAG / baro 共享一条总线，HAL 不可重入，异步后必须自己排队并定义优先级；
4. 完成时刻不确定，`dt` 必须继续用实测时间戳（`attitudeUpdate()` 已用实测 dt 并 clamp 10 ms）。

**触发条件**：把控制槽提到 500 Hz，或让姿态环与传感器槽抢同一个 `esp_timer` 任务时，才值得上异步；届时总线排队要一起设计。

---

## 4. iNav 7.1.0-RC1 F401 的证据

| 证据 | 内容 |
|---|---|
| `tools/reference/inav-7.1.0-rc1/src/main/fc/config.h:33-37` | `#if defined(STM32F401xx) → TASK_GYRO_LOOPTIME 4000 //MPU6050 runs at 250Hz`；非 F401 才是 1000 |
| `tools/reference/inav-7.1.0-rc1/src/main/fc/fc_tasks.c:433-444` | `TASK_PID` = 1000 µs；`TASK_GYRO` = `TASK_GYRO_LOOPTIME` |
| `tools/reference/inav-7.1.0-rc1/src/main/fc/settings.yaml:219` | `looptime` 默认 1000 µs，可配 2000/3500；这是环频率旋钮 |
| `tools/reference/inav-7.1.0-rc1/src/main/drivers/accgyro/accgyro_mpu6050.c:135,223` | `acc->readFn = mpuAccReadScratchpad`；`gyro->readFn = mpuGyroReadScratchpad` |
| `tools/reference/inav-7.1.0-rc1/src/main/drivers/accgyro/accgyro_mpu.c:91-119` | gyro 的 readFn 每轮读 14 B 并填 scratchpad；acc 的 readFn 只从 scratchpad 取，不碰总线 |
| `tools/reference/inav-7.1.0-rc1/src/main/flight/imu.c` / `fc_core.c:912-913` | 1 kHz PID 环内调用 `accUpdate()`，读的是 scratchpad |
| `tools/reference/inav-7.1.0-rc1/src/main/drivers/bus_i2c_stm32f40x.c:538-544` | `i2cWaitForCompletion()` 是 `do { 状态机 } while (state != STOPPED)` 的忙等轮询；不是 DMA，也不是中断 |

F401 的实际时序账：

| 任务 | 频率 | 每轮 I2C | 总线占用 |
|---|---|---|---|
| `TASK_GYRO` | 250 Hz | 14 B ≈ 0.315 ms | ~7.9% |
| `TASK_PID` | 1 kHz | 0（scratchpad） | 0% |
| 合计 | | | ~7.9% |

scratchpad 只有一份，语义是"最新样本优先"：消费端慢了就丢旧样本，不会堆积。
环频率高于采样率时是零阶保持，`dT` 用实测值；数学上与"250 Hz 采样、4 ms 积分"等价。

---

## 5. 对本项目的含义

### 5.1 tasks 百分比要换算成绝对耗时

`tasks` 的百分比是墙钟时间占比，不是 CPU cycles。换算：

| 槽 | 实测占比 | 周期 | 每周期绝对耗时 |
|---|---|---|---|
| `sensor-bus+attitude` | 18.3% | 4 ms | **0.73 ms** |
| `control+console` | 16.8% | 10 ms | **1.68 ms** |

若 control 槽提到 250 Hz（4 ms）：1.68 ms → **42%**；提到 500 Hz（2 ms）：→ **84%**，不可行。
C6 上控制环的现实上限约 250 Hz，且需要与传感器槽合计（约 60%）。

### 5.2 提环频率前必须先拆负载

`controlSlot()` 里包含 `consoleProcess()`、`logicConditionUpdateTask()`、LED、MSP 快照、
failsafe 等非控制工作。1.68 ms 的构成尚未分解，**下一步应先测量**，再谈提频；
否则提上去的是 USB 写和逻辑条件，不是 PID/混控。

### 5.3 姿态环可以独立于 I2C 采样提频

`attitudeUpdate()` 在样本时间戳未变时跳过积分、只发布快照（S4 follow-up 的行为）。
把它从 `sensorSlot()` 拆到更高频的槽即可，I2C 仍只在 250 Hz 发生。
这是 iNav 的结构，也是"采样率受总线约束、环频率受计算约束"的落点。

---

## 6. 待决策

| # | 决策 | 默认建议 |
|---|---|---|
| 1 | MPU ODR 是否随采样率降到 250 Hz（divider 3） | 做；同步 S1 与溯源注释 |
| 2 | `sensorBusProcess10Hz()` 是否删除 `baroService()` | 做；housekeeping 只留 getter |
| 3 | 是否把姿态更新从传感器槽拆出，控制槽提到 250 Hz | 先测量 `controlSlot` 的 1.68 ms 构成 |
| 4 | 是否引入异步 I2C | 暂不；等控制槽提频时与总线排队一起设计 |

---

## 7. 尚未同步的契约文档

本次只更新本文件与 `kernel-model.md`。以下文档仍按 500 Hz 描述，需要单独决定是否同步：

| 文档 | 位置 | 现状 |
|---|---|---|
| `components/s4-sensor-bus.md` | §1、§3.1、§4、§6 | "read the IMU at 500 Hz"；500 Hz 周期 2000 µs；总线 ~26% |
| `components/s1-mpu6050.md` | §1、§2、§6 | "raw Q15 samples at 500 Hz"；CPU < 1% at 500 Hz |
| `../esp32c6_fixed_point_fc_feasibility.md` | §11.3、§11.2 | 结论"500 Hz 足够"仍成立，但实例采样率已改为 250 Hz |

接口名 `sensorBusProcess500Hz()` 保留历史名，实际调用频率由调度槽决定，不在本次改动范围内。
