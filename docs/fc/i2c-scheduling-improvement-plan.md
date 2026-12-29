# I2C 总线调度与错误处理 — 改进计划

**状态：历史计划快照（P0/P1/P2 已实施，2026-12-29 标注），不是当前调度/架构描述。**
下文 §1 的“单 FreeRTOS 任务 / control 100 Hz / console 在 control slot”等是 2026-11-08
基线，后来已被 `docs/fc/task-scheduling-remediation.md`（独立周期任务、`serial` 槽、
`looptime` 驱动 control 默认 200 Hz）取代；当前任务图以 `docs/fc/README.md` §2 和
`main/fc_main.c` 为准。P3（I2C-UART 桥）未实施；前置条件与 §5 的 RMT 决策不变。
实施时已按符号重新核对；下文行号保留为当时形状。

- 证据基准：commit `37cf38f74766e097368d26f001e954afc30bb021`（2026-11-08）
- 工具链基准：ESP-IDF v5.5.6（`tools/reference/esp-idf`）
- 行号会随其它 Agent 的改动漂移。**检索时以符号名为准**，行号仅用于说明"当时的形状"。

---

## 0. 证据分级

本文档每条结论都标注来源，四类，不可混用：

| 标记 | 含义 |
|---|---|
| `[代码]` | 直接读到实现（本仓库或 IDF 源码） |
| `[文档]` | 现有设计文档的陈述，未经代码验证 |
| `[计算]` | 由 `[代码]`/`[文档]` 的常量做算术，**不是实测值** |
| `[未验证]` | 需台架测量才能确认；**不得据此下结论** |

---

## 1. 现状事实

### 1.1 调度形态

`[代码]` 一个 FreeRTOS 任务承担全部周期工作：

| 事实 | 位置 |
|---|---|
| `platformPeriodicStart()` 创建 `sched_periodic` 任务，prio 5，栈 8192 B | `esp32c6/platform.c:113-149` |
| 该任务用 `vTaskDelayUntil` 按固定周期调 `fn` | `esp32c6/platform.c:57-85` |
| `schedulerTick()` 顺序遍历任务表 | `main/sched/scheduler.c:120-150` |
| 晚到的任务"只跑一次并把 deadline 推到当前时间之后" | `main/sched/scheduler.c:146-148` |
| 运行时间超过周期计入 `overruns` | `main/sched/scheduler.c:141-144` |

任务表 `[代码]` `main/fc_main.c:107-114, 1658-1664`：

| 槽 | 频率 | 周期 | 主要 I2C 动作 |
|---|---|---|---|
| `imu` | 250 Hz | 4 ms | IMU 读 14 B（`sensor-slow` 50 Hz 负责气压计/磁力计） |
| `control` | 100 Hz | 10 ms | 末尾调用 `consoleProcess()`（`fc_main.c:859`） |
| `battery` | 50 Hz | 20 ms | 无 I2C |
| `telemetry` | 100 Hz | 10 ms | 无 I2C |
| `housekeeping` | 10 Hz | 100 ms | 无 I2C |

`[代码]` `fc_main.c:893-895` 的注释自述："`consoleProcess()` runs in the control slot …
both slots share the scheduler task"。

### 1.2 I2C 调用点

`[代码]` HAL 接口 `hw/hal_i2c.h`：`halI2cInit` / `halI2cSetSpeed` / `halI2cProbe` /
`halI2cWrite` / `halI2cRead`。C6 实现 `esp32c6/hal_i2c.c`。

| 事实 | 位置 |
|---|---|
| 超时固定 20 ms，不可由调用者指定 | `esp32c6/hal_i2c.c:6`，用于 `:75/:87/:99` |
| 设备句柄按地址懒创建，存在 `s_dev[128]`（512 B 静态） | `esp32c6/hal_i2c.c:9, 13-28` |
| `halI2cSetSpeed()` 移除全部设备句柄后改 `s_hz` | `esp32c6/hal_i2c.c:51-68` |
| 内部上拉开启，glitch 过滤 7 个采样周期 | `esp32c6/hal_i2c.c:40-41` |
| 引脚 SCL=GPIO2 / SDA=GPIO3，400 kHz | `main/targets/FC_C6_GY87.h:42-45` |

调用者 `[代码]`：`main/sensors/` 下的 IMU / 气压 / 磁力计驱动，以及
`main/cli/console.c` 的 `i2cscan` / `i2c` 命令。

### 1.3 带宽账 `[计算]`

400 kHz 下 1 bit = 2.5 µs，1 字节（8 数据 + 1 ACK）= 22.5 µs。
START/STOP/重复 START 各按 1 bit 计。

| 事务 | 位数 | 耗时 | 频率 | 占用 |
|---|---|---|---|---|
| IMU 读 14 B（`accgyro_mpu_common.c:219` `buf[14]`） | 1+9+9+1+9+126+1 = 156 | 390 µs | 250 Hz | **9.75%** |
| 磁力计读 6 B（周期 `sensor_bus.c:36` = 20 ms） | 1+9+9+1+9+54+1 = 84 | 210 µs | 50 Hz | **1.05%** |
| 气压读 3 B（周期 `sensor_bus.c:35` = 100 ms） | 1+9+9+1+9+27+1 = 57 | 143 µs | 10 Hz | **0.14%** |
| 稳态合计 | | | | **≈ 10.9%** |

气压标定 22 B（`baro_bmp180.c:44-46`）只在初始化时读一次，不计入稳态。

**结论：总线带宽不是瓶颈。** 问题在调度形态与错误处理。

---

## 2. 问题清单

| # | 问题 | 证据 | 影响 | 置信度 |
|---|---|---|---|---|
| 1 | 20 ms 超时大于两个环周期（sensor 4 ms / control 10 ms） | `[代码]` `hal_i2c.c:6`；`fc_main.c:107-108` | 一次总线卡死使 5 个槽全部停 20 ms；`schedulerTick` 按设计跳过槽位，直接丢 2 个控制周期、2 个遥测周期 | 高 |
| 2 | H1 文档称 20 ms "shorter than the attitude deadline"，与事实相反 | `[文档]` `docs/fc/components/h1-hal-i2c.md:64` vs `[代码]` 250 Hz | 契约文档误导后续调参 | 高 |
| 3 | 超时后没有总线恢复：`i2c_master_bus_reset()` 全仓库零调用 | `[代码]` `esp32c6/hal_i2c.c` 全文 | 从设备把 SDA 拉低后，每次事务都烧满超时 → 一次性故障退化为永久性周期卡顿 | 高（失效模式本板 `[未验证]`） |
| 4 | `halI2cSetSpeed()` 忽略 `rm_device` 返回值却无条件置空句柄 | `[代码]` `hal_i2c.c:60-65`；`rm_device` 在总线忙时返回 `ESP_ERR_INVALID_STATE` | 句柄泄漏；若释放时别的上下文仍持有旧指针则 use-after-free | 高 |
| 5 | `getDevice()` 是 check-then-set，无保护 | `[代码]` `hal_i2c.c:13-28` | 两个上下文并发时重复 `add_device`，泄漏一个句柄 | 中（当前单任务不触发） |
| 6 | CLI 的 I2C 命令在 control 槽执行，扫描 112 个地址且每个都用 20 ms 超时 | `[代码]` `console.c:1055-1092`；`hal_i2c.c:75` | 下界 112 × 110 µs ≈ **12.3 ms**（`[计算]`，probe 内部强制 100 kHz）；上界 112 × 20 ms = **2.24 s**；典型值 `[未验证]` | 高（边界值） |
| 7 | 超时值不可配，HAL 无 timeout 参数 | `[代码]` `hw/hal_i2c.h`；`[文档]` `h1-hal-i2c.md:52` | 无法按事务长度收紧，也无法给桥片单独放宽 | 高 |
| 8 | 文档承诺 "Own the bus lock; calls are not re-entrant"，HAL 无锁 | `[文档]` `h1-hal-i2c.md:20` vs `[代码]` | 见 §3 复查：IDF 已在驱动层加锁，实际风险范围比原判断小 | 高 |

---

## 3. 复查：明确排除或降级的说法

本节记录上一轮讨论中出现过、经复查**被推翻或降级**的结论。保留是为了防止后续实施时重复犯错。

| 先前的说法 | 复查结果 | 处理 |
|---|---|---|
| "HAL 没有总线锁，并发事务会打乱总线" | **推翻。** IDF `i2c_master` 在 `s_i2c_synchronous_transaction()` 取 `bus_lock_mux`（`components/esp_driver_i2c/i2c_master.c:1013`），`i2c_master_probe()` 取同一把锁，`i2c_master_bus_add_device()`/`rm_device()` 也取（`i2c_master.c:1123` 附近 / `rm_device` 函数体） | 降级为问题 #4/#5：只剩 `s_dev[]` 竞态与句柄生命周期 |
| "每字节走 I2C 约 200 µs，占 19%" | **计算错误。** 一次寄存器写 = START+addr+W+reg+data+STOP = 29 bit × 2.5 µs = **72.5 µs**；加驱动软件开销后约 75–135 µs（软件开销 `[未验证]`） | 修正为 7.2–13.0%；桥片用 64 B FIFO 批量后 ≈ 2.2% |
| "i2cscan 每个地址约 50 µs" | **无依据。** 且 `i2c_master_probe()` 内部强制把总线切到 100 kHz（`i2c_master.c:1393`），不是 400 kHz | 改为给出下界/上界，典型值转台架测量 |
| "i2cscan 会把总线永久留在 100 kHz" | **推翻。** 每次设备事务都重新应用 `i2c_dev->scl_speed_hz`（`i2c_master.c:703`） | 排除，不是问题 |
| "需要自己写 9 脉冲 bus-clear" | **推翻。** `i2c_master_bus_reset()` → `s_i2c_hw_fsm_reset(..., true)` → `s_i2c_master_clear_bus()`；C6 有 `SOC_I2C_SUPPORT_HW_CLR_BUS=1`、`SOC_I2C_SUPPORT_HW_FSM_RST=1`（`soc_caps.h:252-253`），走硬件清除 | P0 只需一次调用 |
| "从设备复位把 SDA 拉低" | I2C 通用失效模式，IDF 的 clear-bus 注释即以此为前提；**本板未复现** `[未验证]` | 保留为设计依据，同时转台架任务 T-1 |
| "IMU 读 14 B / BMP180 最坏 22 B" | **确认。** `accgyro_mpu_common.c:219`、`baro_bmp180.c:44` | 采用 |
| "consoleProcess 在 control 槽，与其它槽共用任务" | **确认。** `fc_main.c:859` + 注释 `:893-895` | 采用 |
| "晚到任务只跑一次并跳过槽位" | **确认。** `scheduler.c:146-148` | 采用 |

---

## 4. 分阶段实施

每个阶段独立可交付、可回滚。**阶段之间不并行**，且全部在其它 Agent 交付后开始。

### P0 — 缩短超时 + 超时后复位总线

**目标**：把"一次总线故障 = 20 ms 全停"降到"一次故障 ≤ 2 ms 且能自愈"。

**改动**
1. `esp32c6/hal_i2c.c`：`I2C_TIMEOUT_MS` 20 → 2。
   - 依据 `[计算]`：最大稳态事务是 IMU 14 B / 390 µs，初始化期 BMP180 22 B / 570 µs；2 ms 有 3.5× 余量。
2. `halI2cProbe/Write/Read`：把 `== ESP_OK` 的比较改为保留 `esp_err_t`，遇 `ESP_ERR_TIMEOUT` 时调用
   `i2c_master_bus_reset(s_bus)` 并返回 `false`。
   - 该函数不取 `bus_lock_mux`，因此必须在总线空闲、同一任务上下文调用。当前单任务模型满足；
     P1 引入跨上下文调用后需重新评估。

**验收**
- HIL：把 SDA 短接到 GND 后执行 `i2cscan`，不再永久卡死；松开后传感器自动恢复出数。
- `schedulerGetTaskStats()` 的 `overruns` 增量可从 2 周期降到 ≤1。
- 无 `[未验证]` 项进入验收。

**回滚**：常量 + 三处错误分支，`git revert` 单提交即可。

**风险**：个别从设备的 clock stretch 可能超过 2 ms `[未验证]` → 台架任务 T-2。

---

### P1 — 兑现总线锁契约 + 修句柄泄漏

**目标**：让 `h1-hal-i2c.md:20` 的承诺与实现一致；消除 `s_dev[]` 与句柄生命周期的缺陷。

**改动**
1. `halI2cSetSpeed()`：检查 `i2c_master_bus_rm_device()` 返回值；失败时保留 `s_dev[addr]` 并返回 `false`（不改 `s_hz`）。
2. `getDevice()`：check-then-set 用 mutex 或 `taskENTER_CRITICAL` 保护；`add_device` 放在锁外，成功后加锁写入，若已有值则释放自己刚建的那个。
3. 文档：修正 `h1-hal-i2c.md` §4 的 "shorter than the attitude deadline"，写明 2 ms vs 4 ms/10 ms；§3.1 超时值同步改为 2。

**验收**
- T1 mock 新增用例：变速失败路径、并发 `getDevice` 只建一个句柄。
- HIL：`halI2cSetSpeed(100000)` ↔ `400000` 反复 100 次后传感器仍出数，无 heap 单调增长。

**回滚**：单提交，无结构变更。

---

### P2 — CLI I2C 命令移出控制槽

**目标**：消除最坏 2.24 s 的调度阻塞。

**改动**（二选一，实施时按当时结构决定）
- A：把 `cmdI2cScan`/`cmdI2cRead` 的 I2C 部分挂到 `housekeeping`（10 Hz）；或
- B：分片执行——每个 tick 只扫 8 个地址，状态机保存在 CLI 模块内。

**验收**
- `i2cscan` 执行期间采样 `schedulerGetTaskInfo("control").lastIntervalUs`，无 >12 ms 的尖峰。
- 扫描结果与改动前一致（HIL 上 0x68 / 0x77 / 磁力计）。

**回滚**：CLI 内部改动，无对外接口变化。

---

### P3 — （条件性）I2C 转 UART 桥接入

**前置条件**：P0 与 P1 已完成并验收；且确认确实需要第 4 个低速串口。

**设计约束**
- I2C 只用于开机配置桥片。
- 运行时数据走桥片 FIFO + 中断引脚，按 8–16 ms 周期批量搬运；
  **禁止**每字节一次 I2C 事务。
- 桥片驱动必须走 `hw/hal_i2c.h`，不得在 `main/` 引入 `driver/i2c_master.h`。

**验收**
- 9600 / 960 B/s 连续注入 10 分钟：I2C 事务数 ≤ 125/s，总线占用 <3% `[计算]`。
- `control` 槽 `overruns` 不增长；桥片丢字节计数为 0。

**回滚**：桥片为新增模块，移除后不影响现有传感器路径。

---

## 5. 端口扩展方案：决策记录

- **决策日期**：2026-11-08
- **决策**：第 4 个低速串口走 **RMT 软串口**。不引入 I2C 转 UART 桥，不引入 USB HUB。
- **状态**：已决策，未实施。与 P0–P3 一样，等其它 Agent 交付后再动代码。

### 5.1 前置事实

| 事实 | 来源 |
|---|---|
| 硬件 UART 只有 3 个（2 HP + 1 LP），本板三个全部占用 | `[代码]` `SOC_UART_NUM = 3`；`main/targets/FC_C6_GY87.h` |
| C6 无 USB OTG，只有 USB-Serial/JTAG，且已被 console 占用 | `[代码]` 有 `SOC_USB_SERIAL_JTAG_SUPPORTED`、无 `SOC_USB_OTG_SUPPORTED`；`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`、`CONFIG_ESP_CONSOLE_UART_NUM=-1` |
| RMT 共 4 通道：ch0/ch1 只能 TX，ch2/ch3 只能 RX | `[代码]` `components/soc/esp32c6/rmt_periph.c` |
| RMT 每通道 48 symbol（192 B），C6 无 RMT DMA | `[代码]` `SOC_RMT_MEM_WORDS_PER_CHANNEL = 48`；无 `SOC_RMT_SUPPORT_DMA` |
| WS2812 已占 1 个 TX 通道 | `[代码]` `esp32c6/hal_ws2812.c` |
| 本板无空闲排针 | `[代码]` `main/targets/FC_C6_GY87.h` 全部排针已分配；`[文档]` `docs/fc/components/b1-target-binding.md:109-113` |
| 板间互联备忘已判定 USB 不适合做数据面 | `[文档]` `docs/archive/fc/inter-board-link-notes.md` §3（"USB … ms 级 … 高 … 不推荐做数据面"） |

引脚现状：GPIO21/22/23 仅焊盘、无排针；GPIO10/11/12 不在排针上，其中
`b1-target-binding.md` 记为"本板不存在"，而 `docs/archive/esp32c6_fixed_point_fc_feasibility.md:310`
记为 "GPIO12/13 (USB D-/D+)" —— **两处文档冲突，实施前必须查原理图确认，不得据任一方下结论**。

### 5.2 支配关系

| 方案 | 新增 MCU 引脚 | 新增工程成本 | 能买到几个口 | 延迟 | 固件量 |
|---|---|---|---|---|---|
| **RMT 软串口** | 1（全双工 2） | 0 | 1（全双工上限） | µs | ~250 行 |
| I2C 转 UART 桥 | 0 | 1 片 + 晶振 + 连接器 + ESD + 驱动 | 1（双口版 2） | µs | ~200 行 + 驱动 |
| USB HUB + N 颗桥 | 0（C6 无 OTG） | hub + N 颗桥 + VBUS 供电 | N | **ms** | 主机栈 + N 套厂商驱动 |
| 第二块板（S3 ↔ C6） | 0（复用 SPI 5 根） | 1 块板 | 板载全部 | µs（SPI 帧） | 板间协议 |

排序：**RMT 软串口（能用） > 第二块板（要多口/要卸载） > I2C 桥（只剩"0 引脚"一个理由） > USB HUB（语义不符，已否）**。

### 5.3 成本口径的澄清

"加一块桥板 = 加一块扩展板"在 BOM 上不严格：裸 SC16IS750 + 晶振约 ¥10 量级，
第二块 MCU 板要 ¥30 起。真正的等价在**工程成本**——两者都是"多一块板 + 一个连接器 +
一条线 + 一份采购/焊接/测试"。而第二块板买到的是 N 个口加姿态环卸载
（`docs/archive/fc/inter-board-link-notes.md` §1 的角色分配），I2C 桥只买到 1 个口。
因此结论不依赖价格，而依赖**单位工程成本买到的能力**。

### 5.4 RMT 方案的能力上限

| 项 | 上限 | 依据 |
|---|---|---|
| 全双工口 | **1 个**（1 TX + 1 RX） | WS2812 已占 1 个 TX，只剩 1 个 |
| 若释放 LED 带的 TX 通道 | 2 个全双工 | 2 TX + 2 RX |
| 单向 / 半双工 | 1 个（半双工需 TX+RX 同焊盘并屏蔽自收） | 同上 |
| RX 中断频率（9600 8N1） | ≈ 400 次/秒 | 24 symbol ping-pong ≈ 2.4 字节 |
| TX encoder 回调（9600 8N1） | ≈ 200 次/秒 | 48 symbol ≈ 4.8 字节 |
| RX 缓冲深度 | 24 symbol ≈ 2.4 字节/半区 | 48 symbol，无 DMA |

### 5.5 引脚代价（显式记录）

- 全双工 2 引脚；半双工或单向 1 引脚。
- 本板无空闲排针，因此实际代价是三者之一：
  1. 让出一路 PWM（GPIO6/7/9/14/18/19/20）；
  2. 让出状态灯（GPIO15）；
  3. 焊到 GPIO21/22/23 焊盘（无排针，接插件插不进去）。
- 这是"按需使用"的代价，在决策阶段记录，实施时不再重新讨论。

### 5.6 RX 解码的关键约束

RMT RX 记录的是边沿时长，不是位，必须按位周期 104.1667 µs 量化：

- 连续同电平会合成单个 symbol（例如 `0x00` 的起始位 + 8 个 0 = 9 位低电平）。
- 空闲间隔可达几十位。**必须先判 `≥ 9.5 位 → 帧结束/空闲`**，不能直接四舍五入，
  否则空闲会被误算成数据位。
- 发送端波特率偏 2% 时，9 位 → 9.18 位，四舍五入仍安全；这是量化方案的余量来源。

### 5.7 被否方案的理由

| 方案 | 理由 |
|---|---|
| I2C 转 UART（SC16IS750 等） | 单位工程成本买到的能力最少：多一片、一晶振、一连接器、一份驱动，只换 1 个口。比 RMT 简单性差，比第二块板扩展性差。唯一优势是 0 个 MCU 引脚，但该优势只在"一路 PWM 都不能让且不许焊焊盘"时成立，而那种情形下第二块板同样不动 PWM 且更划算 |
| USB HUB + N 颗桥 | C6 无 OTG，物理不可行；即使换 S3，HUB 也不产生 UART，每口仍需桥片，且 ms 级抖动、热插拔与枚举语义与飞控不符；板间互联备忘已独立否掉 USB 做数据面 |
| 第二块板（S3 ↔ C6） | **未被否**。它是"需要多口 + 需要姿态环卸载"时的正解，见 `docs/archive/fc/inter-board-link-notes.md`。当前需求只是 1 个低速口，不触发 |

### 5.8 与 P0–P3 的关系

- 本决策**不改变** P0–P3 的内容：P0/P1 是 I2C 路径自身的缺陷修复，与是否接桥无关。
- 若将来改走第二块板路线，P0/P1 仍然有效（I2C 仍是传感器总线）。
- RMT 软串口的实现**不在本文档 P0–P3 范围内**，需另立计划。

---

## 6. 未决问题（需台架测量）

| ID | 问题 | 影响阶段 | 方法 |
|---|---|---|---|
| T-1 | 本板是否存在"从设备把 SDA 拉低"的可复现失效 | P0 验收 | 读事务中途短接 SDA→GND 再松开，观察是否自愈 |
| T-2 | MPU / BMP180 / QMC 的最坏 clock stretch 时长 | P0 超时取值 | 逻辑分析仪测 SCL 低电平持续时间 |
| T-3 | `i2cscan` 单地址典型耗时（100 kHz 下） | P2 预算 | 逻辑分析仪或 `esp_timer` 插桩 |
| T-4 | 400 kHz 下的实际上升沿（内部上拉 vs 板载 4.7 kΩ） | 全局 | 示波器测 SDA/SCL 上升时间；`h1-hal-i2c.md` §9 问题 1 仍为假设 |
| T-5 | `halI2cRead` 可接受的最大 `len` | P1 | `h1-hal-i2c.md` §9 问题 3 仍为 TBD |

---

## 7. 不做什么

- 不引入 SPI 传感器总线。
- 不改 `scheduler` 的单任务模型（见 `docs/archive/fc/sensor-sampling-loop-decoupling.md` 的既有方向，另立计划）。
- 不新增 MCU / 外设以解决本次问题。
- 不实施 RMT 软串口或任何端口扩展；§5 只记录已定型的选型决策。

---

## 8. 变更记录

| 日期 | 内容 |
|---|---|
| 2026-11-08 | 初版。基于 commit `37cf38f` 与 IDF v5.5.6 的证据核查；记录 §3 的复查结论 |
| 2026-11-08 | §5 改为端口扩展决策记录：RMT 软串口 > 第二块板 > I2C 桥 > USB HUB；记录引脚冲突与 RMT 能力上限 |
