> Historical record. Superseded; not a current source.

# 扩展面规格 — 主机在环（HIL / Host-in-the-Loop）

状态：**规格，未实现**。本文件只定义契约，不修改 `test/sil/`、`main/`
或 `hw/` 下任何源码。
日期：2026-10-29
定位：`docs/fc/kernel-model.md` §5 的 S1（Source）与 §3 的 K7
（"无 HIL 源"）。输出侧见 `docs/fc/output-provider.md`，传感器链路见
`docs/fc/sensor-transport.md`。

现状区分必须说清：

- **SIL（软件在环）已存在**：`test/sil/` 在宿主机上链接生产模块，用假时钟
  和假 I2C 重放场景。它是**测试构建替换平台**，不是固件内的运行时接缝。
- **HIL（主机在环）不存在**：固件没有时间源、传感器喂入、执行器回读或
  故障注入的运行时接口；`main/` 下没有 `hil/` 目录。

本规格只回答：**若要让宿主程序给固件喂时间与传感器、并接管执行器输出，
接缝应该开在哪里、要声明什么能力、用什么命令验收。**

---

## 0. 本树已核实的事实

### 0.1 已有的 SIL 结构

| 事实 | 位置 |
|---|---|
| `sil_core` 是静态库，把生产模块编进宿主测试；`sil_runner` / `sil_self_test` 以 `--whole-archive` 链接它 | `test/CMakeLists.txt:1059`（`add_library(sil_core STATIC`）、`:1126-1128`、`:1130-1141` |
| `sil_core` 的编译定义：`CONFIG_TARGET_FC_C6_GY87=1`、`SIL_HOST`、`FAKE_STORAGE_EXTERNAL_MILLIS`、`SIL_SCENARIO_DIR`、`SIL_REPORT_DIR` | `test/CMakeLists.txt:1117-1123` |
| 假时钟：时间只在 `platformDelayMs()` 里推进，周期回调由同一 tick 派发 | `test/sil/sil_platform.c:1-10,24-35` |
| 替换层：`sil_stubs.c`（平台桩）、`spec/mocks/mock_i2c.c`（寄存器级 I2C 假件） | `test/sil/sil_stubs.c`；`test/CMakeLists.txt:1108-1111` |
| 场景输入是文件 + 固定 2 ms 步进（`imuFile` / `gnssFile` / `rcFile`） | `test/sil/sil.h`；`docs/fc/components/t3-sil-harness.md:19-40` |

### 0.2 固件里的天然注入点

`main/fc_main.c` 的 100 Hz 控制槽 `controlSlot()`（`:487`）已经按顺序完成：

| 步骤 | 位置 |
|---|---|
| `nowUs = platformMicros(); nowMs = nowUs / 1000` | `main/fc_main.c:504-505` |
| `dtUs` 由本次/上次 `nowUs` 求得（首帧取 `1e6 / FC_CONTROL_HZ`） | `main/fc_main.c:506-508` |
| `failsafeUpdate(rc, nowMs, ...)` | `main/fc_main.c:519-520` |
| `rcModesUpdateActivated(rc)` | `main/fc_main.c:524` |
| `logicConditionUpdateTask(nowMs)` | `main/fc_main.c:525` |
| `controlProcess(rc, attitudePtr, &verdict, dtUs)` | `main/fc_main.c:530` |
| `silHostTelemetry(...)`，仅在 `#if defined(SIL_HOST)` 下 | `main/fc_main.c:532-535` |

三档调度频率写死为常量 `FC_SENSOR_HZ 500`、`FC_CONTROL_HZ 100`、
`FC_HOUSEKEEPING_HZ 10`（`main/fc_main.c:77-79`）。因此：

- **时间源**接缝在 `platformMicros()` / `platformMillis()`；
- **传感器喂入**接缝在 500 Hz 槽的 `sensorBusProcess500Hz` 之前，或直接
  替换 `sensorBusGet*()` 的样本来源；
- **执行器回读**接缝在 `rcOutputWriteChannel()` 之后（provider sink，
  见 `docs/fc/output-provider.md`）；
- **故障注入**接缝在 `failsafeUpdate()` 的输入与各源的新鲜度判断。

`main/` 下当前没有 `hil` 目录（`ls main | grep -i hil` 无结果），
上述四点全部是**待开**的接缝。

---

## 1. iNav 溯源

| 本树概念 | iNav 参考（path:line） | 差异 |
|---|---|---|
| HIL 模式位 `SIMULATOR_MODE_HITL` (1 << 4) | `fc/runtime_config.h:24` | 未实现；本树无 `SIMULATOR_MODE_*` 标志 |
| `SIMULATOR_MSP_VERSION 2` | `fc/runtime_config.h:175` | 未实现 |
| `simulatorFlags_t`：`HITL_ENABLE` … `HITL_PITOT_FAILURE` | `fc/runtime_config.h:180-190` | 未实现；本规格的 `faultInjection` 位域承接同一意图 |
| `simulatorData_t`（flags + input[4]） | `fc/runtime_config.h:193-200` | 未实现 |
| `MSP_SIMULATOR` 0x201F 作为宿主↔固件的唯一注入帧 | `msp/msp_protocol_v2_inav.h:59`；`fc/fc_msp.c:3756-3775` | 未实现；本树 `msp_fc.c` 无该命令 |
| 注入请求/回复的字段顺序与尺度（姿态 deci-degree、control ±500、accel 1 g=1000、gyro dps×16） | `fc/fc_msp.c:3812-3900`（请求）、`:3905-3930`（回复） | 未实现；本规格不复制线格式，只定义接缝 |
| HIL 期间抑制执行器写入 | `fc/fc_core.c:955-968` | 本规格对应动作：provider sink 可切换为宿主回读，策略层不写 HAL |
| 模拟器模式下的 ARM/校准状态切换 | `fc/fc_msp.c:3760-3800` | 未实现 |

运行时注记（2026-11-12）：本树现已实现 `MSP_SIMULATOR` 与 `main/fc/hil.*`。
HIL 的 MAG 是 **normalized body-frame** `magNormalizedSample_t`；wire MAG
三元组按整数 `/20` 转换。HIL 绕过校准与 mount：
`sensorBusGetMagNormalized()` 返回注入向量，`sensorBusGetMagRaw()` /
`sensorBusGetMagPhysical()` 返回 false，`MSP_RAW_IMU` 的 MAG 字段为零。

---

## 2. 与当前 `hal_*` 接口的差异

### 2.1 今天存在的

- `hw/platform.h` 提供 `platformMicros()` / `platformMillis()` /
  `platformDelayMs()`；这是唯一的"时间"抽象，没有可替换的实现注册。
- 传感器数据只有一条路：`sensor_bus.c` 探测物理器件 →
  `sensorBusGetImu/Baro/Mag()` 发布。宿主无法喂样本。
- 执行器输出只有一条路：`rc_output.c` → `pwm_output.c` → `halPwmSetPulseUs`。
  宿主无法回读被写入的脉冲（除 `pwmOutputGetPulses()` 的进程内缓存）。
- 故障注入不存在；failsafe 只由 `rc`/IMU/nav 的真实健康度触发。
- 现有的"宿主接管"靠链接期替换整个平台（`sil_stubs.c` +
  `CONFIG_TARGET_FC_C6_GY87` + `SIL_HOST`），只适用于 `test/sil/` 的
  SIL 二进制，进不了生产固件。

### 2.2 缺的

| 缺项 | 后果 |
|---|---|
| 可查询的时间源 | 宿主时钟只能靠重新编译整套桩来接管 |
| 传感器喂入接口 | 无法用录制数据驱动真实固件，只能重放给 SIL |
| 执行器回读 sink | 无法观测固件实际写了什么，只能信 `pwmOutputGetPulses()` |
| 故障注入位域 | 每个故障场景都要专门写一个测试可执行文件 |
| 接缝的能力声明 | 宿主无法知道固件是 500/100/10 Hz 的哪一档、支持哪些注入 |

### 2.3 要加的

1. 新头文件 `hw/hal_time.h`（L1）：`halTimeSetSource(const halTimeSource_t *)`
   与 `halTimeCapabilities()`；默认实现包住 `platformMicros/Millis`，
   行为不变。
2. 新头文件 `main/hil.h`（L3/L4，平台无关）：
   ```c
   typedef struct {
       halTimeKind_t timeSource;         /* PLATFORM / HOST */
       uint16_t      sensorFeedMask;     /* bit0 IMU .. bit3 PITOT */
       actuatorSinkKind_t actuatorSink;  /* PWM_HAL / HOST_CAPTURE / NONE */
       uint32_t      faultInjectionMask; /* 见 §3 */
   } hilCaps_t;
   ```
3. 500 Hz 槽在 `sensorBusProcess500Hz()` 之前调用 `hilFeedDue(nowMs)`；
   仅当 `timeSource == HOST` 时执行，默认不编译进非 HIL 构建。
4. 输出侧复用 `docs/fc/output-provider.md` 的 sink：
   `actuatorSink == HOST_CAPTURE` 时 provider 把 16 路脉冲交给宿主，
   不调用 `halPwmSetPulseUs`。
5. `logicConditionUpdateTask(nowMs)` 与 `controlProcess(..., dtUs)` 保持
   现有签名不变：宿主喂入只改变 `nowMs`/样本来源，不新增参数。

---

## 3. 能力查询字段

`hilCaps_t`；固件在 HIL 帧的握手回复里逐字段报告，未实现的能力必须报
"不支持"而不是静默接受。

| 字段 | 类型 | 允许值 | 说明 |
|---|---|---|---|
| `timeSource` | `halTimeKind_t` | `HAL_TIME_PLATFORM`=0 / `HAL_TIME_HOST`=1 | HOST 时 `nowUs` 只由宿主推进，与 `sil_platform.c` 的假时钟同语义 |
| `sensorFeed` | `uint16_t` 位掩码 | bit0 `IMU`、bit1 `BARO`、bit2 `MAG`、bit3 `PITOT`、bit4 `GNSS`；0 = 不支持喂入 | 位对应的样本必须带有效性判定，缺失样本不得回填 0 |
| `actuatorSink` | `actuatorSinkKind_t` | `ACTUATOR_SINK_PWM_HAL`=0 / `ACTUATOR_SINK_HOST_CAPTURE`=1 / `ACTUATOR_SINK_NONE`=2 | `NONE` 用于纯观测构建；`HOST_CAPTURE` 时不写硬件 |
| `faultInjection` | `uint32_t` 位掩码 | bit0 `IMU_STALE`、bit1 `RC_LOSS`、bit2 `GNSS_LOSS`、bit3 `BARO_FAIL`、bit4 `ESC_TIMEOUT`、bit5 `PITOT_STALE`；0 = 无注入 | 置位后对应源的新鲜度判定立即失败，failsafe 路径与真实故障一致 |

约束：`timeSource = HAL_TIME_HOST` 时必须同时声明 `actuatorSink`；
`sensorFeed = 0` 且 `timeSource = HAL_TIME_HOST` 视为无效配置，握手拒绝。

---

## 4. 验收方法

### 4.1 今天可执行的 SIL 命令

构建（仓库约定命令，`docs/fc/03-interface-and-acceptance.md:427-429`）：

```bash
cmake -S test -B test/build
cmake --build test/build -j
```

列场景：

```bash
./test/build/sil_runner --list
```

期望输出（已实测，13 行、顺序固定、退出码 0）：

```text
manual_no_imu
level_hover
rc_step
imu_tilt
gnss_track
failsafe_drop
baro_step
rth_return
service_fault
threshold_offset
axis_steps
nav_1km
nav_4wp_2km
```

跑一个场景（`sil_runner` 每个进程只跑一个场景，因为生产模块保留静态状态）：

```bash
./test/build/sil_runner manual_no_imu
```

期望首行为 `SCENARIO manual_no_imu PASS`（或 `FAIL`，由该场景的阈值决定；
当前仓库内该场景为 PASS）。注意该命令会重写
`test/sil/reports/manual_no_imu.csv` 与 `.txt`。

SIL 自检：

```bash
./test/build/sil_self_test
```

期望尾部（已实测）：

```text
7 Tests 0 Failures 0 Ignored
OK
```

整套场景脚本：

```bash
./tools/sil_run.sh
```

末尾输出 `SIL: all scenarios matched the expected result` 表示全部通过；
任一场景不符打印 `SIL: N scenario(s) did not match the expected result`
并以非 0 退出。

### 4.2 HIL 契约测试（实现时新增）

测试文件 `test/spec/test_hil.c`，目标 `test_hil`，须全部满足：

1. `hilCaps()` 默认报 `timeSource = HAL_TIME_PLATFORM`、
   `sensorFeed = 0`、`actuatorSink = ACTUATOR_SINK_PWM_HAL`、
   `faultInjection = 0`。
2. 注册宿主时间源后，连续两次 `platformMicros()` 的差恰为宿主推进量；
   `controlProcess` 收到的 `dtUs` 与之相等。
3. `sensorFeed` 置 bit0 时喂入固定 IMU 样本，`sensorBusGetImu()` 回读
   逐字段一致。
4. `actuatorSink = HOST_CAPTURE` 时 `apply()` 收到 16 路脉冲且
   `halPwmSetPulseUs` 调用计数为 0；切回 `PWM_HAL` 后计数恢复。
5. `faultInjection` 置 bit1（`RC_LOSS`）后，下一次控制槽进入 failsafe，
   `final_throttle` 为安全值，且解除注入后不会自动重新 arm。

命令：

```bash
cmake --build test/build --target test_hil
./test/build/test_hil
```

期望尾部（Unity，退出码 0）：

```text
OK
```

### 4.3 不得声称的部分

本树没有任何 HIL 硬件/插件联调记录；`docs/fc/components/h7-inav-hitl.md`
是设计文档，不是实测。上面 4.1 的 SIL 结果不能当作 HIL 已验证。
