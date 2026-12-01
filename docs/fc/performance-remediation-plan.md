# 性能债整改 — 实施方案 (FC_C6_GY87)

**状态：Phase 0–7 已实施并逐阶段台架测量；Phase 6b–6f 为后续收尾（IBUS 非阻塞/块读、配置绑定、ADC 环形、`looptime`→控制频率）；Phase 8 仅评估、未应用构建开关。** 完整报告见 `evidence/performance/remediation-report-2026-11-27.md`（截至 Phase 7）；后续阶段见 `evidence/performance/phase-results.md`，2026-12-01 的差距复核见 `evidence/performance/gap-check-2026-12-01.md`。
依据 [`performance-audit.md`](performance-audit.md)（2026-11-27，审计基线
`c839d6a`）制订。Phase 0 的证据与结果见
[`evidence/performance/phase0-cpu-blocked-2026-11-27.md`](evidence/performance/phase0-cpu-blocked-2026-11-27.md)
和冻结基线
[`evidence/performance/device-baseline-2026-11-27.md`](evidence/performance/device-baseline-2026-11-27.md)。

- 证据基线：commit `c839d6aaed50c0850d0abe7a14385ac9a01889b5`
- ELF 基线：`build_fc/sensor_converter.elf`（2026-11-23 02:37，689,024 B）
- 工具链：ESP-IDF v5.5.6，RISC-V GCC 14.2.0，应用 `-O2`
- 目标板：ESP32-C6FH4，160 MHz，4 MiB flash，441.5 KiB 可用 SRAM
- 行为基准：iNav 8.0.0 `/home/felix/Downloads/inav`

> 行号会随其它改动漂移。**实施时以符号名为准**，行号只说明"当时的形状"。
> 本文档不把审计中的静态调用点数量当成运行次数；运行次数由 Phase 0 的
> 周期计数器建立（审计 §12）。

---

## 0. 证据分级

| 标记 | 含义 |
|---|---|
| `[ELF]` | 本机对 `build_fc/sensor_converter.elf` 的 `nm`/`objdump` 实测 |
| `[代码]` | 本仓库源码直接读到 |
| `[iNav]` | iNav 8.0.0 源码行为 |
| `[计算]` | 由常量做算术，不是实测 |
| `[目标]` | 本方案设定的验收阈值；未实现前不是事实 |
| `[未验证]` | 需台架/实机测量才能确认；不得据此下结论 |

---

## 1. 已核实基线

以下数字由本狗屎在制定方案时重新测量，与审计逐项吻合：

| 项 | 值 | 来源 |
|---|---|---|
| HEAD | `c839d6a` | `[代码]` git |
| `.flash.text` | 493,442 B | `[ELF]` |
| `.flash.rodata` | 127,428 B | `[ELF]` |
| `.iram0.text` | 59,932 B | `[ELF]` |
| `.dram0.data` | 7,560 B | `[ELF]` |
| `.dram0.bss` | 85,200 B | `[ELF]` |
| `IRAM_ATTR`/`.iram1` 在 `main/ esp32c6/ hw/` 的出现数 | **0** | `[代码]` |
| 热函数地址 | 全部 `0x420...`（flash） | `[ELF]` |
| `__divdi3` 调用点 | 227 | `[ELF]` |
| `__udivdi3` 调用点 | 34 | `[ELF]` |
| `__divsf3` / `__divdf3` | 40 / 15 | `[ELF]` |
| `__mulsf3` / `__muldf3` | 151 / 97 | `[ELF]` |
| `__addsf3` / `__adddf3` / `__subsf3` / `__subdf3` | 135 / 71 / 117 / 78 | `[ELF]` |
| `sqrtf` / `powf` / `sinf` / `cosf` | 8 / 4 / 2 / 3 | `[ELF]` |
| 参数表规模 | 384 项线性扫描，无哈希/排序 | `[代码]` `main/config/param.c` |
| 调度计时 | `lastRunUs = endUs - startUs`，含阻塞等待 | `[代码]` `main/sched/scheduler.c` |
| `check_fixed.sh` | 当前 exit 1 | `[代码]` |

热函数地址实测（`0x420...` = flash）：

```text
controlSlot 0x42008d10   imuSlot 0x420091de   navSlot 0x42009282
radSinCosQ30 0x4200bc8a  attitudeUpdate 0x4200d6d4  mixerApply 0x4200ede6
controlRunAttitudeLoop 0x42010eea  rateDynamicsApply 0x42013484
schedulerTick.part.0 0x42013a0c   sensorBusProcessImu 0x42021808
altEstimatorUpdate 0x4202b924      rcOutputProcess 0x42049176
pidUpdate 0x42053384
```

热候选函数体积（`nm -S`，仅入口函数，不含被调者）：

| 函数 | B | 函数 | B |
|---|---:|---|---:|
| `navUpdate` | 6320 | `controlRunAttitudeLoop` | 4152 |
| `altEstimatorUpdate` | 4048 | `fwPositionUpdate` | 3034 |
| `rcOutputProcess` | 2598 | `navSlot` | 2150 |
| `fwAltitudeUpdate` | 1964 | `logicConditionUpdateTask` | 1662 |
| `rateDynamicsApply` | 1416 | `attitudeUpdate` | 1398 |
| `radSinCosQ30` | 1398 | `controlSlot` | 1152 |
| `controlProcess` | 1064 | `mixerApply` | 884 |
| `mmixApply` | 844 | `pidUpdate` | 762 |
| `schedulerTick.part.0` | 530 | `boardRotationApply` | 504 |
| `q30Normalize` | 504 | `prepareSample` | 466 |
| `radAtan2.part.0` | 436 | `servoFilterApply` | 300 |
| `imuSlot` | 164 | `q15FromRat` | 176 |
| `sensorBusProcessImu` | 36 | `radAtan2` | 34 |

入口函数合计 ≈ **38 KiB**；加上被调用的过滤器/PID/姿态叶子函数，整条链
预计 **60–100 KiB**。`[计算]` 这是预算依据，实施后必须用 `nm` 复核。

---

## 2. 范围与不变量

### 2.1 目标

按审计 §10 的顺序，先消除**结构性**成本，再谈算法：

1. 热调用链进 IRAM、热常量表进 DRAM；
2. 100 Hz 循环中不再出现 `paramGet("...")`；
3. 控制/导航周期路径不再出现 64 位除法与软浮点；
4. 调度任务不再做阻塞等待；
5. 建立 CPU 周期与阻塞时间的分离测量；
6. 重新测量后，才评估算法与构建选项。

### 2.2 不变量（硬约束）

- **行为不变**：所有改动是"等价重写"。除已有的数值容差外，不得放宽任何
  测试容差来迁就实现；容差变化必须单独说明并对照 iNav 语义。
- **分层不变**：`main/` 不得 `#include` 任何 `esp_*`/`driver/`/`freertos/`
  头（`check_fixed.sh` 会拦）。放置宏必须通过 `hw/` 暴露。
- **数据完整**：不得为省时间删减 PID/滤波器状态、跳过采样或改变量纲。
- **单阶段可回滚**：每个 Phase 独立提交、独立可 revert。
- **不混合基线**：Phase 0 钉死被测镜像；不得把 56%/12.6% 历史记录与当前
  80% 混用（审计 §1）。

### 2.3 相对审计顺序的一处调整

审计 §10.1 把结构性改动排在测量之前，但审计 §12.2 与验收门 §11.4 要求
用 `esp_cpu_get_cycle_count()` 给出证据。因此本方案新增 **Phase 0（纯增量
测量设施）** 作为一切改动的 before/after 依据；它是加法性、可单独回滚，
不改变调度行为。

---

## 3. 阶段计划

依赖关系：

```text
Phase 0 ──> Phase 1 ──> Phase 2 ──> Phase 3 ──> Phase 4 ──> Phase 5
                                                         └─> Phase 6 ─> Phase 7 ─> Phase 8
```

Phase 1/2/3/4 对同一编译单元有交叠（如 `fixed.c`、`mixer.c`），因此串行；
Phase 5（sdkconfig）可在 Phase 1 之后独立进行，但为便于定位回归，仍排在
Phase 4 之后。

---

### Phase 0 — 测量设施与基线（先用证据说话）

**目标**：建立"CPU 周期 vs 阻塞时间"的分离测量，并在改任何代码前钉死
被审计镜像的静态与动态基线。

**改动**

1. `hw/platform.h`：新增
   `uint32_t platformCpuCycles(void);`（32 位回绕的原始周期计数）。
2. `esp32c6/platform.c`、`esp32s3/platform.c`：用
   `esp_cpu_get_cycle_count()` 实现；`esp32c6` 与 `esp32s3` 已在平台层，
   合法。
3. 宿主测试后端（`test/spec` 的 platform 桩）：返回单调递增的假计数。
4. `main/sched/scheduler.c`：
   - 在第 0 次注册/启动时读取 CPU 频率，存 `s_cyclesPerUs`（或周期/微秒
     的定点比例）；
   - 每次任务运行，累加 `cpuCycles`，**不在 tick 内做除法**；
   - 只在 `updateLoadWindow()` 窗口边界把 `cpuCycles` 换算成 `cpuUs`；
   - `blockedUs = lastRunUs > cpuUs ? lastRunUs - cpuUs : 0`，单独上报；
   - `loadPermille` 改为基于 `cpuUs`（真实 CPU 负载），`lastRunUs` 保留为
     墙上时间。
5. `schedulerTaskInfo_t` 扩展 `cpuUs`、`blockedUs` 字段；更新 `tasks`
   控制台输出（`main/cli/console.c`）。
6. `docs/fc/evidence/performance/baseline.md`：录制
   - `nm -n` 全量地址、`objdump -d` 软除法/软浮点计数、各 section 尺寸；
   - 启动后 60 s 的 `status`/`tasks` 原始输出（CPU% 与 blocked 分离）；
   - `param.c` 的 `findIndex` 每窗口调用次数（可在 `TEST_MODE` 下加计数钩子）。

**验收**

- `test_scheduler` 新增断言：`cpuUs + blockedUs == lastRunUs`（在取整误差
  内），且 `cpuUs ≤ lastRunUs`。
- 台架：`tasks` 能分别打印 CPU 与 blocked；`status` 的 system load 与
  新 CPU 口径一致或更小，差异有解释。
- 基线记录落盘，后续每个 Phase 与它对比。

**回滚**：测量设施为增量，单提交可 revert；不改控制/导航数值。

**风险**：`esp_timer_get_time()` 与 `mcycle` 频率不同源时需确认换算基准
`[未验证]`。若 `esp_clk_cpu_freq()` 在 DFS 下变化，需在 Phase 0 固定
160 MHz 并记录。

---

### Phase 1 — 热链进 IRAM、热表进 DRAM (P0)

**目标**：把 100/250 Hz 调用链从 `0x420...` flash 移到 `0x408...` IRAM；
把被热代码读取的常量表移到 DRAM。

**改动**

1. **放置宏（分层正确）**：在 `hw/platform.h` 增加
   - `FC_HOT_CODE`：ESP32-C6/S3 → `__attribute__((section(".iram1")))`，
     STM32/宿主 → 空；
   - `FC_HOT_RODATA`：ESP32-C6/S3 → `__attribute__((section(".dram1")))`，
     其它 → 空；
   - `FC_COLD_CODE`：`__attribute__((noinline))`，用于把冷分支钉在 flash。
   - **不要**在 `main/` 直接写 `IRAM_ATTR` 或 `#include "esp_attr.h"`：那会
     触发 `check_fixed.sh` 的平台 include 检查。
2. **给热入口与整条链加 `FC_HOT_CODE`**（按审计 §2.3 的项目映射）：
   - 调度：`schedulerTick`、`selectNextTask`、`schedulerTickCallback`；
   - IMU/姿态：`imuSlot`、`sensorBusProcessImu`、`prepareSample`、
     `boardRotationApply`、`attitudeUpdate`、`q30Normalize`（若 Phase 3 前
     仍在 250 Hz）、`q15FromRat`；
   - 数学：`radSinCosQ30`、`radAtan2`；
   - 控制：`controlSlot`、`controlProcess`、`controlRunAttitudeLoop`、
     `pidUpdate`、`rateDynamicsApply`、`mixerApply`、`mmixApply`、
     `servoFilterApply`、`rcOutputProcess`、`rcOutputSmallAngleState`；
   - 导航：`navSlot`、`navUpdate`、`altEstimatorUpdate`、`fwPositionUpdate`、
     `fwAltitudeUpdate`、`fwThrottleUpdate`、`windEstimatorUpdate`、
     `logicConditionUpdateTask`。
   - 整条链，不只入口：被上述函数在 tick 内直接调用的叶子函数一并标注。
3. **冷分支外置**：对含大块冷逻辑（初始化、CLI、日志格式化、错误恢复）的
   热函数，把冷块抽成 `FC_COLD_CODE` 的 `static` 函数，避免把 flash 读带回
   热路径。
4. **热常量表进 DRAM**：`main/math/fixed.c` 的 `ATAN_Q30[]` 用
   `FC_HOT_RODATA`；其它被热函数读取的常量表（PID/滤波/混控常量）同样处理。
   参数名字符串**不搬**：Phase 2 会把热路径的字符串查找删掉。
5. **链接验证**：ESP-IDF 默认链接脚本已认 `.iram1`（text）与 `.dram1`
   （data），无需自定义脚本；用 `objdump` 验证实际落位。

**验收（对照审计 §11.1）**

- `nm -n` 中 Phase 1 清单的所有函数地址为 `0x408...`，不是 `0x420...`。
- `objdump` 的 `.flash.text` 不含 `controlSlot`、`navSlot`、`imuSlot`、
  `schedulerTick`、`controlProcess`、`rateDynamicsApply`、`mixerApply`、
  `rcOutputProcess`、`attitudeUpdate`、`altEstimatorUpdate`。
- `.iram0.text` 增长量记录在案；`.dram0.bss` 不减少数据区；启动后
  `esp_get_free_heap_size()` 记录，且系统能正常启动、CLI/MSP 可用。
- `ATAN_Q30` 等热表的地址不在 `.flash.rodata`。

**回滚**：宏 + 标注为纯声明，单提交 revert。

**风险**

- **IRAM/DRAM 共享池**：把 60–100 KiB 代码搬进 IRAM 会挤压数据区。若
  `esp_get_free_heap_size()` 明显下降或启动失败，按"先移入口与叶子数学，
  冷分支留 flash"的顺序收缩，并记录预算，不得拆东墙补西墙破坏数据。
- `.dram1` 的初始化语义需核对：`const` 表进 `.dram1` 必须由镜像加载；用
  `objdump -s` 确认内容正确，不能退化成 `NOLOAD` 全零。

---

### Phase 2 — 删除 100 Hz 路径的 `paramGet("...")` (P0)

**目标**：把字符串键线性扫描从控制/导航/RC 周期路径移除，改为
`paramChangeCount()` 驱动的模块缓存。**沿用仓库已有模式**：
`controlRefreshCachedConfig()`、`rcOutputRefreshConfig()`、
`navLandingRampRefresh()`。

**改动（按模块，已核实调用点）**

| 模块 | 现有热调用点 | 处理 |
|---|---|---|
| `main/nav/nav.c` | `navParamOr`/`navParamCm` 遍布 `navUpdate`：`nav_wp_radius`、`nav_fw_wp_turn_smoothing`、`nav_fw_loiter_radius`、`nav_rth_*`、`failsafe_fw_*`、`nav_max_altitude` 等 | 新建 `s_navCfg` + `navRefreshConfig()`，按 change count 刷新 |
| `main/nav/fw_throttle.c` | `nav_fw_pitch2thr_smoothing`、`nav_fw_pitch2thr_threshold`、`nav_fw_pitch2thr`、`nav_min_ground_speed`、`nav_fw_cruise_thr`、`nav_fw_min_thr`、`nav_fw_max_thr`、`nav_fw_allow_manual_thr_increase`、`max_throttle` | 新建 `s_fwThrottleCfg` + 刷新函数 |
| `main/nav/fw_altitude.c` | `nav_fw_auto_climb_rate`、`nav_emerg_landing_speed`、`nav_fw_alt_control_response`、`nav_fw_climb_angle`、`nav_fw_dive_angle`、`nav_fw_control_smoothness` | 新建 `s_fwAltCfg` + 刷新函数 |
| `main/nav/fw_position.c` | `fw_loiter_direction`、`nav_fw_bank_angle`、`nav_fw_control_smoothness`、`nav_use_fw_yaw_control`、`nav_fw_yaw_deadband`、`nav_fw_wp_tracking_max_angle` | 新建 `s_fwPosCfg` + 刷新函数 |
| `main/control/control.c` | `controlInclination()` 的 `max_angle_inclination_{rll,pit}` | 并入 `controlRefreshCachedConfig()` |
| `main/rc/rc_output.c` | `small_angle`、`prearm_timeout` | 并入 `rcOutputRefreshConfig()`；同时缓存 `cos(small_angle)`（Phase 4 用） |
| `main/fc/legacy_config.c` | `getThrottleIdleValue()` 的 `min_command`/`max_throttle` | 按 change count + 电池 profile 缓存 idle |
| `main/fc_main.c` | 落地检测器周边参数 | 先逐点分类：初始化期保留，周期路径缓存 |
| `main/control/level_trim.c`、`pid_autotune.c` | 各自 `paramGet`/`paramOr` | 缓存到模块状态 |

**验收（对照审计 §11.3）**

- `main/control`、`main/nav`、`main/rc`、`main/fc_main` 的 100 Hz 可达路径
  不含 `paramGet("...")`/`paramOr("...")`。
- 运行时证据：在 `TEST_MODE` 下给 `param.c` 的 `findIndex()` 加计数钩子；
  跑 `controlProcess()`/`navUpdate()` 若干 tick、期间不改参数，断言
  `findIndex` 调用数为 **0**。这是可达性证明，不能只靠 grep。
- CLI/MSP 改参数后，下一个 tick 生效（用现有回归/新增用例验证缓存会刷新）。

**回滚**：各模块缓存为内部结构，单模块可独立 revert。

**风险**：缓存失效时遗漏 `paramChangeCount()` 检查会导致"改参数不生效"。
所有刷新函数必须**每 tick 先比对 change count**，且测试覆盖一次在线改参。

---

### Phase 3 — 控制/导航去掉 64 位除法 (P0)

**目标**：控制/导航周期路径不再出现 `__divdi3`/`__udivdi3`；常量除法改
预计算倒数/移位，变量分母改定点倒数或有界 32 位路径。

**改动（已核实具体点）**

| 位置 | 现状 | 方向 |
|---|---|---|
| `main/control/rate_dynamics.c` `rateDynamicsWeightedQ32` | `(value*coef)/RATE_DYNAMICS_PERCENT_SCALE`（500） | 用 Q32 倒数乘 + 舍入；`rateDynamicsKQ32` 按 profile/dt 缓存，不再每轴每 tick 重算 |
| `main/control/pid.c` `pidDtQ16` | `dtUs*Q16/PID_US_PER_S` | 按 dtUs 变化缓存；100 Hz 下 dt 固定 |
| `main/control/mixer.c` | `speed*10*dtUs/1000000`；`/MIXER_FULL_DEFLECTION_US` | 预计算斜率倒数；常量分母改移位/倒数 |
| `main/nav/alt_estimator.c` | `altDivRoundS64` 的 `/den`、`den/2`；常量 `/(Q16_ONE*1000)` | 常量分母预计算；变量分母走倒数 |
| `main/nav/fw_position.c` | `/1000000` | 倒数乘 |
| `main/nav/fw_throttle.c` | `/1e6`、`/Q16_ONE` | 倒数/移位 |
| `main/nav/fw_altitude.c` | `/1e6`、变分母 | 倒数/移位 |
| `main/nav/alt_hold.c` | 常量与变量除法 | 预计算 |
| `main/control/level_trim.c` | `/(Q16_ONE*1e6)` | 预计算 |
| `main/attitude/quat.c` | `/2000000` | 倒数乘 |
| `main/telemetry/crsf_telem.c` | `/10`、`/CRSF_RAD10000_SCALE`、`/100` | 倒数乘 |
| `main/math/fixed.c` `radSinCosQ30` | 多项式系数 `x2/6`…`x8/40320` 仍是 `__divdi3` | 系数改 Q30 倒数乘；**必须**通过 `test_fixed_transcendental` 容差 |

**验收（对照审计 §11.2）**

- 对改动涉及的每个目标文件做 `nm -u`，不得出现 `__divdi3`/`__udivdi3`
  （该文件里仍在冷路径的除外，须逐个列入白名单并说明调用者）。
- `objdump` 对应函数体内无 `__divdi3`/`__udivdi3`。
- 数值门：`test_fixed_transcendental`、`test_fixed_composition`、
  `test_alt_estimator`、PID/mixer/nav 相关宿主测试全过；容差**不得放宽**。
  若 `radSinCosQ30` 倒数乘无法在现有容差内通过，改预计算 LUT 或把该函数
  移出 250 Hz 路径，而不是放大容差。

**回滚**：逐函数提交，可单点 revert。

**风险**：倒数乘的舍入与截断差异；必须用固定随机种子做全范围对照（审计
§12.5），不是只测几个点。

---

### Phase 4 — 100 Hz 软浮点去除 (P0)

**目标**：桥接/RC/逻辑/输入表这些 100 Hz 路径不再调用软浮点或 libm。

**改动**

| 位置 | 现状 | 方向 |
|---|---|---|
| `main/protocol/msp/msp_sensor.c` `mspSensorUpdate` | `float dt`、float PT1 | 改 Q16 PT1；`alpha = dt/(RC+dt)` 与 `dt` 在配置变化时预计算 |
| `main/bridge/msp_to_crsf.c` | `sqrtf(2*dp/rho)` | 定点开方（复用/扩展 `sqrtI64`）；对外 float getter 改为整数 getter，热消费者改用整数，float 边界仅供冷消费者 |
| `main/protocol/msp/msp_sensor.c` `mspSensorCalculateAirspeedCms` | `sqrtf` | 定点开方 |
| `main/rc/rc_output.c` `rcOutputSmallAngleState` | 每 tick `paramGet("small_angle")` + `cosf()` | 缓存的 `cosQ30`（Phase 2 已缓存角度），tick 内只做 Q30 比较 |
| `main/fc/logic_condition_engine.c` | `sin/cos/tan(double)` | 用 `radSinCosQ30`/LUT；保持逻辑条件判定语义不变 |
| `main/fc/input_table.c` | 每帧 `throttleScale * 65536.0f` | 配置变化时转 Q16，帧内整数乘 |
| `main/fc/legacy_config.c` `getThrottleIdleValue` | `(float)(range)/100.0f*idle` | 整数 `range*idle/100` 或倒数乘 |

**验收**

- 上述目标文件 `nm -u` 不含 `__addsf3 __subsf3 __mulsf3 __divsf3
  __adddf3 __subdf3 __muldf3 __divdf3 sqrtf powf sinf cosf`。
- `msp_sensor_tests`、`test_units`、逻辑条件测试、RC 测试全过。
- 空速链路端到端：宿主测试注入已知压差，比较定点结果与 iNav 公式在既有
  容差内；台架用 `tools/msp_probe` 读回核对。

**回滚**：逐模块提交。

**风险**：`msp_to_crsf` 的 float getter 可能被多个消费者使用；改类型前先
用 `trace_path`/grep 找全调用者，避免漏改导致量纲错。

---

### Phase 5 — 关闭未使用的无线/网络栈 (P0)

**目标**：释放被 Wi-Fi/802.15.4/coex/lwIP 占用的 IRAM 与 cache 足迹。

**证据**：`sdkconfig.fc_c6_gy87` 打开 `CONFIG_ESP_COEX_ENABLED`、
`CONFIG_ESP_WIFI_ENABLED`、`CONFIG_IEEE802154_ENABLED`、`CONFIG_LWIP_ENABLE`
及四个 `ESP_WIFI_*_IRAM_OPT`；应用无 `esp_wifi_init()`/`esp_netif_init()`/
802.15.4 初始化 `[代码]`。

**改动**

1. 在 `sdkconfig.fc_c6_gy87` 与 `sdkconfig.defaults` 关闭上述项（S3 变体
   同步评估）。
2. 重建，确认无组件硬依赖（若某 IDF 组件强制 lwIP，记录并只关可关项）。
3. 记录 `.iram0.text`、`.flash.text` 变化与启动后 free heap。

**验收**

- 构建成功；启动到 CLI；UART/MSP/CRSF/IBUS 链路行为不变（宿主测试 + 台架
  冒烟）。
- IRAM/镜像尺寸改善记录在案；若关闭后引入链接缺失，回退到"只关
  `ESP_WIFI_*_IRAM_OPT`"的最小集并记录原因。

**回滚**：sdkconfig 单提交 revert。

**风险**：若未来确要无线功能，需显式预算，而不是让它与飞控代码争 IRAM。
本阶段以当前无初始化调用为依据；若用户声明将来要用，先确认再动。

---

### Phase 6 — 阻塞 I/O 移出调度任务 (P1)

**目标**：调度任务不做长阻塞；`lastRunUs` 里不再混入等待时间。

**改动**

1. **I2C**：现状 `I2C_TIMEOUT_MS = 2`（审计记录的 20→2 已在
   `i2c-scheduling-improvement-plan` P0 落地 `[代码]`）。本阶段做
   测量与收敛：台架测正式事务耗时；控制任务内不重试，超时走既有
   `i2c_master_bus_reset` 路径并按需合并突发读。
2. **IBUS TX**：`esp32c6/hal_uart.c` 当前 `uart_wait_tx_done(...,
   pdMS_TO_TICKS(100))`（审计记为 50 ms，实施时以代码为准 `[代码]`）。
   改为中断/DMA 或独立低优先级发送任务；禁止在 1 kHz 任务里等 TX done。
3. **console / LP UART**：调度器内只入环形缓冲；用 `hw/hal_task.h`
   （`halTaskStart`）起低优先级 drain 任务；去掉 `vTaskDelay(1)` 重试与
   100 ms/20 ms 的阻塞等待。
4. **NVS/flash**：`hal_storage.c`/`hal_boot_record.c` 的 `nvs_commit()`
   移出控制/导航槽（housekeeping 或专用低优先级任务）。
5. **`serialPlatformWrite()`**：忙循环加让出/背压，避免饿死同核任务。

**验收**

- Phase 0 的 `blockedUs` 在 `control`/`nav`/`imu` 三个槽显著下降；具体阈值
  以 Phase 0 基线为准，不预设。
- 台架：SDA 短接后 I2C 自愈（沿用 i2c 计划 T-1）；IBUS 1 kHz 下
  `rx-ibus`/`ibus-master` 的 overrun 不增长；console 大量输出时控制槽
  `blockedUs` 不尖峰。
- NVS 写入期间 `control`/`nav` 的 CPU/blocked 无异常。

**回滚**：逐链路提交；环形缓冲/任务为新增，移除不影响协议层。

**风险**：新增任务改变优先级布局；必须复核 `task-scheduling-remediation.md`
的优先级表与栈预算。

---

### Phase 7 — 定点库内部与其余周期项 (P1)

**目标**：清掉 250 Hz 定点库内部与其余周期项的 64 位除法 / 软浮点。

**改动**

| 位置 | 方向 |
|---|---|
| `main/math/fixed.c` `q30Normalize`（250 Hz，4 次 64 位除） | 用倒数/Newton 或有界 32 位归一化；用随机+边界测试对照参考实现 |
| `main/math/fixed.c` `q15FromRat`（Mahony 250 Hz） | 分母常量时预计算倒数；否则走 32 位路径 |
| `main/math/fixed.c` `radAtan2` + `ATAN_Q30[]` | 若仍在热路径，表随 Phase 1 进 DRAM；迭代次数/精度不变 |
| `esp32c6/hal_pwm.c` `pulseToDuty` | 每定时器预计算 `scale/shift`，热路径乘+移位；替代 `__udivdi3` |
| `main/sensors/barometer.c` `powf` | 气压→高度改整数近似/表；标定 `powf` 移到一次性冷路径 |
| `main/nav/gps_msp.c` `sqrtf` | 定点开方 |
| `main/sensors/battery.c`（3 次 64 位除，50 Hz） | 倒数/移位 |
| `main/rc/failsafe.c` `0xFFFFu / minimum` | `minimum` 变化时预计算倒数 |
| `main/nav/nmea.c` `/100`、`/60` | 倒数/移位 |
| `main/sensors/calibration.c` float/double 矩阵 | 改整数，或移到低优先级任务（`halTaskStart`），确保不占控制槽 |
| `main/control/servo_filter.c` 系数初始化 | init/reconfig 才跑；可保留，但列入冷路径白名单 |
| `main/control/servo_autotrim.c`、`fw_autoland.c`、`fw_launch.c` 变量除法 | 逐点评估；非 100 Hz 的列白名单 |

**验收**

- `servoFilterApply`、`q30Normalize`、`q15FromRat`、`pulseToDuty`、
  `baroCalculateAltitude`、`gps` 解析的热函数在 `objdump` 中无软除法/
  软浮点。
- 定点门：`test_fixed_primitives`、`test_fixed_transcendental`、
  `test_fixed_composition` 全过且容差不放大。
- baro 高度、GPS 速度、电池、failsafe 相关测试通过；台架冒烟不回归。

**回滚**：逐函数提交。

**风险**：`q30Normalize` 是姿态/导航核心，任何精度损失都会传播；必须用
全范围随机 + 边界用例对照，并记录最大误差。

---

### Phase 8 — 重新测量与构建选项 (P2)

**目标**：只在结构性基线测完之后，才评估算法与构建开关。

**改动 / 评估项**

1. 用 Phase 0 设施重新采集每槽 CPU 周期；对照审计 §11.4 的初始目标：
   `control + nav` @100 Hz < 160 MHz 的 25%，`imu` @250 Hz < 20%，并留
   中断/串口余量。`[目标]`
2. 逐项评估（每项单独提交、单独测量，不叠加）：
   - Flash `DIO` → `QIO/QPI`（需确认 C6FH4 封装 flash 支持 `[未验证]`）；
   - LTO；
   - `CONFIG_COMPILER_OPTIMIZATION_ASSERTIONS_*` 生产级别；
   - FreeRTOS tick 1000 Hz → 250 Hz（仅当无 IBUS 任务时）；
   - `-fno-jump-tables` / `-fno-tree-switch-conversion` 的必要性。
3. 仅在测量证明结构已到瓶颈后，才讨论滤波器阶数、控制周期、LUT 等算法项。

**验收**

- 每项改动前后都有 `status`/`tasks`/`nm`/`objdump` 记录。
- 任何开关不得以"看起来更快"为由保留；必须有周期证据。
- `-O2` 保持，除非测量另有结论；不得用 `-O3` 替代放置。

**回滚**：逐项 revert。

---

## 4. 验收门汇总（对照审计 §11）

| 门 | 要求 | 落到本方案 |
|---|---|---|
| §11.1 放置 | 热函数在 `0x408...`；`.flash.text` 无热符号；热 rodata 不在 flash | Phase 1 |
| §11.2 ELF 符号 | 热目标文件 `nm -u` 无 `__divdi3 __udivdi3 __divsf3 __divdf3 __mulsf3 __muldf3 powf sinf cosf sqrtf` | Phase 3/4/7；冷边界须显式白名单 |
| §11.3 参数查找 | 100 Hz 路径无 `paramGet("...")`；经 `paramChangeCount()` 刷新 | Phase 2（含运行时零查找断言） |
| §11.4 计时 | 用 `esp_cpu_get_cycle_count()`/`mcycle`，分别记 CPU 与 blocked | Phase 0 建，Phase 8 复核 |
| §11.5 定点门 | `check_fixed.sh` 修复并扩展；加 ELF 级检查 | Phase 7 + 独立门 |

### 4.1 `check_fixed.sh` 扩展（独立交付）

当前 `check_fixed.sh` exit 1，命中：
`main/nav/gps_msp.c` 的 `sqrtf`、`main/sensors/barometer.c` 的 float/`powf`、
`main/sensors/calibration.c` 的 float/double、
`main/protocol/msp/msp_sensor.c` 在 `units.h` 外定义 pi `[代码]`。

扩展内容：

- 增加对 `main/control`、`main/nav`、`main/attitude`、`main/math`、`main/rc`
  的**目标文件级** `nm -u` 检查（`__divdi3`/`__udivdi3`/`__divsf3`/
  `__divdf3`/`__mulsf3`/`__muldf3`），而不只是源码 float 检查；
- 维护显式冷路径白名单（例如 `servoFilterCoeffsInit`），白名单变更需在
  commit 说明；
- 修复 pi 定义归属与既有 float 命中，或在白名单中给出 iNav 溯源。

---

## 5. 依赖与顺序

| Phase | 依赖 | 可并行 | 关键产物 |
|---|---|---|---|
| 0 | 无 | 否（一切的前提） | `evidence/performance/baseline.md` |
| 1 | 0 | 否 | 地址清单、IRAM/DRAM 预算 |
| 2 | 1 | 否（与 1 同编译单元） | 模块缓存 + 零查找测试 |
| 3 | 2 | 否（与 2 交叠 fixed/mixer/pid） | `objdump` 无 64 位除 |
| 4 | 3 | 否 | `objdump` 无软浮点 |
| 5 | 4 | 可与 6 并行（配置独立） | sdkconfig/尺寸记录 |
| 6 | 5 | 否（调度/任务布局） | blocked 分离证据 |
| 7 | 6 | 否 | 定点库无 64 位除 |
| 8 | 7 | 否 | 最终周期报告 |

---

## 6. 需台架/实机确认的开放项

| ID | 问题 | 影响 | 方法 | 状态 |
|---|---|---|---|---|
| T-1 | 当前 80% 中 CPU/阻塞各占多少 | Phase 6 目标 | Phase 0 周期计数 + `tasks` | 已关闭（Phase 0） |
| T-2 | I2C 正式事务（IMU 14 B 等）实测耗时 | Phase 6 | `esp_timer` 插桩/逻辑分析仪 | 已关闭（≈390 µs/tick，9.1% 阻塞） |
| T-3 | IBUS 1 kHz 下 TX 是否真能 sustain | Phase 6 | 台架 overrun 计数 | 已关闭（6b/6c） |
| T-4 | 热链整体 IRAM 体积与 boot free heap | Phase 1 预算 | `nm` + `esp_get_free_heap_size()` | 已关闭（Phase 1 记录） |
| T-5 | 关闭 Wi-Fi/802.15.4/lwIP 是否引入组件依赖 | Phase 5 | 构建 + 冒烟 | 已关闭（lwIP 被 `esp_http_client` 强制；802.15.4 + Wi-Fi IRAM 已关） |
| T-6 | `.dram1` const 表初始化是否正确 | Phase 1 | `objdump -s` 比对 | 已关闭 |
| T-7 | C6FH4 封装 flash 是否支持 QIO | Phase 8 | datasheet/实测 boot | **仍开放**（未验证，QIO 未应用） |
| T-8 | `esp_clk_cpu_freq` 在运行中是否恒定 | Phase 0 | 固定 160 MHz 并记录 | **仍开放**（DFS 未跑） |

---

## 7. 不做什么

- **不先改算法**：滤波阶数、控制周期、LUT 近似都排在结构性基线测量之后
  （Phase 8）。审计 §10.3 明确此顺序。
- **不引入哈希/排序参数索引**，除非 Phase 2 后仍残留控制循环内的字符串
  查找。审计 §4.3 只把它列为"若非周期性路径仍需查找"的备选；当前路径是
  缓存，不是建索引。
- **不因性能改动 iNav 语义**：不删状态、不跳采样、不改量纲；容差不放大。
- **不动 S3 的运行时结论**：S3 旧结论仍不可信；本方案以 `FC_C6_GY87` 为
  对象，S3 只复用平台层接口。
- **不碰 STM32**：无 target selector，不参与构建。
- **不用 `-O3` 代替放置**（审计 §9）。
- **不做无线功能开发**；Phase 5 只处理"已编译未初始化"的栈，是否未来启用
  由用户决定。

---

## 8. 执行清单（可勾选）

```text
[x] P0-1  hw/platform.h 放置宏 + C6/S3/宿主实现
[x] P0-2  热链 FC_HOT_CODE 标注 + 冷分支外置
[x] P0-3  热 rodata 进 DRAM（ATAN_Q30 等）
[x] P0-4  scheduler CPU cycles / blocked 分离 + tasks 输出
[x] P0-5  基线证据落盘 evidence/performance/baseline.md
[x] P1-1  nav.c 配置缓存 + 零查找断言
[x] P1-2  fw_throttle/fw_altitude/fw_position 配置缓存
[x] P1-3  control/rc_output/legacy_config/fc_main/level_trim/pid_autotune 缓存
[~] P3-1  rate_dynamics/pid/mixer 常量除与 K 缓存（已实施，但通用 div64 助手实测更慢）
[~] P3-2  alt_estimator/fw_*/alt_hold/level_trim/quat/crsf_telem 常量除（同上）
[~] P3-3  radSinCosQ30 系数倒数乘（容差不放大；同上负结果）
[ ] P3R   回退 Phase 3 的通用 div64 助手（实测比 libgcc 慢、+4.7 KB）
[x] P4-1  msp_sensor Q16 PT1 + 定点开方
[x] P4-2  msp_to_crsf / gps_msp 定点开方 + 整数接口
[x] P4-3  rc_output 缓存 cos、logic 用 radSinCosQ30、input_table Q16
[~] P5-1  关闭 802.15.4 + Wi-Fi IRAM 选项（Wi-Fi/coex 为 C6 隐藏默认，lwIP 被 esp_http_client 强制）
[x] P6-1  IBUS TX 非阻塞 + 块读；LP UART 由 LP core drain；console MSP 非阻塞
[x] P6-2  NVS commit 仅在 save/校准路径，不在控制/导航槽
[x] P7-1  q30Normalize / q15FromRat 去 64 位除（q30Normalize hoist）
[x] P7-2  hal_pwm 预计算 scale；barometer 整数化
[~] P7-3  battery/failsafe/nmea 已处理；calibration 仍含 float/double（见 G-1）
[ ] G-1    check_fixed.sh 修复 + ELF 级扩展（当前 exit 1）
[~] P8-1   重测周期 + 逐项构建选项评估（已评估，构建开关均未应用）

图例：[x] 完成；[~] 部分完成/实测负结果；[ ] 未做。
```

---

## 9. 变更记录

| 日期 | 内容 |
|---|---|
| 2026-11-27 | 初版。基于 `performance-audit.md` 与 HEAD `c839d6a`、ELF `build_fc/sensor_converter.elf` 复核；新增 Phase 0 测量设施；按 P0/P1/P2 分阶段给出改动、验收、回滚与风险 |
| 2026-11-27 | Phase 0 已实施、烧录并测量：新增 `platformCpuCycles()` 与调度 CPU/blocked 分离；台架旧 77% 墙钟负载拆为 67% CPU + ~10% 阻塞（几乎全在 `imu`）。证据见 `evidence/performance/`。Phase 1–8 未动 |
| 2026-11-27 | Phase 1–7 逐阶段实施、烧录、测量并记录：system CPU 67%→46%，control 16.5%→9.7%，nav 8.4%→2.7%，imu 18.4%→11.5% CPU（阻塞 9.1% 为 I2C 总线）。Phase 3 为实测负结果（div64 助手慢于 libgcc），Phase 6 为无改动（阻塞为总线时间，IBUS 半双工等待必需），Phase 8 评估未应用。完整报告 `evidence/performance/remediation-report-2026-11-27.md` |
| 2026-11-27 | Phase 6b–6e 收尾：IBUS 去阻塞 TX-done 等待与块读（rx-ibus 10.8→5.8→3.9%）；配置改 typed 绑定（battery 9.4→8.3%）；ADC 1 次转换/拍 + 20 深 raw ring（battery 8.1→1.4%）；system 46→30%。见 `evidence/performance/phase-results.md` |
| 2026-12-01 | Phase 6f：`looptime`→control 任务周期，默认 5000 µs = 200 Hz；唯一界为调度器 1 kHz 结构上限（0 = 无限制）；200 Hz 下 system 39%、control 15.4% |
| 2026-12-01 | 差距复核（`evidence/performance/gap-check-2026-12-01.md`）：G-1 `check_fixed.sh` 仍 exit 1；`selectNextTask` 的 `age` 仍每任务每 tick 做 32 位除法；Phase 3 的 div64 助手未回退；Phase 8 构建开关全部未应用；T-7/T-8 仍开放 |
