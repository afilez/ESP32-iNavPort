> Historical record. Superseded; not a current source.

# S3 浮点数学内核可行性分析

状态：**分析结论，未实施**
日期：2026-10-30
范围：ESP32-S3 上以单精度 float 替代 `main/math/fixed.c` 的可行性。
不改代码；结论基于 `bench/s3_bench/` 实测与 ESP-IDF v5.5.6 源码。
配套证据：`evidence/S3/S3-bench-record.md`
落地方案：`s3-platform-float-kernel-plan.md`（平台引入、浮点库、隔离验收）

---

## 0. 结论

**可行，且性能与精度都优于当前定点实现。**

| 维度 | 结论 |
|---|---|
| 性能 | 浮点 FC 一步 298 cycles（1.25 µs），定点同步骤 2419 cycles（10.1 µs），**快 8.1 倍** |
| FFT | 浮点 64 点 full 33.8 µs，定点 82.7 µs，**快 2.45 倍**；蝶形快 2.56 倍 |
| 精度 | 单精度 24-bit 尾数，相对误差约 6e-8；Q15 约 3e-5，浮点高约 500 倍 |
| 硬件 | S3 FPU 有 mul/add/madd/div/sqrt/recip/rsqrt，**无硬件 double** |
| 上下文 | 任务级 FPU 由 FreeRTOS 保存；**ISR 中默认禁止 float** |
| 前提 | 严格单精度、固定核、不在 ISR 中用 float、避免隐式 double |

推荐边界：**姿态、PID、混控用 float；传感器原始数据、协议、PWM 脉宽、存储保持整数。**
不建议全系统 float 化。

---

## 1. 硬件能力与证据

| 能力 | 值 | 证据 |
|---|---|---|
| 单精度 FPU | 有 | `core-isa.h:130` `XCHAL_HAVE_FP 1` |
| 硬件除法 | 有 | `XCHAL_HAVE_FP_DIV 1`；libgcc `_divsf3.o` 使用 `div0.s`/`divn.s` |
| 硬件开方/倒数/平方根倒数 | 有 | `XCHAL_HAVE_FP_SQRT/RECIP/RSQRT 1` |
| 硬件双精度 | **无** | `XCHAL_HAVE_DFP 0`、`XCHAL_HAVE_DFPU_SINGLE_ONLY 1` |
| 编译器实际生成 | mul/madd 直接硬件；除法调 libgcc `__divsf3`；sqrt/sin/cos/atan2 调 libm | `s3_bench.elf` 反汇编 |

注意：`f32DivVar` 的 17 cycles 是编译器把常量除数优化成乘倒数，**未采信**。真实除法由
`__divsf3` 实现（约 22 条 FPU 指令），从 `f32Normalize`（195 cycles，含 sqrt 94 cycles）
推算约为 50–70 cycles。

---

## 2. 运行时约束（比指令集更重要）

| 约束 | 事实 | 影响 |
|---|---|---|
| 任务级 FPU 上下文 | FreeRTOS 保存/恢复 `CPENABLE` 与 CPSA | 任务中用 float 安全 |
| ISR 中用 float | `CONFIG_FREERTOS_FPU_IN_ISR` 默认 **n** | Level 1 ISR 也不能用，除非显式开启；Level 2+ 永远不行 |
| 未绑定任务使用 FPU | 自动 pin 到当前核（`portasm.S:747-756`） | 使用 FPU 的任务应显式 `xTaskCreatePinnedToCore`，不要让调度器替你决定 |
| double | 软浮点（`__adddf3`/`__divdf3`），慢一个数量级 | 所有常量加 `f` 后缀，开启 `-Wdouble-promotion` |

当前架构的姿态、PID、混控都在任务上下文，I2C/UART 回调只做搬运，因此 ISR 约束不冲突。
未来若把滤波或姿态放进 I2C 完成回调，才会触发该限制。

---

## 3. 性能

### 3.1 原语（S3，239 MHz）

| 操作 | cycles | ns |
|---|---|---|
| f32Mul | 17 | 71 |
| f32Mac | 41 | 171 |
| f32Sqrt | 94 | 393 |
| f32Normalize | 195 | 815 |
| f32Atan2 | 352 | 1472 |
| f32SinCos | 364 | 1523 |
| **fcFloatStep** | **298** | **1246** |
| **fcFixedStep** | **2419** | **10121** |

`fcFloatStep` 与 `fcFixedStep` 做同样的算术：四元数积分、归一化、三轴 rate PID、九路混控。
浮点快 8.1 倍。

### 3.2 环频率预算

以 298 cycles/步、239 MHz 计：

| 环频率 | 周期 | FC 一步占用 |
|---|---|---|
| 1 kHz | 1000 µs | 0.125% |
| 2 kHz | 500 µs | 0.25% |
| 4 kHz | 250 µs | 0.50% |
| 8 kHz | 125 µs | 1.0% |

计算完全不是瓶颈。真正的上限仍是 MPU6050 的 I2C 400 kHz（14 B ≈ 390 µs），
即采样 1–1.5 kHz；环频率再高只是零阶保持。

### 3.3 FFT

M5 的 64 点实数 FFT 两侧都按同一流程测：Hanning 窗口与奇偶打包、32 点复数
radix-2 蝶形（5 级）、位反转、实数 split、幅度。

| 变体 | cycles | 时间 |
|---|---|---|
| fftQ15Butter | 8614 | 36.0 µs |
| fftQ15Full | 19 777 | 82.7 µs |
| fftF32Butter | 3371 | 14.1 µs |
| fftF32Full | 8083 | 33.8 µs |

浮点 full 快 **2.45 倍**，蝶形快 **2.56 倍**。差距远小于 FC 步骤的 8.1 倍，
因为 FFT 是乘加密集型，Q15 在这里本来就不慢。每级蝶形：定点 7.2 µs，浮点 2.8 µs。

非蝶形部分（窗口、位反转、split、幅度）：定点 46.7 µs，浮点 19.7 µs。
最大单项是 `fftQ15Magnitude` 的软件 `sqrtI64`（32 次）；浮点版用 FPU `sqrtf`。
按 M5 的 2 kHz 步进，定点最重一级仍在 20 µs 预算内，但幅度步是 S3 定点路径的风险点。

### 3.4 双核

同构 MAC 负载的实测加速为 1.36–1.44x，不是 2x（共享 SRAM 与取指争用）。
但 FC 浮点负载只有 1.25 µs/步，单核已足够；双核的价值是隔离：

- core 0：I2C 采样（阻塞等待）+ 姿态（约 250 cycles）
- core 1：PID + 混控 + 输出（约 50 cycles）
- 跨核共享内存 ping-pong 265 ns/往返；姿态快照应继续用 seqlock。

---

## 4. 精度

| 格式 | 尾数 | 相对误差 | 备注 |
|---|---|---|---|
| Q15 | 15 bit | ~3e-5 | 当前姿态/混控 |
| Q16.16 | 16 bit | ~1.5e-5 | 当前角度/位置 |
| Q1.30 | 30 bit | ~9e-10 | 当前四元数 |
| **float** | 24 bit | ~6e-8 | 单精度 |

浮点相对 Q15/Q16 提升 2–3 个数量级，相对 Q30 略低但足够。
四元数归一化、Mahony 积分、PID 微分在 float 下不会出现定点饱和/截断问题。
需要注意的只有两处：

1. **加速度计重力抵消**：`az - 1g` 在 float 下仍有 6e-8 相对误差，远好于 Q15 的 3e-5。
2. **积分长期漂移**：float 的累积误差低于 Q30 之外的所有定点格式；与 Q30 相比，
   四元数归一化每步都会重置模长，实际漂移由传感器零偏决定，不由格式决定。

---

## 5. 内存与代码体积

| 项 | 变化 |
|---|---|
| 姿态状态 | 4 × 4 B = 16 B（原 Q30 四元数同为 16 B） |
| PID 状态 | 3 轴 × 3 项 × 4 B ≈ 36 B |
| 混控输出 | 9 × 4 B = 36 B |
| Q15 数组改 float | 2 B → 4 B，翻倍；仅通道/混控表等小数组受影响 |
| libm（sqrtf/sinf/cosf/atan2f） | 增加数百 B 到数 KB flash |
| 禁止 `printf("%f")` 热路径 | 会拉入大量格式化代码 |

S3 app 分区 1 MB，当前基准镜像 80 KB text；即使加入 libm 与浮点内核，余量充足。

---

## 6. 迁移边界

| 层 | 建议格式 | 理由 |
|---|---|---|
| 传感器原始数据（I2C 14 B） | 整数 | 字节级确定性，驱动边界只做一次比例换算 |
| 姿态（四元数、Mahony） | **float** | 归一化/三角运算密集，float 快 4–11 倍 |
| PID（角度环、角速率环） | **float** | 微分/积分精度，避免 Q15 饱和 |
| 混控（9 路舵机/电机） | **float** 或 Q15 | 计算量小；float 便于与 iNav 对照 |
| 导航（位置、高度） | float | 低频，精度优先 |
| 协议（MSP/CRSF/IBUS） | 整数 | 线格式固定 |
| PWM 脉宽 | 整数 us | 输出语义就是整数微秒 |
| 参数存储 | float 或定点 | 存储格式需一次迁移，不能混用 |

关键：**转换只发生在边界**（传感器采样后一次、PWM 输出前一次），不在热路径反复转换。

---

## 7. 风险与验证项

| # | 风险 | 处置 |
|---|---|---|
| 1 | 隐式 double 提升（常量无 `f` 后缀） | 编译加 `-Wdouble-promotion`，CI 视为错误 |
| 2 | ISR 中使用 float | 保持姿态/PID 在任务上下文；若必须，开启 `CONFIG_FREERTOS_FPU_IN_ISR` 且只限 Level 1 |
| 3 | FPU 任务被自动 pin | 显式 `xTaskCreatePinnedToCore` 固定 sensor/control 任务 |
| 4 | libm 的 WCET 不确定 | 基准三轮稳定（352/364 cycles），可接受；避免在 deadline 边缘调用 |
| 5 | 浮点与定点混合的舍入不一致 | SIL 用同一组输入对比两种内核输出，设定误差门限 |
| 6 | `radAtan2` 在 S3 定点上反而慢 | 若保留定点回退，避免用 S3 定点跑 atan2；浮点 352 cycles 明显更优 |

---

## 8. 建议的落地顺序

1. 在 S3 上建立 float 版姿态/PID/混控模块，与 `fixed.c` 并存，用 SIL 同输入对比。
2. 编译期强制单精度：`-Wdouble-promotion -Werror=double-promotion`。
3. 任务固定核：sensor → core 0，control → core 1。
4. 先跑 1 kHz 环 + 1 kHz 采样（I2C 约 60–70% 含开销），再评估 1.5 kHz。
5. 保留 `fixed.c` 作为参考实现与回退路径，直到 float 版通过同一套验收。

结论：**S3 的浮点内核在性能、精度、内存上都没有阻碍；真正的约束是 I2C 总线与
ISR/核绑定这些运行时规则，而不是 FPU 本身。**
