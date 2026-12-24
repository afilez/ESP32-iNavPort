# S3 平台与 FPU 数学内核引入方案

状态：**P0.1 已实施（接线 + 构建）；P0.2–P5 未实施**
日期：2026-11-02
范围：在不改变 ESP32-C6 构建输入与运行时行为的前提下，引入 ESP32-S3 平台
与单精度浮点数学内核。
前置分析：`docs/archive/fc/s3-float-kernel-feasibility.md`
实测证据：`docs/fc/evidence/S3/S3-bench-record.md`
前置条件：S3FH4R2 已在台架（4 MB flash / 2 MB PSRAM，240 MHz）；C6 侧
acceptance gate 的结论以 `docs/fc/acceptance.yaml` 为准，本方案不代为宣称通过。

实施说明（2026-11-10）：实际 target 是 `FC_S3_GY87`（`sdkconfig.fc_s3_gy87`），
`TARGET_ESP32S3_BRINGUP` 未创建；P0.1 的接线、构建与烧录已完成，2026-11-19
已在 240 MHz 启动到 CLI；P0.2 的 HAL 自检与 P1 及之后的 float 内核未实施。
构建证据见 `docs/fc/evidence/ESP32S3/bringup/p01-build.md`，烧录/启动证据见
`docs/fc/evidence/ESP32S3/bringup/p02-flash-240.md`。

---

## 0. 目标与非目标

### 0.1 目标

1. **先引入 ESP32-S3 平台支持**（`TARGET_ESP32S3_BRINGUP`）：可构建、可启动、
   console/存储/周期任务可用，不绑定任何板级外设角色。
2. 平台支持通过后，再加 `TARGET_ESP32S3_FC_C6_GY87`，绑定与 `TARGET_FC_C6_GY87`
   同一套外设角色（CRSF、GNSS、MSP 空速、GY-87、PWM、状态灯）。
3. 新增 `main/math_float/`，提供 float 版四元数、Mahony、PID 与滤波原语。
4. S3 的姿态/PID/控制内部改用 float；对外快照、协议、参数、存储格式保持整数。
5. C6 的源码、定点库、构建产物与行为不变。

平台支持与 PCB 支持是两件事：P0.1/P0.2 只要求 S3 平台层可运行，不要求最终
PCB 引脚、不要求外设角色绑定。

### 0.2 非目标

- 不做全系统 float 化。传感器原始样本、协议帧、PWM 脉宽、PG 参数、NVS blob
  继续使用整数（与 `docs/fc/02-coordinate-and-units.md` 一致）。
- 不替换 `main/math/fixed.c`。它仍是共享模块（mixer、nav、config、rc_curves）
  的数学后端。
- 不引入 SPI、DMA、异步 I2C。采样与总线策略维持现状。
- 不启用 PSRAM 作为实时路径内存。
- 不改变 C6 的调度频率与循环结构。
- 不设计 S3 ↔ C6 板间互联协议；相关讨论见 `docs/archive/fc/inter-board-link-notes.md`。

---

## 1. 隔离原则

三条轴各自独立，任何一条轴的改动不得穿透另外两条：

| 轴 | C6 侧 | S3 侧 | 隔离手段 |
|---|---|---|---|
| 平台 | `esp32c6/` | 新增 `esp32s3/` | CMake 按 target 二选一，目录互不引用 |
| 数值 | `main/math/fixed.*` | 新增 `main/math_float/` | 类型与符号前缀不同，不做 typedef 兼容层 |
| 内核 | `attitude/*.c`、`control/pid.c`、`control/control.c` | 新增 `s3/*.c` | 同名 API、不同实现文件，链接期二选一 |

关键约束：**S3 的文件永远不进入 C6 的源文件列表；C6 的文件在 S3 上只保留
共享部分（mixer、sensor、protocol、config），被替换的实现文件不编译。**

---

## 2. 现状基线

### 2.1 平台层

| 文件 | 行数 | S3 可用性 |
|---|---|---|
| `esp32c6/platform.c` | 167 | esp_timer 通用，改任务 pin 即可 |
| `esp32c6/hal_uart.c` | 87 | 通用，需去掉 LP UART 分支 |
| `esp32c6/hal_i2c.c` | 100 | 通用，i2c_master 驱动相同 |
| `esp32c6/hal_pwm.c` | 414 | LEDC/MCPWM 通道表需按 S3 重核 |
| `esp32c6/hal_storage.c` | 119 | NVS 通用 |
| `esp32c6/hal_console.c` | 58 | USB Serial/JTAG 通用 |
| `esp32c6/hal_ws2812.c` | 151 | RMT 通用 |
| `esp32c6/fc_log_port.c` | 8 | 通用 |
| `esp32c6/hal_lp_uart.*` + `lp_core/` | 128 | **不适用**，S3 无 LP UART 外设 |

`hw/` 的 7 个头文件是平台接口，S3 不修改。

### 2.2 数值层

`main/math/fixed.h` 是唯一定点入口，类型 `q15_t/q16_t/q30_t/rad_t` 贯穿
姿态、控制、导航、参数与协议。共享模块对它的依赖无法一次性消除，因此
S3 的策略是**旁路而非替换**：定点库继续存在，只为共享模块服务。

### 2.3 内核层

| 文件 | 对外 API | 内部数值 |
|---|---|---|
| `attitude/attitude.c` | `attitude.h` | Q30 四元数 + `mahony.c` + `gyro_analysis.c` |
| `attitude/quat.c` | `quat.h` | Q30 |
| `attitude/mahony.c` | `mahony.h` | Q30/Q15 |
| `control/pid.c` | `pid.h` | Q16.16 |
| `control/control.c` | `control.h` | Q16.16 + 定点 rc_curves |
| `control/mixer.c` | `mixer.h` | 整数 iNav 单位（±500/±1000） |
| `rc/rc_output.c` | `rc_output.h` | 整数 µs |

`attitude.h` 的快照字段是 `int32_t` 厘度与 `quat_t`；`control.h` 的调试与
PID bank 是 `q16_t`。这两处是**必须保持的整型边界**。

---

## 3. 平台层方案

### 3.1 目录与文件映射

```
esp32s3/
├── platform.c          # 复制 esp32c6/platform.c，任务改为 pinned
├── hal_uart.c          # 复制，删除 LP UART 分支
├── hal_i2c.c           # 复制，引脚来自 target_config.h
├── hal_pwm.c           # 复制，按 S3 的 LEDC/MCPWM 通道重核
├── hal_storage.c       # 原样复制
├── hal_console.c       # 原样复制
├── hal_ws2812.c        # 原样复制
└── fc_log_port.c       # 原样复制
```

不复制 `hal_lp_uart.*` 与 `lp_core/`；`TARGET_LP_UART` 在 S3 目标上恒为 0。

接受约 900 行复制，换来 `esp32c6/` 零改动。`hal_storage.c`、`hal_console.c`、
`hal_ws2812.c`、`fc_log_port.c` 与芯片无关，是未来抽取 `esp32_common/` 的候选，
但**不在本方案范围**，避免同时动 C6 的包含路径。

### 3.2 构建选择

`main/CMakeLists.txt` 增加一个互斥分支，现有分支不改：

```cmake
if(CONFIG_TARGET_ESP32S3_BRINGUP OR CONFIG_TARGET_ESP32S3_FC_C6_GY87)
    file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/esp32s3/*.c")
    set(PLATFORM_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/esp32s3")
elseif(CONFIG_TARGET_FC_C6_GY87)   # 现有 C6 目标
```

`TARGET_ESP32S3_BRINGUP` 不替换任何内核文件，仍编译现有的定点/共享实现；
只有 `TARGET_ESP32S3_FC_C6_GY87` 才应用下面的内核替换。

内核文件同样在 S3 分支内替换：

```cmake
set(CORE_SRCS
    "attitude/quat.c" "attitude/mahony.c" "attitude/attitude.c"
    "control/pid.c" "control/control.c")

if(CONFIG_TARGET_ESP32S3_FC_C6_GY87)
    list(REMOVE_ITEM SRCS ${CORE_SRCS})
    list(APPEND SRCS
        "s3/quat_float.c" "s3/mahony_float.c" "s3/attitude_float.c"
        "s3/pid_float.c" "s3/control_float.c"
        "math_float/fmath.c")
endif()
```

`math/fixed.c`、`math/attitude_math.c`、`control/mixer.c` 在两侧都编译。

### 3.3 TARGET 与 Kconfig

`main/Kconfig.projbuild` 的 choice 增加一项（现有项不动）：

```
config TARGET_ESP32S3_BRINGUP
    bool "ESP32-S3: platform bring-up (console + storage + periodic task)"

config TARGET_ESP32S3_FC_C6_GY87
    bool "ESP32-S3: FC_C6_GY87 (CRSF receiver + GNSS + MSP airspeed + GY-87 IMU)"
```

bringup 目标只定义 `TARGET_ESP32S3`，不定义 `TARGET_FC_C6_GY87` / `TARGET_FC_APP`，
因此不会绑定任何协议或外设角色。

`main/platform_def.h` 增加分支，放在现有 C6 分支之前：

```c
#elif defined(CONFIG_TARGET_ESP32S3_BRINGUP)
#ifndef TARGET_ESP32S3
#define TARGET_ESP32S3
#endif

#elif defined(CONFIG_TARGET_ESP32S3_FC_C6_GY87)
#ifndef TARGET_ESP32S3
#define TARGET_ESP32S3
#endif
#ifndef TARGET_FC_C6_GY87
#define TARGET_FC_C6_GY87
#endif
#ifndef TARGET_FC_APP
#define TARGET_FC_APP
#endif
```

fallback 仍指向 C6，未定义任何 target 时行为不变。

`hw/platform.h`：

```c
#elif defined(TARGET_ESP32S3)
#define PLATFORM_ID "ESP32-S3"
```

`#error` 列表加入 `TARGET_ESP32S3`。

`main/target_config.h` 增加 `CONFIG_TARGET_ESP32S3_FC_C6_GY87` 分支，字段与
`CONFIG_TARGET_FC_C6_GY87` 同构。

### 3.3.1 平台支持的最小改动面

共享层对 C6 的条件依赖只有 5 处；S3 平台支持逐处加分支，C6 分支保持原样：

| 文件 | 现状 | S3 处理 |
|---|---|---|
| `main/main.c:59` | `#if defined(TARGET_ESP32C6)` | 增加 `TARGET_ESP32S3` 分支；bringup 走最小 `app_main` |
| `main/uart/uart_manager.c:20` | `#ifdef TARGET_ESP32C6` | ESP-IDF 实现共用，条件改为 C6 或 S3 |
| `main/cli/console.c:2919` | `#elif defined(TARGET_ESP32C6)` | 复用或加 S3 分支 |
| `main/config/port_config_defaults.h:146` | `#if defined(TARGET_ESP32C6)` | 加 S3 默认端口表 |
| `hw/platform.h:21` | `#ifdef TARGET_ESP32C6` | 加 `TARGET_ESP32S3` |

bringup 的 `app_main` 最小路径：`platformInit` → console → `storageInit`/
`storageLoad` → `platformPeriodicStart(250 Hz)` → 打印计数。不调用
`portConfigResolve`、不初始化 UART/I2C/PWM、不启动协议。验收只看平台层。

### 3.3.2 统一数字侧布局（PCB 阶段，不阻塞 P0.1/P0.2）

面向 PCB 器件面，USB 口在上方，数字侧在左方，针序自上而下。C6 为 10P、
S3 为 9P。两平台都只有 3 个 UART，全部按双工占用 6P；协议不写进布局，任何
端口都可以在运行时绑成接收机、遥测或传感器链。针位分组按
**UART0 → UART1 → I2C → 第三个 UART（LP UART / 第三个 HP UART）→ 高索引 PWM** 排列，便于记忆。

C6 实际绑定：GPIO7 不具备 ADC 能力，因此第 3/4 针（GPIO0/1）用于 ADC1_CH0/CH1，第 9/10 针（GPIO6/7）用于 UART1 TX/RX；GPIO0/1/6/7 同时保留为默认 PWM 候选。S3 保持 UART1=GPIO1/2、GPIO7=高索引 PWM。

I2C 固定占第 5、6P，不再落在第 7、8P：C6 的 LP UART 只能走 GPIO4/GPIO5
（LP IO MUX pad），而 GPIO4/5 正是第 7、8 针，若把 I2C 放在那里，LP UART
就没有合法引脚。交换后 I2C 走 GPIO2/3（普通 GPIO 矩阵脚），第三个 UART 落在
GPIO4/5，两者都能成立。

| 针位 | C6 (10P) | S3 (9P) |
|---|---|---|
| 1 | UART0 TX | UART0 TX |
| 2 | UART0 RX | UART0 RX |
| 3 | ADC1_CH0 | UART1 TX |
| 4 | ADC1_CH1 | UART1 RX |
| 5 | I2C SCL | I2C SCL |
| 6 | I2C SDA | I2C SDA |
| 7 | LP UART RX | 第三个 HP UART TX |
| 8 | LP UART TX | 第三个 HP UART RX |
| 9 | UART1 TX | 高索引 PWM |
| 10 | UART1 RX | —（9P 结束） |

板上 GPIO 是固定的，因此针位到 GPIO 的映射也固定（C6 左列 GPIO0..7，
S3 左列 GPIO1..7）：

| 针位 | C6 GPIO | S3 GPIO |
|---|---|---|
| 1 | 16 | 43 |
| 2 | 17 | 44 |
| 3 | 0 | 1 |
| 4 | 1 | 2 |
| 5 | 2 | 3 |
| 6 | 3 | 4 |
| 7 | 4 | 5 |
| 8 | 5 | 6 |
| 9 | 6 | 7 |
| 10 | 7 | — |

C6 的 GPIO0/1 为 ADC1 输入（同时保留默认 PWM 候选）；GPIO7 不具备 ADC 能力，因此 UART1 使用 GPIO6/7（同时保留默认 PWM 候选，活动时让位）。S3 保持 UART1=GPIO1/2、GPIO7=高索引 PWM。

S3 的 `TX`/`RX` 丝印脚就是 UART0 的 IOMUX 默认焊盘：ESP32-S3 上 U0TXD =
GPIO43、U0RXD = GPIO44
（`components/soc/esp32s3/include/soc/uart_pins.h:23-24`），控制台走 USB
Serial/JTAG，UART0 因此可用于接收机。

S3 右侧排针除 5V/GND/3.3V 外为 GPIO13..8。左侧第 9 针 GPIO7 是高索引 PWM，
右侧 GPIO8..13 提供其余 6 路；当前 7 路输出槽的顺序为：

| 输出槽 | GPIO | 排针位置 |
|---:|---:|---|
| PWM0 / MOTOR | 9 | 右列第 8 针 |
| PWM1 / SERVO | 10 | 右列第 7 针 |
| PWM2 / SERVO | 11 | 右列第 6 针 |
| PWM3 / SERVO | 12 | 右列第 5 针 |
| PWM4 / SERVO | 13 | 右列第 4 针 |
| PWM5 / SERVO | 8 | 右列第 9 针 |
| PWM6 / SERVO | 7 | 左列第 9 针（高索引） |

背面预留焊盘不参与当前绑定：34/33/21/18/17/16/15/14、38/37/36/35、
48/47/46/45/42/41/40/39。GPIO48 是板载 WS2812 DIN；其余包含 JTAG、
strapping 与 PSRAM 相关信号，未核对前不得分配。

能力差异必须写进绑定校验，不能因为“用途等同”就当成同一能力：

| 项 | C6 LP UART | S3 第三个 HP UART |
|---|---|---|
| 类别 | LP 外设，`LP_UART_NUM_0` | HP 外设，第三 HP UART |
| 平台协处理器 | LP core + LP UART | 有 ULP-RISC-V，**无 LP UART** |
| FIFO | 16 B | 128 B |
| 引脚 | 限定 LP IO MUX pad（C6 为 GPIO4/5） | 任意 GPIO 矩阵 |
| 项目虚拟端口 | 2 | 2 |
| 高速协议 | 需实测；不应默认绑 420000 CRSF | 可绑 420000 CRSF |

事实依据：`SOC_UART_HP_NUM` 在 C6 为 2、在 S3 为 3（已用两平台工具链预处理
与 `#error` 探针实机核对）；C6 的 `UART_NUM_2` 枚举不参与编译，LP UART 的
编号是 `LP_UART_NUM_0`（值为 2）。项目把 C6 LP UART 作为虚拟端口 2。

资源规则：

- 第 5、6 针固定 I2C，不随任一 UART 的单/双工状态变化。
- C6 的第 9、10 针（GPIO6/GPIO7）为 UART1 TX/RX 并保留默认 PWM 候选；S3 第 9 针固定为**高编号 PWM 索引**（输出层最后几路），不得占用低编号主输出。
- C6 的第 7、8 针（GPIO4/5）改为 LP UART 双工后，原先占用 GPIO5 的 PWM
  必须重排到其他引脚；不得同时把 GPIO5 配成 LP UART RX 和 PWM。
- `TARGET_LP_UART`：C6 保持 1；S3 为 0（无 LP UART 外设）。
- C6 的 `TARGET_PORT2_ENABLE` 保持 0（C6 没有第三个 HP UART）；虚拟端口 2 由
  LP 驱动路径管理。S3 的 `TARGET_PORT2_ENABLE=1`，虚拟端口 2 绑定第三个 HP UART。
- 运行时绑定的能力校验必须拒绝“把高速协议绑到 C6 LP UART”的组合，除非
  台架实测通过。

`TARGET_MSP_PORT`：C6 仍为 -1（MSP 走虚拟端口 2 / LP UART）；S3 取 2（虚拟端口 2 / 第三个 HP UART）。
这一差异只影响 `target_config.h` 的两个分支，`uart_manager` 与协议层不变。

C6 的 GPIO 映射沿用 `docs/hardware_design.md` 与
`docs/archive/crsf_pwm_target_design.md` §2.2，本方案不重复。S3 的 GPIO 已按本布局
落到 `target_config.h`；右侧 PWM 与背面预留焊盘的边界见本节上表。

### 3.3.3 PWM 引脚预算

右列 10P 去掉三根电源（5V/GND/3.3V）后，固定可作 PWM 的是
**GPIO20 / 19 / 18 / 14 / 9，共 5 个槽**，按低索引主输出使用。左侧 GPIO0/1
同时是 ADC1 输入与默认 PWM 候选，GPIO6/7 同时是 UART1 与默认 PWM 候选；
ADC 或 UART1 活动时对应的 PWM 槽让位。GPIO15（状态 LED）与 GPIO8（WS2812）
不在当前 PWM 候选集中。

**槽池是容量，不是输出数。** 实际驱动的输出数 = 电机混控规则数（`mmix`）+
舵机混控规则数（`smix`），再截断到槽池；混控只用其中一部分时，剩余槽不输出
（保持安全电平）。`rcOutputCount()` 返回的是这个混控结果，不是槽数。

| 条件 | 可用 PWM 槽 | 说明 |
|---|---|---|
| 默认（ADC 与 UART1 均活动） | **5** | 右 5 槽 GPIO20/19/18/14/9；GPIO0/1/6/7 让位 |
| ADC 关闭，UART1 活动 | **7** | + GPIO0/1 |
| UART1 关闭，ADC 活动 | **7** | + GPIO6/7 |
| ADC 与 UART1 均关闭 | **9** | 全部 9 个默认候选槽 |

约束（互斥关系，绑定校验必须拒绝同时占用）：

- LP TX 焊盘作 PWM 要求 LP UART 默认不请求 TX（`TARGET_LP_UART_TX_ENABLE = 0`）；
  `TARGET_LP_UART_TX` 只表达能力，`-1` 仅表示板级无此焊盘或不可配置，不表示该引脚归 PWM。
- GPIO0/1 作 ADC 输入时不再作为 PWM 输出；关闭 ADC 后恢复为 PWM 候选。
- GPIO6/7 作 UART1 时不再作为 PWM 输出；关闭 UART1 后恢复为 PWM 候选。
- 9 个槽是当前候选上限；真正的输出路数始终由混控决定，槽池只回答“最多能接几路”。

代码侧影响：当前 `TARGET_OUTPUT_SLOT_COUNT` 为 9，槽表为
`GPIO20/19/18/14/9/0/1/6/7`（`TARGET_PWM_CHANNEL_MAP` 为
`{1,2,3,4,6,7,8,9,10}`）；ADC 与 UART1 的运行时请求按 `pin_plan` 优先级
让对应槽为 `-1`，关闭后恢复。

另一面 PWM 暂不定义。

### 3.4 sdkconfig

新增 `sdkconfig.s3_fc_gy87`，与 C6 的 `sdkconfig.fc_c6_gy87` 并列：

```
CONFIG_IDF_TARGET="esp32s3"
CONFIG_TARGET_ESP32S3_FC_C6_GY87=y
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
CONFIG_FREERTOS_HZ=1000
CONFIG_ESP_TASK_WDT_TIMEOUT_S=30
CONFIG_FREERTOS_FPU_IN_ISR=n
CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y
CONFIG_ESP_CONSOLE_SECONDARY_NONE=y
# P0 不启用 PSRAM
CONFIG_SPIRAM=n
```

优化级别：P0 使用与 C6 相同的 `CONFIG_COMPILER_OPTIMIZATION_PERF`（`-O2`）；
原计划“P0 用 DEBUG 对拍、P2 再切 PERF”已由 2026-11-18 的全局默认切换提前执行，
后续行为对拍以 `-O2` 为基准。

根 `CMakeLists.txt` 第 3 行 `set(PROJECT_TARGET "esp32c6")` 不是 ESP-IDF 的
标准变量（grep 仅在本项目与 `.work/` 快照中出现，IDF 使用 `IDF_TARGET`）。
方案：保留该行不动，S3 通过 `idf.py set-target esp32s3` 与
`sdkconfig.s3_fc_gy87` 决定目标；若实测发现该变量生效并强制 C6，再单独
提交删除，需附 C6 产物对比。

---

## 4. 浮点数学库

### 4.1 目录

```
main/math_float/
├── fmath.h        # float 常量、clamp、lerp、wrapPi、deg/rad
├── fmath.c
├── quatf.h        # quatf_t，单精度四元数
├── quatf.c
├── pidf.h         # pidfState_t，单精度 PID
├── pidf.c
└── filtf.h/.c     # 一阶低通、抖动门限（供 S3 姿态使用）
```

### 4.2 命名与符号隔离

- 类型：`quatf_t`、`pidfState_t`、`vec3f_t`。
- 函数：`f32Clamp`、`f32WrapPi`、`quatfNormalize`、`quatfIntegrate`、
  `quatfToEuler`、`pidfUpdate`、`filtfLpf`。
- 不使用 `fixed.h` 的任何 typedef，也不提供 `q15_t` 重载；边界转换集中在
  `s3/*.c`，不进入 `math_float/`。
- `math_float/` 不 include `fixed.h`，保证符号图上与定点库无交叉。

### 4.3 数值约束

| 约束 | 做法 |
|---|---|
| 只用单精度 | 常量加 `f`；`sqrtf/sinf/cosf/atan2f`；禁止 `double` |
| 隐式提升 | 对 `math_float/` 与 `s3/` 加 `-Wdouble-promotion`（先警告，不 `-Werror`） |
| 常量后缀 | 对同一组文件加 `-fsingle-precision-constant` |
| 快速数学 | **禁止** `-ffast-math`；PID 限幅与 NaN 判定依赖 IEEE 语义 |
| 动态内存 | 无；状态由调用者持有 |
| ISR | 不使用；见第 6 节 |

### 4.4 精度与单位边界

内部使用 SI：弧度、rad/s、m/s²。边界转换只在三个函数内：

| 边界 | 转换 |
|---|---|
| IMU 样本 → 姿态 | `rawToDps`、`rawToG` 输出 int，乘 `1/16.4f` 等常数转 float |
| 姿态快照 | `quatf_t` → `quat_t`（`lrintf(x * 2^30)`，饱和） |
| 姿态角度 | rad → 厘度：`lrintf(rad * 18000 / PI)`，饱和到 `INT32_MIN/MAX` |
| PID 增益 | `pidBank_t`（Q16）→ float：`p / 65536.0f`，反向同理 |
| PID 输出 | float → 混控整数：`lrintf`，再经现有 `mixer` 的限幅 |

不使用 `printf("%f")`；日志与 MSP 仍按整数输出。

---

## 5. 内核替换边界

### 5.1 文件替换表

| 原文件 | S3 实现 | 说明 |
|---|---|---|
| `attitude/quat.c` | `s3/quat_float.c` | 内部 float 四元数；`quat.h` 仅作类型头保留 |
| `attitude/mahony.c` | `s3/mahony_float.c` | 单精度 Mahony，增益 float |
| `attitude/attitude.c` | `s3/attitude_float.c` | 实现 `attitude.h` 全部 API；发布整型快照 |
| `attitude/gyro_analysis.c` | P0 共用定点；P4 可选 `s3/gyro_analysis_float.c` | M5 预算内，先不动 |
| `control/pid.c` | `s3/pid_float.c` | 内部 float 状态；对外仍经 `control.h` |
| `control/control.c` | `s3/control_float.c` | 实现 `control.h`；内部 float，边界转整型 |
| `control/mixer.c` | **共用** | 输入输出已是整数，无浮点需求 |
| `sensors/*` | **共用** | 原始样本保持整数 |
| `protocol/*`、`config/*`、`storage` | **共用** | 帧与 blob 格式不变 |
| `rc/rc_output.c` | **共用** | PWM 脉宽保持 µs |

`attitude.h`、`control.h`、`pid.h`、`quat.h`、`mixer.h` 不修改。`pid.h` 的
`pidBank_t` 与 `pidState_t` 只作为类型出现在 `control.h` 的签名里；S3 的
`control_float.c` 内部不实例化 `pidState_t`。

### 5.2 数据流（S3）

```
I2C ──> sensor_bus (int16 raw, 共用)
          │
          ├─> attitude_float.c ──> quatf/Mahony (float)
          │        └─> attitudeSnapshot_t (int32 cdeg, quat_t Q30)
          │
          └─> control_float.c ──> pidf (float)
                   │  gains: pidBank_t Q16 -> float
                   │  rc / nav setpoints: int -> float
                   └─> mixer (int iNav units) ──> rc_output (int us)
```

整数只出现在四个地方：传感器样本、快照、混控输入、PWM 输出。浮点不出
`attitude_float.c` / `control_float.c` / `pid_float.c` / `math_float/`。

### 5.3 为什么 mixer 不 float 化

混控是查表式线性组合，单位是 iNav 的 ±500/±1000 整数，输出直接是 µs。
float 化不会提高精度（最终仍 `lrintf` 到 µs），却会把浮点扩散到输出层，
破坏“浮点只在姿态/控制内部”的边界。保持整数。

---

## 6. FPU 运行时

| 项 | 结论 | 落地 |
|---|---|---|
| 任务上下文 | FreeRTOS 保存 FPU 状态，任务内 float 安全 | `esp32s3/platform.c` 的周期任务用 `xTaskCreatePinnedToCore` |
| 核绑定 | 未绑定任务首次用 FPU 会被自动 pin，行为不可控 | 控制任务显式 pin core 0；I2C 任务保持 IDF 默认 |
| ISR | `CONFIG_FREERTOS_FPU_IN_ISR=n`，Level 2+ 永不可 | 保持默认；浮点只在任务上下文 |
| double | 无硬件，走软浮点，慢一个数量级 | `-Wdouble-promotion` + 代码审查 |
| 栈 | FPU 上下文增加保存区 | 周期任务栈维持 8192，记录 `uxTaskGetStackHighWaterMark` |
| 优化 | `-O2` 与 FPU 调度相关 | P0 与 C6 同 `DEBUG` 对拍，P2 后切 `PERF` 重测 |

`main/fc_main.c` 的周期回调运行在 `platformPeriodicStart` 创建的任务里，
不在 ISR，因此姿态/PID 使用 float 合法。任何未来把滤波放进 I2C 完成回调的
改动都会破坏该前提，必须在评审中拦截。

---

## 7. C6 不干扰的证明

### 7.1 改动面

| 文件 | 改动 | 对 C6 的影响 |
|---|---|---|
| `main/CMakeLists.txt` | 新增 `if(CONFIG_TARGET_ESP32S3_FC_C6_GY87)` 分支 | C6 源列表不变 |
| `main/Kconfig.projbuild` | choice 增加一项 | C6 默认项不变 |
| `main/platform_def.h` | 增加一个 `#elif` | C6 宏不变 |
| `main/target_config.h` | 增加一个 `#elif` | C6 分支不变 |
| `hw/platform.h` | 增加 `TARGET_ESP32S3` 分支 | C6 分支不变 |
| 根 `CMakeLists.txt` | 不改 | — |
| `esp32c6/` | 不改 | — |
| `main/math/` | 不改 | — |
| `main/attitude/*.c`、`control/*.c` | 不改 | — |

新增文件全部位于 `esp32s3/`、`main/math_float/`、`main/s3/`，C6 构建不引用。

### 7.2 验证手段

1. **源列表对比**：`idf.py -B build_fc reconfigure` 后导出
   `build_fc/compile_commands.json` 的文件集合，与改动前快照 diff，必须为空。
2. **产物对比**：C6 改动前后各构建一次，比较
   `idf.py size` 的 section 汇总、`nm -S --size-sort` 符号表与 bin 的
   `.text/.rodata/.data/.bss` 校验和；允许的唯一差异是构建时间戳，需用
   `CONFIG_APP_REPRODUCIBLE_BUILD` 或分区偏移比较规避。
3. **主机测试**：现有全部测试目标通过（当前 7 个可执行文件，含
   `ibus_dual_endpoint_tests`）。
4. **行为回归**：SIL/HIL 冻结一组 C6 姿态与 PID 输入，改动前后逐位比较
   快照与混控输出。
5. **符号隔离**：C6 的 map 文件不得出现 `quatf`、`pidf`、`f32` 前缀符号；
   S3 的 map 允许出现 `fixed` 符号（共享模块使用）。

任何一项不通过，回退该提交，不带着差异继续。

---

## 8. 实施阶段

| 阶段 | 内容 | 出口条件 |
|---|---|---|
| P0.1 | S3 平台支持：`esp32s3/` 的 platform/console/storage/fc_log + `FC_S3_GY87` / `sdkconfig.fc_s3_gy87`；共享层 5 处加分支 | 构建通过；已烧录并启动到 CLI（240 MHz）；NVS/外设/台架未验证（当前基准 250 Hz，注册 1 kHz IBUS 任务时为 1 kHz） |
| P0.2 | 外设 HAL：uart/i2c/pwm/ws2812，用开发板默认引脚，loopback/示波器自检 | 各 HAL 自检通过；仍不绑定业务角色 |
| P0.3 | FC_C6_GY87 角色绑定 + 定点内核 | 与 C6 功能一致；快照/输出一致；C6 回归全过 |
| P1 | `math_float/` 原语 + 主机单测 | 与 fixed 对拍，四元数/角度误差在阈值内；无 double 提升警告 |
| P2 | 姿态 float（quatf + Mahony） | SIL 姿态对拍；S3 实测单步耗时；C6 回归全过 |
| P3 | PID/control float | 阶跃响应与 C6 对比；混控输出一致；C6 回归全过 |
| P4 | M5 FFT 可选 float | 2.45x 收益确认；2 kHz 步进预算达标 |
| P5 | 导航 float（按需） | 仅在 P3 后仍有余量时评估 |

P0.1 是硬门槛：平台层未跑通前不引入任何 float 文件，也不做 PCB 引脚绑定。

---

## 9. 验收矩阵

| 编号 | 检查 | 通过条件 |
|---|---|---|
| A1 | C6 源文件集合 | 与基线完全一致 |
| A2 | C6 产物 | section/符号/bin 校验一致 |
| A3 | C6 主机测试 | 全过 |
| A4 | C6 SIL/HIL 数值 | 逐位一致 |
| A5 | 定点库 | `git diff main/math/` 为空 |
| A6 | C6 平台目录 | `git diff esp32c6/` 为空 |
| A7 | S3 构建 | `idf.py -B build_s3 build` 通过，无 `-Werror` 失败 |
| A8 | S3 浮点纪律 | `-Wdouble-promotion` 无输出；`nm` 无 `__adddf3`/`__divdf3` 调用 |
| A9 | S3 任务 | 周期任务 pinned；高水位记录；无 watchdog |
| A10 | S3 功能 | CRSF/GNSS/MSP/GY-87/PWM/存储全通 |
| A11 | S3 性能 | 姿态单步 ≤ 1.5 ms；控制单步 ≤ 2 ms（100 Hz 槽） |
| A12 | 边界完整性 | 快照/混控/PWM 全部整数；协议与 NVS 格式不变 |
| A13 | S3 平台启动 | bringup 构建通过；console 打印；周期计数递增（基准 250 Hz，注册 1 kHz IBUS 任务时为 1 kHz）；NVS 读写成功；无 watchdog |
| A14 | S3 外设 HAL | UART loopback、I2C 扫描、PWM 示波器；不依赖最终 PCB |

---

## 10. 风险与缓解

| 风险 | 后果 | 缓解 |
|---|---|---|
| 隐式 double | 慢一个数量级，实时性崩溃 | `-Wdouble-promotion`、`-fsingle-precision-constant`、审查 `printf` |
| NaN/Inf 传播 | PID 输出失控 | 输入校验、`isfinite` 检查、输出限幅 |
| 任务未 pin | FPU 状态迁移开销或异常 | `xTaskCreatePinnedToCore` |
| PSRAM 变量 | 访问抖动 | P0 关闭 PSRAM；只用内部 SRAM |
| 栈不足 | 崩溃 | 维持 8192，记录高水位 |
| S3 引脚误配 | 外设不工作 | 按 3.3.2 布局落到 `target_config.h`，实施前不预填 |
| 平台层复制漂移 | C6 修复未同步 | 文档记录复制来源；抽取公共层作为独立后续任务 |
| 回归基线漂移 | 无法证明“不干扰” | P0 前冻结 C6 基线产物与 SIL 向量 |

---

## 11. 实施时确认

方案阶段不预设 GPIO 与未分配引脚：

1. S3 的 GPIO 编号：按 3.3.2 布局在 `target_config.h` 落表时确认。
2. 另一面 PWM：未分配，需要时再定义。
3. 控制任务 pin 核；优化级别已于 2026-11-18 切到 `-O2`，P2/P3 只决定是否进一步调整。
4. C6 acceptance gate：以 `docs/fc/acceptance.yaml` 为准。

---

## 12. 附录

### 12.1 新增文件清单

```
esp32s3/platform.c
esp32s3/hal_uart.c
esp32s3/hal_i2c.c
esp32s3/hal_pwm.c
esp32s3/hal_storage.c
esp32s3/hal_console.c
esp32s3/hal_ws2812.c
esp32s3/fc_log_port.c
main/math_float/fmath.h
main/math_float/fmath.c
main/math_float/quatf.h
main/math_float/quatf.c
main/math_float/pidf.h
main/math_float/pidf.c
main/math_float/filtf.h
main/math_float/filtf.c
main/s3/quat_float.c
main/s3/mahony_float.c
main/s3/attitude_float.c
main/s3/pid_float.c
main/s3/control_float.c
sdkconfig.s3_fc_gy87
```

### 12.2 修改文件清单

```
main/CMakeLists.txt        # 新增 S3 分支与内核替换
main/Kconfig.projbuild     # 新增 target 项
main/platform_def.h        # 新增 S3 分支
main/target_config.h       # 新增 S3 绑定
hw/platform.h              # 新增 PLATFORM_ID 分支
```

### 12.3 构建命令

```bash
# C6（保持不变）
. $IDF_PATH/export.sh
idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 build

# S3
. $IDF_PATH/export.sh
idf.py -B build_s3 -D SDKCONFIG=sdkconfig.s3_fc_gy87 set-target esp32s3
idf.py -B build_s3 build
idf.py -B build_s3 -p /dev/ttyACM2 flash
```

### 12.4 相关文档

- `docs/archive/fc/s3-float-kernel-feasibility.md`：性能、精度、硬件约束的实测结论。
- `docs/fc/evidence/S3/S3-bench-record.md`：S3 基准原始数据。
- `docs/fc/02-coordinate-and-units.md`：单位与整型边界。
- `docs/archive/fc/kernel-model.md`：调度槽与循环结构。
- `AGENTS.md`：平台目录与 target 的约束。
- `docs/archive/fc/inter-board-link-notes.md`：S3 ↔ C6 板间互联讨论备忘（未决策）。
