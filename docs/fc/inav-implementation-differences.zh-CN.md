# 与 iNav 的实现差异

状态：面向使用者的中文实现差异说明，更新于 2026-12-29。

基准：`tools/reference/inav`（iNav 8.0.0，`CMakeLists.txt` 中 `project(INAV VERSION 8.0.0)`）。该参考树带有本地 fork 扩展（特别是多接收机实例），因此本文在相关处区分“上游 iNav 8.0.0 标准行为”与“本地 fork/项目扩展”。

本文是**实现差异说明**，不是“iNav 等价证明”或飞行放行文件。逐项业务逻辑历史审计与缺口清单见 `docs/fc/inav-8.0-business-logic-differences.md`（2026-11-19 历史快照，当前以组件契约/代码为准）；硬件替代与等价性测试见 `docs/fc/port-deviations.md`；UART 半双工模型见 `docs/fc/uart-half-duplex-design.md`。

## 0. 快速结论

| 主题 | iNav 8.0.0 / 参考实现 | 本项目实现 | 性质 |
|---|---|---|---|
| 多接收机实例 | 上游标准为单 RX 实例；本地 fork 增加双实例热备 | 三个 TARGET 均支持最多 2 个串口 RX 实例；按虚拟端口号显式绑定 | 移植本地 fork 扩展 + 项目自有绑定规则 |
| 未解锁舵机混控对油门的覆盖 | 陀螺使能构建中，`INPUT_RC_THROTTLE` 与 `INPUT_STABILIZED_THROTTLE` 都被替换为 `mincommand` | 仅 `INPUT_STABILIZED_THROTTLE` 被替换；`INPUT_RC_THROTTLE` 保持正常混控值 | 有意偏离 (`DEVIATION`) |
| 混控器容量与输入模型 | 18 舵机 / 36 规则槽 / 输入源到 59 | 16 舵机 / 32 规则槽 / 输入源到 38；电机混控表独立 | 子集/重塑 (`reshape`) |
| 数值内核 | 控制/姿态/导航主要使用 float，陀螺分析使用 CMSIS-DSP float | C6 用 Q15/Q16/Q30 定点；S3 当前共享栈也遵守整数边界 | 硬件约束 + 可移植性契约 |
| UART 半双工 | STM32 上可使用原生 UART 单线/RX 半双工能力 | ESP32-C6/S3 使用普通双工 UART + 软件半双工时序 + 外部开漏/二极管合路电路 | 硬件实现差异 |
| 物理输出/端口模型 | STM32 timerHardware / PWM 映射 | 虚拟 UART 端口、候选 S 输出模型、启动快照冻结映射、12 路硬件 PWM 上限 | 项目扩展/平台差异 |

---

## 1. 固件功能差异

### 1.1 多接收机实例（双 RX 热备）

**基准与来源**

- 上游 iNav 8.0.0 标准是单接收机配置模型；本地参考树 `feature/rx-runtime-data-unified` 分支增加了多 RX 扩展（`USE_MULTI_RX`、`MAX_RC_COUNT 2`、`receiver2_type`、`serialrx_provider_rx2`、`failsafe_channel_rx2` 等）。`docs/fc/inav-cli-compat.md` 明确把这些设置标为 “r73 fork extension, not iNav 8.0.0”。
- 本项目移植了这套热备语义，但把实例到 UART 的绑定改为**显式**规则，并做成编译期 TARGET 能力：`TARGET_MAX_RC_COUNT`（当前三个 TARGET 均为 2）。

**项目行为**

- 最多运行 2 个接收机实例，允许两个实例使用相同协议。
- `rxApplyConfig()` 从解析后的 `portConfig_t` 收集所有 `PORT_FUNCTION_SERIAL_RX` 端口，按虚拟端口号升序分配：
  - 实例 0：编号最小的 RX 端口；
  - 实例 1：下一个 RX 端口。
- 没有 `serialrx_uart_rx2` 设置，也不扫描“第一个空闲端口”；`serialRxUart` 只是兼容性提示，不决定正常的多实例绑定。只有解析后的 port config 中没有任何 `FUNCTION_RX_SERIAL` 端口时，`collectRxPorts()` 才回退用 `serialRxUart` 作为旧的单实例兼容路径。
- 主实例使用 `receiver_type` + `serialrx_provider`；备实例使用 `receiver2_type` + `serialrx_provider_rx2`。`receiver2_type != 0` 且存在第二个 RX 端口时启用备实例；否则保持单 RX 行为。
- 每个实例拥有独立的 `rxRuntimeConfig_t`、`multi_rx_data_t` 和协议静态状态；**CRSF、SBUS 和 IBUS 都可以两实例独立解码**。IBUS 路径在 `main/rx/rx_ibus.c` 中按 `RX_INSTANCE_MAX` 保存独立的 `ibusSlaveState_t`；旧的上下文无关兼容 API 仍通过默认上下文和 `TARGET_IBUS_SLAVE_PORT` 服务桥接层/旧测试，不代表 RX 实例共享解码状态。
- 选择优先级：实例 0 有效时始终优先；实例 1 只有在当前选中实例静默超过 200 ms（`RX_ANTI_FLAP_MS`）后才可接管；高优先级恢复时立即切回，不关闭或重新初始化另一个端口。
- 每个实例有独立的 failsafe 通道窗口：`failsafe_channel` / `failsafe_min` / `failsafe_max`（主实例）与 `_rx2` 参数（备实例）。选中通道值位于 `[min, max]` 内部时该实例不参与选择；默认 `0/0/0` 时窗口不生效。
- 所有实例均无效或全部过期时，发布的通道快照为 `valid == false`，输出层进入全局 failsafe。

**限制与未验证项**

- `receiver_type` 只有 `SERIAL` 打开串口接收机；`NONE`、`MSP`、`SIM` 不打开串口后端。`receiver2_type` 的 MSP/SIM 值也没有独立后端，非零值按项目约定启用串口备实例。
- `docs/fc/components/rx-abstraction.md` 中关于“iBUS 只能共享单解码器”的旧限制说明已被当前 `main/rx/rx_ibus.c` 的按实例状态实现取代；硬件/HIL 验证仍以实际记录为准。
- JETIEXBUS 仅允许 primary 实例；`serialrx_provider_rx2=JETIEXBUS` 会走备用实例无效路径、记录错误并保持单 RX。
- 主机测试覆盖双 CRSF/双 SBUS 的绑定、接管、反跳和返回，以及双 IBUS 实例保持独立通道（`test/spec/test_rx_ibus.c` 的 `test_two_ibus_instances_keep_independent_channels`）；没有完整的 HIL/示波器双接收机验证，不能把“主机测试通过”当成双接收机硬件兼容性证明。

相关源码与契约：`main/rx/rx.c`、`main/rx/rx.h`、`main/rx/rx_crsf.c`、`main/rx/rx_sbus.c`、`main/rx/rx_ibus.c`、`main/protocol/ibus/ibus_slave.c`、`docs/fc/components/rx-abstraction.md`、`docs/fc/inav-cli-compat.md` §3.2。

### 1.2 未解锁时舵机混控对油门通道的覆盖差异

这是本项目相对 iNav 8.0 的一个**有意行为偏离**，也是“舵机混控规则不覆盖油门通道”所指的差异。

| 混控输入来源 | iNav 8.0（陀螺使能构建） | 本项目 |
|---|---|---|
| `INPUT_STABILIZED_THROTTLE`（闭环/稳定化油门） | 未解锁时，引用该输入的输出全部替换为 `motorConfig()->mincommand` | 相同：所有 TARGET 均替换为 `mincommand` |
| `INPUT_RC_THROTTLE`（遥控直通油门） | 未解锁时，引用该输入的输出同样替换为 `mincommand` | **不覆盖**：保持正常混控和缩放后的值，所有 TARGET 一致 |
| 其他输入（滚转/俯仰/偏航等） | 正常混控；未解锁的普通舵机输出在空混控时回中/中性 | 相同 |

- iNav 基准位于 `src/main/flight/servos.c:464-475`；本项目在 `main/control/mixer.c` 的 `mixerApply()` 未解锁分支中只匹配 `INPUT_STABILIZED_THROTTLE`。
- 对应契约与测试：`docs/fc/components/o2-mixer.md`、`docs/fc/components/o3-output-layer.md`、`test/spec/test_mixer.c` 中的 `test_disarmed_rc_throttle_uses_rc_value`、`test/spec/test_output_model_nogyro.c` 中的 `test_disarmed_rc_throttle_mixes_and_stabilized_uses_mincommand`。
- 需要准确理解其含义：**不是禁止把油门作为舵机混控目标，也不是从混控表删除油门通道**；区别只在“未解锁时是否把该目标输出强制改写为 `mincommand`”。当前效果是：
  - 直接引用 `INPUT_RC_THROTTLE` 的舵机/输出，在未解锁时仍跟随遥控油门摇杆变化；
  - 引用 `INPUT_STABILIZED_THROTTLE` 的输出，在未解锁时回落 `mincommand`；
  - 该差异对所有 TARGET 生效，不随 `TARGET_SENSOR_SUPPORT` / `DISABLE_GYRO` 改变。

### 1.3 混控器规模、规则模型与输出模型

| 项目 | iNav 8.0 | 本项目 |
|---|---|---|
| 最大逻辑舵机输出 | 18 (`MAX_SUPPORTED_SERVOS`) | 16 (`MAX_SUPPORTED_SERVOS`) |
| 舵机混控规则槽 | 36 (`2 × 18`) | 32 (`2 × 16`) |
| `inputSource_e` 范围 | 到 `INPUT_RC_CH34`（59），含更多通道/云台等输入 | 到 `INPUT_MIXER_TRANSITION`（38），`INPUT_GIMBAL_*` 与 `INPUT_MIXER_TRANSITION` 当前为 0 |
| 电机混控表存放 | 位于 `mixerProfile_t` 内 | 独立的 `motorProfile`；`mixerProfile_t` 只保存舵机规则与 `mixer_config` |
| 混控数值 | float / iNav 单位 | `main/control/mixer.c` 使用整数/Q16.16；`mmix` 系数以千分之一整数输入（`1000 = 1.0`），不是 iNav 的 float 解析 |
| 默认混控表 | 空表（`Reset_servoMixers()`） | 同样为空表；现场必须通过 `smix`、MSP 或配置导入建立规则 |

**输出映射与候选模型**

- iNav 使用目标固定的 `timerHardware` / `pwm_mapping`，并在启动时把 timer 通道映射到 motor/servo。本项目使用 **候选 S 输出模型**：TARGET 声明候选 S 槽、复用能力与虚拟 timer 分组，启动时根据 active config 解析占用与分配。
- C6 的硬件 PWM 活跃上限为 12 路（LEDC + MCPWM 约束，`OUTPUT_CANDIDATE_MAX_ACTIVE == 12`）：
  - `FC_C6_GY87`：候选 S1..S12（GPIO20,19,18,14,9,0,1,8,4,5,6,7）；GPIO2/3（I2C）与 GPIO15（状态 LED）静态排除，GPIO16/17（逻辑 UART1）不在候选池。
  - `FC_C6_NOGYRO`：候选 S1..S14（额外包含 GPIO2/3），但活跃硬件 PWM 上限仍为 12；无 I2C。
  - `FC_S3_GY87`：7 个候选/输出槽（GPIO9,10,11,12,13,8,7）。
- 映射属于**启动快照**：armed 时映射相关写入被拒绝，disarmed 时写入只改 config view，重启后生效；运行期间不重新映射或重新初始化 PWM。这与 iNav 原先按目标表初始化、但本项目新增的运行时特性/串口/ADC/LED 重配边界有关。
- 输出协议目前只有标准 PWM；DShot/OneShot/MultiShot 不在本项目范围内（`surface-matrix.md` 的 deliberately absent 项）。SBUS 输出是项目支持的串行输出路径，见 §2.3。

S 端口复用示意图：

- [FC_C6_GY87 S 端口与复用功能标注图](../images/C6-SuperMini-FC_C6_GY87.png)
- [FC_C6_NOGYRO S 端口与复用功能标注图](../images/C6-SuperMini-FC_C6_NOGYRO.png)

相关契约：`docs/fc/components/o2-mixer.md`、`docs/fc/candidate-output-model-design.md`、`main/targets/FC_C6_NOGYRO.h`（`docs/fc/fc-c6-nogyro-design.md` 为已废弃的历史方案记录）。

### 1.4 飞控子集、控制/导航与传感器差异

本项目是**固定翼 iNav 子集**，不是 iNav 全功能等价实现；以下差异直接影响行为，不应只看配置名相同就认为等价：

- **机型范围**：当前实现以固定翼（airplane）为主，没有 iNav 的 multicopter、rover/boat、helicopter 完整路径。
- **估计器**：没有 iNav 的完整 IMU+baro+GNSS 融合 INS/GNSS 估计器；高度/速度/位置使用项目自己的 baro/GNSS 子集（例如垂直速度采用气压高度差分滤波，而不是融合后的 `getEstimatedActualVelocity(Z)`）；详见 `docs/fc/port-deviations.md` P6/P8/P10/P11 与 `docs/fc/inav-8.0-business-logic-differences.md` BL-12。
- **控制与导航数值**：PIFF 速率/角度环、导航、启动、自动着陆、PID 自整定等在 C6 上采用定点 Q16.16/Q15 实现，数值量化与舍入可能产生与 iNav float 基准的细小差异；验收以定点/浮点参考对比测试约束。
- **传感器与总线**：当前目标以板载 GY-87（MPU 系列 IMU + BMP 气压计 + QMC/HMC/AK 等磁力计子集）和固定 GY-87 总线探测为主，不是 iNav 的全量传感器自动探测/驱动矩阵；NOGYRO 目标完全没有物理传感器与 I2C。
- **OSD**：OSD 元素表和布局/MSP 协议与 iNav 对齐，但渲染器只覆盖有本地数据源的一部分元素；外部硬件或未实现子系统的元素会保持空白。详见 `docs/fc/osd-renderer-gap.md`。
- **接收机协议范围**：项目实现 CRSF、IBUS、SBUS、JETIEXBUS 等串口接收机；iNav 的 MSP RX、SIM、FPORT、SRXL2、GHST 等不在当前项目接收机后端中（部分类型值仅保留设置兼容）。双接收机限制见 §1.1。
- **安全/解锁**：iNav 的 arming blocker 与紧急解锁、飞行中重新解锁、逻辑条件覆盖等只移植了子集；历史审计差异/缺口见 `docs/fc/inav-8.0-business-logic-differences.md` §3、§4（当前实现以 `rc_output.c`、组件契约和测试为准）。不要用“iNav 有所以本项目也有”推断。
- **调度与任务**：项目使用 ESP-IDF 平台调度槽（1 kHz 基础节拍 + 周期任务），不是 iNav 的 STM32 任务表和中断驱动模型；部分任务频率在移植中重新安排，详见 `docs/fc/README.md` §2 与 `docs/fc/task-scheduling-remediation.md`。

### 1.5 配置面、存储与协议兼容面

- **存储**：项目使用自有版本化、CRC 保护的参数/PG blob；当前只接受 `main/config/storage.h` 中的 `STORAGE_VERSION`（当前为 39），其它版本整包拒绝，没有旧版本迁移；拒绝后参数表、PG 块和串口块回到编译默认值。iNav 的旧配置不能直接作为本地 blob 使用，需要 CLI `dump`/重新导入或按 `docs/fc/provisioning.md` 重新配置。
- **参数表/PG**：项目有自定义参数表和 PG 模型；部分 iNav 参数是镜像、改编或项目扩展（例如部分 Q15/Q16 内部参数只经 CLI 暴露，MSP2 setting info/read/write 对这些内部参数返回错误而不泄露原始 Q 值）。对应关系见 `docs/fc/inav-cli-compat.md`、`docs/fc/surface-matrix.md`、`docs/fc/msp-conformance.md`。
- **CLI/MSP**：命令和消息表是 iNav 子集 + 项目集成差异；许多命令名、参数名、响应字节或错误格式与 iNav 不完全一致。`msp-conformance.md` 是逐页/逐字段权威记录，`surface-matrix.md` 记录 kernel/CLI/MSP 三面是否闭环。
- **串口配置**：沿用 iNav `serialConfig_t` 的 functionMask + 4 波特率槽，但项目扩展了虚拟端口（0/1/2）、USB VCP 虚拟标识 20、BLE 槽位，以及由 provider 推导的 simplex/half/full duplex 模式；旧的 `serial_port_N_*` 参数为只读镜像。没有独立的持久化 half-duplex 布尔字段（见 `docs/fc/uart-half-duplex-design.md`）。
- **BLE 串口**：`SERIAL_PORT_BLE`（NimBLE GATT VCP 型端口）是项目扩展，没有 iNav 对应物；阶段 1 固定 MSP、非持久化，C6 上板验证，S3 待验证；见 `docs/fc/ble-msp-transport-design.md`。
- **USB VCP 控制台**：项目控制台走 USB Serial/JTAG，虚拟标识 20，不属于持久化 UART 端口行；这是硬件平台与 iNav STM32 目标不同的直接结果。

---

## 2. 硬件与平台差异

### 2.1 MCU、内存与 FPU

| 项目 | ESP32-C6（`FC_C6_GY87` / `FC_C6_NOGYRO`） | ESP32-S3（`FC_S3_GY87`） | iNav 参考平台（通常 STM32） |
|---|---|---|---|
| CPU | 单 HP RISC-V 核 + LP 核，160 MHz | 双核 Xtensa LX7，240 MHz | STM32 F4/F7/H7 等 |
| FPU | **无 FPU** | 有 FPU，但当前共享栈不使用 float 浮点内核（S3 浮点内核方案尚未实施） | 通常有硬件 FPU |
| Flash | 4 MiB 片内，自定义无 OTA 分区 | 4 MiB 片内，自定义无 OTA 分区 | 取决于目标 |
| SRAM | 512 KiB HP + 16 KiB LP；无 PSRAM | 512 KiB HP + 16 KiB LP（RTC） + 2 MiB PSRAM（未作为实时路径使用） | 取决于目标 |
| UART | 2 HP UART + 1 LP UART（LP 固定 GPIO4 RX / GPIO5 TX） | 3 HP UART，无 LP UART | 通常多个带原生半双工/反相的 UART |
| 控制台 | USB-Serial/JTAG（不占业务 UART） | USB-Serial/JTAG | 通常 UART/USB VCP |
| PWM 外设 | 12 路硬件 PWM 上限（LEDC+MCPWM） | 8 LEDC + 12 MCPWM；当前 TARGET 7 路输出 | STM32 timer 通道 |

**没有 FPU 的直接后果**

- C6 没有硬件浮点单元，项目把控制、姿态、导航和滤波的数值核心放到 `main/math/fixed.*`（`q15_t`、`q16_t`、`q30_t`、`rad_t`）：定点乘加/除法、开方、sin/cos/atan2、四元数与 Mahony、PIFF PID、导航、混控输入表均以整数实现；姿态/控制/导航路径不允许引入新的 float/double。
- 数学基元采用 libfixmath 提供部分开方，sin/cos 与 atan2 因精度门要求使用项目自己的整数多项式/CORDIC（见 `docs/fc/components/f1-fixed-point-core.md`）。陀螺 FFT/动态陷波在 C6 上也用 Q15/Q31 定点实现，替代 iNav 的 CMSIS-DSP float 路径。
- 这不等于整个固件“零 float”：历史代码中仍有部分非实时/低速路径的 float/soft-float 债务（例如某些传感器校准、气压、OSD、桥接逻辑），详见 `docs/fc/performance-audit.md` 与 `docs/fc/performance-remediation-plan.md`。当前约定是**控制/姿态/导航主链和新代码不引入 float**，不能把 C6 描述成“全固件完全没有浮点指令”。
- S3 有 FPU，但当前共享栈仍遵守上述定点/整数边界；`docs/fc/s3-platform-float-kernel-plan.md` 的浮点内核只完成了 P0.1 接线与构建，P0.2–P5 未实施。S3 的旧运行时/性能结论未验证。
- iNav 使用 float 数学与（在支持的 MCU 上）CMSIS-DSP；因此即使控制律公式相同，定点舍入、饱和和三角函数近似也会造成数值行为差异。项目通过主机测试、SIL 与 float 参考（T4）限制误差，但这不是逐 bit 等价。

### 2.2 UART 半双工：没有原生单线实现，外部电路怎么接

**项目实际采用的能力边界**

- ESP32-C6/S3 **没有原生单线半双工 UART 控制器路径**。C6 有 2 个 HP UART + 1 个 LP UART；LP UART 只支持普通 UART 模式，不支持 RS485/IrDA。S3 有 3 个 HP UART，无 LP UART。
- ESP-IDF 在 HP UART 上提供 `UART_MODE_RS485_HALF_DUPLEX`（需要 RTS/DE 方向和外部 RS485 收发器），但**当前项目没有使用该原生模式**，也没有 TARGET 方向控制 GPIO；`serialPlatformOpen()` / `hal_uart` 当前统一按普通 UART 打开，并在共享总线 provider 上通过运行时开漏配置 TX 引脚。
- 项目把半双工定义为**通信模式**（`SERIAL_COMM_HALF_DUPLEX`），不是物理单线属性：同时分配 TX 与 RX 两个 pad，协议层负责收发时序、回显容忍和 turnaround；外部电路决定单线、二极管合路、RS485 或其它电气形态。
- 当前共享总线协议 **iBUS 与 JETIEXBUS** 会由 `main/uart/uart_manager.c` 的 `portUsesSharedBus()` 判定，运行时把 TX GPIO 设为开漏（`gpio_od_enable`、取消内部上拉），RX 设为高阻/浮空，依赖外部上拉；C6 LP UART 路径也有对应的开漏设置。不得退回推挽 TX——项目曾因推挽 TX 直接驱动共享单线导致接收机无法拉低总线、32 字节 iBUS 帧校验失败。
- 固件**不假设本地 echo 一定存在或不存在**：外部二极管合路可能把本地 TX 回显到 RX，也可能不回显。协议解析器会照常处理所有收到的字节，**不按 TX 发送长度丢弃 RX 字节**；iBUS/JETI 的帧间 timing/帧间隔规则决定状态机切换（例如 JETI 严格要求 `>1000 us` 间隙，iBUS 解析器按帧格式重同步）。

**推荐的外部单线共享总线实现（IBUS / JETI EX Bus）**

最小实现是“开漏 TX + 10 kΩ 上拉到 3.3V + 总线公共端”：

```text
                 ┌── 10 kΩ ── 3.3V
                 │
ESP32 TX ──[可选肖特基二极管]──┬──── 单线总线 ──── 对端 RX/TX（开漏或二极管隔离）
ESP32 RX ──────────────────────┘
ESP32 GND ───────────────────── 对端 GND（必须共地）
```

接线要点：

1. **TX 不能推挽直连总线**。固件对 IBUS/JETIEXBUS 端口已把 TX 配为开漏；如果外部电路或旧固件可能推挽输出，增加隔离二极管：**阳极接总线节点，阴极接 ESP32 TX**（TX 拉低时经二极管把总线拉低；TX 为高或释放时二极管截止，由 10 kΩ 上拉维持空闲高）。肖特基二极管正向压降更低，适合 115200/125000 的边沿要求。
2. **上拉使用 10 kΩ 到 3.3V，不要接 5V**；所有设备与飞控共地。没有设备主动驱动总线为高，空闲高电平由上拉建立。
3. **RX 监听总线节点**。如果 RX 与 TX 在同一节点，本地发送可能回显到 RX；固件容忍 echo，不需要额外把 TX 从 RX 断开。若希望无 echo，可使用隔离/缓冲电路，但固件同样能工作。
4. **对端必须是开漏或经二极管隔离**。如果对端是推挽 TX，不能直接与飞控 TX 硬并线；应按上面的二极管方向隔离，或使用专用单线/半双工收发器。
5. 若接收机的 SERVO 与 SENSOR 是物理分离的两根线（如某些 iBUS 接收机），参考项目已有前端：两路源 TX 各经二极管合路到 UART RX，二极管**阳极接 RX 节点、阴极接各源 TX**，RX 节点 10 kΩ 上拉到 3.3V；飞控 TX（开漏）只驱动 SENSOR/遥测总线。这个二极管 OR 拓扑是板级参考实现，不能取代具体接收机手册的电平/方向确认。

**如果物理层需要 RS485/CAN 等差分或专用收发器**

- 用外部 RS485 收发器时，需要方向控制（DE/RE 或自动方向电路）；当前项目没有提供 TARGET 方向 GPIO，也没有接入 HP UART 原生 RS485 模式，因此“买一个 RS485 模块直接接 UART TX/RX”不会自动获得正确时序。要支持这类硬件，需先在 TARGET/HAL 层增加方向控制或原生 RS485 配置，并严格区分“UART 层半双工”和“RS485 电气层”；当前已验证/实现的 IBUS/JETI 路径只覆盖普通 UART + 外部开漏/二极管电路。
- 外部桥接器（RS485、CAN 桥）若在 UART 侧呈现普通 TX/RX 字节流，仍遵守同一原则：固件只负责 UART 通信模式，物理层由桥/外部电路负责。

**验收注意**

- 现有 IBUS 共享单线历史表明 **推挽 TX 会破坏总线**；任何新板都必须做示波器/逻辑分析仪验证：空闲高电平、开漏低脉冲、TX/RX turnaround、对端拉低时无总线 contention、echo 或无 echo 两种电路均能解析。
- JETI EX Bus、125000 8N1 半双工、外部二极管合路后的波形等当前仍标记为台架未验证项（见 `docs/fc/evidence/jeti/2026-12-28-jeti-exbus-implementation.md`）；不要把“固件支持”当作“外部电路已验证”。

### 2.3 SBUS 反相与串口电气差异

- SBUS RX 使用 100000 baud、8E2、**反相**电平；SBUS servo 输出也需要反相 TX。ESP32-C6 与 ESP32-S3 的 UART 支持硬件线路反相（`uart_set_line_inverse()`），因此**不需要外接反相器**；HP/LP UART 均可配置（C6 LP 路径在 LP core 启动前配置反相）。
- 这与部分 STM32 目标不同：保留的 `stm32f401/` 平台源码不在当前 ESP-IDF 构建中，也不能假设其具备相同的硬件反相能力。若在其他 STM32 目标上使用 SBUS，需按对应平台确认是否外接反相器。
- 串口工作模式由协议/功能推导：ESC_SENSOR、SBUS RX 为 simplex RX；IBUS/JETIEXBUS 为 half-duplex（软件实现）；CRSF、MSP、GNSS 通常为 full-duplex；SBUS 输出单独为 simplex TX。`RX_SERIAL | SERVO_SERIAL` 在 `serialrx_provider = SBUS` 时作为项目扩展支持（同为 100000 8E2 反相，可同时 RX/TX，属于全双工而非半双工）；CRSF/IBUS 与 SBUS 输出共用同一 UART 会被拒绝。

### 2.4 其它硬件/平台差异

- **Flash/分区**：C6 使用完整 4 MiB 单 factory 分区，无 OTA/otadata/coredump；升级与配置恢复依赖 USB 烧录和 `docs/fc/provisioning.md`。iNav 目标通常由具体板卡定义 Flash/EEPROM/SD 等存储。
- **无 LP UART 的 S3**：C6 的逻辑 UART3 由 LP core 搬运到 LP SRAM 环形缓冲后交给 HP core；S3 没有 LP UART，逻辑 UART3 使用第三个 HP UART。两者对上层都表现为虚拟端口 2，但平台实现和缓冲路径不同。
- **PWM 输出能力**：C6 的硬件 PWM 活跃上限为 12；NOGYRO 的 14 个候选 S 槽不能同时全部作为活跃硬件 PWM；S3 受 13 个排针 GPIO 预算限制，当前只有 7 路输出槽。iNav 的 STM32 timer 映射不能直接套用到这些引脚池。
- **PWM 协议**：当前仅支持标准 PWM 电机/舵机输出；没有 DShot/OneShot/MultiShot 硬件外设与时序实现。
- **OSD/视频硬件**：当前板卡没有 MAX7456 等模拟 OSD 芯片；项目实现与 Configurator/HIL 兼容的 OSD 字符网格，但渲染能力是本地子集（不是 iNav 全量 OSD 芯片驱动）。
- **无线/蓝牙**：BLE 串口传输（NimBLE GATT）是 ESP32 目标的项目扩展，iNav 没有对应的 `SERIAL_PORT_BLE` 使用表槽位；阶段 1 仅 MSP 且非持久化。
- **USB 控制台**：C6/S3 使用片内 USB-Serial/JTAG，释放 UART0 给接收机；iNav 的串口/控制台分配取决于具体 STM32 板卡。

---

## 3. 相关源码、契约与验证入口

| 主题 | 权威文档/源码 |
|---|---|
| 业务逻辑差异历史清单 | `docs/fc/inav-8.0-business-logic-differences.md`（2026-11-19 历史快照） |
| 硬件替代与等价性测试 | `docs/fc/port-deviations.md` |
| 多 RX 组件契约 | `docs/fc/components/rx-abstraction.md`、`docs/fc/inav-cli-compat.md` §3.2 |
| 多 RX 实现 | `main/rx/rx.c`、`main/rx/rx.h`、`main/rx/rx_crsf.c`、`main/rx/rx_sbus.c`、`main/rx/rx_ibus.c`、`main/protocol/ibus/ibus_slave.c` |
| 舵机混控器 | `main/control/mixer.c`、`main/control/mixer.h`、`docs/fc/components/o2-mixer.md` |
| 输出层/未解锁策略 | `main/rc/rc_output.c`、`docs/fc/components/o3-output-layer.md` |
| 候选 S 输出模型 | `docs/fc/candidate-output-model-design.md`、`main/targets/FC_C6_NOGYRO.h` |
| S 端口复用示意图 | [FC_C6_GY87](../images/C6-SuperMini-FC_C6_GY87.png)、[FC_C6_NOGYRO](../images/C6-SuperMini-FC_C6_NOGYRO.png) |
| UART 半双工模型 | `docs/fc/uart-half-duplex-design.md`、`docs/fc/uart-use-cases.md` |
| 半双工实现/开漏 | `main/uart/uart_manager.c`、`esp32c6/hal_lp_uart.c`、`main/config/pin_plan.c` |
| 共享单线参考电路 | `docs/archive/ibus_master_slave_target_design.md` §2.1–§2.2（历史参考） |
| FPU/定点核心 | `docs/fc/components/f1-fixed-point-core.md`、`docs/fc/03-interface-and-acceptance.md` D1/D18/D19 |
| S3 平台与浮点内核状态 | `docs/esp32s3_supermini_platform.md`、`docs/fc/s3-platform-float-kernel-plan.md` |
| 串口/端口模型 | `docs/hardware_design.md`、`docs/fc/provisioning.md`、`main/config/port_config.c` |
| MSP/CLI/存储差异 | `docs/fc/msp-conformance.md`、`docs/fc/inav-cli-compat.md`、`docs/fc/surface-matrix.md`、`main/config/storage.h` |
| 性能/遗留 float 债务 | `docs/fc/performance-audit.md`、`docs/fc/performance-remediation-plan.md` |
