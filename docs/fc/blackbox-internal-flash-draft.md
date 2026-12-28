# 内部 Flash 黑匣子草案（C6 / S3）

状态：**草案，仅讨论记录，未实现**。
日期：2026-12-15
范围：`FC_C6_GY87` 与 `FC_S3_GY87` 使用板载 4 MiB 内部 NOR Flash 记录黑匣子数据的可行性、
分区预留、运行时擦写语义与实时链路驻留策略。
未改动：`partitions.csv`、`sdkconfig*`、任何源码。

关联文档：

- [partition-layout.md](partition-layout.md) — 现行 4 MiB、无 OTA 分区表
- [ram-code-fastmem-memo.md](ram-code-fastmem-memo.md) — 代码 RAM 布局与 `IRAM_ATTR` 机制
- [performance-audit.md](performance-audit.md) — IRAM/DRAM 性能债审计

---

## 1. 背景结论

### 1.1 不采用「USB OTG 外接 U 盘 / TF 读卡器」

- **ESP32-C6**：没有 USB-OTG IP，只有固定功能的 `USB_SERIAL_JTAG`（CDC-ACM + JTAG），
  无法作为 USB Host 枚举外设。
- **ESP32-S3**：带 USB-OTG（USB 2.0 Full-Speed，12 Mbps），ESP-IDF 有 `usb_host` +
  `usb_host_msc`，可挂 FAT 存储。但：
  - USB-OTG 与 USB-Serial-JTAG 共享同一个 PHY，同一时刻只能二选一；当前项目 console /
    烧录走 USB-Serial-JTAG，切 Host 会丢掉该口，需外加 PHY（板子没有）。
  - 需为外设提供 5V VBUS 与过流保护，现有板级 USB 口不具备。
  - OTG Host 最多 8 个双向端点，一个 MSC 设备占 3 个，理论上最多 2 个 MSC 设备；
    `usb_host_msc` 只支持 BOT + SCSI Transparent，多 LUN 读卡器兼容性需逐个验证。
  - 只支持 FAT，不支持 exFAT/NTFS。

### 1.2 采用板载内部 Flash

- 两块板均为 4 MiB 合封 NOR Flash，无 OTA 双槽，改分区表相对简单。
- 运行时擦写内部 Flash 是 ESP-IDF 成熟路径（NVS 等已经在用）。
- 主要代价是 Flash 擦写窗口内的停顿与 NOR 擦写特性（见 §3、§4），不是不可行。
- 若后续需要长航时/大容量，再单独立项评估外置 SPI NOR 或 SD 卡。

---

## 2. 分区草案

现行 `partitions.csv`：

| 分区 | 偏移 | 大小 |
|---|---|---|
| nvs | `0x9000` | 64 KiB |
| phy_init | `0x19000` | 4 KiB |
| factory (app) | `0x20000` | `0x3E0000` (3.875 MiB) |

草案思路：缩小 `factory` 到 **1.5 MiB**，余下空间划一个独立 data 分区存放黑匣子日志。

算账（4 MiB = 4096 KiB）：

- app 之前固定占用到 `0x20000`（128 KiB，含 bootloader、分区表、nvs、phy）。
- `factory` 1.5 MiB = `0x180000`，`0x20000`..`0x1A0000`。
- 剩余 data 分区 `0x1A0000`..`0x400000` = `0x260000` = **2432 KiB ≈ 2.375 MiB**。

可行性：

- S3 当前固件 941,856 B（≈920 KiB），放进 1.5 MiB 分区余量约 616 KiB。
- C6 当前固件大小需在实现前以当前构建产物重新实测（旧尺寸不可信）。
- 分区表变更按 [partition-layout.md](partition-layout.md) 要求：需要新决策记录，且会
  使现有 NVS 失效，板上需 `erase-flash` 后按 `provisioning.md` 重新配置。

---

## 3. 运行时擦写内部 Flash 的实际语义（ESP-IDF v5.5.6）

本机 IDF 源码事实（`components/spi_flash/cache_utils.c`、
`components/spi_flash/spi_flash_os_func_app.c`）：

1. 标准 `esp_flash` / NVS 擦写路径调用
   `spi_flash_disable_interrupts_caches_and_other_cpu()`：
   - 暂停任务调度器（`vTaskSuspendAll()`）；
   - 通过 IPC 让另一个核停在 `spi_flash_op_block_func` 中自旋等待；
   - `esp_intr_noniram_disable()`：只禁用非 IRAM 中断，**IRAM 中断仍可运行**；
   - 关闭 cache 后执行擦写。
2. 因此在不做 RAM 驻留的情况下，擦写窗口内没有任何代码从 Flash 取指：
   - **不会崩溃**，表现为整个系统暂停一段编程延时（控制漏 tick、串口 FIFO 可能溢出）。
   - 最差就是原有编程延时，不是死机。
3. 只有一种情况会真正崩溃（`Cache disabled but cached memory region accessed` 类异常）：
   - cache 关闭窗口内真的执行了 Flash 里的指令或读了 Flash rodata。
   - 标准路径靠「全停」避免；若做**半套 RAM 化**（例如只把中断入口放 IRAM，但其调用链 /
     常量仍在 Flash），该 IRAM ISR 在擦写窗口仍会被触发，就会踩到异常。
4. 任务态实时链路的额外事实：
   - 标准路径下调度器被挂起、S3 另一核被停住，所以**即使任务代码全在 RAM，任务态
     控制环在擦写窗口也不会运行**；C6 单核更是整核卡在 Flash 调用里。
   - `CONFIG_SPI_FLASH_AUTO_SUSPEND` 是官方替代机制：开启后默认不禁用调度器，允许中断
     和高优先级任务 suspend 进行中的擦写（仅当显式开启
     `SPI_FLASH_DISABLE_SCHEDULER_IN_SUSPEND` 才禁用调度器）。但：
     - 两个 `sdkconfig` 目前均未开启；
     - Kconfig 说明只支持特定 Flash 芯片与特定乐鑫芯片；
     - C6 存在 suspend 缺陷警告（`CONFIG_SPI_FLASH_FORCE_ENABLE_C6_H2_SUSPEND` 的
       Kconfig 说明，v0.2 之前不建议新设计使用）。
   - auto-suspend 是否在 C6FH4 / S3 SuperMini 实际合封 Flash 上可用，必须上板实测。

---

## 4. 存储与磨损策略（待实现时细化）

- 内部 NOR 特性：必须先擦后写，擦除粒度 4 KiB，P/E 寿命约 10 万次量级，不能原地覆盖。
- 不使用裸 FAT；采用带磨损均衡的日志结构化方案（LittleFS 或仿 iNav `flashfs` 的
  日志结构环形布局）。
- 黑匣子写入路径：
  - 生产者/消费者：实时侧仅向 RAM 环形缓冲投帧，不做 Flash 写；
  - 独立低优先级任务批量写 Flash / 必要时整扇区擦除；
  - 长擦除需分块，避免长时间连续擦除触发看门狗或掉电复位。
- 掉电完整性：擦写中途掉电时需能恢复（日志结构化 / 写时复制）。
- 容量：约 2.375 MiB，按实际黑匣子字段与帧率实测可录时长，定位为短时滚动日志。
- 日志格式：实现时再决定与 iNav blackbox 格式的兼容范围（需对照 iNav 8.0 源码）。
- 配置面：不要把黑匣子参数私自发明成 CLI/MSP 面；实现前先讨论配置入口。

---

## 5. 实时链路 RAM 驻留思路

目标：在擦写窗口内尽量维持中断入口、姿态处理、闭环控制等实时路径。

- 驻留对象（讨论候选）：
  - 中断入口 / 向量分发（IRAM）；
  - 姿态解算与滤波；
  - 闭环控制（PID / mixer 等）；
  - 串行接收机解析（CRSF 等，可能也需要，见 §5.2）。
- 机制：静态 `IRAM_ATTR` / `FORCE_IRAM_ATTR`（`.iram1`，由链接脚本 + 二级 bootloader
  启动时拷贝到 IRAM）；或按子系统/翻译单元整体入 IRAM，避免逐函数遗漏。
- 全链路要求（可工程化检查）：
  - 调用链上所有被调函数都在 IRAM（或 ROM）；
  - 常量表、字面量、switch 跳转表等 rodata 放 `DRAM_ATTR`（或用定点常量，项目本身
    以定点为主）；
  - 编译器生成的 libgcc/soft-float/`memcpy` 等 helper 需避免或一并入 IRAM；
  - 内联：`IRAM_ATTR` 只加 section 不加 `noinline`，`FORCE_IRAM_ATTR` 才带 `noinline`；
    更稳的是整子系统放置；
  - 审计方法：用最终 map / 反汇编检查热链路所有 `call` / 跳转 / 数据引用目标是否落在
    IRAM/DRAM/ROM 允许区，可作为构建期检查脚本。
- 空间限制：IRAM 与 DRAM 共用 SRAM 池（C6 441.5 KiB；S3 349.75 KiB 与 333.75 KiB 竞争），
  需按 `idf.py size` 对账。

### 5.1 实时任务的两种落点

- **中断驱动**（IRAM ISR）：标准 IDF 路径下擦写窗口内 IRAM 中断仍可触发，只要整条
  ISR 链路（含数据/常量）RAM/ROM 安全即可继续跑。
- **任务态**：标准路径下调度器被挂起，任务不会运行；需要绕过标准路径（例如验证
  auto-suspend 可行）才可能继续调度。

### 5.2 串行接收机的注意点

- UART ISR 及调用链需 IRAM，`CONFIG_*_ISR_HANDLER_IN_IRAM` 等配置需确认。
- 420000 bps 下 128 B 硬件 FIFO 约 3 ms 打满；擦写停顿期间若 ISR 不及时服务会丢帧。
- 丢帧需可被 failsafe/超时容忍，且解析器要能快速重新同步帧头。
- 需确认 ISR 所在核与 Flash 写任务核的关系（S3）。

---

## 6. 实施前需上板实测/验证的指标

1. 实际合封 Flash 上 4 KiB 扇区擦除、页编程的最坏耗时。
2. 开 / 不开 `CONFIG_SPI_FLASH_AUTO_SUSPEND` 时，`control` 200 Hz 的 late tick / 最大抖动。
3. 擦写窗口内 420 kbps CRSF 的丢帧率与重同步时间。
4. IRAM/DRAM 占用（`idf.py size`），含整条热链路和 rodata 入 RAM 后的账单。
5. 长擦除是否触发看门狗 / 掉电复位；分块策略的边界。
6. NVS 与黑匣子 data 分区隔离后的擦写互不影响。

---

## 7. 结论与分期

- **结论**：内部 Flash 黑匣子基本可行；1.5 MiB 固件分区 + 约 2.375 MiB 日志分区的预算
  成立。运行时擦写采用标准 IDF 路径时，即使不做 RAM 驻留，最差是停顿延时而非崩溃；
  只有在 cache 关闭窗口内执行 Flash 代码才会出错。
- **建议分期（择机实施）**：
  1. 先落最小可用：改分区表、日志结构化存储、RAM 环形缓冲 + 批量写任务；接受标准
     IDF 擦写停顿窗口，上板测抖动与丢帧。
  2. 再评估 RAM 驻留：按整条实时链路（含 rodata/helper/ISR）入 IRAM，加构建期全链路
     审计；若实时路径为任务态，评估 auto-suspend（含 C6 合封 Flash 风险验证）。
- 本文仅为草案，未做任何代码、分区表或配置改动。
