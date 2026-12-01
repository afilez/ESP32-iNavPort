# C6/S3 代码 RAM 布局与 fastmem 讨论备忘

状态：**历史备忘，已被取代**。代码/数据驻留决策以
[`performance-audit.md`](performance-audit.md) 为准；该审计已将 IRAM 热代码、
DRAM 热常量/配置缓存列为 P0。本文保留为 2026-11-11 的讨论与容量证据。
日期：2026-11-11（2026-11-27 标注取代关系）
范围：ESP32-C6 与 ESP32-S3 可存放代码的 RAM、iNav 式 fastmem 的等价机制与可行性
证据：本仓库 `build_fc` / `build_s3` 的 `idf.py size` 输出；ESP-IDF v5.5.6 源码

---

## 0. 背景问题

iNav 在 STM32 上对热点函数做 fastmem：链接时放 FLASH，启动/运行时复制到 RAM。
本备忘讨论 C6 与 S3 是否有同类优化空间，以及各自可用的代码 RAM 有多少。

---

## 1. 结论摘要

1. **静态 fastmem 等价机制已内置**：`IRAM_ATTR`（`.iram1` → `.iram0.text`）的
   数据本体存放在 app image（FLASH），由二级 bootloader 启动时拷到 IRAM。与
   iNav 的链接布局同构，可用，且无运行时开销。
2. **当前应用层代码一处 IRAM 都没有**：C6 `libmain.a` 的 DIRAM `.text` = 0，
   S3 `libmain.a` 的 IRAM/DIRAM `.text` = 0；现有 IRAM 全是 IDF 启动代码、
   向量表与驱动 ISR。
3. **运行时动态 fastmem（自建“memcpy 到 IRAM 再跳转”）在当前配置下不可行**：
   C6 开启 PMP IDRAM 分离、S3 开启 MEMPROT，heap 均不提供 `MALLOC_CAP_EXEC`。
   不建议为此关闭内存保护。
4. **收益判断**：热点函数合计约 6.1 KB，小于 I-cache（C6 32 KB / S3 16 KB），
   250 Hz 采样与 100 Hz 控制下 fastmem 的吞吐收益有限，主要在抖动/确定性。
   2026-11-27 修正：该判断只针对平均吞吐；当前要求以 IRAM 常驻消除 flash/cache
   抖动与 NVS/flash 写期间的不确定性，见 `performance-audit.md`。
5. **编译优化等级**：原 memo 按当时判断暂不列入；2026-11-18 用户决定改用
   `-O2`，两个 target 已切到 `CONFIG_COMPILER_OPTIMIZATION_PERF=y`（断言仍启用）。
   下文的 `-Og` 数字保留为历史基线；IRAM 放置决策以 `performance-audit.md` 为准。

---

## 2. 芯片与链接器可用空间

| 项 | ESP32-C6 | ESP32-S3 |
|---|---|---|
| 内部 SRAM | 512 KB HP + 16 KB LP | 512 KB + 16 KB RTC |
| L1 cache | 32 KB（数据手册） | I 16 KB / D 32 KB（sdkconfig） |
| 可执行链接段 | `sram_seg` **441.5 KiB**（RWX 单一池） | `iram0_0_seg` **349.75 KiB** = 16 KiB 独立 IRAM + 333.75 KiB 与 DRAM 共享的同一物理池；`rtc_iram_seg` 8 KiB |
| CPU | 160 MHz，单核 RISC-V | 240 MHz，双核 Xtensa（本 target 未开 `FREERTOS_UNICORE`） |
| SPI flash | 80 MHz **DIO** | 80 MHz **DIO** |

结构事实：

- C6 的 IRAM 与 DRAM 不分家，代码和数据从同一个 441.5 KiB 池里分。
- S3 的 IRAM 与 DRAM 是同一块物理内存的两个总线别名（`0x40378000` 指令 /
  `0x3FC88000` 数据），349.75 KiB 与 333.75 KiB 不能相加，二者竞争。
- S3 那 16 KiB 独立 IRAM 来自 I-cache 只配 16 KB 后的余量；若改为 32 KB I-cache，
  该独立区消失，新增 IRAM 代码全部落入共享池。

来源：`components/esp_system/ld/esp32c6/memory.ld.in`、
`components/esp_system/ld/esp32s3/memory.ld.in`。

---

## 3. 当前固件占用（2026-11-11 构建）

| 项 | ESP32-C6 | ESP32-S3 |
|---|---|---|
| 可执行池总量 | 452,112 B | 16,384 B 独立 + 341,760 B 共享 |
| 已用 | 144,274 B（31.9%） | 16,384 B（满）+ 142,107 B（41.6%） |
| 余量 | **307,838 B ≈ 300.6 KiB** | 独立 0；共享 **199,653 B ≈ 195.0 KiB** |
| IRAM 代码 | 60,114 B | 1,028 B 向量 + 15,356 B 独立区 + 55,343 B 共享区 |
| DRAM data / bss | 7,424 / 76,736 B | 13,260 / 73,504 B |
| FLASH 代码 | 416,182 B | 379,010 B |
| 其中应用（`libmain.a`）flash code | 281,323 B | 199,842 B |

采样自 `idf.py -B build_fc size --format json`、`idf.py -B build_s3 size --format json`。
C6 的 441.5 KiB 与 `AGENTS.md` 的 SRAM 说明一致；S3 的 333.75 KiB 来自
`components/esp_system/ld/esp32s3/memory.ld.in` 的 `I_D_SRAM_SIZE`。

应用热点函数大小（C6）：`mahonyUpdateWithMag` 1,026 B、`controlRunAttitudeLoop`
1,032 B、`pidApplyFixedWingRateControllerEx` 746 B、`attitudeUpdate` 702 B、
`mixerApply` 680 B、`quatIntegrate` 646 B、`controlProcess` 474 B、
`pidUpdate` 480 B、`crsfParserProcessByte` 312 B，合计约 6.1 KB。

---

## 4. fastmem 对应机制：静态 `IRAM_ATTR`

- 函数编入 `.iram1` → 链接进 `.iram0.text`。
- 该段 VMA 在 IRAM，函数体数据存在于 app image（FLASH）。
- 二级 bootloader 按段头 `load_addr` 把段读到 RAM
  （`components/bootloader_support/src/bootloader_utility.c`，注释
  “Copy loaded segments to RAM”；段头见 `esp_image_format.h` 的
  `esp_image_segment_header_t.load_addr`）。

即：**链接在 FLASH、运行时位于 RAM** 的布局在 ESP-IDF 中是现成能力，只是
“复制”发生在启动阶段而非运行阶段。

放置注意：

- IRAM 函数若调用 FLASH 中的函数，miss 依旧；要收益必须整条调用链一起放。
- IRAM 函数内不可使用 `printf` 等 FLASH 代码路径。
- 新增 IRAM 在 C6 挤压 441.5 KiB 池；在 S3 挤压 333.75 KiB 共享池（独立区已满）。

---

## 5. 运行时动态 fastmem：不可行的证据

| | ESP32-C6 | ESP32-S3 |
|---|---|---|
| 关键配置 | `CONFIG_ESP_SYSTEM_PMP_IDRAM_SPLIT=y` | `CONFIG_ESP_SYSTEM_MEMPROT_FEATURE=y`、`..._LOCK=y` |
| 后果 | 全部 heap 类型均不含 `MALLOC_CAP_EXEC`（`components/heap/port/esp32c6/memory_layout.c`） | D/IRAM heap 不含 `MALLOC_CAP_EXEC`；唯一 IRAM heap 区仅在 `ICACHE_16KB && !MEMPROT` 时注册（`components/heap/port/esp32s3/memory_layout.c`），当前条件不成立 |
| `heap_caps_malloc(MALLOC_CAP_EXEC, ...)` | 无法取得可执行内存 | 无法取得可执行内存 |

相关逻辑：`components/heap/heap_caps_base.c` 对 `MALLOC_CAP_EXEC` 强制走 IRAM。

结论：当前 sdkconfig 下不能自建动态 fastmem。关闭 PMP/MEMPROT 才能放开
（C6 全部 RAM 可执行；S3 最多 16 KiB IRAM 堆），但会失去 IDRAM 隔离，且还需
自行处理 RISC-V `fence.i` / Xtensa cache 一致性，收益与风险不匹配。

---

## 6. 收益分析（估算，未实测）

- 固件节拍：sensor/attitude 250 Hz（4 ms）、control 100 Hz（10 ms）、
  IBUS service 1000 Hz。见 `main/fc_main.c`。
- FLASH 访问：32 B cache line；DIO 80 MHz 约 20 MB/s，一次 miss 约 1.6 µs
  （QIO 80 MHz 约 0.8 µs，S3 QIO 120 MHz 约 0.53 µs）。**均为估算**。
- 热点约 6.1 KB < 16 KB I-cache，稳态命中率应较高；一次 miss 占 4 ms 周期的
  0.04%。
- 因此 fastmem 的主要价值在**抖动/确定性**，而非吞吐；250 Hz 环对该抖动不敏感。
- 真正的 IRAM 刚需场景是 FLASH 写（NVS commit）期间 cache 关闭——此时只有 IRAM
  代码可执行；本固件 ISR 已按 `CONFIG_*_ISR_HANDLER_IN_IRAM` 放好。

可能收益较大的例外：热点跨度大、或与 ISR 互相冲刷 cache 导致 miss 率高。需实测。

---

## 7. 编译优化等级（2026-11-18 已切 O2）

- 现状：两个 target 均为 `CONFIG_COMPILER_OPTIMIZATION_PERF=y`（`-O2`），
  `CONFIG_COMPILER_OPTIMIZATION_ASSERTIONS_ENABLE=y`；bootloader 仍为 `-Os`。
- 历史：此前为 `DEBUG`（`-Og`），下面分路径判断是当时记录。
- 分路径看：sensor 任务主耗时是 GY-87 的 400 kHz I2C 等待，与 `-O` 级别无关；
  attitude/control 数学循环可能受优化等级影响，C6 台架已测到 control 从
  `-Og` 的 17.0–17.3% 降到 `-O2` 的 12.6–12.9%（100 Hz，系统 56%）。
- 结论：已切 O2；S3 只完成构建，运行时/台架仍待验证。IRAM 放置决策以
  `performance-audit.md` 为准（2026-11-27 取代本文的“暂不列入”结论）。

---

## 8. 以后需要测时的入口

- 负载/耗时：`main/fc_main.c` 的 scheduler 统计（`info.us` / `info.hz`，约 499 行）。
- 代码体积：`idf.py -B build_fc size --format json`、`size-components`。
- 若评估 IRAM 放置：对热点函数加 `IRAM_ATTR` 后对比 `idf.py size` 与 GPIO 打点抖动。
- 若评估 FLASH 模式：先确认 C6FH4 内置 flash 与 S3 SuperMini 外部 flash 的
  WP#/HOLD# 可用性，再谈 DIO→QIO。

---

## 9. 未做与不推荐

未做：

- 未做板上计时/负载测量。
- 未验证 QIO 可行性。
- 未修改任何 sdkconfig 或源码，未放置任何 `IRAM_ATTR`。

不推荐：

- 自建运行时 fastmem 加载器（PMP/MEMPROT 阻挡、需手动处理 cache 一致性、
  且收益低于静态放置与 cache 层面的优化）。
