> Historical record. Superseded; not a current source.

# S3 ↔ C6 板间互联讨论备忘

状态：**备忘，未决策，不实施**
日期：2026-11-02
关联方案：`docs/fc/s3-platform-float-kernel-plan.md`
说明：本文件只记录讨论结论与待定项，不进入 P0–P3 的实施范围。

---

## 1. 角色分配设想

| 板 | 职责 |
|---|---|
| S3 | 姿态闭环、PID、高速 IMU（SPI）、USB 上位机/调试 |
| C6 | PWM 扩展输出、3 路 UART + LP UART、Wi-Fi/BLE/802.15.4、电池监测 |

动机：单块 C6 只有 3 个 UART（2 HP + 1 LP），低速外设扩展度不足；S3 的浮点内核
适合姿态与控制，但 PWM 与低速外设更适合放在 C6。

---

## 2. 关键硬件事实（已核对 IDF）

| 能力 | C6 | S3 |
|---|---|---|
| 通用 GPSPI | SPI2 一组 | SPI2、SPI3 两组 |
| SPI slave | 支持（`SOC_SPI_SUPPORT_SLAVE_HD_VER2=1`） | 支持 |
| SDIO slave | 支持（`SOC_SDIO_SLAVE_SUPPORTED=1`） | 无 |
| SDMMC host | 无 | 支持（`SOC_SDMMC_HOST_SUPPORTED=1`） |
| USB | 仅 USB Serial/JTAG | USB OTG FS |
| TWAI | 2 控制器 | 1 控制器 |
| 单次 SPI 传输上限 | 64 B | 64 B |

结论：S3 的 SPI2 可接高速 IMU，SPI3 可同时接 C6；“用 SPI 接传感器就必须
放弃 SPI 互联”的前提不成立。

---

## 3. 候选互联方式

| 方案 | 引脚 | 理论带宽 | 延迟 | 软件复杂度 | 适用 |
|---|---|---|---|---|---|
| SPI（S3 master / C6 slave） | 5 | 5 MHz ≈ 600 KB/s；10 MHz ≈ 1.2 MB/s | 帧级 µs | 低 | 首选 |
| SDIO（S3 host / C6 slave） | 6 | 10–20 MB/s | 帧级 µs | 高 | 高带宽备选 |
| TWAI/CAN | 2 | ~50 KB/s 有效 | 130 µs 级 | 中 | 长线、电机环境 |
| USB（S3 host / C6 CDC） | 2 | ~1 MB/s | ms 级 | 高 | 不推荐做数据面 |
| I2S | 3–4 | 几 MB/s 单向 | 流式 | 中 | 连续单向流 |
| 无线 | 0 | 高 | ms 级抖动 | 中 | 仅配置/日志/遥测 |

推荐：数据面 SPI，控制面 UART/I2C 心跳。SDIO 仅在需要 >5 MB/s 时考虑。

---

## 4. 线长与时钟

| 线长 | 建议时钟 | 条件 |
|---|---|---|
| ≤10 cm | 10–20 MHz | 信号-地交替、串联 33 Ω、时钟包地 |
| 10–15 cm | 5–10 MHz | 至少 2 根地线，远离 PWM/电机线 |
| 15–20 cm | 5 MHz 稳妥，8 MHz 需验证 | 不建议 10 MHz 以上 |

电气措施：

1. CLK、MOSI 源端串 22–33 Ω；MISO 可在 slave 端串 22 Ω。
2. 至少 2 根地线，紧贴 CLK；两板共地。
3. CS 在 master 端 10 kΩ 上拉。
4. SPI 不与 PWM、电机、电源线并排。
5. 任一板未上电时，另一板不得驱动其 GPIO。

本项目的实际流量（通道帧 + 低速遥测）远低于 5 MHz 的能力，不需要为
15–20 cm 的线去追 20 MHz。

---

## 5. 带宽与延迟核算

32 B 通道帧：

| 时钟 | 传输时间 | 1 kHz 环占比 | 2 kHz 环占比 |
|---|---|---|---|
| 5 MHz | 51 µs | 5% | 10% |
| 10 MHz | 26 µs | 2.6% | 5% |
| 20 MHz | 13 µs | 1.3% | 2.6% |

C6 侧中断 + 任务调度约 50–100 µs。综合占比：1 kHz 约 10–15%，2 kHz 约
15–25%。4 kHz 需要 20 MHz + ISR 直写 PWM，且 C6 不能再跑 Wi-Fi 实时任务；
2 kHz 是 C6 单核 + 网络栈的合理上限。

---

## 6. 协议分层建议

| 层 | 建议 | 理由 |
|---|---|---|
| 控制面（S3 → C6，每周期） | 自定义紧凑帧 24–32 B：`magic + type + seq + arm/failsafe + 9×ch + crc16` | 常数时间解析、无 XML/CRC_EXTRA、1–2 kHz 可控 |
| 管理面（参数、遥测、日志） | MAVLink 子集或 MSP 子集，1–50 Hz | 复用 QGC/pymavlink 或现有 MSP 实现 |

MAVLink v2 开销：12 B 头 + 2 B CRC；`RC_CHANNELS` 整帧 56 B，
`HIGHRES_IMU` 整帧 76 B。1 kHz 下带宽不是问题，但 MAVLink 无流控/重传、
seq 仅 8 bit，不适合作为唯一控制通道。

若坚持全 MAVLink：控制频率压到 ≤500 Hz，关闭签名，固定 sysid/compid，
自行实现 20–50 ms 心跳超时 failsafe，CRC_EXTRA 用官方 XML 生成。

---

## 7. 未决项

1. 控制环目标频率（1 kHz / 2 kHz / 4 kHz）与 IMU 型号/ODR。
2. C6 是否长期保留 Wi-Fi/BLE/802.15.4（决定实时余量）。
3. 板间是否需要与 QGC/pymavlink 直接互通。
4. 是否接受“控制面自定义 + 管理面 MAVLink/MSP”的双协议。
5. 互联线最终长度与线材（杜邦线还是 IDC 排线）。
6. S3 是否还有第二颗高速 SPI 传感器，决定 SPI3 是否被占用。

---

## 8. 与主方案的关系

- 主方案 P0–P3 不依赖本备忘的任何决策：S3 仍可独立作为单板飞控运行。
- 若采纳双板架构，C6 的 `TARGET_*` 与 S3 的主控角色需要在 P3 之后再排期。
- 互联协议、帧格式、failsafe 不在主方案范围内。
