> Historical record. Superseded; not a current source.

# 换手文档 — 配置面三轴对齐（2026-11-02 第二版，修正版本基准）

状态：**代码大量落地、测试全绿，但声明的协议版本与实现的契约不一致，Configurator 因此按错误路径解析。**
本文件取代同日的第一版；第一版把“版本选择”写成了待用户拍板，是错的。

---

## 0. 根因（一句话）

固件声明 **8.0.0** 是**正确**的；错误在于实现停留在更早版本的形状，
而客户端按 8.0 解析，于是：22 字节的 `MSP2_INAV_STATUS` 只给了 18，
`MSP2_INAV_RATE_DYNAMICS`(0x2060) 不存在，`MSP2_INAV_SERVO_CONFIG`(0x2200)、
`OUTPUT_MAPPING_EXT2`、`SET_TIMER_OUTPUT_MODE` 全部缺失。

**版本基准（已用源码核实，勿再凭目录名推断）**

| 路径 | 真实版本 | 依据 |
|---|---|---|
| `/home/felix/Downloads/inav` | **iNav 8.0.0** | `CMakeLists.txt:54` `project(INAV VERSION 8.0.0)`；分支 `feature/rx-runtime-data-unified`，HEAD 2026-04-23 |
| `/home/felix/Downloads/inav-6.0` | **iNav 7.1.0-RC1** | `VERSION` 文件；分支 `local_7.1.0_rc1` |

**本机没有 6.0 源码**。`AGENTS.md` 把 `inav-6.0` 当成 6.0 引用，是文档缺陷，接手的
人必须先看 `VERSION` / `CMakeLists.txt` 再引用。

由于固件声明 8.0.0，**对齐基准 = `/home/felix/Downloads/inav`（8.0.0）**。
不要降版本到 6.0，也不要再引用 `inav-6.0` 作为 8.0 的依据。

## 1. 兼容对齐的定义（唯一口径）

> 声明一个版本，把该版本参考实现的契约逐字节、逐语义复制：数据模型、存放位置、命名、范围、
> 默认值、线缆字节、生效时机、错误行为。不是“让它能用”，是“与它不可区分”。

推论，必须遵守：

1. **没有偏好项。** 任何“放参数表还是放块”“只读还是可写”“18 还是 22 字节”，参考实现已有答案，
   去读，不要问。
2. **版本先定，代码后写。** 版本决定所有形状；版本没定就写代码，等于批量制造返工。
3. **三轴同时成立**：①内核持久化 ②CLI 读写与状态显示 ③MSP 读写与状态显示。
   任一项任一格为 ✗ 即缺陷；出口是三向回读（`set`→MSP 读、MSP 写→`dump`、重启后同值）。
4. **硬件只增加物理层证据**（示波器波形、LED 目视、舵机动作、真实磁力计/GPS 在线数据），
   **不改变某项是否完成**。禁止用 `(b only)` 作为出口。

---

## 2. 参考实现

| 参考 | 位置 | 可用性 |
|---|---|---|
| iNav 固件 **8.0.0** | `/home/felix/Downloads/inav` | **可用**，`fc_msp.c` / `msp_protocol_v2_inav.h` / `settings.yaml` 齐全 |
| iNav 固件 7.1.0-RC1 | `/home/felix/Downloads/inav-6.0` | 可用，但**不是**对齐基准 |
| iNav Configurator | 本机不存在 | 不可用；页面 → 命令集仍是推断，故障时必须先用探针抓真实请求 |

## 3. 第一步动作

版本声明**不改**（8.0.0 是正确的）。改为建立 8.0 基准快照：

1. `python3 tools/msp_probe/msp_probe.py sweep /dev/ttyACM1 > /tmp/8.0-baseline.txt`
   —— 记录当前每条只读命令的实测长度，作为后续每次修改的对照。
2. 用 8.0 源码逐条核对：`/home/felix/Downloads/inav/src/main/fc/fc_msp.c`。
3. 先修 §4 里标注“必做”的条目，顺序见 §6。

## 4. 按 8.0.0 核实后的缺陷（本机源码已读）

| 项 | 8.0.0 的真实布局 | 本树 | 结论 |
|---|---|---|---|
| `MSP2_INAV_RATE_DYNAMICS` 0x2060 | 6 × u8：`rateDynamics.{sensitivityCenter, sensitivityEnd, correctionCenter, correctionEnd, weightCenter, weightEnd}`，源是 **currentControlRateProfile** | 无 | **必做**：放进 `controlRateProfiles`（PG 12），0x2061 写 6 B |
| `MSP2_INAV_SERVO_CONFIG` 0x2200 | 每 servo 7 B（min u16, max u16, middle u16, rate u8）× 16 = **112 B**；写 0x2201 为 index + 7 = **8 B** | 无 | **必做**（`servoParams` 已是唯一源） |
| `MSP2_INAV_OUTPUT_MAPPING_EXT2` | 每输出 6 B（timer id u8 + usageFlags u32 + 首/末 pin 等） | 回 0 B | **必做** |
| `MSP2_INAV_SET_TIMER_OUTPUT_MODE` 0x200F | 2 B 请求 | 无 | **必做**（输出映射的唯一写路径） |
| `MSP2_INAV_STATUS` | **22 B**：2+2+2+2+1+4+**8**(boxBitmask)+1 | 18 B | **必做**：box bitmask 4→8 |
| `MSP_GPSSTATISTICS` 166 | 20 B | 无 | **必做**（运行量，②CLI 也缺） |
| `MSP_GPSSTATISTICS` 之外：`MSP_SET_RAW_RC`(200)、`MSP_SET_MOTOR`(214)、`MSP2_INAV_DEBUG`(0x2019)、`MSP_SET_RESET_CURR_PID`(219)、`MSP2_INAV_SET_RATE_DYNAMICS`(0x2061) | 见各 `case` | 无 | 按页补 |
| `MSP_PID`(112) | 8.0 **不存在**（客户端用 MSP2_PID） | 无 | 不实现，正确 |
| `MSP_PIDNAMES` | 47 B、10 名、无 NUL | 同 | **正确**，勿改 |
| `MSP_BOARD_INFO` | 4+2+1+1+1+name（7.1+ 形状） | 16 B 同形状 | 正确 |

仍有效的公共修复（已台架验证，勿回退）：

1. `save` / `defaults` / `MSP_EEPROM_WRITE` 真正重启。
2. 回复 >255 字节自动切 v2 帧。
3. 出站中继缓冲 512 → 1024。

## 5. 三轴矩阵（唯一验收口径）

新建 `docs/fc/surface-matrix.md`，状态只用 `✓ / ✗ / 待验`。当前已知：

| 项 | ①内核 | ②CLI | ③MSP | 备注 |
|---|---|---|---|---|
| rate dynamics（6 值） | ✗ | ✗ | ✗ | 放 controlRateProfiles，按 6.0 字段名 |
| servo config | ✓ | ✓ | ✓（120，224 B） | 三向回读未做 |
| LED 配置 | ✓ | ✓ | ✓（48/49/127/221 + EX） | 三向回读未做 |
| features | ✓ | ✓ | ✓（36/37） | ✓ |
| min/max throttle | ✓ | ✓ | ✓（MISC） | ✓ |
| serial 端口 | ✓ | ✓ | 待验 | 需确认 `MSP2_COMMON_SET_SERIAL_CONFIG` 与 CLI 写同一块 |
| PID 增益 | ✓ | 待验 | ✓（0x2030，44 B） | CLI 侧 `pid` 只显示 |
| 板/磁对齐 | ✓ | ✓ | ✓ | ✓ |
| GPS 参数（8） | ✓ | ✓ | 待验 | fake_uart 部分 |
| 运行量：周期/负载 | — | ✓ | ✓（18 B） | ✓ |
| 运行量：GPS 统计 | — | ✗ | ✗（166 缺） | 需补 |

---

## 6. 执行顺序（全部不依赖台架）

1. 建立 8.0 基准快照（§3）。
2. rate dynamics 三轴（①controlRateProfile 字段 → ②`set` → ③0x2060/0x2061）。
3. servo config 0x2200/0x2201、output mapping EXT2、0x200F（Servos/Outputs 页）。
4. `MSP2_INAV_STATUS` 22 B；GPS 统计 166（②`gps stats` → ③166，宿主演假 NMEA）。
5. serial 的三向回读核对；LED / servo / PID 的三向回读补证。
6. 修正 `docs/fc/msp-conformance.md` 的基准说明（它按 8.0 写的结论是对的）。

硬件只剩四类证据：示波器波形、LED 目视、舵机物理动作、真实磁力计/GPS 在线数据。

---

## 7. 环境与工具

```bash
ctest --test-dir test/build --output-on-failure      # 基线 72，勿增可执行文件
tools/check_fixed.sh
. /home/felix/esp/esp-idf/export.sh
idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc build
idf.py -D SDKCONFIG=sdkconfig.4uart  -B build_4uart build
cmake --build stm32f401/build

python3 tools/msp_probe/msp_probe.py cli   /dev/ttyACM1 "status" "tasks"
python3 tools/msp_probe/msp_probe.py msp   /dev/ttyACM1 103 0x2030
python3 tools/msp_probe/msp_probe.py sweep /dev/ttyACM1
```

- `/dev/ttyACM1` = ESP32-C6FH4（本固件）；`/dev/ttyACM2` = ESP32-S3，**另一个项目，禁止刷写**。
- CLI 需先发一个 `#`；命令以 `\r\n` 结束。
- MSP：v1 `$M<`/`$M>`，v2 `$X<`/`$X>`，错误 `$M!`/`$X!`；**v2 CRC 是 CRC-8/DVB-S2（poly 0xD5）**。
- 新增 `esp32c6/*.c` 后必须 `idf.py reconfigure`（`main/CMakeLists.txt` 的 glob 无 `CONFIGURE_DEPENDS`）。
- 工作区在本轮之前已有大量未提交改动，本轮又叠加约 100 个文件；**不要整体回滚**。

---

## 8. 不要重复的错误

1. 不要按“命令名”开任务；按「配置项 × 三轴」开。
2. 不要把参考实现已回答的问题抛给用户拍板。
3. 不要凭目录名判断版本；先读 `VERSION` / `CMakeLists.txt`。`inav-6.0` 实为 7.1.0-RC1。
4. 不要用 `(b only)` 当出口；出口是三向回读。
5. 不要为看协议去 `/tmp` 克隆或现搭脚本；用 `tools/msp_probe/`。
6. 不要把宿主测试绿当成对端可用；客户端会读回自己写的东西。
7. `.work/` 是旧快照，`grep` 时排除。
