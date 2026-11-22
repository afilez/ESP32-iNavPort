> Historical record. Superseded; not a current source.

# 扩展面规格 — 传感器传输（Sensor Transport）

状态：**规格，未实现**。本文件只定义契约，不修改 `hw/`、`main/sensors/`
或 `main/uart/` 下任何源码。
日期：2026-10-29
定位：`docs/fc/kernel-model.md` §5 的 S1（Source）与 §3 的 K6
（"传感器无 transport 维度"）。输出侧见 `docs/fc/output-provider.md`，
主机在环见 `docs/fc/hil.md`。

问题：**新增一种传感器链路（I2C 之外的 UART / SPI / CAN，或把 MSP 空速计
从独立路径变成总线设备）时，代码接到哪里、要声明什么能力、用什么命令验收。**

---

## 0. 本树已核实的事实

### 0.1 已经就位的分层

| 事实 | 位置 |
|---|---|
| UART HAL 接口：`hal_uart_config_t { baud_rate, data_bits, parity, stop_bits, flow_control, rx_invert, tx_invert, pin_tx, pin_rx, pin_rts, pin_cts }` + `halUartCreate/halUartWrite/halUartRead/halUartDeinit` | `hw/hal_uart.h:23-48` |
| 平台实现分离：ESP-IDF 版与 STM32 HAL 版 | `esp32c6/hal_uart.c`、`stm32f401/hal_uart.c` |
| 协议层不碰平台 UART：业务代码经 `main/uart/uart_manager.*` 的 `uartRead*/uartWrite*` 访问；`driver/uart.h` 只在 `uart_manager.c:20-24`（`#ifdef TARGET_ESP32C6` 内）与 `esp32c6/hal_uart.c` 出现 | `main/uart/uart_manager.h:16-40`；`main/uart/uart_manager.c:20-24` |
| 运行时端口占用表 `serialPortUsage_t { identifier, function, handle }`，平台入口是 `serialPlatformOpen/Close/Read/Write` | `main/uart/serial_port.h:18-56`；实现 `main/uart/uart_manager.c:174,570` |
| I2C HAL：`halI2cInit/halI2cSetSpeed/halI2cProbe/halI2cWrite/halI2cRead`，7 位地址 + 寄存器读写 | `hw/hal_i2c.h:9-32` |
| 传感器侧已有设备描述符，但只有一种总线：`sensorBusType_t { SENSOR_BUS_NONE, SENSOR_BUS_I2C }`、`busDevice_t { type, instance, address }`，且仅 `sensor_bus.c` 内部可见 | `main/sensors/sensor_dev.h:25-36`；`main/sensors/sensor_bus.c:1-8` |
| 唯一的既有能力位：`portConfigPort_t.invertSupported` | `main/config/port_config.h:84-92` |
| 共享输入表的唯一构建者：`int16_t input[INPUT_SOURCE_COUNT]` / `inputTableBuild()`；调用点只有 `mixerApply()` | `main/fc/input_table.c:28,165`；`main/control/mixer.c:180` |
| 唯一直接读通道原始值的例外：逻辑条件的 `RC_CHANNEL` 操作数 | `main/fc/logic_condition_engine.c:102-106`；`main/rx/rx.h:174` |
| 空速目前不在传感器总线内：MSP 空速 → `bridge/msp_to_crsf.c` → 遥测；`sensor_bus.h` 虽定义了 `SENSOR_PITOT_MSP = 6`，却没有 MSP 传输实现 | `main/sensors/sensor_bus.h:46,75`；`docs/fc/kernel-model.md:41` |

### 0.2 由此得出的规则

- 协议驱动只经 `uart_manager` / `serial_port` 访问串口，绝不直接调用
  `halUart*` 之外的平台 API。
- 传感器采样只经 `sensor_bus.h` 的 getter 发布；`input_table.c` 是唯一把
  "源"折叠进共享索引空间的地方。
- 逻辑条件是唯一允许绕过输入表读 `rxGetChannelValue()` 的路径，
  这是已记录在案的例外，不是新扩展面的先例。

---

## 1. iNav 溯源

| 本树概念 | iNav 参考（path:line） | 差异 |
|---|---|---|
| 设备描述符承载"总线种类 + 实例 + 地址" | `drivers/bus.h:184-195`（`busDevice_s`：`descriptorPtr` / `busType` / `flags` / `param` / `union { spi, i2c, ... }`） | reshape：本树 `sensor_dev.h:32-36` 只有 `type/instance/address`，且无 SPI/CAN 分支 |
| 描述符注册表 + 按总线分派 | `drivers/bus.h:210-223`（`__busdev_registry_start/end`、`BUSDEV_REGISTER`） | 未实现；本树用 `driver_registry.c` 的探测链，按传感器类别而非总线分派 |
| 传感器驱动是选择/读取函数指针的 vtable，与传输解耦（MSP 气压/空速即一例） | `drivers/pitotmeter/pitotmeter_msp.c:50-73`（`start` / `read` / `calculate`） | same 意图；本树的 MSP 空速仍走独立 `msp_sensor` 路径，尚未包成设备记录 |
| 传感器数据可经 MSP 注入并覆盖物理源（源可替换的先例） | `fc/fc_msp.c:3756-3775`（`MSP_SIMULATOR` 分支） | 本树无对应入口；HIL 规格承接 |
| 端口占用表：identifier / function / handle | `io/serial.h:111-115`（`serialPortUsage_t`） | same 形状；本树 `main/uart/serial_port.h:18-22` |

---

## 2. 与当前 `hal_*` 接口的差异

### 2.1 今天存在的

- `hal_uart.h` 只描述**一条串口的电气/格式参数**：波特率、数据位、校验、
  停止位、流控、RX/TX 反相、引脚。没有 FIFO 深度、DMA、半双工能力位。
- `hal_i2c.h` 只描述**一条 I2C 总线**：port/sda/scl/hz，读写都是
  "7 位地址 + 寄存器"。没有 SPI/CAN 对应物。
- 传感器设备记录 `busDevice_t` 已存在，但 `sensorBusType_t` 只有
  `SENSOR_BUS_I2C`，且该头文件按 `sensor_bus.c` 的私有实现处理
  （`sensor_bus.c:1-8` 注释明说 typed device records 保持文件内私有）。
- 能力查询只有一处：`portConfigPort_t.invertSupported`
  （`main/config/port_config.h:90`）。

### 2.2 缺的

| 缺项 | 后果 |
|---|---|
| 传输无关的设备描述符（uart/i2c/spi/can） | 新增 UART 传感器只能复制一条 `uartReadXxx()` 访问器，而不是注册设备 |
| FIFO 深度 / DMA / 半双工 / 反相 的可查询能力 | 上层无法在绑定前拒绝不成立的组合（例如把 SBUS 反相绑定到不支持反相的端口） |
| 统一的打开/读/写/关闭 vtable | `sensor_bus.c` 与 `msp_sensor` 各写一套时序 |
| MSP 空速的传输实现 | `SENSOR_PITOT_MSP` 是死 id：没有任何传输能把 MSP 帧送进 `sensor_bus` |

### 2.3 要加的

1. 新头文件 `main/sensors/sensor_transport.h`（L2，平台无关）：

   ```c
   typedef enum {
       SENSOR_TRANSPORT_NONE = 0,
       SENSOR_TRANSPORT_UART,
       SENSOR_TRANSPORT_I2C,
       SENSOR_TRANSPORT_SPI,
       SENSOR_TRANSPORT_CAN
   } sensorTransportKind_t;

   typedef struct {
       sensorTransportKind_t kind;
       uint32_t baud;              /* UART only; 0 otherwise */
       uint16_t fifoDepth;         /* bytes; 0 = unknown */
       bool supportsDma;
       bool supportsHalfDuplex;
       bool supportsInversion;
       int8_t pinRx;               /* -1 = unused */
       int8_t pinTx;               /* -1 = unused */
   } sensorTransportCaps_t;

   typedef struct {
       const char *name;
       sensorTransportCaps_t caps;
       bool (*open)(uint8_t instance, const sensorTransportCaps_t *caps);
       int  (*read)(uint8_t instance, uint8_t *buf, int maxLen, int timeoutMs);
       int  (*write)(uint8_t instance, const uint8_t *buf, int len);
       void (*close)(uint8_t instance);
   } sensorTransport_t;

   bool sensorTransportRegister(const sensorTransport_t *transport);
   const sensorTransport_t *sensorTransportFind(sensorTransportKind_t kind,
                                                uint8_t instance);
   bool sensorTransportCapabilities(sensorTransportKind_t kind,
                                    uint8_t instance,
                                    sensorTransportCaps_t *out);
   ```

2. `sensor_dev.h` 的 `busDevice_t` 扩展为 `{ kind, instance, address }`，
   `SENSOR_BUS_I2C` 保留为 `SENSOR_TRANSPORT_I2C` 的别名，
   I2C 路径行为不变。
3. `sensor_bus.c` 的探测改为"按 caps 选择传输 → 交给现有
   `driver_registry` 探测链"，调度时序（500 Hz IMU、50 Hz mag、
   10 Hz baro）不变。
4. MSP 空速计包成 `SENSOR_PITOT_MSP` 的 UART 传输设备，采样经
   `sensorBusGetPitot()` 发布；是否进控制环仍按
   `docs/fc/kernel-model.md` Q3 的裁定（不进）。
5. `input_table.c` 保持唯一折叠点；新模式代码不得直接调用
   `sensorTransport*` 读寄存器。

---

## 3. 能力查询字段

`sensorTransportCaps_t`，注册与查询共同使用；越界值使注册返回 `false`。

| 字段 | 类型 | 允许值 | 说明 |
|---|---|---|---|
| `kind` | `sensorTransportKind_t` | `NONE`=0 / `UART`=1 / `I2C`=2 / `SPI`=3 / `CAN`=4 | `NONE` 只用于"查询失败"的返回值，不可注册 |
| `baud` | `uint32_t` | UART：**1200..5000000**，0 表示未指定；非 UART 必须为 0 | 现有实例：MSP/IBUS 115200、CRSF 420000、SBUS 100000、GNSS 9600 |
| `fifoDepth` | `uint16_t` | **0..65535** 字节；0 = 未知 | C6 HP UART FIFO 128 B、LP UART 16 B 属于平台事实，由实现填写 |
| `supportsDma` | `bool` | `false` / `true` | 仅声明 UART/SPI 的 DMA 能力 |
| `supportsHalfDuplex` | `bool` | `false` / `true` | 单线 IBUS/ESC 链需要 true |
| `supportsInversion` | `bool` | `false` / `true` | SBUS 需要 true；现有 `portConfigPort_t.invertSupported` 是它的前身 |
| `pinRx` | `int8_t` | **-1..48**；-1 = 未使用 | 与 `TARGET_LP_UART_RX` 等宏同域 |
| `pinTx` | `int8_t` | **-1..48**；-1 = 未使用 | 只收链路（如 MSP 空速）填 -1 |

---

## 4. 验收方法

### 4.1 现有链路回归（必须继续通过）

构建（仓库约定命令，`docs/fc/03-interface-and-acceptance.md:427-429`）：

```bash
cmake -S test -B test/build
cmake --build test/build
```

`ibus_dual_endpoint_tests` 链接生产 slave/ESC/遥测/RC 模块与假 UART，
是当前"传输 + 协议 + 输出"最完整的集成证据：

```bash
./test/build/ibus_dual_endpoint_tests
```

期望尾部（已实测）：

```text
5 Tests 0 Failures 0 Ignored
OK
```

退出码 0。

### 4.2 传感器总线回归

```bash
ctest --test-dir test/build -R test_sensor_bus --output-on-failure
```

期望输出（已实测）：

```text
1/1 Test #30: test_sensor_bus ..................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 1
```

### 4.3 传输契约测试（实现时新增）

测试文件 `test/spec/test_sensor_transport.c`，目标
`test_sensor_transport`：

1. 注册一个假 UART 传输，`caps = { UART, 115200, 128, false, false, true, 4, -1 }`。
2. 断言 `sensorTransportFind(UART, 0)` 返回该传输，
   `sensorTransportCapabilities()` 逐字段回读一致。
3. 注册 `kind = NONE` 或 `kind = SPI` 但 `baud != 0` 的记录返回 `false`。
4. 未注册的 `(kind, instance)` 查询返回 `false`，输出结构不被改动。

命令：

```bash
cmake --build test/build --target test_sensor_transport
./test/build/test_sensor_transport
```

期望尾部（Unity，退出码 0）：

```text
OK
```

### 4.4 不得声称的部分

真实 UART 传感器（MSP 空速计固件、富斯链上的气压计）的端到端读数
尚未在台架验证。本规格只要求上面三条命令通过，不把硬件可用性算作
规格完成的证据。
