# ESP32-C6 / BLE + WiFi RF bring-up

Date: 2026-11-11
Target: **C6 bench board** — `ESP32-C6FH4 (QFN32)`, rev v0.2, in-package 4 MiB
flash, 40 MHz XTAL, USB-Serial/JTAG console, base MAC `7c:0c:5f:d0:82:c8`.
Purpose: 确认 C6 的 BLE 与 WiFi 硬件通路可用。**不含**连接业务、吞吐或共存测试。

## 方法与构建

使用 ESP-IDF v5.5.6 官方示例，复制到 `/tmp/opencode/c6_rf_test/` 构建，不修改仓库：

| 功能 | 示例 |
|---|---|
| BLE | `examples/bluetooth/nimble/bleprph` |
| WiFi | `examples/wifi/scan` |

两个工程共用的覆盖配置：

| Symbol | Value |
|---|---|
| `CONFIG_IDF_TARGET` | `"esp32c6"` |
| `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG` | `y` |
| `CONFIG_ESPTOOLPY_FLASHSIZE_4MB` | `y` |
| `CONFIG_PARTITION_TABLE_SINGLE_APP_LARGE` | `y`（factory `0x177000` = 1.5 MiB） |

烧录：`idf.py -p /dev/ttyACM0 -b 115200 flash`，两次均 `Hash of data verified`。
bootloader 日志：`SPI Speed 80MHz`、`SPI Mode DIO`、`SPI Flash Size : 4MB`、
`cpu freq: 160000000 Hz`。

固件体积：

| 示例 | binary | 分区余量 |
|---|---:|---:|
| `bleprph` | `0xa17c0` = 661,952 B | 57% |
| `scan` | `0xcd730` = 842,544 B | 45% |

## BLE 结果

```text
I (178) BLE_INIT: Using main XTAL as clock source, chip ver: 2
I (178) BLE_INIT: ble controller commit:[acd9a26]
I (188) BLE_INIT: Bluetooth MAC: 7c:0c:5f:d0:82:ca
I (188) phy_init: phy_version 345,552b044,Jul 14 2026,10:37:00
I (238) phy: libbtbb version: e4897a5, Jul 14 2026, 10:37:04
I (248) NimBLE_BLE_PRPH: BLE Host Task Started
I (248) NimBLE: Device Address: 7c:0c:5f:d0:82:ca
I (248) NimBLE: GAP procedure initiated: extended advertise; instance=0
```

判定：BLE controller、PHY、NimBLE host 均初始化成功，设备进入扩展广播，
设备名 `nimble-bleprph`。

## WiFi 结果

```text
I (215) pp: pp rom version: 5b8dcfa
I (215) net80211: net80211 rom version: 5b8dcfa
I (225) wifi:wifi driver task: 40829c04, prio:23, stack:6656, core=0
I (225) wifi:wifi firmware version: c6dceae
I (225) wifi:mac_version:HAL_MAC_ESP32AX_761,ut_version:N, band mode:0x1
I (285) wifi:11ax coex: WDEVAX_PTI0(0x000a00a0), WDEVAX_PTI1(0x000052ba).
I (285) wifi:mode : sta (7c:0c:5f:d0:82:c8)
I (2785) scan: Total APs scanned = 8, actual AP number ap_info holds = 8
```

扫描到 8 个 AP：

| SSID | RSSI | Channel | Authmode |
|---|---:|---:|---|
| TP-LINK_1 | −47 | 1 | WPA/WPA2-PSK |
| CU_APcS | −51 | 11 | WPA/WPA2-PSK |
| Tenda_0BAB90 | −66 | 3 | WPA/WPA2-PSK |
| 201 | −68 | 11 | WPA/WPA2-PSK |
| FAST_11AF | −76 | 6 | WPA/WPA2-PSK |
| TFTSZF2TO3 | −79 | 11 | WPA2-PSK |
| iQOO 7 | −85 | 1 | WPA2-PSK |
| CMCC-xmKG | −87 | 11 | WPA/WPA2-PSK |

判定：WiFi 驱动与 PHY 初始化成功，`11ax coex` 表明 Wi-Fi 6 (802.11ax) 生效，
主动扫描与接收正常。

## 结论

**至少 ESP32-C6 的 BLE 与 WiFi 硬件通路已确认可用。** 本记录只覆盖上电、
初始化、广播/扫描这一层；下面的项目未测，不得据此外推。

## 未验证

- BLE 实际连接、GATT 读写、吞吐、断连重连（本机无蓝牙适配器，`bluetoothd` inactive）。
- WiFi STA 连接、DHCP、ping/TCP 吞吐、重连。
- 发射功率、作用距离、供电余量（WiFi 峰值电流）。
- FC + RF 共存对 250 Hz/100 Hz 环、I2C 与 PWM 的影响。
- ESP32-S3 未测试。

## 现场状态

- 测试后板子运行 `scan` 示例；按用户决定不恢复 FC 固件，由后续正常构建覆盖。
- flash 备份未成功：`esptool read_flash` 多次报 `Corrupt data` /
  `Packet content transfer stopped`（921600、460800、115200、`--no-stub` 均失败）。
  恢复依赖 `build_fc/` 重新构建。
- `phy_init` 分区被 WiFi 示例写入射频校准数据；NVS 未被主动擦除。
- 临时工程与日志：`/tmp/opencode/c6_rf_test/`（重启后消失）。

## 复现

```sh
. $IDF_PATH/export.sh
cp -r $IDF_PATH/examples/bluetooth/nimble/bleprph /tmp/rf_ble
cd /tmp/rf_ble
# sdkconfig.defaults 追加：
#   CONFIG_IDF_TARGET="esp32c6"
#   CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y
#   CONFIG_ESPTOOLPY_FLASHSIZE_4MB=y
#   CONFIG_PARTITION_TABLE_SINGLE_APP_LARGE=y
idf.py set-target esp32c6
idf.py -p /dev/ttyACM0 -b 115200 flash
```

WiFi 用 `examples/wifi/scan`，步骤相同。
