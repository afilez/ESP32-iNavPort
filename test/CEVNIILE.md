# Sensor Converter — 单元测试基建

## OVERVIEW
基于 **Ceedling + Unity** 的嵌入式C单元测试框架。支持在任意 x86/Linux 环境运行所有纯逻辑模块测试，通过 Mock 拦截平台层调用。

## DIRECTORY STRUCTURE
```
sensor_converter/
├── test/                          # 测试根目录
│   ├── Cevnile.rockspec           # Ceedling 构建配置 (Rockspec)
│   ├── Cevnile.yml                # Cevnile 配置 (测试项目设置)
│   ├── spec/                      # 测试规范文件
│   │   ├── test_msp_protocol.c    # MSP 协议测试
│   │   ├── test_msp_sensor.c      # MSP 传感器测试
│   │   ├── test_crsf_protocol.c   # CRSF 协议测试
│   │   ├── test_ibus_protocol.c   # IBUS 协议测试
│   │   ├── test_bridge.c          # 桥接模块测试
│   │   └── mocks/                 # Mock 头文件
│   │       └── hal_uart.h         # UART HAL Mock
│   └── helpers/                   # 测试辅助函数
│       └── test_helpers.h
├── main/                          # 源文件 (保持不变)
│   └── ...
└── ...
```

## WHY CEVNIILE + UNITY
| 特性 | Cevnile | Check |
|------|---------|-------|
| Mock 自动生成 | ✅ 自动 | ❌ 手动 |
| 平台抽象 | ✅ 内置 | ⚠️ 需要 setup 脚本 |
| 跨平台测试 | ✅ Ruby 依赖 | ✅ 无依赖 |
| 嵌入式集成 | ✅ 原生 | ❌ 通用框架 |
| 测试报告 | ✅ HTML/JUnit | ⚠️ XML 仅 |

## TEST MODULES & COVERAGE

### 1. MSP Protocol (`test_msp_protocol.c`)

| 测试项 | 说明 | 断言 |
|--------|------|------|
| `test_parse_v1_header_idle_state` | 初始状态 | `state == MSP_STATE_IDLE` |
| `test_parse_v1_header_magic` | 收到 `$` 魔法字节 | `state == MSP_STATE_HEADER_SIZE` |
| `test_parse_v1_header_skip` | 收到无效头/跳过 | `state == MSP_STATE_IDLE` |
| `test_parse_v1_body_checksum` | 完整 v1 帧解析 | `state == MSP_STATE_CHECKSUM_START` |
| `test_parse_v1_body_invalid_checksum` | 校验和失败 | `state == MSP_STATE_IDLE` |
| `test_parse_v2_header_length` | v2 长度编码 | `state == MSP_STATE_HEADER_LENGTH` |
| `test_parse_v2_over_v1` | v2 over v1 | `state == MSP_STATE_HEADER_V2_OVER_V1` |
| `test_parse_packet_reset` | 重置状态机 | `size == 0, payload == NULL` |
| `test_parse_command_received` | 命令读取状态 | `cmd == MSP_READ` |
| `test_parse_error_recovery` | 错误恢复 | 状态回到 `IDLE` |

### 2. MSP Sensor (`test_msp_sensor.c`)

| 测试项 | 说明 | 断言 |
|--------|------|------|
| `test_sensor_parse_valid_frame` | 有效帧解析 | `airspeed > 0` |
| `test_sensor_parse_invalid_frame` | 无效帧 | `airspeed == 0, valid == false` |
| `test_sensor_parse_mismatched_types` | 类型不匹配 | `airspeed == 0` |
| `test_sensor_parse_mismatched_lengths` | 长度不匹配 | `airspeed == 0` |
| `test_sensor_parse_partial_frame` | 不完整帧 | `airspeed == 0` |

### 3. CRSF Protocol (`test_crsf_protocol.c`)

| 测试项 | 说明 | 断言 |
|--------|------|------|
| `test_crc8_dvbs2_single_byte` | 单字节 CRC | 已知值匹配 |
| `test_crc8_dvbs2_known_values` | 经典已知值 | 多测试值 |
| `test_crc8_dvbs2_all_zeroes` | 全零 | 已知结果 |
| `test_parse_rc_frame` | 解析 RC 帧 | 16 通道值正确 |
| `test_parse_gps_frame` | 解析 GPS 帧 | 经纬度正确 |
| `test_parse_frame_invalid_crc` | 无效 CRC | 不处理帧 |
| `test_parse_frame_sync_byte` | 帧同步 | 帧类型被识别 |

### 4. IBUS Protocol (`test_ibus_protocol.c`)

| 测试项 | 说明 | 断言 |
|--------|------|------|
| `test_ibus_checksum` | 校验和计算 | `result == 0xFFFF - sum` |
| `test_send_discover` | 发现命令帧 | 帧长度/内容正确 |
| `test_send_type` | 类型命令帧 | 帧长度/内容正确 |
| `test_send_measurement` | 测量命令帧 | 帧长度/内容正确 |
| `test_send_measurement_with_zero` | 零值测量 | 不报错 |

### 5. Bridge (`test_bridge.c`)

| 测试项 | 说明 | 断言 |
|--------|------|------|
| `test_bridge_initialize` | 初始化 | 状态有效 |
| `test_bridge_valid_reading` | 有效读数 | `valid == true` |
| `test_bridge_invalid_reading` | 无效读数 | `valid == false` |
| `test_bridge_zero_airspeed` | 零空速 | `valid == false` |

## MOCK SETUP

### UART HAL Mock (`mock_hal_uart.h`)
```c
#include "hal_uart.h"
#include "unity.h"

// Mock 接口
void halUartInit(int num, int baud, int tx_pin, int rx_pin);
int  halUartWrite(int num, const uint8_t *data, int len);
int  halUartRead(int num, uint8_t *buffer, int len, int timeout_ms);

// 测试接口
extern int  mock_halUartWrite_count;
extern int  mock_halUartRead_count;

void MockHalUart_Init(void);