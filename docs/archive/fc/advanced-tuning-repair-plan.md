> Historical record. Superseded; not a current source.

# Advanced Tuning 配置面修复方案

Status: **superseded** 2026-11-17 by `.sisyphus/plans/fc-control-config-geozone-remediation.md` (Workstream G/Task 3).
The geozone-deletion sections of this document are void: geozone is implemented
from the official iNav 8.0.0 tag, `rx_map_0..3` are removed, and old blobs are
rejected instead of migrated. Earlier status line: proposal, not implemented
Date: 2026-11-17
Scope: `FC_C6_GY87` / `FC_S3_GY87` 的 Advanced Tuning 配置面
Reference: iNav 8.0.0 (`/home/felix/Downloads/inav`) 与 iNav Configurator 8.0.1
(`/home/felix/Downloads/inav-configurator`, tag `8.0.1`)

## 1. 问题

Configurator 8.0.1 `Advanced Tuning` 页面通过 101 个 `data-setting`
字段加载设置：

- `MSP2_COMMON_SETTING_INFO` (0x1007) 按名称取类型、index、min/max 和
  enum 名称；
- `MSPV2_SETTING` (0x1003) 按 index 读值；
- `MSPV2_SET_SETTING` (0x1004) 按 index 写值；
- 最后 `MSP_EEPROM_WRITE` + `MSP_SET_REBOOT`。

当前项目有两个不同性质的问题：

1. **无源发明**：7 个 `geozone_*` 参数、index 1036..1042、
   `geozone_` 检查器豁免，没有 iNav 8.0 源码、feature、消费者或 MSP 支持。
2. **真实 iNav 配置面的枚举缺口**：多个 iNav `MODE_LOOKUP` 参数没有
   `paramEnum` 绑定，Configurator 只能显示数字 index。

本方案只修复这两类问题，不新增导航行为。

## 2. 判定原则

- 参数名、index、默认值、范围、枚举名必须有 iNav 8.0 源码依据。
- `param_inav_index.c` 是本项目映射表，不能反过来证明 iNav 存在该设置。
- Configurator 页面存在某字段，不等于固件必须实现该字段。
- 无消费者、无 feature、无 MSP 支持的参数不能标成“项目扩展”保留在
  iNav 兼容面；要么删除，要么走显式扩展流程，不能伪装成 iNav 设置。
- “扩展”必须同时具备：明确记录、capability 查询、运行时消费者、
  Configurator/CLI/MSP 行为。仅有一个参数名不构成扩展。

## 3. P0：删除发明出来的 Geozone 参数

### 3.1 删除清单

从 `main/config/param_defaults.c` 删除：

- `geozone_detection_distance`
- `geozone_avoid_altitude_range`
- `geozone_mr_stop_distance`
- `geozone_safe_altitude_distance`
- `geozone_no_way_home_action`
- `geozone_safehome_zone_action`
- `geozone_safehome_as_inclusive`

从 `main/config/param_inav_index.c` 删除 index `1036..1042` 的 7 行。

从 `main/config/pg_registry.c` 的 `advanced_tuning_compat` 分组删除这 7
个名字。

### 3.2 检查器修复

`tools/param_inav_index_check.py` 删除：

```python
if name not in known and not name.startswith("geozone_"):
```

改为对所有名字统一执行：

```python
if name not in known:
    problems.append(f"{name!r} is not a setting in settings.yaml")
```

同时补一个回归断言：`geozone` 重新出现在参数表或 index 表时必须失败。

### 3.3 Configurator 页面

Configurator 8.0.1 的 `GeozoneSettings` 区块由 `FEATURE_GEOZONE` 控制。
当前目标没有该 feature，区块本来就不显示。删除固件参数后：

- 不允许新增 `FEATURE_GEOZONE` 占位；
- 不允许伪造 `MSP2_INAV_GEOZONE` / `MSP2_INAV_SET_GEOZONE`；
- 不修改上游 Configurator 页面；
- 未来若确实要做 Geozone，必须另立方案，按显式扩展实现 MSP、
  capability、存储和消费者。

## 4. P0：存储迁移

Geozone 参数位于参数表尾部、`failsafe_channel` 之前。直接删除会让其后
的所有参数 index 左移 7 位，旧 blob 中的 failsafe、MAG、GPS、
`nav_position_timeout`、`servo_lpf_hz` 会被错误映射。

### 4.1 版本

- `STORAGE_VERSION` 31 -> 32。
- 新增 `STORAGE_VERSION_V31 31`。
- 旧 v32 逻辑不适用；重新保存后写入 v32。
- v31 及更早仍可加载。

### 4.2 迁移规则

Geozone 参数从 v27 开始存在，因此：

- v27..v31：删除 7 个 `geozone_*` 行，之后的旧行 index 减 7。
- v26 及更早：没有 Geozone 行，按现有规则迁移，不额外减 7。

`storedParamIndex()` 增加一个删除运行：

- 完整构建（存在 `failsafe_channel`）：anchor `failsafe_channel`，count 7；
- reduced build（无 `failsafe_channel`，Geozone 后直接是 `mag_declination`）：
  anchor `mag_declination`，count 7。

实现时必须避免 `anchor < 0` 直接返回 `storedRow` 导致 reduced build
不迁移；按实际存在的 anchor 选择一条运行。

### 4.3 必须保持的值

迁移测试必须证明以下旧值在删除 Geozone 后仍落到同名参数：

- `failsafe_channel`
- `failsafe_min`
- `failsafe_max`
- `failsafe_min_rx2`
- `failsafe_max_rx2`
- `mag_declination`
- `magzero_x` / `maggain_x`
- `gps_min_sats`
- `nav_position_timeout`
- `servo_lpf_hz`

Geozone 的值按删除处理，不迁移；这是移除无源配置面的预期结果。

## 5. P1：补齐真实 iNav 枚举名

以下参数在 iNav 8.0 是 `MODE_LOOKUP`，项目需要新增 `paramEnum_t`
并在 `s_enumBindings[]` 绑定。名称与顺序必须逐字来自 iNav 8.0
`src/main/fc/settings.yaml`。

| 参数 | iNav 枚举名 |
|---|---|
| `nav_user_control_mode` | `ATTI`, `CRUISE` |
| `nav_mc_althold_throttle` | `STICK`, `MID_STICK`, `HOVER` |
| `nav_rth_trackback_mode` | `OFF`, `ON`, `FS` |
| `safehome_usage_mode` | `OFF`, `RTH`, `RTH_FS` |
| `nav_overrides_motor_stop` | `OFF_ALWAYS`, `OFF`, `AUTO_ONLY`, `ALL_NAV` |
| `nav_fw_wp_turn_smoothing` | `OFF`, `ON`, `ON-CUT` |
| `nav_wp_mission_restart` | `START`, `RESUME`, `SWITCH` |

以下布尔参数在 iNav CLI 中显示 `OFF/ON`，项目补 `s_offOnEnum` 绑定：

- `nav_fw_allow_manual_thr_increase`
- `nav_fw_soaring_motor_stop`
- `nav_mc_wp_slowdown`
- `nav_rth_climb_ignore_emerg`
- `nav_rth_tail_first`
- `nav_wp_load_on_boot`

`nav_fw_launch_wiggle_to_wake_idle` 在 iNav 8.0 是 uint8 0..2，没有
lookup table；保持数字选择，不补造枚举名。

## 6. 测试

### 6.1 Host

- `test_param_defaults`: 参数数量、顺序、默认值；确认 7 个 Geozone 名字
  不存在。
- `test_storage`:
  - v31 blob 加载后，Geozone 被丢弃；
  - `failsafe_*`、MAG、GPS、`nav_position_timeout`、`servo_lpf_hz`
    保持原值；
  - v26 blob 不受 Geozone 偏移影响；
  - 新保存为 v32。
- `test_console` / `test_msp_fc`:
  - 7 个 select 的 `MSP2_COMMON_SETTING_INFO` 返回 `MODE_LOOKUP`；
  - 枚举名与上表一致；
  - 布尔设置返回 `OFF/ON`；
  - 写入后回读名称不变。
- `param_inav_index`:
  - `1036..1042` 不存在；
  - 所有 index 行都能在 iNav 8.0 settings 中找到；
  - `geozone` 检查器无豁免。

### 6.2 Build / bench

- `FC_C6_GY87` 构建通过。
- `FC_S3_GY87` 构建通过（至少编译）。
- Configurator 8.0.1 连接：
  - Advanced Tuning 页面无 Geozone 区块；
  - 上述 7 个 select 显示枚举名而不是 0..N；
  - 保存后重启，值保持；
  - 旧 v31 配置升级后，非 Geozone 参数保持。

## 7. 不做

- 不新增 Geozone feature、MSP 命令、存储块或运行时逻辑。
- 不把缺失的 iNav nav 设置补成空壳。
- 不为 Configurator 页面里存在但固件无依据的字段造默认值。
- 不修改 iNav 上游 Configurator。

## 8. 验收

- `rg -n 'geozone_' main test tools docs` 只允许本方案文档中的历史说明，
  不允许代码/表/mapping/checker 豁免。
- `param_inav_index_check.py` 通过且没有 `geozone_` 特例。
- Host 测试全部通过。
- v31 -> v32 存储迁移测试通过，非 Geozone 参数无漂移。
- Configurator Advanced Tuning 页面加载、保存、重启回读通过。
