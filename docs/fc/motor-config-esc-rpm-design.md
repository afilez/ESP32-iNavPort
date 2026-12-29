# 电机配置暴露与 ESC RPM 换算对齐方案

状态：**已实现（2026-12-25；2026-12-29 标注文档状态）**。本文件保留为方案/设计
记录；当前行为契约见 `docs/fc/components/o2-mixer.md` §4.5、`p1-msp-fc.md`、
`c1-param-table.md`、`c2-storage.md` 与 `surface-matrix.md`。下文 §1 的
“尚未实现”及 §4.1 的 `PARAM_TABLE_VERSION 15 / STORAGE_VERSION 35` 是实施前
的旧基线；当前为参数表 version 18 / storage 39（387 行），`motor_poles` 行号
385、`servo_protocol` 386、`report_cell_voltage` 387。旧 blob 无迁移，按现行
storage 策略整体拒绝。

基准：

- iNav 8.0.0：`tools/reference/inav`（`CMakeLists.txt:54`，HEAD `87c503bce`）
- Configurator 8.0.1：`tools/reference/inav-configurator`（tag `8.0.1`，HEAD `6f3b20f`）

适用目标：`FC_C6_GY87`、`FC_S3_GY87`（共享 `main/` 逻辑）。

## 1. 问题

Configurator Outputs 页通过通用 MSP Setting API 读取以下四个 setting：

- `motorstop_on_low`：低油门时停止电机
- `throttle_idle`：怠速油门值（%）
- `throttle_scale`：油门缩放
- `motor_poles`：电机极数（磁铁数量）

当前项目存在三类缺口：

1. `motorstop_on_low`、`throttle_idle`、`throttle_scale` 是 PG 字段（分别为 mixer profile / battery profile），但没有通过 `MSP2_COMMON_SETTING_INFO` / `MSPV2_SETTING` / `MSP2_COMMON_SET_SETTING` 暴露；Configurator 的 `Settings` 层在 setting 不存在时移除对应控件。
2. `motor_poles` 既没有持久化字段，也没有运行时消费者；`main/sensors/esc_sensor.c` 固定使用 14 极（7 对极）计算 ERPM → RPM。
3. 项目的 mixer 尚未实现 iNav 的 `motorstop_on_low` / `throttle_idle` / `throttle_scale` 运行时语义；仅补 MSP 暴露会造成“能显示、能保存，但行为不生效”。

## 2. iNav 权威契约

| setting | iNav 属主字段 | 类型 | Section | 范围/默认 | 运行时语义 |
|---|---|---|---|---|---|
| `motor_poles` | `motorConfig_t.motorPoleCount` | `VAR_UINT8` | `MASTER_VALUE` | `4..255`，默认 `14` | 计算 RPM 时除数为 `motor_poles / 2` |
| `throttle_idle` | `batteryProfile_t.motor.throttleIdle` | `VAR_FLOAT` | `BATTERY_CONFIG_VALUE` | `0..30`，默认 `8` | `min_command + (max_throttle - min_command) * throttle_idle / 100` |
| `throttle_scale` | `batteryProfile_t.motor.throttleScale` | `VAR_FLOAT` | `BATTERY_CONFIG_VALUE` | `0..1`，默认 `1.0` | 在手动非 3D 路径围绕 `throttle_idle` 缩放油门 |
| `motorstop_on_low` | `mixerProfile_t.mixer_config.motorstopOnLow` | `VAR_UINT8`，`MODE_LOOKUP` (`OFF`/`ON`) | `MIXER_CONFIG_VALUE` | 默认 `0` | 低油门停止时输出 stop 值；关闭时输出 idle 值 |

对应 iNav 源码：

- `src/main/fc/settings.yaml:1000-1005`：`motor_poles`
- `src/main/fc/settings.yaml:1260-1271`：`throttle_scale`、`throttle_idle`
- `src/main/fc/settings.yaml:1402-1406`：`motorstop_on_low`
- `src/main/flight/mixer.c:110-117`：`getThrottleIdleValue()`
- `src/main/flight/mixer.c:142-144`：`ifMotorstopFeatureEnabled()`
- `src/main/flight/mixer.c:242-268`：停止/怠速输出选择
- `src/main/flight/mixer.c:595-605`：手动非 3D 路径的 `throttle_idle` 与 `throttle_scale`
- `src/main/sensors/esc_sensor.c:148-150`：`computeRpm()`

iNav 的 RPM 公式为：

```text
RPM = lrintf(raw_erpm * 100.0f / (motor_poles / 2))
```

其中 `motor_poles` 是磁极数，不是极对数；`motor_poles / 2` 才是极对数。

## 3. 单一属主设计

不得把这些设置重复加入 C1 参数表或维护第二份运行时副本：

| 设置 | 持久化属主 | 变更方式 |
|---|---|---|
| `motor_poles` | C1 参数表新增一行（master setting） | `paramBind()` 到电机配置所有者；`esc_sensor.c` 通过 getter 读取 |
| `throttle_idle` | `batteryProfiles[current_battery_profile_index].motor.throttleIdle`（PG 11 已有字段） | 通过 MSP setting 适配层读写当前 battery profile |
| `throttle_scale` | `batteryProfiles[current_battery_profile_index].motor.throttleScale`（PG 11 已有字段） | 同上 |
| `motorstop_on_low` | `mixerProfiles[current_mixer_profile_index].mixer_config.motorstopOnLow`（PG 20 已有字段） | 通过 MSP setting 适配层读写当前 mixer profile；CLI/MSP 0x2011 写同一字段 |

明确不采用：

- 不把 `throttle_idle` / `throttle_scale` / `motorstop_on_low` 复制进 C1 全局参数表；它们本身是 profile-scoped setting。
- 不在 `esc_sensor.c` 里再绑定一次 `motor_poles`；只允许一个所有者执行 `paramBind("motor_poles", ...)`。
- 不在 IBUS 遥测层再次按极数换算 RPM；极数换算只发生在 ESC_SENSOR 解码层。

## 4. 具体改动边界

### 4.1 `motor_poles` 持久化与所有权

1. `main/config/param_defaults.c` 末尾追加一行：

   ```c
   { "motor_poles", PARAM_DEF_U8, 14, 4, 255, "-" },
   ```

   参数表保持 append-only，不插入中段。

2. `main/config/param_inav_index.c` 增加 `motor_poles` 的官方 iNav index 映射；必须通过 `tools/param_inav_index_check.py` 核对，不凭猜测填写。

3. `main/config/pg_registry.c` 在末尾新增一个本地 tail group（下一可用 id；当前尾部为 2036），token 为 `motor_poles`。不能直接并入已有 2017 `motor_control` 组，否则会因参数位置不连续违反 `pgRegistryParamRange()` 的连续区间约束。

4. 由一个明确的 motor 参数所有者执行一次 generation-guarded `paramBind("motor_poles", &s_motorPoles)`，提供 `uint8_t` getter（默认可在 `main/fc/legacy_config.c` 的 motor 参数所有者中实现，或新建很小的 motor-config 所有者；实现时只选一种）。`esc_sensor.c` 对 getter 使用 weak 引用；reduced host target 没有所有者时回退默认值 `14`。

5. 版本影响：
   - 当前参数表为 `PARAM_TABLE_VERSION 15`、`STORAGE_VERSION 35`；
   - 追加一行后同步更新参数表版本与存储版本，并更新 `docs/fc/components/c1-param-table.md`、`c2-storage.md`、`docs/fc/fix-list.md` 等记录；
   - 按项目现行策略，旧存储 blob 整体失效、无迁移路径。实现前必须明确接受该影响；若必须保留旧配置，需要先单独设计迁移，不在本方案内隐式兼容。

### 4.2 MSP Setting 适配层

在 `main/protocol/msp/msp_fc.c` 扩展现有 virtual setting 机制，使以下名字可被 `MSP2_COMMON_SETTING_INFO`、`MSP2_COMMON_SETTING`、`MSP2_COMMON_SET_SETTING` 解析：

- `throttle_idle`：`VAR_FLOAT`，section `BATTERY_CONFIG_VALUE`，返回当前 battery profile 与 profile 数量；读写当前 profile 的 `motor.throttleIdle`
- `throttle_scale`：`VAR_FLOAT`，section `BATTERY_CONFIG_VALUE`；读写当前 profile 的 `motor.throttleScale`
- `motorstop_on_low`：`VAR_UINT8`，`MODE_LOOKUP` (`OFF`/`ON`)，section `MIXER_CONFIG_VALUE`；读写当前 mixer profile 的 `mixer_config.motorstopOnLow`
- `motor_poles` 由新增 C1 行自动暴露为 `VAR_UINT8` / `MASTER_VALUE`

实现要求：

1. 扩展 `mspVirtualSetting_t` 表达能力：
   - name、index、value type、section、min/max、enum/lookup 表、当前 profile index/count、getter/setter（或等价访问器）；
   - `throttle_idle` / `throttle_scale` 的 getter/setter 必须访问 `batteryProfiles[currentBatteryProfileIndex()]`，不能读静态副本；
   - `motorstop_on_low` 的 getter/setter 访问 `mixerProfiles[currentMixerProfileIndex()].mixer_config.motorstopOnLow`。

2. `MSP2_COMMON_SETTING_INFO` 必须返回：
   - `throttle_idle`：type `5`（iNav `VAR_FLOAT`）、section `24`（`BATTERY_CONFIG_VALUE = 3 << 3`）、min `0`、max `30`、当前 battery profile index 和 `MAX_BATTERY_PROFILE_COUNT`、4 字节 IEEE-754 little-endian 当前值；
   - `throttle_scale`：type `5`、section `24`、min `0`、max `1`、当前 battery profile、4 字节 float 当前值；
   - `motorstop_on_low`：type `0`（VAR_UINT8）、section `32`（`MIXER_CONFIG_VALUE = 4 << 3`）、mode `MODE_LOOKUP`（`0x40`）、lookup `OFF`/`ON`、当前 mixer profile index 和 `MAX_MIXER_PROFILE_COUNT`、1 字节值；
   - `motor_poles`：由 C1 行返回 type `0`、section `0`（MASTER_VALUE）、min `4`、max `255`、1 字节值，以及正确的官方 iNav index；
   - 当前项目 `msp_fc.c` 对所有 setting 硬编码 section `0`（`MSP_SETTING_SECTION_MASTER`），实现时必须补齐 section 常量与 profile 信息，否则不满足 iNav 的 `MSP2_COMMON_SETTING_INFO` 契约。

3. 协议编码：
   - 项目当前 `paramWireSize()` / `paramSettingType()` 没有 `VAR_FLOAT` 映射，不能把 `throttle_idle` / `throttle_scale` 以 U32/Q16 形式暴露，否则 Configurator 会按整数 uint32 解析；
   - 为 virtual setting 增加 float wire type 支持：读返回 4 字节小端 IEEE-754，写接受 4 字节小端 float 并做范围校验，INFO 的 type/min/max/profile 字段按 iNav 契约返回。

4. 读写路径优先级：
   - `virtualSettingRequest()` 先匹配 virtual name/index，再落到 C1 参数表；所有名字和 index 必须稳定且不冲突；
   - Configurator 保存 Outputs 页时使用 `MSP2_COMMON_SET_SETTING`，随后 `MSP_EEPROM_WRITE` 持久化现有 PG 11 / PG 20 与 C1；不得只更新 RAM 而绕过存储块。

5. CLI 一致性：
   - `motor_poles` 由 C1 参数自动支持 `get`/`set`/`dump`/`diff`；
   - `motorstop_on_low` 已有 CLI 特殊解析，保留但与 MSP 写同一字段；
   - 为 `throttle_idle` / `throttle_scale` 增加同名 CLI setting 读写当前 battery profile，避免出现 Configurator 可改、CLI 不可改的分裂契约；
   - `throttle_idle` 的默认值从当前项目 `15.0f` 调整为 iNav 的 `8.0f`（`batteryProfilesReset` / PG reset 默认值），`throttle_scale` 保持 `1.0f`。

### 4.3 Mixer 运行时语义

在 `main/control/mixer.c` 中按 iNav 语义接入，不得在实时路径调用 `paramGet()` 扫参数表：

1. `throttle_idle`：
   - `getThrottleIdleValue()` 使用当前 battery profile 的 `batteryProfiles[idx].motor.throttleIdle`、当前绑定的 `min_command` / `max_throttle`；
   - 默认 8%；结果按整数微秒计算并保持 iNav 的截断/钳位边界；
   - 手动非 3D 路径的 `throttleRangeMin` 使用 `getThrottleIdleValue()`，不再直接使用 `min_command`；
   - 注意 PG 字段可能被 MSP/CLI 直接修改，缓存刷新不能只依赖 C1 `paramChangeCount()`：应同时比较 battery profile index 与 `throttleIdle` 位模式，或直接读取该 PG 字段（O(1)，不是参数表扫描）。

2. `throttle_scale`：
   - 删除 `main/fc/input_table.c` 中围绕 0/1500 的油门缩放；`INPUT_STABILIZED_THROTTLE` 恢复为 iNav 的原始 ±500 输入；
   - 在 `mixer.c` 手动非 3D 路径按 iNav 公式围绕 `throttle_idle` 缩放：

     ```text
     throttleRangeMin = throttleIdleValue
     throttleRangeMax = max_throttle
     mixerThrottleCommand =
         throttleRangeMin + (throttleCommand - throttleRangeMin) * throttleScale
     ```

   - 使用现有浮点位模式转 Q16 的整数工具处理 `batteryProfiles[idx].motor.throttleScale`，热路径不引入 soft-float；
   - 3D / reversible 路径保持现有 deadband 逻辑，不把非 3D 的缩放公式套到 reversible 分支。

3. `motorstop_on_low`：
   - 运行时读取当前 mixer profile 的 `mixer_config.motorstopOnLow`；
   - 区分“解锁状态下的低油门停止/怠速”与“停桨/未解锁输出”：
     - 未解锁输出继续使用 disarmed stop 值（iNav `motorZeroCommand`：3D 为 neutral，非 3D 为 `min_command`）；
     - 解锁但处于 motor stop 状态时：`motorstop_on_low = ON` 输出停止值，`OFF` 输出 `throttle_idle` 值；
   - 手动非 3D 路径低油门（低于 `throttle_idle`）必须产生 iNav 对应结果，而不是当前固定输出 `min_command`；
   - 保留现有 `nav_overrides_motor_stop`、`failsafe`、autoland/launch 的显式 throttle 路径；若需要完整复刻 iNav `getMotorStatus()` 的 AIRMODE / 固定翼 / navigation 覆盖规则，应在 mixer 中集中实现该状态判定并补充对应测试，不得在各消费者重复判断；
   - `MSP2_INAV_SET_MIXER (0x2011)`、virtual MSP setting、CLI 三个写路径必须刷新 mixer 的运行时读取状态或令其下一次读取即时生效。

### 4.4 ESC_SENSOR 与 IBUS 遥测

1. `main/sensors/esc_sensor.c`：
   - 删除固定 `ESC_MOTOR_POLES 14u` / `ESC_POLE_PAIRS` 作为唯一计算依据；
   - 从 motor 参数所有者读取 `motor_poles`（默认 14）；
   - 保持现有 `ERPM_PER_LSB = 100`、帧 CRC、字节 7..8 解析、`dataAge` 与听写状态机不变；
   - `computeRpm()` 使用 `motor_poles / 2`，并保留与 iNav 相同的四舍五入语义；补齐 4、6、10、12、14、16 极测试和边界值测试；
   - `escSensorData_t.rpm` 的单位明确为机械 RPM（不改成 eRPM）。

2. `main/bridge/ibus_telemetry.c`：
   - 保持 `rpmValue()` 返回 `esc->rpm / 100`（与 iNav `ibus_shared.c:164` 一致）；
   - 不在 IBUS 层再次使用 `motor_poles` 换算；
   - 验证非 14 极电机经 `esc_sensor.c` 换算后，IBUS RPM 值随极数正确变化。

3. 不在本方案中顺手实现的范围：
   - CRSF `0x0C` RPM 发送（当前项目只有协议枚举，无发送路径）；
   - `MSP2_INAV_ESC_RPM (0x2040)` / `MSP2_INAV_ESC_TELEM (0x2041)`；
   - 这些属于独立遥测能力，如需要另列任务，但一旦实现必须复用 `escSensorData.rpm`，不能再次做极数换算。

## 5. Configurator 验收行为

在 iNav Configurator 8.0.1 Outputs 页连接本固件后：

- 显示“低油门时停止电机”、怠速油门值、油门缩放、电机极数四个控件；
- `motorstop_on_low` 勾选/取消后通过 `MSP2_COMMON_SET_SETTING` 写入当前 mixer profile，并在 `MSP2_INAV_MIXER (0x2010)` 读回一致；
- `throttle_idle` 能读取默认 `8`，写入 0..30 后当前 battery profile 值变化，其他 profile 不变；
- `throttle_scale` 能读取默认 `1.0`，写入 0..1 后当前 battery profile 值变化；
- `motor_poles` 能读取默认 `14`，写入 4..255 后持久化，ESC_SENSOR 从下一帧起按新极数换算 RPM；
- 点击保存后 `MSP_EEPROM_WRITE` 持久化，重启后四者值保持。

## 6. 测试清单

- `test_param_defaults.c` / `test_param.c` / `test_pg.c`：新增 `motor_poles` 默认值、范围、PG 分组与参数表计数；`throttle_idle` 默认 8、`motorstop_on_low` 默认 0。
- `test_msp_fc.c`：四个名字的 `MSP2_COMMON_SETTING_INFO` 类型、section、min/max、profile 信息、index；`MSPV2_SETTING` 读取与 `MSP2_COMMON_SET_SETTING` 写入；float 位模式编解码；错误范围拒绝；profile 隔离。
- `test_esc_sensor.c`：多极数 `computeRpm` 与解码帧，非法极数边界，负/零/大值，确认 `esc->rpm` 单位。
- `test_ibus_telemetry.c`：使用不同极数模拟 ESC 数据，确认 `IBUS_MEAS_VALUE_RPM` 返回 `esc->rpm / 100` 且不重复缩放。
- `test_mixer.c` / `test_rc_output.c` / `test_sil_plant.c`：motorstop OFF/ON 的低油门输出差异；throttle_idle=8 的手动输出下限；throttle_scale 0.5/1.0 围绕 `throttle_idle` 的效果与 iNav 公式一致；3D 分支回归。
- `test_console.c`：CLI `set/get/dump/diff` 四个 setting；`motorstop_on_low` 与 0x2011 一致；重复属主检查。
- 存储测试：保存/重启后 `motor_poles`、当前 battery profile 的两项 float、当前 mixer profile 的 `motorstop_on_low` 保持；确认版本升级后的旧 blob 行为符合既定策略。

## 7. 实施顺序

1. 先完成 `motor_poles` 的 C1 持久化、所有者、`esc_sensor.c` 换算与单元测试；明确并接受存储/参数表版本升级影响。
2. 完成 MSP virtual setting 的 float type、section/profile 信息和三个 PG-backed setting 暴露，先验证 Configurator Outputs 页能读回和保存。
3. 接入 mixer 运行时语义（`throttle_idle`、`throttle_scale`、`motorstop_on_low`），同步修掉 `input_table.c` 的 throttle_scale 旧偏差，补齐 mixer/RC/SIL 测试。
4. 最后做 CLI/dump 一致性、文档更新、双目标构建与 C6 上板验证。
