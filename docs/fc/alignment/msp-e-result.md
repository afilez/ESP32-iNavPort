# msp-e audit result: 4 common MSP commands

> Historical audit evidence. The referenced BRG target was removed;
> `FC_C6_GY87` is the only current target.

Scope: `docs/fc/alignment/msp-e.txt` (0x210D, 0x2200, 0x2201, 0x3000).
Reference is iNav 8.0.0 at `/home/felix/Downloads/inav`; the project command
table is `main/protocol/msp/msp_fc.c`. Logic is compared (state owner, payload
model, defaults, side effects, error paths, update timing), not reply-byte
equality. "none found" means the compared logic matches; "UNVERIFIED" is used
where a path could not be located. No row below is UNVERIFIED.

Evidence paths without a prefix are relative to the iNav 8.0.0 tree. Project
files are always written with their repository path (`main/...`); this also
disambiguates the five names that exist in both trees (`battery.c`, `mixer.c`,
`mixer.h`, `rx.c`, `rx.h`).

| Id | Name | iNav logic | Project logic | Logical difference | Evidence |
|---|---|---|---|---|---|
| 0x210D | MSP2_INAV_OUTPUT_MAPPING_EXT2 | Iterates `timerHardware[0..timerHardwareCount)`, skips any entry whose `usageFlags` contain `TIM_USE_PPM` or `TIM_USE_PWM` (RX input pins), and for every remaining pin writes u8 timer id (`timer2id(tim)`; SITL: table index), u32 full `usageFlags`, u8 label (`PIN_LABEL_LED` if `tag == WS2811_PIN`, else `PIN_LABEL_NONE`; 0 when `WS2811_PIN` is undefined). Read-only, derived from the immutable board timer table at request time; the request payload is not validated. | Iterates output slots `0..TARGET_PWM_CHANNELS-1` (`TARGET_OUTPUT_SLOT_COUNT`: 9 on the BRG PWM targets, 7 on FC_C6_GY87, 0 when `TARGET_PWM_CHANNELS` is undefined) and writes slot index as the timer id, one flag bit (`0x04` motor / `0x08` servo) from `outputSlotDomain()`, and a constant `0` label. Read-only, derived from the compile-time `TARGET_OUTPUT_SLOTS` table at request time; the request payload is not validated. | The reported set and both derived fields differ: the project has no timer table or pin-tag model, so nothing is filtered and the LED pin cannot appear; the timer id is the unique slot index instead of the hardware timer index that several pins share; the flags are a single mixer-domain bit instead of the target's full `usageFlags`, so `TIM_USE_OUTPUT_AUTO` (0x0C) can never be reported — the comment claims 0x0C while the code emits 0x04/0x08; the label is a constant instead of being tag-derived (equivalent only in a build without `WS2811_PIN`). Both are read-only with no state written. | `fc_msp.c:1608-1631` (skip 1615, timer id 1617-1620, flags 1621, label 1622-1628); `timer.h:123`; `msp_fc.c:2620-2638`, `280-284`; domain source `output_slot.c:28-31`; `esp32c6_common.h:31`; slot table `main/targets/BRG_C6_LP_MSP_CRSF2_PWM.h:41-52`; table row `msp_fc.c:5284-5285` |
| 0x2200 | MSP2_INAV_SERVO_CONFIG | Writes `MAX_SUPPORTED_SERVOS` (18) records of u16 `min`, u16 `max`, u16 `middle`, u8 `rate` straight from the `servoParams` PG array (`PG_SERVO_PARAMS`, version 3). Defaults are compile-time `DEFAULT_SERVO_MIN/MAX/MIDDLE` = 1000/2000/1500 and `rate = 100`. No request-length check; read-only; 18 × 7 = 126 B. | Writes `MAX_SUPPORTED_SERVOS` (16) records with the same four fields in the same order from the global `servoParams[]` array, which is storage block 42. Defaults come from the `pwm_min_us` / `pwm_max_us` parameters (1000 / 2000 fallback), `middle = 1500`, `rate = 100`, evaluated in `servoParamsReset()`. No request-length check; read-only; 16 × 7 = 112 B. | Row count differs: 16 vs 18, so positions 16 and 17 are neither readable nor writable (the servo-capacity deviation already recorded for 0x2010, not new). Defaults are derived from configurable PWM parameters instead of compile-time constants, so a `pwm_min_us`/`pwm_max_us` change alters the reported/default travel. State owner differs in form only (storage block 42 vs `PG_SERVO_PARAMS`); both persist only on an explicit save. Record order, field widths and the absence of length validation match. | `fc_msp.c:513-520`; count/struct `servos.h:23`, `145-150`; PG+defaults `servos.c:95-106`, `rx.h:48-50`; `msp_fc.c:4926-4942`, `628`; count/struct `main/control/mixer.h:59`, `main/control/mixer.h:129-134`; storage `pg.c:37`, `590`; defaults `pg.c:308-320`; table row `msp_fc.c:5274-5275` |
| 0x2201 | MSP2_INAV_SET_SERVO_CONFIG | Requires exactly 8 bytes; `index >= 18` is an error; writes `min/max/middle/rate` into `servoParamsMutable(index)` and then calls `servoComputeScalingFactors(index)`, which refreshes the cached `scaleMin/scaleMax` that `servoMixer()` multiplies by, so the new travel is used on the next mixer run. No validation of min/max/middle ordering or of the rate range; the PG is not written to EEPROM here. | Requires exactly 8 bytes; `index >= 16` is an error; writes the same four fields into `servoParams[index]`. There is no scaling-factor cache: the mixer recomputes `(max-middle)/500` and `(middle-min)/500` per slot on every apply, so no post-write hook exists. No ordering/rate validation; no EEPROM write. | Index bound 16 vs 18 (same known servo-capacity deviation). The effective update timing matches — the next mixer apply uses the new values — but the mechanism differs: iNav mutates a cache inside the handler, the project derives the scale per apply (already recorded as "same formula, different lifetime", `alignment-audit.md:91`). Neither side clamps or validates the values, and both reject the frame before writing anything. | `fc_msp.c:2213-2227`; cache `servos.c:147-150`; cache use `servos.c:440-461`; `msp_fc.c:4944-4963` (length 4951, bound 4955, writes 4958-4961); per-apply scale `main/control/mixer.c:262-277`, `main/control/mixer.h:47`; table row `msp_fc.c:5276-5277` |
| 0x3000 | MSP2_BETAFLIGHT_BIND | If `rxConfig()->receiverType == RX_TYPE_SERIAL`, dispatches on `serialrx_provider`: `SERIALRX_SRXL2` calls `srxl2Bind()` (writes a bind-info frame), `SERIALRX_CRSF` calls `crsfBind()` (writes a `CRSF_FRAMETYPE_COMMAND` 0x32 receiver-bind frame to every open CRSF instance), any other provider is an error; a non-serial receiver is an error. Success returns ACK with no payload; request length is not checked. | The handler ignores the request and always returns `-1`, which the dispatcher turns into an error frame. There is no receiver-type/provider branch, no bind routine and no command emitter: the CRSF frame-type enum stops at MSP_WRITE and has no 0x32. The receiver model that iNav branches on does exist (`rxConfig` with `RX_TYPE_SERIAL` and a CRSF provider). | The bind action is not implemented at all instead of being conditioned on the receiver configuration: iNav ACKs a serial CRSF receiver and transmits the bind frame, the project errors for every receiver and transmits nothing. The non-serial/unknown-provider error result happens to match the project's unconditional error. | `fc_msp.c:3419-3438`; `src/main/rx/crsf.c:361-381`; `srxl2.c:557`; `msp_fc.c:3960-3968`, `5433-5434`; frame types `crsf_protocol.h:39-54`; receiver model `main/rx/rx.h:73`, `main/rx/rx.c:225-235` |

## New deviations surfaced by this shard

1. 0x210D reports only one mixer-domain bit (0x04 or 0x08) as `usageFlags`,
   although the surrounding comment says `TIM_USE_OUTPUT_AUTO` (0x0C) is what
   gets reported. A client that distinguishes AUTO from a pinned SERVO sees a
   different capability than the comment and than an iNav target table.
2. 0x210D's "timer id" is the output-slot index, not a hardware timer index;
   pins sharing one timer are indistinguishable, and the LED pin/label is never
   reported because the project has no pin-tag table.
3. 0x2200's factory values are read from `pwm_min_us`/`pwm_max_us` at reset
   time, so the servo table's defaults move with the PWM output range instead of
   being the fixed 1000/2000 of iNav.
4. 0x3000 has no implementation: the handler is an unconditional error stub and
   no CRSF bind frame can be produced, so a Configurator bind request on a CRSF
   receiver is rejected and does nothing.

Known deviations confirmed here, not new: the 16-vs-18 servo capacity
(0x2200/0x2201, already noted for 0x2010) and the servo scaling-factor lifetime
difference (0x2201, `alignment-audit.md:91`).
