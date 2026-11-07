### 0x210D MSP2_INAV_OUTPUT_MAPPING_EXT2

> Historical audit evidence. The referenced BRG target was removed;
> `FC_C6_GY87` is the only current target.
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input = MSP v2 native request `$X<` with flags=0x00, cmd=0x210D, size=0, trailing CRC8-DVB-S2.
  - iNav, MATEKF405 build (7 entries in timerHardware are TIM_USE_OUTPUT_AUTO = 0x0C; S5/PA15 carries WS2811_PIN): reply payload is 42 bytes, records `02 0C000000 00 | 07 0C000000 00 | 07 0C000000 00 | 07 0C000000 00 | 01 0C000000 01 | 00 0C000000 00 | 03 0C000000 00` (timer2id: TIM1=0, TIM2=1, TIM3=2, TIM4=3, TIM8=7; PA15 record label=1 because PA15 == WS2811_PIN).
  - Project, BRG_C6_LP_MSP_CRSF2_PWM build (9 slots, every slot OUTPUT_DOMAIN_SERVO): reply payload is 54 bytes, records `00 08000000 00` through `08 08000000 00` (slot index in byte 0, constants 0x08, label 0).
- Evidence: iNav `src/main/fc/fc_msp.c:1613` `for (uint8_t i = 0; i < timerHardwareCount; ++i)`; `src/main/fc/fc_msp.c:1615` PPM/PWM filter; `src/main/fc/fc_msp.c:1619` `timer2id(...)`; `src/main/fc/fc_msp.c:1621` usageFlags u32; `src/main/fc/fc_msp.c:1627` label compare; `src/main/target/MATEKF405/target.c:27`-`35` seven TIM_USE_OUTPUT_AUTO entries; `src/main/target/MATEKF405/target.h:175` `WS2811_PIN PA15`; `src/main/drivers/timer.h:123` `TIM_USE_OUTPUT_AUTO (TIM_USE_MOTOR | TIM_USE_SERVO)`; project `main/protocol/msp/msp_fc.c:2629` loop over `MSP_FC_OUTPUT_MAPPING_COUNT`; `main/protocol/msp/msp_fc.c:2632` `entry[0] = i`; `main/protocol/msp/msp_fc.c:2633`-`2635` 0x04/0x08; `main/protocol/msp/msp_fc.c:2636` `entry[5] = 0`; `main/protocol/msp/msp_fc.c:281` count = TARGET_PWM_CHANNELS; `main/targets/BRG_C6_LP_MSP_CRSF2_PWM.h:52` count 9.

### 0x2200 MSP2_INAV_SERVO_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input = MSP v2 native request `$X<` flags=0x00 cmd=0x2200 size=0 + CRC8-DVB-S2.
  - iNav: reply payload is 126 bytes = 18 records of `min u16, max u16, middle u16, rate u8` (MAX_SUPPORTED_SERVOS = 18).
  - Project: reply payload is 112 bytes = 16 records of 7 bytes each (MAX_SUPPORTED_SERVOS = 16).
  The MSP reply length field itself differs (0x7E vs 0x70), so the wire bytes diverge before any servo configuration is touched.
- Evidence: iNav `src/main/fc/fc_msp.c:514` `for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++)`; `src/main/flight/servos.h:23` `#define MAX_SUPPORTED_SERVOS 18`; project `main/protocol/msp/msp_fc.c:4929` `return (int)MSP_FC_SERVO_COUNT * MSP_FC_INAV_SERVO_CONFIG_SIZE`; `main/protocol/msp/msp_fc.c:628` `#define MSP_FC_SERVO_COUNT ((uint8_t)MAX_SUPPORTED_SERVOS)`; `main/control/mixer.h:59` `#define MAX_SUPPORTED_SERVOS 16`.

### 0x2201 MSP2_INAV_SET_SERVO_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: sequence = (1) send MSP v2 request cmd=0x2201 size=8 with payload `10 E8 03 D0 07 DC 05 64` (index 0x10 = 16, min 1000, max 2000, middle 1500, rate 100), (2) send cmd=0x2200 size=0.
  - iNav: step 1 passes `dataSize != 8` and `tmp_u8 >= MAX_SUPPORTED_SERVOS` (16 < 18), writes servoParams(16) and returns an empty ACK (`$X>` cmd 0x2201 size 0); step 2 then returns 126 bytes with record 16 = `E8 03 D0 07 DC 05 64`.
  - Project: step 1 fails `index >= MSP_FC_SERVO_COUNT` (16 >= 16), handler returns -1, `mspFcHandle` returns false and console.c emits `$X!` cmd 0x2201 size 0; step 2 returns 112 bytes and there is no record 16, i.e. the write is not stored.
- Evidence: iNav `src/main/fc/fc_msp.c:2214` size check, `:2218` index check against MAX_SUPPORTED_SERVOS, `:2221`-`:2224` writes, `:3446` ACK; project `main/protocol/msp/msp_fc.c:4951` size check, `:4955` `if (index >= MSP_FC_SERVO_COUNT)`, `:4958`-`:4961` writes, `:5501`-`:5502` `return false` on -1, `main/cli/console.c:4154` error frame.

### 0x3000 MSP2_BETAFLIGHT_BIND
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: sequence = (1) iNav configured for a serial receiver on a CRSF provider: one UART function RX_SERIAL, `set receiver_type = SERIAL`, `set serialrx_provider = CRSF`, save and restart so the CRSF instance holds the serial port; (2) send MSP v2 request cmd=0x3000 size=0.
  - iNav: rxConfig receiverType == RX_TYPE_SERIAL and provider == SERIALRX_CRSF, so `crsfBind()` emits 9 bytes `C8 07 32 EC C8 10 01 9E E8` on the receiver UART, and the MSP reply is an empty ACK (`$X>` cmd 0x3000 size 0).
  - Project: this request reaches `handleBetaflightBind`, which returns -1 unconditionally; console.c emits `$X!` cmd 0x3000 size 0 and no byte is written to any receiver link.
  Requesting 0x3000 before configuring a serial CRSF/SRXL2 receiver makes iNav answer with MSP_RESULT_ERROR, so the distinguishing observable is the configured-provider case above plus the emitted 9-byte frame.
- Evidence: iNav `src/main/fc/fc_msp.c:3420` receiverType check, `:3421` provider switch, `:3431` `crsfBind()`, `src/main/rx/crsf.c:363`-`372` bindFrame literal, `src/main/rx/crsf.c:377` `serialWriteBuf(crsfData->serialPort, bindFrame, 9)`; project `main/protocol/msp/msp_fc.c:3964`-`3966` voided arguments, `main/protocol/msp/msp_fc.c:3967` `return -1`, `main/protocol/msp/msp_fc.c:5433` table row, `main/cli/console.c:4154` error frame.
