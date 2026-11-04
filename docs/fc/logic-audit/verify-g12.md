### MSP_SET_INAV_PID (0x0007)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send a 15-byte MSP_SET_INAV_PID payload with payload[1]=0x00, payload[2]=0xFA (250), then send MSP_INAV_PID. iNav discards offsets 1-2 and replies `00 00` at reply bytes 1-2; the project stores `accelerometerTaskFrequency=250` and replies `00 FA` there. A bare MSP_INAV_PID at boot also differs: iNav byte 5 = 90 and byte 10 = 15, project byte 5 = 80 and byte 10 = 30.
- Evidence: iNav `/home/felix/Downloads/inav/src/main/fc/fc_msp.c:2422`-`:2424` (offsets 1-4 read and dropped), `:2425` (heading_hold_rate_limit at offset 5), `:2429` (acc_lpf_hz at offset 10 - the g12 note placing it at offset 11 does not match this source), `:1308`-`:1310` (reply bytes 1-4 hard-coded 0), `:1311`, `:1315`, and `src/main/fc/settings.yaml:467`-`:470`, `:2213`-`:2217`; project `main/protocol/msp/msp_fc.c:4645`-`:4653` (stores payload 0-10), `:4622`-`:4633` (echoes 0-10), `main/fc/legacy_config.c:63`-`:66` (80/30 defaults).

### MSP_NAME (0x000A)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: First send MSP_SET_NAME with payload `48 45 4C 4C 4F` ("HELLO"), then send MSP_NAME. iNav replies 5 payload bytes `48 45 4C 4C 4F`; the project replies a zero-length payload (`$M>` length 0) because no craft-name storage exists.
- Evidence: iNav `/home/felix/Downloads/inav/src/main/fc/fc_msp.c:1512`-`:1517`, `src/main/fc/config.c:125`, `src/main/fc/settings.yaml:4033`-`:4038`; project `main/protocol/msp/msp_fc.c:4998`-`:5005` and `:5124`.

### MSP_SET_NAME (0x000B)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send MSP_SET_NAME with payload `41 52 4D 45 44` ("ARMED"). Both reply an empty ACK. Then send MSP_NAME: iNav replies `41 52 4D 45 44`, the project replies zero payload bytes; state and reply bytes diverge.
- Evidence: iNav `/home/felix/Downloads/inav/src/main/fc/fc_msp.c:3107`-`:3114`; project `main/protocol/msp/msp_fc.c:1515`-`:1527` and `:5125`.

### MSP_NAV_POSHOLD (0x000C)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: At boot send MSP_NAV_POSHOLD. iNav replies 13 bytes whose bytes 11-12 are `05 14` (hover_throttle default 1300) with the other fields taken from navConfig/mixerConfig; the project replies 13 bytes of `00`, i.e. bytes 11-12 = `00 00`. With "set nav_mc_hover_thr = 1600" iNav replies `06 40` while the project still replies `00 00`.
- Evidence: iNav `/home/felix/Downloads/inav/src/main/fc/fc_msp.c:1351`-`:1360`, `src/main/fc/settings.yaml:1284`-`:1289`; project `main/protocol/msp/msp_fc.c:5412` and `:3873`-`:3876`.

### MSP_SET_NAV_POSHOLD (0x000D)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send MSP_SET_NAV_POSHOLD with a 13-byte payload whose bytes 11-12 are `06 40` (1600), then send MSP_NAV_POSHOLD. iNav replies bytes 11-12 = `06 40` (stored in currentBatteryProfile->nav.mc.hover_throttle); the project replies `00 00` because the handler only checks the length.
- Evidence: iNav `/home/felix/Downloads/inav/src/main/fc/fc_msp.c:2470`-`:2490`; project `main/protocol/msp/msp_fc.c:3900`-`:3906` and `:5419`-`:5420`.

### MSP_CALIBRATION_DATA (0x000E)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send MSP_SET_CALIBRATION_DATA with an 18-byte payload: accZero 0,0,0; accGain X = `13 88` (5000), Y = Z = `10 00`; magZero 0,0,0. iNav accepts because only dataSize>=18 is checked, stores accGain.raw[X]=5000, and a later MSP_CALIBRATION_DATA replies bytes 7-8 = `13 88`. The project's handleCalibrationDataSet rejects the frame at the wire-range check (5000 outside 1..4096) and emits a `$M!` error frame; a later MSP_CALIBRATION_DATA replies bytes 7-8 = `10 00` (identity q15 scale 32767 converted by accelScaleToWire).
- Evidence: iNav `/home/felix/Downloads/inav/src/main/fc/fc_msp.c:2525`-`:2546` and `:1389`-`:1418`; project `main/protocol/msp/msp_fc.c:4175`-`:4206` (`:4183`, `:4200`) and `:4152`-`:4165`.
