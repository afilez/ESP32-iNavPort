### 0x0071 MSP_ACTIVEBOXES

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input: link up, ARM box inactive, ANGLE box enabled by an AUX1 activation range (AUX1 = 2000 us). iNav: `packBoxModeFlags()` sets bit `i` where `i` is the position of BOXANGLE inside `activeBoxIds[]` (index 2 when ACC + ALTITUDE_CONTROL populate the list), so reply byte 0 = 0x04; if ANGLE never entered `activeBoxIds[]` the bit is not set at all and byte 0 = 0x00. Project: `rcModesGetBoxMask()` sets bit = `boxId_e` ordinal, BOXANGLE = 1, so reply byte 0 = 0x02. Reply byte 0 differs for that wire request.
- Evidence: iNav `src/main/fc/fc_msp.c:427` `case MSP_ACTIVEBOXES:`, `src/main/fc/fc_msp.c:430` `packBoxModeFlags(&mspBoxModeFlags);`, `src/main/fc/fc_msp_box.c:472` `for (uint32_t i = 0; i < activeBoxIdCount; i++)`, `src/main/fc/fc_msp_box.c:474` `bitArraySet(mspBoxModeFlags->bits, i);`; project `main/protocol/msp/msp_fc.c:5192` `{MSP_FC_ACTIVEBOXES, "MSP_ACTIVEBOXES", MSP_FC_ACTIVEBOXES_SIZE, NULL,`, `main/protocol/msp/msp_fc.c:914` `putU32(reply, mspFcSnapshotActiveBoxes());`, `main/fc/rc_modes.c:295` `return (s_boxMask & ((uint32_t)1u << boxId)) != 0;`, `main/fc_main.c:437` `return rcModesGetBoxMask();`

### 0x0072 MSP_MISC

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input: default persisted configuration (legacy block minthrottle = 1000, vbatScale = 110, cell min/max/warn = 33/42/35) and one MSP_MISC request. iNav reply bytes [2..3] = 00 00 (literal 0 for min_throttle), [18] = 0x0B (110/10), [19] = 0x03, [20] = 0x04, [21] = 0x03. Project reply bytes [2..3] = E8 03 (c->minthrottle 1000), [18] = 0x6E (110), [19] = 0x21, [20] = 0x2A, [21] = 0x23. Reply bytes differ.
- Evidence: iNav `src/main/fc/fc_msp.c:779` `case MSP_MISC:`, `src/main/fc/fc_msp.c:782` `sbufWriteU16(dst, 0); // Was min_throttle`, `src/main/fc/fc_msp.c:802` `sbufWriteU16(dst, compassConfig()->mag_declination / 10);`, `src/main/fc/fc_msp.c:808` `sbufWriteU8(dst, batteryMetersConfig()->voltage.scale / 10);`; project `main/protocol/msp/msp_fc.c:4507` `static void writeMisc(uint8_t *reply)`, `main/protocol/msp/msp_fc.c:4517` `putU16(&reply[2], c->minthrottle);`, `main/protocol/msp/msp_fc.c:4528` `reply[18] = c->vbatScale;`, `main/fc/legacy_config.c:32` `s_config.minthrottle = 1000;`, `main/fc/legacy_config.c:45` `s_config.vbatScale = 110;`

### 0x0074 MSP_BOXNAMES

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input: one MSP_BOXNAMES request. iNav emits every entry of `activeBoxIds[]`, whose head is ARM then PREARM (added unconditionally by `initActiveBoxIds()`), so the payload starts `41 52 4D 3B 50 52 45 41 52 4D 3B` ("ARM;PREARM;"). Project emits the 11 entries of `s_boxes`, which contains no PREARM, so the payload starts `41 52 4D 3B 41 4E 47 4C 45 3B` ("ARM;ANGLE;") and ends after "KILLSWITCH;". Payload bytes and length differ.
- Evidence: iNav `src/main/fc/fc_msp.c:769` `case MSP_BOXNAMES:`, `src/main/fc/fc_msp_box.c:145` `bool serializeBoxNamesReply(sbuf_t *dst)`, `src/main/fc/fc_msp_box.c:185` `void initActiveBoxIds(void)`, `src/main/fc/fc_msp_box.c:192` `ADD_ACTIVE_BOX(BOXPREARM);`; project `main/protocol/msp/msp_fc.c:5214` `{MSP_FC_BOXNAMES, "MSP_BOXNAMES", MSP_FC_SIZE_DYNAMIC, sizeBoxNames,`, `main/protocol/msp/msp_fc.c:677` `static int boxNamesLength(void)`, `main/protocol/msp/msp_fc.c:1341` `for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {`, `main/fc/rc_modes.c:36` `static const rcModesBoxDef_t s_boxes[RC_MODES_BOX_COUNT] = {`

### 0x0075 MSP_PIDNAMES

- Verdict: FORM-ONLY
- Counterexample: Input: one MSP_PIDNAMES request. Both sides return the 47-byte payload `ROLL;PITCH;YAW;ALT;Pos;PosR;NavR;LEVEL;MAG;VEL;`; no stored state is written and no wire-visible timing difference exists. No request bytes can change the payload, so no input separates the two replies.
- If FORM-ONLY: the declaration shape (ten adjacent literals vs one literal), the write mechanism (one `sbufWriteU8` per character vs one `memcpy`), the length derivation (NUL scan vs `sizeof - 1`), and the dispatch shape (switch case inside `mspFcProcessOutCommand` vs table row resolved by `findCommand` plus `sizeFn`/`fillFn`) are the only differences. The project's `size > replySize` guard is a call-site safety check; `MSP_PORT_OUTBUF_SIZE` exceeds 47, so no wire input reaches that guard.
- Evidence: iNav `src/main/fc/fc_msp.c:148` `static const char pidnames[] =`, `src/main/fc/fc_msp.c:740` `case MSP_PIDNAMES:`, `src/main/fc/fc_msp.c:741` `for (const char *c = pidnames; *c; c++) {`; project `main/protocol/msp/msp_fc.c:4493` `static const char s_pidNames[] =`, `main/protocol/msp/msp_fc.c:4504` `memcpy(reply, s_pidNames, sizeof(s_pidNames) - 1u);`, `main/protocol/msp/msp_fc.c:5323` `{MSP_FC_PIDNAMES, "MSP_PIDNAMES", MSP_FC_SIZE_DYNAMIC, sizePidNames,`, `main/cli/console.c:4143` `uint8_t reply[MSP_PORT_OUTBUF_SIZE];`

### 0x0076 MSP_WP

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input: v1 MSP_WP with a 1-byte payload `00` while mission waypoint 0 holds action=1, lat=1000, lon=2000, alt=3000, p1=1, p2=2, p3=3, flag=0x80. iNav reply payload = `00 01 E8 03 00 00 D0 07 00 00 B8 0B 00 00 01 00 02 00 03 00 80`. Project reply payload = 21 bytes of `00`. With a 0-byte payload iNav reads one byte past `src->ptr` and still answers 21 bytes, while project returns -1 and `handleMsp` sends an `mspEncodeErrorPacket` frame. Reply bytes differ.
- Evidence: iNav `src/main/fc/fc_msp.c:3843` `case MSP_WP:`, `src/main/fc/fc_msp.c:1802` `static void mspFcWaypointOutCommand(sbuf_t *dst, sbuf_t *src)`, `src/main/fc/fc_msp.c:1804` `const uint8_t msp_wp_no = sbufReadU8(src);`, `src/main/fc/fc_msp.c:1806` `getWaypoint(msp_wp_no, &msp_wp);`; project `main/protocol/msp/msp_fc.c:5418` `{MSP_FC_WP, "MSP_WP", 0, NULL, NULL, handleWaypoint},`, `main/protocol/msp/msp_fc.c:4054` `if (request->dataSize < 1) {`, `main/protocol/msp/msp_fc.c:4057` `memset(reply, 0, 21);`, `main/protocol/msp/msp_fc.c:4058` `reply[0] = request->payload[0];`

### 0x0077 MSP_BOXIDS

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input: one MSP_BOXIDS request. iNav walks `activeBoxIds[]`, filled by `initActiveBoxIds()` starting with ARM then PREARM, so the payload begins `00 33 01 02 ...` and its length depends on enabled sensors/features. Project walks the 11-entry `s_boxes` table and returns exactly `00 01 02 03 0A 0B 0C 1B 1C 1D 26`. Payload bytes and length differ.
- Evidence: iNav `src/main/fc/fc_msp.c:775` `case MSP_BOXIDS:`, `src/main/fc/fc_msp.c:776` `serializeBoxReply(dst);`, `src/main/fc/fc_msp_box.c:174` `void serializeBoxReply(sbuf_t *dst)`, `src/main/fc/fc_msp_box.c:192` `ADD_ACTIVE_BOX(BOXPREARM);`; project `main/protocol/msp/msp_fc.c:5216` `{MSP_FC_BOXIDS, "MSP_BOXIDS", MSP_FC_SIZE_DYNAMIC, sizeBoxIds, writeBoxIds,`, `main/protocol/msp/msp_fc.c:5099` `return RC_MODES_BOX_COUNT;`, `main/protocol/msp/msp_fc.c:1354` `reply[i] = rcModesBoxPermanentId((boxId_e)i);`, `main/fc/rc_modes.c:36` `static const rcModesBoxDef_t s_boxes[RC_MODES_BOX_COUNT] = {`
