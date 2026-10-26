# B1 — I2C pin correction (2026-10-22)

Input revision: `docs/fc/components/b1-target-binding.md` (doc date 2026-10-22)
Decision (user, not changeable): I2C SDA = GPIO20, SCL = GPIO19, 400 kHz, port 0.

## Reason

`main/target_config.h` bound the GY-87 I2C bus to GPIO21/22. Those pins are
only pads on this board: they are not on the 2.54 mm grid and have no header
pins, so no external device can be connected. The binding is corrected to
GPIO20/19, which are on the 20-pin header.

Source of truth: `docs/crsf_pwm_target_design.md` §2.2 "Board pinout and pin
budget":

- SuperMini 20-pin header — Left: TX, RX, GPIO0..GPIO7; Right: 5V, GND, 3.3V,
  GPIO20..GPIO18, GPIO15..GPIO14, GPIO9..GPIO8.
- GPIO13/21/22/23 are additional pads, not on the 2.54 mm grid and without
  header pins.
- GPIO10/11/12 are not on the header.

## Changed files

- `main/target_config.h` — `CONFIG_TARGET_FC_GY87` branch:
  `TARGET_I2C_SDA 21 -> 20`, `TARGET_I2C_SCL 22 -> 19`; the branch header
  comment now reads `SDA GPIO20, SCL GPIO19`. No other macro changed.
- `docs/fc/components/b1-target-binding.md` — §3 macro block is SDA 20 /
  SCL 19; new §3.2 "Board pin constraints" (citation, header pin list, pad
  limitation, FC_GY87 used/free pin budget); open question 1 updated.
- `docs/fc_development_scheme.md` — I2C binding row is SDA GPIO20 / SCL
  GPIO19; pin rationale updated; V0 risk/rollback text and risk register row
  10 now take any fallback from the board header table (GPIO14/18 free), not
  GPIO10/11.
- `docs/hardware_design.md` — both "GPIO21/22/23 are spare" statements now say
  "spare pads without header pins"; added a board-level pointer to
  `docs/crsf_pwm_target_design.md` §2.2.
- `docs/fc/v0-bringup.md` — pin budget row and I2C-conflict rollback row
  updated to SDA 20 / SCL 19 with GPIO14/18 as the only fallback.
- `docs/fc/components/h1-hal-i2c.md` — open question 2 fallback is GPIO14/18
  from the header table.

Historical evidence records (`B1-record.md`, `H1/H1-record.md`) are left
unchanged: they describe scans performed on the old wiring and are immutable
by the evidence-store rules.

## Builds

```bash
. $HOME/esp/esp-idf/export.sh && idf.py build
```

Exit code: **0**

```text
Generated /home/felix/Downloads/sensor_converter/build/sensor_converter.bin
sensor_converter.bin binary size 0x37500 bytes. Smallest app partition is 0x100000 bytes. 0xc8b00 bytes (78%) free.
```

```bash
. $HOME/esp/esp-idf/export.sh && idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
```

Exit code: **0**

```text
Generated /home/felix/Downloads/sensor_converter/build_fc/sensor_converter.bin
sensor_converter.bin binary size 0x37880 bytes. Smallest app partition is 0x100000 bytes. 0xc8780 bytes (78%) free.
```

FC_GY87 image: `build_fc/sensor_converter.bin`, 0x37880 = 227456 bytes
(previous FC build in `B1-record.md`: 0x37500 = 226560 bytes).

## Verification

```text
$ grep -n "TARGET_I2C_SDA\|TARGET_I2C_SCL" main/target_config.h
52:#define TARGET_I2C_SDA          20
53:#define TARGET_I2C_SCL          19
```

`grep -rn "GPIO21\|GPIO22\|GPIO10/11\|21/22" docs` leaves only:

- `docs/crsf_pwm_target_design.md` — the source of truth, describing the pads;
- `docs/hardware_design.md` / `docs/fc_development_scheme.md` /
  `docs/fc/components/b1-target-binding.md` — statements that the pads have no
  header pins and are not usable;
- `docs/fc/evidence/B1/B1-record.md` and `docs/fc/evidence/H1/H1-record.md` —
  historical records, by design.

No document assigns I2C to GPIO21/22 or GPIO10/11.

## Deviations

None. No other macro, code logic, test, CMake, Kconfig or `esp32c6/*` file was
modified; both targets build with the existing sources.
