---
name: annotating-board-pinout-images
description: Use when creating or updating annotated board pinout images in docs/images (标注图、S 端口标注、复用功能标注), especially C6-SuperMini target diagrams for FC_C6_GY87 and FC_C6_NOGYRO.
---

# Annotating Board Pinout Images

## Overview

Generate target-specific annotated board images from an existing board render without modifying the source image. The target header is the source of truth for S candidates; board/docs define reuse. Annotations are placed outside the PCB in color-coded callouts with a bottom legend. **UART labels must use FC logical UART indices, not circuit UART names.**

## When to Use

- Adding S-output (`S1..Sn`) and multiplexed/reuse callouts to a board image under `docs/images/`.
- Regenerating `C6-SuperMini-FC_C6_GY87.png` or `C6-SuperMini-FC_C6_NOGYRO.png`.
- Updating annotations after target pin, candidate pool, or FC logical-port changes.

Do not use for editing PCB/mechanical files, source board renders, or firmware pin logic.

## Required Facts (C6-SuperMini)

Read before editing mappings:

- `main/targets/FC_C6_GY87.h`, `main/targets/FC_C6_NOGYRO.h`
- `docs/fc/candidate-output-model-design.md`
- `docs/fc/components/b1-target-binding.md`
- `main/config/port_config.h` (logical UART/virtual port identifiers)

| Item | Mapping |
|---|---|
| FC logical UART1 | GPIO16 TX / GPIO17 RX (header `TX`/`RX`; virtual ID 0; circuit UART0) |
| FC logical UART2 | GPIO6 TX / GPIO7 RX (virtual ID 1; circuit UART1) |
| FC logical UART3 | GPIO4 RX / GPIO5 TX (virtual ID 2; circuit LP UART) |
| I2C | GPIO2 SCL / GPIO3 SDA (GY87 only; statically excluded) |
| Reuse | GPIO0/1 ADC1_CH0/CH1; GPIO8 WS2812; GPIO9 BOOT strap; GPIO15 status LED |
| `FC_C6_GY87` S ports | S1..S12 = GPIO 20,19,18,14,9,0,1,8,4,5,6,7 |
| `FC_C6_NOGYRO` S ports | S1..S14 = GPIO 20,19,18,14,9,0,1,8,4,5,6,7,2,3 (12-channel active PWM cap) |

Never label callouts `UART0`, `UART1` as circuit names, or `LP UART`; use `UART1`, `UART2`, `UART3` as FC logical indices. GPIO2/3 are `I2C`/not S on GY87 but plain PWM candidates S13/S14 on NOGYRO.

## Workflow

1. **Read target ground truth.** Confirm the candidate S order, static exclusions, board reuse, and logical UART mapping from the files above. Do not infer from GPIO numeric order alone.
2. **Measure pads from the image.** Use gold-pad detection (Pillow + scipy connected components), not visual guesses. For the current 2356×2447 `docs/images/C6-SuperMini.png`, header pad centers are:
   - top row y=929, bottom row y=1690
   - x = `610, 724, 838, 951, 1064, 1179, 1292, 1406, 1520, 1634`
   Re-measure if the source image changes.
3. **Regenerate both targets** from the repo root:
   ```bash
   python3 .opencode/skills/annotating-board-pinout-images/scripts/annotate_c6_supermini.py
   ```
   Pass target names to limit output: `... annotate_c6_supermini.py FC_C6_NOGYRO`.
   Requires Pillow and DejaVu fonts. Output: `docs/images/C6-SuperMini-<TARGET>.png`; keep `C6-SuperMini.png` unchanged.
4. **Validate visually** with an image viewer/MiniMax image review: every callout points to the correct pad; no clipped text; no board silkscreen covered; both target variants differ only where the target headers differ; legend is inside its panel.
5. **Keep the style contract:** green = S candidate PWM, orange = reuse/peripheral function, red = reserved/not S, gray = power. Top-row callouts sit above the board, bottom-row below; legend/notes sit at the bottom.

## Common Mistakes

| Mistake | Fix |
|---|---|
| Labeling circuit `UART0`/`UART1`/`LP UART` | Use FC logical `UART1`/`UART2`/`UART3` (virtual IDs 0/1/2; CLI/Configurator names) |
| Copying GY87's I2C exclusion to NOGYRO | NOGYRO has no I2C: GPIO2/3 are S13/S14 PWM candidates |
| Assuming S order equals GPIO ascending order | Follow target candidate array: S8 is GPIO8; S9..S12 are GPIO4..7 |
| Placing labels over PCB silkscreen | Put callout boxes outside board edges; leader lines only reach pad centers |
| Guessing pad coordinates | Measure gold-pad centroids; update constants if source image changes |
