from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[4]
SRC = ROOT / 'docs/images/C6-SuperMini.png'
OUT_DIR = ROOT / 'docs/images'
FONT_BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
FONT_REG = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'

# Header pad centers measured from the source drawing (top row, bottom row).
X = [610, 724, 838, 951, 1064, 1179, 1292, 1406, 1520, 1634]
Y_TOP = 929
Y_BOT = 1690

GREEN = (30, 132, 73)
GREEN_BG = (232, 248, 239, 248)
ORANGE = (190, 105, 20)
ORANGE_BG = (253, 243, 228, 248)
RED = (169, 50, 38)
RED_BG = (253, 237, 235, 248)
SLATE = (90, 102, 114)
SLATE_BG = (239, 243, 247, 248)

def font(path, size):
    return ImageFont.truetype(path, size)

def fit_font(draw, text, path, max_size, max_width, min_size=12):
    size = max_size
    while size > min_size:
        f = font(path, size)
        if draw.textbbox((0, 0), text, font=f)[2] <= max_width:
            return f
        size -= 1
    return font(path, min_size)

def draw_center_text(draw, cx, y, text, f, fill):
    bb = draw.textbbox((0, 0), text, font=f)
    w = bb[2] - bb[0]
    h = bb[3] - bb[1]
    draw.text((cx - w / 2 - bb[0], y - bb[1]), text, font=f, fill=fill)
    return h

def wrap_text(draw, text, f, max_width):
    words = text.split()
    lines, cur = [], ''
    for w in words:
        trial = w if not cur else cur + ' ' + w
        if draw.textlength(trial, font=f) <= max_width:
            cur = trial
        else:
            if cur:
                lines.append(cur)
            cur = w
    if cur:
        lines.append(cur)
    return lines

def draw_callout(draw, cx, box_top, pad_y, box_w, box_h, lines, border, bg, top_row=True):
    # lines: list of (text, size, color, bold)
    x0, x1 = cx - box_w / 2, cx + box_w / 2
    y0, y1 = box_top, box_top + box_h
    # leader line from callout to pad center
    start_y = y1 if top_row else y0
    draw.line([(cx, start_y), (cx, pad_y)], fill=border, width=4)
    draw.ellipse([cx - 9, pad_y - 9, cx + 9, pad_y + 9], fill=border, outline=(255, 255, 255, 255), width=2)
    # box
    draw.rounded_rectangle([x0, y0, x1, y1], radius=12, fill=bg, outline=border, width=3)
    # vertically center line block
    rendered = []
    total_h = 0
    gap = 2
    for text, size, color, bold in lines:
        path = FONT_BOLD if bold else FONT_REG
        f = fit_font(draw, text, path, size, box_w - 14)
        bb = draw.textbbox((0, 0), text, font=f)
        h = bb[3] - bb[1]
        rendered.append((text, f, color, h))
        total_h += h + gap
    total_h -= gap
    y = y0 + (box_h - total_h) / 2
    for text, f, color, h in rendered:
        draw_center_text(draw, cx, y, text, f, color)
        y += h + gap

def annotate(target):
    im = Image.open(SRC).convert('RGBA')
    W, H = im.size
    overlay = Image.new('RGBA', (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(overlay)

    is_gy87 = target == 'FC_C6_GY87'
    title = f'{target}: S Outputs and Multiplexed Functions'
    subtitle = ('ESP32-C6 SuperMini 20-pin header  |  candidate S labels + reuse annotations  |  '
                + ('S1..S12 (12 hardware PWM cap)' if is_gy87 else 'S1..S14 (12 hardware PWM cap)'))
    # Title panel
    d.rounded_rectangle([90, 38, W - 90, 196], radius=18, fill=(255, 255, 255, 238), outline=(70, 88, 108, 255), width=3)
    d.text((125, 60), title, font=font(FONT_BOLD, 48), fill=(30, 42, 54, 255))
    d.text((128, 132), subtitle, font=font(FONT_REG, 25), fill=(65, 85, 105, 255))

    # Pin data: (kind, primary, sub, extra)
    # kind: 'S' candidate, 'R' reserved/not S, 'P' power
    top_pins = [
        ('P', '5V', 'power', ''),
        ('P', 'GND', 'power', ''),
        ('P', '3V3', 'power', ''),
        ('S', 'S1', 'GPIO20', ''),
        ('S', 'S2', 'GPIO19', ''),
        ('S', 'S3', 'GPIO18', ''),
        ('R', 'STATUS', 'GPIO15', 'LED (not S)'),
        ('S', 'S4', 'GPIO14', ''),
        ('S', 'S5', 'GPIO9', 'BOOT strap'),
        ('S', 'S8', 'GPIO8', 'WS2812'),
    ]
    if is_gy87:
        bottom_pins = [
            ('R', 'UART1 TX', 'GPIO16', 'receiver'),
            ('R', 'UART1 RX', 'GPIO17', 'receiver'),
            ('S', 'S6', 'GPIO0', 'ADC1_0'),
            ('S', 'S7', 'GPIO1', 'ADC1_1'),
            ('R', 'I2C SCL', 'GPIO2', 'not S'),
            ('R', 'I2C SDA', 'GPIO3', 'not S'),
            ('S', 'S9', 'GPIO4', 'UART3 RX'),
            ('S', 'S10', 'GPIO5', 'UART3 TX'),
            ('S', 'S11', 'GPIO6', 'UART2 TX'),
            ('S', 'S12', 'GPIO7', 'UART2 RX'),
        ]
    else:
        bottom_pins = [
            ('R', 'UART1 TX', 'GPIO16', 'receiver'),
            ('R', 'UART1 RX', 'GPIO17', 'receiver'),
            ('S', 'S6', 'GPIO0', 'ADC1_0'),
            ('S', 'S7', 'GPIO1', 'ADC1_1'),
            ('S', 'S13', 'GPIO2', ''),
            ('S', 'S14', 'GPIO3', ''),
            ('S', 'S9', 'GPIO4', 'UART3 RX'),
            ('S', 'S10', 'GPIO5', 'UART3 TX'),
            ('S', 'S11', 'GPIO6', 'UART2 TX'),
            ('S', 'S12', 'GPIO7', 'UART2 RX'),
        ]

    def draw_row(pins, y_box, pad_y, top_row):
        for cx, (kind, pri, sub, extra) in zip(X, pins):
            if kind == 'S':
                border, bg = GREEN, GREEN_BG
                lines = [
                    (pri, 38, GREEN, True),
                    (sub, 19, (25, 55, 40), True),
                ]
                if extra:
                    lines.append((extra, 17, ORANGE, True))
            elif kind == 'P':
                border, bg = SLATE, SLATE_BG
                lines = [
                    (pri, 30, SLATE, True),
                    (sub, 17, SLATE, False),
                ]
            else:
                border, bg = RED, RED_BG
                lines = [
                    (pri, 23, RED, True),
                    (sub, 19, (70, 45, 42), True),
                    (extra, 17, (120, 60, 50), False),
                ]
            draw_callout(d, cx, y_box, pad_y, 104, 126, lines, border, bg, top_row)

    draw_row(top_pins, 698, Y_TOP, True)
    draw_row(bottom_pins, 1778, Y_BOT, False)

    # Legend / notes panel
    panel = [92, 1960, W - 92, 2425]
    d.rounded_rectangle(panel, radius=18, fill=(255, 255, 255, 238), outline=(70, 88, 108, 255), width=3)
    d.text((126, 1978), 'LEGEND', font=font(FONT_BOLD, 30), fill=(30, 42, 54, 255))

    legend_items = [
        (GREEN, GREEN_BG, 'S# = candidate PWM output (MOTOR | SERVO capability)  |  active hardware PWM cap = 12'),
        (ORANGE, ORANGE_BG, 'Orange text = shared onboard / peripheral function (reuse)'),
        (RED, RED_BG, 'Red = reserved / not an S output'),
        (SLATE, SLATE_BG, 'Gray = power pin'),
    ]
    lx = 130
    ly = 2024
    for border, bg, text in legend_items:
        d.rounded_rectangle([lx, ly + 3, lx + 34, ly + 27], radius=6, fill=bg, outline=border, width=3)
        d.text((lx + 48, ly), text, font=font(FONT_REG, 21), fill=(45, 60, 75, 255))
        ly += 36

    note_f = font(FONT_REG, 20)
    if is_gy87:
        notes = [
            'UART1/UART2/UART3 are FC logical UART indices (virtual IDs 0/1/2; CLI/Configurator).',
            'GY87 candidate pool: S1..S12 on GPIO 20,19,18,14,9,0,1,8,4,5,6,7. GPIO2/3 = I2C SCL/SDA and GPIO15 = status LED are statically excluded; UART1 GPIO16/17 (TX/RX) is not in the pool.',
            'Reuse: GPIO0/1 = ADC1_CH0/CH1; GPIO4/5 = UART3 RX/TX; GPIO6/7 = UART2 TX/RX; GPIO8 = WS2812 DIN; GPIO9 = BOOT strapping at reset. Extra pads GPIO12/13/21/22/23 are not S candidates (GPIO13 = USB D+ reserved).',
        ]
    else:
        notes = [
            'UART1/UART2/UART3 are FC logical UART indices (virtual IDs 0/1/2; CLI/Configurator).',
            'NOGYRO candidate pool: S1..S14 on GPIO 20,19,18,14,9,0,1,8,4,5,6,7,2,3; active hardware PWM cap = 12. GPIO15 = status LED and UART1 GPIO16/17 (TX/RX) are statically excluded; no I2C, so GPIO2/3 are plain PWM candidates S13/S14.',
            'Reuse: GPIO0/1 = ADC1_CH0/CH1 (vbat/current default NONE); GPIO4/5 = UART3 RX/TX; GPIO6/7 = UART2 TX/RX; GPIO8 = WS2812 DIN; GPIO9 = BOOT strapping at reset. Extra pads GPIO12/13/21/22/23 are not S candidates (GPIO13 = USB D+ reserved).',
        ]
    ny = 2172
    for note in notes:
        for line in wrap_text(d, note, note_f, W - 260):
            d.text((130, ny), line, font=note_f, fill=(45, 60, 75, 255))
            ny += 27
        ny += 8

    out = Image.alpha_composite(im, overlay).convert('RGB')
    out_path = OUT_DIR / f'C6-SuperMini-{target}.png'
    out.save(out_path, optimize=True)
    print('wrote', out_path, out.size)

def main():
    targets = sys.argv[1:] or ['FC_C6_GY87', 'FC_C6_NOGYRO']
    for target in targets:
        if target not in ('FC_C6_GY87', 'FC_C6_NOGYRO'):
            raise SystemExit(f'unsupported target: {target}')
        annotate(target)

if __name__ == '__main__':
    main()
