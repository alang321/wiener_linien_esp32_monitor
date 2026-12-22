#!/usr/bin/env python3
"""
Generates sketch/wl_fonts.h: authentic blocky Vienna LED dot-matrix fonts (VLW).
- Hand-crafted 100% symmetric tall condensed Vienna LED digits (0-9) so digits like
  8, 6, 9, 0, 3 are crisp and balanced at every row count (1-4 rows).
- Proper LED inter-character spacing so letters never crowd or touch.
- Full German UTF-8 (ÄÖÜäöüß) + monochrome Vienna U-Bahn cube at U+E001 ("\xEE\x80\x81").
"""
import struct
from PIL import Image, ImageDraw, ImageFont

FONT_PATH = "/usr/share/fonts/truetype/liberation/LiberationSansNarrow-Bold.ttf"
SMALL_LED_FONT_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
UBAHN_CP = 0xE001
INFO_CP = 0xE002
UBAHN_PILL_BASE_CP = 0xE010  # U1..U6 -> U+E011..U+E016

# Symmetric 5x7 LED digits for small 2x2-block info/4-row font (wl_font_16: 14px tall)
DIGITS_5x7 = {
    "0": [".###.", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."],
    "1": ["..#..", ".##..", "..#..", "..#..", "..#..", "..#..", ".###."],
    "2": [".###.", "#...#", "....#", "..##.", ".#...", "#....", "#####"],
    "3": [".###.", "#...#", "....#", "..##.", "....#", "#...#", ".###."],
    "4": ["...#.", "..##.", ".#.#.", "#..#.", "#####", "...#.", "...#."],
    "5": ["#####", "#....", "####.", "....#", "....#", "#...#", ".###."],
    "6": [".###.", "#....", "####.", "#...#", "#...#", "#...#", ".###."],
    "7": ["#####", "....#", "...#.", "..#..", ".#...", ".#...", ".#..."],
    "8": [".###.", "#...#", "#...#", ".###.", "#...#", "#...#", ".###."],
    "9": [".###.", "#...#", "#...#", ".####", "....#", "...#.", ".##.."],
}

# Symmetric 7x7 LED dot-matrix (i) circle icon (14x14px @ block=2)
INFO_ICON_7x7 = [
    "..###..",
    ".##.##.",
    "#######",
    "###.###",
    "###.###",
    ".##.##.",
    "..###..",
]

# Crisp 5x7 pixel-art cutout glyphs for 4-row LED U-Bahn pills (18x11 grid @ block=2)
PILL_GLYPHS_5x7 = {
    "U": ["#...#", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."],
    "1": ["..#..", ".##..", "..#..", "..#..", "..#..", "..#..", ".###."],
    "2": [".###.", "#...#", "....#", "..##.", ".#...", "#....", "#####"],
    "3": [".###.", "#...#", "....#", "..##.", "....#", "#...#", ".###."],
    "4": ["...#.", "..##.", ".#.#.", "#..#.", "#####", "...#.", "...#."],
    "5": ["#####", "#....", "####.", "....#", "....#", "#...#", ".###."],
    "6": [".###.", "#....", "####.", "#...#", "#...#", "#...#", ".###."],
}

# Bold 6x9 pixel-art cutout glyphs for 2-row (20x13 @ block=3) and 3-row (23x15 @ block=2) LED U-Bahn pills
PILL_GLYPHS_6x9 = {
    "U": [
        "##..##", "##..##", "##..##", "##..##", "##..##", "##..##", "##..##", ".####.", ".####.",
    ],
    "1": [
        "...##.", "..###.", ".####.", "...##.", "...##.", "...##.", "...##.", "...##.", ".#####",
    ],
    "2": [
        ".####.", "##..##", "....##", "...##.", "..##..", ".##...", "##....", "######", "######",
    ],
    "3": [
        ".####.", "##..##", "....##", "..###.", "....##", "....##", "##..##", ".####.", ".####.",
    ],
    "4": [
        "...##.", "..###.", ".####.", "##.##.", "##.##.", "######", "######", "...##.", "...##.",
    ],
    "5": [
        "######", "##....", "##....", "#####.", "....##", "....##", "##..##", ".####.", ".####.",
    ],
    "6": [
        ".####.", "##....", "##....", "#####.", "##..##", "##..##", "##..##", ".####.", ".####.",
    ],
}

CHARS = (
    [chr(c) for c in range(0x21, 0x7F)]
    + ["Ä", "Ö", "Ü", "ß", "ä", "ö", "ü", "·", "–", "—", "°"]
)

# Tall condensed Vienna LED digits: 8 cols x 15 rows (100% symmetric & authentic!)
DIGITS_8x15 = {
    "0": [
        "..####..",
        ".######.",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        ".######.",
        "..####..",
    ],
    "1": [
        "....##",
        "...###",
        "..####",
        ".#####",
        "##..##",
        "....##",
        "....##",
        "....##",
        "....##",
        "....##",
        "....##",
        "....##",
        "....##",
        "....##",
        "....##",
    ],
    "2": [
        ".######.",
        "########",
        "##....##",
        "##....##",
        "......##",
        ".....###",
        "....###.",
        "...###..",
        "..###...",
        ".###....",
        "###.....",
        "##......",
        "##......",
        "########",
        "########",
    ],
    "3": [
        ".######.",
        "########",
        "##....##",
        "......##",
        "......##",
        ".....###",
        "..#####.",
        "..#####.",
        ".....###",
        "......##",
        "......##",
        "......##",
        "##....##",
        "########",
        ".######.",
    ],
    "4": [
        ".....##.",
        "....###.",
        "...####.",
        "..#####.",
        ".###.##.",
        "###..##.",
        "##...##.",
        "##...##.",
        "##...##.",
        "########",
        "########",
        ".....##.",
        ".....##.",
        ".....##.",
        ".....##.",
    ],
    "5": [
        "########",
        "########",
        "##......",
        "##......",
        "##......",
        "#######.",
        "########",
        "......##",
        "......##",
        "......##",
        "......##",
        "......##",
        "##....##",
        "########",
        ".######.",
    ],
    "6": [
        "..#####.",
        ".#######",
        "##....##",
        "##......",
        "##......",
        "##......",
        "#######.",
        "########",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "########",
        ".######.",
    ],
    "7": [
        "########",
        "########",
        "......##",
        "......##",
        ".....##.",
        ".....##.",
        "....##..",
        "....##..",
        "...##...",
        "...##...",
        "..##....",
        "..##....",
        "..##....",
        "..##....",
        "..##....",
    ],
    "8": [
        ".######.",
        "########",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        ".######.",
        ".######.",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "########",
        ".######.",
    ],
    "9": [
        ".######.",
        "########",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "##....##",
        "########",
        ".#######",
        "......##",
        "......##",
        "......##",
        "##....##",
        "#######.",
        ".#####..",
    ],
}

# Compact symmetric Vienna LED digits: 7 cols x 11 rows (for 4-row primary & small secondary)
DIGITS_7x11 = {
    "0": [
        ".#####.",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        ".#####.",
    ],
    "1": [
        "...##",
        "..###",
        ".####",
        "##.##",
        "...##",
        "...##",
        "...##",
        "...##",
        "...##",
        "...##",
        "...##",
    ],
    "2": [
        ".#####.",
        "##...##",
        ".....##",
        ".....##",
        "....##.",
        "...##..",
        "..##...",
        ".##....",
        "##.....",
        "#######",
        "#######",
    ],
    "3": [
        ".#####.",
        "##...##",
        ".....##",
        ".....##",
        "..####.",
        "..####.",
        ".....##",
        ".....##",
        ".....##",
        "##...##",
        ".#####.",
    ],
    "4": [
        "....##.",
        "...###.",
        "..####.",
        ".##.##.",
        "##..##.",
        "##..##.",
        "#######",
        "#######",
        "....##.",
        "....##.",
        "....##.",
    ],
    "5": [
        "#######",
        "##.....",
        "##.....",
        "##.....",
        "######.",
        ".....##",
        ".....##",
        ".....##",
        ".....##",
        "##...##",
        ".#####.",
    ],
    "6": [
        "..####.",
        ".##..##",
        "##.....",
        "##.....",
        "######.",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        ".#####.",
    ],
    "7": [
        "#######",
        "#######",
        ".....##",
        "....##.",
        "....##.",
        "...##..",
        "...##..",
        "..##...",
        "..##...",
        "..##...",
        "..##...",
    ],
    "8": [
        ".#####.",
        "##...##",
        "##...##",
        "##...##",
        ".#####.",
        ".#####.",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        ".#####.",
    ],
    "9": [
        ".#####.",
        "##...##",
        "##...##",
        "##...##",
        "##...##",
        ".######",
        ".....##",
        ".....##",
        ".....##",
        "##..##.",
        ".####..",
    ],
}


def rows_to_grid(rows: list[str]) -> Image.Image:
    h = len(rows)
    w = len(rows[0])
    img = Image.new("L", (w, h), 0)
    px = img.load()
    for y, row in enumerate(rows):
        for x, ch in enumerate(row):
            if ch == "#":
                px[x, y] = 255
    return img


def apply_led_blocks(grid_img: Image.Image, block: int, gap_alpha: int = 165, thresh: int = 115) -> Image.Image:
    gw, gh = grid_img.size
    if block <= 1:
        out = Image.new("L", (gw, gh), 0)
        src = grid_img.load()
        dst = out.load()
        for y in range(gh):
            for x in range(gw):
                dst[x, y] = 255 if src[x, y] >= thresh else 0
        return out

    out = Image.new("L", (gw * block, gh * block), 0)
    src = grid_img.load()
    d = ImageDraw.Draw(out)
    for y in range(gh):
        for x in range(gw):
            if src[x, y] >= thresh:
                x0, y0 = x * block, y * block
                x1, y1 = x0 + block - 1, y0 + block - 1
                d.rectangle([x0, y0, x1, y1], fill=255)
                d.line([x1, y0, x1, y1], fill=gap_alpha)
                d.line([x0, y1, x1, y1], fill=gap_alpha)
    return out


def render_ubahn_cube_led(cap_grid_h: int, block: int, font_path: str):
    """Render Vienna U-Bahn cube: solid glowing amber square with unmistakable dark cutout 'U'."""
    bh = max(10, cap_grid_h)
    bw = bh
    scale = 4
    bs = bh * scale
    hi = Image.new("L", (bs, bs), 0)
    d = ImageDraw.Draw(hi)
    rad = max(2, int(round(bs * 0.14)))
    d.rounded_rectangle([0, 0, bs - 1, bs - 1], radius=rad, fill=255)

    uf = ImageFont.truetype(font_path, int(round(bs * 0.86)))
    bbox = uf.getbbox("U")
    uw, uh = bbox[2] - bbox[0], bbox[3] - bbox[1]
    ux = (bs - uw) / 2.0 - bbox[0]
    uy = (bs - uh) / 2.0 - bbox[1]
    d.text((ux, uy), "U", font=uf, fill=0)

    grid = hi.resize((bw, bh), Image.LANCZOS)
    px = grid.load()
    for y in range(bh):
        for x in range(bw):
            px[x, y] = 255 if px[x, y] >= 145 else 0

    img = apply_led_blocks(grid, block, thresh=128)
    return img, bw * block, bh * block


def render_ubahn_pill_led(digit: str, block: int, sample_digit_h: int):
    """Render pixelated LED dot-matrix Vienna U-Bahn 1:1 square (U1-U6) with equal-size U + digit."""
    if block >= 3:
        # 1-2 rows (wl_font_42): 15x15 LED square @ block=3 -> 45x45px
        side_g = 15
        tbl, cw, ch, gap = PILL_GLYPHS_6x9, 6, 9, 1
    elif sample_digit_h >= 15:
        # 3 rows (wl_font_32): 17x17 LED square @ block=2 -> 34x34px
        side_g = 17
        tbl, cw, ch, gap = PILL_GLYPHS_6x9, 6, 9, 1
    else:
        # 4 rows (wl_font_22): 13x13 LED square @ block=2 -> 26x26px
        side_g = 13
        tbl, cw, ch, gap = PILL_GLYPHS_5x7, 5, 7, 1

    grid = Image.new("L", (side_g, side_g), 255)
    px = grid.load()
    # Subtle rounded corners matching a slightly softened 1:1 square
    corner_insets = [2, 1] if side_g >= 17 else [1]
    for r, ins in enumerate(corner_insets):
        for c in range(ins):
            px[c, r] = 0
            px[side_g - 1 - c, r] = 0
            px[c, side_g - 1 - r] = 0
            px[side_g - 1 - c, side_g - 1 - r] = 0

    g_u, g_d = tbl["U"], tbl[digit]
    x0 = (side_g - (cw * 2 + gap)) // 2
    y0 = (side_g - ch) // 2
    for y in range(ch):
        for x in range(cw):
            if g_u[y][x] == "#":
                px[x0 + x, y0 + y] = 0
            if g_d[y][x] == "#":
                px[x0 + cw + gap + x, y0 + y] = 0

    img = apply_led_blocks(grid, block, thresh=128)
    side_px = side_g * block
    return img, side_px, side_px


def render_ubahn_pill_smooth(digit: str, px_size: int, font_path: str):
    """Render smooth anti-aliased Vienna U-Bahn 1:1 slightly rounded square (U1-U6)."""
    side = max(20, int(round(px_size * 1.06)))
    scale = 4
    s_hi = side * scale
    hi = Image.new("L", (s_hi, s_hi), 0)
    d = ImageDraw.Draw(hi)
    rad = max(2, int(round(s_hi * 0.16)))
    d.rounded_rectangle([0, 0, s_hi - 1, s_hi - 1], radius=rad, fill=255)

    label = "U" + digit
    f = ImageFont.truetype(font_path, int(round(s_hi * 0.72)))
    bbox = f.getbbox(label)
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    tx = (s_hi - tw) / 2.0 - bbox[0]
    ty = (s_hi - th) / 2.0 - bbox[1]
    d.text((tx, ty), label, font=f, fill=0)
    return hi.resize((side, side), Image.LANCZOS), side, side


def build_vlw(font_path: str, grid_h: int, block: int, digit_table: dict, digits_only: bool = False, thresh: int = 115) -> bytes:
    font = ImageFont.truetype(font_path, grid_h)
    ascent, descent = font.getmetrics()

    # Ensure ascent accommodates our hand-crafted pixel digits cleanly
    sample_digit_h = len(next(iter(digit_table.values())))
    ascent_grid = max(ascent, sample_digit_h + 1)
    ascent_px = ascent_grid * block
    descent_px = max(2, min(descent, 3)) * block
    total_px = ascent_px + descent_px

    # Minimum dark LED spacing between consecutive characters
    min_gap_px = block if block >= 2 else 2

    if digits_only:
        charset = list("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-:")
    else:
        charset = list(CHARS)

    glyphs = []  # (codepoint, width, height, xAdvance, dY, dX, bitmap_bytes)

    for ch in charset:
        cp = ord(ch)
        if ch in digit_table:
            grid = rows_to_grid(digit_table[ch])
            img = apply_led_blocks(grid, block, thresh=128)
            w, h = img.size
            # Clean 1.5-block gap between digits (tight enough for 18/71/13A, never touching)
            adv = w + (block + max(1, block // 2) if block >= 2 else 2)
            dY = h  # sits cleanly on baseline
            dX = 0
            glyphs.append((cp, w, h, adv, dY, dX, img.tobytes()))
            continue

        bbox = font.getbbox(ch, anchor="ls")
        if bbox is None:
            continue
        x0, y0, x1, y1 = bbox
        gw = max(0, x1 - x0)
        gh = max(0, y1 - y0)
        if gw == 0 or gh == 0:
            continue

        grid = Image.new("L", (gw, gh), 0)
        ImageDraw.Draw(grid).text((-x0, -y0), ch, font=font, fill=255, anchor="ls")
        img = apply_led_blocks(grid, block, thresh=thresh)

        w, h = img.size
        dX = 0
        # Guaranteed clean breathing space so letters NEVER touch!
        nat_adv = max(1, int(round(font.getlength(ch)))) * block
        adv = max(w + min_gap_px, nat_adv + (min_gap_px // 2))
        dY = (-y0) * block
        glyphs.append((cp, w, h, adv, dY, dX, img.tobytes()))

    # Custom monochrome Vienna U-Bahn cube at U+E001 aligned to digit height
    u_h_grid = max(7, sample_digit_h - (2 if block >= 3 else (0 if sample_digit_h <= 7 else 1)))
    u_img, uw, uh = render_ubahn_cube_led(u_h_grid, block, FONT_PATH)
    u_dY = uh + ((sample_digit_h * block - uh) // 2)
    u_adv = uw + (block + max(1, block // 2) if block >= 2 else 3)
    glyphs.append((UBAHN_CP, uw, uh, u_adv, u_dY, 0, u_img.tobytes()))

    # Pixelated LED (i) info icon at U+E002 for disruption ticker
    if not digits_only and sample_digit_h <= 7:
        i_img = apply_led_blocks(rows_to_grid(INFO_ICON_7x7), block, thresh=128)
        iw, ih = i_img.size
        glyphs.append((INFO_CP, iw, ih, iw + block * 2, ih, 0, i_img.tobytes()))

    # Pixelated LED Vienna U-Bahn squares U1..U6 at U+E011..U+E016 (for primary fonts)
    if block >= 2 and sample_digit_h >= 11:
        for d_idx in range(1, 7):
            p_img, pw, ph = render_ubahn_pill_led(str(d_idx), block, sample_digit_h)
            p_dY = ph + ((sample_digit_h * block - ph) // 2)
            glyphs.append((UBAHN_PILL_BASE_CP + d_idx, pw, ph, pw, p_dY, 0, p_img.tobytes()))

    glyphs.sort(key=lambda g: g[0])

    out = bytearray()
    out += struct.pack(">6I", len(glyphs), 11, total_px, 0, ascent_px, descent_px)
    for cp, w, h, adv, dY, dX, _ in glyphs:
        out += struct.pack(">I3i2iI", cp, h, w, adv, dY, dX, 0)
    for _, _, _, _, _, _, bmp in glyphs:
        out += bmp

    name = f"WLLED{total_px}".encode("ascii")
    out += bytes([len(name)]) + name + b"\x00"
    out += bytes([len(name)]) + name + b"\x00"
    out += b"\x01"
    return bytes(out)


def render_ubahn_cube_smooth(px_size: int, font_path: str):
    """Render smooth anti-aliased Vienna U-Bahn cube: solid foreground square with dark cutout 'U'."""
    scale = 4
    box = max(12, int(round(px_size * 0.74)))
    bs = box * scale
    img = Image.new("L", (bs, bs), 0)
    d = ImageDraw.Draw(img)
    rad = max(2, int(round(bs * 0.14)))
    d.rounded_rectangle([0, 0, bs - 1, bs - 1], radius=rad, fill=255)

    uf = ImageFont.truetype(font_path, int(round(bs * 0.84)))
    bbox = uf.getbbox("U")
    uw, uh = bbox[2] - bbox[0], bbox[3] - bbox[1]
    ux = (bs - uw) / 2.0 - bbox[0]
    uy = (bs - uh) / 2.0 - bbox[1]
    d.text((ux, uy), "U", font=uf, fill=0)
    return img.resize((box, box), Image.LANCZOS), box


def build_vlw_smooth(font_path: str, px_size: int, digits_only: bool = False) -> bytes:
    font = ImageFont.truetype(font_path, px_size)
    ascent, descent = font.getmetrics()
    charset = list("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-:") if digits_only else list(CHARS)
    glyphs = []

    for ch in charset:
        cp = ord(ch)
        bbox = font.getbbox(ch, anchor="ls")
        if bbox is None:
            continue
        x0, y0, x1, y1 = bbox
        w, h = max(0, x1 - x0), max(0, y1 - y0)
        if w == 0 or h == 0:
            continue
        img = Image.new("L", (w, h), 0)
        ImageDraw.Draw(img).text((-x0, -y0), ch, font=font, fill=255, anchor="ls")
        adv = max(w + 2, int(round(font.getlength(ch))) + 1)
        glyphs.append((cp, w, h, adv, -y0, max(0, x0), img.tobytes()))

    u_img, box = render_ubahn_cube_smooth(px_size, font_path)
    cap_bbox = font.getbbox("H", anchor="ls")
    cap_h = -cap_bbox[1] if cap_bbox else int(px_size * 0.72)
    u_dY = cap_h + max(0, (box - cap_h) // 2)
    u_adv = box + max(3, px_size // 10)
    glyphs.append((UBAHN_CP, box, box, u_adv, u_dY, 0, u_img.tobytes()))

    if px_size == 16:
        # Smooth anti-aliased (i) info icon at U+E002
        sz, sc = 14, 4
        hi = Image.new("L", (sz * sc, sz * sc), 0)
        dd = ImageDraw.Draw(hi)
        dd.ellipse([0, 0, sz * sc - 1, sz * sc - 1], fill=255)
        dd.rectangle([6 * sc, 2 * sc, 8 * sc - 1, 4 * sc - 1], fill=0)
        dd.rectangle([6 * sc, 6 * sc, 8 * sc - 1, 11 * sc - 1], fill=0)
        i_img = hi.resize((sz, sz), Image.LANCZOS)
        i_dY = cap_h + max(0, (sz - cap_h) // 2)
        glyphs.append((INFO_CP, sz, sz, sz + 4, i_dY, 0, i_img.tobytes()))

    if px_size >= 22:
        for d_idx in range(1, 7):
            p_img, pw, ph = render_ubahn_pill_smooth(str(d_idx), px_size, font_path)
            p_dY = cap_h + max(0, (ph - cap_h) // 2)
            glyphs.append((UBAHN_PILL_BASE_CP + d_idx, pw, ph, pw, p_dY, 0, p_img.tobytes()))

    glyphs.sort(key=lambda g: g[0])

    out = bytearray()
    out += struct.pack(">6I", len(glyphs), 11, px_size, 0, ascent, descent)
    for cp, w, h, adv, dY, dX, _ in glyphs:
        out += struct.pack(">I3i2iI", cp, h, w, adv, dY, dX, 0)
    for _, _, _, _, _, _, bmp in glyphs:
        out += bmp

    name = f"WLSmooth{px_size}".encode("ascii")
    out += bytes([len(name)]) + name + b"\x00"
    out += bytes([len(name)]) + name + b"\x00"
    out += b"\x01"
    return bytes(out)


def write_header(out_path: str) -> None:
    led_specs = [
        ("wl_font_42", FONT_PATH, 18, 3, DIGITS_7x11, True, 115),            # 33px tall chunky 3x3 LED (1-2 rows line & countdown)
        ("wl_font_32", FONT_PATH, 18, 2, DIGITS_8x15, True, 115),            # 30px tall condensed 2x2 LED (3 rows line & countdown; 1-2 row bus suffix)
        ("wl_font_22", FONT_PATH, 12, 2, DIGITS_7x11, False, 115),           # 22px blocky 2x2 LED (1-3 rows dest; 4 rows line & countdown)
        ("wl_font_16", SMALL_LED_FONT_PATH, 9, 2, DIGITS_5x7, False, 105),   # 14px blocky 2x2 LED (info ticker, 4 rows dest & 4-row secondary)
    ]
    smooth_specs = [
        ("wl_smooth_42", 40, True),
        ("wl_smooth_32", 32, True),
        ("wl_smooth_22", 22, False),
        ("wl_smooth_16", 16, False),
    ]

    total = 0
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("// Auto-generated Vienna LED dot-matrix & smooth condensed fonts (VLW)\n")
        f.write("// Full German UTF-8 (ÄÖÜäöüß) + monochrome Vienna [U] cube (U+E001) + (i) icon (U+E002)\n")
        f.write("#pragma once\n")
        f.write("#include <Arduino.h>\n\n")
        f.write('#define WL_UBAHN_UTF8 "\\xEE\\x80\\x81"\n')
        f.write('#define WL_INFO_UTF8 "\\xEE\\x80\\x82"\n')
        f.write('#define WL_U1_UTF8 "\\xEE\\x80\\x91"\n')
        f.write('#define WL_U2_UTF8 "\\xEE\\x80\\x92"\n')
        f.write('#define WL_U3_UTF8 "\\xEE\\x80\\x93"\n')
        f.write('#define WL_U4_UTF8 "\\xEE\\x80\\x94"\n')
        f.write('#define WL_U5_UTF8 "\\xEE\\x80\\x95"\n')
        f.write('#define WL_U6_UTF8 "\\xEE\\x80\\x96"\n\n')

        for var_name, fpath, grid_h, block, dtab, digits_only, thresh in led_specs:
            data = build_vlw(fpath, grid_h, block, dtab, digits_only=digits_only, thresh=thresh)
            total += len(data)
            f.write(f"// {var_name}: grid={grid_h} block={block}x, {len(data)} bytes\n")
            f.write(f"const uint8_t {var_name}[] PROGMEM = {{\n")
            for i in range(0, len(data), 16):
                chunk = ", ".join(f"0x{b:02x}" for b in data[i : i + 16])
                comma = "," if i + 16 < len(data) else ""
                f.write(f"  {chunk}{comma}\n")
            f.write("};\n\n")

        for var_name, px_size, digits_only in smooth_specs:
            data = build_vlw_smooth(FONT_PATH, px_size, digits_only=digits_only)
            total += len(data)
            f.write(f"// {var_name}: smooth {px_size}px, {len(data)} bytes\n")
            f.write(f"const uint8_t {var_name}[] PROGMEM = {{\n")
            for i in range(0, len(data), 16):
                chunk = ", ".join(f"0x{b:02x}" for b in data[i : i + 16])
                comma = "," if i + 16 < len(data) else ""
                f.write(f"  {chunk}{comma}\n")
            f.write("};\n\n")

    print(f"Wrote {out_path} ({total:,} bytes total across {len(led_specs) + len(smooth_specs)} fonts)")


if __name__ == "__main__":
    write_header("sketch/wl_fonts.h")
