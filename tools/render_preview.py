#!/usr/bin/env python3
"""
Pixel-exact Python simulator of sketch/sketch.ino's TFT_eSPI Screen renderer.
Parses the exact VLW byte arrays from sketch/wl_fonts.h and reproduces TFT_eSPI's
exact drawGlyph / baseline / spacing / RGB565 math at 320x170 for 1, 2, 3, and 4 rows
plus a full digit/glyph specimen sheet.
"""
import re
import struct
import sys
from PIL import Image, ImageDraw

UBAHN = "\ue001"


def load_vlw_arrays(header_path: str) -> dict:
    text = open(header_path, encoding="utf-8").read()
    fonts = {}
    for m in re.finditer(r"const uint8_t (\w+)\[\] PROGMEM = \{([^}]+)\};", text):
        name = m.group(1)
        data = bytes(int(x, 16) for x in re.findall(r"0x[0-9a-fA-F]{2}", m.group(2)))
        cnt, ver, sz, _, asc, desc = struct.unpack(">6I", data[:24])
        glyphs = {}
        off = 24
        bmp_off = 24 + cnt * 28
        for _ in range(cnt):
            cp, h, w, adv, dY, dX, _ = struct.unpack(">I3i2iI", data[off : off + 28])
            off += 28
            bmp = data[bmp_off : bmp_off + w * h]
            bmp_off += w * h
            glyphs[cp] = (w, h, adv, dY, dX, bmp)
        y_adv = asc + desc
        fonts[name] = {
            "ascent": asc,
            "descent": desc,
            "yAdvance": y_adv,
            "spaceWidth": y_adv // 4,
            "g": glyphs,
        }
    return fonts


def rgb_to_565(r, g, b):
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)


def c565_to_rgb(c):
    r = ((c >> 11) & 0x1F) * 255 // 31
    g = ((c >> 5) & 0x3F) * 255 // 63
    b = (c & 0x1F) * 255 // 31
    return (r, g, b)


def dim565(c, pct):
    c1 = ((c >> 11) & 0x1F) * pct // 100
    c2 = ((c >> 5) & 0x3F) * pct // 100
    c3 = (c & 0x1F) * pct // 100
    return (c1 << 11) | (c2 << 5) | c3


def text_width(font, s: str) -> int:
    w = 0
    for ch in s:
        cp = ord(ch)
        if cp == 0x20:
            w += font["spaceWidth"]
        elif cp in font["g"]:
            w += font["g"][cp][2]
        else:
            w += font["spaceWidth"] + 1
    return w


def draw_string(img: Image.Image, font, s: str, x: int, y_top: int, fg_rgb, bg_rgb):
    """Matches TFT_eSPI::drawGlyph: top-left cursor (x, y_top), baseline at y_top + ascent."""
    px = img.load()
    cx = x
    ascent = font["ascent"]
    for ch in s:
        cp = ord(ch)
        if cp == 0x20:
            cx += font["spaceWidth"]
            continue
        if cp not in font["g"]:
            cx += font["spaceWidth"] + 1
            continue
        w, h, adv, dY, dX, bmp = font["g"][cp]
        gx0 = cx + dX
        gy0 = y_top + ascent - dY
        for j in range(h):
            yy = gy0 + j
            if yy < 0 or yy >= img.height:
                continue
            row_off = j * w
            for i in range(w):
                xx = gx0 + i
                if xx < 0 or xx >= img.width:
                    continue
                a = bmp[row_off + i]
                if a == 255:
                    px[xx, yy] = fg_rgb
                elif a > 0:
                    r0, g0, b0 = px[xx, yy]
                    px[xx, yy] = (
                        (fg_rgb[0] * a + r0 * (255 - a)) // 255,
                        (fg_rgb[1] * a + g0 * (255 - a)) // 255,
                        (fg_rgb[2] * a + b0 * (255 - a)) // 255,
                    )
        cx += adv
    return cx - x


def split_bus(line: str):
    if len(line) < 2 or not line[0].isdigit():
        return None
    i = 0
    while i < len(line) and line[i].isdigit():
        i += 1
    if 0 < i < len(line):
        return line[:i], line[i:]
    return None


def is_ubahn(line: str) -> bool:
    return len(line) == 2 and line[0].upper() == "U" and line[1].isdigit()


def fmt_line(line: str) -> str:
    return line


def ubahn_pill_char(name: str):
    if len(name) == 2 and name[0].upper() == "U" and "1" <= name[1] <= "6":
        return chr(0xE010 + int(name[1]))
    return None


def render_screen(fonts: dict, cnt_rows: int, items: list, fg_hex="#FFB414", bg_rgb=(11, 13, 6), smooth=False) -> Image.Image:
    W, H = 320, 170
    r = int(fg_hex[1:3], 16)
    g = int(fg_hex[3:5], 16)
    b = int(fg_hex[5:7], 16)
    fg565 = rgb_to_565(r, g, b)
    fg_rgb = c565_to_rgb(fg565)
    sec_rgb = c565_to_rgb(dim565(fg565, 58))
    bg_rgb = c565_to_rgb(rgb_to_565(*bg_rgb))

    pref = "wl_smooth_" if smooth else "wl_font_"
    pf = fonts[pref + ("42" if cnt_rows <= 2 else ("32" if cnt_rows == 3 else "22"))]
    sf_bus = fonts[pref + ("32" if cnt_rows <= 2 else ("22" if cnt_rows == 3 else "16"))]
    mf = fonts[pref + ("22" if cnt_rows <= 3 else "16")]
    secf = fonts[pref + ("22" if cnt_rows <= 3 else "16")]

    px_margin = 6
    sep_h = 2
    sec_gap = 8 if cnt_rows <= 2 else 6
    row_h = H // cnt_rows
    slot_h = row_h - sep_h

    def meas_left(name):
        pc = ubahn_pill_char(name)
        if pc:
            return text_width(pf, pc)
        sp = split_bus(name)
        if sp:
            return text_width(pf, sp[0]) + text_width(sf_bus, sp[1]) + 1
        return text_width(pf, fmt_line(name))

    def meas_pri(pri):
        return text_width(pf, pri) if pri else 0

    def meas_sec(sec):
        return text_width(secf, sec) if sec else 0

    max_l = max((meas_left(it[0]) for it in items[:cnt_rows]), default=1)
    max_pri = max([meas_pri("88")] + [meas_pri(it[2]) for it in items[:cnt_rows]])
    max_sec = max([meas_sec("88")] + [meas_sec(it[3]) for it in items[:cnt_rows]])
    max_r = max(1, max_pri + ((sec_gap + max_sec) if max_sec > 0 else 0))

    img = Image.new("RGB", (W, H), bg_rgb)
    draw = ImageDraw.Draw(img)

    for idx in range(min(cnt_rows, len(items))):
        name, dest_lines, pri, sec = items[idx]
        row_y = idx * row_h

        # Left slot
        sp = split_bus(name)
        pri_y = (slot_h - pf["yAdvance"]) // 2
        base_y = pri_y + pf["ascent"]
        pc = ubahn_pill_char(name)
        if pc:
            draw_string(img, pf, pc, px_margin, row_y + pri_y, fg_rgb, bg_rgb)
        elif sp:
            mw = draw_string(img, pf, sp[0], px_margin, row_y + pri_y, fg_rgb, bg_rgb)
            draw_string(img, sf_bus, sp[1], px_margin + mw + 1, row_y + base_y - sf_bus["ascent"], fg_rgb, bg_rgb)
        else:
            draw_string(img, pf, fmt_line(name), px_margin, row_y + pri_y, fg_rgb, bg_rgb)

        # Right slot: 2 columns aligned to shared center spine (col 1 right-aligned, col 2 left-aligned)
        right_edge = W - px_margin
        pri_right_edge = (right_edge - max_sec - sec_gap) if max_sec > 0 else right_edge
        if sec:
            sx = pri_right_edge + sec_gap
            draw_string(img, secf, sec, sx, row_y + base_y - secf["ascent"], sec_rgb, bg_rgb)
        if pri:
            pw = text_width(pf, pri)
            draw_string(img, pf, pri, pri_right_edge - pw, row_y + pri_y, fg_rgb, bg_rgb)

        # Middle slot
        mid_x = px_margin + max_l + 10
        mid_w = max(20, W - max_l - max_r - px_margin * 2 - 20)
        vis = [ln for ln in dest_lines if ln]
        mh = mf["yAdvance"]
        total_mh = len(vis) * mh + (len(vis) - 1) * 2
        first_y = (slot_h - total_mh) // 2
        mid_clip = Image.new("RGB", (mid_w, slot_h), bg_rgb)
        for j, ln in enumerate(vis):
            draw_string(mid_clip, mf, ln, 0, first_y + j * (mh + 2), fg_rgb, bg_rgb)
        img.paste(mid_clip, (mid_x, row_y))

        if idx > 0:
            draw.rectangle([0, row_y - sep_h, W, row_y - 1], fill=(0, 0, 0))

    return img


def main():
    fonts = load_vlw_arrays("sketch/wl_fonts.h")
    out_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/wl_preview.png"
    fg = sys.argv[2] if len(sys.argv) > 2 else "#FFB414"

    p1 = render_screen(fonts, 1, [("13A", ["Alser Straße", "Skodagasse"], "1", "8")], fg)
    p2 = render_screen(fonts, 2, [
        ("71", [f"Schottenring {UBAHN}"], "5", "18"),
        ("U3", ["Ottakring"], "4", "8"),
    ], fg)
    p3 = render_screen(fonts, 3, [
        ("71", [f"Schottenring {UBAHN}"], "8", "18"),
        ("13A", ["Alser Straße"], "1", "9"),
        ("U3", ["Ottakring"], "4", "12"),
    ], fg)
    p4 = render_screen(fonts, 4, [
        ("71", [f"Schottenring {UBAHN}"], "5", "18"),
        ("18", [f"Stadion {UBAHN}"], "3", "11"),
        ("18", ["Linzer Straße"], "8", "14"),
        ("U3", ["Ottakring"], "4", "9"),
    ], fg)

    # Digit & glyph specimen panel
    spec = Image.new("RGB", (660, 190), (11, 13, 6))
    fg_rgb = c565_to_rgb(rgb_to_565(int(fg[1:3], 16), int(fg[3:5], 16), int(fg[5:7], 16)))
    draw_string(spec, fonts["wl_font_42"], f"0123456789 {UBAHN}1 {UBAHN}3 {UBAHN}4", 10, 6, fg_rgb, (11, 13, 6))
    draw_string(spec, fonts["wl_font_32"], f"0123456789 18 71 13A 74A {UBAHN}3 {UBAHN}6", 10, 68, fg_rgb, (11, 13, 6))
    draw_string(spec, fonts["wl_font_22"], f"0123456789 ÄÖÜäöüß Alser Straße Schottenring {UBAHN}", 10, 118, fg_rgb, (11, 13, 6))
    draw_string(spec, fonts["wl_font_16"], f"0123456789 ÄÖÜäöüß Linzer Straße Stadion {UBAHN} Hütteldorf", 10, 156, fg_rgb, (11, 13, 6))

    # Assemble 2x2 contact sheet (2x scaled for crisp viewing) + specimen strip
    sheet = Image.new("RGB", (660, 560), (30, 30, 30))
    sheet.paste(p1, (8, 8))
    sheet.paste(p2, (334, 8))
    sheet.paste(p3, (8, 186))
    sheet.paste(p4, (334, 186))
    sheet.paste(spec, (0, 366))
    sheet.save(out_path)
    print(f"Saved pixel-exact contact sheet to {out_path}")


if __name__ == "__main__":
    main()
