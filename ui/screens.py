"""
Screen mock-ups for the MicroCockpit 1.9" 320x170 display (rendered at 4x and downsampled).
These are the reference designs the firmware (LVGL/LovyanGFX) reproduces 1:1.

python screens.py -> out/pfd_glass.png, out/sixpack_classic.png, out/warbird.png,
                     out/gauge_asi.png, out/gauge_clock.png
"""
import math
import os

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
W, H = 320, 170
S = 4  # supersampling

FONT_B = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"
FONT_R = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def font(px, mono=True):
    path = FONT_B if mono else FONT_R
    if not os.path.exists(path):
        import matplotlib
        path = os.path.join(os.path.dirname(matplotlib.__file__), "mpl-data", "fonts", "ttf",
                            "DejaVuSansMono-Bold.ttf" if mono else "DejaVuSans-Bold.ttf")
    return ImageFont.truetype(path, int(px * S))


def s(v):
    return v * S


def wd(v):
    return max(1, int(round(v * S)))


def rot(px, py, cx, cy, a):
    ca, sa = math.cos(a), math.sin(a)
    dx, dy = px - cx, py - cy
    return cx + dx * ca - dy * sa, cy + dx * sa + dy * ca


def text_c(d, xy, txt, f, fill):
    l, t, r, b = d.textbbox((0, 0), txt, font=f)
    d.text((xy[0] - (r - l) / 2, xy[1] - (b - t) / 2 - t), txt, font=f, fill=fill)


def text_r(d, xy, txt, f, fill):
    l, t, r, b = d.textbbox((0, 0), txt, font=f)
    d.text((xy[0] - (r - l), xy[1] - (b - t) / 2 - t), txt, font=f, fill=fill)


# ---------------------------------------------------------------------------
# Glass PFD
# ---------------------------------------------------------------------------
def pfd_glass(roll=-14.0, pitch=4.0, ias=62, alt=137, vs=2.4, hdg=312, volts=11.6, amps=14.2,
              mah=1320, lq=99, sats=14, timer="04:37", thr=58):
    img = Image.new("RGB", (s(W), s(H)), (0, 0, 0))
    d = ImageDraw.Draw(img)
    # attitude area
    ax0, ax1, ay0, ay1 = 52, 268, 16, 148
    cx, cy = (ax0 + ax1) / 2, (ay0 + ay1) / 2 + 2
    ppd = 2.6  # pixels per degree pitch
    r = math.radians(roll)
    hz = Image.new("RGB", (s(W), s(H)))
    hd = ImageDraw.Draw(hz)
    big = 400
    horizon_y = cy + pitch * ppd
    sky = [(cx - big, horizon_y - big), (cx + big, horizon_y - big), (cx + big, horizon_y), (cx - big, horizon_y)]
    gnd = [(cx - big, horizon_y), (cx + big, horizon_y), (cx + big, horizon_y + big), (cx - big, horizon_y + big)]
    # gradient sky
    for i in range(0, 60):
        y0 = horizon_y - big + i * big / 60
        col = (int(18 + i * 0.9), int(80 + i * 1.6), int(170 + i * 1.0))
        poly = [(cx - big, y0), (cx + big, y0), (cx + big, y0 + big / 60 + 1), (cx - big, y0 + big / 60 + 1)]
        hd.polygon([(s(a), s(b)) for a, b in (rot(x, y, cx, cy, -r) for x, y in poly)], fill=col)
    for i in range(0, 40):
        y0 = horizon_y + i * big / 40
        col = (int(150 - i * 1.6), int(95 - i * 1.0), int(40 - i * 0.4))
        poly = [(cx - big, y0), (cx + big, y0), (cx + big, y0 + big / 40 + 1), (cx - big, y0 + big / 40 + 1)]
        hd.polygon([(s(a), s(b)) for a, b in (rot(x, y, cx, cy, -r) for x, y in poly)], fill=col)
    p1, p2 = rot(cx - big, horizon_y, cx, cy, -r), rot(cx + big, horizon_y, cx, cy, -r)
    hd.line([(s(p1[0]), s(p1[1])), (s(p2[0]), s(p2[1]))], fill=(255, 255, 255), width=wd(1.2))
    # pitch ladder
    fl = font(6.5)
    for deg in range(-30, 35, 5):
        if deg == 0:
            continue
        y = horizon_y - deg * ppd
        half = 18 if deg % 10 == 0 else 8
        a, b = rot(cx - half, y, cx, cy, -r), rot(cx + half, y, cx, cy, -r)
        if abs(y - cy) > 48:
            continue
        hd.line([(s(a[0]), s(a[1])), (s(b[0]), s(b[1]))], fill=(255, 255, 255), width=wd(1))
        if deg % 10 == 0:
            for side in (-1, 1):
                tx, ty = rot(cx + side * (half + 8), y, cx, cy, -r)
                text_c(hd, (s(tx), s(ty)), str(abs(deg)), fl, (255, 255, 255))
    mask = Image.new("L", (s(W), s(H)), 0)
    ImageDraw.Draw(mask).rectangle([s(ax0), s(ay0), s(ax1), s(ay1)], fill=255)
    img.paste(hz, (0, 0), mask)
    # roll arc
    R = 56
    for a_deg in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
        a = math.radians(a_deg - 90)
        l = 7 if a_deg % 30 == 0 else 4
        x1, y1 = cx + R * math.cos(a), cy + R * math.sin(a)
        x2, y2 = cx + (R + l) * math.cos(a), cy + (R + l) * math.sin(a)
        d.line([(s(x1), s(y1)), (s(x2), s(y2))], fill=(255, 255, 255), width=wd(1.1))
    d.arc([s(cx - R), s(cy - R), s(cx + R), s(cy + R)], 210, 330, fill=(255, 255, 255), width=wd(1.1))
    d.polygon([(s(cx), s(cy - R + 0.5)), (s(cx - 4), s(cy - R - 6)), (s(cx + 4), s(cy - R - 6))], fill=(255, 255, 255))
    # roll pointer (moves with bank)
    tri = [(cx, cy - R + 1), (cx - 4, cy - R + 8), (cx + 4, cy - R + 8)]
    tri = [rot(x, y, cx, cy, -r) for x, y in tri]
    d.polygon([(s(x), s(y)) for x, y in tri], fill=(255, 255, 255))
    # aircraft symbol
    yel = (255, 214, 0)
    outline = (0, 0, 0)
    for side in (-1, 1):
        wing = [(cx + side * 12, cy), (cx + side * 34, cy), (cx + side * 34, cy + 3), (cx + side * 15, cy + 3), (cx + side * 12, cy + 7)]
        d.polygon([(s(x), s(y)) for x, y in wing], fill=yel, outline=outline, width=wd(0.6))
    d.polygon([(s(cx), s(cy)), (s(cx - 9), s(cy + 6)), (s(cx + 9), s(cy + 6))], fill=yel, outline=outline, width=wd(0.6))
    # flight path marker (green)
    fpm = (cx + 6, cy - 8)
    d.ellipse([s(fpm[0] - 3.5), s(fpm[1] - 3.5), s(fpm[0] + 3.5), s(fpm[1] + 3.5)], outline=(60, 255, 90), width=wd(1.1))
    for dx, dy in ((-7, 0), (3.5, 0), (0, -6)):
        x0, y0 = fpm[0] + (dx if dx < 0 else dx), fpm[1] + dy
        if dy:
            d.line([(s(fpm[0]), s(fpm[1] - 3.5)), (s(fpm[0]), s(fpm[1] - 7))], fill=(60, 255, 90), width=wd(1.1))
        else:
            xa = fpm[0] - 3.5 if dx < 0 else fpm[0] + 3.5
            xb = fpm[0] - 8 if dx < 0 else fpm[0] + 8
            d.line([(s(xa), s(fpm[1])), (s(xb), s(fpm[1]))], fill=(60, 255, 90), width=wd(1.1))

    tape_bg = (20, 22, 28)
    white = (240, 240, 240)
    # airspeed tape
    tx0, tx1 = 4, 46
    d.rectangle([s(tx0), s(ay0), s(tx1), s(ay1)], fill=tape_bg)
    f8 = font(8)
    for v in range(ias - 30, ias + 31):
        if v < 0 or v % 5:
            continue
        y = cy - (v - ias) * 2.1
        if y < ay0 + 3 or y > ay1 - 3:
            continue
        d.line([(s(tx1 - (7 if v % 10 == 0 else 4)), s(y)), (s(tx1), s(y))], fill=white, width=wd(1))
        if v % 10 == 0:
            text_r(d, (s(tx1 - 9), s(y)), str(v), f8, white)
    # speed bands
    for lo, hi, col in ((0, 30, (220, 40, 40)), (30, 45, (230, 200, 40)), (45, 95, (40, 190, 70)), (95, 120, (230, 200, 40))):
        ya = cy - (lo - ias) * 2.1
        yb = cy - (hi - ias) * 2.1
        ya, yb = max(min(ya, ay1), ay0), max(min(yb, ay1), ay0)
        if ya > yb:
            d.rectangle([s(tx1 - 2), s(yb), s(tx1), s(ya)], fill=col)
    # ias box
    box = [(tx0 - 1, cy - 9), (tx1 - 6, cy - 9), (tx1 - 1, cy), (tx1 - 6, cy + 9), (tx0 - 1, cy + 9)]
    d.polygon([(s(x), s(y)) for x, y in box], fill=(0, 0, 0), outline=white, width=wd(1))
    text_c(d, (s((tx0 + tx1 - 6) / 2), s(cy)), str(ias), font(11), white)
    d.text((s(tx0 + 2), s(ay0 - 13)), "IAS km/h", font=font(6), fill=(150, 200, 255))

    # altitude tape
    ax_0, ax_1 = 272, 314
    d.rectangle([s(ax_0), s(ay0), s(ax_1), s(ay1)], fill=tape_bg)
    for v in range(alt - 60, alt + 61):
        if v % 10:
            continue
        y = cy - (v - alt) * 1.05
        if y < ay0 + 3 or y > ay1 - 3:
            continue
        d.line([(s(ax_0), s(y)), (s(ax_0 + (7 if v % 20 == 0 else 4)), s(y))], fill=white, width=wd(1))
        if v % 20 == 0:
            d.text((s(ax_0 + 9), s(y - 5.5)), str(v), font=f8, fill=white)
    box = [(ax_1 + 1, cy - 9), (ax_0 + 6, cy - 9), (ax_0 + 1, cy), (ax_0 + 6, cy + 9), (ax_1 + 1, cy + 9)]
    d.polygon([(s(x), s(y)) for x, y in box], fill=(0, 0, 0), outline=white, width=wd(1))
    text_c(d, (s((ax_0 + ax_1 + 6) / 2), s(cy)), str(alt), font(11), white)
    d.text((s(ax_0 + 2), s(ay0 - 13)), "ALT m", font=font(6), fill=(150, 200, 255))
    # VSI trend (magenta)
    vy = cy - vs * 9
    d.rectangle([s(ax_0 - 3), s(min(cy, vy)), s(ax_0 - 1), s(max(cy, vy))], fill=(235, 60, 235))
    d.text((s(ax_0 - 26), s(ay1 - 12)), f"{vs:+.1f}", font=font(7), fill=(235, 60, 235))

    # heading tape (bottom)
    hy0 = 150
    d.rectangle([s(52), s(hy0), s(268), s(168)], fill=tape_bg)
    labels = {0: "N", 90: "E", 180: "S", 270: "W", 30: "3", 60: "6", 120: "12", 150: "15", 210: "21", 240: "24", 300: "30", 330: "33"}
    for h in range(hdg - 50, hdg + 51):
        if h % 5:
            continue
        x = cx + (h - hdg) * 2.0
        if x < 56 or x > 264:
            continue
        hh = h % 360
        d.line([(s(x), s(hy0)), (s(x), s(hy0 + (5 if hh % 10 == 0 else 3)))], fill=white, width=wd(1))
        if hh in labels:
            text_c(d, (s(x), s(hy0 + 11)), labels[hh], font(7), (255, 214, 0) if hh % 90 == 0 else white)
    d.rectangle([s(cx - 12), s(hy0 - 1), s(cx + 12), s(hy0 + 11)], fill=(0, 0, 0), outline=white, width=wd(1))
    text_c(d, (s(cx), s(hy0 + 5)), f"{hdg:03d}", font(8), white)
    # waypoint/home bug
    hb = cx + (((285 - hdg + 180) % 360) - 180) * 2.0
    d.polygon([(s(hb), s(hy0 + 1)), (s(hb - 3), s(hy0 + 6)), (s(hb + 3), s(hy0 + 6))], fill=(60, 230, 255))

    # top status bar
    d.rectangle([0, 0, s(W), s(13)], fill=(10, 12, 16))
    f7 = font(7)
    batt_col = (80, 230, 110) if volts > 10.8 else (255, 170, 0)
    d.text((s(4), s(2.5)), f"{volts:.1f}V", font=f7, fill=batt_col)
    d.text((s(38), s(2.5)), f"{amps:.1f}A", font=f7, fill=white)
    d.text((s(70), s(2.5)), f"{mah}mAh", font=f7, fill=white)
    d.text((s(122), s(2.5)), f"THR {thr}%", font=f7, fill=white)
    d.text((s(172), s(2.5)), f"LQ {lq}", font=f7, fill=(80, 230, 110))
    d.text((s(208), s(2.5)), f"SAT {sats}", font=f7, fill=(80, 230, 110))
    d.text((s(252), s(2.5)), f"⏱{timer}", font=f7, fill=(255, 214, 0)) if False else d.text((s(250), s(2.5)), f"T {timer}", font=f7, fill=(255, 214, 0))
    # left/right bottom info boxes
    d.rectangle([s(4), s(hy0), s(46), s(168)], fill=tape_bg)
    d.text((s(6), s(hy0 + 1)), "HOME", font=font(5.5), fill=(150, 200, 255))
    d.text((s(6), s(hy0 + 8)), "420m", font=font(7), fill=(60, 230, 255))
    d.rectangle([s(272), s(hy0), s(314), s(168)], fill=tape_bg)
    d.text((s(274), s(hy0 + 1)), "WIND", font=font(5.5), fill=(150, 200, 255))
    d.text((s(274), s(hy0 + 8)), "↙ 4m/s", font=font(7), fill=white)
    return img.resize((W, H), Image.LANCZOS)


# ---------------------------------------------------------------------------
# Classic analog six-pack (scaled to 320x170)
# ---------------------------------------------------------------------------
def dial(d, cx, cy, R, ticks, labels, needle_deg, title, unit, bg=(18, 18, 18), needle2=None, arcs=()):
    d.ellipse([s(cx - R - 2), s(cy - R - 2), s(cx + R + 2), s(cy + R + 2)], fill=(70, 70, 72))
    d.ellipse([s(cx - R), s(cy - R), s(cx + R), s(cy + R)], fill=bg)
    for a0, a1, col in arcs:
        d.arc([s(cx - R + 3), s(cy - R + 3), s(cx + R - 3), s(cy + R - 3)], a0 - 90, a1 - 90, fill=col, width=wd(2.5))
    for a, major in ticks:
        ar = math.radians(a - 90)
        l = 6 if major else 3
        d.line([(s(cx + (R - 1) * math.cos(ar)), s(cy + (R - 1) * math.sin(ar))),
                (s(cx + (R - 1 - l) * math.cos(ar)), s(cy + (R - 1 - l) * math.sin(ar)))], fill=(235, 235, 230), width=wd(1))
    fl = font(R * 0.165)
    for a, txt in labels:
        ar = math.radians(a - 90)
        text_c(d, (s(cx + (R - 13) * math.cos(ar)), s(cy + (R - 13) * math.sin(ar))), txt, fl, (235, 235, 230))
    text_c(d, (s(cx), s(cy - R * 0.30)), title, font(R * 0.13), (200, 200, 190))
    text_c(d, (s(cx), s(cy + R * 0.36)), unit, font(R * 0.13), (200, 200, 190))
    for nd, length, width in ([(needle_deg, R - 6, 2.2)] + ([(needle2, R - 16, 3.0)] if needle2 is not None else [])):
        ar = math.radians(nd - 90)
        d.line([(s(cx - 6 * math.cos(ar)), s(cy - 6 * math.sin(ar))), (s(cx + length * math.cos(ar)), s(cy + length * math.sin(ar)))],
               fill=(250, 250, 250), width=wd(width))
    d.ellipse([s(cx - 3), s(cy - 3), s(cx + 3), s(cy + 3)], fill=(40, 40, 40), outline=(200, 200, 200))


def attitude_dial(d, img, cx, cy, R, roll, pitch):
    sub = Image.new("RGB", (s(2 * R), s(2 * R)))
    sd = ImageDraw.Draw(sub)
    hy = R + pitch * 1.6
    sd.rectangle([0, 0, s(2 * R), s(hy)], fill=(40, 120, 215))
    sd.rectangle([0, s(hy), s(2 * R), s(2 * R)], fill=(120, 75, 35))
    sd.line([(0, s(hy)), (s(2 * R), s(hy))], fill=(255, 255, 255), width=wd(1.2))
    for deg in (-20, -10, 10, 20):
        y = hy - deg * 1.6
        half = 10 if abs(deg) == 20 else 6
        sd.line([(s(R - half), s(y)), (s(R + half), s(y))], fill=(255, 255, 255), width=wd(1))
    sub = sub.rotate(roll, resample=Image.BICUBIC, center=(s(R), s(R)))
    m = Image.new("L", sub.size, 0)
    ImageDraw.Draw(m).ellipse([0, 0, s(2 * R) - 1, s(2 * R) - 1], fill=255)
    d.ellipse([s(cx - R - 2), s(cy - R - 2), s(cx + R + 2), s(cy + R + 2)], fill=(70, 70, 72))
    img.paste(sub, (int(s(cx - R)), int(s(cy - R))), m)
    for a in (-60, -30, -20, -10, 0, 10, 20, 30, 60):
        ar = math.radians(a - 90)
        d.line([(s(cx + (R - 1) * math.cos(ar)), s(cy + (R - 1) * math.sin(ar))),
                (s(cx + (R - 6) * math.cos(ar)), s(cy + (R - 6) * math.sin(ar)))], fill=(255, 255, 255), width=wd(1))
    o = (255, 150, 0)
    d.line([(s(cx - 16), s(cy)), (s(cx - 5), s(cy))], fill=o, width=wd(2.2))
    d.line([(s(cx + 5), s(cy)), (s(cx + 16), s(cy))], fill=o, width=wd(2.2))
    d.ellipse([s(cx - 2), s(cy - 2), s(cx + 2), s(cy + 2)], fill=o)


def sixpack(roll=-14, pitch=4, ias=62, alt=137, vs=2.4, hdg=312):
    img = Image.new("RGB", (s(W), s(H)), (34, 36, 38))
    d = ImageDraw.Draw(img)
    R = 38
    xs = [53, 160, 267]
    ys = [44, 126]
    # ASI 0..140 km/h over 0..320 deg
    asi_a = lambda v: v / 140 * 300 - 150
    dial(d, xs[0], ys[0], R, [(asi_a(v), v % 20 == 0) for v in range(0, 141, 10)],
         [(asi_a(v), str(v)) for v in range(0, 141, 20)], asi_a(ias), "AIRSPEED", "km/h",
         arcs=[(asi_a(30), asi_a(45), (255, 255, 255)), (asi_a(45), asi_a(95), (40, 180, 60)), (asi_a(95), asi_a(120), (230, 200, 40))])
    attitude_dial(d, img, xs[1], ys[0], R, roll, pitch)
    d = ImageDraw.Draw(img)
    # altimeter 0..1000 m, two needles
    dial(d, xs[2], ys[0], R, [(v * 36, v % 2 == 0) for v in range(10)], [(v * 36, str(v)) for v in range(10)],
         (alt % 100) / 100 * 360, "ALT", "x100 m", needle2=alt / 1000 * 360)
    # turn coordinator
    dial(d, xs[0], ys[1], R, [], [(-118, "L"), (118, "R")], 0, "TURN", "2 MIN")
    cx0, cy0 = xs[0], ys[1]
    d.ellipse([s(cx0 - R + 6), s(cy0 - R + 6), s(cx0 + R - 6), s(cy0 + R - 6)], fill=(18, 18, 18))
    for a in (180, 160, 0, 20):
        ar = math.radians(a)
        d.line([(s(cx0 + (R - 1) * math.cos(ar)), s(cy0 + (R - 1) * math.sin(ar))), (s(cx0 + (R - 9) * math.cos(ar)), s(cy0 + (R - 9) * math.sin(ar)))], fill=(235, 235, 230), width=wd(1.6))
    text_c(d, (s(cx0), s(cy0 - R * 0.42)), "TURN COORD", font(R * 0.12), (200, 200, 190))
    tc = [(-26, 0), (-4, -1.5), (-3, -5), (3, -5), (4, -1.5), (26, 0), (26, 2), (4, 2), (2, 8), (-2, 8), (-4, 2), (-26, 2)]
    ang = math.radians(roll * 1.3)
    d.polygon([(s(cx0 + x * math.cos(ang) - y * math.sin(ang)), s(cy0 + x * math.sin(ang) + y * math.cos(ang))) for x, y in tc], fill=(240, 240, 240))
    d.rounded_rectangle([s(cx0 - 14), s(cy0 + 18), s(cx0 + 14), s(cy0 + 25)], radius=s(3.5), outline=(200, 200, 200), width=wd(1))
    d.ellipse([s(cx0 - 3.2), s(cy0 + 18.3), s(cx0 + 3.2), s(cy0 + 24.7)], fill=(20, 20, 20), outline=(220, 220, 220))
    # heading indicator
    hi = Image.new("RGB", (s(2 * R), s(2 * R)), (18, 18, 18))
    hd = ImageDraw.Draw(hi)
    for a in range(0, 360, 10):
        ar = math.radians(a - 90)
        l = 6 if a % 30 == 0 else 3
        hd.line([(s(R + (R - 1) * math.cos(ar)), s(R + (R - 1) * math.sin(ar))),
                 (s(R + (R - 1 - l) * math.cos(ar)), s(R + (R - 1 - l) * math.sin(ar)))], fill=(235, 235, 230), width=wd(1))
    labs = {0: "N", 90: "E", 180: "S", 270: "W", 30: "3", 60: "6", 120: "12", 150: "15", 210: "21", 240: "24", 300: "30", 330: "33"}
    for a, t in labs.items():
        ar = math.radians(a - 90)
        text_c(hd, (s(R + (R - 14) * math.cos(ar)), s(R + (R - 14) * math.sin(ar))), t, font(7), (235, 235, 230))
    hi = hi.rotate(hdg, resample=Image.BICUBIC, center=(s(R), s(R)))
    m = Image.new("L", hi.size, 0)
    ImageDraw.Draw(m).ellipse([0, 0, s(2 * R) - 1, s(2 * R) - 1], fill=255)
    d.ellipse([s(xs[1] - R - 2), s(ys[1] - R - 2), s(xs[1] + R + 2), s(ys[1] + R + 2)], fill=(70, 70, 72))
    img.paste(hi, (int(s(xs[1] - R)), int(s(ys[1] - R))), m)
    d = ImageDraw.Draw(img)
    cx, cy = xs[1], ys[1]
    plane = [(0, -14), (2, -4), (12, 2), (12, 4), (2, 2), (1.5, 9), (5, 12), (-5, 12), (-1.5, 9), (-2, 2), (-12, 4), (-12, 2), (-2, -4)]
    d.polygon([(s(cx + x), s(cy + y)) for x, y in plane], fill=(255, 150, 0))
    # VSI -10..+10 m/s
    vsi_a = lambda v: -90 + v / 10 * 165
    dial(d, xs[2], ys[1], R, [(vsi_a(v), v % 5 == 0) for v in range(-10, 11)], [(vsi_a(v), str(abs(v))) for v in (-5, 0, 5)],
         vsi_a(vs), "CLIMB", "m/s")
    return img.resize((W, H), Image.LANCZOS)


def warbird(ias=62, alt=137, volts=11.6, thr=58):
    """Night-lit radium-style gauges + engine strip (for WWII scale models)."""
    img = Image.new("RGB", (s(W), s(H)), (12, 12, 10))
    d = ImageDraw.Draw(img)
    green = (140, 255, 120)
    R = 50
    for (cx, cy, title, unit, maxv, val, step) in ((60, 85, "SPEED", "km/h", 160, ias, 20), (260, 85, "ALT", "m", 400, alt, 50)):
        d.ellipse([s(cx - R - 3), s(cy - R - 3), s(cx + R + 3), s(cy + R + 3)], fill=(55, 50, 40))
        d.ellipse([s(cx - R), s(cy - R), s(cx + R), s(cy + R)], fill=(8, 8, 8))
        for v in range(0, maxv + 1, step // 2):
            a = math.radians(v / maxv * 300 - 150 - 90)
            l = 8 if v % step == 0 else 4
            d.line([(s(cx + (R - 2) * math.cos(a)), s(cy + (R - 2) * math.sin(a))), (s(cx + (R - 2 - l) * math.cos(a)), s(cy + (R - 2 - l) * math.sin(a)))], fill=green, width=wd(1.3))
            if v % step == 0:
                text_c(d, (s(cx + (R - 17) * math.cos(a)), s(cy + (R - 17) * math.sin(a))), str(v), font(7.5), green)
        text_c(d, (s(cx), s(cy + 13)), title, font(7), green)
        text_c(d, (s(cx), s(cy + 23)), unit, font(6.5), green)
        a = math.radians(val / maxv * 300 - 150 - 90)
        d.line([(s(cx), s(cy)), (s(cx + (R - 9) * math.cos(a)), s(cy + (R - 9) * math.sin(a)))], fill=(240, 240, 220), width=wd(2.6))
        d.ellipse([s(cx - 4), s(cy - 4), s(cx + 4), s(cy + 4)], fill=(60, 60, 50))
    # center engine strip
    x0 = 122
    for i, (lab, val, mx, unit) in enumerate((("VOLT", volts, 12.6, "V"), ("THR", thr, 100, "%"), ("RPM", 7400, 10000, ""))):
        y = 30 + i * 42
        d.text((s(x0), s(y - 12)), lab, font=font(7), fill=green)
        d.rectangle([s(x0), s(y), s(x0 + 76), s(y + 10)], outline=green, width=wd(1))
        frac = max(0, min(1, (val - (9.6 if lab == "VOLT" else 0)) / (mx - (9.6 if lab == "VOLT" else 0))))
        d.rectangle([s(x0 + 2), s(y + 2), s(x0 + 2 + 72 * frac), s(y + 8)], fill=green)
        text_r(d, (s(x0 + 76), s(y - 7)), f"{val:g}{unit}", font(7), (240, 240, 220))
    return img.resize((W, H), Image.LANCZOS)


def round_gauge(kind):
    """Square textures for the two printed/backlit standby gauges on the faceplate."""
    n = 256
    img = Image.new("RGB", (n, n), (25, 25, 25))
    d = ImageDraw.Draw(img)
    c = n / 2
    R = n / 2 - 2
    d.ellipse([c - R, c - R, c + R, c + R], fill=(12, 12, 12))
    f = ImageFont.truetype(FONT_R if os.path.exists(FONT_R) else FONT_B, 30)
    if kind == "clock":
        for i in range(60):
            a = math.radians(i * 6 - 90)
            l = 22 if i % 5 == 0 else 10
            d.line([(c + (R - 4) * math.cos(a), c + (R - 4) * math.sin(a)), (c + (R - 4 - l) * math.cos(a), c + (R - 4 - l) * math.sin(a))], fill=(235, 235, 230), width=5 if i % 5 == 0 else 2)
        for h, ang, ln, w in ((4, 4 * 30 + 37 * 0.5, R * 0.5, 9), (37, 37 * 6, R * 0.78, 6)):
            a = math.radians(ang - 90)
            d.line([(c, c), (c + ln * math.cos(a), c + ln * math.sin(a))], fill=(250, 250, 250), width=w)
        text_c(d, (c, c + R * 0.45), "CLOCK", ImageFont.truetype(FONT_R if os.path.exists(FONT_R) else FONT_B, 22), (200, 200, 190))
    else:  # compass card
        for i in range(0, 360, 10):
            a = math.radians(i - 90)
            l = 22 if i % 30 == 0 else 10
            d.line([(c + (R - 4) * math.cos(a), c + (R - 4) * math.sin(a)), (c + (R - 4 - l) * math.cos(a), c + (R - 4 - l) * math.sin(a))], fill=(235, 235, 230), width=4)
        for lab, ang in (("N", 0), ("E", 90), ("S", 180), ("W", 270)):
            a = math.radians(ang - 90)
            text_c(d, (c + (R - 50) * math.cos(a), c + (R - 50) * math.sin(a)), lab, f, (255, 200, 0) if lab == "N" else (235, 235, 230))
        d.polygon([(c, c - 40), (c + 9, c + 20), (c, c + 12), (c - 9, c + 20)], fill=(255, 150, 0))
    return img


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    pfd_glass().save(os.path.join(OUT, "pfd_glass.png"))
    sixpack().save(os.path.join(OUT, "sixpack_classic.png"))
    warbird().save(os.path.join(OUT, "warbird.png"))
    round_gauge("clock").save(os.path.join(OUT, "gauge_clock.png"))
    round_gauge("compass").save(os.path.join(OUT, "gauge_compass.png"))
    # 3x upscales for documentation
    for n in ("pfd_glass", "sixpack_classic", "warbird"):
        Image.open(os.path.join(OUT, n + ".png")).resize((W * 3, H * 3), Image.NEAREST).save(os.path.join(OUT, n + "_x3.png"))
    print("ok")
