"""App Store "Header" and "Search Results" picture for PhoneVIO: one universal 5244 x 2950 PNG for both
fields. Apple crops it hard; what must be seen (the slogan) sits in the safe area that third-party
guides give for the universal asset: 1402 x 962 at x 1921, y 660 (horizontally centred, upper middle).
Around it, as bleed, a point map with a camera path and keyframes in the icon's style.

python3 docs/store/make_banners.py <output folder> [--guide]   (--guide also writes a copy with the safe area drawn)
"""
import sys, os, math, random
from PIL import Image, ImageDraw, ImageFilter
sys.path.insert(0, os.path.dirname(__file__))
from make_screenshots import NAVY, NAVY2, ORANGE, BLUE, LIGHT, font

W, H = 5244, 2950
SAFE = (1921, 660, 1921 + 1402, 660 + 962)

def path_points():
    # a loop through the room, as a walked trajectory; passes around the safe area
    cx, cy = W / 2, 1141
    pts = []
    for i in range(400):
        t = i / 399 * 2 * math.pi
        r = 1.0 + 0.10 * math.sin(3 * t) + 0.05 * math.sin(7 * t + 1)
        pts.append((cx + 860 * r * math.cos(t + 0.3), cy + 400 * r * math.sin(t + 0.3) + 50 * math.sin(2 * t)))
    return pts

def make(out, guide=False):
    rnd = random.Random(7)
    bg = Image.new("RGB", (W, H)); g = ImageDraw.Draw(bg)
    for y in range(H):
        t = y / H
        g.line([(0, y), (W, y)], fill=tuple(int(a + (b - a) * t) for a, b in zip(NAVY, NAVY2)))
    # point map: warm and cool points, denser along the walls (an ellipse band around the centre)
    pts = Image.new("RGBA", (W, H), (0, 0, 0, 0)); p = ImageDraw.Draw(pts)
    warm = [(214, 170, 120), (190, 140, 95), (235, 205, 160), (160, 150, 140), (120, 150, 190)]
    for _ in range(14000):
        a = rnd.uniform(0, 2 * math.pi); rr = abs(rnd.gauss(1.35, 0.55))
        x = W / 2 + 1050 * rr * math.cos(a) + rnd.gauss(0, 60)
        y = 1141 + 560 * rr * math.sin(a) + rnd.gauss(0, 45)
        s = rnd.choice([7, 9, 11, 14])
        c = rnd.choice(warm)
        p.rectangle([x, y, x + s, y + s], fill=c + (rnd.randint(110, 230),))
    bg.paste(pts, (0, 0), pts)
    # camera path (orange) with keyframes (blue frusta) as in the icon
    d = ImageDraw.Draw(bg)
    path = path_points()
    d.line(path, fill=ORANGE, width=26, joint="curve")
    for i in range(0, len(path) - 5, 32):
        (x0, y0), (x1, y1) = path[i], path[i + 4]
        a = math.atan2(y1 - y0, x1 - x0)
        n = (-math.sin(a), math.cos(a))
        tip = (x0 + 70 * math.cos(a), y0 + 70 * math.sin(a))
        b1 = (x0 - 40 * math.cos(a) + 55 * n[0], y0 - 40 * math.sin(a) + 55 * n[1])
        b2 = (x0 - 40 * math.cos(a) - 55 * n[0], y0 - 40 * math.sin(a) - 55 * n[1])
        d.polygon([tip, b1, b2], fill=BLUE, outline=LIGHT)
    sx, sy = path[0]; d.ellipse([sx - 40, sy - 40, sx + 40, sy + 40], outline=(255, 255, 255), width=14)
    # calm the centre so the slogan reads: a soft navy glow over the safe area
    glow = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    ImageDraw.Draw(glow).rounded_rectangle([SAFE[0] + 130, SAFE[1] + 200, SAFE[2] - 130, SAFE[3] - 200], 200, fill=NAVY + (240,))
    glow = glow.filter(ImageFilter.GaussianBlur(70))
    bg.paste(glow, (0, 0), glow)
    d = ImageDraw.Draw(bg)
    f = font(168, "Bold"); sub = font(60, "Regular")
    white = (255, 255, 255)
    lines = [[("The ", white), ("VIO lab", ORANGE)], [("on your ", white), ("phone", ORANGE), (".", white)]]
    y = SAFE[1] + 205
    for parts in lines:
        x = (W - sum(d.textlength(t, font=f) for t, _ in parts)) / 2
        for t, col in parts:
            d.text((x, y), t, font=f, fill=col); x += d.textlength(t, font=f)
        y += 210
    s = "Path and 3D map, live on iPhone"
    d.text(((W - d.textlength(s, font=sub)) / 2, y + 40), s, font=sub, fill=LIGHT)
    bg.save(out)
    if guide:
        gd = bg.copy(); ImageDraw.Draw(gd).rectangle(SAFE, outline=(255, 0, 0), width=8)
        gd.save(out.replace(".png", "-safe-area.png"))

if __name__ == "__main__":
    dst = sys.argv[1]; os.makedirs(dst, exist_ok=True)
    make(os.path.join(dst, "header-and-search-5244x2950.png"), "--guide" in sys.argv)
    print("made")
