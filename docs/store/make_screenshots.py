"""App Store pictures for PhoneVIO: a raw iPhone screenshot on a background in the icon's colours,
with a headline above it. Output 1320 x 2868 (iPhone 6.9").

python3 docs/store/make_screenshots.py <folder with raw screenshots> <output folder>

The folder holds the raw screenshots (any iPhone size, portrait) named as in SHOTS below.
"""
import sys, os
from PIL import Image, ImageDraw, ImageFont, ImageFilter

W, H = 1320, 2868
NAVY, NAVY2 = (11, 30, 63), (22, 52, 96)
ORANGE, BLUE, LIGHT = (255, 166, 43), (95, 180, 240), (205, 235, 255)
FONT = "/System/Library/Fonts/SFNS.ttf"

# file stem -> (headline line 1, line 2 in orange, subline)
SHOTS = {   # output number: (raw file stem, line 1, line 2 in orange, subline)
    "1": ("IMG_2811", "Walk. Record.", "See your path.", "The camera's path and a 3D map, computed on your iPhone"),
    "2": ("IMG_2810", "Live while", "you record", "Map points follow the camera picture"),
    "3": ("IMG_2813", "Know how good", "every result is", "Path, drift, map points and camera delay"),
    "4": ("IMG_2814", "Take your data", "anywhere", "TUM, EuRoC or KITTI, with the map as a point cloud"),
    "5": ("IMG_2815", "All your", "recordings", "Each with its path, ready to open again"),
}

def font(size, weight):
    f = ImageFont.truetype(FONT, size)
    try: f.set_variation_by_name(weight)
    except Exception: pass
    return f

def centered(d, y, text, f, fill):
    w = d.textlength(text, font=f)
    d.text(((W - w) / 2, y), text, font=f, fill=fill)

def make(raw_path, texts, out_path):
    bg = Image.new("RGB", (W, H))
    g = ImageDraw.Draw(bg)
    for y in range(H):                      # vertical gradient navy -> lighter navy
        t = y / H
        g.line([(0, y), (W, y)], fill=tuple(int(a + (b - a) * t) for a, b in zip(NAVY, NAVY2)))
    # a few soft dots as in the icon
    dots = Image.new("RGBA", (W, H), (0, 0, 0, 0)); dd = ImageDraw.Draw(dots)
    for (x, y, r, c) in [(150, 260, 90, BLUE), (1180, 420, 60, ORANGE), (1100, 2650, 120, BLUE)]:
        dd.ellipse([x - r, y - r, x + r, y + r], fill=c + (60,))
    bg.paste(dots.filter(ImageFilter.GaussianBlur(40)), (0, 0), dots.filter(ImageFilter.GaussianBlur(40)))
    d = ImageDraw.Draw(bg)
    l1, l2, sub = texts
    centered(d, 170, l1, font(118, "Bold"), (255, 255, 255))
    centered(d, 310, l2, font(118, "Bold"), ORANGE)
    centered(d, 480, sub, font(46, "Regular"), LIGHT)

    shot = Image.open(raw_path).convert("RGB")
    sw = 1000; sh = round(shot.height * sw / shot.width)
    shot = shot.resize((sw, sh), Image.LANCZOS)
    x0, y0, bez, rad = (W - sw) // 2, 640, 22, 120
    # shadow, frame, screen with rounded corners
    sh_l = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    ImageDraw.Draw(sh_l).rounded_rectangle([x0 - bez, y0 - bez + 30, x0 + sw + bez, y0 + sh + bez + 30], rad + bez, fill=(0, 0, 0, 140))
    sh_l = sh_l.filter(ImageFilter.GaussianBlur(35))
    bg.paste(sh_l, (0, 0), sh_l)
    d = ImageDraw.Draw(bg)
    d.rounded_rectangle([x0 - bez, y0 - bez, x0 + sw + bez, y0 + sh + bez], rad + bez, fill=(20, 20, 24))
    mask = Image.new("L", (sw, sh), 0)
    ImageDraw.Draw(mask).rounded_rectangle([0, 0, sw - 1, sh - 1], rad, fill=255)
    bg.paste(shot, (x0, y0), mask)
    bg.save(out_path)

if __name__ == "__main__":
    src, dst = sys.argv[1], sys.argv[2]
    os.makedirs(dst, exist_ok=True)
    for n, (stem, *texts) in SHOTS.items():
        p = os.path.join(src, stem + ".png")
        if os.path.exists(p):
            make(p, texts, os.path.join(dst, f"store-{n}.png"))
            print("made", n, "from", stem)
