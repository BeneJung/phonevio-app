"""App Store "Header" (5244 x 2950) and "Search Results" (3840 x 1646) pictures for PhoneVIO:
navy background in the icon's colours, the slogan, and three phones with the app.

python3 docs/store/make_banners.py <folder with raw screenshots> <output folder>
"""
import sys, os
from PIL import Image, ImageDraw, ImageFilter
sys.path.insert(0, os.path.dirname(__file__))
from make_screenshots import NAVY, NAVY2, ORANGE, BLUE, LIGHT, font

PHONES = ["IMG_2810", "IMG_2811", "IMG_2814"]   # left, middle (front), right

def background(W, H):
    bg = Image.new("RGB", (W, H)); g = ImageDraw.Draw(bg)
    for y in range(H):
        t = y / H
        g.line([(0, y), (W, y)], fill=tuple(int(a + (b - a) * t) for a, b in zip(NAVY, NAVY2)))
    dots = Image.new("RGBA", (W, H), (0, 0, 0, 0)); dd = ImageDraw.Draw(dots)
    for (fx, fy, fr, c) in [(0.08, 0.15, 0.06, BLUE), (0.9, 0.2, 0.04, ORANGE), (0.85, 0.85, 0.08, BLUE), (0.12, 0.8, 0.05, ORANGE)]:
        x, y, r = fx * W, fy * H, fr * W
        dd.ellipse([x - r, y - r, x + r, y + r], fill=c + (55,))
    dots = dots.filter(ImageFilter.GaussianBlur(W // 60))
    bg.paste(dots, (0, 0), dots)
    return bg

def phone(raw, width):
    shot = Image.open(raw).convert("RGB")
    sw = width; sh = round(shot.height * sw / shot.width)
    shot = shot.resize((sw, sh), Image.LANCZOS)
    bez, rad = round(width * 0.022), round(width * 0.12)
    W, H = sw + 2 * bez, sh + 2 * bez
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d = ImageDraw.Draw(img)
    d.rounded_rectangle([0, 0, W - 1, H - 1], rad + bez, fill=(20, 20, 24, 255))
    mask = Image.new("L", (sw, sh), 0)
    ImageDraw.Draw(mask).rounded_rectangle([0, 0, sw - 1, sh - 1], rad, fill=255)
    img.paste(shot, (bez, bez), mask)
    return img

def put(bg, img, x, y):
    sh = Image.new("RGBA", bg.size, (0, 0, 0, 0))
    a = img.split()[3]
    blur = Image.new("RGBA", img.size, (0, 0, 0, 150)); blur.putalpha(a.point(lambda v: 150 if v else 0))
    sh.paste(blur, (x, y + img.height // 60))
    sh = sh.filter(ImageFilter.GaussianBlur(img.width // 25))
    bg.paste(sh, (0, 0), sh)
    bg.paste(img, (x, y), img)

def centered(d, W, y, text, f, fill):
    d.text(((W - d.textlength(text, font=f)) / 2, y), text, font=f, fill=fill)

def make(src, W, H, out):
    bg = background(W, H); d = ImageDraw.Draw(bg)
    s = H / 2950 if W / H < 2 else H / 1646 * 0.62
    title = font(round(230 * s), "Bold"); sub = font(round(92 * s), "Regular")
    line1, line2 = "Your phone,", "your VIO lab."
    w1, w2 = d.textlength(line1 + " ", font=title), d.textlength(line2, font=title)
    x = (W - w1 - w2) / 2; y = round(0.08 * H)
    d.text((x, y), line1 + " ", font=title, fill=(255, 255, 255))
    d.text((x + w1, y), line2, font=title, fill=ORANGE)
    centered(d, W, y + round(300 * s), "Camera and motion data, the path and a 3D map, computed on your iPhone", sub, LIGHT)
    top = y + round(520 * s)
    pw = round((H - top) * 0.62)          # phones run off the lower edge
    side = phone(os.path.join(src, PHONES[0] + ".png"), round(pw * 0.86))
    right = phone(os.path.join(src, PHONES[2] + ".png"), round(pw * 0.86))
    mid = phone(os.path.join(src, PHONES[1] + ".png"), pw)
    gap = round(pw * 0.12)
    put(bg, side, W // 2 - mid.width // 2 - gap - side.width, top + round(pw * 0.18))
    put(bg, right, W // 2 + mid.width // 2 + gap, top + round(pw * 0.18))
    put(bg, mid, W // 2 - mid.width // 2, top)
    bg.save(out)

if __name__ == "__main__":
    src, dst = sys.argv[1], sys.argv[2]
    os.makedirs(dst, exist_ok=True)
    make(src, 5244, 2950, os.path.join(dst, "header-5244x2950.png"))
    make(src, 3840, 1646, os.path.join(dst, "search-results-3840x1646.png"))
    print("made")
