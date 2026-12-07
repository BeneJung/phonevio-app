"""PhoneVIO app icon v3: the trajectory draws a "P". It starts at the dot at the bottom of the stem,
goes up, around the bowl, and ends in a camera frustum looking back at the stem, without touching it
(the loop is not closed, i.e. drift without loop closure). Flat 2D so the letter reads clearly.
Everything is centred on its ink bounding box. usage: make_icon_p.py OUTDIR"""
import os, sys
out = sys.argv[1]; os.makedirs(out, exist_ok=True)

SW = 60          # trajectory stroke width
DOT = 56         # start dot radius
# letter geometry (before centring)
stem_x, top_y, bot_y = 0, 0, 600         # stem from bottom (start) to top
bowl_r = 170                              # bowl radius
bowl_cx = 250                             # bowl centre x (straight top segment length)
bowl_bot = top_y + 2*bowl_r
corner = 70                               # rounded top-left corner
apex_x = bowl_cx - 10                     # path ends here, camera apex
plane_x = stem_x + SW/2 + 70              # image plane, leaves a gap to the stem
plane_h = 105                             # half height of the image plane
plane_w = 34                              # thickness of the image plane (light bar)

def build(ox, oy):
    X = lambda x: round(x + ox, 1); Y = lambda y: round(y + oy, 1)
    path = (f"M {X(stem_x)} {Y(bot_y)} L {X(stem_x)} {Y(top_y+corner)} "
            f"Q {X(stem_x)} {Y(top_y)} {X(stem_x+corner)} {Y(top_y)} L {X(bowl_cx)} {Y(top_y)} "
            f"A {bowl_r} {bowl_r} 0 0 1 {X(bowl_cx)} {Y(bowl_bot)} L {X(apex_x)} {Y(bowl_bot)}")
    cone = [(X(apex_x), Y(bowl_bot)), (X(plane_x+plane_w), Y(bowl_bot-plane_h)), (X(plane_x+plane_w), Y(bowl_bot+plane_h))]
    plane = [(X(plane_x), Y(bowl_bot-plane_h-6)), (X(plane_x+plane_w), Y(bowl_bot-plane_h)),
             (X(plane_x+plane_w), Y(bowl_bot+plane_h)), (X(plane_x), Y(bowl_bot+plane_h+6))]
    f = lambda pts: " ".join(f"{x},{y}" for x, y in pts)
    head = '<svg xmlns="http://www.w3.org/2000/svg" width="1024" height="1024" viewBox="0 0 1024 1024">\n'
    files = {
     "0-background.svg": head + '  <defs><linearGradient id="bg" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#0B1E3F"/>'
       '<stop offset="1" stop-color="#11707F"/></linearGradient></defs>\n  <rect width="1024" height="1024" fill="url(#bg)"/>\n</svg>\n',
     "1-trajectory.svg": head + f'  <path d="{path}" fill="none" stroke="#FFFFFF" stroke-width="{SW}" stroke-linecap="round" stroke-linejoin="round"/>\n'
       f'  <circle cx="{X(stem_x)}" cy="{Y(bot_y)}" r="{DOT}" fill="#FFFFFF"/>\n</svg>\n',
     "2-camera.svg": head + f'  <polygon points="{f(cone)}" fill="#FF7A45" stroke="#FF7A45" stroke-width="24" stroke-linejoin="round"/>\n'
       f'  <polygon points="{f(plane)}" fill="#FFD9C6" stroke="#FFD9C6" stroke-width="20" stroke-linejoin="round"/>\n</svg>\n',
    }
    # ink bounding box (analytic): stem/dot on the left & bottom, bowl on the right, top stroke
    x0 = min(stem_x - DOT, stem_x - SW/2) + ox; x1 = bowl_cx + bowl_r + SW/2 + ox
    y0 = top_y - SW/2 + oy;                    y1 = bot_y + DOT + oy
    return files, (x0, y0, x1, y1)

_, (x0, y0, x1, y1) = build(0, 0)
ox, oy = 512 - (x0 + x1)/2, 512 - (y0 + y1)/2
files, (x0, y0, x1, y1) = build(ox, oy)
for n, t in files.items(): open(os.path.join(out, n), "w").write(t)
body = lambda t: t.split("\n", 1)[1].rsplit("</svg>", 1)[0]
open(os.path.join(out, "preview-composite.svg"), "w").write(files["1-trajectory.svg"].split("\n")[0] + "\n" + "".join(body(files[n]) for n in sorted(files)) + "</svg>\n")
print(f"margins: left {x0:.0f} right {1024-x1:.0f} top {y0:.0f} bottom {1024-y1:.0f}")
