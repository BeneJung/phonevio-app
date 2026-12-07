import os, sys
out = sys.argv[1]
os.makedirs(out, exist_ok=True)

# raw design coordinates (camera trajectory ending in a camera frustum)
start = (200, 812)
c1, c2 = (360, 812), (380, 640)
apex = (520, 580)
# frustum image-plane corners
quad = {"P1": (930, 485), "P2": (842, 551), "P3": (638, 279), "P4": (726, 213)}

pts = [start, c1, c2, apex] + list(quad.values())
xs, ys = [p[0] for p in pts], [p[1] for p in pts]
pad = 60  # account for stroke width / start dot
minx, maxx, miny, maxy = min(xs)-pad, max(xs)+pad, min(ys)-pad, max(ys)+pad
s = 700 / max(maxx-minx, maxy-miny)          # fit into ~70% of the canvas
cx, cy = (minx+maxx)/2, (miny+maxy)/2
T = lambda p: (round(512 + (p[0]-cx)*s, 1), round(512 + (p[1]-cy)*s, 1))
S, C1, C2, A = map(T, (start, c1, c2, apex))
P = {k: T(v) for k, v in quad.items()}
f = lambda p: f"{p[0]} {p[1]}"

head = '<svg xmlns="http://www.w3.org/2000/svg" width="1024" height="1024" viewBox="0 0 1024 1024">\n'
files = {
 "0-background.svg": head +
  '  <defs><linearGradient id="bg" x1="0" y1="0" x2="1" y2="1">'
  '<stop offset="0" stop-color="#0B1E3F"/><stop offset="1" stop-color="#11707F"/></linearGradient></defs>\n'
  '  <rect width="1024" height="1024" fill="url(#bg)"/>\n</svg>\n',
 "1-trajectory.svg": head +
  f'  <path d="M {f(S)} C {f(C1)} {f(C2)} {f(A)}" fill="none" stroke="#FFFFFF" '
  f'stroke-width="{round(60*s)}" stroke-linecap="round"/>\n'
  f'  <circle cx="{S[0]}" cy="{S[1]}" r="{round(46*s)}" fill="#FFFFFF"/>\n</svg>\n',
 "2-camera-frustum.svg": head +
  f'  <polygon points="{f(A)} {f(P["P2"])} {f(P["P1"])} {f(P["P4"])} {f(P["P3"])}" '
  f'fill="#FF7A45" stroke="#FF7A45" stroke-width="{round(28*s)}" stroke-linejoin="round"/>\n</svg>\n',
 "3-image-plane.svg": head +
  f'  <polygon points="{f(P["P1"])} {f(P["P2"])} {f(P["P3"])} {f(P["P4"])}" '
  f'fill="#FFE2D1" stroke="#FFE2D1" stroke-width="{round(16*s)}" stroke-linejoin="round"/>\n</svg>\n',
}
for n, t in files.items():
    open(os.path.join(out, n), "w").write(t)

# combined preview (not for Icon Composer)
body = lambda t: t.split("\n", 1)[1].rsplit("</svg>", 1)[0]
prev = head + "".join(body(files[n]) for n in sorted(files)) + "</svg>\n"
open(os.path.join(out, "preview-composite.svg"), "w").write(prev)
print("scale", round(s, 3))
