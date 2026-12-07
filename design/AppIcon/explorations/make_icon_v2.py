"""PhoneVIO app icon v2: trajectory + one keyframe frustum + current-camera frustum.
Built in 3D, projected orthographically. Frustums are drawn as filled silhouette + bold image-plane
outline (no edges converging at the apex), so nothing blurs at small icon sizes.
usage: make_icon_v2.py OUTDIR [azimuth_deg] [elevation_deg]"""
import math, os, sys
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
az = math.radians(float(sys.argv[2])) if len(sys.argv) > 2 else math.radians(-100)
el = math.radians(float(sys.argv[3])) if len(sys.argv) > 3 else math.radians(50)
WITH_KF = not (len(sys.argv) > 4 and sys.argv[4] == "nokf")

def bez(B, t):
    u = 1 - t
    return tuple(u**3*a + 3*u*u*t*b + 3*u*t*t*c + t**3*d for a, b, c, d in zip(*B))
def bezd(B, t):
    u = 1 - t
    return tuple(3*u*u*(b-a) + 6*u*t*(c-b) + 3*t*t*(d-c) for a, b, c, d in zip(*B))
def norm(v): l = math.sqrt(sum(x*x for x in v)); return tuple(x/l for x in v)
def add(*vs): return tuple(sum(c) for c in zip(*vs))
def mul(v, s): return tuple(x*s for x in v)
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])

B = [(0, 0, 0), (1.6, -0.2, 0), (1.4, 2.2, 0), (3.2, 2.6, 0)]   # S-curve on the ground plane
traj = [bez(B, i/80) for i in range(81)]

YAW = math.radians(float(sys.argv[5])) if len(sys.argv) > 5 else 0.0
def frustum(t, L, w, h, yaw=0.0):
    A = bez(B, t); d0 = norm(bezd(B, t))
    d = (d0[0]*math.cos(yaw) - d0[1]*math.sin(yaw), d0[0]*math.sin(yaw) + d0[1]*math.cos(yaw), d0[2]); r = norm(cross(d, (0, 0, 1))); u = cross(r, d)
    C = add(A, mul(d, L))
    return A, [add(C, mul(r, sx*w), mul(u, sy*h)) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]

kf = frustum(0.45, 0.60, 0.36, 0.27)
cur = frustum(1.0, 1.05, 0.62, 0.46) if WITH_KF else frustum(1.0, 1.5, 0.85, 0.62, YAW)

ex = (-math.sin(az), math.cos(az), 0)
ey = (-math.sin(el)*math.cos(az), -math.sin(el)*math.sin(az), math.cos(el))
P2 = lambda p: (sum(a*b for a, b in zip(p, ex)), -sum(a*b for a, b in zip(p, ey)))
allp = [P2(p) for p in traj] + [P2(p) for fr in ((kf, cur) if WITH_KF else (cur,)) for p in [fr[0]] + fr[1]]
xs, ys = [p[0] for p in allp], [p[1] for p in allp]
cx, cy = (min(xs)+max(xs))/2, (min(ys)+max(ys))/2
s = (700 if WITH_KF else 680) / max(max(xs)-min(xs), max(ys)-min(ys))
OX = OY = 0.0  # shift applied after measuring the ink bounding box (see end of file)
T = lambda p: (round(512 + (P2(p)[0]-cx)*s + OX, 1), round(512 + (P2(p)[1]-cy)*s + OY, 1))
f = lambda q: f"{q[0]},{q[1]}"

def hull(pts):
    pts = sorted(set(pts))
    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0]-h[-2][0])*(p[1]-h[-2][1]) - (h[-1][1]-h[-2][1])*(p[0]-h[-2][0]) <= 0: h.pop()
            h.append(p)
        return h[:-1]
    return half(pts) + half(pts[::-1])

def solid(fr, color, sw, plane):
    A, cs = fr; a = T(A); c = [T(p) for p in cs]
    hp = " ".join(f(q) for q in hull([a] + c))
    return (f'  <polygon points="{hp}" fill="{color}" stroke="{color}" stroke-width="{sw}" stroke-linejoin="round"/>\n'
            f'  <polygon points="{" ".join(f(q) for q in c)}" fill="{plane}" stroke="{plane}" stroke-width="{sw}" stroke-linejoin="round"/>\n')

import re
def ink_bbox(svgs):
    """bounding box of what is actually drawn: geometry plus half stroke width / circle radius"""
    X0 = Y0 = 1e9; X1 = Y1 = -1e9
    for t in svgs:
        for kind, attrs in re.findall(r"<(polyline|polygon|circle)([^>]*)/>", t):
            a = dict(re.findall(r'([\w-]+)="([^"]*)"', attrs))
            if kind == "circle": pts, e = [(float(a["cx"]), float(a["cy"]))], float(a["r"])
            else: pts, e = [tuple(map(float, p.split(","))) for p in a["points"].split()], float(a.get("stroke-width", 0))/2
            for x, y in pts: X0, X1, Y0, Y1 = min(X0, x-e), max(X1, x+e), min(Y0, y-e), max(Y1, y+e)
    return X0, Y0, X1, Y1

def build():
    head = '<svg xmlns="http://www.w3.org/2000/svg" width="1024" height="1024" viewBox="0 0 1024 1024">\n'
    tp = [T(p) for p in traj]; S = tp[0]
    files = {
     "0-background.svg": head + '  <defs><linearGradient id="bg" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#0B1E3F"/>'
       '<stop offset="1" stop-color="#11707F"/></linearGradient></defs>\n  <rect width="1024" height="1024" fill="url(#bg)"/>\n</svg>\n',
     "1-trajectory.svg": head + f'  <polyline points="{" ".join(f(q) for q in tp)}" fill="none" stroke="#FFFFFF" stroke-width="48" '
       f'stroke-linecap="round" stroke-linejoin="round"/>\n  <circle cx="{S[0]}" cy="{S[1]}" r="48" fill="#FFFFFF"/>\n</svg>\n',
     "3-current-camera.svg": head + solid(cur, "#FF7A45", 28, "#FFD9C6") + "</svg>\n",
    }
    if WITH_KF: files["2-keyframe.svg"] = head + solid(kf, "#5FB4F0", 24, "#CDEBFF") + "</svg>\n"
    for n, t in files.items(): open(os.path.join(out, n), "w").write(t)
    body = lambda t: t.split("\n", 1)[1].rsplit("</svg>", 1)[0]
    open(os.path.join(out, "preview-composite.svg"), "w").write(head + "".join(body(files[n]) for n in sorted(files)) + "</svg>\n")
    return files

def fg(): return [t for n, t in build().items() if not n.startswith("0-")]
X0, Y0, X1, Y1 = ink_bbox(fg())
OX, OY = 512 - (X0 + X1)/2, 512 - (Y0 + Y1)/2
build()
X0, Y0, X1, Y1 = ink_bbox(fg())
print(f"margins: left {X0:.0f} right {1024-X1:.0f} top {Y0:.0f} bottom {1024-Y1:.0f}")
