"""PhoneVIO app icon v4: an italic, flowing "P" drawn as one trajectory that ends in the camera.
Styles: dots   = sampled poses, growing from start (past) to camera (now)
        taper  = one brush stroke, thin at the start, thick at the camera
        hybrid = sparse dots at the start, then a continuous tapered stroke
usage: make_icon_p4.py OUTDIR STYLE"""
import math, os, sys
out, style = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True)
KF = style.endswith("+kf"); style = style.replace("+kf", "")
KF_AT = [float(x) for x in sys.argv[3].split(",")] if len(sys.argv) > 3 else [0.17, 0.56]   # keyframe positions (fraction of path)

SLANT = math.tan(math.radians(13))
H = 640
# the P as a chain of cubic Beziers (y down), before slanting
SEGS = [
    [(20, 640), (10, 470), (0, 250), (10, 110)],        # stem, slightly curved
    [(10, 110), (16, 30), (80, 0), (170, 4)],           # round into the top
    [(170, 4), (330, 10), (400, 110), (360, 215)],      # bowl, upper half
    [(360, 215), (335, 290), (270, 328), (205, 324)],   # bowl, coming back towards the stem
]
def bez(p, t):
    u = 1 - t
    return tuple(u**3*a + 3*u*u*t*b + 3*u*t*t*c + t**3*d for a, b, c, d in zip(*p))
def slant(p): return (p[0] + (H - p[1]) * SLANT, p[1])
raw = [slant(bez(s, i/200)) for s in SEGS for i in range(200)] + [slant(SEGS[-1][3])]
# resample by arc length
L = [0.0]
for a, b in zip(raw, raw[1:]): L.append(L[-1] + math.dist(a, b))
TOT = L[-1]
def at(s):
    if s > TOT:
        e, d = at(TOT), END_DIR
        return (e[0] + d[0]*(s - TOT), e[1] + d[1]*(s - TOT))
    s = max(0, min(TOT, s)); j = max(1, next(i for i, l in enumerate(L) if l >= s) if s < TOT else len(L)-1)
    a, b = raw[j-1], raw[j]; t = 0 if L[j] == L[j-1] else (s - L[j-1]) / (L[j] - L[j-1])
    return (a[0] + (b[0]-a[0])*t, a[1] + (b[1]-a[1])*t)
def tangent(s):
    a, b = at(s - 2), at(s + 2); d = math.dist(a, b); return ((b[0]-a[0])/d, (b[1]-a[1])/d)

_a, _b = at(TOT - 4), at(TOT); _l = math.dist(_a, _b)
END_DIR = ((_b[0]-_a[0])/_l, (_b[1]-_a[1])/_l)   # direction of travel at the end = camera direction
W0, W1 = 34, 64            # stroke width at start / at camera
CAM = dict(Lc=100, hc=90, th=22, skew=10, sw=22)      # current camera geometry, sw = outline stroke (only when not cut)
CUT = W1/2       # half width of the flat cut = half line width; the cut camera has no outline stroke, so its sharp
                 # corners sit exactly on the line's edges (its far corners are covered by the image plane's rounding)
width = lambda s: W0 + (W1 - W0) * min(1.0, s / TOT) ** 0.8
shapes = []                # (svg element, list of (x, y, extent)) for the bbox

def tapered(s0, s1, end_cap=True, end_pts=None):
    n = 160; left, right = [], []
    for i in range(n + 1):
        s = s0 + (s1 - s0) * i / n; p = at(s); t = tangent(s); w = width(s) / 2
        left.append((p[0] - t[1]*w, p[1] + t[0]*w)); right.append((p[0] + t[1]*w, p[1] - t[0]*w))
    if end_pts:   # finish exactly on the given (left, right) points, e.g. the camera's flat edge
        left.append(end_pts[0]); right.append(end_pts[1])
    poly = left + right[::-1]
    p0, p1 = at(s0), at(s1)
    shapes.append(("poly", poly, "#FFFFFF"))
    shapes.append(("circ", (p0[0], p0[1], width(s0)/2), "#FFFFFF"))
    if end_cap: shapes.append(("circ", (p1[0], p1[1], width(s1)/2), "#FFFFFF"))

def dots(s0, s1):
    s = s0
    while s < s1:
        r = width(s) / 2 * 0.95; p = at(s)
        if KF and any(-22 < s - f*TOT < 95 for f in KF_AT): s += 12; continue
        shapes.append(("circ", (p[0], p[1], r), "#FFFFFF"))
        s += r * 2 + width(s) * 0.55

START_R = 40
if style == "dots":
    dots(START_R * 2.4, TOT - 40)
elif style == "taper":
    # starts exactly in the centre of the start ring; at the end it runs straight on in the camera
    # direction and stops exactly on the camera's flat edge: the line and the camera do not overlap,
    # so the result does not depend on the layer order in Icon Composer
    E = at(TOT); n_ = (-END_DIR[1], END_DIR[0]); Lc_, hc_, sk_ = CAM['Lc'], CAM['hc'], CAM['skew']
    CUT_PTS = [(E[0] + (END_DIR[0]*(Lc_ + sg*sk_) + sg*n_[0]*hc_) * CUT/hc_,
                E[1] + (END_DIR[1]*(Lc_ + sg*sk_) + sg*n_[1]*hc_) * CUT/hc_) for sg in (1, -1)]
    tapered(0, TOT + (Lc_ - sk_) * CUT / hc_ - 0.5, end_cap=False, end_pts=CUT_PTS)
elif style == "hybrid":
    dots(START_R * 2.4, TOT * 0.42); tapered(TOT * 0.47, TOT)
p0 = at(0)
start_ring = ("ring", (p0[0], p0[1], START_R), "#FFFFFF")   # start pose: a ring, not a lollipop dot
shapes.append(start_ring)

# camera frustums: apex on the path, opening along the direction of travel
def frustum_at(sp, Lc, hc, th, skew, cut=0.0):
    A = at(sp); d = END_DIR if sp >= TOT else tangent(sp); n = (-d[1], d[0])
    C = (A[0] + d[0]*Lc, A[1] + d[1]*Lc)
    P = [(C[0] + n[0]*hc + d[0]*skew, C[1] + n[1]*hc + d[1]*skew),
         (C[0] - n[0]*hc - d[0]*skew, C[1] - n[1]*hc - d[1]*skew)]
    P2 = [(q[0] + d[0]*th, q[1] + d[1]*th) for q in P]
    if cut:   # replace the apex by a flat edge of half width `cut`, lying on the two side edges
        Q = [(A[0] + (q[0]-A[0])*cut/hc, A[1] + (q[1]-A[1])*cut/hc) for q in P]
        B = [(q[0] - d[0]*2, q[1] - d[1]*2) for q in Q]
        return [B[0], Q[0], P[0], P[1], Q[1], B[1]], [P[0], P2[0], P2[1], P[1]]
    return [A, P[0], P[1]], [P[0], P2[0], P2[1], P[1]]
# Cameras as real 3D pyramids (apex = camera centre, base = image plane), turned slightly and projected
# orthographically, so the front face, the side faces and the image plane fit together.
# Local frame: u = viewing direction (in the drawing plane), v = across it (in the drawing plane), w = out of the page.
ROLL, YAW = math.radians(16), math.radians(8)    # roll about u (shows a side face), yaw about v (shows the image plane)
ASPECT = 0.75                                    # image height / width (4:3 sensor)
def pyramid_at(sp, Lc, hc):
    A2 = at(sp); d = END_DIR if sp >= TOT else tangent(sp); n = (-d[1], d[0])
    z = hc * ASPECT
    P3 = {"A": (0, 0, 0), "B1": (Lc, hc, z), "B2": (Lc, -hc, z), "B3": (Lc, -hc, -z), "B4": (Lc, hc, -z)}
    def rot(p):
        u, v, w = p
        v, w = v*math.cos(ROLL) - w*math.sin(ROLL), v*math.sin(ROLL) + w*math.cos(ROLL)
        u, w = u*math.cos(YAW) - w*math.sin(YAW), u*math.sin(YAW) + w*math.cos(YAW)
        return (u, v, w)
    R = {kk: rot(p) for kk, p in P3.items()}
    cen = tuple(sum(R[kk][i] for kk in R) / 5 for i in range(3))
    proj = lambda p: (A2[0] + p[0]*d[0] + p[1]*n[0], A2[1] + p[0]*d[1] + p[1]*n[1])
    faces = {"front": ["A", "B1", "B2"], "side_r": ["A", "B2", "B3"], "back": ["A", "B3", "B4"],
             "side_l": ["A", "B4", "B1"], "plane": ["B1", "B2", "B3", "B4"]}
    out_faces = []
    for name, vs in faces.items():
        a, b, c = (R[v] for v in vs[:3])
        e1 = [b[i]-a[i] for i in range(3)]; e2 = [c[i]-a[i] for i in range(3)]
        nrm = (e1[1]*e2[2]-e1[2]*e2[1], e1[2]*e2[0]-e1[0]*e2[2], e1[0]*e2[1]-e1[1]*e2[0])
        fc = [sum(R[v][i] for v in vs)/len(vs) for i in range(3)]
        if sum(nrm[i]*(fc[i]-cen[i]) for i in range(3)) < 0: nrm = tuple(-x for x in nrm)   # make it point outwards
        if nrm[2] > 1e-9:                                                                    # faces the viewer
            out_faces.append((name, [proj(R[v]) for v in vs]))
    order = {"back": 0, "side_r": 1, "side_l": 1, "front": 2, "plane": 3}
    return sorted(out_faces, key=lambda t: order[t[0]])

cam = pyramid_at(TOT, CAM['Lc'], CAM['hc'])
kfs = [pyramid_at(fr*TOT, 56, 40) for fr in KF_AT] if KF else []
# centre everything on its ink bounding box
pts = []
for kind, g, _ in shapes:
    if kind == "poly": pts += [(x, y, 0) for x, y in g]
    else: pts.append((g[0], g[1], g[2] + (6 if kind == "ring" else 0)))
pts += [(x, y, 6) for _, ps in cam for x, y in ps] + [(x, y, 5) for kf in kfs for _, ps in kf for x, y in ps]
x0 = min(x - e for x, y, e in pts); x1 = max(x + e for x, y, e in pts)
y0 = min(y - e for x, y, e in pts); y1 = max(y + e for x, y, e in pts)
SIZE = 820   # size of the artwork's longer side on the 1024 canvas
k = SIZE / max(x1 - x0, y1 - y0)
ox, oy = (x0 + x1)/2, (y0 + y1)/2
T = lambda p: (round(512 + (p[0]-ox)*k, 1), round(512 + (p[1]-oy)*k, 1))
f = lambda ps: " ".join("%s,%s" % T(p) for p in ps)

# ---- colours (decided 4 Dec 2026): light = cool light background, dark = navy; amber camera in both ----
_hx = lambda c: tuple(int(c[i:i+2], 16) for i in (1, 3, 5))
mix = lambda c, o, t: "#%02X%02X%02X" % tuple(round(a + (b - a) * t) for a, b in zip(_hx(c), _hx(o)))
NAVY, AMBER = "#0B1E3F", "#FFA62B"
APPEARANCE = {   # background (set in Icon Composer), line colour, dot colour (opaque: blended into the background)
    "light": dict(bg="#EAF0F7", line=NAVY,      dots=mix("#EAF0F7", NAVY, 0.22)),
    "dark":  dict(bg=NAVY,      line="#FFFFFF", dots=mix(NAVY, "#7CC8FF", 0.34)),
}
DOT_STEP, DOT_R = 93, 9            # medium dot grid: 11 x 11 dots, radius 9 (visible at phone size)
CAM_COLORS = {"front": AMBER, "side_l": mix(AMBER, "#000000", 0.15), "side_r": mix(AMBER, "#000000", 0.15),
              "back": mix(AMBER, "#000000", 0.25), "plane": mix(AMBER, "#FFFFFF", 0.75)}
KF_COLORS  = {"front": "#5FB4F0", "side_l": "#3B8FD0", "side_r": "#3B8FD0", "back": "#2F7DBA", "plane": "#CDEBFF"}
def face_svg(faces, colors, sw):
    # same-colour outline with round joins: slightly rounded corners; faces are drawn back to front
    return [f'  <polygon points="{f(ps)}" fill="{colors[nm]}" stroke="{colors[nm]}" stroke-width="{round(sw*k, 1)}" stroke-linejoin="round"/>\n'
            for nm, ps in faces]
head = '<svg xmlns="http://www.w3.org/2000/svg" width="1024" height="1024" viewBox="0 0 1024 1024">\n'
traj = ""
for kind, g, col in shapes:
    if kind == "poly": traj += f'  <polygon points="{f(g)}" fill="{col}"/>\n'
    elif kind == "circ": c = T(g); traj += f'  <circle cx="{c[0]}" cy="{c[1]}" r="{round(g[2]*k, 1)}" fill="{col}"/>\n'
    else: c = T(g); traj += f'  <circle cx="{c[0]}" cy="{c[1]}" r="{round(g[2]*k, 1)}" fill="none" stroke="{col}" stroke-width="{round(12*k, 1)}"/>\n'
files = {
 "1-trajectory.svg": head + traj.replace("#FFFFFF", APPEARANCE["light"]["line"]) + "</svg>\n",
 "2-camera.svg": head + "".join(face_svg(cam, CAM_COLORS, 10)) + "</svg>\n",
}
if kfs:
    files["3-keyframes.svg"] = head + "".join("".join(face_svg(kf, KF_COLORS, 7)) for kf in kfs) + "</svg>\n"
def dot_grid(color):
    off = (1024 - (1024 // DOT_STEP - 1) * DOT_STEP) / 2
    return head + "".join(f'  <circle cx="{off + a*DOT_STEP:.1f}" cy="{off + b*DOT_STEP:.1f}" r="{DOT_R}" fill="{color}"/>\n'
                          for a in range(1024 // DOT_STEP) for b in range(1024 // DOT_STEP)) + "</svg>\n"
files["0-dots.svg"] = dot_grid(APPEARANCE["light"]["dots"])
# dark-appearance versions of the two layers whose colour changes (same shapes)
files["dark/0-dots.svg"] = dot_grid(APPEARANCE["dark"]["dots"])
files["dark/1-trajectory.svg"] = head + traj.replace("#FFFFFF", APPEARANCE["dark"]["line"]) + "</svg>\n"
os.makedirs(os.path.join(out, "dark"), exist_ok=True)
for nm, t in files.items(): open(os.path.join(out, nm), "w").write(t)
body = lambda t: t.split("\n", 1)[1].rsplit("</svg>", 1)[0]
for app in ("light", "dark"):   # previews in the icon shape, with the background colour Icon Composer will provide
    layer = lambda nm: files[f"dark/{nm}"] if app == "dark" and f"dark/{nm}" in files else files[nm]
    open(os.path.join(out, f"preview-{app}.svg"), "w").write(
        head + '<defs><clipPath id="m"><rect width="1024" height="1024" rx="230"/></clipPath></defs><g clip-path="url(#m)">'
        f'<rect width="1024" height="1024" fill="{APPEARANCE[app]["bg"]}"/>'
        + "".join(body(layer(nm)) for nm in ("0-dots.svg", "1-trajectory.svg", "3-keyframes.svg", "2-camera.svg") if nm in files) + "</g></svg>\n")
