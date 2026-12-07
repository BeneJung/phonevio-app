"""compare.py <dirA> <dirB> [...]: every file of two phone_vio folders byte for byte; JSON files also
with the timing keys removed (they hold seconds measured by the clock)."""
import sys, os, json, hashlib
TIMING = {"tracking_s", "odometry_s", "total_s", "loading_s"}
def strip(o):
    if isinstance(o, dict): return {k: strip(v) for k, v in o.items() if k not in TIMING}
    if isinstance(o, list): return [strip(v) for v in o]
    return o
def cmp(a, b):
    fa = sorted(f for f in os.listdir(a) if not f.startswith('.') and not f.endswith('timing.json')) if os.path.isdir(a) else []
    fb = sorted(f for f in os.listdir(b) if not f.startswith('.') and not f.endswith('timing.json')) if os.path.isdir(b) else []
    ok = True; notes = []
    if fa != fb: ok = False; notes.append(f"files differ: {fa} vs {fb}")
    for f in sorted(set(fa) & set(fb)):
        x = open(os.path.join(a, f), 'rb').read(); y = open(os.path.join(b, f), 'rb').read()
        if x == y: notes.append(f"{f}: identical bytes"); continue
        if f.endswith('.json'):
            jx, jy = strip(json.loads(x)), strip(json.loads(y))
            if jx == jy:
                # the raw text too, with the timing lines left out
                lx = [l for l in x.decode().split('\n') if not any(f'"{k}"' in l for k in TIMING)]
                ly = [l for l in y.decode().split('\n') if not any(f'"{k}"' in l for k in TIMING)]
                notes.append(f"{f}: identical bytes except timing lines" if lx == ly else f"{f}: same values, text differs"); 
                if lx != ly: ok = False
                continue
            diff = [k for k in set(jx) | set(jy) if jx.get(k) != jy.get(k)]
            notes.append(f"{f}: DIFFERS in {sorted(diff)}"); ok = False
        else:
            notes.append(f"{f}: DIFFERS ({len(x)} vs {len(y)} bytes)"); ok = False
    return ok, notes
allok = True
for a, b in zip(sys.argv[1::2], sys.argv[2::2]):
    ok, notes = cmp(a, b); allok &= ok
    print(("SAME  " if ok else "DIFF  ") + os.path.basename(a.rstrip('/')) + ": " + "; ".join(notes))
sys.exit(0 if allok else 1)
