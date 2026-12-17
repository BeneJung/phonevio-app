#!/usr/bin/env python3
# scripts/oss_check/system/e2e/online_ate.py <mode.seq> <times file> <first n frames> <frames.txt> [<frames.txt> ...]
# phonevio (OrbSlamSwift check, unit "system", layer-3 verify, 4 Dec 2026): ATE of the ONLINE poses (Tcw as the
# tracker had it at each frame, frames.txt of main.swift / oracle.cpp; frames in state OK only) over the first n
# frames, with score.py's association and alignment (Sim3 for mono, SE3 otherwise). Unlike f_x.txt it does not
# depend on where a run ends, so a Swift run cut at n frames (--max-frames, for runs that would exceed the time
# limit) compares with full C++ runs.
import os, struct, sys, tempfile
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../reference'))
import score

case, times, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
mode, seq = case.split('.')
stamps = [l.split()[0] for l in open(times) if l.strip()]
for path in sys.argv[4:]:
    rows = []
    for l in open(path):
        x = l.split()
        k = int(x[0])
        if k >= n or x[1] != '2' or len(x) < 20: continue
        m = np.array([struct.unpack('>f', bytes.fromhex(h))[0] for h in x[8:20]]).reshape(3, 4)
        c = -m[:, :3].T @ m[:, 3]
        t = float(stamps[k]) * (1e-9 if float(stamps[k]) > 1e12 else 1.0)
        rows.append(f"{t:.9f} {c[0]:.9f} {c[1]:.9f} {c[2]:.9f} 0 0 0 1")
    with tempfile.NamedTemporaryFile('w', suffix='.txt', delete=False) as f:
        f.write('\n'.join(rows) + '\n'); tmp = f.name
    r = score.score_trajectory(mode, seq, tmp, frames=n); os.unlink(tmp)
    print(f"{path}: online ATE {r['ate']} ({r['alignment'] if r['ate'] is not None else '-'}), OK frames {r['poses']}/{n}, scale {r['scale']}")
