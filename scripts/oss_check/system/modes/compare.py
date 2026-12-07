#!/usr/bin/env python3
"""compare.py <ref mode> <seq> <Swift prefix> [n frames]

Scores the Swift modes driver's output (<prefix>_f.txt, <prefix>_kf.txt) like the C++ reference runs
($ORBSLAM3_UPSTREAM_WORK/reference/<mode>/<seq>/run1..5, scripts/oss_check/reference/score.py): ATE after alignment on the first
n frames only (the C++ runs are cut at the Swift run's last frame time), coverage, keyframes in that span.
Prints one line per C++ run and one for Swift; the Swift ATE should lie within about twice the spread of the
C++ ones (the C++ is not deterministic)."""
import glob, os, sys, tempfile
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../reference'))
import score

mode, seq, prefix = sys.argv[1], sys.argv[2], sys.argv[3]
nframes = int(sys.argv[4]) if len(sys.argv) > 4 else None
f_swift = prefix + '_f.txt'
t_s, _ = score.load_estimate(f_swift)
tmax = t_s.max()


def cut(path, tmax):
    out = []
    for line in open(path):
        if not line.strip() or line.startswith('#'): continue
        t = float(line.split()[0]); t = t * 1e-9 if t > 1e12 else t
        if t <= tmax + 1e-6: out.append(line)
    fd, name = tempfile.mkstemp(suffix='.txt'); os.write(fd, ''.join(out).encode()); os.close(fd)
    return name, len(out)


def line(tag, f, kf):
    fc, n = cut(f, tmax)
    r = score.score_trajectory(mode, seq, fc, frames=nframes)
    os.unlink(fc)
    kc, nk = (cut(kf, tmax) if os.path.exists(kf) else (None, 0))
    if kc: os.unlink(kc)
    print(f"{tag:8s} poses {r['poses']:5d} coverage {r['coverage']:.3f} ATE {r['ate']} ({r['alignment']}) scale {r['scale']} keyframes {nk}")


for d in sorted(glob.glob(f'{score.HOME}/reference/{mode}/{seq}/run*')):
    fs = glob.glob(d + '/f_*.txt') + glob.glob(d + '/CameraTrajectory.txt')
    ks = glob.glob(d + '/kf_*.txt') + glob.glob(d + '/KeyFrameTrajectory.txt')
    if fs: line('C++ ' + os.path.basename(d), fs[0], ks[0] if ks else '/nonexistent')
line('Swift', f_swift, prefix + '_kf.txt')
