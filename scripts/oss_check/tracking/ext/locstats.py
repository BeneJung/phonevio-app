#!/usr/bin/env python3
# scripts/oss_check/tracking/ext/locstats.py  (phonevio, OrbSlamSwift verification, unit "tracking")
#
# Statistical comparison of localisation-only mode (E7) on the full pipeline: the files written by
# `tracking_ext_oracle full` (the threaded C++ System, several runs) and `tracking_ext_check --full` (the
# port's sequential schedule, deterministic). Each line: k state kfs mps maps [t_ns x y z qx qy qz qw].
#
#   locstats.py <score.py> <seq: MH_01_easy|V1_01_easy|fr1_desk|...> <mono|stereo|rgbd> <locFrame> <swift.txt> <cpp1.txt> [<cpp2.txt> ...]
#
# Per run: frames tracked before / after the switch, keyframes and map points of the current map at the
# switch and at the end (localisation-only mode must not add any), maps, ATE of the frames tracked after
# the switch and of all tracked frames (score.py's associate / align: Sim3 for monocular, SE3 otherwise,
# camera frame for EuRoC as score.py does). Verdict: the port's numbers lie within the range of the C++
# runs (tracked fractions, ATE) widened by the given tolerance, and neither side adds keyframes or map
# points after the switch.
import importlib.util
import sys
import numpy as np


def load(path):
    rows = []
    for line in open(path):
        v = line.split()
        if not v:
            continue
        r = dict(k=int(v[0]), st=int(v[1]), kfs=int(v[2]), mps=int(v[3]), maps=int(v[4]))
        if len(v) > 5:
            r['t'] = float(v[5]) * 1e-9
            r['p'] = [float(x) for x in v[6:9]]
        rows.append(r)
    return rows


def stats(rows, L, score, seq, mono):
    before = [r for r in rows if r['k'] < L]
    after = [r for r in rows if r['k'] >= L]
    at = after[0] if after else rows[-1]
    end = rows[-1]
    out = dict(frames=len(rows), tracked_before=sum(r['st'] == 2 for r in before) / max(1, len(before)),
               tracked_after=sum(r['st'] == 2 for r in after) / max(1, len(after)),
               kfs_at_switch=at['kfs'], kfs_end=end['kfs'], kfs_added_after=max(r['kfs'] for r in after) - at['kfs'] if after else 0,
               mps_at_switch=at['mps'], mps_end=end['mps'], mps_added_after=max(r['mps'] for r in after) - at['mps'] if after else 0,
               maps_end=end['maps'], map_changes_after=sum(1 for a, b in zip(after, after[1:]) if b['maps'] != a['maps']))
    camera = score.SEQS[seq]['kind'] != 'rgbd'
    t_gt, p_gt = score.load_gt(seq, camera)
    o = np.argsort(t_gt)
    t_gt, p_gt = t_gt[o], p_gt[o]
    for name, sel in (('ate_after', after), ('ate_all', rows)):
        tr = [r for r in sel if 'p' in r]
        if len(tr) < 3:
            out[name] = None
            continue
        t = np.array([r['t'] for r in tr]); p = np.array([r['p'] for r in tr])
        i, j = score.associate(t, t_gt)
        out[name] = round(score.align(p[i], p_gt[j], mono)[0], 5) if len(i) >= 3 else None
    return out


def main():
    if len(sys.argv) < 7:
        print(__doc__ if __doc__ else 'usage: see the header')
        sys.exit(2)
    spec = importlib.util.spec_from_file_location('score', sys.argv[1])
    score = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(score)
    seq, kind, L = sys.argv[2], sys.argv[3], int(sys.argv[4])
    mono = kind == 'mono'
    sw = stats(load(sys.argv[5]), L, score, seq, mono)
    cpp = [stats(load(f), L, score, seq, mono) for f in sys.argv[6:]]
    keys = list(sw.keys())
    print('%-18s %12s   %s' % ('', 'Swift', '  '.join('C++ run%d' % (i + 1) for i in range(len(cpp)))))
    for k in keys:
        fmt = lambda v: ('%.4f' % v) if isinstance(v, float) else str(v)
        print('%-18s %12s   %s' % (k, fmt(sw[k]), '  '.join('%8s' % fmt(c[k]) for c in cpp)))
    ok = True
    if sw['kfs_added_after'] != 0 or sw['mps_added_after'] != 0:
        print('FAIL: the port added keyframes / map points in localisation-only mode'); ok = False
    for i, c in enumerate(cpp):
        if c['kfs_added_after'] != 0 or c['mps_added_after'] != 0:
            print('NOTE: C++ run %d added keyframes / map points after the switch (the mapper finished a pass: %d KFs, %d MPs)'
                  % (i + 1, c['kfs_added_after'], c['mps_added_after']))
    for k, tol in (('tracked_after', 0.05), ('ate_after', None), ('ate_all', None)):
        vals = [c[k] for c in cpp if c[k] is not None]
        if sw[k] is None or not vals:
            print('%s: not available' % k); continue
        lo, hi = min(vals), max(vals)
        if tol is None:  # ATE: within the C++ range widened by its own spread or 20 %, whichever is larger
            pad = max(hi - lo, 0.2 * np.median(vals))
        else:
            pad = tol
        inside = lo - pad <= sw[k] <= hi + pad
        print('%s: Swift %.4f, C++ %.4f .. %.4f (median %.4f) -> %s' % (k, sw[k], lo, hi, float(np.median(vals)),
                                                                    'within' if inside else 'OUTSIDE'))
        ok = ok and inside
    print('LOCSTATS ' + ('PASSED' if ok else 'FAILED'))
    sys.exit(0 if ok else 1)


main()
