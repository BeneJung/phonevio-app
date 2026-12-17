#!/usr/bin/env python3
"""compare.py <outdir> [phase ...]   (phases: seq lat0 threads tsan loc cpp; default: all present)

phonevio (OrbSlamSwift check, unit "system", layer-3 verify, 4 Dec 2026): judges the runs of run.sh.

Scoring is scripts/oss_check/reference/score.py's (ATE after alignment, Sim3 for pure monocular, SE3 otherwise; coverage = poses /
frames; the ground truth of the IMU / body frame with an IMU). The C++ is not deterministic (threads, std::set /
std::map of pointers in address order), so a Swift run is judged against the spread of the C++ runs:
  ATE (frames and keyframes): within [min - w, max + w] of the C++ runs, w = max(max - min, 0.1 * median)
  coverage: at least the C++ minimum - 0.02;   maps with keyframes: at most the C++ maximum;
  loops: within the C++ minimum .. maximum.
C++ runs: ~/.orbslam3-upstream/reference/<mode>/<seq>/run1..5 (paced, threaded; summary.json); for RGB-D-inertial (no
reference) the 5 oracle runs (--sync) of <outdir>/cpp.
seq: run a (oss_run) and b (sysrun + drawers + registerTimes) must be byte-identical (f_x, kf_x), b's drawers
consistent, b's timing counts plausible; lat0 / loc: line-by-line comparison of frames.txt with the C++ oracle;
threads: every run exit 0 and within the range; tsan: ThreadSanitizer reports grouped by the two stack tops.
Prints one line per case and a verdict line per phase.
"""
import glob, json, os, re, statistics, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../reference'))
import score

OUT = sys.argv[1]
PHASES = sys.argv[2:] or ['seq', 'lat0', 'threads', 'tsan', 'loc']
REF = score.HOME + '/reference'
SUMMARY = json.load(open(REF + '/summary.json'))
SYNTH_FRAMES = 2912


def score_mode(case):
    mode, seq = case.split('.')
    if mode == 'rgbd_inertial_euroc':
        return 'stereo_inertial_euroc', 'V1_01_easy', SYNTH_FRAMES   # body-frame ground truth, SE3
    return mode, seq, None


def score_run(case, d):
    mode, seq, frames = score_mode(case)
    r = {}
    f, kf = d + '/f_x.txt', d + '/kf_x.txt'
    log = open(d + '/log.txt', errors='replace').read() if os.path.exists(d + '/log.txt') else ''
    done = open(d + '/done.txt').read() if os.path.exists(d + '/done.txt') else 'exit ?'
    r['exit'] = done.split()[1]
    if os.path.exists(f) and os.path.getsize(f) > 0:
        s = score.score_trajectory(mode, seq, f, frames=frames)
        r.update(ate=s['ate'], coverage=s['coverage'], poses=s['poses'])
        if os.path.exists(kf) and os.path.getsize(kf) > 0:
            r['ate_kf'] = score.score_trajectory(mode, seq, kf, frames=frames)['ate']
    else:
        r.update(ate=None, coverage=0.0, ate_kf=None)
    r['loops'] = log.count('*Loop detected')
    r['merges'] = log.count('*Merge detected')
    r['map_resets'] = log.count('LM: Reseting current map in Local Mapping')
    m = re.search(r'REFSTATS maps=(\d+) kf_per_map=(\S*)', log) or None
    if m:
        r['maps'], r['kf'] = int(m.group(1)), m.group(2)
    else:
        m = re.search(r'frames (\d+), located (\d+), maps (\d+), keyframes (\d+)', log)
        if m: r['maps'], r['kf'] = int(m.group(3)), m.group(4)
    return r


def cpp_runs(case):
    mode, seq = case.split('.')
    if mode == 'rgbd_inertial_euroc':
        return [score_run(case, d) for d in sorted(glob.glob(OUT + '/cpp/' + case + '/run*')) if os.path.exists(d + '/f_x.txt')]
    return SUMMARY[mode][seq]['per_run']


def judge(case, r, cpp):
    bad = []
    for key in ('ate', 'ate_kf'):
        vals = [c[key] for c in cpp if c.get(key) is not None]
        if not vals: continue
        lo, hi = min(vals), max(vals); w = max(hi - lo, 0.1 * statistics.median(vals))
        if r.get(key) is None or not (lo - w <= r[key] <= hi + w):
            bad.append(f"{key} {r.get(key)} outside [{lo - w:.4f}, {hi + w:.4f}] (C++ {lo:.4f}..{hi:.4f})")
    covs = [c['coverage'] for c in cpp]
    if r['coverage'] < min(covs) - 0.02: bad.append(f"coverage {r['coverage']} < C++ min {min(covs)} - 0.02")
    maps = [c['maps'] for c in cpp if 'maps' in c]
    if maps and r.get('maps', 99) > max(maps): bad.append(f"maps {r.get('maps')} > C++ max {max(maps)}")
    loops = [c['loops'] for c in cpp]
    if not (min(loops) <= r['loops'] <= max(loops)): bad.append(f"loops {r['loops']} outside C++ {min(loops)}..{max(loops)}")
    return bad


def fmt(r):
    return (f"exit {r['exit']} ATE {r['ate']} kf {r.get('ate_kf')} cov {r['coverage']} maps {r.get('maps')} kf {r.get('kf')} "
            f"loops {r['loops']} resets {r['map_resets']}")


def crange(cpp):
    a = [c['ate'] for c in cpp if c.get('ate') is not None]; k = [c['ate_kf'] for c in cpp if c.get('ate_kf') is not None]
    return (f"C++ ATE {min(a):.4f}..{max(a):.4f} kf {min(k):.4f}..{max(k):.4f} cov {min(c['coverage'] for c in cpp)}.."
            f"{max(c['coverage'] for c in cpp)} loops {min(c['loops'] for c in cpp)}..{max(c['loops'] for c in cpp)} "
            f"({len(cpp)} runs)") if a else 'no C++ runs'


def frames_lines(path):
    out = []
    for l in open(path):
        x = l.split()
        if x[4] == '-1': x[5] = '-'   # FrameDrawer::N is uninitialised in the C++ until its first Update
        out.append(x)
    return out


def first_diff(a, b):
    n = 0
    for x, y in zip(a, b):
        if x != y: return n, x, y
        n += 1
    return n, None, None


def phase_seq():
    fails = 0
    for c in sorted(os.listdir(OUT + '/seq')):
        a, b = OUT + f'/seq/{c}/a', OUT + f'/seq/{c}/b'
        if not os.path.exists(b + '/done.txt') or not os.path.exists(a + '/done.txt'):
            print(f"{c}: not finished"); fails += 1; continue
        same = all(os.path.exists(x + '/' + f) and open(a + '/' + f, 'rb').read() == open(b + '/' + f, 'rb').read()
                   for f in ('f_x.txt', 'kf_x.txt') for x in (a, b))
        r = score_run(c, a); cpp = cpp_runs(c)
        bad = judge(c, r, cpp) if cpp else ['no C++ runs']
        log = open(b + '/log.txt', errors='replace').read()
        dm = re.search(r'DRAWERS snapshots (\d+) inconsistent (\d+) max_points (\d+) max_keyframes (\d+)', log)
        tm = re.search(r'TIMES (.*)', log)
        if not dm or int(dm.group(2)) != 0 or int(dm.group(1)) == 0: bad.append('drawers: ' + (dm.group(0) if dm else 'no line'))
        if not tm: bad.append('no TIMES line')
        else:
            t = dict(zip(tm.group(1).split()[0::2], map(int, tm.group(1).split()[1::2])))
            nfr = int(re.search(r'frames (\d+), located', log).group(1))
            # one ORB extraction per frame (two with a right image), one mapper pass per processed keyframe
            if not (nfr <= t['vdORBExtract_ms'] <= 2 * nfr) or t['vdLMTotal_ms'] == 0 or t['vdKFInsert_ms'] < t['vdLMTotal_ms']:
                bad.append('timing counts ' + tm.group(1))
        if not same: bad.insert(0, 'a != b (determinism / driver)')
        fails += bool(bad)
        print(f"{c:42s} {'IDENTICAL' if same else 'DIFFERENT'} {fmt(r)}\n{'':42s} {crange(cpp)}"
              + (f"\n{'':42s} FAIL: " + '; '.join(bad) if bad else '  OK'))
    print(f"SEQ: {'PASSED' if fails == 0 else f'{fails} case(s) with findings'}")


def phase_lat0():
    for c in sorted(os.listdir(OUT + '/lat0')):
        d = OUT + f'/lat0/{c}/a'
        r = score_run(c, d)
        line = f"{c:42s} lat0 {fmt(r)}"
        cpps = sorted(glob.glob(OUT + f'/cpp/{c}/run*/frames.txt'))
        if cpps and os.path.exists(d + '/frames.txt'):
            s = frames_lines(d + '/frames.txt')
            pre = [first_diff(frames_lines(p), s)[0] for p in cpps]
            cc = [frames_lines(p) for p in cpps]
            cpre = [first_diff(cc[0], x)[0] for x in cc[1:]]
            line += f"\n{'':42s} identical prefix with C++ --sync runs: {pre}; C++ run1 vs runs 2..: {cpre}"
            line += f"\n{'':42s} {crange(cpp_runs(c))}"
            if not c.startswith('rgbd_inertial'):
                sync = [score_run(c, os.path.dirname(p)) for p in cpps]
                line += f"\n{'':42s} --sync: {crange(sync)}"
                for p, r in zip(cpps, sync):
                    line += f"\n{'':46s}{p.split('/')[-2]} {fmt(r)}"
        print(line)


def phase_threads():
    fails = 0
    for c in sorted(os.listdir(OUT + '/threads')):
        runs = sorted(glob.glob(OUT + f'/threads/{c}/run*'))
        cpp = cpp_runs(c)
        rs = [score_run(c, d) for d in runs]
        nbad = 0
        print(f"{c:42s} {crange(cpp)}")
        for d, r in zip(runs, rs):
            bad = judge(c, r, cpp) if cpp else []
            if r['exit'] != '0': bad.insert(0, 'exit ' + r['exit'])
            log = open(d + '/log.txt', errors='replace').read()
            dm = re.search(r'DRAWERS snapshots (\d+) inconsistent (\d+)', log)
            if not dm or dm.group(2) != '0': bad.append('drawers ' + (dm.group(0) if dm else 'none'))
            nbad += bool(bad)
            print(f"{'':4s}{os.path.basename(d)} {fmt(r)}" + ('  FAIL: ' + '; '.join(bad) if bad else ''))
        fails += nbad
    print(f"THREADS: {'PASSED' if fails == 0 else f'{fails} run(s) with findings'}")


GENERIC = ('<null>', 'specialized RefSet', 'RefSet', 'specialized SortedSet', 'SortedSet', 'specialized SortedMap', 'SortedMap',
           'specialized Array', 'Array', 'swift_', '__tsan', 'objc_', 'Swift.', 'specialized Dictionary', 'malloc', 'free')


def stack_key(section):
    names = [m.group(1).strip() for m in re.finditer(r'#\d+ (.*?) <null> \(', section)]
    names = [n for n in names if not n.startswith(GENERIC)]
    return ' < '.join(n.split('(')[0] for n in names[:2]) or '?'


def phase_tsan():
    """Groups the reports by the first two named functions of the two stacks (the access and the previous access)."""
    for d in sorted(glob.glob(OUT + '/tsan/*')):
        log = open(d + '/log.txt', errors='replace').read()
        done = open(d + '/done.txt').read().strip() if os.path.exists(d + '/done.txt') else 'running'
        reps = [r.split('SUMMARY:')[0] for r in log.split('WARNING: ThreadSanitizer:')[1:]]
        kinds = {}
        for rep in reps:
            kind = rep.split('\n')[0].split('(')[0].strip()
            secs = re.split(r'\n  (?=Write|Read|Previous|Atomic|Location|Mutex|Thread|Issue)', rep)
            acc = [x for x in secs if x.startswith(('Write', 'Read', 'Previous', 'Atomic'))][:2]
            k = kind + ': ' + ' || '.join(stack_key(x) for x in acc)
            kinds[k] = kinds.get(k, 0) + 1
        m = re.search(r'frames (\d+), located (\d+)', log)
        print(f"{os.path.basename(d):42s} {done}; {len(reps)} reports; {m.group(0) if m else 'no summary line'}")
        for k, n in sorted(kinds.items(), key=lambda x: -x[1]): print(f"{'':6s}{n:4d} x {k}")


def phase_loc():
    for c in sorted(os.listdir(OUT + '/loc')):
        print(c)
        for who in ('cpp', 'swift', 'swift_threads'):
            d = OUT + f'/loc/{c}/{who}'
            if not os.path.exists(d + '/log.txt'): continue
            log = open(d + '/log.txt', errors='replace').read()
            m = re.search(r'REFSTATS (.*)', log)
            r = score_run(c.split('@')[0], d)
            done = open(d + '/done.txt').read().strip() if os.path.exists(d + '/done.txt') else 'running'
            print(f"  {who:14s} {done}; {m.group(1) if m else 'no REFSTATS'}; {fmt(r)}")
            if '@' in c and os.path.exists(d + '/frames.txt'):
                a0, b0 = map(int, c.split('@')[1].split(':'))
                st = [l.split() for l in open(d + '/frames.txt')]
                kfs = [int(x[2]) for x in st if a0 <= int(x[0]) < b0]
                states = {}
                for x in st:
                    if a0 <= int(x[0]) < b0: states[x[1]] = states.get(x[1], 0) + 1
                after = [int(x[2]) for x in st if int(x[0]) >= b0]
                print(f"  {'':14s} while localising: keyframes {kfs[0] if kfs else '-'}..{max(kfs) if kfs else '-'}, states {states}; "
                      f"after: keyframes up to {max(after) if after else '-'} (last frame {st[-1][0] if st else '-'})")
        a, b = OUT + f'/loc/{c}/cpp/frames.txt', OUT + f'/loc/{c}/swift/frames.txt'
        if os.path.exists(a) and os.path.exists(b):
            n, x, y = first_diff(frames_lines(a), frames_lines(b))
            print(f"  frames.txt identical prefix C++ / Swift: {n}" + (f" (first difference: C++ {' '.join(x[:8])} / Swift {' '.join(y[:8])})" if x else ''))


for p in PHASES:
    if os.path.isdir(OUT + '/' + p):
        print(f"===== {p}"); globals()['phase_' + p]()
