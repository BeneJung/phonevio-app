#!/usr/bin/env python3
# scripts/oss_check/tracking/e2e.py  (phonevio, OrbSlamSwift verification, unit "tracking", end to end)
#
# The end-to-end part of the tracking verification (PORTING.md section 8): the Swift port's runner
# oss_run against the C++ runner ~/.orbslam3-upstream/build/macos/mono_inertial on the recordings of
# code/runs, monocular and IMU-monocular, with the full (sequential) mapper and loop closer in the
# port and the threaded C++ at its default real-time pace. The threaded C++ is not deterministic,
# so the C++ is run several times and the port is judged against that spread:
#   - frames located (state OK), maps, keyframes, map points (the runners' final line);
#   - ATE (RMSE of positions) of f_<name>.txt between every pair of runs, after a Sim(3) alignment
#     (monocular: the scale is free) or an SE(3) alignment (inertial), on the common timestamps,
#     also for the keyframe trajectories kf_<name>.txt; Swift-vs-C++ is reported next to the
#     C++-vs-C++ spread;
#   - wall time.
# There is no ground truth in the EuRoC exports of these recordings.
#
#   e2e.py run   --oss-run <oss_run> --out <dir> [--runs <code/runs>] [--rec <name>]... [--mode mono|imu]...
#                [--cpp-reps <n=3>] [--cpp <mono_inertial>] [--voc <ORBvoc.bin>] [--jobs <n=4>]
#   e2e.py report --out <dir>
# "run" runs what is missing in <dir>/<rec>_<mode>/{swift,cpp1..cppN}/ (the Swift runs in parallel,
# --jobs at a time, as the port is deterministic; the C++ runs one at a time, as their result
# depends on the machine load), then prints the report.
#
# phonevio, GPLv3 (it compares against ORB-SLAM3). ORB-SLAM3: Copyright (C) 2017-2021 Carlos
# Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós,
# University of Zaragoza. Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós.

import argparse
import concurrent.futures
import itertools
import os
import re
import subprocess
import sys
import time

import numpy as np

RECS = ["advio-15", "iphone-lego1", "iphone-lego2", "iphone-lego3", "iphone-pots1", "iphone-pots2", "9559250e9a", "76f5cdbb01"]
HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_RUNS = os.path.normpath(os.path.join(HERE, "../../../../../code/runs"))
HOME = os.path.expanduser("~")


def load_traj(path):
    if not os.path.exists(path):
        return {}
    out = {}
    with open(path) as f:
        for line in f:
            v = line.split()
            if len(v) < 8:
                continue
            out[round(float(v[0]))] = np.array([float(x) for x in v[1:4]])
    return out


def align_rmse(a, b, scale):
    """RMSE of b aligned onto a (Umeyama, with or without scale) over the common timestamps."""
    ts = sorted(set(a) & set(b))
    if len(ts) < 3:
        return float("nan"), len(ts)
    A = np.array([a[t] for t in ts])
    B = np.array([b[t] for t in ts])
    ma, mb = A.mean(0), B.mean(0)
    Ac, Bc = A - ma, B - mb
    S = Ac.T @ Bc / len(ts)
    U, D, Vt = np.linalg.svd(S)
    W = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        W[2, 2] = -1
    R = U @ W @ Vt
    s = 1.0
    if scale:
        var = (Bc ** 2).sum() / len(ts)
        s = np.trace(np.diag(D) @ W) / var if var > 0 else 1.0
    Bt = (s * (R @ Bc.T)).T + ma
    return float(np.sqrt(((A - Bt) ** 2).sum(1).mean())), len(ts)


def path_length(a):
    ts = sorted(a)
    return float(sum(np.linalg.norm(a[t1] - a[t0]) for t0, t1 in zip(ts, ts[1:])))


STAT_RE = re.compile(r"frames (\d+), located (\d+), maps (\d+), keyframes (\d+), map points (\d+)")


def run_one(exe, args, folder):
    os.makedirs(folder, exist_ok=True)
    if os.path.exists(os.path.join(folder, "done")):
        return
    t0 = time.time()
    with open(os.path.join(folder, "log.txt"), "w") as log:
        try:
            rc = subprocess.call([exe] + args, cwd=folder, stdout=log, stderr=subprocess.STDOUT, timeout=3600)
        except subprocess.TimeoutExpired:
            rc = -999
    with open(os.path.join(folder, "done"), "w") as f:
        f.write("%d %.1f\n" % (rc, time.time() - t0))


def stats(folder):
    st = {"rc": None, "wall": float("nan"), "frames": 0, "located": 0, "maps": 0, "keyframes": 0, "points": 0}
    p = os.path.join(folder, "done")
    if os.path.exists(p):
        rc, wall = open(p).read().split()
        st["rc"], st["wall"] = int(rc), float(wall)
    p = os.path.join(folder, "log.txt")
    if os.path.exists(p):
        m = None
        for line in open(p, errors="replace"):
            mm = STAT_RE.search(line)
            if mm:
                m = mm
        if m:
            st.update(frames=int(m.group(1)), located=int(m.group(2)), maps=int(m.group(3)), keyframes=int(m.group(4)),
                      points=int(m.group(5)))
    return st


def report(out, recs, modes):
    print("%-14s %-4s %-6s %6s %8s %5s %5s %7s %7s | %-24s %-24s" % (
        "recording", "mode", "run", "rc", "located", "maps", "KFs", "MPs", "wall s", "ATE f vs cpp1 (m, n)", "ATE kf vs cpp1"))
    summary = []
    for rec in recs:
        for mode in modes:
            d = os.path.join(out, "%s_%s" % (rec, mode))
            if not os.path.isdir(d):
                continue
            runs = sorted([r for r in os.listdir(d) if r == "swift" or r.startswith("cpp")], key=lambda r: (r != "swift", r))
            traj = {r: load_traj(os.path.join(d, r, "f_%s.txt" % r)) for r in runs}
            ktraj = {r: load_traj(os.path.join(d, r, "kf_%s.txt" % r)) for r in runs}
            ref = "cpp1" if "cpp1" in runs else None
            for r in runs:
                st = stats(os.path.join(d, r))
                ate = katE = ""
                if ref and r != ref and traj[r] and traj[ref]:
                    e, n = align_rmse(traj[ref], traj[r], mode == "mono")
                    ate = "%.4f (%d)" % (e, n)
                    e, n = align_rmse(ktraj[ref], ktraj[r], mode == "mono")
                    katE = "%.4f (%d)" % (e, n)
                print("%-14s %-4s %-6s %6s %8s %5d %5d %7d %7.1f | %-24s %-24s" % (
                    rec, mode, r, st["rc"], "%d/%d" % (st["located"], st["frames"]), st["maps"], st["keyframes"], st["points"],
                    st["wall"], ate, katE))
            # Swift vs each C++ run, and the C++ pairs.
            cpps = [r for r in runs if r.startswith("cpp") and traj[r]]
            sw = [load for load in [traj.get("swift")] if load]
            cc = [align_rmse(traj[a], traj[b], mode == "mono")[0] for a, b in itertools.combinations(cpps, 2)]
            sc = [align_rmse(traj[c], traj["swift"], mode == "mono")[0] for c in cpps] if sw else []
            length = path_length(traj[cpps[0]]) if cpps else float("nan")
            loc = [stats(os.path.join(d, c))["located"] for c in cpps]
            sloc = stats(os.path.join(d, "swift"))["located"] if "swift" in runs else 0
            line = "  -> %s %s: path %.2f (cpp1 units); ATE C++ vs C++ %s; Swift vs C++ %s; located C++ %s, Swift %d" % (
                rec, mode, length, fmt(cc), fmt(sc), loc, sloc)
            print(line)
            summary.append(line)
    print("\nSUMMARY")
    for s in summary:
        print(s)


def fmt(v):
    v = [x for x in v if x == x]
    if not v:
        return "-"
    return "min %.4f / median %.4f / max %.4f" % (min(v), float(np.median(v)), max(v))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["run", "report"])
    ap.add_argument("--oss-run")
    ap.add_argument("--out", required=True)
    ap.add_argument("--runs", default=DEFAULT_RUNS)
    ap.add_argument("--rec", action="append")
    ap.add_argument("--mode", action="append")
    ap.add_argument("--cpp-reps", type=int, default=3)
    ap.add_argument("--cpp", default=os.environ.get("ORBSLAM3_UPSTREAM_WORK", HOME + "/.orbslam3-upstream") + "/build/macos/mono_inertial")
    ap.add_argument("--voc", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../vocabulary/ORBvoc.bin"))
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    recs = a.rec or RECS
    modes = a.mode or ["mono", "imu"]
    out = os.path.abspath(a.out)
    if a.cmd == "run":
        if not a.oss_run:
            sys.exit("--oss-run is required for run")
        oss = os.path.abspath(a.oss_run)
        jobs = []
        for rec in recs:
            for mode in modes:
                d = os.path.join(out, "%s_%s" % (rec, mode))
                base = [a.voc, os.path.join(a.runs, rec, "orbslam3.yaml"), os.path.join(a.runs, rec, "euroc")]
                extra = ["mono"] if mode == "mono" else []
                jobs.append((oss, base + ["swift"] + extra, os.path.join(d, "swift")))
        # Swift (deterministic) in parallel, in the background, while the C++ runs one at a time.
        with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as ex:
            futs = [ex.submit(run_one, *j) for j in jobs]
            for rep in range(1, a.cpp_reps + 1):
                for rec in recs:
                    for mode in modes:
                        d = os.path.join(out, "%s_%s" % (rec, mode))
                        base = [a.voc, os.path.join(a.runs, rec, "orbslam3.yaml"), os.path.join(a.runs, rec, "euroc")]
                        extra = ["mono"] if mode == "mono" else []
                        name = "cpp%d" % rep
                        run_one(a.cpp, base + [name] + extra, os.path.join(d, name))
                        print("done %s %s %s" % (rec, mode, name), flush=True)
            for f in futs:
                f.result()
    report(out, recs, modes)


if __name__ == "__main__":
    main()
