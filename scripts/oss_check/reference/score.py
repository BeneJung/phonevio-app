#!/usr/bin/env python3
# scripts/oss_check/reference/score.py
# phonevio: scores ORB-SLAM3 trajectories against ground truth the way ORB-SLAM3's own
# evaluation does (evaluation/evaluate_ate_scale.py): timestamps matched to the nearest ground
# truth pose within 20 ms, positions aligned in closed form (Horn), RMSE of the position error.
# SE3 alignment for stereo, inertial and RGB-D; Sim3 (with scale) for pure monocular. Both are
# always computed and stored. The frame trajectory (f_*.txt, CameraTrajectory.txt) gives
# "ate" and the coverage; the keyframe trajectory (kf_*.txt, KeyFrameTrajectory.txt) "ate_kf".
# Coverage = poses written / frames given; ORB-SLAM3 writes only the frames of its biggest map.
# Extra counts from log.txt: maps (REFSTATS line of reference_report.h), loops, merges, resets.
#
# Frames: ORB-SLAM3 writes the IMU (body) pose with an IMU, otherwise the pose of the left
# camera. EuRoC and TUM-VI ground truth is the body frame, so for the camera-only modes it is
# moved to the left camera with T_b_c1 from upstream's Stereo-Inertial settings (the same as
# upstream's evaluation/Ground_truth/EuRoC_left_cam). TUM RGB-D ground truth is the camera.
#
#   score.py all [--root ~/.orbslam3-upstream/reference]     ($ORBSLAM3_UPSTREAM_WORK/reference if set; the C++ build
#       folder, scripts/oss_check/PORTLIB.md)
#       every <root>/<mode>/<seq>/run<i>/: score.json per run, <root>/summary.json
#   score.py one <mode> <seq> <trajectory file> [--frames N]
#       one trajectory (e.g. of the Swift port), same scoring; prints JSON
import argparse
import glob
import json
import os
import re
import statistics

import numpy as np

HOME = os.environ.get('ORBSLAM3_UPSTREAM_WORK') or os.path.expanduser('~/.orbslam3-upstream')   # the C++ build folder (PORTLIB.md)
EX = HOME + '/upstream/ORB_SLAM3/Examples'
DATA = HOME + '/datasets'
MAX_DT = 0.02  # s, as ORB-SLAM3's evaluation (20000000 ns)

SEQS = {
    'MH_01_easy': dict(kind='euroc', path='euroc/MH_01_easy', ts='EuRoC_TimeStamps/MH01.txt'),
    'V1_01_easy': dict(kind='euroc', path='euroc/V1_01_easy', ts='EuRoC_TimeStamps/V101.txt'),
    'room1_512': dict(kind='tumvi', path='tum-vi/dataset-room1_512_16', ts='TUM_TimeStamps/dataset-room1_512.txt'),
    'fr1_desk': dict(kind='rgbd', path='tum-rgbd/rgbd_dataset_freiburg1_desk', assoc='fr1_desk'),
    'fr3_long_office_household': dict(kind='rgbd', path='tum-rgbd/rgbd_dataset_freiburg3_long_office_household',
                                      assoc='fr3_office'),
}
MODES = ['mono_euroc', 'mono_inertial_euroc', 'stereo_euroc', 'stereo_inertial_euroc',
         'mono_tum_vi', 'mono_inertial_tum_vi', 'stereo_tum_vi', 'stereo_inertial_tum_vi', 'rgbd_tum']


def quat_to_rot(qw, qx, qy, qz):
    q = np.stack([qw, qx, qy, qz], -1)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    R = np.empty(q.shape[:-1] + (3, 3))
    R[..., 0, 0] = 1 - 2 * (y * y + z * z); R[..., 0, 1] = 2 * (x * y - z * w); R[..., 0, 2] = 2 * (x * z + y * w)
    R[..., 1, 0] = 2 * (x * y + z * w); R[..., 1, 1] = 1 - 2 * (x * x + z * z); R[..., 1, 2] = 2 * (y * z - x * w)
    R[..., 2, 0] = 2 * (x * z - y * w); R[..., 2, 1] = 2 * (y * z + x * w); R[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def read_T_b_c1(yaml_path):
    text = open(yaml_path).read()
    m = re.search(r'IMU\.T_b_c1:.*?data:\s*\[([^\]]*)\]', text, re.S)
    return np.array([float(v) for v in m.group(1).replace('\n', ' ').split(',') if v.strip()]).reshape(4, 4)


def load_gt(seq, camera_frame):
    """Ground truth as (t [s], positions Nx3) in the frame the estimate is in."""
    s = SEQS[seq]
    root = os.path.join(DATA, s['path'])
    if s['kind'] == 'rgbd':
        a = np.loadtxt(root + '/groundtruth.txt', comments='#')
        return a[:, 0], a[:, 1:4]
    csv = root + ('/mav0/state_groundtruth_estimate0/data.csv' if s['kind'] == 'euroc' else '/mav0/mocap0/data.csv')
    a = np.loadtxt(csv, delimiter=',', comments='#')
    t, p = a[:, 0] * 1e-9, a[:, 1:4]
    if camera_frame:  # p_wc = p_wb + R_wb t_bc
        R = quat_to_rot(a[:, 4], a[:, 5], a[:, 6], a[:, 7])
        T = read_T_b_c1(EX + '/Stereo-Inertial/' + ('EuRoC.yaml' if s['kind'] == 'euroc' else 'TUM-VI.yaml'))
        p = p + R @ T[:3, 3]
    return t, p


def n_frames(seq, mode):
    s = SEQS[seq]
    if s['kind'] == 'rgbd':
        f = EX + '/RGB-D/associations/' + s['assoc'] + '.txt'
    else:
        sub = {'mono': 'Monocular', 'mono_inertial': 'Monocular-Inertial', 'stereo': 'Stereo',
               'stereo_inertial': 'Stereo-Inertial'}[mode.rsplit('_euroc', 1)[0].rsplit('_tum_vi', 1)[0]]
        f = EX + '/' + sub + '/' + s['ts']
    return sum(1 for line in open(f) if line.strip())


def load_estimate(path):
    """ORB-SLAM3 trajectory: EuRoC style (time in ns) or TUM style (time in s); t x y z qx qy qz qw."""
    rows = [line.replace(',', ' ').split() for line in open(path) if line.strip() and not line.startswith('#')]
    if not rows:
        return np.zeros(0), np.zeros((0, 3))
    a = np.array([[float(v) for v in r[:8]] for r in rows])
    t = a[:, 0] * (1e-9 if a[0, 0] > 1e12 else 1.0)
    _, idx = np.unique(t, return_index=True)
    return t[idx], a[idx, 1:4]


def associate(t_est, t_gt):
    j = np.clip(np.searchsorted(t_gt, t_est), 1, len(t_gt) - 1)
    j = np.where(np.abs(t_gt[j - 1] - t_est) < np.abs(t_gt[j] - t_est), j - 1, j)
    ok = np.abs(t_gt[j] - t_est) < MAX_DT
    return np.nonzero(ok)[0], j[ok]


def align(est, gt, with_scale):
    """Horn / Umeyama as in ORB-SLAM3's evaluate_ate_scale.py: gt ~ s R est + t. Returns RMSE, s."""
    me, mg = est.mean(0), gt.mean(0)
    e0, g0 = est - me, gt - mg
    U, _, Vh = np.linalg.svd(e0.T @ g0)  # W^T of the upstream code, same rotation
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vh) < 0:
        S[2, 2] = -1
    R = (U @ S @ Vh).T
    s = float(np.sum(g0 * (e0 @ R.T)) / np.sum(e0 * e0)) if with_scale else 1.0
    err = gt - (s * (est - me) @ R.T + mg)
    return float(np.sqrt(np.mean(np.sum(err * err, 1)))), s


def score_trajectory(mode, seq, traj, frames=None):
    inertial = 'inertial' in mode
    camera = not inertial and SEQS[seq]['kind'] != 'rgbd'
    t_gt, p_gt = load_gt(seq, camera)
    order = np.argsort(t_gt)
    t_gt, p_gt = t_gt[order], p_gt[order]
    t, p = load_estimate(traj)
    frames = frames or n_frames(seq, mode)
    out = dict(poses=int(len(t)), frames=frames, coverage=round(len(t) / frames, 4))
    if len(t) < 3:
        return dict(out, matched=0, ate_se3=None, ate_sim3=None, scale=None, ate=None)
    i, j = associate(t, t_gt)
    se3, _ = align(p[i], p_gt[j], False)
    sim3, s = align(p[i], p_gt[j], True)
    mono = mode.startswith('mono_') and not inertial
    return dict(out, matched=int(len(i)), ate_se3=round(se3, 5), ate_sim3=round(sim3, 5), scale=round(s, 4),
                ate=round(sim3 if mono else se3, 5), alignment='Sim3' if mono else 'SE3')


def parse_run(d):
    r = {}
    if os.path.exists(d + '/time.txt'):
        r.update({k: float(v) for k, v in (x.split('=') for x in open(d + '/time.txt').read().split())})
    log = open(d + '/log.txt', errors='replace').read() if os.path.exists(d + '/log.txt') else ''
    # LoopClosing prints these at every verbosity level.
    r['loops'] = log.count('*Loop detected')
    r['merges'] = log.count('*Merge detected')
    r['map_resets'] = log.count('LM: Reseting current map in Local Mapping')  # every reset of the active map
    m = re.search(r'REFSTATS (.*)', log)
    if m:
        for kv in m.group(1).split():
            k, v = kv.split('=')
            r[k] = v if k == 'kf_per_map' else float(v)
    return r


def score_all(root):
    summary = {}
    for mode in MODES:
        for seq in SEQS:
            # A run without time.txt is still running (or was killed): left out.
            runs = sorted(d for d in glob.glob(f'{root}/{mode}/{seq}/run*') if os.path.exists(d + '/time.txt'))
            if not runs:
                continue
            per = []
            for d in runs:
                trajs = glob.glob(d + '/f_*.txt') + glob.glob(d + '/CameraTrajectory.txt')
                r = parse_run(d)
                r['run'] = os.path.basename(d)
                if trajs and r.get('exit', 1) == 0:
                    r.update(score_trajectory(mode, seq, trajs[0]))
                    # The keyframe trajectory, scored the same way. Frames tracked before the IMU
                    # initialisation keep their early (wrong) scale in the frame trajectory; keyframes
                    # are corrected by the inertial bundle adjustments.
                    kfs = glob.glob(d + '/kf_*.txt') + glob.glob(d + '/KeyFrameTrajectory.txt')
                    if kfs:
                        k = score_trajectory(mode, seq, kfs[0])
                        r.update(ate_kf=k['ate'], keyframes_saved=k['poses'])
                else:
                    r.update(ate=None, coverage=0.0, failed=True)
                json.dump(r, open(d + '/score.json', 'w'), indent=1)
                per.append(r)
            ok = [r for r in per if r.get('ate') is not None]

            def stat(key, rs, f=statistics.median):
                v = [r[key] for r in rs if r.get(key) is not None]
                return round(f(v), 4) if v else None
            summary.setdefault(mode, {})[seq] = dict(
                runs=len(per), runs_ok=len(ok),
                command='cd %s && %s' % (runs[0], open(runs[0] + '/command.txt').read().strip())
                if os.path.exists(runs[0] + '/command.txt') else None,
                alignment=ok[0]['alignment'] if ok else None,
                ate_min=stat('ate', ok, min), ate_median=stat('ate', ok), ate_max=stat('ate', ok, max),
                ate_kf_min=stat('ate_kf', ok, min), ate_kf_median=stat('ate_kf', ok), ate_kf_max=stat('ate_kf', ok, max),
                ate_se3_median=stat('ate_se3', ok), ate_sim3_median=stat('ate_sim3', ok), scale_median=stat('scale', ok),
                coverage_median=stat('coverage', per), coverage_min=stat('coverage', per, min),
                maps_median=stat('maps', per), maps_max=stat('maps', per, max),
                wall_s_median=stat('wall_s', per), track_ms_median=stat('track_median_ms', per),
                loops_median=stat('loops', per), merges_median=stat('merges', per), map_resets_median=stat('map_resets', per),
                per_run=[{k: r.get(k) for k in ('run', 'ate', 'ate_kf', 'ate_se3', 'ate_sim3', 'scale', 'coverage', 'maps', 'kf_per_map',
                                                 'loops', 'merges', 'map_resets', 'wall_s', 'track_median_ms', 'exit')} for r in per])
    json.dump(summary, open(root + '/summary.json', 'w'), indent=1)
    return summary


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('all'); a.add_argument('--root', default=HOME + '/reference')
    o = sub.add_parser('one'); o.add_argument('mode'); o.add_argument('seq'); o.add_argument('trajectory')
    o.add_argument('--frames', type=int, help='frames given to the system (default: as in the upstream timestamp file)')
    args = ap.parse_args()
    if args.cmd == 'one':
        print(json.dumps(score_trajectory(args.mode, args.seq, args.trajectory, args.frames), indent=1))
        return
    s = score_all(args.root)
    print('%-24s %-26s %4s %7s %7s %7s %6s %5s %7s' % ('mode', 'seq', 'ok', 'ATEmin', 'ATEmed', 'ATEmax', 'cover', 'maps', 'wall_s'))
    for mode, seqs in s.items():
        for seq, v in seqs.items():
            f = lambda x: '-' if x is None else '%.4f' % x
            print('%-24s %-26s %2d/%d %7s %7s %7s %6s %5s %7s' % (mode, seq, v['runs_ok'], v['runs'], f(v['ate_min']), f(v['ate_median']),
                  f(v['ate_max']), f(v['coverage_median']), v['maps_median'], v['wall_s_median']))


if __name__ == '__main__':
    main()
