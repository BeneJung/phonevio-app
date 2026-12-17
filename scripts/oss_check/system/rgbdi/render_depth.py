#!/usr/bin/env python3
"""render_depth.py <EuRoC sequence folder> <out folder> [workers] [first n frames]

phonevio, OrbSlamSwift check of the unit "system" (layer-3 verify, 4 Dec 2026): a synthetic RGB-D-inertial
sequence from EuRoC V1_01 (no RGB-D-inertial data with ground truth is on disk). The depth of each cam0 image is
rendered from the Leica scan mav0/pointcloud0/data.ply (T_WR = identity, corrected by T_CORR below) at the
ground-truth pose of the image time (state_groundtruth_estimate0: body in world, linear / slerp interpolation; cam0 sensor.yaml T_BS),
in the DISTORTED image's pixel grid (radial-tangential projection), because ORB-SLAM3 reads the depth at the raw
keypoint (Frame::ComputeStereoFromRGBD uses mvKeys). Camera z in metres x 5000 as 16-bit PNG (DepthMapFactor 5000,
as TUM RGB-D), 0 = no depth. Z-buffer at half resolution with a 2 x 2 splat (the scan is sparser than the pixels),
holes closed by the nearest valid depth of the 3 x 3 neighbourhood, then nearest-neighbour upsampling. Frames
without ground truth (the first ~21 and last ~19) get an empty depth image. Points nearer than 0.2 m are skipped.
The result only has to be the same input for the C++ and the Swift port; it is not a physical sensor model.

Writes <out>/mav0/depth0/data/<time>.png and links <out>/mav0/{cam0,imu0,state_groundtruth_estimate0} to the
sequence, so that the folder is an EuRoC layout for oss_run --sensor rgbd_inertial and the C++ oracle.
Needs a Python environment with numpy and opencv-python. Deterministic (same files every time).
"""
import os, sys, glob
import numpy as np
from multiprocessing import Pool

SEQ, OUT = sys.argv[1], sys.argv[2]
WORKERS = int(sys.argv[3]) if len(sys.argv) > 3 else 4
NMAX = int(sys.argv[4]) if len(sys.argv) > 4 else None
W, H = 752, 480
FX, FY, CX, CY = 458.654, 457.296, 367.215, 248.375
K1, K2, P1, P2 = -0.28340811, 0.07395907, 0.00019359, 1.76187114e-05
T_BS = np.array([[0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975],
                 [0.999557249008, 0.0149672133247, 0.025715529948, -0.064676986768],
                 [-0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949],
                 [0.0, 0.0, 0.0, 1.0]])
FACTOR = 5000.0
# The scan and the ground truth are not quite in the same frame: an ICP of stereo points (SGBM, 11 frames) in the
# ground-truth frame against the scan (align_stereo_pts.py, align_icp.py) gives scan = T_CORR * ground truth, a 1.7 deg
# rotation and 5.8 cm (median point distance 5.8 -> 4.6 cm; the rest is stereo noise and things moved between scan and
# recording, e.g. a mattress and the checkerboard, which the depth therefore does not show where the image does).
T_CORR = np.array([[0.9995926795065798, -0.028525628482116372, 0.0008738401200846348, -0.0140313645529029],
                   [0.02851642186976463, 0.9995511947958955, 0.009177290767684835, 0.05298960133669573],
                   [-0.00113523592300222, -0.009148633875570718, 0.9999575059659274, 0.011207304578307913],
                   [0.0, 0.0, 0.0, 1.0]])
USE_CORR = True


def load_cloud():
    cache = os.path.join(OUT, 'cloud.npy')
    if os.path.exists(cache):
        return np.load(cache)
    text = open(os.path.join(SEQ, 'mav0/pointcloud0/data.ply')).read()
    body = text[text.index('end_header') + len('end_header'):]
    a = np.fromstring(body, sep=' ').reshape(-1, 7)[:, :3].astype(np.float64)
    np.save(cache, a)
    return a


def quat_to_R(q):  # w x y z
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def slerp(q0, q1, a):
    d = np.dot(q0, q1)
    if d < 0: q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + a * (q1 - q0)
        return q / np.linalg.norm(q)
    th = np.arccos(d)
    return (np.sin((1 - a) * th) * q0 + np.sin(a * th) * q1) / np.sin(th)


GT = np.loadtxt(os.path.join(SEQ, 'mav0/state_groundtruth_estimate0/data.csv'), delimiter=',', comments='#')
GT_T = GT[:, 0].astype(np.int64)


def pose_at(t):
    """T_WC at image time t (ns) or None outside the ground truth."""
    if t < GT_T[0] or t > GT_T[-1]: return None
    i = int(np.searchsorted(GT_T, t))
    if GT_T[i] == t: j, a = i, 0.0
    else: j, a = i - 1, (t - GT_T[i - 1]) / float(GT_T[i] - GT_T[i - 1])
    k = min(j + 1, len(GT) - 1)
    p = (1 - a) * GT[j, 1:4] + a * GT[k, 1:4]
    q = slerp(GT[j, 4:8], GT[k, 4:8], a)
    T_WB = np.eye(4); T_WB[:3, :3] = quat_to_R(q); T_WB[:3, 3] = p
    return (T_CORR if USE_CORR else np.eye(4)) @ T_WB @ T_BS


CLOUD = None


def render(t):
    import cv2
    path = os.path.join(OUT, 'mav0/depth0/data/%d.png' % t)
    if os.path.exists(path): return
    T = pose_at(t)
    hw, hh = W // 2, H // 2
    zbuf = np.full(hw * hh, np.inf)
    if T is not None:
        R, c = T[:3, :3], T[:3, 3]
        P = (CLOUD - c) @ R      # camera frame: R^T (X - c)
        z = P[:, 2]
        m = z > 0.2
        P, z = P[m], z[m]
        x, y = P[:, 0] / z, P[:, 1] / z
        m = (np.abs(x) < 1.2) & (np.abs(y) < 0.9)
        x, y, z = x[m], y[m], z[m]
        r2 = x * x + y * y
        rad = 1 + K1 * r2 + K2 * r2 * r2
        xd = x * rad + 2 * P1 * x * y + P2 * (r2 + 2 * x * x)
        yd = y * rad + P1 * (r2 + 2 * y * y) + 2 * P2 * x * y
        u = (FX * xd + CX) / 2.0
        v = (FY * yd + CY) / 2.0
        us, vs, zs = [], [], []
        for du in (0, 1):
            for dv in (0, 1):
                us.append(np.floor(u - 0.5 + du)); vs.append(np.floor(v - 0.5 + dv)); zs.append(z)
        u = np.concatenate(us).astype(np.int64); v = np.concatenate(vs).astype(np.int64); z = np.concatenate(zs)
        m = (u >= 0) & (u < hw) & (v >= 0) & (v < hh)
        idx, z = v[m] * hw + u[m], z[m]
        order = np.lexsort((idx, z))             # by depth, ties by index: deterministic
        idx, z = idx[order], z[order]
        uniq, first = np.unique(idx, return_index=True)
        zbuf[uniq] = z[first]
    zimg = zbuf.reshape(hh, hw)
    # close holes with the nearest valid depth of the 3 x 3 neighbourhood
    pad = np.pad(zimg, 1, constant_values=np.inf)
    nb = np.min(np.stack([pad[dy:dy + hh, dx:dx + hw] for dy in range(3) for dx in range(3)]), axis=0)
    zimg = np.where(np.isinf(zimg), nb, zimg)
    zimg[np.isinf(zimg)] = 0
    full = np.repeat(np.repeat(zimg, 2, axis=0), 2, axis=1)
    d = np.clip(np.round(full * FACTOR), 0, 65535).astype(np.uint16)
    tmp = path + '.tmp.png'
    cv2.imwrite(tmp, d)
    os.rename(tmp, path)


def init():
    global CLOUD
    CLOUD = np.load(os.path.join(OUT, 'cloud.npy'))


if __name__ == '__main__':
    os.makedirs(os.path.join(OUT, 'mav0/depth0/data'), exist_ok=True)
    for sub in ('cam0', 'imu0', 'state_groundtruth_estimate0'):
        link = os.path.join(OUT, 'mav0', sub)
        if not os.path.lexists(link): os.symlink(os.path.join(os.path.abspath(SEQ), 'mav0', sub), link)
    load_cloud()
    times = [int(l.split(',')[0]) for l in open(os.path.join(SEQ, 'mav0/cam0/data.csv')) if l[0] != '#']
    if NMAX: times = times[:NMAX]
    with Pool(WORKERS, initializer=init) as p:
        p.map(render, times, chunksize=8)
    print('rendered', len(times), 'depth images into', os.path.join(OUT, 'mav0/depth0/data'))
