"""paths.py <trajectory A> <trajectory B>: how far two paths of one recording are apart.

Both as the app writes them (ns x y z qx qy qz qw). Poses at the same time stamps (to 1 ms) are
paired; B is fitted onto A with rotation, shift and size (Umeyama) and the remaining distance is
given as RMSE and largest, in cm; also the RMSE with rotation and shift only.

numpy only.
"""
import sys
import numpy as np


def read(path):
    rows = [l.split() for l in open(path) if l.strip() and not l.startswith("#")]
    t = np.array([float(r[0]) * 1e-9 for r in rows])
    p = np.array([[float(x) for x in r[1:4]] for r in rows])
    return t, p


def fit(a, b, scale=True):
    """b moved onto a: returns b's points after the fit."""
    ma, mb = a.mean(0), b.mean(0)
    A, B = a - ma, b - mb
    U, S, Vt = np.linalg.svd(A.T @ B / len(a))
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1
    R = U @ D @ Vt
    s = (S * np.diag(D)).sum() / (B ** 2).sum(1).mean() if scale else 1.0
    return (s * (R @ B.T)).T + ma


def main(a_path, b_path):
    ta, pa = read(a_path)
    tb, pb = read(b_path)
    ia, ib = [], []
    j = 0
    for i, t in enumerate(ta):
        while j < len(tb) and tb[j] < t - 5e-4:
            j += 1
        if j < len(tb) and abs(tb[j] - t) <= 5e-4:
            ia.append(i)
            ib.append(j)
    if len(ia) < 3:
        print("fewer than 3 common poses")
        return 1
    a, b = pa[ia], pb[ib]
    d = np.linalg.norm(fit(a, b) - a, axis=1)
    d0 = np.linalg.norm(fit(a, b, scale=False) - a, axis=1)
    print(f"common poses {len(ia)} of {len(ta)} / {len(tb)}; after rotation, shift and size: RMSE {100 * np.sqrt((d ** 2).mean()):.2f} cm, "
          f"largest {100 * d.max():.2f} cm; without size: RMSE {100 * np.sqrt((d0 ** 2).mean()):.2f} cm")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
