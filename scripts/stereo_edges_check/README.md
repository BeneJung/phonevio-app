# stereo_edges_check

Moved 4 Dec 2026: the checked file(s) now live in `StrayScanner/OrbSlamSwift` (wired in by the
extensions' design, PORTING.md part "Extensions"). build.sh adds a file only if the OrbSlamSwift
folder given does not have it already, so the commands below work with the app's folder or a
snapshot; the staging / file argument is kept for older snapshots and is otherwise ignored.

Check of the stereo parts of `StrayScanner/OrbSlamSwift/{G2oTypes,OptimizableTypes,G2oStandardTypes}.swift` (G2oStereoTypes.swift was merged into them on 4 Dec 2026) (OrbSlamSwift/README.md E1, E2, E5 for
two-camera rigs): every optimiser error term of ORB-SLAM3's stereo, RGB-D and two-camera paths,
against the original C++ (C++ ORB-SLAM3 static library `~/.orbslam3-upstream/build/macos/liborbslam3.a` with
its bundled g2o).

## Run

From the repository root (`app/PhoneVIO`):

```
scripts/stereo_edges_check/build.sh StrayScanner/OrbSlamSwift StrayScanner/OrbSlamSwift <outdir> run [n_edges [n_ba]]
```

- `n_edges`: random cases per edge type (default 3000); `n_ba`: problems per kind (default 50).
- Builds `<outdir>/oracle` (C++, clang -O3 as the library) and `<outdir>/check_swift` (the port
  folder + `main.swift`), runs the oracle into
  `<outdir>/edges.txt` and `<outdir>/ba.txt` (about 60 MB and 15 MB with the defaults), compares,
  and deletes the two files. Prints `STEREO EDGES CHECK PASSED` and exits 0 only if everything passes.
- Without `run` it only builds; then `oracle edges <file> [n]`, `oracle ba <file> [n]`,
  `check_swift <edges file> <ba file>`.

## What is compared

Edges (bit for bit, two NaNs equal): for each case the oracle sets random but valid states
(Pinhole and KannalaBrandt8 cameras with random parameters, rigs with small and large relative
rotations, 5 % of the points behind the camera, information Identity * invSigma2 or a random SPD
matrix), calls `computeError()`, `chi2()`, `RobustKernelHuber::robustify(chi2)` with a random
delta, `isDepthPositive()` where the class has it, and `linearizeOplus()` through the
JacobianWorkspace as the optimiser does, and `GetHessian()` where Optimizer.cc calls it.

| Record | C++ | Swift |
|---|---|---|
| CAM2 | `ImuCamPose(Frame*)` of a frame with `mpCamera2` (the `num_cams>1` block), then `VertexPose::oplus` 0-2 times | `imuCamPoseAddCamera2`, `VertexPose.oplus` |
| VST | `EdgeStereo(cam_idx)` | `EdgeStereo` (+ `imuCamPoseProjectStereo`) |
| VSTP | `EdgeStereoOnlyPose` + `GetHessian` | `EdgeStereoOnlyPose` |
| VMO / VMOP | `EdgeMono(cam_idx)`, `EdgeMonoOnlyPose(Xw, cam_idx)` on two-camera poses | the port's existing classes |
| TB / TBP | `EdgeSE3ProjectXYZToBody`, `EdgeSE3ProjectXYZOnlyPoseToBody`, `mTrl` as Optimizer.cc builds it | the Swift classes, `mTrl = Converter.toSE3Quat(Trl)` |
| SS / SSP | `g2o::EdgeStereoSE3ProjectXYZ`, `g2o::EdgeStereoSE3ProjectXYZOnlyPose` | `g2o.EdgeStereoSE3ProjectXYZ`, `g2o.EdgeStereoSE3ProjectXYZOnlyPose` |

Border cases (appended to `edges.txt` after the random cases, same records, identity poses and
rigs so the camera-frame point is the input bit for bit): the camera centre, points on the optical
axis (KB8 r = 0), z = +0 / -0 / negative subnormal, 1/z beyond FLT_MAX or below FLT_MIN (g2o's
float `invz`), overflowing squares, bf = 0, wide angles, and chi2 exactly at the Huber threshold
(delta 1 with error (1, 0, 0), and delta 1 -/+ 1 ulp); all four rig mixes of Pinhole / KB8,
cam_idx 0 and 1. 144 records per VertexPose edge type, 36 per SE3Quat edge type.

Branch counters: `check_swift` counts, per record type, the Huber regimes reached (chi2 < delta^2,
== delta^2, > delta^2, NaN), isDepthPositive 0 / 1 and non-finite values, prints them, and fails
if any of them was never reached.

Optimisation (`ba.txt`), 10 iterations each, the port's solver against g2o with the same settings:

| Kind | Problem |
|---|---|
| BA6 | SE3 poses (first fixed) + marginalized points; g2o stereo, ORB-SLAM3 mono and ToBody edges; Huber; BlockSolver_6_3 + LinearSolverEigen + Levenberg |
| PO | one SE3 pose; the three OnlyPose variants; BlockSolver_6_3 + LinearSolverDense + Levenberg |
| BAI | two-camera VertexPose (first fixed) + points; EdgeStereo(0), EdgeMono(0), EdgeMono(1); BlockSolverX + LinearSolverEigen + Levenberg |
| POI | one two-camera VertexPose; EdgeStereoOnlyPose, EdgeMonoOnlyPose(0/1); BlockSolverX + LinearSolverDense + Gauss-Newton |

Bit for bit: robust chi2 before the run, number of iterations. Final robust chi2, every edge's
chi2 and every estimate: |Swift - C++| / max(1, |C++|). Each problem also runs twice more in Swift
with one input changed by 1 ulp (pose 0's translation x up, y down); per class of values the
largest difference to the C++ must stay below max(1e-10, 10 x the largest change those 1-ulp input
changes cause). Reason: the port's solver is not bit-exact in the Schur complement products
(PORTING.md section 5), and a bundle adjustment amplifies last-bit differences over its iterations.

## Independent re-check (3 Dec 2026, snapshot layer4)

Clean rerun passed. Border cases and branch counters added (above): all bit-identical, every
regime reached. Mutation test: fusing the stereo `proj_jac(2,2) += bf*inv_z2` differently, or using a
double `bf*invz` in `EdgeStereoSE3ProjectXYZ::cam_project`, fails the check. Unfusing
`res[0] - bf*invz` in the OnlyPose `cam_project` cannot be detected and changes nothing:
bf and invz both hold float values, so their product is exact in double.

## Result (3 Dec 2026, snapshot layer4, defaults: 3000 cases per edge type, 50 problems per kind)

`STEREO EDGES CHECK PASSED`, exit 0, about 1.5 minutes including the build.

- Edges: every error, chi2, rho, isDepthPositive, Jacobian, GetHessian and the two-camera
  ImuCamPose / VertexPose values bit-identical (12000 poses, 3000 cases per edge type).
- PO and POI (no Schur complement): bit-identical after 10 iterations.
- BAI: max relative difference 6e-13 (poses), 6e-11 (points), 1e-11 (edge chi2).
- BA6: 2e-8 (poses), 3e-6 (points), 2e-5 (single edge chi2), 1.5e-8 (total chi2); a 1-ulp input
  change moves the Swift result by as much (3e-8, 5e-6, 1e-5, 1.5e-8). The cause is g2o's
  `EdgeStereoSE3ProjectXYZ::cam_project`, which computes `const float invz`: the error is quantised
  in 1/z at float precision and the converged state of a stereo BA is that sensitive in the C++
  too. Measured: with a double `invz` (an experiment, not the port) the 1-ulp sensitivity of the
  same problems drops from 4e-6 to 6e-13; with mono edges only BA6 agrees to about 1e-11.
