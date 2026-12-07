# scripts/oss_check/optimizer

phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "optimizer" of the second
workflow: the stereo, RGB-D and two-camera (fisheye) branches of `Optimizer.swift` and
`OptimizerInertial.swift`, and their locks. `OptimizerGraph.swift` has no sensor-specific branch
(only `bFixScale`, covered by `scripts/oss_check/optimizer-graph`); it is covered here through the
mono regression.

## What it compares

`oracle.cpp` runs the ORIGINAL ORB-SLAM3 (`~/.orbslam3-upstream/build/macos/liborbslam3.a`, never rebuilt)
through `ORB_SLAM3::System` on a public dataset, in five sensor modes:

| mode | data | sensor |
|---|---|---|
| `stereo_euroc` | EuRoC MH_01_easy, 400 frames | STEREO (rectified) |
| `stereo_inertial_euroc` | EuRoC V1_01_easy, 700 frames | IMU_STEREO |
| `stereo_tum_vi` | TUM-VI room1 512, up to 1500 frames | STEREO, two KannalaBrandt8 cameras |
| `stereo_inertial_tum_vi` | TUM-VI room1 512, 700 frames | IMU_STEREO, two KannalaBrandt8 cameras |
| `rgbd_tum` | TUM RGB-D fr1_desk, 400 frames | RGBD |

At chosen moments it forks one child per test. The child writes the complete input of one Optimizer
call (`<test>.in`: map, keyframes, map points, frames, IMU data, bit patterns), makes the call on the
original objects and writes the complete state afterwards and the returned values (`<test>.out`).
`main.swift` (`opt_check`) rebuilds the same objects with OrbSlamSwift, requires the rebuilt input to be
bit-identical to the dump, makes the same call with the port and compares everything in the dump.

Functions: PoseOptimization, LocalBundleAdjustment (mapper and merge), GlobalBundleAdjustemnt (both
recovery paths, robust and not), OptimizeSim3, LocalInertialBA (large / recinit / perturbed),
FullInertialBA (gba / fixlocal / init / viba), the three InertialOptimization overloads,
MergeInertialBA, PoseInertialOptimizationLastKeyFrame / LastFrame.

**Tolerance: none.** Every value bit-identical, every flag and count identical. The C++ calls are
deterministic (single-threaded g2o) and every operation of the port can be Eigen's. `OSS_TOL=1` gives
FullInertialBA / io_init / io_viba the older tolerance (10 x the C++'s own 1-ulp sensitivity, from the
`.sens` dumps); diagnostic only.

### Known cause of the failures that remain (cross-unit, not in this unit's files)

`G2oOptimizer.swift`'s `BlockSolver.solve` sums the Schur complement products left to right without
FMA. Eigen evaluates them differently (fused chains for packet rows, trees or sequential sums for the
rest, GEMV kernels for the dynamic `BlockSolverX`). `probe_schur.cpp` measures this order. The probe
matches Eigen in every coefficient; the port's sums differ in about 20 % of them. On 4 Dec 2026, with the
Schur products changed to that order in a scratch copy, all tests of all five modes were bit-identical,
FullInertialBA included. That change also alters 8 of the 16 mono / mono-inertial regression runs, so it
was not made here. It is in `schur_eigen_order.patch` (a unified diff of `G2oOptimizer.swift`).

On 4 Dec 2026 the current port matched in 391 of 411 tests. All 20 failures are of this kind:
- stereo_inertial_euroc: 11 (merge, FullInertialBA);
- stereo_tum_vi: 2 (GBA);
- stereo_inertial_tum_vi: 7 (FullInertialBA).

stereo_euroc and rgbd_tum passed completely.

### Undefined behaviour in the C++ on two-camera maps

The port has a documented deviation for each of these cases:

- **Merge LocalBundleAdjustment, observation by the right camera only (left index -1).** The C++ reads
  `mvpMapPoints[(size_t)-1]`. The child moves each keyframe's `mvpMapPoints` to a buffer whose preceding
  word is NULL, so the C++ skips the observation exactly as the port does.
- **MergeInertialBA, the same kind of observation.** The C++ reads `mvKeysUn[-1]` / `mvuRight[-1]` with
  no NULL test, so the result is not comparable. The child first erases these observations with
  ORB-SLAM3's own `EraseMapPointMatch` / `EraseObservation`, then dumps the input.
- **OptimizeSim3, a match at a right-camera index of KF1.** The C++ reads `mvKeysUn[i]` past its end;
  the oracle crashed with SIGBUS. The oracle makes no such match. Instead, for every sim3 test of a
  two-camera map, `opt_check` injects one on a fresh copy of the input. It requires no trap and exactly
  the result without the match, because the port leaves the match out. The port before this check
  trapped on all 12 such tests.

### Options and locks

- `OSS_LOCKS=1` makes the `CppMutex` locks real (as in the threads mode). A lock taken twice on one
  thread hangs; a watchdog fails the run after 600 s without progress. The results must not change.
- `OSS_OPTIONS=<list>` applies `OrbSlamOptions` on the port side (`threads`, `registerTimes`); the results
  must not change.

## How to run

From the repository root (app/PhoneVIO):

```
scripts/oss_check/optimizer/build.sh StrayScanner/OrbSlamSwift /tmp/opt run                 # all five modes
LOCKS=1 scripts/oss_check/optimizer/build.sh StrayScanner/OrbSlamSwift /tmp/opt run stereo_tum_vi
KEEP_DUMPS=1 ...      # keep the dumps (0.3-1 GB per mode)
SKIP_ORACLE=1 ...     # rebuild only opt_check, reuse kept dumps
/tmp/opt/opt_check /tmp/opt/<mode> [-v] [test ...]                                         # single tests
xcrun --sdk macosx clang++ -arch arm64 -std=c++14 -O3 -DNDEBUG -I$HOME/.orbslam3-upstream/upstream/eigen-3.4.0 \
  scripts/oss_check/optimizer/probe_schur.cpp -o /tmp/probe_schur && /tmp/probe_schur
```

The script passes when it prints `OPTIMIZER CHECK: ALL MODES PASSED` and exits 0. Each mode takes a few
minutes. The C++ mapper runs threaded, but the oracle waits for it after every frame.
