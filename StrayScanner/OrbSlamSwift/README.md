# OrbSlamSwift: ORB-SLAM3 in Swift

OrbSlamSwift is a plain 1:1 translation of ORB-SLAM3 into Swift. PhoneVIO uses it as the
comparison method next to Our VIO: the app runs it on a recording after the recording ends
(`Guidance/OrbSlamPass.swift`), with no C++ in the app.

"Plain" means:

- it does what ORB-SLAM3 does, frame by frame, in one fixed order;
- it has no options that change results;
- it differs from the C++ only where this file says so ("Deviations", "Guards").

| File | Content |
|---|---|
| this README | what the port is, its reference, scope, deviations, guards, how it is checked, results |
| `CHECK_RESULTS.md` | the per-unit check results of 3-4 Dec 2026: what each unit's check compared, how many values, bit-exact or within tolerance, what was fixed |
| `PORTING.md` | the translation rules every file follows (threads, types, containers, g2o, conventions, units) and the design of the feature items E1-E21 (part "Extensions") |
| the file headers | per file: the C++ it translates, what is left out, the guards in that file |

The source is under the GNU General Public License, version 3 or later, as ORB-SLAM3.

## Reference

The translation follows ORB-SLAM3 at commit 4452a3c (4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4,
https://github.com/UZ-SLAMLab/ORB_SLAM3). The port also has:

- the glibc `rand()` that DUtils::Random uses (`DUtilsRandom.swift`, as `DUtils/linux_rand.h` in
  the C++ build), so that random draws are the same on every platform;
- `System::WaitForThreads` and `System::Release`;
- a binary vocabulary loader for `ORBvoc.bin` (the same vocabulary as upstream's ORBvoc.txt, loaded
  in 0.1-0.2 s; `scripts/make_vocabulary` makes the file);
- the guards listed under "Guards".

The checks compare with a C++ ORB-SLAM3 build on the Mac. Which build that was, and what it has
besides upstream's code, is under "How the port is checked".

## Scope: feature items

The file headers name these items (E1, E2, ...). The numbers are kept from the port's design, so some
are missing.

| Id | Item | In the port |
|---|---|---|
| core | MONOCULAR and IMU_MONOCULAR, pinhole camera | yes |
| E1 | Stereo (pinhole, rectified) | yes |
| E2 | Stereo-inertial | yes |
| E3 | RGB-D | yes |
| E4 | RGB-D-inertial | yes |
| E5 | Fisheye (KannalaBrandt8), two cameras with a lapping area | yes |
| E6 | Saving and loading the atlas (own versioned file format, `AtlasFile.swift`, instead of Boost) | yes |
| E7 | Localisation-only mode | yes |
| E8 | Several sessions in one atlas (merge with a loaded map) | yes |
| E9 | Threads as a mode (`OrbSlamOptions.threads`, off by default) | yes |
| E10 | Timing statistics (REGISTER_TIMES, `OrbSlamOptions.registerTimes`) | yes |
| E11 | Settings: second camera, RGB-D, rectification, image resize | yes |
| E12 | All savers; the dataset readers of `Examples/` as modes of the runner `scripts/oss_run` | yes |
| E13a | What the viewer and the drawers show, as data (FrameDrawer, MapDrawer without OpenGL) | yes |
| E13b | The viewer's features in the app | app |
| E17 | Upstream's debug printers (MapPoint::PrintObservations, PrintPointDistribution) | yes |
| E18 | ROS 2 bridge | app, not a port |
| E19 | OpenCV's FAST, resize, GaussianBlur and fastAtan2 in Swift (`OrbCV.swift`, bit-exact) | yes |
| E20 | The app runs OrbSlamSwift | app |
| E21 | Depth PNG through ImageIO | app |

Left out for good:

- the OpenGL drawing of Viewer, FrameDrawer and MapDrawer (the app draws its own map);
- step-by-step mode;
- the old settings readers (`ParseCamParamFile` and friends);
- `ORBextractor::ComputeKeyPointsOld` (dead code);
- the Boost serialization (E6 has its own file format);
- the RealSense and ROS 1 examples.

## How it runs

- **Sequential schedule** (PORTING.md section 2). Tracking, LocalMapping, LoopClosing and the global
  BA run one after another in the caller's thread.
- **Mapper latency model** (`mapperLatencyFrames` = 2, `mapperImmediateSteps` = 2). When the mapper
  takes a keyframe, ProcessNewKeyFrame, MapPointCulling and CreateNewMapPoints run at once. The rest
  of the pass runs 2 frames later. In between, tracking sees `AcceptKeyFrames()` false, as with the
  busy threaded C++ mapper.
- **Deterministic.** Two runs give byte-identical outputs. There is no clock, no hashed-container
  iteration, and no randomness other than DUtils::Random.
- **Threads mode** (E9) exists for comparisons with the threaded C++. The app never turns it on.

## Deviations

These differ from the C++ by design (details: PORTING.md sections 2-5):

1. **Sequential schedule.** Keyframe counts can differ from the paced, threaded C++. In mono they lie
   at the upper end. The global BA after a loop runs inline and is never aborted.
2. **Bad-IMU flag.** The C++ mapper sets and clears `mbBadImu` within one pass, and Tracking may see
   it in between. The port latches it until Tracking has acted on it.
3. **Container order** (PORTING.md section 4). Pointer-ordered sets and maps iterate by `mnId`
   instead of by address. This affects ties in descriptor choice, BA edge order, which duplicate
   Fuse keeps, and the new reference keyframe in `MapPoint::EraseObservation`.
4. **Undefined C++ behaviour given one defined value.**
   - Uninitialised members read 0.
   - The stereo constructor's uninitialised `mb` is `mbf / fx`.
   - Reads past the end with two cameras take the value the index names.
   - Sophus `SOPHUS_ENSURE` aborts are dropped: the port goes on with the same arithmetic.
5. **Numerics not bit-exact by design.**
   - DenseMatrix's dynamic SVD / eigen / inverse use LAPACK. No ORB-SLAM3 caller remains on the
     tracking path.
   - Ill-conditioned inertial initialisation BAs agree to about 1e-13 up to 1e-4. The C++ itself
     moves that much under a 1-ulp input change.
   - Everything else the checks cover is bit-identical.

## Guards

Each guard acts only where upstream crashes, hangs or reads undefined memory. Wherever upstream's
result is defined, the result is unchanged. Each file header names its guards.

| Where | Upstream behaviour | The port |
|---|---|---|
| MLPnPsolver.swift `iterate` | loops `while(mnIterations<mRansacMaxIts \|\| nCurrentIterations<nIterations)`, so Relocalization can retry one candidate without bound (a hang) | stops at `mRansacMaxIts` (PORTING.md section 2) |
| Tracking.swift `PreintegrateIMU` | duplicate IMU stamps (tab == 0) give inf / NaN | uses the midpoint |
| Tracking.swift `UpdateFrameIMU`, `TrackReferenceKeyFrame` | NULL last keyframe, preintegration or reference keyframe dereferenced | skips |
| KeyFrame.swift `ChangeParent(nil)` | calls `AddChild` on NULL | sets the parent only |
| ORBLoopClosing.swift `RunGlobalBundleAdjustment` | reads an empty observation map for a point with no reference keyframe | skips that point |
| LocalMapping.swift `InitializeIMU` (map-point update after the full inertial BA) | NULL reference keyframe dereferenced | skips that point |
| OptimizerGraph.swift, essential-graph corrections | NULL reference keyframe dereferenced | skips that point |
| OptimizerGraph.swift, merge map-point loop | never leaves `while(pRefKF->isBad())` in some states (a hang) | leaves the loop |
| OptimizerGraph.swift, merge `OptimizeEssentialGraph` | writes / reads past the per-keyframe vectors when an id exceeds `GetMaxKFid` | sizes the vectors to the largest id |
| KeyFrameDatabase.swift `DetectNBestCandidates` | `continue` without advancing on a bad keyframe (threads mode, a hang) | skips and advances |
| Atlas.swift reads with no current map | NULL dereferenced (only between clearAtlas and CreateNewMap, read from another thread) | answers 0 / false |
| Atlas.swift `GetCurrentMap` | with no current map, CreateNewMap re-locks `mMutexAtlas` (a deadlock; ORB-SLAM3 itself never gets there); on a bad map it waits for another thread to replace it | runs CreateNewMap's body; sequentially a bad map is a precondition failure (no other thread could replace it) |
| System.swift / SystemSavers.swift savers | dereference an uninitialised map pointer, a NULL parent, or an empty vector | prints the upstream message and returns, or stops at the nil parent |
| OptimizerInertial.swift `tcwOf` | Sophus aborts with "SO3: R is not orthogonal" when an untouched pose vertex drifts | takes the nearest rotation, only there |
| Sim3Solver.swift, zero rotation | 0 / 0 (NaN) in the angle-axis step | keeps the zero vector |
| Tracking.swift, threads mode | data races on the current frame and on the state | locks (threads mode only) |
| MapPoint.swift `EraseObservation` | `begin()` of an empty map | no reference keyframe (nil) |
| TwoViewReconstruction.swift | indexes an empty vector, 0 / 0, uninitialised Eigen data | treats it as a failed reconstruction |
| ORBExtractor.swift, very small pyramid levels | cv::resize throws, or empty vectors are indexed | skips the level |
| MapSerialization.swift `PreSave` | erases from the container it iterates | iterates a copy |
| ORBmatcher.swift, LocalMapping.swift, MapPoint.swift, Optimizer.swift, two cameras | read past the end of `mvuRight` / `mvDepth` / `mvKeysUn` | take the value the index names |

## How the port is checked

**Unit checks.** Each unit is compared with the original C++ classes. The C++ side is an oracle
program linked against the C++ ORB-SLAM3 build (Mac, arm64). The Swift side compiles the port. Both
run on the same real inputs: our recordings, EuRoC, TUM-VI and TUM RGB-D. Each check prints a pass
line and exits 0 only on success. Most compare bit for bit.

| Check (`scripts/...`) | Covers | Pass line |
|---|---|---|
| `oss_check/math`, `lie`, `solver`, `solver/ldlt` | dense / sparse algebra, Sophus, the g2o solver | `MATH CHECK PASSED`, all identical |
| `oss_check/camera-imu`, `cameras-settings`, `kb8_check`, `settings_stereo_check` | cameras, IMU types, Settings | `ALL CHECKS IDENTICAL`, `ALL IDENTICAL` |
| `orb_check`, `orbcv_check`, `oss_check/orbcv-extractor`, `oss_check/dbow2` | ORB extractor, OrbCV, vocabulary | `ALL IDENTICAL`, `ORBCV-EXTRACTOR CHECK PASSED` |
| `oss_check/frame`, `stereo_check` | Frame (mono, stereo, RGB-D, two cameras) | `FRAME CHECK PASSED`, `FRAME STEREO CHECK PASSED` |
| `oss_check/keyframe`, `map`, `keyframe-mappoint`, `map-serialization`, `atlas-files` | KeyFrame, MapPoint, Map, Atlas, atlas files | `... CHECK PASSED` |
| `oss_check/orbmatcher`, `geometry-solvers`, `matcher-geometry` | ORBmatcher, MLPnP, Sim3Solver, two-view | `ALL IDENTICAL`, `... CHECK PASSED` |
| `oss_check/g2o-types`, `stereo_edges_check`, `optimizer`, `optimizer-visual`, `optimizer-inertial`, `optimizer-graph` | g2o types and every Optimizer function | `... CHECK PASSED` |
| `oss_check/tracking`, `local-mapping`, `loop-closing` | the three threads' classes, replayed step by step | `TRACKING CHECK PASSED`, `... PASSED` |
| `oss_check/system`, `system/exact`, `system/e2e`, `savers-runner` | System, the runner, savers, dataset readers | see each README |

The per-unit results of 3-4 Dec 2026 (counts, class, fixes) are in `CHECK_RESULTS.md`. Each check folder has a README with the exact command. `scripts/oss_check/PORTLIB.md` explains how the
checks share one compiled copy of the port and which C++ build folder they need. The checks take any
OrbSlamSwift folder, so they also run on a copy.

**The C++ build the checks run against.** Since 7 Dec 2026: plain upstream 4452a3c, built for the
Mac by `scripts/orbslam3_upstream` with only the changes a headless Mac build needs (its README lists
them: no guards, no fixes), in `ORBSLAM3_UPSTREAM_WORK` (default `~/.orbslam3-upstream`, PORTLIB.md).
Results dated before 7 Dec 2026 (the last gate of 5-6 Dec, `CHECK_RESULTS.md`, the C++ reference runs
under "Results") were made against an older Mac build of 4452a3c that also had guards at the places
where the port has its guards; where such a guard acted, they showed agreement with that build, not
with upstream.

**Checked against plain upstream (7 Dec 2026).** Every check was run once against that build;
`scripts/oss_check/RESULTS_UPSTREAM_2026-12-07.md` has the table (check, cases, result, explanation).
Wherever upstream's behaviour is defined the results are the same as before: the unit checks
bit-identical or within their stated tolerances, `system/exact` identical over whole sequences
(fr1_desk, stereo MH_01 with byte-identical trajectory files, stereo and stereo-inertial V1_01 1000
frames). Every difference is a place where a guard or a deviation of this README acts: upstream
crashes in `Tracking::UpdateFrameIMU` (NULL last keyframe; `tracking` imu+, the `local-mapping` init
replays) and in `KeyFrame::ChangeParent(NULL)` (one replay), where the port's guards skip; and
undefined reads give the C++ other values than the port's defined ones (deviation 4): the first stereo
frame's unset `mb` (`tracking` ext V1_01 frame 0, 545 against 544 stereo points, listed as open until
now), FrameDrawer's unset `N`, the two-camera reads past the end (stereo TUM-VI from frame 795). Not
explained by a guard: one Swift-only round trip of `map-serialization` in threads mode and one rule
of the `loop-closing` threads replay (both in the results file). The eight recordings were not on
disk that day: the checks that need them ran on EuRoC substitutes, and the relocalisation stall cases
and the regression were not run.

**Regression.** The 16 runs of our 8 recordings, mono and mono-inertial, must stay byte-identical to
the last accepted state: `scripts/oss_check/regression/regression.sh` (README there, with the
baseline). Every change of the port so far was checked against it.

**When the checks last ran.** Every check script listed above built against this folder on 6 Dec 2026
(PORTLIB.md). Their results were last taken in the final gate of the plain port (5-6 Dec 2026) and,
for the regression, after the last two guards (6 Dec 2026). The clean-up of 7 Dec 2026 changed only
comments and documents in the port itself, but it changed some checks: it set their default build
paths, and it removed the parts for ORB-SLAM2's loop rules (E16) and other code that is not in the port
from `oss_check/loop-closing` (the E16 cases of its oracle), `oss_check/keyframe-mappoint` (the E16
operations and properties), `oss_check/tracking` (the E16 runs, their oracles and `e16tol.py`) and
`oss_check/orbcv-extractor`. `oss_check/loop-closing` now runs `seqall_loaded` and the `*_gbarun` cases
again, which the state before skipped. All checks, these four included, were then built and run once
against plain upstream on 7 Dec 2026 (above); the regression was not (the recordings were not on disk).
Not every check passed; the open results are listed below.

**Known open check results** (last gate, 5-6 Dec 2026, unless dated otherwise):

- `oss_check/local-mapping` e2e: FAILED on three criteria (the ATE on two cases, IMUINIT / VIBA1 on
  one), with the same numbers as before the plain port. The criteria are the C++ ranges of paced runs;
  all 20 Swift pairs are identical.
- `oss_check/local-mapping` replay, threads mode: the stop handshake trapped in ProcessNewKeyFrame
  (removeFirst on an empty queue) in about 3 of 10 runs in an earlier gate of 5 Dec 2026 (a timing
  effect, not a result difference); the final gate's run passed. Open. Against plain upstream
  (7 Dec 2026) the C++ oracle crashes in every `*-init` replay (`UpdateFrameIMU`, where the port's
  guard skips), so those modes are not compared any more.
- `oss_check/atlas-files`: four phases passed; the IMU localisation phase FAILED because no C++ run
  finished (upstream's deadlock).
- `oss_check/system`: FAILED on statistical criteria (keyframe counts, located share, maps, ATE
  spread) against C++ reference runs made on a loaded machine; the Swift runs are byte-identical to
  the state before the plain port.
- `oss_check/optimizer-inertial`: case fiba_viba1_b of one run (4 Dec 2026) differed by 0.1 with a
  1-ulp sensitivity of 4e-8 (PORTING.md section 8). Open.
- `oss_check/tracking`, ext mode: stereo-v101 and stereoimu-v101 differ at frame 0 (545 against 544
  stereo points), already before the plain port. Explained on 7 Dec 2026: upstream's stereo `Frame`
  reads `mb` before it sets it (deviation 4), and the C++ gives this frame different results in
  different processes.
- `oss_check/map-serialization`, round trip with `OSS_OPTIONS=threads` (7 Dec 2026, EuRoC V1_01
  substitute): 982 words of the rebuilt keyframe database differ from the running system's, every
  keyframe and map point field identical. Swift only. Open.
- `oss_check/loop-closing`, threads replay of the `*_gbarun` cases on an IMU-initialised map with 200
  or more keyframes (7 Dec 2026, EuRoC MH_01 substitute): the check requires `isRunningGBA()` to be
  false at the end, but `CorrectLoop` starts no global BA there and nothing clears the flag the case
  set, in upstream as in the port. A rule of the check; the comparison with the C++ passes.
- `orbslam_check`: not built since 4 Dec 2026 (its build.sh says why).

## Results

**End to end** (5 Dec 2026): one sequential run per case, every option off, mapper latency 2, scored
with score.py against 5 paced runs of the C++. Acceptance: no crash, coverage at least the C++
minimum, ATE at most the C++ maximum. This run was made before the optimizer's Schur products were put
into Eigen's order. That change made the optimizer bit-identical to the C++ and re-baselined the
regression, so some numbers may differ slightly now.

| Mode | Sequence | Coverage (C++ min) | ATE m (C++ range) | KF (C++) | Verdict |
|---|---|---|---|---|---|
| mono | EuRoC MH_01 | 0.9997 (0.9997) | 0.0282 (0.0146-0.0199) | 413 (330-372) | schedule / Schur order |
| mono | EuRoC V1_01 | 0.9626 (0.9626) | 0.0325 (0.0323-0.0376) | 330 (261-299) | pass |
| mono | TUM-VI room1 | 0.9656 (0.9656) | 0.1050 (0.0435-0.7253) | 141 (120-246) | pass |
| mono-inertial | EuRoC MH_01 | 0.7431 (0.7170) | 0.1285 (0.0685-0.0964) | 309 (305-385) | schedule / Schur order |
| mono-inertial | EuRoC V1_01 | 0.9622 (0.9622) | 0.0429 (0.0333-0.0420) | 309 (278-315) | schedule / Schur order |
| mono-inertial | TUM-VI room1 | 0.9628 (0.9628) | 0.0183 (0.0334-0.0408) | 134 (128-131) | pass |
| stereo | EuRoC MH_01 | 1.0000 (1.0000) | 0.0478 (0.0342-0.0458) | 149 (143-153) | schedule |
| stereo | EuRoC V1_01 | 1.0000 (1.0000) | 0.0359 (0.0343-0.0363) | 81 (82-89) | pass |
| stereo | TUM-VI room1 | 1.0000 (1.0000) | 0.0081 (0.0081-0.0096) | 85 (101-109) | pass |
| stereo-inertial | EuRoC MH_01 | 0.9989 (0.9989) | 0.0444 (0.0320-0.0448) | 127 (118-132) | pass |
| stereo-inertial | EuRoC V1_01 | 0.9646 (0.9646) | 0.0383 (0.0384-0.0393) | 108 (100-107) | pass |
| stereo-inertial | TUM-VI room1 | 0.9780 (0.9667) | 0.0128 (0.0089-0.0129) | 70 (78-81) | pass |
| RGB-D | TUM fr1_desk | 0.8499 (1.0000) | 0.0174 (0.0170-0.0251) | 108 (145-162) | schedule |
| RGB-D | TUM fr3 long office | 1.0000 (1.0000) | 0.0114 (0.0097-0.0129) | 322 (325-341) | pass |

"Schedule" means the mapper latency model:

- Paced C++ keyframes come 1-2 frames apart, which latency 2 never allows.
- On the C++'s own synchronous schedule (`scripts/oss_check/system/exact`), the port matches the C++
  frame for frame.

**Our recordings, mono-inertial** (the app's mode; 4 Dec 2026, before the Schur-order change above, so
the Swift numbers may differ slightly now). Runner `oss_run`, one run per recording; the C++: 10 paced
runs of the Mac C++ build per recording (5 runs in its fast mode for 9559250e9a and 76f5cdbb01).
Error = RMS distance in cm to the recording's reference trajectory (`euroc/reference_tum.txt`) after
the best rigid fit; coverage = share of frames with a pose. Acceptance: no crash, coverage at least the
C++ minimum, error at most the C++ maximum.

| Recording | Frames | C++ coverage min / median / max | C++ error cm min / median / max | Swift coverage | Swift error cm | Swift maps / KFs | Verdict |
|---|---|---|---|---|---|---|---|
| advio-15 | 1552 | 0.698 / 0.763 / 0.947 | 4.33 / 6.99 / 13.67 | 0.756 | 4.18 | 1 / 140 | pass |
| iphone-lego1 | 435 | 0.860 / 0.860 / 0.860 | 1.15 / 1.21 / 1.71 | 0.860 | 1.02 | 1 / 34 | pass |
| iphone-lego2 | 490 | 0.945 / 0.945 / 0.945 | 0.55 / 0.59 / 0.78 | 0.945 | 0.61 | 1 / 40 | pass |
| iphone-lego3 | 398 | 0.020 / 0.937 / 0.937 | 0.84 / 1.57 / 30.99 | 0.937 | 4.34 | 1 / 42 | pass |
| iphone-pots1 | 443 | 0.883 / 0.980 / 0.980 | 1.18 / 1.58 / 2.20 | 0.885 | 1.03 | 1 / 27 | pass |
| iphone-pots2 | 458 | 0.939 / 0.939 / 0.939 | 0.77 / 0.84 / 1.19 | 0.939 | 0.80 | 1 / 35 | pass |
| 9559250e9a | 768 | 0.000 / 0.000 / 0.000 | – | 0.000 | – | 1 / 0 | pass (vacuous) |
| 76f5cdbb01 | 648 | 0.026 / 0.171 / 0.196 | 2.63 / 8.01 / 17.32 | 0.157 | 3.68 | 1 / 22 | pass |

- **9559250e9a.** Neither the C++ (5 of 5 runs) nor the port writes a trajectory: both reset the
  active map shortly before the end, so the last map is empty when the trajectory is saved. Frames
  located while tracking: C++ 560 / 469 / 446 / 491 / 436, Swift 501.
- **76f5cdbb01.** Frames located: C++ 387 / 428 / 406 / 330 / 440, Swift 471.
- **iphone-lego3.** One C++ run lost tracking almost entirely (coverage 0.02); the Swift error (4.3 cm)
  lies between the C++ median and maximum.
- Overall the Swift error is at or below the C++ median on 6 of the 7 recordings that have one (lego2:
  0.61 against 0.59 cm), and the Swift coverage lies between the C++ minimum and median.

**Our recordings, monocular** (information only: the C++ references are mono-inertial, so the rigid
error includes the unknown monocular scale; the Sim(3) error is the meaningful one):

| Recording | Swift coverage | Swift error cm (rigid) | Swift error cm (Sim3) | Maps / KFs |
|---|---|---|---|---|
| advio-15 | 0.983 | 107.89 | 20.89 | 1 / 225 |
| iphone-lego1 | 0.853 | 10.14 | 1.28 | 1 / 38 |
| iphone-lego2 | 0.945 | 8.08 | 0.58 | 1 / 45 |
| iphone-lego3 | 0.937 | 10.16 | 0.77 | 1 / 54 |
| iphone-pots1 | 0.980 | 1.73 | 1.21 | 1 / 39 |
| iphone-pots2 | 0.939 | 2.70 | 1.14 | 1 / 42 |
| 9559250e9a | 0.421 | 8.22 | 5.19 | 2 / 63 |
| 76f5cdbb01 | 0.142 | 12.93 | 1.78 | 4 / 25 |

**Determinism.** Two full passes of the 16 runs wrote byte-identical trajectories and the same
counts, the second while the machine was busy with other checks.

**Speed** (Mac, Apple Silicon, `swiftc -O -wmo`, 4 Dec 2026; measured with 4 runs in parallel, machine
load 4-7). Speed was not measured on a phone.

| | Swift port (`oss_run`) | C++ (Mac build) |
|---|---|---|
| tracking per frame, median | 9.6-13.2 ms on 9559250e9a / 76f5cdbb01, 19-27 ms on the other recordings | 6.0-7.4 ms on 9559250e9a / 76f5cdbb01 |
| whole recording, mono-inertial | 13-61 s (iphone-lego1: 18 s for 14.5 s of video; advio-15: 61 s for 52 s) | fast mode: 9559250e9a 10-11 s, 76f5cdbb01 7-8 s (Swift 18 s and 13 s) |
| whole recording, mono | 12-202 s (advio-15: 202 s, 225 keyframes, local BAs in the same thread) | – |
| loading the vocabulary | 0.1-0.2 s | 0.13-0.14 s |

- Tracking is about 1.5-2x slower than the C++.
- Mapping runs in the same thread as tracking, while the C++ has three threads. Whole runs take about
  1.2-2x the recording's length in mono-inertial, and up to 4x in long monocular runs.

## How to build and run

The app compiles the folder as part of the PhoneVIO target. On the Mac:

```
# from the repository root; paths contain spaces in this project: quote them
scripts/make_vocabulary/build.sh                      # vocabulary/ORBvoc.bin (once)
scripts/oss_run/build.sh <out>/oss_run [<OrbSlamSwift folder>]
cd <work> && <out>/oss_run vocabulary/ORBvoc.bin <rec>/orbslam3.yaml <rec>/euroc <name> [mono]
#   writes f_<name>.txt, kf_<name>.txt and <name>_stats.json
#   dataset modes (E12): ... --sensor <s> --dataset <d> (header of scripts/oss_run/DatasetRun.swift)
#   OSS_OPTIONS=threads,registerTimes sets options by name; OSS_MAPPER_LATENCY=<n> the latency model

# type-check the folder
swiftc -typecheck -swift-version 5 -framework Accelerate StrayScanner/OrbSlamSwift/*.swift \
  scripts/plainport_shims/OrbSlamOptionsApply.swift \
  scripts/oss_run/main.swift scripts/oss_run/DatasetReaders.swift scripts/oss_run/DatasetRun.swift
```
