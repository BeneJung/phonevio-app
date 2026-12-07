# OrbSlamSwift: porting ORB-SLAM3 to Swift

phonevio's Swift translation of ORB-SLAM3. The translation follows ORB-SLAM3 at commit 4452a3c;
the C++ side of the checks is a Mac build of it in the C++ build folder `$ORBSLAM3_UPSTREAM_WORK`
(default `~/.orbslam3-upstream`; scripts/oss_check/PORTLIB.md). README.md, "Reference" and "How the
port is checked", says what that build has besides upstream's code.
This file is the design every unit follows. It is binding: if a unit must deviate, change this file
in the same step.

Contents: 1 scope · 2 sequential threads · 3 type mappings · 4 ordered containers and std::list ·
5 optimiser (g2o) API · 6 conventions · 7 units · 8 verification · 9 build recipes.

The part "Extensions" at the end (X1-X15) extends this design to the feature items E1-E21 of
README.md; where it says an item is in, the "Out of scope" list below no longer applies to that item.

---

## 1. Scope

**In scope:** the MONOCULAR and IMU_MONOCULAR sensors, with a Pinhole camera and
radial-tangential distortion (k1 k2 p1 p2 [k3]). Kept from the C++ build the port was translated
against (README.md, "Reference"):

- `DUtils/linux_rand.h`: the glibc-rand generator that DUtils::Random uses.
- null-pointer guards where upstream dereferences NULL (README.md, "Guards").
- `System::WaitForThreads` and `System::Release`.
- the binary vocabulary loader `loadFromBinaryFile` for ORBvoc.bin.

**Out of scope:**

- Viewer, FrameDrawer and MapDrawer.
- stereo, RGB-D and KannalaBrandt8, together with every `Nleft != -1` / `mpCamera2` branch, the
  `...ToBody` edges and the stereo edges.
- atlas save and load, and the checksum.
- localisation-only mode (`mbOnlyTracking` stays false) and step-by-step mode.
- timing and statistics members and files, and REGISTER_TIMES.
- `ComputeKeyPointsOld`.
- the old-format settings parsers (`ParseCamParamFile` and friends). System requires
  `File.version: "1.0"`.
- the Settings image resize (`needToResize`). The runner aborts if it is set.
- serialization (`PreSave` / `PostLoad` / backups) and debug printers.

### Per C++ file

| C++ file | Swift file | Ported | Left out |
|---|---|---|---|
| ORBextractor.cc | ORBExtractor.swift (step 1) | everything except `ComputeKeyPointsOld` | – |
| MapPoint.cc (numerical cores) | ORBMapPoint.swift (step 1) | descriptor distance, distinctive descriptor, normal/depth, predictScale | – |
| Converter.cc | Converter.swift | `toSE3Quat` ×2, `toSophus` ×2, `toMatrix3f`, `toVector3f` (MLPnP) | cv::Mat conversions, `toDescriptorVector`, Euler |
| GeometricTools.cc | GeometricTools.swift | `ComputeF12`, `Triangulate` (with a private bit-exact port of Eigen's `JacobiSVD<Matrix4f>`, ComputeFullV) | `CheckMatrices` |
| Thirdparty/Sophus | Sophus.swift | SO3, SE3, RxSO3, Sim3 as used | everything else |
| g2o types/se3quat.h, sim3.h | G2oSE3QuatSim3.swift | SE3Quat, Sim3 | – |
| g2o core (graph, Levenberg, GN, block solver, linear solvers, Huber) | G2oCore.swift, G2oOptimizer.swift | the behaviour ORB-SLAM3 relies on (§5) | factories, caches, parameters, OpenMP, statistics |
| g2o types_six_dof_expmap / types_sba / types_seven_dof_expmap | G2oStandardTypes.swift | VertexSE3Expmap, VertexSBAPointXYZ, VertexSim3Expmap, EdgeSim3 | g2o's own projection and stereo edges |
| CameraModels/Pinhole.cpp, GeometricCamera.h | GeometricCamera.swift | everything except `toK()` (cv::Mat) | KannalaBrandt8 |
| OpenCV undistort.dispatch.cpp (4.10.0) | GeometricCamera.swift | `cvUndistortPoints` (`cvUndistortPointsInternal`, no R, P = K, 5 iterations); float (CV_32FC2) and double (CV_64FC2) overloads | – |
| ImuTypes.cc | ImuTypes.swift | Point, Bias, Calib, IntegratedRotation, Preintegrated, and the float Jacobian helpers | serialization, `operator<<` |
| Settings.cc | Settings.swift | readCamera1 (PinHole), readImageInfo, readIMU, readORB, readLoadAndSave, readOtherParameters; a port of OpenCV 4.10's YAML reader (YAMLParser, FileNode, `cv::read(FileNode, Mat)`); a file OpenCV rejects stops with fatalError (`FileStorage.parseError`) | readCamera2, readRGBD, readViewer, rectification |
| DBoW2 BowVector, FeatureVector, ScoringObject (L1), FORB | DBoW2.swift | as named | other scorings |
| DBoW2 TemplatedVocabulary | ORBVocabulary.swift | loadFromBinaryFile, loadFromTextFile, the transforms, score | training, database, saving |
| DUtils Random.cpp + linux_rand.h | DUtilsRandom.swift | SeedRand(int), SeedRandOnce(int), RandomInt | clock seeding, RandomValue, Gaussian, UnrepeatedRandomizer |
| Frame.cc | Frame.swift | monocular constructor, copy, all monocular members | stereo/RGB-D constructors, ComputeStereoMatches, the right-camera code |
| KeyFrame.cc | KeyFrame.swift | everything monocular | right-camera getters, serialization |
| KeyFrameDatabase.cc | KeyFrameDatabase.swift | add, erase, clear, clearMap, DetectNBestCandidates, DetectRelocalizationCandidates | DetectLoopCandidates, DetectCandidates, DetectBestCandidates (unused) |
| MapPoint.cc | MapPoint.swift | everything except the inverse-depth constructor | PrintObservations |
| Map.cc | Map.swift | everything except the debug functions | thumbnail, PrintEssentialGraph, CheckEssentialGraph, printReprojectionError |
| Atlas.cc | Atlas.swift | everything except the viewer and save/load | – |
| ORBmatcher.cc | ORBmatcher.swift | all public functions | right-camera branches |
| TwoViewReconstruction.cc | TwoViewReconstruction.swift | all | – |
| MLPnPsolver.cpp | MLPnPsolver.swift | all | – |
| Sim3Solver.cc | Sim3Solver.swift | all | – |
| G2oTypes.cc | G2oTypes.swift | ImuCamPose, GDirection, the vertices, EdgeMono, EdgeMonoOnlyPose, EdgeInertial(GS), EdgeGyroRW, EdgeAccRW, ConstraintPoseImu, EdgePriorPoseImu, EdgePriorAcc, EdgePriorGyro, Edge4DoF, ExpSO3, LogSO3, the Jacobians, Skew, NormalizeRotation | stereo edges, InvDepthPoint, VertexInvDepth |
| OptimizableTypes.cpp | OptimizableTypes.swift | EdgeSE3ProjectXYZ(OnlyPose), VertexSim3Expmap, EdgeSim3ProjectXYZ, EdgeInverseSim3ProjectXYZ | the `...ToBody` edges |
| Optimizer.cc | Optimizer.swift, OptimizerInertial.swift, OptimizerGraph.swift | all functions that ORB-SLAM3 calls (§7) | – |
| Tracking.cc | Tracking.swift | monocular and IMU-monocular paths | see the file header |
| LocalMapping.cc | LocalMapping.swift | all | statistics |
| LoopClosing.cc | LoopClosing.swift | the new detector (NewDetectCommonRegions …), CorrectLoop, MergeLocal(2), GBA | the old detector, statistics |
| System.cc | System.swift | monocular API, EuRoC savers, WaitForThreads, Release | see the file header |
| the C++ runner of the build folder (mono-inertial EuRoC runner and its C interface) | scripts/oss_run/main.swift | the runner behaviour (§8) | – |

---

## 2. Sequential threads

The C++ runs Tracking, LocalMapping and LoopClosing on three threads, and the global BA on a
fourth. The port runs them one after another. Each mutex disappears with its lock.

**Per frame**, `System.TrackMonocular` does the following:

1. The C++'s reset and mode checks.
2. `mpTracker.GrabImuData` for each sample.
3. `mpTracker.GrabImageMonocular`, which runs Track.
4. The local mapper, with the latency model below: when it takes a new keyframe,
   `mpLocalMapper.RunHead(mMapperImmediateSteps)`; while it is busy, `SetAcceptKeyFrames(false)`;
   when the latency is over (or it is idle), `mpLocalMapper.Run()`: the rest of the pass and
   everything else queued.
5. `mpLoopCloser.Run()`: one pass over the loop closer's queue.
6. The tracking state, tracked map points and tracked keypoints are copied back, as in the C++.

**`LocalMapping.Run()`** repeats the body of the C++ `while(1)` loop:

```
SetAcceptKeyFrames(false)
if CheckNewKeyFrames() && !mbBadImu {
    <processing body as in the C++>
    mpLoopCloser.InsertKeyFrame
} else if <nothing queued and no reset pending> {
    SetAcceptKeyFrames(true)
    return
}
ResetIfRequested()
SetAcceptKeyFrames(true)
```

The "Safe area to stop" branch, `usleep` and `CheckFinish` / `break` are dropped.
CreateInitialMapMonocular queues two keyframes. The first one is therefore processed with
`CheckNewKeyFrames()` true, so SearchInNeighbors and the local BA are skipped for it. That is what
the threaded C++ does whenever both keyframes are queued before the mapper wakes, which is the
normal case.

**Mapper latency.** The threaded C++ mapper needs longer than one frame interval for a keyframe
(ProcessNewKeyFrame ... local BA, InitializeIMU, KeyFrameCulling: about 70 to 150 ms on the Mac,
frames come every 33 ms). Meanwhile Tracking tracks the next frames with `AcceptKeyFrames()` false
and, in monocular modes, inserts no keyframe (NeedNewKeyFrame). Running the whole pass right after
every frame (latency 0, the first version of this section) made the mapper look always idle:
keyframes on consecutive frames, which the C++ never inserts, 1.3 to 2.5 times the C++ keyframes in
mono, and other reset sequences with the IMU. `System` therefore models the busy time,
deterministically:

- `mMapperLatencyFrames` (default 2): when keyframes are queued and the mapper is idle, it takes
  them and is busy for the next 2 frames. Those frames are tracked with `AcceptKeyFrames()` false;
  after the second one `Run()` finishes the pass (and any keyframes queued meanwhile).
- `mMapperImmediateSteps` (default 2): the part of the pass that runs at once when the mapper takes a
  keyframe (`LocalMapping.RunHead`): 1 = ProcessNewKeyFrame, 2 = also MapPointCulling and
  CreateNewMapPoints. The C++ mapper pops a keyframe within about 3 ms and finishes these steps well
  within the next frame interval, so its new map points are tracked in the next frames. Deferring
  them as well (0) let IMU-monocular tracking collapse on iphone-pots2 (IMU initialised at 4.87 s,
  C++ 3.07 to 3.13 s); with 2 it initialises at 3.13 s.
- `Run()` continues a pass that RunHead started (`mnHeadStepsDone`) with SearchInNeighbors, the local
  BA, InitializeIMU, KeyFrameCulling and `mpLoopCloser.InsertKeyFrame`. `Shutdown` first finishes a
  pending pass, as the C++ mapper finishes its current keyframe before it stops.
- `mMapperLatencyFrames = 0` restores the old schedule (whole pass right after the frame).

Measured with `scripts/oss_check/local-mapping/e2e.sh` (Swift against 10 to 15 paced C++ runs per
recording and mode): IMU-monocular keyframe counts within the C++ spread on all six iphone
recordings, IMU initialisation times within 0.03 s of the C++ range, ATE within the C++-vs-C++
spread. Monocular counts are at the upper end of or somewhat above the paced C++ (lego1 38 vs 32 to
36, lego2 45 vs 32 to 45, lego3 52 vs 34 to 50 (one run 124), pots1 38 vs 21 to 32 (one run 62),
pots2 42 vs 27 to 43): the C++ mapper's busy time varies with the machine's load, the model's does
not. The paced C++ mapper is busy (AcceptKeyFrames() false) on 37 to 56 % of the frames; the
C++ in the sequential order (cppseq of e2e.sh) is what latency 0 reproduces.

**`LoopClosing.Run()`** repeats the body of its loop while `CheckNewKeyFrames()` is true. A
`continue` in the C++ (the merge-scale abort) goes to the next queued keyframe without
`mpLastCurrentKF = mpCurrentKF` and without ResetIfRequested, exactly as in the C++. Then
ResetIfRequested runs and Run returns. `RunGlobalBundleAdjustment` is called inline where the C++
starts its thread.

**What Tracking sees of the mapper.** The other threads' state, as Tracking and the loop closer read
it:

| C++ query | Sequential value | Why |
|---|---|---|
| `mpLocalMapper->AcceptKeyFrames()` | false while the mapper is busy (latency), else true | RunHead / System set it false; Run ends with `SetAcceptKeyFrames(true)` |
| `KeyframesInQueue()` | keyframes inserted while the mapper is busy, else 0 | the keyframe the mapper took is popped by RunHead (ProcessNewKeyFrame), as in the C++; Run empties the queue |
| `isStopped()` / `stopRequested()` | false | nothing stops the mapper between frames |
| `IsInitializing()` | false | `bInitializing` is true only inside InitializeIMU |
| `SetNotStop(true)` | returns true | the mapper is not stopped |
| `InterruptBA()` | sets `mbAbortBA`, which no running BA can see | `mbAbortBA = false` is set again before the local BA |
| `RequestStop()` + `while(!isStopped()) usleep` | returns immediately | the mapper is idle (LoopClosing / System) |
| `Release()` | clears the stop flags | – |
| `EmptyQueue()` | queue already empty | – |
| `RequestReset()` / `RequestResetActiveMap(pMap)` | the reset runs at once | it is the mapper's own ResetIfRequested, called inside the request; the C++ waits for exactly that |
| `mpLoopCloser->isRunningGBA()` | false after CorrectLoop / MergeLocal return | the GBA runs inline |
| `mbStopGBA` / `mbAbortBA` / `pbStopFlag` during an optimisation | never true | nothing runs concurrently |
| `WaitForThreads(s)` | true | – |

**mbBadImu.** The C++ LocalMapping sets `mbBadImu` together with a reset request
("Not enough motion for initializing"). Its own ResetIfRequested clears the flag again at the end
of the same pass (with or without the latency model the port runs that pass in one call), while Tracking (`Track()`: `if(mpLocalMapper->mbBadImu) { mpSystem->ResetActiveMap(); return; }`)
usually sees it in between, because LocalInertialBA, InitializeIMU and KeyFrameCulling run in
between and take tens of milliseconds. To model "Tracking sees it", LocalMapping keeps
`mbBadImuForTracking`:

- It is set wherever `mbBadImu = true` is set.
- It is not cleared by ResetIfRequested.
- Tracking reads it where the C++ reads `mbBadImu`, and clears it after acting on it.
- `RequestReset` / `RequestResetActiveMap` (called by `Tracking::Reset` / `ResetActiveMap`, that
  is, by a reset that Tracking or System requested) clear it. The C++ returns from these only after
  the mapper thread's ResetIfRequested has set `mbBadImu = false`, so Tracking can no longer see a
  flag that was set before the request (checked with a scratch oracle running the real
  `LocalMapping::Run` thread, 2026-12-04). Without this, a bad-IMU flag set in the same frame as a
  Tracking-requested reset made the next Track reset the new, empty map once more.

This is a deliberate choice. Compare the logs: the C++ prints "TRACK: Reset map because local
mapper set the bad imu flag".

**Other effects of sequential execution:**

- The wait `while(!mCurrentFrame.imuIsPreintegrated())` in `Tracking::UpdateFrameIMU` is dropped.
  The preintegration has always run by then. The runner, like `orbslam3_track`, holds back frames
  with fewer than two IMU samples.
- `Tracking::mnFramesToResetIMU` is never assigned by `newParameterLoader`. The objects are
  created with zero-filled memory on the test platforms (calloc-like `new` on Linux; mono_inertial
  `-zeronew`). Swift uses 0. With 0, ResetFrameIMU runs on the relocalisation frame.
- Other reads of uninitialised or past-the-end memory take the value the C++ shows in practice
  (5 Dec 2026, measured with scripts/oss_check/system/exact): the pinhole stereo Frame constructor reads
  `mb` before assigning it, which behaves as 0 on the first frame of the process and as the previous
  frame's `mbf / fx` after (Frame.swift); KeyFrameCulling on two-camera keyframes reads `mvDepth[i]`
  past its NLeft entries (the port: 0, the point counts, as in 80-99 % of the C++'s reads) and
  `mvKeysRight[i]` for i >= NLeft (the port: element i while i < NRight, else i - NLeft; past NRight
  the C++ reads garbage, which nothing reproduces: stereo TUM-VI parts from the C++ there).
- The C++ runner paces frames in real time (default mode, not "fast"); compare the port with that
  mode. Even paced, the threaded mapper is busy on a large share of the frames (above), and the
  more the machine is loaded, the more: make the C++ reference runs on an otherwise idle machine.
- **Documented deviation, hang guard (4 Dec 2026):** `MLPnPsolver::iterate` stops at
  `mRansacMaxIts`. The C++ loops `while(mnIterations<mRansacMaxIts || nCurrentIterations<nIterations)`
  (Sim3Solver has `&&`): past the limit every call runs 5 more rounds and returns a refined pose without
  `bNoMore`, so `Tracking::Relocalization` retries a candidate whose pose never reaches 50 inliers until 5
  rounds in a row find no model, i.e. without a bound. Evidence (C++ oracle, tracking check mono+, inert
  mapper): 9559250e9a frame 383, one candidate, N = 19 matches, mRansacMaxIts = 30: 545,885 calls in 260 s,
  every one true, nGood 47-48, never discarded; advio-15 frame 1159 ended after 219,134 calls (88 s C++,
  275 s Swift, identical), frame 1164 had 816,877 calls after 340 s. With the guard a candidate is discarded
  on the first call after mRansacMaxIts rounds; every round up to the limit is the C++ round. Effect: the
  16 oss_run runs are byte-identical (mono-inertial SLAM never calls Relocalization; 9559250e9a and
  76f5cdbb01 mono relocalise 99 / 138 times, but no candidate goes past mRansacMaxIts); the mono+ replays end (advio-15 1552 frames 19 s, 9559250e9a 768 frames 11 s,
  longest Relocalization 40 ms) and are bit-identical to the C++ with the same one-line change
  (scripts/oss_check/tracking, relocfix). Where it matters in use: localisation-only mode calls
  Relocalization every frame while LOST, without the 3 s limit of RECENTLY_LOST.

---

## 3. Type mappings

| C++ | Swift | Notes |
|---|---|---|
| `float` / `double` | `Float` / `Double` | exactly as in the C++, including literals (`1.0f` vs `1.0`) and the promotions of mixed expressions |
| `int`, `size_t`, `long unsigned int` | `Int` | check unsigned subtraction (`a - b` with size_t wraps), use `&+` / `&-` / `&*` where the C++ relies on wrapping |
| `(int)x`, implicit float→int | `cppInt(x)` | truncation; NaN → 0, saturates (arm64) |
| `cvRound(x)` | `cvRoundToInt(x)` | `(int)lrint(x)` as OpenCV 4.10 compiles it on arm64: half to even, NaN → 0, saturated to 64 bits, then truncated to int (wraps outside the int range: cvRound(3e9) = -1294967296, cvRound(+inf) = -1). Settings' FileNode `(int)` uses the same function |
| `Eigen::Vector2f/3f/4f`, `…d` | `Vector2f` … (SIMD) | EigenTypes.swift |
| `Eigen::Matrix2f/3f/4f`, `…d` | `Matrix3f` … (`simd_floatNxN`) | element (r, c) is `m[r: r, c: c]`; never `m[i, j]`, which is simd's (column, row) |
| `Eigen::Matrix<float,3,4>` | `Matrix34f` = `simd_float4x3` | `Matrix34d` likewise |
| `Eigen::Matrix<double,2,3>` | `Matrix23d` = `simd_double3x2` | – |
| `Eigen::MatrixXd/Xf`, `VectorXd`, and fixed sizes above 4 (Vector6d/7d/9d/15d, Matrix15d, 9x9, 24x24 …) | `DMatrix<Double/Float>` (`MatrixXd`, `VectorXd` = n×1) | column-major, zero-initialised |
| `Eigen::Quaternionf/d` | `Quaternionf/d` structs with Eigen's formulas | simd_quat is not used: its product, act and conversions differ in rounding |
| Vector3 `squaredNorm()` / `norm()` / `dot` / `cross`, fixed `inverse()` | `eigenSquaredNorm`, `eigenNorm`, `eigenDot`, `eigenCross`, `eigenInverse` (EigenTypes.swift) | `squaredNorm` is `(x*x + y*y) + z*z` without FMA. simd's own matrix inverse (3×3 / 4×4) and simd_quat product / act are **not** Eigen's (about 45 % of values differ, up to ~1e9 ulp near singularity): never use them where the C++ uses Eigen. simd `cross`, `dot` and `length` of a Vector3 happen to equal Eigen's, but write the eigen* helpers |
| Eigen JacobiSVD / SelfAdjointEigenSolver / EigenSolver / inverse / LDLT / SimplicialLDLT | DenseMatrix.swift (LAPACK sgesvd/dgesvd, dsyevd, sgeev, getrf/getri; Eigen's LDLT ported); G2oOptimizer.swift (`EigenSimplicialLDLT`: Eigen's SimplicialLDLT with AMD ordering ported) | singular / eigen vector signs can differ from Eigen's; every call site is sign-invariant (see the file headers); results agree to rounding, not bit-exact. **Bit-exact exceptions:** `g2o.EigenSimplicialLDLT` = `SimplicialLDLT<SparseMatrix<double>, Upper, AMDOrdering<int>>` (g2o's LinearSolverEigen: permutation, D and solution identical); the LDLT factors, transpositions, `isPositive`/`info` and `LDLT.solve` of a vector right-hand side (as g2o's LinearSolverDense and MLPnP use it; several right-hand sides agree to rounding only); the 3×3 / 4×4 `eigenInverse`; `MatrixXd.jacobiSVDHouseholderQRFullV(row:)` = `JacobiSVD<MatrixXd, HouseholderQRPreconditioner>(1×n, ComputeFullV).matrixV()` (MLPnP's bearing-vector nullspaces: the null space has no unique basis, LAPACK picks another one, so this one must be used); IMU::NormalizeRotation's private port of `JacobiSVD<Matrix3f>` (ImuTypes.swift); GeometricTools::Triangulate's private port of `JacobiSVD<Matrix4f>` (ComputeFullV) (LAPACK differed there by up to 225 ulp); `eigenJacobiSVD` (TwoViewReconstruction.swift, internal, generic over Float / Double) = `JacobiSVD<Matrix<T,Dynamic,Dynamic>>` with the default ColPivHouseholderQR preconditioner (ComputeFullV, optionally ComputeFullU); the same code also gives `JacobiSVD<Matrix3f>` bit-exactly; used by TwoViewReconstruction (ComputeH21 2N×9, ComputeF21 N×9 and its rank-2 step, ReconstructH, DecomposeE) and MLPnPsolver (`JacobiSVD<MatrixXd>`: the 12×12 / 9×9 system, the projections onto SO(3)), and available to other units; MLPnPsolver's private `mlpSelfAdjointEigenSolver3d` = `SelfAdjointEigenSolver<Matrix3d>`; Sim3Solver's private `sim3EigenSolver4f` = `EigenSolver<Matrix4f>` (real-eigenvalue path; LAPACK sgeev only for a 2×2 complex block of the real Schur form, which the symmetric N does not produce in practice). LAPACK differed there by T21 2e-4 (TwoViewReconstruction), computePose 4e-9 (MLPnP) and R12 8e-5 (Sim3). `eigenFixedInverse` (DenseMatrix.swift) = `Matrix<double,N,N>::inverse()` for a fixed N from 5 to 12 (PartialPivLU with triangular_solve_matrix's panel split, SmallPanelWidth 6, and its GEBP update; EdgeInertial / EdgeInertialGS, N = 9) and `eigenSelfAdjointEigenFixed` = `SelfAdjointEigenSolver<Matrix<double,N,N>>` for N >= 4 (EdgeInertial N = 9, ConstraintPoseImu N = 15); with them the EdgeInertial information and the ConstraintPoseImu H are bit-identical to the library (`V diag(eigs) Vᵀ` assigned to an existing matrix is evaluated by Eigen as the GEMM of the transposed product, see G2oTypes.swift `g2oEigenRecompose`). Until the layer-3 integration these were LAPACK getrf/getri and dsyevd (relative 1e-14 in double); that left 1-ulp differences in the IMU bias of PoseInertialOptimizationLastFrame / LastKeyFrame on 6 of 8 recordings (tracking check, imu+), so the earlier claim "float outputs bit-identical" did not hold on real tracking data. The dynamic `MatrixXd.inverse()` and `selfAdjointEigen()` remain LAPACK (no ORB-SLAM3 caller left) |
| Sophus `SO3f/d`, `SE3f/d`, `RxSO3`, `Sim3f` | `Sophus.SO3f` … in Sophus.swift | quaternion + translation storage, as Sophus |
| g2o `SE3Quat`, `Sim3`, vertices, edges, optimizer | `g2o.SE3Quat` … (§5) | – |
| `IMU::Point/Bias/Calib` | `IMU.Point/Bias/Calib` (structs) | value semantics as in the C++ |
| `IMU::Preintegrated*` | `IMU.Preintegrated` (class) | `new Preintegrated(p)` → `p.copy()` |
| `cv::KeyPoint` | `ORBKeyPoint` | `octave` is Int |
| descriptors `cv::Mat` N×32 CV_8U | `[UInt8]` of N rows of 32 bytes | `descriptor(i)` gives the row slice |
| `cv::Mat` grey image | `OrbGrayImage` (`GrayImage` until 5 Dec 2026; renamed for the app, whose own GrayImage is in Guidance/LiveTracker.swift) | packed rows |
| `cv::Point2f` / `cv::Point3f` | `Point2f` / `Point3f` (SIMD2/3 of Float) | – |
| `cv::Mat mDistCoef` | `[Float]` | – |
| `cv::Mat mK` | dropped; `mK_` (Matrix3f) is used | – |
| `KeyFrame*`, `MapPoint*`, `Map*`, `Frame*`, `GeometricCamera*`, `KeyFrameDatabase*`, `ORBVocabulary*` | final classes (GeometricCamera is a base class), compared with `===` | references are strong. `System.Release` / `Atlas.releaseAll` / `releaseReferences()` break the cycles |
| `vector<MapPoint*>` with NULL entries | `[MapPoint?]` | likewise `[KeyFrame?]` |
| `Frame` (a value in Tracking) | `Frame` (class); C++ copies become `copy()` | `mpPrevFrame` is weak. Where Tracking reassigns `mLastFrame` and the C++ pointer would see the new member, set `mpPrevFrame` explicitly |
| `bool* pbStopFlag`, `&mbAbortBA`, `&mbStopGBA` | `BoolRef?` | – |
| output parameters (`T&`) | `inout` | – |
| `std::set<KeyFrame*>` / `map<KeyFrame*,T>` (also MapPoint*, Map*) | `RefSet` / `RefMap` | §4 |
| `std::set<K>` / `std::map<K,T>` with value keys | `SortedSet` / `SortedMap` | §4 |
| `std::list<T>` | `[T]` | §4 |
| `std::pair<int,int>` | `(Int, Int)` | – |
| `std::tuple<int,int>` (map point observations) | `(Int, Int)` | – |
| `LoopClosing::KeyFrameAndPose` | `RefMap<KeyFrame, g2o.Sim3>` | – |
| `ORB_SLAM3::Settings` | `ORB_SLAM3.Settings` | the only class in a namespace enum: scripts/orb_check has its own top-level `Settings` |
| `ORB_SLAM3::VertexSim3Expmap` / `g2o::VertexSim3Expmap` | `VertexSim3Expmap` / `g2o.VertexSim3Expmap` | – |
| static members (`Frame::fx`, `KeyFrame::nNextId` …) | `static var` | process-wide, as in the C++ |

Frame's 64×48 grid is one array of cells indexed `i * FRAME_GRID_ROWS + j`. KeyFrame keeps the
nested `mGrid[i][j]`.

---

## 4. Ordered containers and std::list

**Rule:** never iterate a Swift `Set` or `Dictionary` where the C++ iterates an ordered
container. Swift's hashed containers iterate in a different order in every process.

- `RefSet<T: IdKeyed>` and `RefMap<K: IdKeyed, V>` (OrderedContainers.swift) replace
  `std::set<T*>` and `std::map<T*, V>` for KeyFrame, MapPoint and Map.
  - They are sorted arrays with binary search, ordered by the element's `refKey`
    (protocol `IdKeyed`).
    - KeyFrame and MapPoint use `mnId`, which never changes.
    - Map uses `mnCreationId`, the id it got at construction, because `Map::ChangeId` (called in
      `LoopClosing::MergeLocal`) changes `mnId` while the map sits in `Atlas::mspMaps`.
    - A key must never change while its object is in a RefSet / RefMap.
  - `insert`, `remove`, `contains` and the subscript (`nil` erases) are provided.
  - `subscript(key, default:)` is `operator[]` for updates (`m[k, default: 0] += 1`). **Unlike
    `std::map::operator[]`, a plain read of a missing key does not insert it.** Where the C++ reads
    `m[k]` of a possibly missing key and later iterates, counts (`size()` / `count()`) or erases in
    `m`, insert explicitly: `if !m.contains(k) { m[k] = 0 }`. The same holds for `SortedMap`.
  - The `array` and `keys` / `values` views come in order.
- **Documented deviation:** the C++ orders these containers by pointer address, which changes
  from run to run and between platforms. Ordering by `mnId` makes the port deterministic. The
  order is almost always the creation order, which on Linux is mostly the address order as well.
  Results that depend on this order (map point descriptors chosen in a tie, the order of edges in
  a BA, which duplicate is kept in Fuse, the new reference keyframe that `MapPoint::EraseObservation`
  takes as `mObservations.begin()`: the smallest mnId in the port, the smallest address in the C++,
  which in a merge decides whose Sim3 corrects the point) can differ from a given C++ run. This is one of the
  reasons end-to-end comparisons use tolerances (§8).
- `SortedSet<E>` / `SortedMap<K, V>` replace `std::set` / `std::map` with value keys, for example
  `Map::msOptKFs`, the `map<long unsigned int, …>` and `map<int, …>` helpers in Tracking /
  LoopClosing / KeyFrameDatabase, and the `pair<int, KeyFrame*>` sorted vectors. Their order is
  exactly the C++ order.
- `DBoW2.BowVector` / `FeatureVector` are sorted arrays in std::map order. Walk two of them with
  two indices, using `lowerBound` where the C++ uses `lower_bound`.
- `std::list<T>` becomes `[T]`, with insertion order kept.
  - `push_back` → `append`; `push_front` → `insert(at: 0)`; `pop_front` → `removeFirst()`.
  - Erasing while iterating becomes an index loop: `var i = 0; while i < a.count { if … { a.remove(at: i) } else { i += 1 } }`.
  - `list::sort` is stable, so use a stable sort with the same comparator. An insertion sort, or
    `sorted` with the index as a tie-break, both work.
- `std::sort` is not stable, and libc++'s tie order is what the C++ produces. Where ties can
  occur and their order matters, use `libcxxSort` (ORBExtractor.swift), the generic port of libc++'s
  introsort. Examples are `vector<pair<float, KeyFrame*>>` by score and `vector<pair<int,int>>` by
  first. Use it with the same comparator (for pairs, `std::pair`'s lexicographic `<`; for
  pointers inside pairs, compare `mnId` — see the deviation above). Swift's `sort` is only
  acceptable where the keys are unique.
- `std::partial_sort` / `nth_element` (for example the median in ComputeSceneMedianDepth) must
  pick the same element. Port the libc++ algorithm, or sort a copy where only the selected value
  matters.

**libcxxSort.** ORBExtractor.swift (step 1) ported libc++'s `std::sort` (introsort with the
3/4/5-element sorting networks, insertion sort, partitioning and heap-sort fallback) for the
keypoint sort, where the tie order is visible in the output. It is now generic over the element
type and comparator, and is internal to the module:

```swift
func libcxxSort<T>(_ a: inout [T], _ less: (T, T) -> Bool)
func libcxxSort<T>(_ a: inout [T], _ first: Int, _ last: Int, _ less: (T, T) -> Bool)
```

These are the only changes ORBExtractor.swift received in the design step. orb_check still
reports ALL IDENTICAL.

---

## 5. Optimiser (g2o) API

A small g2o replacement lives in G2oCore.swift and G2oOptimizer.swift. The Optimizer code is
written almost line for line as in the C++:

```swift
let optimizer = g2o.SparseOptimizer()
let solver = g2o.OptimizationAlgorithmLevenberg(g2o.BlockSolver_6_3(g2o.LinearSolverEigen()))  // or g2o.BlockSolverX where the C++ uses BlockSolverX
solver.setUserLambdaInit(1e-5)                       // only where the C++ calls it
optimizer.setAlgorithm(solver)
optimizer.setForceStopFlag(pbStopFlag)               // BoolRef?
let vSE3 = g2o.VertexSE3Expmap(); vSE3.setEstimate(Converter.toSE3Quat(pKF.GetPose())); vSE3.setId(pKF.mnId); vSE3.setFixed(pKF.mnId == pMap.GetInitKFid()); optimizer.addVertex(vSE3)
let e = EdgeSE3ProjectXYZ(); e.setVertex(0, vPoint); e.setVertex(1, vSE3); e.setMeasurement(obs); e.setInformation(Matrix2d(diagonal: Vector2d(invSigma2, invSigma2)))
let rk = g2o.RobustKernelHuber(); e.setRobustKernel(rk); rk.setDelta(thHuber2D); e.pCamera = pKF.mpCamera; optimizer.addEdge(e)
optimizer.initializeOptimization(); optimizer.optimize(5)
(optimizer.vertex(id) as! g2o.VertexSE3Expmap).estimate()
```

### Behaviour the solver must reproduce

- **Graph.**
  - `addVertex` fails on a duplicate id.
  - `addEdge` appends the edge to its vertices' edge lists and gives it the next internal id.
  - `removeVertex` also removes the vertex's edges.
  - `edges()` comes in insertion order.
- **`initializeOptimization(level)`.**
  - An edge is active if `level() == level`, all its vertices are set, and not all of them are
    fixed.
  - A vertex is active if it has an active edge.
  - Active vertices are sorted by id and active edges by internal id.
  - Index mapping: non-marginalized vertices first, then the marginalized ones, each in id order.
    Fixed vertices get `_hessianIndex = -1`.
- **Errors.** `computeActiveErrors()` calls `computeError()` on every active edge.
  - `chi2() = eᵀ Ω e`.
  - `activeRobustChi2()` sums `rho[0]` of the robust kernel, or chi2 without one.
- **Robust weighting** (BaseEdge::robustInformation / constructQuadraticForm with a kernel):
  - Ω' = rho[1] · Ω.
  - The gradient is −rho[1] · Jᵀ Ω e.
  - The second-order rho term is commented out in this copy (`base_edge.h robustInformation`).
- **Huber** (`robustify(e2)`, delta δ):
  - `RobustKernelHuber` stores δ² as **Float**, like g2o's `float dsqr` (`setDelta` rounds it). The
    inlier test compares chi2 with the float-rounded δ² widened to double, and rho[0] uses it too.
  - if e2 ≤ dsqr: rho = (e2, 1, 0);
  - else: sqrte = √e2, rho = (2·sqrte·δ − dsqr, δ/sqrte, −0.5·δ/(sqrte·e2)).
- **Numeric Jacobian** (`linearizeOplus` of the Base*Edge templates), per non-fixed vertex and
  per update dimension:
  - push, add +δ, compute the error, pop;
  - push, add −δ, compute the error, pop;
  - J = (e⁺ − e⁻) · (1 / (2δ)), with δ = 1e-9 (`scalar = 1/(2δ)`; follow the template's
    arithmetic).
  - Fixed vertices are skipped.
  - The step is a local array that oplus may modify (VertexSim3Expmap zeroes `[6]`).
  - `_error` is restored to its value before the numeric differentiation at the end.
- **Levenberg-Marquardt** (`optimization_algorithm_levenberg.cpp` of the ORB-SLAM3 copy, as
  modified there; follow it exactly). One call `solve(iteration)` does:
  1. `computeActiveErrors()`; `currentChi = iniChi = activeRobustChi2()`; `buildSystem()`.
  2. If `iteration == 0`: λ = `_userLambdaInit` if it is > 0, else τ · max |H_jj| over the active
     vertices (τ = 1e-5); `ni = 2`; `_nBad = 0`.
  3. `do { … } while rho < 0 && qmax < maxTrialsAfterFailure (10) && !terminate()`, where the
     body is:
     - `push()` all active vertices;
     - `setLambda(λ)` adds λ to H's diagonal;
     - `ok = solve()`;
     - `update(x)` (oplus per vertex, which may modify x);
     - `restoreDiagonal()`; `computeActiveErrors()`;
     - `tempChi = activeRobustChi2()`, or DBL_MAX if `!ok`;
     - `rho = (currentChi − tempChi) / (Σ x_j (λ x_j + b_j) + 1e-3)`.
     - If `rho > 0` and tempChi is finite: `alpha = 1 − (2·rho − 1)³`;
       `λ *= max(1/3, min(alpha, 2/3))`; `ni = 2`; `currentChi = tempChi`; `discardTop()`.
     - Otherwise: `λ *= ni`; `ni *= 2`; `pop()`.
     - `qmax++`.
  4. If `qmax == maxTrials` or `rho == 0`: Terminate.
  5. Raul's stop rule: if `(iniChi − currentChi)·1e3 < iniChi` then `_nBad++`, else
     `_nBad = 0`. If `_nBad >= 3`: Terminate. Otherwise OK.

  computeScale reads x after oplus has modified it (VertexSim3Expmap sets `update[6] = 0`), which
  is why `oplusImpl` receives an `UnsafeMutablePointer<Double>` into the solver vector.
- **Gauss-Newton**: build, solve, oplus, with no λ.
- **BlockSolver.**
  - Use `g2o.BlockSolverX` exactly where the C++ uses `BlockSolverX`: it is a subclass that inverts
    the Hll blocks with Eigen's PartialPivLU-based dynamic-size inverse, as the C++ BlockSolverX
    does. `BlockSolver_6_3` / `BlockSolver_7_3` remain typealiases of `BlockSolver` (fixed 3×3
    cofactor inverse, `compute_inverse_size3_helper`). The two inverses differ in the last bits.
  - Builds H and b from the active edges, Hessian blocks indexed by `_hessianIndex`.
  - With marginalized vertices (the landmarks of a BA), forms the Schur complement
    `Hpp − Hpl Hll⁻¹ Hlp` with the 3×3 block inverses, solves for the poses, then back-substitutes
    the landmarks.
  - Without marginalized vertices it solves H directly.
- **Linear solvers.**
  - `LinearSolverDense` is Eigen's LDLT (pivoted). It fails if the factorisation is not positive
    (`isPositive()` false).
  - `LinearSolverEigen` is Eigen::SimplicialLDLT (upper triangle, AMD ordering, no block
    ordering: `_blockOrdering` is false in this copy). It fails only on a zero pivot. The port is
    `g2o.EigenSimplicialLDLT`, operation for operation (bit-identical, deterministic).
- **`optimize(n)`.**
  - Returns -1 if no vertex is active (initializeOptimization was not called, or nothing to do).
  - Otherwise runs `for i in 0..<n while !terminate() && ok`, with `ok = (solve(i) == OK)`.
  - Returns the number of iterations done, or 0 if the last result was Fail.
  - Errors are left as the last `solve` computed them. Callers that read `chi2()` afterwards call
    `computeActiveErrors()` themselves, as the C++ does.
- **Robust weighting, exact form.**
  - Binary and multi edges: H += Jᵀ (rho[1]·Ω) J, b −= Jᵀ (rho[1]·Ω e).
  - Unary edges: H += Jᵀ (rho[1]·Ω) J, b −= rho[1] · Jᵀ Ω e.
  - rho comes from `robustify(chi2())`.

**As implemented (layer 0, revised in the layer-2 integration).** H and b live in a block-CCS
structure built once per `optimize()` (`BlockSolver.buildStructure`); `LinearSolver.solve` takes
that structure and raw pointers.

- `LinearSolverEigen` builds g2o's scalar upper-triangle matrix (setFromTriplets order, explicit
  zeros of allocated blocks kept) and runs `EigenSimplicialLDLT`: `minimum_degree_ordering` (Amd.h),
  `permute_symm_to_symm` (unsorted columns, as Eigen), the elimination tree, the up-looking
  factorisation and the two sparse triangular solves. Measured contraction: `y -= Lx * yi` and both
  triangular-solve updates are fused, `d -= real(l_ki * conj(yi))` is not. Checked on 600 random
  block systems (1 to 220 blocks of size 3/6/7/9/15) against g2o's LinearSolverEigen: permutation,
  D and x bit-identical. (Layer 0 used a dense LDLT up to 160 rows and Accelerate's sparse LDLT
  above; the Accelerate path was multithreaded and gave different results from run to run.)
- The Schur complement's block pattern is g2o's: Hpp's blocks plus, for every marginalized vertex,
  the pairs of non-fixed vertices on any of its edges, inactive ones (outliers at level 1)
  included. The AMD ordering depends on this pattern, zero blocks included.
- BaseUnaryEdge / BaseBinaryEdge::constructQuadraticForm follow Eigen's evaluation order (§6).
  BaseMultiEdge (dynamic-size Jacobians) and the products inside `BlockSolver::solve` (Dinv·db,
  Bi·Dinv, Bi·db, BDinv·Bjᵀ, the back-substitution) still sum in k order without FMA: they are the
  remaining non-bit-exact parts of the solver.

Edges between two marginalized vertices are not supported (ORB-SLAM3 never creates them). After a
failed linear solve the stale x is still applied by `update`, as in g2o, and undone by `pop`.

The vertex and edge types (G2oStandardTypes.swift, OptimizableTypes.swift, G2oTypes.swift) derive
from `g2o.BaseVertex<Estimate>` / `g2o.Edge`. They override `oplusImpl`, `computeError` and, where
the C++ has an analytic one, `linearizeOplus`. They write `_error[i]` and `_jacobianOplus[k][r, c]`
(or `_jacobianOplusXi` / `_jacobianOplusXj`) in place.

---

## 6. Conventions

- **Language:** Swift 5 language mode (`-swift-version 5`).
  - Imports: Foundation, simd and Accelerate only.
  - `import ORBSLAM3` only in files that call `orbcv_*` (only ORBExtractor.swift so far).
  - The runner also imports ImageIO and CoreGraphics to read PNGs.
- **Header:** every Swift file starts with a header in the ORBPattern.swift style:
  1. the file name;
  2. `phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)`;
  3. what it translates (C++ files and functions);
  4. what was changed and why;
  5. the GPLv3 + ORB-SLAM3 copyright paragraph;
  6. a DBoW2 (Dorian Galvez-Lopez, BSD), g2o (Kuemmerle et al., BSD), Sophus (MIT) or OpenCV
     (Apache 2) line where such code is translated.
- **Names:** keep C++ names: classes, members (`mvpMapPoints`, `mnId`), functions (`TrackLocalMap`)
  and local variables. Every Swift function's doc comment names the C++ function it translates.
  Overloads stay overloads. Parameters are unlabeled (`_`) except where Swift needs a label.
- **Skeleton:** bodies not yet ported are `fatalError("TODO port <C++ function>")`. A unit is done
  when none of its files contains `TODO port`.
- **Determinism:** §4. No `Set` / `Dictionary` iteration, no `Date`, no randomness other than
  DUtils.Random. DUtils.Random's state is process-wide, as in the C++.
- **Exactness:**
  - Float vs double exactly as in the C++, including Eigen's evaluation order in products and sums
    where it is cheap to follow. Bit-exactness is required only where a unit's verify plan says so.
  - **Measured rules (layer 0, Eigen 3.4.0, clang -O3 arm64, checked bit for bit by the oracles):**
    - clang contracts within one C++ expression (`-ffp-contract=on`): `a*b + c` becomes
      `fma(a, b, c)`, and `a*b + c*d` becomes `fma(a, b, c*d)` (the left product is fused);
      `x*x + y*y + z*z` is `fma(z, z, fma(x, x, y*y))`; `a*b + c*d - e*f` is
      `fma(-e, f, fma(a, b, c*d))`. Write these with `addingProduct`. Separate statements and
      separately inlined functions are not fused. This holds for ORB-SLAM3, Sophus, g2o and OpenCV
      scalar code, and for the explicit scalar code inside Eigen (cofactors of the 3×3 / 4×4
      inverse, cross product, the Jacobi rotations of JacobiSVD), but not for Eigen's functors.
    - 3×3 × 3×3 and 3×3 × 3-vector (`A * B`, no transpose on the left; float and double): rows 0
      and 1 are 2-wide packets, `(a0*b0).addingProduct(a1, b1).addingProduct(a2, b2)`; row 2 is
      `p0 + (p1 + p2)` without FMA. Use `lieMatMul` (Sophus.swift, internal; ImuTypes.swift and
      GeometricCamera.swift have private copies of the same rule). A plain left-to-right sum
      (the design's first assumption) is wrong in the last bit.
    - `A.transpose() * B` (3×3): the plain sum `(p0 + p1) + p2`, no FMA (`imuMul3TN` in
      ImuTypes.swift).
    - `c * (A * B)` is evaluated as `(c * A) * B`; `A * B * C` is `(A * B) * C`.
    - Dynamic products (MatrixXd/Xf) follow Eigen's GEMM; the `DMatrix *` operator reproduces it
      (DenseMatrix.swift). A **fixed-size** product matches `DMatrix *` only where Eigen's
      `product_type_selector` picks GEMM. Measured bit-identical: 9×9·9×9, 15×15·15×15, 2×9·9×9,
      9×2·2×9, 9×9·9×2, 24×9·9×24, 9×24·24×9, 3×9·9×9, 9×3·3×9, 6×6·6×6, 9×6·6×9, 9×9·9×6. Where
      Eigen picks the coefficient-based (lazy, unrolled) kernel, e.g. Matrix<9,6>·Matrix<6,6>
      (`<Large,Small,Small>`), each element is Eigen's tree-shaped unrolled sum and `DMatrix *`
      differs (up to 64 ulp in double). Affected: IMU B·Nga·Bᵀ (ImuTypes has its own kernel) and
      the G2oTypes `GetHessian*` products Jᵀ·Info·J. For any other fixed shape, check it with an
      oracle and write a dedicated kernel where it is coefficient based. For the in-place assignment
      `C.block<9,9>(0,0) = A*C*Aᵀ + B*N*Bᵀ` Eigen runs the kernel on the transposed problem
      (`imuGemmTransposed`, ImuTypes.swift).
    - `Matrix3d::lu()` is PartialPivLU (`g2o.partialPivLUSolve3`).
    - g2o's fixed-size quadratic form (BaseUnaryEdge / BaseBinaryEdge::constructQuadraticForm,
      Jacobians J: D×N stored column-major; measured for D = 2/3/6/7, N = 3/4/6/7, diagonal and
      full Ω, robust and not, by `scripts/oss_check/optimizer-visual/probe_offdiag.cpp`):
      `Jᵀ·Ω` and `Jᵀ·vector` (Jᵀ row-major) give every coefficient as Eigen's vectorised redux sum
      of the products (2-wide packets combined as a tree, lane0 + lane1, then the odd remainder;
      for D = 2 `p0 + p1`, D = 3 `(p0 + p1) + p2`); a column-major temporary times a matrix
      (`AtO·A`, `AtO·B`, `(BᵀW)·A`, `(−Ω)·e`, `AtO·e`) is a fused chain `s = t0·y0; s = fma(tk, yk, s)`
      for the output rows in 2-wide packets and the scalar redux tree for the last row when the row
      count is odd; `Bᵀ·AtOᵀ` (the non-robust transposed off-diagonal block) is the redux tree for
      every coefficient. G2oOptimizer.swift: `eigenXtM`, `eigenLazyMul`, `eigenTreeMul`.
    - Sophus: `SO3(Matrix3)` does not normalise; `SO3(Quaternion)` always normalises
      (`coeffs() /= norm()`), so the group product, `inverse` and `cast` re-normalise.
      `RxSO3(Quaternion)` keeps the quaternion as is.
    - Where bit-exactness of an SVD matters, Eigen's two-sided Jacobi SVD is ported:
      IMU::NormalizeRotation (`imuJacobiSVD3f`, Matrix3f), GeometricTools::Triangulate
      (`jacobiSVD4fV`, Matrix4f, ComputeFullV) and MLPnP's nullspaces
      (`jacobiSVDHouseholderQRFullV`, 1×n with HouseholderQRPreconditioner); layer 1 added
      `eigenJacobiSVD` (TwoViewReconstruction.swift: `JacobiSVD<MatrixX…>` with the
      ColPivHouseholderQR preconditioner, Float / Double, also `JacobiSVD<Matrix3f>`; used by
      TwoViewReconstruction and MLPnPsolver), `mlpSelfAdjointEigenSolver3d` (MLPnPsolver.swift,
      `SelfAdjointEigenSolver<Matrix3d>`) and `sim3EigenSolver4f` (Sim3Solver.swift,
      `EigenSolver<Matrix4f>`); elsewhere LAPACK is used (§3).
    - Eigen 3.4 `Matrix3::determinant()` (determinant_impl<3>) expands along row 0:
      `(h(0,1,2) - h(1,0,2)) + h(2,0,1)` with `h(a,b,c) = m(0,a) * (m(1,b)*m(2,c) - m(1,c)*m(2,b))`;
      only the 2×2 minor is contracted, `fma(m(1,b), m(2,c), -(m(1,c)*m(2,b)))`; the outer sum and
      product are not (TwoViewReconstruction.swift `twvDeterminant`, checked on 40000 matrices).
    - In a Jacobi rotation of `JacobiSVD<MatrixX…>` (dynamic rows and columns) **every** rotated
      element, the 16-byte aligned middle part that Jacobi.h hands to its packet path included,
      comes out of the compiled library as `x = fma(c, x, s*y)`, `y = fma(-s, x, c*y)`; the
      unfused packet arithmetic (pmul / padd / psub) differs for every n ≥ 4, so the alignment
      split need not be reproduced (`eigenRotScalar`, TwoViewReconstruction.swift).
    - Eigen 3.4 `apply_rotation_in_the_plane` on fixed 3×3 / 4×4 float rows and columns
      (applyOnTheLeft / applyOnTheRight inside JacobiSVD) takes the **scalar** path, contracted:
      `x = fma(c, x, s*y)`, `y = fma(-s, x, c*y)`, with the early return when `c == 1 && s == 0`
      (without it, fma(1, -0, 0·y) gives +0, and inf / NaN in y poisons x). The unfused Packet4f
      formula is not used. applyOnTheRight(p, q, j) applies `j.transpose()`.
    - Float decompositions inside Eigen itself (JacobiSVD<Matrix…f>, EigenSolver<Matrix4f>) err
      by up to 2.2e-6 × the largest value against the exact result. A LAPACK replacement is
      therefore only within ~1e-6 of the exact values, not necessarily within 1e-6 of Eigen's:
      compare Swift-vs-Eigen float decompositions with a tolerance of a few 1e-6 relative.
    - An oracle that should reproduce the port's own non-fused arithmetic (g2o's numeric
      Jacobian in a test problem) is built with `-ffp-contract=off`.
  - `sqrt`, `exp`, `log`, `sin`, `cos`, `atan2` call the same libm on macOS for Swift and C++.
    Write `sqrtf` → `sqrt` on Float (same instruction), and keep `cosf` vs `cos` as in the C++
    (Float vs Double overloads).
  - float→int conversion truncates (`cppInt`: NaN → 0, saturated to the int range); `cvRound` is
    `(int)lrint` (`cvRoundToInt`: half to even, NaN → 0, saturated to 64 bits, then truncated to
    int, so it wraps outside the int range, as the C++).
  - Use `&+` where the C++ relies on wrapping.
- **Memory:** strong references everywhere, except `weak` for owner back-pointers (Tracking /
  LocalMapping → System, Frame.mpPrevFrame). `System.Release()` breaks the cycles.

---

## 7. Units

Each unit owns its files; no two units share a file. Layers: a unit uses only units of its own or
lower layers. Layer-0 units are independent of each other except math, which all use, and lie,
which solver and camera-imu use.

| Layer | Unit | Files |
|---|---|---|
| 0 | math | EigenTypes.swift, DenseMatrix.swift, OrderedContainers.swift (done), CppSupport.swift (done) |
| 0 | lie | Sophus.swift, G2oSE3QuatSim3.swift, Converter.swift, GeometricTools.swift |
| 0 | solver | G2oCore.swift, G2oOptimizer.swift |
| 0 | camera-imu | GeometricCamera.swift, ImuTypes.swift, Settings.swift |
| 0 | dbow2 | DBoW2.swift, ORBVocabulary.swift, DUtilsRandom.swift |
| 1 | frame | Frame.swift |
| 1 | keyframe | KeyFrame.swift, KeyFrameDatabase.swift |
| 1 | map | MapPoint.swift, Map.swift, Atlas.swift |
| 1 | orbmatcher | ORBmatcher.swift |
| 1 | geometry-solvers | TwoViewReconstruction.swift, MLPnPsolver.swift, Sim3Solver.swift |
| 1 | g2o-types | G2oTypes.swift, OptimizableTypes.swift, G2oStandardTypes.swift |
| 2 | optimizer-visual | Optimizer.swift (GlobalBundleAdjustemnt, BundleAdjustment, PoseOptimization, both LocalBundleAdjustment, OptimizeSim3) |
| 2 | optimizer-inertial | OptimizerInertial.swift (FullInertialBA, LocalInertialBA, MergeInertialBA, Marginalize, 3× InertialOptimization, PoseInertialOptimizationLastKeyFrame / LastFrame) |
| 2 | optimizer-graph | OptimizerGraph.swift (2× OptimizeEssentialGraph, OptimizeEssentialGraph4DoF) |
| 3 | tracking | Tracking.swift |
| 3 | local-mapping | LocalMapping.swift |
| 3 | loop-closing | LoopClosing.swift |
| 3 | system | System.swift, scripts/oss_run/main.swift, scripts/oss_run/build.sh |

Step 1 files (ORBExtractor.swift, ORBMapPoint.swift, ORBPattern.swift) are finished and owned by
no unit. ORBExtractor.swift may only be touched to share the sort.

---

## 8. Verification

**Oracles.** `scripts/oss_oracle/build_oracle.sh <oracle.cpp> <out>` builds a C++ program against
the C++ ORB-SLAM3 static library `$ORBSLAM3_UPSTREAM_WORK/build/macos/liborbslam3.a`, with the same Eigen 3.4.0,
Sophus and OpenCV. `scripts/oss_oracle/probe.cpp` is an example. Oracles print values with `%.9g`
(float) / `%.17g` (double), or write binary dumps. A Swift check program next to the oracle (in
scratch, compiling OrbSlamSwift/*.swift plus its main.swift, like scripts/orb_check) reads the
same inputs and compares.

**Unit checks (layers 0 to 2).** Each takes the OrbSlamSwift folder, so it can check a sandbox copy or
the real folder, and builds its oracle + Swift check (never the libraries):

| Unit | Command | Pass |
|---|---|---|
| math | `scripts/oss_check/math/build.sh <OrbSlamSwift> <out> --run` | `MATH CHECK PASSED` |
| lie | `scripts/oss_check/lie/build.sh <OrbSlamSwift> <out> run` | exit 0, every value bit-identical |
| solver | `scripts/oss_check/solver/build.sh <OrbSlamSwift> <out>` (builds and runs) | exit 0, every problem passes |
| camera-imu | `scripts/oss_check/camera-imu/build.sh <OrbSlamSwift> <out>`, then `run.sh <out>` | `ALL CHECKS IDENTICAL` |
| dbow2 | `scripts/oss_check/dbow2/build.sh <OrbSlamSwift> <out>`, then `<out>/dbow2_check` | exit 0, all identical |
| frame | `scripts/oss_check/frame/build.sh <OrbSlamSwift> <out> run` (FRAMES=<frames.txt>), or `<out>/frame_check --frames <frames.txt>` | `FRAME CHECK PASSED`, exit 0 |
| frame (stereo, RGB-D, two cameras: E1-E5) | `scripts/oss_check/frame/build.sh <OrbSlamSwift> <out> stereo [framesPerSequence]` (100 at the layer-1 verification); the options with `OSS_OPTIONS=threads,registerTimes <out>/frame_stereo_check <out>/work` | `FRAME STEREO CHECK PASSED`, exit 0 |
| keyframe | `scripts/oss_check/keyframe/build.sh <OrbSlamSwift> <out> --run` | `KEYFRAME CHECK PASSED`, exit 0 |
| map | `scripts/oss_check/map/build.sh <OrbSlamSwift> <out> --run [--frames <frames.txt>]` | `MAP CHECK PASSED` and `ADDRESS ORDER == ID ORDER: yes`, exit 0 |
| orbmatcher | `scripts/oss_check/orbmatcher/build.sh <OrbSlamSwift> <out> run` | `ORBMATCHER CHECK: ALL IDENTICAL`, exit 0 |
| geometry-solvers | `scripts/oss_check/geometry-solvers/build.sh <OrbSlamSwift> <out> run [frames.txt]` | `GEOMETRY-SOLVERS CHECK PASSED`, exit 0 |
| g2o-types | `scripts/oss_check/g2o-types/build.sh <OrbSlamSwift> <out> run [n_edges [n_ba]]` (or build, then `run.sh <out>`); Swift built `-O -wmo` | `G2O-TYPES CHECK PASSED`, exit 0 (free mode and 8 recordings, stereo_random, stereo_real on EuRoC MH_01 / V1_01 and TUM-VI room1, camf_real, invdepth) |
| solver (LDLT) | `scripts/oss_check/solver/ldlt/build.sh <OrbSlamSwift> <out> [cases]` | `LDLT CHECK PASSED`, exit 0 (300 random block systems, 600 solves: permutation, D and x bit-identical) |
| optimizer-visual | `scripts/oss_check/optimizer-visual/build.sh <OrbSlamSwift> <out> run [<recording> [<nframes>]]` | `OPTIMIZER-VISUAL CHECK PASSED`, exit 0 (default recording iphone-lego1; also iphone-pots1, advio-15) |
| optimizer-inertial | `scripts/oss_check/optimizer-inertial/build.sh <OrbSlamSwift> <out> run [<recording folder>]` | `OPTIMIZER-INERTIAL CHECK PASSED`, exit 0 (default code/runs/iphone-lego1) |
| optimizer-graph | `scripts/oss_check/optimizer-graph/build.sh <OrbSlamSwift> <out> --run [recordings...]` | `OPTIMIZER-GRAPH CHECK PASSED`, exit 0 |

**Unit checks (layers 3 and 4) and the system check.** Same conventions; these run whole recordings:

| Unit | Command | Pass |
|---|---|---|
| tracking | `scripts/oss_check/tracking/build.sh <OrbSlamSwift> <out> --run [--rec <rec>]... [--mode mono\|imu\|mono+\|imu+\|all]` | `TRACKING CHECK PASSED`, exit 0: every dump line of every recording `IDENTICAL` (imu+ included: since the layer-3 integration the inertial information matrices and the multi-edge assembly are Eigen's, bit for bit) |
| local-mapping (replay) | `scripts/oss_check/local-mapping/build.sh <OrbSlamSwift> <out> run [<rec>...]` | exit 0, every pass bit-identical |
| local-mapping (end to end) | `scripts/oss_check/local-mapping/e2e.sh <OrbSlamSwift> <out> [cpp\|cppi\|cppseq\|swift\|compare\|all] [<rec>...]` | `LOCAL-MAPPING E2E CHECK PASSED` (keyframes, maps, IMU initialisation times, ATE against the C++ spread, Swift determinism; see section 2) |
| loop-closing | `scripts/oss_check/loop-closing/build.sh <OrbSlamSwift> <out> --run [spec...]` | exit 0, see its header |
| system | `scripts/oss_check/system/build.sh <OrbSlamSwift> <out> run` (about 25 minutes) | `SYSTEM CHECK PASSED`, exit 0 |

optimizer-inertial: the C++ run that makes the dumps is threaded, so every run tests other maps.
On some of them FullInertialBA (fiba_gba / fiba_viba*, 7 or 100 Levenberg iterations on the whole
map) is so ill-conditioned that the C++ itself moves by more than the 1e-4 tolerance when one input
moves by one ulp (its ".sens" lines; seen up to 0.23 relative on 2026-12-04); the port, whose Schur
complement products are not bit-exact, then fails those cases too. Judge a failing fiba case by its
1-ulp line. A failure where that line is small needs a closer look (one perturbed value need not
excite the sensitive direction): fiba_viba1_b of one run (2026-12-04) differed by 0.1 with a 1-ulp
line of 4e-8, identically before and after the layer-3 integration; open.

The C++ reference runs of e2e.sh and of the system check (paced `mono_inertial`) depend on timing:
make them on an otherwise idle machine (no builds or other checks in parallel), or the busier C++
mapper inserts fewer keyframes and the spread widens. The Swift runs are deterministic and do not
depend on the load.

The frame check also exercises, bit for bit on real keypoints, MapPoint(Pos, Map*, Frame*, idxF),
SetNormalVector, SetWorldPos, Get{Max,Min}DistanceInvariance and PredictScale(dist, Frame*)
(map unit), and Pinhole.project and cvUndistortPoints with 4- and 5-coefficient distortion
(camera-imu unit).

The oss_check tools compare bit patterns; two NaNs count as equal whatever their sign or payload
(that depends on the compiler's operand order for commutative instructions).

**Exactness classes:**

- **bit-exact:** pure scalar code with the same operation order: conversions, Sophus/g2o value
  types, IMU preintegration, DBoW2, the random generator, the matcher, Frame/KeyFrame geometry,
  and the geometry solvers (TwoViewReconstruction, MLPnPsolver, Sim3Solver, with their Eigen
  decomposition ports, §3).
- **≤ a few ulp / relative 1e-6 (float) or 1e-12 (double):** where LAPACK still replaces an Eigen
  decomposition (DenseMatrix's dynamic SVD / eigen / inverse, §3; the bit-exact ports are listed
  there), the Schur complement products of the optimiser, and the optimiser on fixed problems.
- **statistical:** end to end, because the threaded C++ is not deterministic itself (§2) and
  container order differs (§4).

**Inputs:**

- the 16 frames of `scripts/oss_check/reference/frames.txt` (paths relative to the folder that holds
  `app/` and `code/`);
- the recordings `code/runs/<rec>/euroc` with their `orbslam3.yaml`: advio-15, iphone-lego1/2/3,
  iphone-pots1/2, 9559250e9a, 76f5cdbb01 (all with zero distortion);
- the vocabulary `vocabulary/ORBvoc.bin` (scripts/make_vocabulary).

**End to end.** Build with `scripts/oss_run/build.sh <out> [<OrbSlamSwift folder>]` (without the
second argument the app's own StrayScanner/OrbSlamSwift; with it a sandbox copy), then run:

```
oss_run vocabulary/ORBvoc.bin <rec>/orbslam3.yaml <rec>/euroc <name> [mono]
```

It writes `f_<name>.txt`, `kf_<name>.txt` and `<name>_stats.json`. The C++ reference:

```
$ORBSLAM3_UPSTREAM_WORK/build/macos/mono_inertial <voc> <yaml> <euroc> <name> [mono]
```

Compare:

- maps, keyframes, located frames;
- ATE of f_ / kf_ after Sim(3) (mono) or SE(3) (inertial) alignment between the two runs, and
  against ground truth where it exists;
- run time.

Pass criteria: same order of magnitude of keyframes and maps, located fraction within a few
percent, and ATE comparable to the spread of repeated C++ runs. Run the C++ several times to
measure that spread.

---

## 9. Build recipes

Type-check the folder (pure Swift; from the repository root):

```
swiftc -typecheck -swift-version 5 -framework Accelerate StrayScanner/OrbSlamSwift/*.swift \
  scripts/plainport_shims/OrbSlamOptionsApply.swift \
  scripts/oss_run/main.swift scripts/oss_run/DatasetReaders.swift scripts/oss_run/DatasetRun.swift
```

Build the tools:

```
scripts/make_vocabulary/build.sh   # vocabulary/ORBvoc.bin, once
scripts/orb_check/build.sh <out>   # step 1 check, must stay ALL IDENTICAL (needs the C++ build's xcframework)
scripts/oss_run/build.sh <out>     # end-to-end runner (-O -wmo)
```

General form of a check build: `swiftc -O -framework Accelerate OrbSlamSwift/*.swift main.swift -o out`
(through `scripts/oss_check/portswiftc.sh`, PORTLIB.md). Only orb_check, orbcv_check and
oss_check/orbcv-extractor, whose C++ side is reached through the C module ORBSLAM3, and an older
snapshot of the port that still imports that module add
`-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++` with
`SLICE=$ORBSLAM3_UPSTREAM_WORK/dist/ORBSLAM3.xcframework/macos-arm64`.

Paths contain spaces: always quote them. Read frames.txt with `while IFS= read -r l`.

---

# Part "Extensions" (design of 4 Dec 2026)

This part extends sections 1-9 to the feature items of README.md: E1-E12, E13a, E17, E19. Not part of
the port itself: E13b (viewer features in the app), E18 (ROS 2 bridge), E20 (the app runs the port),
E21 (depth PNG). Everything in sections 2-6 still holds (sequential threads, type mappings, ordered
containers, g2o API, conventions); where a rule changes, it is said here. Contents: X1 scope per item ·
X2 the files written outside the folder first · X3 sensor modes and the second camera · X4 the options
struct · X5 threads mode (E9) · X6 atlas files (E6, E8) · X7 localisation only (E7) · X8 timing (E10) ·
X9 savers and runner modes (E12) · X10 viewer data (E13a) · X11 (not in the port) · X12 debug printers
(E17) · X13 units · X14 verification · X15 build recipes.

The port is the plain 1:1 port of upstream ORB-SLAM3 4452a3c: it has no options that change results,
and it differs from the C++ only where README.md lists it ("Deviations", "Guards").

## X1. Scope per item

| Item | C++ (src/ unless said) | In | Out, and why |
|---|---|---|---|
| E1 Stereo (pinhole, rectified) | Frame.cc stereo constructor, ComputeStereoMatches, UnprojectStereo; Tracking.cc GrabImageStereo, StereoInitialization, the stereo branches of Track / UpdateLastFrame / NeedNewKeyFrame / CreateNewKeyFrame; KeyFrame.cc UnprojectStereo; MapPoint.cc; ORBmatcher.cc right-coordinate checks (mvuRight, `bRight`); OptimizableTypes EdgeStereoSE3ProjectXYZ(OnlyPose); Optimizer.cc stereo edges in PoseOptimization, LocalBundleAdjustment, GlobalBundleAdjustemnt (BundleAdjustment), OptimizeSim3 / essential graph (bFixScale = true); LocalMapping.cc CreateNewMapPoints stereo triangulation and KeyFrameCulling thObs; LoopClosing.cc mbFixScale; System.cc TrackStereo | everything the STEREO sensor runs | nothing |
| E2 Stereo-inertial | the same with IMU_STEREO: G2oTypes EdgeStereo / EdgeStereoOnlyPose, ImuCamPose with a second camera (Rcb/tcb, Rbc/tbc of camera 2), OptimizerInertial stereo edges, LocalMapping InitializeIMU for stereo (no scale), Tracking IMU_STEREO branches | all | nothing |
| E3 RGB-D | Frame.cc RGB-D constructor, ComputeStereoFromRGBD; Tracking.cc GrabImageRGBD (depth convertTo), RGB-D branches (same as stereo); System.cc TrackRGBD | all | nothing |
| E4 RGB-D-inertial | IMU_RGBD branches (same as E2 with depth) | all | our recordings have no depth files (data/raw/*/depth are empty): checked on a synthetic sequence (X14) |
| E5 Fisheye, two cameras | CameraModels/KannalaBrandt8.cc (moved in), Frame.cc fisheye-stereo constructor (Nleft/Nright, mvKeysRight, mGridRight, ComputeStereoFishEyeMatches, isInFrustumChecks, UnprojectStereoFishEye, mTlr/mTrl), KeyFrame right-camera functions (GetRightPose ...), MapPoint observations with a right index, ORBmatcher's `bRight` paths (SearchByProjection, SearchForTriangulation, Fuse), the `...ToBody` edges (EdgeSE3ProjectXYZToBody, EdgeSE3ProjectXYZOnlyPoseToBody), LocalMapping CreateNewMapPoints for two cameras, Settings readCamera2 | all | the KannalaBrandt8 monocular path is in too (TUM-VI mono) |
| E6 Atlas files | System.cc SaveAtlas, LoadAtlas, CalculateCheckSum (upstream, not the stubs of the C++ build); PreSave/PostLoad of Atlas, Map, KeyFrame, MapPoint, KeyFrameDatabase; the serialize() member lists of Atlas.h, Map.h, KeyFrame.h, MapPoint.h, GeometricCamera.h, Pinhole.h, KannalaBrandt8.h, ImuTypes.h; the load at construction and the save at Shutdown | all, in our own file format (X6) | Boost's archive format: not reproducible here and not needed |
| E7 Localisation only | Tracking.cc mbOnlyTracking branches of Track, TrackWithMotionModel (mbVO), UpdateLastFrame, NeedNewKeyFrame; System.cc Activate/DeactivateLocalizationMode and the mode check in Track*; LocalMapping RequestStop / Stop / isStopped / Release | all | step-by-step mode (mbStep, the viewer's) |
| E8 Several sessions | E6 load + CreateNewMap, LoopClosing merge with a map of an earlier session (already ported as map merging), Atlas map bookkeeping, Tracking::NewDataset | all | nothing |
| E9 Threads as a mode | LocalMapping::Run, LoopClosing::Run, RunGlobalBundleAdjustment thread, every unique_lock, the stop / reset / finish handshakes, System's threads and Shutdown | all, as OrbSlamOptions.threads (X5) | the Viewer thread |
| E10 Timing | every REGISTER_TIMES block (Frame, Tracking, LocalMapping, LoopClosing, System Insert*Time), Tracking.cc calcAverage / calcDeviation / PrintTimeStats / TrackStats2File / LocalMapStats2File | all, as OrbSlamOptions.registerTimes, read through System.GetTimingStats | nothing |
| E11 Settings | Settings.cc readCamera2, readImageInfo (resize), readRGBD, readViewer, precomputeRectificationMaps, the resize in System::Track* | all (SettingsStereo.swift, CVStereoRectify.swift moved in) | old-format parsers (ParseCamParamFile ...) stay out |
| E12 Savers, dataset readers | System.cc SaveTrajectoryTUM, SaveKeyFrameTrajectoryTUM, SaveTrajectoryKITTI, SaveTrajectoryEuRoC(file, map), SaveKeyFrameTrajectoryEuRoC(file, map), SaveDebugData; Examples/*: the EuRoC, TUM-VI, TUM RGB-D and KITTI readers (LoadImages, LoadIMU, associations, CLAHE for TUM-VI) | all; readers in scripts/oss_run (not in the app) | nothing |
| E13a Viewer data | FrameDrawer::Update (Tracking.cc calls it after each frame), MapDrawer (upstream MapDrawer.cc): DrawMapPoints, DrawKeyFrames (colours, covisibility >= 100, spanning tree, loops, inertial chain, other maps), DrawCurrentCamera, SetCurrentCameraPose | the data, as value snapshots | the drawing (OpenCV / pangolin): E13b |
| E17 Debug printers | MapPoint::PrintObservations, Map::PrintEssentialGraph / CheckEssentialGraph, KeyFrame / Frame PrintPointDistribution | MapPoint::PrintObservations and the PrintPointDistribution functions (DebugPrinters.swift); the Map printers have no upstream body and are not ported | Map::printReprojectionError (draws images with OpenCV) |
| E19 OpenCV in Swift | the four OpenCV functions ORBextractor calls (the phonevio C API wrapped them as orbcv_*): FAST, resize, GaussianBlur, fastAtan2 | OrbCV.swift moved in; ORBExtractor calls orbcvSwift_*; no `import ORBSLAM3` and no orbcv_* in the port | nothing |

## X2. The files written outside the folder first

OrbCV.swift, KannalaBrandt8.swift, FrameStereo.swift, G2oStereoTypes.swift (since merged into the g2o type
files), SettingsStereo.swift and CVStereoRectify.swift were first written outside OrbSlamSwift and moved in
on 4 Dec 2026. Their check tools (scripts/orbcv_check, kb8_check, stereo_check, stereo_edges_check,
settings_stereo_check) add a file only if the OrbSlamSwift folder they get does not already have it, so
they run against the app's folder, a snapshot, or an older snapshot.

What the skeleton wired (cross-unit signatures, so that units can work in parallel):

- **OrbCV (E19)**: ORBExtractor calls orbcvSwift_fast / orbcvSwift_fast_atan2 directly and the blur
  and resize through `orbExtractorBlur7` / `orbExtractorResize` (orbcvSwift_*). scripts/oss_run/build.sh links the xcframework only
  for folders that still `import ORBSLAM3` (older snapshots).
- **Frame**: new members mpORBextractorRight, mvKeysRight, mDescriptorsRight, mpCamera2, mTlr, mTrl,
  mRlr, mtlr, mvLeftToRightMatch, mvRightToLeftMatch, mvStereo3Dpoints, mGridRight (flat, like
  mGrid), mpMutexImu, mmProjectPoints, mmMatchedInImage, mTimeORB_Ext, mTimeStereoMatch, copied by
  copy() as the C++ copy constructor does. New initialisers (bodies TODO): stereo pinhole
  `init(imLeft, imRight, t, extL, extR, voc, K, distCoef, bf, thDepth, pCamera, pPrevF, ImuCalib)`,
  RGB-D `init(imGray, imDepth: FloatImage, t, ext, voc, K, distCoef, bf, thDepth, pCamera, pPrevF,
  ImuCalib)`, two-camera `init(..., pCamera, pCamera2, Tlr, pPrevF, ImuCalib)`; GetRelativePoseTrl /
  Tlr / Tlr_rotation / Tlr_translation; ComputeStereoMatches, ComputeStereoFromRGBD,
  ComputeStereoFishEyeMatches, isInFrustumChecks, UnprojectStereoFishEye. The frame unit implements
  them with FrameStereo.swift's functions (frameComputeStereoMatches with mb = mbf / K(0,0) passed
  explicitly, frameComputeStereoFromRGBD, frameComputeStereoFishEyeMatches, frameAssignFeaturesToGrid,
  frameGetFeaturesInArea, frameIsInFrustumChecks) and replaces AssignFeaturesToGrid /
  GetFeaturesInArea / the Nleft branch of isInFrustum by them.
- **KeyFrame**: NLeft / NRight now come from the frame (`let`, set in init), mvKeysRight (`let`),
  mpCamera2, mvLeftToRightMatch / mvRightToLeftMatch, mTlr / mTrl, mGridRight; GetRightPose,
  GetRightPoseInverse, GetRightCameraCenter, GetRightRotation, GetRightTranslation (TODO),
  GetRelativePoseTrl / Tlr; mutexes; the atlas backups (mvBackupMapPointsId ... mnBackupIdCamera2);
  `init(restoring: KeyFrame.Constants)` and `constants()` for the atlas file, because Swift cannot
  assign the `let` members after a default init.
- **MapPoint**: mutexes (and static mGlobalMutex), the backups, `init(restoringId:)`, and a TODO stop
  in the Nleft != -1 branch of init(Pos, Map, Frame, idx).
- **Map / Atlas / KeyFrameDatabase**: mutexes, backups (mvpBackupMaps, mvBackupKeyFrameOriginsId,
  mvpBackupMapPoints, mvpBackupKeyFrames, mnBackupKFinitialID, mnBackupKFlowerID).
- **Settings**: stored calibration2_, originalCalib2_, vPinHoleDistorsion2_, bNeedToResize2_, Tlr_,
  b_, bf_, thDepth_, depthMapFactor_, rectification_ (SettingsRectification holds M1l, M2l, M1r, M2r),
  the viewer floats, and their getters. The constructor still accepts only sensors 0 and 3; the
  cameras-settings unit makes it read all six in the C++ order with SettingsStereo.swift's readers:
  readCamera1 -> readCamera2 (STEREO / IMU_STEREO) -> readImageInfo -> readIMU (inertial) -> readRGBD
  (RGBD / IMU_RGBD) -> readORB -> readViewer -> readLoadAndSave -> readOtherParameters ->
  precomputeRectificationMaps if bNeedToRectify_.
- **Tracking**: mpORBextractorRight, mTlr, mImRight, mpFrameDrawer, mpMapDrawer, mutexes, the
  REGISTER_TIMES vectors; the drawer calls after TrackLocalMap (`mpFrameDrawer?.Update(self)`,
  `mpMapDrawer?.SetCurrentCameraPose` if the frame is set; nil drawers = no effect).
  TrackingStereo.swift: newParameterLoaderStereo, GrabImageStereo, GrabImageRGBD,
  StereoInitialization (TODO).
- **LocalMapping / LoopClosing**: mutexes, REGISTER_TIMES vectors, RunThread() (TODO), LoopClosing
  mpThreadGBA.
- **System**: `init?(voc, settings, sensor, bUseViewer, initFr, strSequence, options: OrbSlamOptions? = nil)`
  (nil keeps OrbSlamOptions.current); it sets cppThreadsActive and the two schedule parameters from
  the options. New: mpFrameDrawer, mpMapDrawer, mptLocalMapping, mptLoopClosing,
  mbActivate/DeactivateLocalizationMode, mutexes, mStrLoadAtlasFromFile / mStrSaveAtlasToFile,
  TrackStereo, TrackRGBD, ActivateLocalizationMode, DeactivateLocalizationMode (done),
  GetTimingStats; SystemAtlas.swift SaveAtlas / LoadAtlas / atlasFileName; SystemSavers.swift
  SaveTrajectoryTUM, SaveKeyFrameTrajectoryTUM, SaveTrajectoryKITTI, SaveTrajectoryEuRoC(file, map),
  SaveKeyFrameTrajectoryEuRoC(file, map), SaveDebugData.
- **New files**: OrbSlamOptions.swift, CppThreads.swift, TimingStats.swift, DebugPrinters.swift,
  TrackingStereo.swift, MapSerialization.swift, AtlasFile.swift, SystemAtlas.swift, SystemSavers.swift,
  FrameDrawer.swift, MapDrawer.swift. CppSupport.swift gained FloatImage and DepthImage.
- **Runner**: OSS_OPTIONS=<names> sets options by name (unset = all off).

Every TODO body is `fatalError("TODO port <C++ function>")`; nothing in the monocular and
mono-inertial paths reaches one (regression IDENTICAL on the skeleton).

## X3. Sensor modes and the second camera

`System.eSensor` and the integer `mSensor` of Tracking keep the C++ values: MONOCULAR 0, STEREO 1,
RGBD 2, IMU_MONOCULAR 3, IMU_STEREO 4, IMU_RGBD 5. Branches are written with the C++ conditions
(`mSensor == System::STEREO || ...`), not with new helpers that group sensors differently.

The second camera follows the C++ pointer model:

- **Pinhole stereo, rectified (EuRoC)**: one camera (mpCamera), mpCamera2 nil, Nleft = Nright = -1,
  mvuRight / mvDepth from ComputeStereoMatches, mb = mbf / fx. Rectification (if the settings ask)
  happens in System.TrackStereo with Settings' maps (settingsRectifyStereo) before Tracking sees the
  images. The stereo edges are EdgeStereoSE3ProjectXYZ(OnlyPose) / EdgeStereo(OnlyPose) with bf.
- **Two cameras, not rectified (KannalaBrandt8, TUM-VI)**: mpCamera2 set, Frame.Nleft / Nright = the
  keypoints of each image, N = Nleft + Nright; indices >= Nleft are the right image's. mTlr from
  Settings (Tlr_), mTrl = mTlr.inverse(). Only the lapping area is matched
  (ComputeStereoFishEyeMatches); a matched pair gives mvStereo3Dpoints and mvDepth. Map point
  observations hold (left index, right index) (MapPoint.mObservations already has the tuple).
- **...ToBody edges**: a right-image observation of a two-camera keyframe is an
  EdgeSE3ProjectXYZToBody / EdgeSE3ProjectXYZOnlyPoseToBody with `mTrl = Converter.toSE3Quat(kf.GetRelativePoseTrl())`
  and `pCamera = kf.mpCamera2`. In the inertial optimisers, ImuCamPose gains the second camera:
  `init(KeyFrame)` / `init(Frame)` add `if let c2 = x.mpCamera2 { imuCamPoseAddCamera2(&self, x.GetRelativePoseTrl(), c2) }`
  and the edges pass cam_idx 1 for right observations (G2oStereoTypes.swift).
- **Reads past the end with two cameras** (undefined in the C++, a trap in Swift; ORB-SLAM3 never uses
  the values): ORBmatcher.Fuse(bRight) reads `pKF->mvuRight[idx]` with the right image's index, the
  port takes -1 (no stereo); the relocalisation SearchByProjection(F, KF, sAlreadyFound, th, ORBdist)
  reads `pKF->mvKeysUn[i].angle` for i >= NLeft, the port takes `mvKeysRight[i - NLeft].angle` (the
  keypoint the index names). Sim3Solver: mBestT12 / R / t / s before the first iteration and the
  local bestSim3 of iterate(..., bConverge) when no iteration reached mnBestInliers are
  uninitialised in the C++, the identity in the port. scripts/oss_check/matcher-geometry pins the
  C++ to these values and compares bit for bit (fisheye: TUM-VI room1).
- **RGB-D**: one camera, depth per keypoint from the depth image (ComputeStereoFromRGBD), virtual
  right coordinate mvuRight = u - mbf / d; the rest is the stereo path. The depth image is a
  DepthImage converted to FloatImage as GrabImageRGBD does (`trackingConvertDepth` with
  mDepthMapFactor = 1 / RGBD.DepthMapFactor unless it is 1 and the type is float).

## X4. The options struct

`struct OrbSlamOptions` (OrbSlamOptions.swift). One value per System; System.init stores it in
`OrbSlamOptions.current` (nil keeps the current value) and nothing changes it while the System lives.
The app passes `OrbSlamOptions()`. None of the options changes what a run computes in the sequential
schedule; they choose how it runs:

| Option | Default | Group | What it changes |
|---|---|---|---|
| threads | false | E9 | real threads as the C++ (X5); off = the sequential schedule |
| registerTimes | false | E10, no effect on results | record the REGISTER_TIMES statistics |
| mapperLatencyFrames | 2 | schedule (section 2) | frames the sequential mapper stays busy |
| mapperImmediateSteps | 2 | schedule | how much of the mapper's pass runs at once |

The struct has no `apply("a,b")`: the tools that read OSS_OPTIONS (the runner and the checks) are built
with the check-only extension `scripts/plainport_shims/OrbSlamOptionsApply.swift`, which knows these
names and reports every other name as unknown.

## X5. Threads mode (E9)

Sequential stays the default and keeps exact results (section 2). With `threads` on:

- **Primitives** (CppThreads.swift): `CppMutex` (std::mutex, pthread, lock / unlock / sync) locks only
  when `cppThreadsActive` (set by System.init, never changed while it lives), so the sequential port
  pays one branch per lock. `CppThread` (std::thread + join, 8 MB stack), `cppUsleep`.
- **Members**: every C++ mutex is a `let` member under its C++ name in its class (declared by the
  skeleton: KeyFrame mMutexPose/Connections/Features/Map; MapPoint mMutexPos/Features/Map, static
  mGlobalMutex; Map mMutexMapUpdate/PointCreation/Map; Atlas mMutexAtlas; KeyFrameDatabase mMutex;
  LocalMapping mMutexImuInit/Reset/Finish/NewKFs/Stop/Accept; LoopClosing mMutexReset/Finish/
  LoopQueue/GBA; Tracking mMutexImuQueue/Stop; System mMutexReset/Mode/State; Frame mpMutexImu;
  FrameDrawer mMutex; MapDrawer mMutexCamera). Each unique_lock of the C++ is written where the C++
  has it, by the unit that owns the file: `m.lock(); defer { m.unlock() }` for a scope lock.
- **Loops**: LocalMapping.RunThread and LoopClosing.RunThread are the C++ Run loops verbatim
  (usleep(3000) / usleep(5000), CheckNewKeyFrames under the queue mutex, SetAcceptKeyFrames,
  InterruptBA via mbAbortBA, Stop / isStopped / Release, ResetIfRequested, CheckFinish /
  SetFinish). The sequential Run / RunHead stay unchanged and are used when threads is off.
  The GBA after a loop or merge runs on `mpThreadGBA` (CppThread); where the C++ detaches a running
  GBA thread (`mbStopGBA = true; mpThreadGBA->detach()`) the port drops its reference after setting
  the stop flag; the thread ends on its own.
- **Tracking**: with threads on, the mapper queries (AcceptKeyFrames, KeyframesInQueue, isStopped,
  stopRequested, IsInitializing, mbBadImu) read the real flags under their mutexes, and the
  RequestReset / RequestResetActiveMap handshakes wait as in the C++ (`while(1) { lock; if(!flag)
  break; } usleep(3000)`). In sequential mode they answer as today.
- **System**: starts the two threads after the links are set (as the C++ constructor), TrackX does
  not call lm.Run / RunHead / loopCloser.Run, Shutdown requests finish and waits for isFinished as the
  C++ does, WaitForThreads polls, Release joins the threads first.
- **Swift-specific races** (documented deviation): the C++ reads some members without a lock (for
  example Tracking reading KeyFrame::mvpMapPoints through GetMapPointMatches is locked, but several
  plain members like mnBALocalForKF or mpReferenceKF are not). A torn read of a C++ pointer is
  harmless in practice; in Swift a concurrent write to a class reference or a copy-on-write array can
  free memory under the reader. Where Thread Sanitizer reports such a pair, the owner adds the lock
  of the nearest C++ critical section (or a new CppMutex, named in the file header). Results in
  threads mode depend on timing, as in the C++.
- **Viewer thread** (layer-4 integration): MapDrawer.Snapshot on a viewer thread crashed a threads run (SIGSEGV in
  Snapshot / swift_release_dealloc). Fixes: Map.GetAllKeyFrames / GetAllMapPoints / GetReferenceMapPoints return
  `cppUnsharedCopy`; the local BAs build msOptKFs / msFixedKFs locally and assign them under Map.mMutexMap, which
  Snapshot takes to read them (only when bDrawOptLba); mPrevKF / mNextKF are written under the new static
  `KeyFrame.mMutexInertialLinks` (leaf lock) and Snapshot reads mNextKF under it. The C++ has no lock at these places.
- **Finish review (5 Dec 2026)**, three more Swift-specific locks, all no-ops in the sequential mode: (1)
  LocalMapping.InitializeIMU holds the map's mMutexMapUpdate around its last `UpdateFrameIMU(1.0, ...)` and the
  t0IMU read (the C++ calls them after releasing it, while Tracking appends to its lists and replaces mLastFrame under
  that lock); Tracking replaces mCurrentFrame only through `setCurrentFrame` under the new `mMutexCurrentFrame`, and
  UpdateFrameIMU / t0IMU read it through `currentFrameShared()`. (2) Every REGISTER_TIMES append goes through
  `cppTimingAppend` under the leaf lock `timingStatsMutex`, which GetTimingStats also takes, so the app may poll
  the statistics while the threads run. (3) DUtils.Random's seed / next take `DUtils.Random.mutex`, the
  std::mutex of linux_rand.h (the tracker and the loop closer draw at the same time).
- **Upstream deadlock** (RequestReset / RequestResetActiveMap while the mapper is stopped, i.e. localisation-only
  mode; with an IMU a loss before the second inertial BA asks for it): kept in threads mode as the C++ has it.
- **Check**: TSan build of oss_run (-sanitize=thread) on two short sequences in each sensor mode
  without a report left unexplained; 5 runs per sequence and mode: no crash, no deadlock (timeout),
  ATE, keyframes, maps and loops within the range of the 5 C++ reference runs (reference/README.md);
  and the sequential regression still IDENTICAL.

## X6. Atlas files (E6) and several sessions (E8)

**Finding (4 Dec 2026)**: the Mac C++ build cannot save or load an atlas through Boost. In
`$ORBSLAM3_UPSTREAM_WORK/src/ORB_SLAM3/src/System.cc` SaveAtlas, LoadAtlas and CalculateCheckSum are stubs
("This build of ORB-SLAM3 cannot save the atlas"); Boost is replaced by
`src/shims/boost/serialization_shim.hpp`, so no serialize() template is ever instantiated, and no
Boost is installed (/opt/homebrew has none). PreSave and PostLoad of Atlas, Map, KeyFrame and MapPoint
are compiled into liborbslam3.a and can be called by an oracle in memory. The upstream
SaveAtlas / LoadAtlas (`src/System.cc` of upstream 4452a3c) are the reference for
the sequence: PreSave; file "./<name>.osa"; vocabulary name and MD5 checksum (CalculateCheckSum,
TEXT_FILE) then the atlas; on load the checksum is compared, then SetKeyFrameDababase,
SetORBVocabulary, PostLoad; the constructor then calls mpAtlas->CreateNewMap() (a new session, E8).

**Format** (AtlasFile.swift): own, versioned, little-endian: "OSSA", UInt32 version (1), vocabulary
name, vocabulary MD5 (hex), then records with tag and length for the atlas, maps, cameras,
keyframes, map points and preintegrations, each holding the members of the C++ serialize() in their
order. MD5 is ported (RFC 1321) since the port imports only Foundation, simd and Accelerate. A wrong
magic, version, vocabulary checksum or truncated record throws AtlasFileError. Static id counters
(KeyFrame.nNextId, MapPoint.nNextId, Map.nNextId, GeometricCamera.nNextId) are restored as upstream
LoadAtlas / PostLoad do.

**LoadAtlas on an existing System** (finish review, 5 Dec 2026): allowed only before the first frame (else
`AtlasFileError.systemHasTracked`; the C++ loads only in its constructor). The shared KeyFrameDatabase is cleared
before PostLoad, and a tracker camera that matches no loaded camera gets a fresh id from the restored
GeometricCamera.nNextId (the C++ creates its camera after the load), so two cameras never share an id.
Atlas.releaseAll also releases the backup lists (Map.mvpBackupKeyFrames, mvpBackupMapPoints, Atlas.mvpBackupMaps):
PostLoad keeps mvpBackupKeyFrames as the C++ does, and a culled loaded keyframe there kept its map alive.

**Restore**: `KeyFrame.init(restoring:)` and `MapPoint.init(restoringId:)` build the objects with
their stored ids and const members. PostLoad, as the C++ one, restores the references from the
backup ids, rebuilds the covisibility order (UpdateBestCovisibles; the weights are stored) and the
KeyFrameDatabase, and sets the vocabulary and database pointers. The BoW vectors (mBowVec,
mFeatVec) are stored members, restored, not recomputed. Before Atlas.PostLoad the caller sets the
database and vocabulary (SetKeyFrameDababase / SetORBVocabulary): during a live run the atlas has
neither (the C++ sets them only on the load path), so a save-then-reload inside one process passes
System's mpKeyFrameDatabase and mpVocabulary. MapPoint.mBackupRefKFId starts at -1 (uninitialised in
the C++, left unchanged by PreSave when the reference keyframe is not saved), so such a reference is
restored as nil. Check of PreSave / PostLoad: scripts/oss_check/map-serialization.

**Deviation, C++ undefined behaviour (gate of layer 2)**: Map::PreSave / MapPoint::PreSave erase from the
containers they iterate (EraseObservation inside the loop over mObservations; SetBadFlag can then erase
from mspMapPoints during Map::PreSave's range-for). Run in place on real atlases the C++ crashed (SIGSEGV
in Map::PreSave on room1-split and 76f5cdbb01, scripts/oss_check/loop-closing with LC_NOPRECLEAN=1). The
port iterates over copies. Any C++ oracle that runs PreSave on real data pre-cleans first (erases the
observations by bad keyframes and by keyframes of other maps); then both sides do the same.

**Check plan**: (1) round trip: dump every serialised member (and the derived ones PostLoad rebuilds)
of an atlas after a run, save, load into a fresh System, dump again: identical. (2) In-memory oracle:
a C++ program builds a small synthetic atlas through the library's public API, calls PreSave and
PostLoad, dumps the backups / restored state; the Swift side builds the same atlas the same way and
must give the same dumps (identical). (3) Behaviour: save after a monocular-inertial run of
iphone-lego1, load and run iphone-lego2 (same place) with and without localisation-only mode:
relocalisation in the loaded map; with mapping, a merge of the new session's map into the loaded one
(E8), as the C++ ORB-SLAM3 does in one process with ChangeDataset (C++ reference: the same
two sequences in one run of the C++ runner; compared statistically). Result (atlas-files verify, 4 Dec 2026, scripts/oss_check/atlas-files/README.md 'Result'): neither the C++ nor
the port relocalises in the loaded map in localisation-only mode (after the load Tracking initialises a new map, which
stays RECENTLY_LOST when lost; only LOST calls Relocalization), so (3)'s expectation does not hold for the C++ either;
the port matches the C++ in every statistic. Mono merges across sessions as the C++; mono-inertial lego1 -> lego2 is
not merged by the C++ seq (0 of 5) nor by the port with latency 0, the port with latency 2 merges at frame 453.
(4) Exact continuation:
run A, then either CreateNewMap and continue with B in memory, or save + load (which creates the new
map) + continue with B: byte-identical trajectories, unless a difference is traced to state that the
C++ also does not store (listed in the unit's report).

## X7. Localisation only (E7)

Tracking's mbOnlyTracking branches are ported as written: Track's localisation branch (LOST ->
Relocalization; !mbVO -> TrackWithMotionModel or TrackReferenceKeyFrame; mbVO -> both motion model
and relocalisation, with the mbVO rules), UpdateLastFrame's VO points (stereo / RGB-D),
NeedNewKeyFrame `if(mbOnlyTracking) return false`, TrackLocalMap's mnFound. System.TrackX handles the
mode request as the C++ (`RequestStop(); while(!isStopped()) usleep(1000); InformOnlyTracking(true)`
and `InformOnlyTracking(false); Release()`). In the sequential schedule, LocalMapping must honour
stop: RequestStop stops it at once (Stop() true when stop is requested and mbNotStop is false), Run
does nothing while stopped, and Release clears the queue as the C++ does. Check: behaviour on
EuRoC MH_01 (mono, stereo) and our recordings: switch at frame N (e.g. 600) and back at 2N: no
keyframe or map point is created while it is on, the frames keep a pose (state OK, mbVO counts),
relocalisation after a forced LOST (frames skipped) works; the same switches in the C++ runner
(oracle with ActivateLocalizationMode at the same frame), compared statistically over 5 runs.
**Localisation only with an IMU** (atlas-files and system verify, 4 Dec 2026): when tracking is lost before the
second inertial BA, Tracking asks for ResetActiveMap and LocalMapping::RequestResetActiveMap waits for the stopped
mapper thread forever: the C++ deadlocked in all 3 mono-inertial runs (lego1, ChangeDataset, ActivateLocalizationMode,
lego2 frame 42) and in both RGB-D-inertial localisation intervals (upstream itself marks localisation mode "not
available in inertial mode"). The sequential port runs the reset inside the request and goes on (29 resets and 187
tracked frames on lego2): a deviation from C++ behaviour that is undefined in practice (a hang).
Threads mode keeps the C++ deadlock (X5). The app should not offer localisation-only mode for inertial
sensors, as upstream.

## X8. Timing (E10)

REGISTER_TIMES is the option registerTimes. The vectors stay in their classes with the C++ names
(declared by the skeleton); the owners write the C++ blocks around the same calls with
`cppSteadyNow()` / `cppDurationMs()` inside `if OrbSlamOptions.current.registerTimes`.
System.GetTimingStats copies all of them into TimingStats; TimingStats.PrintTimeStats /
TrackStats2File / LocalMapStats2File give the C++ texts. Check: registerTimes on vs off gives
byte-identical trajectories (regression with OSS_OPTIONS=registerTimes); counts per vector as the
C++ semantics say (vdTrackTotal_ms one per tracked frame, vdLMTotal_ms one per processed keyframe,
nLBA_exec / nLBA_abort, ...); calcAverage / calcDeviation against a C++ oracle with verbatim copies
of the four functions (%.17g identical); the file texts against the C++ format strings.
Two details (options-support, checked 4 Dec 2026): `cppSteadyNow()` reads CLOCK_MONOTONIC_RAW
(`clock_gettime_nsec_np`), which is what libc++'s std::chrono::steady_clock reads on Apple
platforms; and calcDeviation's `pow(x,2)` is written `x * x`, because the library is built with
-O3, where clang folds pow(x, 2.0) into a multiplication (libm's pow differs from it in the last
bit for some inputs).

## X9. Savers and runner modes (E12)

SystemSavers.swift ports the savers; each builds its text with the C++ precision and fixed flags.
Exactness check: the formatting of every saver against a C++ oracle that applies the same ostream
code (copied from System.cc) to the same poses and timestamps (identical bytes); and behaviour:
the savers' output of a run read by score.py.

scripts/oss_run gets dataset modes, all optional (the current positional call stays unchanged, the
regression uses it): `--sensor mono|mono_inertial|stereo|stereo_inertial|rgbd|rgbd_inertial`,
`--dataset euroc|tumvi|tumrgbd|kitti` with readers as Examples/ do: EuRoC (cam0 / cam1 / imu0 CSV,
timestamps file, t * 1e-9), TUM-VI (the same layout, CLAHE(3.0, 8x8) on every image as the TUM-VI
examples; ported to Swift in the runner and checked bit for bit against OpenCV's), TUM RGB-D
(association file, rgb converted to grey as cv::cvtColor RGB2GRAY with OpenCV's fixed-point weights,
16-bit depth PNG), KITTI (image_0 / image_1, times.txt). Readers live in scripts/oss_run, never in
the app. The KITTI reader is checked on a small synthetic folder (scripts/oss_check/savers-runner,
3 frames made by the check) since KITTI is not downloaded; the others on the datasets in
`$ORBSLAM3_UPSTREAM_WORK/datasets/`, by dumping what each Track* call receives (OSS_RUN_DUMP_INPUTS, as the
monocular check does) against a C++ oracle that runs the example's reader code.

## X10. Viewer data (E13a)

FrameDrawer.Update(Tracking) copies what the C++ copies (keys, depths, right keys when both, mvbMap /
mvbVO per keypoint from the frame's map points and observations, mbOnlyTracking, mmProjectPoints,
mmMatchedInImage, initial keys and matches when NOT_INITIALIZED, state). Snapshot() returns
FrameDrawerSnapshot (values only). MapDrawer.Snapshot() returns MapDrawerSnapshot: map points and
reference points of the current map, keyframes with Twc, origin map, msOptKFs / msFixedKFs flags,
covisibility edges with weight >= 100 (GetCovisiblesByWeight(100)), spanning tree, loop edges,
inertial chain (mNextKF), keyframes of the other maps, current camera. Drawing is the app's (E13b).
The drawers never change the map; with drawers present the trajectories stay byte-identical.

Check: FrameDrawer data against a C++ oracle that runs the C++ FrameDrawer::Update on the same frame
state (the oracle builds the state from a frame dump, as the frame check does); MapDrawer data
against the upstream MapDrawer.cc logic applied in the oracle to a synthetic map (sets of ids and
positions, identical); the regression with drawers created stays IDENTICAL.

## X11. (not in the port)

ORB-SLAM2's parameter values and its loop-candidate query are not part of the port.

## X12. Debug printers (E17)

The printers print what the C++ prints and return the text; checked against the C++ printers
called by an oracle on the same synthetic map (identical text up to the order of containers the C++
iterates by pointer, which the port iterates by id; the check sorts those lines).

## X13. Units

Each unit owns its files; no two units share a file. Layer n uses only units of layers <= n (and
the existing port). Files not listed (Converter, DBoW2, DenseMatrix, DUtilsRandom, EigenTypes,
GeometricTools, ImuTypes, ORBMapPoint, ORBPattern, ORBVocabulary, OrderedContainers, Sophus,
G2oSE3QuatSim3) are frozen: a unit that needs a helper there writes it as an extension in its own
file. Check tools go to `scripts/oss_check/<unit>/`.

| Layer | Unit | Files | Items |
|---|---|---|---|
| 0 | options-support (no check folder) | OrbSlamOptions.swift, CppSupport.swift, CppThreads.swift, TimingStats.swift, DebugPrinters.swift | E9 primitives, E10 statistics, E17 |
| 0 | orbcv-extractor | ORBExtractor.swift, OrbCV.swift | E19 |
| 0 | cameras-settings | GeometricCamera.swift, KannalaBrandt8.swift, Settings.swift, SettingsStereo.swift, CVStereoRectify.swift | E5 camera, E11 |
| 1 | frame | Frame.swift, FrameStereo.swift | E1-E5, E10 (frame), E13a (frame fields) |
| 1 | keyframe-mappoint | KeyFrame.swift, MapPoint.swift, KeyFrameDatabase.swift | E1-E5, E9 locks |
| 1 | map-serialization | Map.swift, Atlas.swift, MapSerialization.swift | E6, E8, E9 locks |
| 1 | g2o-types | G2oTypes.swift, OptimizableTypes.swift, G2oStandardTypes.swift (G2oStereoTypes.swift merged into them) | E1, E2, E5 |
| 1 | matcher-geometry | ORBmatcher.swift, MLPnPsolver.swift, Sim3Solver.swift | E1-E5 right-camera branches |
| 2 | optimizer | Optimizer.swift, OptimizerInertial.swift, OptimizerGraph.swift | E1-E5 edges, E9 locks |
| 2 | tracking | Tracking.swift, TrackingStereo.swift, TwoViewReconstruction.swift | E1-E5, E7, E9, E10, E13a hooks |
| 2 | local-mapping | LocalMapping.swift | E1-E5, E7 stop, E9 loop, E10 |
| 2 | loop-closing | LoopClosing.swift | E8 merge, E9 loop and GBA thread, E10 |
| 3 | system | System.swift | sensor modes, E7, E9, E10 |
| 3 | atlas-files | AtlasFile.swift, SystemAtlas.swift | E6, E8 |
| 3 | savers-runner | SystemSavers.swift (+ scripts/oss_run/*) | E12 |
| 3 | viewer (no check folder) | FrameDrawer.swift, MapDrawer.swift | E13a |

## X14. Verification

Same rules as section 8: per unit an oracle against the C++ (liborbslam3.a, never rebuilt;
upstream sources for the parts that are stubs in that build), exact where the C++ is
deterministic, statistical only where it is not (threads, end to end of the C++). After every unit
and every layer:

1. `scripts/oss_check/regression/regression.sh "<OrbSlamSwift folder>" <outdir>`
   prints `REGRESSION: IDENTICAL (16 runs)`; a difference is a bug, never a new baseline.
2. scripts/orb_check ALL IDENTICAL; the moved files' tools (orbcv, kb8, stereo, stereo_edges,
   settings_stereo) still identical.
3. The unit's own check in scripts/oss_check/<unit>/ (README with the exact command and the
   expected last line).

Extension unit checks (layers 0 and 1). Build the Swift side of a check with `-O -wmo`, the app's
and oss_run's mode: the stereoProjJac FNMADD sign-of-zero bug of layer 1 showed only under -wmo.
frame, keyframe-mappoint, map-serialization, g2o-types and matcher-geometry do (frame and
matcher-geometry since the layer-1 gate); stereo_edges_check alone does not, oss_check/g2o-types builds
its main.swift with -wmo.

| Unit | Command | Pass |
|---|---|---|
| orbcv-extractor | `scripts/oss_check/orbcv-extractor/build.sh <OrbSlamSwift> <out> run` (see its README) | `ORBCV-EXTRACTOR CHECK PASSED` |
| cameras-settings | `scripts/oss_check/cameras-settings/build.sh <OrbSlamSwift> <out> run [n m]`; kb8_check, settings_stereo_check (READMEs) | `KB8 CHECK: ALL IDENTICAL`, `ALL IDENTICAL` |
| frame | `scripts/oss_check/frame/build.sh <OrbSlamSwift> <out> stereo [n]` | `FRAME STEREO CHECK PASSED`, exit 0 |
| keyframe-mappoint | `scripts/oss_check/keyframe-mappoint/build.sh <OrbSlamSwift> <out> run [framesPerSequence]` | `KEYFRAME-MAPPOINT CHECK PASSED`, exit 0 |
| map-serialization | `scripts/oss_check/map-serialization/build.sh <OrbSlamSwift> <out> run` | `MAP-SERIALIZATION ORACLE CHECK PASSED`, `ADDRESS ORDER == ID ORDER: yes`, 3x `MAP-SERIALIZATION ROUND TRIP PASSED`, exit 0 |
| g2o-types | `scripts/oss_check/g2o-types/build.sh <OrbSlamSwift> <out> run [n_edges [n_ba]]` | `G2O-TYPES CHECK PASSED`, exit 0 |
| matcher-geometry | `scripts/oss_check/matcher-geometry/build.sh <OrbSlamSwift> <out> run [--only stereo\|rgbd\|fisheye]` (about 15 min) | `MATCHER-GEOMETRY CHECK PASSED`, exit 0 |

End to end per sensor mode (after layer 3): oss_run in each mode on EuRoC MH_01 / V1_01 (mono,
mono-inertial, stereo, stereo-inertial), TUM-VI room1 (four modes), TUM RGB-D fr1_desk /
fr3_long_office_household (RGB-D), synthetic RGB-D-inertial (E4: depth rendered from V1_01's
pointcloud0 at the ground-truth poses into scratch, IMU from imu0, with a C++ IMU_RGBD oracle run on
the same data); the Swift sequential port must be deterministic (two runs byte-identical) and lie
within the C++ reference runs' ranges (ATE, coverage, maps, loops; score.py). Monocular and
mono-inertial: unchanged (regression).

## X15. Build recipes (extensions)

The port no longer needs the xcframework:

```
cd StrayScanner/OrbSlamSwift && swiftc -typecheck -swift-version 5 -framework Accelerate *.swift ../../scripts/oss_run/main.swift
scripts/oss_run/build.sh <out> [<OrbSlamSwift folder>]    # links ORBSLAM3 only for folders that still import it
OSS_OPTIONS=threads <out> <voc> <yaml> <euroc> <name> [mono]
```

Check tools that compare with the C++ still link the C++ (and orbcv_check's main.swift imports
ORBSLAM3 for its oracle side); the port itself is pure Swift.
