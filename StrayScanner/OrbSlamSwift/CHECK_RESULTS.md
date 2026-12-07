# OrbSlamSwift: per-unit check results (3-4 Dec 2026)

This file keeps the per-unit evidence of the port's verification: what each unit's check compared,
how many values, and what was fixed on the way. README.md, "How the port is checked", lists the
checks and the open results of the later gate (5-6 Dec 2026); where the two differ, README.md is
newer.

Each unit has a check tool in `scripts/oss_check/<unit>/`. The tool's `oracle.cpp` calls the
ORIGINAL ORB-SLAM3 classes, linked against the C++ build of 4452a3c on the Mac (arm64; what that
build has besides upstream's code is in README.md, "How the port is checked"), without rebuilding it.
Its `main.swift` replays the same inputs through OrbSlamSwift and compares. Inputs:

- the 16 real frames;
- the 8 recordings in `code/runs`;
- ORBvoc.bin;
- synthetic cases.

Class: "bit-exact" means every compared value has the same bit pattern; "within tolerance" means the
discrete results are identical and the floats agree within the stated bound (the reasons are in
PORTING.md, section 8).

The "Verify" column summarises each unit's verification (3 Dec 2026). The "Final run" column is the
re-run of every tool on the final folder of that step, after the last fix (night to 4 Dec 2026).

| Unit (files) | Class | Verify result (3 Dec) | Final run (night to 4 Dec) |
|---|---|---|---|
| math (EigenTypes, DenseMatrix, OrderedContainers, CppSupport) | within tolerance | Bit-identical: quaternions, 3×3 / 4×4 inverses, cross / dot / norm, DMatrix products (710,087 values each in double and float), LDLT factors and vector solves, the MLPnP nullspace, cppInt / cvRound, all four containers. LAPACK parts (dynamic SVD, eigen solvers, dynamic inverse, determinant) agree within 5.6e-15 (double) or within Eigen's own float error (8.4e-7 vs 2.2e-6). | MATH CHECK PASSED |
| lie (Sophus, G2oSE3QuatSim3, Converter, GeometricTools) | bit-exact | 0 of 1,144,858 values differ (about 2.85M per extra seed, seeds 1-3, also 0). Triangulate was 225 ulp off with LAPACK; the Eigen JacobiSVD port matches 9790/9790. | ALL IDENTICAL (1,144,858 values) |
| solver (G2oCore, G2oOptimizer) | within tolerance | 40/40 problems. Structure identical (iterations, result codes, outlier flags). chi2 within 6.4e-13, estimates within 5.3e-13. LinearSolverEigen: Eigen's SimplicialLDLT + AMD ported, 600/600 solves bit-identical (ldlt sub-check). | ALL PASS (40 problems); LDLT CHECK PASSED (600 solves, 0 differences) |
| camera-imu (GeometricCamera, ImuTypes, Settings) | bit-exact | 34 checks, 0 differences: 488,644 camera values, 18,097,357 IMU values over 8 recordings, 444 settings lines, 1,062 FileStorage comparisons. | ALL CHECKS IDENTICAL |
| dbow2 (DBoW2, ORBVocabulary, DUtilsRandom) | bit-exact | random sequences identical; ORBvoc.bin with 1,082,074 nodes identical; BowVector / FeatureVector for 64 frames (92,301 features) and 4096/4096 L1 scores bit-identical. Loading ORBvoc.bin: Swift 122-138 ms, C++ 131-143 ms. | RESULT: ALL IDENTICAL |
| frame (Frame) | bit-exact | 1978/1978 sections in 66 cases (3898/3898 in 130 cases). Fixed during verify: ProjectPointDistort (1-2 ulp), the grid of N=0 frames. | FRAME CHECK PASSED (1978/1978) |
| keyframe (KeyFrame, KeyFrameDatabase) | bit-exact | 0 differing lines over 34,127 + 21,493. The only differences are ties ordered by address in the C++ and by mnId in the port (PORTING.md section 4). Found in the C++: mRelocScore and other members are uninitialised. | KEYFRAME CHECK PASSED |
| map (MapPoint, Map, Atlas) | bit-exact | 11,157 lines plus 6 seeds, all identical. 8 mutation tests are each caught. | MAP CHECK PASSED (11,157 lines) |
| orbmatcher (ORBmatcher) | bit-exact | 136 scenarios, 94,673 log lines, 0 differences (the C++ objects are arranged so that address order = id order). | ORBMATCHER CHECK: ALL IDENTICAL |
| geometry-solvers (TwoViewReconstruction, MLPnPsolver, Sim3Solver) | bit-exact | everything bit-identical: TwoView 8000 scores, Reconstruct; MLPnP 576 computePose; Sim3 720 ComputeSim3. Before the Eigen ports: T21 off by 1.9e-4, Sim3 R12 by 8.3e-5. | GEOMETRY-SOLVERS CHECK PASSED |
| g2o-types (G2oTypes, OptimizableTypes, G2oStandardTypes) | bit-exact | free mode and 8 recordings, 0 differences. The EdgeInertial information and the ConstraintPoseImu H have been Eigen ports since layer 3 and are now also bit-identical (max rel 0). | ALL CHECKS PASSED |
| optimizer-visual (Optimizer.swift) | within tolerance → bit-exact | Verify: LocalBA / merge / GBA bit-identical; PoseOptimization bit-identical in 1201/1218 cases; Sim3 within 1.3e-7. The cause (assembly without Eigen's FMAs) was fixed in the layer-2 integration. | PASSED, every case bit-identical: lego1 (110 pose, 12 sim3, 39 lba, 8 merge, 6 gba), pots1 (116, 12, 42, 8, 6), advio-15 (659 pose, 12 sim3, 222 lba of which 221 bit-identical and 1 within 1.5e-10 in a point, 9 merge, 6 gba) |
| optimizer-inertial (OptimizerInertial.swift) | partially verified → passes | Verify: 95/97 (2 FullInertialBA calls at 2.7e-4, which is ill-conditioned: the C++ itself moves 9e-5 per 1-ulp input change). Pose-inertial optimisations 68/68, LocalInertialBA, MergeInertialBA and Marginalize bit-identical. | OPTIMIZER-INERTIAL CHECK PASSED, 97 of 97 (lego1). The threaded C++ makes other dumps each run; the 3 Dec integration run had 94/97 (fiba cases, see PORTING.md section 8) |
| optimizer-graph (OptimizerGraph.swift) | within tolerance | 51/51 cases; graph and injection bit-identical; estimates within 4.4e-6 in one ill-conditioned case (the C++'s own noise is as large there). | OPTIMIZER-GRAPH CHECK PASSED (optimised estimates identical to the mnId-order C++, vs the library 3.2e-5 < 1e-4) |
| tracking (Tracking.swift) | within tolerance | mono, imu 16/16 bit-identical; imu+ was 1 ulp off in a bias on 6 of 8 recordings (an optimizer cause, removed in the layer-3 integration); mono+ stalls in Relocalization on advio-15 / 9559250e9a, as the C++ does. | Tool verdict FAILED, for the same reason as on 3 Dec. 30 of 32 recording/mode pairs are IDENTICAL over all frames, every float bit-identical (mono, imu and imu+ on all 8 recordings, mono+ on 6). The other 2 are mono+ (`--stall 180`): (a) 9559250e9a is identical up to frame 383, where both sides stall in Relocalization; (b) advio-15 stalls on both sides too, and the Swift dump (14,174 lines) is an exact prefix of the C++ dump (14,219 lines): the C++ finished the 135 s relocalisation of frame 1159 within the limit, Swift did not. No divergence |
| local-mapping (LocalMapping.swift) | within tolerance | Replay: IMU-mono and mono bit-identical on 5 recordings; InitializeIMU within 4e-14 (scale) and 1.7e-6 (map points). E2E: 19/20, then passed after the mapper head-step model. | Replay: LOCAL-MAPPING REPLAY CHECK PASSED (5 iphone recordings and advio-15). E2E (C++ runs of 4 Dec reused, Swift runs redone): LOCAL-MAPPING E2E CHECK PASSED, all 20 pairing cases (keyframes, maps, IMU init / VIBA1 / VIBA2 times inside the C++ spread, ATE); both Swift runs identical |
| loop-closing (LoopClosing.swift) | within tolerance | 32/32 cases, 0 discrete differences; floats bit-identical in 31/32; the inertial CorrectLoop + FullInertialBA case within 3.6e-5. | LOOP-CLOSING CHECK PASSED for all 6 default specs. Real merge (advio-15 maps 2→1), real loop, loop-fail / reset paths. Discrete values 0 differences; floats bit-identical, or within 2.7e-8 where a BA runs |
| system (System.swift, oss_run) | partially verified | inputs 16/16 byte-identical to the C++ runner's input code; determinism 16/16; format 16/16. Statistics 11/16 cases (C++ runs made at load 18-300). | Tool verdict FAILED on statistics. Machine nearly idle: load 3.3-7.1 during the 80 fresh paced C++ runs. Passed: inputs 16/16 byte-identical to the C++ runner's input code; determinism 16/16 bit-identical; f_ / kf_ format 16/16; 12/16 cases pass every criterion. 8 criteria fail in 4 cases: (a) advio-15 mono: 225 keyframes vs C++ 163-197, the known upper end of the mapper latency model in mono; ATE OK. (b) iphone-lego3 mono: f_ ATE vs C++ 6.2 mm > 2 × the C++ spread of 2.5 mm; kf_ ATE 2.2 vs 2.0 mm OK. (c) 76f5cdbb01 IMU-mono: Swift tracks more than the C++: located 72.7 % vs 54.5-69.6 %, last map 22 keyframes vs 3-5, error vs ground truth 3.7 cm vs C++ median 13.0 cm. (d) 76f5cdbb01 mono: located 52.2 % vs C++ 40.0-68.7 % (median 67.9), keyframes 25 vs 29-31 (one 84), ATE vs C++ judged on 1 overlapping run only; error vs ground truth 1.8 cm vs C++ median 5.1 cm. These are reset / new-map sequences that also scatter between C++ runs, not wrong results. On 3 Dec (C++ at load 18-300) 7 criteria failed in 5 other cases. |
| step 1 (ORBExtractor, ORBMapPoint, ORBPattern) | bit-exact | scripts/orb_check on the 16 frames | ALL IDENTICAL |

The logs of these runs were kept only in a temporary folder and are gone; the tools themselves are in
`scripts/` and can be run again (README.md, "How the port is checked").

## Last fix of that step (4 Dec 2026): mbBadImu latch after a reset

- In the C++, `LocalMapping::RequestResetActiveMap` / `RequestReset` return only after the mapper
  thread's `ResetIfRequested` has set `mbBadImu = false`.
- The port kept its latch `mbBadImuForTracking` (README.md, "Deviations", item 2) across such a
  reset. The next Track would then reset the new, empty map a second time.
- A separate oracle (the real `LocalMapping::Run` in a thread) showed `mbBadImu` is 1 while the mapper
  is idle and 0 after each request. Swift before the fix: latch 1; after the fix: 0.
- Fix: `LocalMapping.RequestReset` / `RequestResetActiveMap` clear the latch. PORTING.md section 2
  and the LocalMapping.swift header document it.
- Effect on the 16 end-to-end runs: none. The f_ / kf_ files are byte-identical to the runs before the
  fix, so the combination did not occur on these recordings.

## Not run on a phone

All checks and timings above are macOS (arm64). Speed and memory of the port on iOS were not
measured in these checks; README.md, "Results", has the Mac speed.
