# Checks of the plain port against upstream ORB-SLAM3 (7 Dec 2026)

Every check of `scripts/oss_check` except `atlas-files` (stopped, see the table) (and `orb_check`, `orbcv_check`, `kb8_check`, `stereo_check`,
`settings_stereo_check`, `stereo_edges_check`, which the checks call) was run once against a C++ build
of plain upstream ORB-SLAM3 4452a3c. That build has only the build changes a headless Mac build needs
(`scripts/orbslam3_upstream`, README.md there); it has no guards and no fixes. Before this date the
checks had been run against an older C++ build that carried guards at the places where the port has
its guards (PORTLIB.md).

Expected: the same results as before, except where a guard of the port acts (upstream crashes, hangs
or reads undefined memory there). Every difference found is listed below, with the guard or the
deviation of the port's README (`StrayScanner/OrbSlamSwift/README.md`, "Guards", "Deviations") that
covers it, or as a difference that is not covered.

## Setup

- C++: `~/.orbslam3-upstream`, built with `scripts/orbslam3_upstream/build_all.sh` on 7 Dec 2026
  (library 105 s). OpenCV 4.10, the upstream checkout and the datasets were reused read-only from an
  older build folder on the same machine (README.md there, "Last built").
- Port: `StrayScanner/OrbSlamSwift` as in the working tree of 7 Dec 2026 (no change to the port in this
  step). Library cache `~/.cache/oss_portlib` (Swift only, keyed by the port's sources).
- Vocabulary: `vocabulary/ORBvoc.bin` (byte-identical to the `dist/ORBvoc.bin` the C++ build wrote).
- C++ result caches of the checks (`OSS_CACHE`, `ORACLE_CACHE`, `OSS_ORACLE_CACHE`) pointed at an empty
  temporary folder: every C++ result below was made by the plain upstream build on 7 Dec 2026.
- Mac (Apple Silicon), machine shared with other work; at most two heavy jobs of this run at a time
  (load 4-10 most of the time).
- C++ reference runs: 70 new paced runs (14 mode / sequence pairs x 5, `tools/reference/run.sh`,
  one at a time), every one exit 0; `reference/score.py all` wrote `summary.json`.

### The recordings were not on disk

The eight recordings of `code/runs` (iphone-lego1/2/3, iphone-pots1/2, advio-15, 9559250e9a,
76f5cdbb01) were not on this machine on 7 Dec 2026, and `reference/frames.txt` names frames of
them. The checks that need them ran on substitutes made from the public datasets, in the same layout
(in a temporary copy of the project, the repository unchanged):

- `euroc-MH_01_easy`, `euroc-V1_01_easy`: `euroc/mav0/cam0`, `imu0/data.csv`, `timestamps.txt`
  (upstream's EuRoC time stamps), `orbslam3.yaml` = upstream's `Monocular-Inertial/EuRoC.yaml` without
  `Camera.newWidth / newHeight`, `f_inertial.txt` / `kf_inertial.txt` from the plain upstream runner
  (`build/macos/mono_inertial ... inertial fast`), `euroc/reference_tum.txt` from EuRoC's ground truth.
- For the checks with the eight names built in (math, lie, camera-imu), the eight names pointed at these
  two (four each).
- 16 frames (8 per EuRoC sequence) instead of `reference/frames.txt`; the map check needs an
  undistorted pinhole camera, so it got 16 grey frames of TUM fr3_long_office_household (upstream's
  `Monocular/TUM3.yaml`) as two pseudo-recordings of 8.
- In the temporary copy only: the list of recordings in `g2o-types/run.sh` and the recording names in
  `map-serialization/build.sh`; the three C++ runs per mode of `atlas-files` one after the other
  instead of in parallel (job limit).

So these checks covered the same code with other data. What only the recordings have (iPhone
cameras and IMUs, ADVIO; the two known relocalisation stalls, advio-15 mono+ frame 1164 and
9559250e9a mono+ frame 383; the 16-run regression) was not run.

## Results

| Check | Cases | Result | Explanation |
|---|---|---|---|
| `solver` | 40 problems | ALL PASS | |
| `solver/ldlt` | 600 solves | LDLT CHECK PASSED (0 differences) | |
| `math` | substitutes (8 names on 2 EuRoC sequences) | MATH CHECK PASSED | as before: bit-identical, LAPACK parts within their stated tolerances |
| `lie` | random cases + real data of the substitutes (165,452 records, 4,074,311 values, 47,702 triangulations) | ALL IDENTICAL | |
| `camera-imu` | camera, FileStorage, IMU and settings of the 8 names (substitutes), 8 synthetic settings cases | ALL CHECKS IDENTICAL | |
| `cameras-settings` | 101 settings cases (78 identical, 23 stop in the C++ and the class alike), 50 frames, 20,000 cross cases | ALL IDENTICAL | |
| `kb8_check` | KannalaBrandt8 incl. 6000 non-finite edge cases | ALL IDENTICAL | |
| `settings_stereo_check` | stereo settings files | ALL IDENTICAL | |
| `stereo_check` (`stereo`) | 827 cases | STEREO CHECK PASSED, every section bit-identical | |
| `frame-stereo` | 827 cases | FRAME STEREO CHECK PASSED | |
| `stereo_edges_check` (`stereo-edges`) | random edges + small BAs | PASSED | |
| `system/depth_resize` | 26 cases, 7.7 M pixels | PASSED, 0 different | |
| `system/resize-loc` | 200 resized frames, 900 frames with localisation mode | PASSED | |
| `matcher-geometry` | | PASSED | |
| `keyframe-mappoint` | 3 runs | 7570 lines identical in all three | |
| `optimizer` | 5 dataset modes | ALL MODES PASSED | |
| `orb_check` | 32 frames of the substitutes + synthetic sizes (52,532 keypoints) | ALL IDENTICAL | keypoints and descriptors |
| `orbcv_check` | the same frames; 5,895 resizes, 1,685,089 FAST keypoints | ALL IDENTICAL | |
| `orbcv-extractor` | orb_check on the substitute "recording" frames (1500 and 7500 features), EuRoC, TUM-VI (two lapping areas), TUM RGB-D; orbcv_check on the Mac; thread_check under TSan | ORBCV-EXTRACTOR CHECK PASSED | the iOS-simulator part skipped (the recipe builds the macOS library only) |
| `dbow2` | 16 substitute frames, 32 synthetic sets, 6024 operations | ALL IDENTICAL | |
| `frame` | 34 cases, 1018 sections | FRAME CHECK PASSED | |
| `keyframe` | 16 + 16 substitute frames | KEYFRAME CHECK PASSED | the 26 tie lines in the "reversed" order are informative only, as before |
| `map` | 16 TUM fr3 frames (two pseudo-recordings), 5921 dump lines | MAP CHECK PASSED | with one recording the check's own script addresses a second map that does not exist (`INCCHANGE 1`, a NULL map in the C++ oracle); not a port or upstream matter |
| `orbmatcher` | 14 scenarios of the substitutes | ALL IDENTICAL | |
| `geometry-solvers` | TwoView, MLPnP, Sim3 | PASSED, all bit-identical | |
| `g2o-types` | free, 2 substitute recordings, stereo random / real, two-camera | G2O-TYPES CHECK PASSED | |
| `optimizer-visual` | EuRoC MH_01 substitute, 1668 cases (1229 pose, 12 Sim3, 413 local BA, 8 merge, 6 global BA) | PASSED, every case bit-identical | |
| `optimizer-inertial` | EuRoC MH_01 substitute, 97 cases | PASSED, 97 of 97 | |
| `optimizer-graph` | EuRoC substitutes, 10 cases (4 loop, 6 merge) | PASSED | |
| `loop-closing` (default dataset specs) | fr3, fr3-split, room1, room1-split; 100 cases | LOOP-CLOSING CHECK PASSED (4 of 4) | discrete values 0 differences, floats bit-identical |
| `loop-closing` (substitute specs) | MH_01 mono, MH_01 inertial, V1_01 mono | 2 of 3 PASSED; MH_01 inertial: the comparison with the C++ PASSED in every case, the Swift-only threads replay of the two `*_gbarun` cases FAILED | see "Not covered by a guard", 2 |
| `local-mapping` replay | EuRoC MH_01 / V1_01 (stereo, stereo-inertial, stereo-inertial-init), TUM-VI room1 (same), TUM fr1_desk / fr3 (RGB-D), substitutes MH_01 / V1_01 (inertial, mono, inertial-init) | every mode that the C++ finished: IDENTICAL (11 modes). The C++ oracle crashed in every `*-init` mode (EuRoC MH_01, V1_01, TUM-VI room1, MH_01 substitute) and in V1_01 substitute `inertial` | guard cases 1 and 2 below |
| `tracking` (`--run-euroc`, MH_01, 1500 frames; `--run` on the V1_01 substitute, all frames) | mono, imu, mono+, imu+ | mono, imu, mono+: IDENTICAL (MH_01 1500 frames; V1_01 2912 frames, 41,205 / 119,309 / 40,181 lines). imu+: the C++ crashed (exit 11), the port ran through | guard case 1 |
| `tracking` ext | 9 cases x 4 modes (inert, plus, loc, loc30) | 28 of 36 IDENTICAL; stereo-v101 and stereoimu-v101 differ at frame 0 (545 against 544 stereo points; 1 line in the stereo-inertial modes) | deviation 4, the first stereo frame's unset `mb` (case 5 below) |
| `tracking` loc (`--run-loc`) | mono MH_01, stereo MH_01, RGB-D fr3, 1500 frames each, localisation-only from the middle, against 5 C++ runs each | LOC CHECK PASSED (LOCSTATS PASSED 3 of 3): no keyframe or map point added while localising, tracked share and ATE within the C++ runs | |
| `system/exact` | fr1_desk all 573; stereo MH_01 all 3682; stereo V1_01 1000; stereo-inertial V1_01 1000; stereo TUM-VI room1 1500 | IDENTICAL on fr1_desk, MH_01 (f_ / kf_ files byte-identical), stereo V1_01. Stereo-inertial V1_01: every value identical except FrameDrawer's `N` on the 104 frames before the first track (C++ unset, port 0). TUM-VI room1: identical to frame 794 | deviation 4, cases 4 and 3 below |
| `system/e2e` seq | 14 whole sequences (6 modes), runs a (oss_run) and b (driver with drawers and timing), scored against the 70 new C++ reference runs | 8 of 14 within every criterion; findings in 6: mono MH_01 (keyframe ATE 0.0367 above the C++ 0.0200-0.0265 + margin), mono-inertial MH_01 (ATE 0.128 against 0.058-0.085), mono TUM-VI room1 (keyframe ATE), RGB-D fr1_desk (coverage 0.85 against 1.0), and in mono MH_01 / V1_01 run a differs from run b | the Swift numbers are those of 5 Dec 2026 (e.g. ATE 0.0282 / 0.1284, coverage 0.8499, 413 keyframes): deviation 1 (sequential schedule, mapper latency 2; `system/exact` shows the port frame for frame equal to upstream on its synchronous schedule). a / b in mono: every pose identical, only the time column differs (the runner reads EuRoC mono stamps as `t*1e-9` like `mono_euroc.cc` since 5 Dec 2026, the check's own driver still as `t/1e9`): a check matter |
| `system/e2e` lat0, cpp, loc (RGB-D fr1_desk) | 1 Swift run with mapper latency 0, 5 C++ `--sync` runs, localisation-only frames 250-400 | lat0 within the `--sync` C++ ATE; line by line only 5-9 frames alike, but the 5 C++ runs differ among themselves after 5-177 frames (container order by address, deviation 3; `system/exact` removes it and is identical). loc: no keyframe added while localising, C++ and Swift | |
| `savers-runner` | fmt (16,000 lines), debug files (21), dataset readers (11 cases), savers on a run (substitute MH_01, 400 frames) | FMT IDENTICAL, DEBUG FILES IDENTICAL, 11 of 11 IDENTICAL, SAVERS CHECK PASSED | |
| `map-serialization` | oracle phase (58,596 lines); round trips on the substitutes (V1_01 mono-inertial, the same with `OSS_OPTIONS=threads`, MH_01 mono) | oracle phase PASSED; round trips 2 of 3 PASSED; the threads round trip FAILED (0 field differences, 982 keyframe-database words) | Swift only (no C++ in the round trips); "Not covered by a guard", 3 |
| `atlas-files` | — | NOT RUN | the run was stopped on 7 Dec 2026 (user's decision: the port had been checked many times before); the last result of this check is from before 7 Dec |

## Where a guard or a deviation of the port acts

1. **`Tracking::UpdateFrameIMU`, NULL last keyframe** (port README, Guards: "Tracking.swift
   `UpdateFrameIMU`, `TrackReferenceKeyFrame` | NULL last keyframe, preintegration or reference
   keyframe dereferenced | skips"). Upstream reads `mLastFrame.mpLastKeyFrame->mnFrameId` while
   `mLastFrame` has no last keyframe and crashes (EXC_BAD_ACCESS at address 0x10, under lldb). Reached
   by `tracking` imu+ (the oracle emulates the mapper's IMU initialisation right after the map is made,
   `tr->UpdateFrameIMU(1, Bias(), mpLastKeyFrame)`) on EuRoC MH_01 (C++ after 1.1 s) and the V1_01
   substitute (after 3.6 s), and by `local-mapping`'s `*-init` replays
   (`LocalMapping::InitializeIMU` -> `UpdateFrameIMU`, confirmed under lldb on EuRoC MH_01 and TUM-VI
   room1; V1_01 and the MH_01 substitute stop after the same log line). The port skips there and goes
   on. Before 7 Dec 2026 the older C++ build had the same guard, so these cases compared; the TUM-VI
   room1 init replay "crashed now and then, a rerun passes" with it; with plain upstream it crashes in
   3 of 3 tries on every sequence.
2. **`KeyFrame::ChangeParent(NULL)`** (Guards: "KeyFrame.swift `ChangeParent(nil)` | calls `AddChild`
   on NULL | sets the parent only"). `local-mapping` replay of the V1_01 substitute, mode inertial:
   `LocalMapping::KeyFrameCulling` -> `KeyFrame::SetBadFlag` -> `ChangeParent(NULL)` -> `AddChild` on
   NULL (lldb: `pthread_mutex_lock` at 0x1c8 of a NULL keyframe).
3. **Two cameras: reads past the end** (Guards, last row; Deviations, item 4: "Reads past the end with
   two cameras take the value the index names"). `system/exact` stereo TUM-VI room1 (two KannalaBrandt8
   cameras): identical to frame 794, then one keyframe less in the C++ (39 against 38, then
   KeyFrameCulling differs). The same run with map dumps after frames 780-795 differs from frame 625
   instead: the C++ result depends on what else the process allocates, which is what reading past the
   end of `mvuRight` / `mvDepth` / `mvKeysUn` gives. Its dumps show the past-the-end reads (`UB` lines,
   36-38 keyframes with NaN, negative and zero depths read). Before 7 Dec 2026 (older build): identical
   to frame 624, the same cause.
4. **Uninitialised member** (Deviations, item 4: "Uninitialised members read 0"). `system/exact`
   stereo-inertial V1_01: FrameDrawer's `N` is never set before the first frame that Tracking draws
   (upstream's constructor leaves it); the C++ printed -1302804749 on the first 104 frames, the port 0.
   Everything else in the 1000 frames is identical, and the f_ / kf_ files are byte-identical. The older
   build gave members a start value, so this did not show before.
5. **First stereo frame, `mb` read before it is set** (Deviations, item 4: "The stereo constructor's
   uninitialised `mb` is `mbf / fx`"). `tracking` ext, EuRoC V1_01 stereo and stereo-inertial, frame 0:
   the C++ gives 545 points a stereo depth, the port 544 (the hashes of `mvDepth` / `mvuRight` differ;
   keypoints, `N` and the rectified images agree; in the stereo-inertial modes it is the only differing
   line of 31,595-53,416). Upstream's stereo `Frame` constructor calls `ComputeStereoMatches()`
   (Frame.cc line 141), which takes `minZ = mb` (line 841), before it sets `mb = mbf/fx` (line 174), so
   on the first frame of a process the depth limit comes from memory nobody wrote. The C++ itself
   gives two answers for this frame: in `system/exact` (another process, same frame) it agrees with
   the port from frame 0, here not. This was listed as open since before the plain port; it is this
   undefined read.

## Not covered by a guard

1. **`map` with one recording** (above): the check's script, not the port.
2. **`loop-closing`, MH_01 inertial, threads replay of `*_gbarun`.** The comparison with the C++ passes;
   the check's own rule for the threads replay then requires `isRunningGBA()` to be false at the end.
   The case marks a global BA as running before `CorrectLoop`; for an IMU-initialised map with 200 or
   more keyframes `CorrectLoop` starts no new global BA, and nothing clears the flag: upstream's
   `CorrectLoop` does the same. A rule of the check that the default specs never met, not a
   difference to upstream.
3. **`map-serialization`, round trip in threads mode** on the V1_01 substitute: after save and load,
   982 words of the rebuilt keyframe database differ from the running system's database (all fields of
   keyframes and map points identical). Swift only; the C++ build has no atlas save / load (it needs
   Boost and OpenSSL). Open.

## Not run

- Everything that needs the eight recordings themselves (above): the relocalisation stall cases, the
  regression (`regression/regression.sh`, 16 runs against its baseline, Swift only), `semilive_check`,
  `local-mapping` e2e and stop case (iphone-lego1), the default `tracking --run` list.
- `orbslam_check`: not built since 4 Dec 2026 (its build.sh).
- `system/modes` and `savers-runner/dataset_modes.sh`: Swift runs scored against the C++ reference runs,
  as `system/e2e` seq does for the whole sequences; not run separately.
- `system/e2e` phases threads (75 paced runs), tsan and locreset: Swift-only properties of the port's
  threads mode, no C++ in them.
- `system/e2e` RGB-D-inertial cases: the synthetic sequence (`rgbdi/render_depth.py`) was not on disk.
- `orbcv_check` for the iOS simulator (the recipe builds the macOS library only).
- `oss_check/system` (`run.sh`, the 16 recording runs against C++ runner runs) and `semilive_check`:
  the recordings.

## How to repeat

    scripts/orbslam3_upstream/build_all.sh
    REF_TIMEOUT=1500 scripts/orbslam3_upstream/tools/reference/run.sh <mode> <seq> <i>   # 70 runs
    python3 scripts/oss_check/reference/score.py all

then each check as its README says (`ORBSLAM3_UPSTREAM_WORK` defaults to `~/.orbslam3-upstream`).
