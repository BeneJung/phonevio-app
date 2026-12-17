# oss_check/matcher-geometry

Check of the OrbSlamSwift unit matcher-geometry, which is `ORBmatcher.swift`, `MLPnPsolver.swift`
and `Sim3Solver.swift`. It runs on the sensor modes of the extensions (OrbSlamSwift/README.md E1-E5):

- stereo pinhole: EuRoC, rectified;
- RGB-D: TUM RGB-D;
- two fisheye cameras: TUM-VI, KannalaBrandt8.

The port is compared with the ORIGINAL C++ of the C++ ORB-SLAM3 build.

## Run

```
scripts/oss_check/matcher-geometry/build.sh "<OrbSlamSwift folder>" "<output folder>" run [--only stereo|rgbd|fisheye] [--keep]
```

Without `run`, the script only builds. A full run takes about 10 to 15 minutes. The expected last line is:

```
MATCHER-GEOMETRY CHECK PASSED
```

The exit code is then 0.

The check needs:

- the C++ build folder (`$ORBSLAM3_UPSTREAM_WORK`, default `~/.orbslam3-upstream`; scripts/oss_check/PORTLIB.md), which holds the Mac library `build/macos/liborbslam3.a` and its OpenCV;
- the datasets in its `datasets/`;
- the app's `vocabulary/ORBvoc.bin`;
- `scripts/oss_check/reference/settings/Stereo_TUM-VI.yaml`.

It never rebuilds the libraries. The Swift side (mg_check) is built with `-O -wmo`, the build mode of
the app and of oss_run (since the layer-1 gate of 4 Dec 2026; before, `-O` only). Re-run then on the
live folder: `MATCHER-GEOMETRY CHECK PASSED`, 20 scenarios, 119628 log lines, same coverage.

## How it works

`oracle.cpp` (`mg_oracle`) runs once per scenario. A scenario is a sequence, a start frame i0 and a gap g: frames i0, i0+g and i0+2g. The oracle:

- prepares the images the way System / Tracking does:
  - EuRoC: Settings' rectification maps;
  - TUM-VI: CLAHE;
  - TUM RGB-D: grey conversion and the depth convertTo;
- writes the images raw;
- plays a fixed scenario with the original classes. The scenario is described in the header of oracle.cpp:
  - three Frames;
  - three KeyFrames, with map points from the stereo or depth points;
  - every ORBmatcher function in several variants;
  - MLPnPsolver;
  - Sim3Solver;
- logs every result of the unit to `cpp_log.txt`;
- writes `scene.txt`. This file holds the Settings values and the results of C++ code from OTHER units: PoseOptimization poses and outliers, stereo / fisheye 3D points, triangulated points, and isInFrustum track data.

`main.swift` (`mg_check`) replays the scenario with the port's real objects and the unit under test. It takes the scene values as given and compares the two logs line by line, exactly. Floats are compared as bit patterns.

| Part | Compared |
|---|---|
| ORBmatcher | Counts and match vectors (map point / keyframe ids, index pairs) of:<br>- SearchByBoW: KF-F, with the left / right best of two cameras; KF-KF, with the right-index skips<br>- SearchByProjection:<br>&nbsp;&nbsp;- last frame: bForward / bBackward, right camera<br>&nbsp;&nbsp;- local map: mvuRight test, right camera, far points<br>&nbsp;&nbsp;- relocalisation<br>&nbsp;&nbsp;- Sim3, with and without keyframes<br>- SearchForTriangulation: bOnlyStereo, bCoarse, all left / right pairings<br>- SearchBySim3<br>- Fuse, including bRight<br>- Fuse(Sim3)<br><br>After every Fuse, the full map state:<br>- each keyframe's matches<br>- each point's bad flag<br>- observations (left / right index)<br>- replacement<br>- descriptor<br>- normal<br>- min / max distance<br>- position |
| MLPnPsolver | After DUtils SeedRand on both sides:<br>- construction: kept indices, bearing vectors as double bits, max errors<br>- every iterate(5) call until a pose is found or there are no more iterations: flags, inlier count and indices, Tout bits, iteration counters |
| Sim3Solver | - construction: indices, image projections, max errors<br>- every iterate call: flags, inliers, returned and best transformation<br>- final R, t, s<br>- find() |

Prerequisite lines come from other units (frame, keyframe-mappoint) and are reported separately:

- the FRAME line: N, Nleft, Nright, depth and stereo counts, mb;
- the map states built before a matcher call: B, D0, D2 and the E0 states.

The Swift frame's isInFrustum track data are compared with the C++ ones, then overwritten with them.

## C++ behaviour that the check pins

These are cases of C++ undefined or non-deterministic behaviour. Neither the C++ nor the port uses the affected values.

- **Fuse with bRight.** `ORBmatcher.cc` reads `pKF->mvuRight[idx]` with the right image's index. That is past the end of the vector (Nleft entries) when idx >= Nleft.
  - The oracle extends the vector's storage with -1, which means "no stereo measurement", for the duration of the call.
  - ORBmatcher.swift implements the same rule: `idx < mvuRight.count && mvuRight[idx] >= 0`.
  - The log line `OVERREAD` counts the right indices that can reach the out-of-bounds read.
- **Sim3Solver uninitialised values.** These are:
  - mBestT12, mBestRotation, mBestTranslation and mBestScale before the first iteration;
  - the local `bestSim3` that iterate(…, bConverge) returns when no iteration of the call reached mnBestInliers. The port returns the identity there.

  They are logged as `undef`. A defined bestSim3 equals mBestT12 and is logged as `T=B`.
- **The random generator.** The generator (linux_rand.h; DUtilsRandom.swift) seeds itself with 1 at its first draw, which undoes any earlier SeedRand. So both programs draw once at their start.

The pointer order of the C++ (std::set / std::map of KeyFrame* / MapPoint*) is made equal to the id order through arenas, and the oracle reports any inversion.

Not in this tool: the 16 mono / mono-inertial end-to-end runs. Run them separately with `scripts/oss_check/regression/regression.sh "<OrbSlamSwift folder>" <outdir>`; the expected result is `REGRESSION: IDENTICAL (16 runs)`.

## Debugging aids

- `MG_TRACE=1` makes mg_check write the start of every Swift log line to stderr. This shows where a trap happened.
- `MG_DEBUG_MLPNP=1` makes both programs replay the first 12 RANSAC steps of each MLPnP run and write them to `dbg_M*_cpp.txt` / `dbg_M*_sw.txt` in the scenario's work folder. Each step records the sample, the points, computePose and the inlier count.
- `--keep` keeps the work folders: raw images, scene.txt, cpp_log.txt and sw_log.txt.
