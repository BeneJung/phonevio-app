# oss_check/local-mapping

Check of the OrbSlamSwift unit "local-mapping" (`StrayScanner/OrbSlamSwift/LocalMapping.swift`)
against the original ORB-SLAM3 C++ (the C++ ORB-SLAM3 build, `~/.orbslam3-upstream/src/ORB_SLAM3`, linked from
`~/.orbslam3-upstream/build/macos/liborbslam3.a`). The port side (`main.swift`, `lm_check`) is pure Swift;
only the oracle (`oracle.cpp`) links the C++.

## How to run

    build.sh <OrbSlamSwift folder> <outdir>                 # build oracle + lm_check
    build.sh <OrbSlamSwift folder> <outdir> run [cases...]  # build and run the checks
    e2e.sh   <OrbSlamSwift folder> <outdir> [all|...]       # end-to-end, statistical (see its header)

Cases (default: all of these): the recordings `iphone-lego1 iphone-lego2 iphone-lego3 iphone-pots1
iphone-pots2` (also `advio-15` and any other `code/runs/<rec>`), `euroc-mh01 euroc-v101 tumvi-room1
tum-fr1desk tum-fr3office` (datasets in `~/.orbslam3-upstream/datasets`, keyframe poses from the C++
reference runs in `~/.orbslam3-upstream/reference`) and `stop`. Pass: `LOCAL-MAPPING REPLAY CHECK PASSED`,
exit 0. The whole default run takes about 25 minutes on the Mac. The C++ oracle sometimes crashes in
InitializeIMU on the same input (TUM-VI stereo-inertial-init: 1 of 6 runs; outputs of the runs that
finish are identical); build.sh retries it up to three times.

## What is compared

1. **Replay (bit for bit).** Both sides build the same keyframes from real images (the Frame
   constructor of the sensor: monocular, rectified pinhole stereo, two fisheye cameras with
   KannalaBrandt8, RGB-D), with poses from a C++ trajectory (every 4th pose, at most 150), map points
   from a fixed local search plus, for stereo / RGB-D, Tracking's StereoInitialization and
   CreateNewKeyFrame close points, and real IMU preintegration. Each keyframe goes through
   InsertKeyFrame and one mapping pass in Run's order (ProcessNewKeyFrame, MapPointCulling,
   CreateNewMapPoints, SearchInNeighbors, KeyFrameCulling, with Run's queue checks; some keyframes
   are queued in pairs so the "queue not empty" branches run). After every pass the whole state
   (keyframes, map points with observations and descriptors, the recent-points list; floats as bit
   patterns) is hashed; the digests and the final state must be identical. The oracle's bump allocator
   makes the C++ set / map orders (addresses) equal the port's id orders ("ADDRESS ORDER == ID ORDER:
   yes").
2. **InitializeIMU (`*-init` modes).** After every pass InitializeIMU(1e2, 1e10, true) (monocular) or
   (1e2, 1e5, true) (stereo-inertial) until the map is initialised, as Run calls it. All passes before
   are bit-identical; the scale, Rwg and the InertialOptimization biases must agree to 1e-12 (they are
   exact: 0 on every case). FullInertialBA (g2o in the C++, the port's solver) is not bit-exact
   (PORTING.md sections 3 and 5), so keyframes and map points are compared with tolerances: 1e-5
   (positions, rotations, velocities, map points), 1e-6 (biases), both raw and with FullInertialBA's
   unobserved gauge removed (it fixes no keyframe: after the gravity alignment the global translation
   and the yaw are free; the closed-form yaw + translation fit of the keyframe positions is applied
   before comparing). For the EuRoC stereo-inertial cases the C++ itself is that sensitive: the oracle
   reruns its own replay with one-ulp changes before InitializeIMU (`LM_PERTURB=1`: the first map
   point, `every10` / `every3`: every 10th / 3rd map point; `every3` and moving every point make the
   C++ FullInertialBA crash on MH_01) and the tolerance becomes twice the largest change those make
   to the C++ (`LM_SENS`, printed as "C++ one-ulp sensitivity").
3. **Stop / release / finish (`stop`).** The handshakes of the original threaded LocalMapping step by
   step (RequestStop, SetNotStop while stopped, InsertKeyFrame while stopped, Release clearing the
   queue, a stop held by SetNotStop(true) taking effect after the queued keyframe, keyframes queued
   when the stop is requested, RequestFinish while stopped, Release after finish), observed through
   isStopped, stopRequested, isFinished, KeyframesInQueue and the keyframes in the map. The port runs
   the same steps sequentially (Run() as the mapper's turn; with RunHead(2), System's mapper latency
   model, on the queued-keyframes step) and in threads mode (OrbSlamOptions.threads: RunThread on a
   CppThread); every line must equal the C++'s. AcceptKeyFrames is not compared (see oracle.cpp
   stopMain).
4. **End to end (`e2e.sh`)**: the port against the paced and the sequentialised threaded C++ on the
   recordings (keyframes, maps, IMU initialisation times, ATE, determinism); see its header.

Threads mode beyond the handshakes (data races, statistics of whole runs) is covered by the system
unit's check (TSan and statistical runs).

## Options (OrbSlamOptions) that reach LocalMapping

- all off: the replay and stop checks above (the default port), and the 16 monocular /
  monocular-inertial end-to-end runs byte-identical to the 4 Dec 2026 baseline.
- `threads`: `stop` in threads mode, identical to the C++.
- `registerTimes` (E10): `lm_check run` with `OSS_OPTIONS=registerTimes` gives f_ / kf_ files
  byte-identical to the run without it, and fills the REGISTER_TIMES vectors consistently (iphone-lego1
  IMU-monocular: 98 passes in KFInsert / MPCulling / MPCreation / LMTotal / the Sync vectors, 97
  KeyFrameCulling, 96 local BAs = nLBA_exec with all four counters).

## Results (4 Dec 2026)

- replay bit-identical: 5 iphone recordings and advio-15, inertial and mono; EuRoC MH_01 and V1_01
  stereo and stereo-inertial; TUM-VI room1 (two fisheye cameras) stereo and stereo-inertial; TUM
  fr1_desk and fr3_long_office_household RGB-D.
- InitializeIMU: monocular-inertial (6 recordings) and TUM-VI stereo-inertial within the fixed
  tolerances (scale, Rwg, biases exact); EuRoC MH_01 and V1_01 stereo-inertial within the C++'s own
  one-ulp sensitivity (V1_01: its keyframes lie 70 m from the origin, so the yaw gauge moves them by
  up to 2 m in the C++ itself; with the gauge removed keyframes agree to 2e-5 m, MH_01 to 8e-8 m).
- stop: 14 steps identical, sequential and threads. The LocalMapping.swift before the fix of 4 Dec
  2026 (sequential RequestStop stopped at once, leaving queued keyframes to be dropped by Release and a
  RunHead pass half done) fails step S8a (queue 1, 2 keyframes instead of queue 0, 3 keyframes).

## Re-run 5 Dec 2026 (end-to-end stage, round 2)

KeyFrameCulling on two-camera keyframes now reads depth 0 past the end of `mvDepth` (was -1) and `mvKeysRight[i]`
while `i < NRight` (was `i - NLeft`); the stereo constructor passes mb = 0 on the first frame of the process
(OrbSlamSwift/README.md, "Deviations"). The oracle follows: two-camera frames pad mvDepth with 0, the
keyframe's mvKeysRight gets capacity N with mvKeysRight[i - NLeft] in the slots i >= max(NRight, NLeft) (its size stays
NRight: BundleAdjustment and FullInertialBA test `rightIndex < mvKeysRight.size()` with the unshifted index, so
growing the vector changed the C++'s FullInertialBA, tumvi-room1 init failed with that), and a pinhole stereo Frame
gets mb = 0 instead of mbf / fx while `Frame::mbInitialComputations` is true. Result: euroc-mh01, euroc-v101,
tumvi-room1 (stereo, stereo-inertial bit-identical; init passes bit-identical, InitializeIMU exact up to 3.8e-9 in
rotation), tum-fr1desk: `LOCAL-MAPPING REPLAY CHECK PASSED`.
