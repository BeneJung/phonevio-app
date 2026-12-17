# oss_check/tracking

Verification of the unit "tracking" of OrbSlamSwift (Tracking.swift, TrackingStereo.swift,
TwoViewReconstruction.swift) against the ORIGINAL C++ of the C++ ORB-SLAM3 build
(`~/.orbslam3-upstream/src/ORB_SLAM3`, Mac library `~/.orbslam3-upstream/build/macos/liborbslam3.a`) on real data.
Nothing here rebuilds the ORB-SLAM3 libraries; they are only read and linked.

    build.sh <OrbSlamSwift folder> <outdir>                      # builds everything (about 3 min)
    build.sh <OrbSlamSwift folder> <outdir> --run [options]      # monocular / mono-inertial check
    build.sh <OrbSlamSwift folder> <outdir> --run-ext [options]  # stereo / RGB-D / fisheye / localisation
    build.sh <OrbSlamSwift folder> <outdir> --run-euroc          # section 1 on EuRoC MH_01
    build.sh <OrbSlamSwift folder> <outdir> --run-loc            # localisation only, full pipeline, statistics

Data: the vocabulary `vocabulary/ORBvoc.bin`, the datasets in `~/.orbslam3-upstream/datasets`
(EuRoC MH_01_easy / V1_01_easy, TUM-VI room1_512_16, TUM RGB-D fr1_desk / fr3_long_office_household),
the settings and time-stamp files of `~/.orbslam3-upstream/upstream/ORB_SLAM3/Examples`, our recordings in
`code/runs` and `scripts/oss_check/reference/{settings/Stereo_TUM-VI.yaml,score.py}` of this repository.

## 1. Monocular and mono-inertial (`--run`, main.swift + oracle.cpp)

The core check of 4 Dec 2026, unchanged in what it compares (header of main.swift): both sides driven through
System::TrackMonocular on the 8 recordings of code/runs with an inert mapper (deterministic), a dump after every
frame (state, pose, matches, local map, IMU, the whole initial map), every float as its bit pattern. Modes mono,
imu, mono+, imu+ (emulated mapper effects), seq (informational full pipeline). Pass: `TRACKING CHECK PASSED`.
Two cases contain a frame the C++ practically never finishes (Relocalization retrying, header of main.swift):
advio-15 mono+ frame 1164 and 9559250e9a mono+ frame 383; with all modes they stall and FAIL as inconclusive.
Run them with `--rec advio-15 --mode mono+ --frames 1160` and `--rec 9559250e9a --mode mono+ --frames 380`, the
others with `--mode both` and `--mode mono+` / `--mode imu+` (as on 4 Dec 2026).
New: the Swift side reads `OSS_OPTIONS` (OrbSlamOptions by name, as oss_run). New dump line `DRW`: the pose
Tracking last handed to the map drawer (MapDrawer::SetCurrentCameraPose in Track, CreateInitialMapMonocular,
StereoInitialization; E13a). The C++ System always has a MapDrawer; the Swift side creates one as System::System
does (the port's System does not create the drawers yet). FrameDrawer::Update is not compared (not translated yet).
The C++ MapDrawer stores Tcw.inverse(); MapDrawer.swift (4 Dec 2026) stores Tcw itself. The Swift side finds out
with a probe pose and then prints the inverse of what the drawer holds (Sophus inverse, the same float operations),
with a NOTE on stderr: DRW compares the poses Tracking hands over, whichever MapDrawer.swift does.
Since the gate of layer 2 (4 Dec 2026) MapDrawer.swift stores Tcw.inverse() as the C++; the probe then finds
no difference, prints no NOTE, and DRW compares mCameraPose directly.

Relocalisation hang guard (`relocfix`, 4 Dec 2026). ORB-SLAM3's MLPnPsolver::iterate loops `while(mnIterations<mRansacMaxIts ||
nCurrentIterations<nIterations)` (Sim3Solver: `&&`): past mRansacMaxIts every call runs 5 more RANSAC rounds and returns a
refined pose without bNoMore, so Relocalization retries a candidate whose pose never reaches 50 inliers until 5 rounds in a
row find no model, which in mono+ took 88 s (advio-15 frame 1159, 219,134 calls) or did not end (advio-15 frame 1164,
9559250e9a frame 383). The port stops at mRansacMaxIts where upstream can loop without end (hang guard, OrbSlamSwift/README.md "Guards"), so build.sh
links every oracle with `relocfix/MLPnPsolver_relocfix.cpp`, the library's file with that one line changed (checked: the
unmodified file compiles to the library's own object). `tracking_oracle_upstream` is the unmodified library; with it the port
differs from the first relocalisation that goes past mRansacMaxIts on (advio-15 mono+: frame 76).
Time limits: `--stall <s>` (default 600: no dump progress) and `--timeout <s>` (default 3600 per program) stop a program; the
dumps are then compared over the frames both completed. Only the C++ stopped and those frames identical: "PASSED UP TO THE
C++ STOP" (counts as passed, listed in the final line); the Swift side stopped: FAIL (inconclusive). ext: `--timeout` too.

`--run-euroc`: the same check on EuRoC MH_01 (1500 frames; mono / mono+ with Examples/Monocular/EuRoC.yaml,
imu / imu+ with Examples/Monocular-Inertial/EuRoC.yaml). Both settings files carry Camera.newWidth / newHeight
(600 x 350): System::TrackMonocular resizes the image and Settings scales the calibration. The port's System does
not resize (unit "system"), and these checks hand the image to Tracking as System does, so build.sh writes copies
without the two keys (both sides use them). With the original files the two sides see different images (C++
frame 0: 4900 keypoints at 600 x 350, Swift: 5003 at 752 x 480): not a Tracking difference.
Since the gate of layer 2 (4 Dec 2026) System.TrackMonocular resizes as the C++ (OrbCV's cv::resize, checked
against the C++ System by scripts/oss_check/system/resize-loc: keypoints of the first 200 MH_01 frames
identical with the original settings); the copies without the two keys stay, so these checks compare the same
full-size input as on 4 Dec. System.TrackStereo / TrackRGBD (unit "system", layer 3) are not written yet, so
ext/main.swift's `--full` still refuses settings that ask for a resize.
EuRoC mono-inertial with the inert mapper resets often (the IMU is never initialised), and the first frame
after a reset is preintegrated from the time stamp of a default-constructed Frame, which the C++ never
initialises (measured 0: dT ~ 1.4e9 s); the extrapolated rates overflow (C++: NaN, or a matrix from Eigen's
JacobiSVD with unset U / V). As in section 2, only dT of such a preintegration is compared ("from-reset"); all
other lines, including the following frames, are identical.

## 2. Extensions (`--run-ext`, ext/main.swift + ext/oracle.cpp)

The ORIGINAL C++ Tracking driven through a literal copy of System::TrackStereo / TrackRGBD (rectification with
Settings' maps, reset check, GrabImuData), the port through the same steps (System.TrackStereo / TrackRGBD are
the unit "system"'s), on the first 300 frames of:

| case | sensor | data |
|---|---|---|
| stereo-mh01, stereo-v101 | STEREO, pinhole, rectified | EuRoC, Examples/Stereo/EuRoC.yaml |
| stereoimu-mh01, stereoimu-v101 | IMU_STEREO | EuRoC + IMU, Examples/Stereo-Inertial/EuRoC.yaml |
| stereo-room1 | STEREO, two KannalaBrandt8 cameras | TUM-VI room1, scripts/oss_check/reference/settings/Stereo_TUM-VI.yaml |
| stereoimu-room1 | IMU_STEREO, two KannalaBrandt8 cameras | TUM-VI room1 + IMU, Examples/Stereo-Inertial/TUM-VI.yaml |
| rgbd-fr1, rgbd-fr3 | RGBD | TUM RGB-D, Examples/RGB-D/TUM1.yaml / TUM3.yaml |
| rgbdimu-fr1 | IMU_RGBD | TUM fr1_desk + its accelerometer, zero gyroscope: ext/settings/TUM1_imu.yaml (synthetic, only equality counts) |

The oracle writes a "plan" (frames and the IMU samples per frame exactly as the example programs hand them over);
both sides read it. Modes:

- `inert`: Tracking alone, mapper and loop closer inert (StereoInitialization, the three tracking functions with
  stereo / depth points, NeedNewKeyFrame with close points, CreateNewKeyFrame with points from depth, the IMU
  paths, lost / reset / re-initialisation).
- `plus`: inert + emulated mapper effects on both sides (ORIGINAL LocalMapping::ProcessNewKeyFrame for every
  queued keyframe, KeyFrameDatabase, IMU initialisation emulated on the first frame tracked after the map's
  initialisation, map changes every 7th frame): local maps, Relocalization, the IMU tracking branches.
- `loc` / `loc30`: plus, and localisation-only mode switched on at frame 150 / 30 as System::Track* switch it
  (RequestStop, Stop, InformOnlyTracking(true)): the mbOnlyTracking branches, mbVO, the visual-odometry points of
  UpdateLastFrame, Relocalization. The Swift side also checks the behaviour: after the switch no keyframe and no
  map point is added, every frame tracked OK has a pose. Exceptions, printed as LOCNOTE and the same in the C++
  dump: after a reset (lost with few keyframes) Track re-initialises the map even in localisation-only mode, as
  the C++ does.

After every frame both write the same dump (ext/oracle.cpp dumpFrame: state, pose, stereo / depth arrays as
hashes of their bits, map sizes, next ids, local keyframes, local map points, every match with outlier flag and
point position, IMU bias / velocity / both preintegrations / queue, a hash of every keyframe pose and every map
point of the current map, the map drawer's pose `DRW`); the dumps must be IDENTICAL. `--options <list>` runs the Swift side with options on
(`registerTimes`: dumps still identical and the timing vectors filled once per frame; off: empty).
Pass: `TRACKING EXT CHECK PASSED`.

Undefined C++ values, made defined in the comparison (header of ext/oracle.cpp):
- Frame's stereo constructor reads the uninitialised member mb (ComputeStereoMatches); the port passes
  mbf / K(0,0). The oracle feeds stereo frames through feedStereo, which primes the stack with that value before
  GrabImageStereo; `sysfeed` (oracle argument) calls System::TrackStereo itself and shows the effect (EuRoC
  MH_01 frame 4: one stereo match more). The two-camera constructor leaves mbIsSet uninitialised (0xd7 = true on
  lost frames); the prime value 0 gives false, as every other constructor and the port.
- After CreateMapInAtlas / a reset mCurrentFrame is a default Frame with uninitialised id / time / N; such frames
  are dumped without those fields.
- A preintegration over the gap since a reset (dT ~ 1.4e9 s) overflows to NaN, and Eigen's JacobiSVD returns
  unset U / V (InvalidInput); only dT is compared there.

## 3. Localisation only, full pipeline (`--run-loc`, ext/locstats.py)

Not deterministic in the C++ (threads), so statistical: `tracking_ext_oracle full` runs the threaded C++
System paced in real time and calls System::ActivateLocalizationMode() before frame 750 of 1500 (EuRoC MH_01
mono and stereo, TUM fr3_office RGB-D), 5 runs each; `tracking_ext_check --full` runs the port's sequential
schedule (System.TrackMonocular, or its schedule copied for stereo / RGB-D) with the same switch. locstats.py
(score.py's associate / align) compares tracked fractions before / after the switch, keyframes and map points
added after the switch (must be 0 in the port) and the ATE after the switch / overall, against the C++ range
(tracked_after: range +- 0.05; ATE: range widened by its spread or 20 % of the median). Pass: `LOC CHECK PASSED`.
The monocular case uses Examples/Monocular/EuRoC.yaml without the resize keys (see section 1; the port's
`--full` refuses settings that ask for a resize).

Diagnostics (not pass criteria): `OSS_MAPPER_LATENCY=<frames>,<steps>` runs the port's `--full` with another
mapper latency model, `OSS_OPTIONS` with options; `tracking_ext_oracle fullseq ...` runs the C++ pipeline
unpaced and waits after every frame until mapper and loop closer are idle (the port's order with latency 0).
How far monocular localisation-only tracking gets after the switch depends on the map built before it, i.e. on
the schedule. Measured 4 Dec 2026 (noresize settings): port tracked_after 0.387, C++ 0.384 - 0.408 (5 runs).
With the original (resizing) settings the port got full-size images with the scaled calibration and lost
tracking 100 frames earlier (0.20 vs 0.32 - 0.34): the input, not Tracking (see section 1).

## Files

- build.sh: builds and runs everything (see its header).
- main.swift, oracle.cpp: section 1 (+ OSS_OPTIONS). e2e.py: end-to-end mono / mono-inertial runner comparison.
- ext/main.swift, ext/oracle.cpp, ext/settings/TUM1_imu.yaml: section 2 (and the `full` / `--full` modes).
- ext/locstats.py: section 3.
