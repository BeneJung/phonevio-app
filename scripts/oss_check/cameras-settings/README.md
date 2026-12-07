# oss_check/cameras-settings

Check of the OrbSlamSwift unit "cameras-settings" (PORTING.md X13, layer 0): GeometricCamera.swift,
KannalaBrandt8.swift, Settings.swift, SettingsStereo.swift, CVStereoRectify.swift (OrbSlamSwift/README.md E5
camera, E11). It compares the port bit for bit with the original C++: the C++ ORB-SLAM3 build
`~/.orbslam3-upstream/build/macos/liborbslam3.a` and its OpenCV 4.10 (Mac arm64). Nothing is compared
with a tolerance.

The unit's verification uses four tools. This folder adds the checks that go **through the
`ORB_SLAM3.Settings` class itself** (Settings.init with all six sensors) and the cameras across
models. The other three tools test the parts one by one:

| Tool | What |
|---|---|
| `scripts/oss_check/cameras-settings` (this one) | `ORB_SLAM3.Settings(yaml, sensor)` vs C++ `ORB_SLAM3::Settings`; EuRoC images rectified with the class's maps; Pinhole / KannalaBrandt8 across models; camera ids |
| `scripts/settings_stereo_check` | stereoRectify / initUndistortRectifyMap / remap / Rodrigues / undistortPoints on random and edge cases |
| `scripts/kb8_check` | KannalaBrandt8: project, unproject, projectJac, fisheye::undistortPoints, TriangulateMatches, epipolarConstrain, matchAndtriangulate, ReconstructWithTwoViews, IsEqual, constructors |
| `scripts/oss_check/camera-imu` | Pinhole (all functions, epipolarConstrain incl. its internal `dsqr`), cv::undistortPoints, the YAML reader, Settings for MONOCULAR / IMU_MONOCULAR |

## Files

- `oracle.cpp`: the C++ side. Modes `settings`, `euroc` and `mixed` (see its header).
- `main.swift`: the Swift side (`check_swift`). It runs the oracle for every case, computes the same
  records with the port and compares them.
- `build.sh`: builds both programs and, with `run`, runs the check.

## Commands

```sh
cd "$(git rev-parse --show-toplevel)/scripts/oss_check/cameras-settings"   # from inside the repository (app/PhoneVIO)

# build and run (OrbSlamSwift folder or a sandbox copy of it, output folder, EuRoC frames, cross-model cases)
./build.sh ../../../StrayScanner/OrbSlamSwift <out> run 100 50000
```

Exit 0 only if everything is identical (`ALL IDENTICAL`). Building takes about a minute, the run
about 20 s. Case files go to `<outdir>/cases` and are deleted at the end.

Inputs: the ORB-SLAM3 examples in `~/.orbslam3-upstream/upstream/ORB_SLAM3/Examples`, EuRoC
`MH_01_easy` and `V1_01_easy` in `~/.orbslam3-upstream/datasets/euroc`, every recording's
`code/runs/<rec>/orbslam3.yaml`, `scripts/oss_check/camera-imu/settings/*.yaml` and the reference
file `scripts/oss_check/reference/settings/Stereo_TUM-VI.yaml`.

## What is compared

1. **Settings through the class.** For each case (yaml, sensor):
   - the C++ writes every member of `ORB_SLAM3::Settings` after its constructor: the cameras (with
     the resize scaling and the KB8 lapping areas, also the original cameras), the distortion, Tlr,
     b, bf, thDepth, the depth map factor, the sizes and flags, IMU and Tbc, ORB, viewer, atlas and
     other parameters; the camera ids the constructor hands out (relative to
     `GeometricCamera::nNextId` before it, and how many); with rectification R1, R2, P1, P2, Q, the
     distortion getters and the four maps M1l, M2l, M1r, M2r;
   - the port builds `ORB_SLAM3.Settings(yaml, sensor)` and writes the same records, read through
     the class's getters wherever Settings.h has one (`camera1()`, `camera2()`,
     `camera2DistortionCoef()`, `Tlr()`, `bf()`, `M1l()` ...); every record and every map must be
     identical;
   - where the C++ stops (`exit(-1)`, an uncaught cv::Exception), the class must stop too (checked in
     a child process);
   - a case whose label says "(stops" must stop in the C++, and the variants and the recordings as
     MONOCULAR / IMU_MONOCULAR must load in the C++, so no case silently tests nothing.

   Cases (137): all 32 upstream example yaml files with their own sensor; the variants of
   settings_stereo_check (resize of both or one side, k3, no or one-sided distortion, vertical and
   negative baselines, TUM-VI KB8 resize with truncated lapping areas and upscale, RGB-D and
   RGB-D-inertial resize, KITTI Rectified with and without resize, `dt: d`, identity rotations,
   InsertKFsWhenLost 0, fy = 0 (NaN maps), and the stop cases); new for the class: KB8 as RGB-D and
   RGB-D-inertial (bf from the KB8 fx, with and without resize), atlas file names and thFarPoints,
   imageViewScale 0.5, missing Viewer keys (stop), missing Camera2.overlappingEnd (stop), the
   stereo file as RGB-D; files as other sensors; every recording's orbslam3.yaml as MONOCULAR,
   IMU_MONOCULAR and STEREO (stops); the extra yaml files as MONOCULAR, STEREO, IMU_MONOCULAR and
   IMU_STEREO.
2. **EuRoC rectified with the class's maps.** The first `frames` stereo pairs of MH_01_easy
   (Stereo/EuRoC.yaml, STEREO) and V1_01_easy (Stereo-Inertial/EuRoC.yaml, IMU_STEREO), remapped
   with `ORB_SLAM3.Settings.rectification()` through `settingsRectifyStereo`, against cv::remap with
   the C++ Settings' maps: every pixel. ImageIO and cv::imread must read the same pixels (FNV-1a).
3. **Cameras across models** (`oracle mixed`): `Pinhole.epipolarConstrain` with a KannalaBrandt8
   second camera (`toK_()` of KB8), `KannalaBrandt8.epipolarConstrain` and `TriangulateMatches`
   with a Pinhole second camera (`unprojectEig` of Pinhole), with consistent pairs, pixel noise of
   0 to 6 px, unrelated pairs, the principal point, five sigma and five unc levels; IsEqual across
   models and between copies / other precisions; the ids of every camera constructor (Pinhole(vector),
   Pinhole(Pinhole), KannalaBrandt8(), (vector), (vector, precision), (KannalaBrandt8)) and the
   lapping area and precision the copy constructor gives. ORB-SLAM3 never mixes the models, but the
   virtual calls allow it.

C++ members that are uninitialised for a sensor (calibration2_ / originalCalib2_ for non-stereo or
Rectified, b_ / bf_ for mono, the IMU values for non-inertial sensors, insertKFsWhenLost_) are not
written by the oracle; the port has nil / 0 / identity there.

## Result (4 Dec 2026, sandbox copy of StrayScanner/OrbSlamSwift)

```
Settings (class): 137 cases, 102 identical to the C++ (20 with rectification maps), 35 stop in the C++, the class and settingsStereoLoad; class == settingsStereoLoad in 102
EuRoC MH_01_easy (sensor 1, maps of ORB_SLAM3.Settings): 100/100 stereo pairs identical
EuRoC V1_01_easy (sensor 4, maps of ORB_SLAM3.Settings): 100/100 stereo pairs identical
Cameras across models: 50000/50000 identical (epipolarConstrain true 26909, KB8-Pinhole triangulated 11219)
ALL IDENTICAL
```

Mutation test (scratch copies of Settings.swift, each caught): dropping the IMU_STEREO Tbc update
of precomputeRectificationMaps (8 failures), not reading RGB-D for IMU_RGBD (6), a wrong
imageViewScale default (146), dropping the rectified bf (32).

The same day, on the same folder: scripts/settings_stereo_check ALL IDENTICAL (77 Settings cases,
200 random cases per OpenCV kind, the edge cases, 2 x 100 EuRoC pairs), scripts/kb8_check ALL
IDENTICAL (scale 2), scripts/oss_check/camera-imu ALL CHECKS IDENTICAL, and the regression of the 16
mono / mono-inertial runs IDENTICAL.
