# settings_stereo_check

Moved 4 Dec 2026: the checked file(s) now live in `StrayScanner/OrbSlamSwift` (wired in by the
extensions' design, PORTING.md part "Extensions"). build.sh adds a file only if the OrbSlamSwift
folder given does not have it already, so the commands below work with the app's folder or a
snapshot; the staging / file argument is kept for older snapshots and is otherwise ignored.

This tool checks two files in `StrayScanner/OrbSlamSwift` (OrbSlamSwift/README.md E11, and the camera reading for E5):

- `SettingsStereo.swift`: the stereo, RGB-D and fisheye parts of ORB-SLAM3's `Settings`;
- `CVStereoRectify.swift`: the OpenCV 4.10 functions `stereoRectify`, `initUndistortRectifyMap` (CV_32F) and `remap` (INTER_LINEAR, 8UC1).

They are compared bit for bit with the original C++. That is the C++ ORB-SLAM3 build's `~/.orbslam3-upstream/build/macos/liborbslam3.a` and its OpenCV 4.10, built for Mac arm64 with NEON, without IPP, with Carotene.

## Files

- `oracle.cpp`: the C++ side. It calls `ORB_SLAM3::Settings` and OpenCV and writes the inputs and results as hex bit patterns, plus a binary file for maps and images.
- `main.swift`: the Swift side (`check_swift`). It runs the oracle for every case, computes the same values with the port, and compares them.
- `build.sh`: builds both programs and, if asked, runs the check.

## Commands

```sh
cd scripts/settings_stereo_check   # from the repository root

# build only (OrbSlamSwift folder or a snapshot of it, staging folder, output folder)
./build.sh "../../StrayScanner/OrbSlamSwift" "../../StrayScanner/OrbSlamSwift" <outdir>

# build and run: 100 EuRoC stereo pairs per sequence, 200 random cases of each kind
./build.sh "../../StrayScanner/OrbSlamSwift" "../../StrayScanner/OrbSlamSwift" <outdir> run 100 200
```

The run exits with 0 only if everything is identical. It prints `ALL IDENTICAL` or the number of failures.

`KannalaBrandt8.swift` is taken from the staging folder unless the OrbSlamSwift folder already has it.

The run writes its case files (about 160 MB at most) to `<outdir>/cases` and deletes them at the end. Building takes about 2 minutes. The run takes about 15 seconds.

Inputs:

- the ORB-SLAM3 examples in `~/.orbslam3-upstream/upstream/ORB_SLAM3/Examples`;
- EuRoC `MH_01_easy` and `V1_01_easy` in `~/.orbslam3-upstream/datasets/euroc`.

## What is compared

There is no part 1 here: the class `ORB_SLAM3.Settings` is compared with the C++ by
`scripts/oss_check/cameras-settings` (with the same variants). Part 3 reads the EuRoC maps through the class.


1. **Settings.** Each case compares every member of `Settings` after its constructor, for the case's sensor.
   - The cases:
     - all 32 example yaml files, each with its own sensor;
     - 22 variants written to the case folder (listed below), and 3 example files run with another sensor.
   - For each case the comparison covers:
     - the cameras (with the resize scaling and the KB8 lapping areas), the distortion, Tlr, b, bf and thDepth;
     - the depth map factor, the sizes and flags, the IMU and Tbc, the ORB, viewer, atlas and other parameters;
     - with rectification: R1, R2, P1, P2, Q and the four maps M1l, M2l, M1r, M2r.
   - The variants:
     - resize: newWidth and newHeight, or only one of them;
     - k3 on camera 1 or on both cameras, no distortion, distortion on camera 1 only;
     - vertical baseline, negative baselines;
     - TUM-VI KB8 stereo with a resize (newWidth 333 tests the truncation of the lapping area);
     - RGB-D and RGB-D-inertial with a resize;
     - KITTI Rectified, with and without a resize;
     - other sensors for some files;
     - files that must make Settings stop.
   - When the C++ stops (`exit(-1)`), the port must stop as well (`fatalError`). This is checked in a child process.
2. **Random OpenCV cases.**
   - `cv::Rodrigues` in both directions (including perturbed matrices, the identity and 180° rotations);
   - `cv::undistortPoints` with R and P;
   - `cv::stereoRectify`, followed by `initUndistortRectifyMap` for both cameras. Inputs:
     - random sizes, including widths that are not a multiple of 4;
     - 0, 4 or 5 coefficients;
     - horizontal or vertical baselines;
     - flags 0 or ZERO_DISPARITY;
     - alpha in {-1, 0, 0.3, 0.5, 1, 2};
     - newImageSize equal to the image size, (0, 0), or a different size;
   - `cv::remap`. Inputs:
     - random images, including 1 to 3 pixels wide or high;
     - map values inside the image, at the border, outside, on exact 1/64 steps (rounding ties), up to ±1e10, and NaN.
3. **Targeted edge cases** (`oracle edge`, added by the independent check; each reaches a branch that the
   random cases miss, found with Swift code coverage):
   - Rodrigues: zero, rank-1 and rank-2 matrices (the Jacobi SVD's random-vector fallback), entries of
     100, -100, NaN and infinity (checkRange), cosine clamps, half turns about 16 axes with every sign
     pattern (the `s < 1e-5` branch, its signs and the `r.z` flip), general 3x3 matrices;
   - undistortPoints: k1 = -1.5 (the `icdist < 0` exit), 8, 12 and 14 coefficients (tilt);
   - initUndistortRectifyMap directly: sizes 1x1 to 64x9 (no NEON block, NEON block and tail), no R,
     no newCameraMatrix, 0 to 14 coefficients, a rotation that sends w through 0 (infinite and NaN
     maps), singular newCameraMatrix (cv::invert gives zeros: NaN maps);
   - stereoRectify: identity rotation with an exact x or y baseline (`nw == 0`), `|tx| == |ty|`, a
     baseline along z, a 1e-12 baseline, 1x1 and 2x2 images, newImageSize with one zero, strong
     distortion with alpha >= 0, a half-turn between the cameras;
   - remap: 16390x1 and 10925x3 outputs (column blocks of 16384 and 5461 with scalar tails) with
     infinite, NaN and huge coordinates; 1x1, 1x9 and 9x1 sources; exact border coordinates.
   - Settings variants: distortion on camera 2 only (the C++ aborts: `cv::Mat(4, 1, CV_32F, nullptr)`
     asserts), `dt: d` for T_c1_c2, identity rotation with x or -y baseline, `|tx| == |ty|`, zero
     baseline (stops), 3x3 T_c1_c2 (stops), InsertKFsWhenLost 0, TUM-VI newHeight only and upscaling,
     mono with k3, integer fx / real fps / integer Camera.type / k1 without k2 / missing file (all
     stop), resize 377x241, fy = 0 on both cameras (NaN maps).
4. **EuRoC.**
   - Data: the first 100 stereo pairs of MH_01_easy and of V1_01_easy, rectified with the maps of `Examples/Stereo/EuRoC.yaml`, as `System::TrackStereo` does.
   - The comparison covers every pixel.
   - It also checks that ImageIO reads the same pixels as `cv::imread`, using an FNV-1a hash.

## Result (3 Dec 2026, snapshot layer4 + staging, after the independent check)

```
Settings: 77 cases, 59 identical (19 with rectification maps), 18 stop in both
Random: Rodrigues 200/200, undistortPoints 200/200, stereoRectify 200/200, initUndistortRectifyMap 200/200 identical
Random: remap 200/200 (2449194 pixels) identical
Edge: Rodrigues 120/120, undistortPoints 8/8, stereoRectify 16/16, initUndistortRectifyMap 16/16, initUndistortRectifyMap direct 38/38, remap 6/6 (88604 pixels) identical
EuRoC MH_01_easy: 100/100 stereo pairs identical (72192000 pixels)
EuRoC V1_01_easy: 100/100 stereo pairs identical (72192000 pixels)
ALL IDENTICAL
```

Re-run 4 Dec 2026 against `StrayScanner/OrbSlamSwift` (the files moved there; cameras-settings unit of
the extensions workflow, after Settings.init reads all six sensors): the same numbers, ALL IDENTICAL.
That unit's own tool, `scripts/oss_check/cameras-settings`, also compares the `Settings` class itself
with the C++ on 137 cases.

These example files make the C++ stop, and they make the port stop as well:

| File | Reason |
| --- | --- |
| `Stereo/KITTI00-02.yaml` | `Viewer.ViewpointY: -100` is an integer |
| `Stereo/TUM-VI.yaml` | uses the old `Camera.overlapping*` keys |
| `Stereo/RealSense_T265.yaml` | no `Camera2.overlapping*` |
| `Monocular-Inertial/TUM-VI_far.yaml` | `IMU.Frequency` is an integer |
