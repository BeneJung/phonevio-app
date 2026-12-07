# Plain upstream ORB-SLAM3 for the Mac (the C++ side of the port's checks)

The checks in `scripts/oss_check` (and `orb_check`, `orbcv_check`, `kb8_check`, `stereo_check`,
`settings_stereo_check`, `stereo_edges_check`) compare the Swift port `StrayScanner/OrbSlamSwift`
with the original C++ ORB-SLAM3. This folder builds that C++: upstream ORB-SLAM3 at commit
4452a3c (4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4, https://github.com/UZ-SLAMLab/ORB_SLAM3),
headless, as a static library for the Mac (arm64), with Xcode's compiler and no CMake for
ORB-SLAM3 itself.

ORB-SLAM3 is under the GNU General Public License, version 3; so is everything in this folder
(the stubs, the C interface and the example copies are derived from it). DBoW2 and g2o (bundled
with ORB-SLAM3) are BSD, OpenCV is Apache 2.0, Eigen is MPL 2.0.

## What differs from upstream: build changes only

The SLAM code is upstream's. `prepare_sources.py` copies the sources out of the unchanged
checkout and changes only what a headless Mac build needs. It adds no guards and no fixes:
where upstream crashes, hangs or reads undefined memory, this build does the same.

| Change | Why |
|---|---|
| `Viewer.cc`, `MapDrawer.cc` replaced by stubs (`stubs/`) | no Pangolin, no OpenGL window |
| Saving and loading the atlas removed from `System.cc` (a message instead) | needs Boost archives and OpenSSL's MD5 |
| Boost serialization headers, Pangolin, highgui replaced by stand-ins (`shims/`) | only named in templates that are never used now |
| `tr1/`, `stdint-gcc.h` stand-ins; `wordexp` taken out of g2o's unused `strExpandFilename`; g2o's `config.h` written out | Linux-only headers and calls; CMake would write `config.h` |
| One debugging branch of `LoopClosing.cc` reads and writes an image file: pointed at functions that do nothing | no highgui |
| `DUtils::Random` draws from a generator of its own that gives glibc's `rand()` numbers (`stubs/linux_rand.h`) | on macOS the process-wide `rand()` is also used by system code, so runs differed; with it the RANSAC samples are those of a Linux build. The port does the same (`DUtilsRandom.swift`) |
| Members of `Tracking` that its constructor leaves unset (`mFastInit`, `mbSetInit`, `mnFirstImuFrameId`, `mTimeStampLost`, `mnMatchesInliers`, `mnLastKeyFrameId`, `mnLastInitFrameId`, `mpReferenceKF`) start at zero | reading them unset is undefined; on Linux fresh memory is zero, on macOS `mFastInit` read as whatever was there and changed when the map is started. The port's members read 0 too (its README, "Deviations", item 4) |
| ORB-SLAM3's own threads (local mapping, loop closing, global BA) get 16 MB of stack (`stubs/big_stack.h`) | a macOS thread other than the main one has 512 kB; Linux threads have 8 MB |
| `System::GetAtlas()`, `System::WaitForThreads(seconds)`, `System::Release()` added | the C interface and the checks read the map, wait for the threads after `Shutdown` (upstream's wait is commented out) and free the vocabulary, keyframes and points |
| DBoW2: a binary vocabulary file (`loadFromBinaryFile`); `System` takes it for a name ending in `.bin` | 49 MB instead of 145 MB, loads in 0.1 s instead of 5 s; the same vocabulary as the app's `vocabulary/ORBvoc.bin` |
| `api/`: a C interface (`orbslam3_c.h`: create, track, map points, save, destroy) and `orbcv.cpp` (OpenCV's resize, blur, FAST, fastAtan2 and ORB-SLAM3's ORBextractor) | the Swift side of `orb_check`, `orbcv_check`, `oss_check/orbcv-extractor` calls them; the runner `tools/mono_inertial.cpp` uses the C interface |

The C interface (not the SLAM code) has three behaviours of its own, which the Swift runner
`scripts/oss_run` copies: a frame with fewer than two IMU samples is held back and its samples
go to the next frame; `orbslam3_create` sets `Frame::mbInitialComputations` back to true (one
system per process in the checks, so it changes nothing there); `orbslam3_save_trajectory`
writes nothing when no map ever had a keyframe.

`tools/reference/*.cc` are copies of upstream's `Examples/*/*.cc` (9 programs) with the viewer
off and one statistics line after `Shutdown` (`reference_report.h`), marked "added".
`scripts/oss_check/reference/settings/Stereo_TUM-VI.yaml` is upstream's Stereo TUM-VI settings
file with the two camera keys the v1.0 reader needs.

## Build

Needs Xcode and CMake (`brew install cmake`, only for OpenCV).

    scripts/orbslam3_upstream/build_all.sh

Work folder: `~/.orbslam3-upstream` (env `ORBSLAM3_UPSTREAM_WORK`). It must be a path without
spaces (OpenCV's build does not quote paths), so it lies outside the repository. Steps, each a
script in this folder:

| Script | Result in the work folder |
|---|---|
| `fetch.sh` | `upstream/ORB_SLAM3` at 4452a3c (checked: unchanged), `upstream/eigen-3.4.0`, `upstream/opencv-4.10.0` |
| `prepare_sources.py` | `src/ORB_SLAM3`, `src/shims`, `src/api` (the changed copy) |
| `build_opencv.sh` | `build/macos/opencv` (OpenCV 4.10.0, static, arm64, Carotene, no IPP; core, imgproc, features2d, flann, calib3d, imgcodecs) |
| `build_orbslam3.sh` | `build/macos/liborbslam3.a` and its objects `build/macos/obj` (`ORBSLAM3_JOBS` compilers at once, default 4) |
| `package.sh` | `dist/ORBSLAM3.xcframework` (macOS slice only, the C module `ORBSLAM3`) |
| `build_tools.sh` | `build/macos/mono_inertial`, the C++ runner for recordings in EuRoC layout |
| `tools/reference/build.sh` | `reference/bin/` (the 9 example programs) |
| (end of `build_all.sh`) | `dist/ORBvoc.bin` (from upstream's `ORBvoc.txt`) |

The checks also need `datasets/` in the work folder (EuRoC MH_01_easy and V1_01_easy, TUM-VI
room1_512_16, TUM RGB-D fr1_desk and fr3_long_office_household) and the C++ reference runs:

    REF_TIMEOUT=1500 scripts/orbslam3_upstream/tools/reference/run.sh <mode> <seq> <i>   # 5 runs per mode and sequence
    python3 scripts/oss_check/reference/score.py all                                     # reference/summary.json

See `scripts/oss_check/PORTLIB.md` for what each check reads from the work folder.

## Run the runner

    cd <folder> && ~/.orbslam3-upstream/build/macos/mono_inertial ~/.orbslam3-upstream/dist/ORBvoc.bin \
        <recording>/orbslam3.yaml <recording>/euroc <name> [mono] [fast]

It writes `f_<name>.txt` and `kf_<name>.txt` as ORB-SLAM3's own examples do (time in ns).

## Last built

7 Dec 2026 on the Mac (Xcode's clang, arm64), library from nothing in 105 s with 4 compilers. The
work folder of that build reused two read-only inputs from an older build folder on the same
machine instead of downloading them again: the unchanged upstream checkout (verified at 4452a3c
with no local changes) with Eigen and the OpenCV sources, the datasets, and OpenCV's installed
headers and libraries (built by the same `build_opencv.sh` options). Results of the checks against
this build: `scripts/oss_check/RESULTS_UPSTREAM_2026-12-07.md`.
