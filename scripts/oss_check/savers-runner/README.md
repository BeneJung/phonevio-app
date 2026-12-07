# Check of unit "savers-runner" (SystemSavers.swift, scripts/oss_run dataset modes), 4 Dec 2026

What is checked, and against what (the C++ is never changed; this tool only reads `~/.orbslam3-upstream`):

| Check | How | Result 4 Dec 2026 |
|---|---|---|
| Formatting of the savers (`System.tumLine` / `kittiLine`: time 6 digits, pose 9 digits, keyframe pose 7 digits, KITTI 9 digits, fixed) | `saver_check fmt <dir>` writes 16000 lines of random / edge numbers (+-0, 1e-12, 1e10, 3 magnitudes); `fmt_oracle` (the ostream code of System.cc) prints them from the same bit patterns; `cmp` | identical |
| Logic of the savers on a real run | `saver_check run <voc> <yaml> <euroc folder> <outdir> <frames>`: IMU_MONOCULAR on the first 400 frames of recording 76f5cdbb01; map versions byte-identical to System.swift's; TUM / KITTI / debug-data checks (see main.swift) | SAVERS CHECK PASSED |
| `SaveDebugData`'s files (fixed, default 6 digits, covariance 15 digits, append) | `saver_check debug <voc> <yaml> <dir>` sets the LocalMapping members (6 calls: empty and filled `mcovInertial`, +-0, -5e-7, inf, nan, 1e300) and calls `SaveDebugData` in `<dir>/swift`; `debug_oracle` (steps 1-6 of System.cc verbatim, same Eigen types) writes `<dir>/cpp` from `<dir>/debug_cases.txt`; `diff -r` | 21 files identical (verification 4 Dec 2026; found and fixed: init_Time keeps the precision 15 of the covariance file, the C++ reuses one ofstream) |
| Dataset readers (EuRoC mono / stereo-inertial, TUM-VI mono / stereo-inertial with CLAHE, TUM RGB-D rgbd / mono, Camera.RGB 0 (BGR2GRAY), KITTI mono / stereo, rgbd_inertial in the EuRoC layout) | `cmp_inputs.sh <outdir>`: `oss_run ... --sensor ... --dataset ...` with `OSS_RUN_DUMP_INPUTS` vs `inputs_oracle` (C++: the examples' reader code, cv::imread, cv::createCLAHE, cv::cvtColor): size and hash of every picture handed to Track*, time bits, IMU samples. Builds its synthetic folders itself (see its header) | all 11 cases identical, every frame (EuRoC 3000 / 2912, TUM-VI 2821 / 300, TUM RGB-D 573 / 700 / 613, BGR 100, KITTI 3 / 3, rgbd_inertial 12) |

CLAHE (3.0, 8x8, 16-bit TUM-VI pictures read as grey = high byte) and RGB2GRAY (OpenCV 4.10: 9798 / 19235 / 3735, shift 15) are bit-exact on whole sequences. The KITTI check uses 3 frames cut from EuRoC with a times.txt in KITTI's own format (0.000000e+00 ...; KITTI is not on disk); the reader code is the same as the C++ line by line. rgbd_inertial has no example in ORB-SLAM3: its case checks the runner's own EuRoC-layout convention (depth0/data/<same name>) on 12 TUM fr1_desk colour + depth pictures and a synthetic 200 Hz IMU file. Every upstream settings file has Camera.RGB: 1, so the BGR2GRAY branch is checked with a copy of TUM1.yaml set to 0.

End to end (integration of layer 3, 4 Dec 2026, once System.TrackStereo / TrackRGBD existed): `dataset_modes.sh
<oss_run> <outdir> [frames | full]` runs the dataset modes and scores them against the 5 C++ reference runs on the same
time span. Results 4 Dec 2026 (ATE in m, SE3; C++ min-max of the 5 runs in brackets):

| Case | Swift | C++ |
|---|---|---|
| stereo EuRoC V1_01, 600 frames | 0.0325, 600/600 poses | 0.0258-0.0296, 600 |
| stereo TUM-VI room1 (two fisheye cameras), 600 frames | 0.0068, 600/600 | 0.0067-0.0078, 600 |
| stereo-inertial TUM-VI room1, 600 frames | 0.0083, 538 poses | 0.0062-0.0085, 506-592 |
| RGB-D fr3_long_office_household, 600 frames | 0.0103, 600/600 | 0.0077-0.0107, 600 |
| stereo TUM-VI room1, whole (2821) | 0.00926, coverage 1.0, 79 keyframes | 0.0081-0.0096, 1.0, 101-109 keyframes |
| stereo-inertial TUM-VI room1, whole | 0.0128, coverage 0.978, 70 keyframes | 0.0089-0.0129, 0.967-0.997, 78-81 |
| stereo-inertial EuRoC V1_01, whole (2912) | 0.0383, coverage 0.965, 108 keyframes | 0.0384-0.0393, 0.965, 100-107 |

Keyframe counts of an excerpt are not comparable (the C++ files are written after the whole run, whose later culling
removed early keyframes: stereo TUM-VI 600 frames, Swift 17 against C++ 5-6, but whole runs 79 against 101-109).
`rgbd_inertial` (no dataset on disk) is not run.

## Run

    scripts/oss_check/savers-runner/build.sh <OrbSlamSwift folder> <outdir>     # oracles, oss_run, saver_check
    <outdir>/saver_check fmt <outdir> && <outdir>/fmt_oracle <outdir>/fmt_bits.txt | cmp - <outdir>/fmt_swift.txt
    mkdir <outdir>/dbg && <outdir>/saver_check debug vocabulary/ORBvoc.bin <rec>/orbslam3.yaml <outdir>/dbg
    mkdir <outdir>/dbg/cpp && (cd <outdir>/dbg/cpp && ../../debug_oracle ../debug_cases.txt) && diff -r <outdir>/dbg/swift <outdir>/dbg/cpp
    <outdir>/saver_check run vocabulary/ORBvoc.bin <rec>/orbslam3.yaml <rec>/euroc <outdir> 400
    [OSS_ORACLE_CACHE=<folder>] scripts/oss_check/savers-runner/cmp_inputs.sh <outdir>      # about 2 min

The C++ oracle output is reused: `<outdir>/*.cpp.txt` when present (delete it to re-run), and with `OSS_ORACLE_CACHE`
the files of that folder when its key.txt holds inputs_oracle.cpp's shasum (new outputs are put there).

## Finish step (5 Dec 2026)

`inputs_oracle.cpp` and the runner's `loadImagesEuRoC` now convert the EuRoC times of `--sensor mono` with `t*1e-9`, as
`Examples/Monocular/mono_euroc.cc` does (the other EuRoC examples use `t/1e9`; the two round differently for about 30 %
of the stamps). Re-run: all 11 dataset modes IDENTICAL, FMT IDENTICAL; the mono MH_01 end-to-end run's f_ file now has
all 3681 time keys of the C++ reference run (before 2577).
