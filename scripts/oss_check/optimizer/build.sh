#!/bin/bash
# scripts/oss_check/optimizer/build.sh
# phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "optimizer" of the second
# workflow: the stereo, RGB-D and two-camera (fisheye) branches of Optimizer.swift and OptimizerInertial.swift
# (PoseOptimization, LocalBundleAdjustment (mapping and merge), GlobalBundleAdjustemnt, OptimizeSim3,
# LocalInertialBA, FullInertialBA, MergeInertialBA, InertialOptimization x3, PoseInertialOptimizationLastKeyFrame /
# LastFrame) against the ORIGINAL C++ on real maps of the public datasets.
#
# Builds
#   <out>/opt_oracle  C++ oracle (oracle.cpp): runs ORB_SLAM3::System (liborbslam3.a, not rebuilt) in a stereo /
#                     stereo-inertial / RGB-D mode on a dataset and writes the input and the result of every test
#                     call (see the header of oracle.cpp)
#   <out>/opt_check   Swift check (main.swift + every .swift file of the given OrbSlamSwift folder, -O -wmo as the
#                     app): rebuilds every input, requires it bit-identical to the dump, makes the same call with the
#                     port, compares the whole state (see the header of main.swift)
#
#   build.sh <OrbSlamSwift folder> <out dir> [run [<mode> ...]]
#     modes (default: all five):
#       stereo_euroc            EuRoC MH_01_easy, STEREO, 400 frames
#       stereo_inertial_euroc   EuRoC V1_01_easy, IMU_STEREO, 700 frames
#       stereo_tum_vi           TUM-VI room1 512, STEREO with two KannalaBrandt8 cameras, up to 1500 frames
#       stereo_inertial_tum_vi  TUM-VI room1 512, IMU_STEREO, two KannalaBrandt8 cameras, 700 frames
#       rgbd_tum                TUM RGB-D fr1_desk, RGBD, 400 frames
#     run: per mode, the oracle into <out dir>/<mode> (log: oracle.log, tests.txt, order.txt), then opt_check on it
#     (check.log). Each mode ends with "OPTIMIZER CHECK PASSED" or "... FAILED"; the script ends with
#     "OPTIMIZER CHECK: ALL MODES PASSED" (exit 0) or "OPTIMIZER CHECK: FAILED IN <modes>" (exit 1).
#     The dumps are large (about 0.3-1 GB per mode); KEEP_DUMPS=1 keeps them, otherwise each mode's .in / .out /
#     .sens files are deleted after its check.
#   LOCKS=1: after each mode's check, the same check again with OSS_LOCKS=1 (the CppMutex locks real, as in the
#     app's threads mode; a lock taken twice hangs and the watchdog fails it); log check_locks.log, must pass too.
#   SKIP_ORACLE=1 build.sh ... rebuilds only opt_check (and reuses existing dumps when KEEP_DUMPS=1 left them).
#   Tolerance: every test bit-exact (see main.swift). The C++ calls are deterministic; with the Schur complement
#     products of g2o's BlockSolver in Eigen's order all five modes passed bit for bit on 4 Dec 2026. probe_schur.cpp
#     (build line in its header) measures that order: G2oOptimizer.swift's left-to-right sums without FMA differ
#     from Eigen in about 20 % of the coefficients; where that rounding reaches a float output the test fails here.
#   example (from the repository root, app/PhoneVIO):
#     scripts/oss_check/optimizer/build.sh StrayScanner/OrbSlamSwift /tmp/opt run stereo_tum_vi
#   opt_check <out>/<mode> [-v] [test ...] re-checks single tests (-v lists every compared category).
#
# Data: ~/.orbslam3-upstream/datasets (EuRoC, TUM-VI, TUM RGB-D), the upstream settings / timestamp / IMU /
# association files in ~/.orbslam3-upstream/upstream/ORB_SLAM3/Examples, Stereo_TUM-VI.yaml of
# scripts/oss_check/reference/settings (the upstream file with the v1.0 key names), vocabulary
# vocabulary/ORBvoc.bin of the app. Paths may contain spaces. Never rebuilds the ORB-SLAM3 libraries.
#
# This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
# GNU General Public License, version 3 or later (ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos,
# Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza).
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <out dir> [run [<mode> ...]]"; exit 2; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
PROJ="$(cd "$HERE/../../../../.." && pwd)"   # Mini-Project 2026 - Smartphone VIO

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
if [ "${SKIP_ORACLE:-0}" != "1" ]; then
echo "building opt_oracle (C++)"
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 \
  -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz \
  -o "$OUT/opt_oracle"
fi

echo "building opt_check (Swift, -O -wmo)"
LINK=()
if grep -q "^import ORBSLAM3" "$SWIFTDIR"/*.swift; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"
  LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
mkdir -p "$OUT/src"; cp "$HERE/main.swift" "$OUT/src/main.swift"   # a snapshot: editing main.swift cannot break the build
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate "$OUT/src/main.swift" -o "$OUT/opt_check"

[ "${3:-}" = "run" ] || exit 0
shift 3 || true
MODES=("$@")
[ ${#MODES[@]} -gt 0 ] || MODES=(stereo_euroc stereo_inertial_euroc stereo_tum_vi stereo_inertial_tum_vi rgbd_tum)
E=$W/upstream/ORB_SLAM3/Examples; DS=$W/datasets; VOC=$HERE/../../../vocabulary/ORBvoc.bin
FAILED=()
for M in "${MODES[@]}"; do
  case $M in
    stereo_euroc)           Y=$E/Stereo/EuRoC.yaml; DATA="$DS/euroc/MH_01_easy:$E/Stereo/EuRoC_TimeStamps/MH01.txt"; NF=400; M1=15; M2=45 ;;
    stereo_inertial_euroc)  Y=$E/Stereo-Inertial/EuRoC.yaml; DATA="$DS/euroc/V1_01_easy:$E/Stereo-Inertial/EuRoC_TimeStamps/V101.txt"; NF=700; M1=15; M2=50 ;;
    stereo_tum_vi)          Y=$HERE/../reference/settings/Stereo_TUM-VI.yaml
                            DATA="$DS/tum-vi/dataset-room1_512_16:$E/Stereo/TUM_TimeStamps/dataset-room1_512.txt"; NF=1500; M1=10; M2=30 ;;
    stereo_inertial_tum_vi) Y=$E/Stereo-Inertial/TUM-VI.yaml
                            DATA="$DS/tum-vi/dataset-room1_512_16:$E/Stereo-Inertial/TUM_TimeStamps/dataset-room1_512.txt:$E/Stereo-Inertial/TUM_IMU/dataset-room1_512.txt"; NF=700; M1=15; M2=50 ;;
    rgbd_tum)               Y=$E/RGB-D/TUM1.yaml; DATA="$DS/tum-rgbd/rgbd_dataset_freiburg1_desk:$E/RGB-D/associations/fr1_desk.txt"; NF=400; M1=15; M2=45 ;;
    *) echo "unknown mode $M"; exit 2 ;;
  esac
  D="$OUT/$M"; mkdir -p "$D"
  if [ "${SKIP_ORACLE:-0}" != "1" ] || [ ! -f "$D/tests.txt" ]; then
    find "$D" -maxdepth 1 -type f \( -name '*.in' -o -name '*.out' -o -name '*.sens' \) -delete
    echo "== $M: oracle"
    "$OUT/opt_oracle" "$M" "$VOC" "$Y" "$DATA" "$D" $NF $M1 $M2 > "$D/oracle.log" 2>&1 || { tail -20 "$D/oracle.log"; FAILED+=("$M"); continue; }
    grep "^\[oracle\] \(S1\|M\|F\) \|FAILED\|tests written" "$D/oracle.log" | sort -u | tail -30 || true
    cat "$D/order.txt" || true
  fi
  echo "== $M: opt_check"
  if "$OUT/opt_check" "$D" > "$D/check.log" 2>&1; then :; else FAILED+=("$M"); fi
  grep -v "^    changed by" "$D/check.log" | grep -A30 "^  [a-z]" | tail -20 || true
  tail -1 "$D/check.log"
  if [ "${LOCKS:-0}" = "1" ]; then
    echo "== $M: opt_check with OSS_LOCKS=1"
    if OSS_LOCKS=1 "$OUT/opt_check" "$D" > "$D/check_locks.log" 2>&1; then :; else FAILED+=("$M(locks)"); fi
    tail -2 "$D/check_locks.log"
  fi
  [ "${KEEP_DUMPS:-0}" = "1" ] || find "$D" -maxdepth 1 -type f \( -name '*.in' -o -name '*.out' -o -name '*.sens' \) -delete
done
if [ ${#FAILED[@]} -eq 0 ]; then echo "OPTIMIZER CHECK: ALL MODES PASSED (${MODES[*]})"; exit 0; fi
echo "OPTIMIZER CHECK: FAILED IN ${FAILED[*]}"
exit 1
