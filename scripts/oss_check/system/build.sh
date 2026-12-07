#!/bin/bash
# scripts/oss_check/system/build.sh  (phonevio, OrbSlamSwift verification, unit "system":
# System.swift, scripts/oss_run/main.swift, scripts/oss_run/build.sh)
#
# Builds the three programs of the system check:
#   <outdir>/oss_run        the Swift end-to-end runner, from the given OrbSlamSwift folder, through
#                           scripts/oss_run/build.sh (so that script is checked as well)
#   <outdir>/system_oracle  C++ oracle (oracle.cpp): the input code of the C++ runner
#                           (mono_inertial.cpp + orbslam3_track), against the C++ ORB-SLAM3 Mac library
#   <outdir>/system_check   the comparison (main.swift, standalone)
#
#   build.sh <OrbSlamSwift folder> <outdir> [run [phases...]]
#
# With "run", run.sh <outdir> [phases] follows: the input dumps, the ORIGINAL C++ runner
# ~/.orbslam3-upstream/build/macos/mono_inertial (5 runs per recording and sensor, real time), oss_run
# (2 runs, determinism) on advio-15, iphone-lego1/2/3, iphone-pots1/2, 9559250e9a, 76f5cdbb01 with
# and without IMU, then system_check. About 25 minutes. Pass: exit 0 and "SYSTEM CHECK PASSED".
# OSS_RUN_DIR=<folder> takes the runner (main.swift, build.sh) from another copy of scripts/oss_run.
# What is compared and the pass criteria: see the header of main.swift; the run options: run.sh.
# Never rebuilds the ORB-SLAM3 libraries; only reads them.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [run [phases...]]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
shift 2
HERE="$(cd "$(dirname "$0")" && pwd)"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 \
  -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz \
  -o "$OUT/system_oracle"

swiftc -O -swift-version 5 -framework Accelerate "$HERE/main.swift" -o "$OUT/system_check" 2> >(grep -v "deprecated\|^ *[0-9]* |\|^ *|\|DeprecatedDeclaration\|^$" >&2)

OSS_RUN_DIR="${OSS_RUN_DIR:-$HERE/../../oss_run}"
bash "$OSS_RUN_DIR/build.sh" "$OUT/oss_run" "$SWIFTDIR" 2> >(grep -v "warning\|deprecated\|^ *[0-9]* |\|^ *|\|DeprecatedDeclaration\|^$" >&2)
echo "built $OUT/system_oracle, $OUT/system_check, $OUT/oss_run"

if [ "${1:-}" = "run" ]; then
  shift
  exec bash "$HERE/run.sh" "$OUT" "$@"
fi
