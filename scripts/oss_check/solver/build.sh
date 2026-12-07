#!/bin/bash
# phonevio, OrbSlamSwift verification of the unit "solver" (G2oCore.swift, G2oOptimizer.swift).
# Builds the C++ oracle (oracle.cpp: ORB-SLAM3's g2o (C++ build) from ~/.orbslam3-upstream, linked against
# liborbslam3.a, compiled like the library: clang -O3, fp-contract on) and the Swift check
# (main.swift + every .swift file of the given OrbSlamSwift folder), runs the oracle and then the
# check. The check compares, per problem (40 problems), the result codes, iteration counts,
# levenbergIteration, return values and outlier flags exactly, and chi2 / lambda per iteration, the
# first iteration's b and x, final estimates and per-edge chi2 relatively (1e-9 for
# LinearSolverDense problems, 1e-6 for LinearSolverEigen problems; numeric-Jacobian problems num_*
# only in the first iteration). Micro checks (edge chi2, the landmark 3x3 inverses) are bit-exact.
# Details: the header comments of main.swift and oracle.cpp.
#
#   build.sh <OrbSlamSwift folder> <work dir>      e.g.
#   scripts/oss_check/solver/build.sh StrayScanner/OrbSlamSwift /tmp/solver_check
#
# Exit code 0 if every problem passes.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
SWIFTDIR="$(cd "$1" && pwd)"
OUT="$2"
mkdir -p "$OUT"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 \
  -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz \
  -o "$OUT/solver_oracle"

# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/solver_check"

"$OUT/solver_oracle" "$OUT"
"$OUT/solver_check" "$OUT"
