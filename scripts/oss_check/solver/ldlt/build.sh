#!/bin/bash
# scripts/oss_check/solver/ldlt/build.sh
# phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "solver": the port's
# LinearSolverEigen (G2oOptimizer.swift, a port of Eigen 3.4's SimplicialLDLT with AMD ordering) against
# g2o's LinearSolverEigen<MatrixXd> on random block-sparse systems (see oracle.cpp / main.swift).
#
#   build.sh <OrbSlamSwift folder> <out dir> [cases]     builds, runs the oracle, runs the check
# Pass: "LDLT CHECK PASSED", exit 0 (300 systems by default: about 290 MB of data, 15 s).
# Never rebuilds the ORB-SLAM3 libraries. Paths may contain spaces.
#
# This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
# GNU General Public License, version 3 or later.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <out dir> [cases]"; exit 2; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a \
  $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -lz \
  -o "$OUT/ldlt_oracle"
# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../../portswiftc.sh}" "$SWIFTDIR" swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/ldlt_check" 2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
"$OUT/ldlt_oracle" "${3:-300}" "$OUT"
"$OUT/ldlt_check" "$OUT"
