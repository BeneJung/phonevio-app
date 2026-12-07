#!/bin/bash
# scripts/oss_check/lie/build.sh
# phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "lie"
# (Sophus.swift, G2oSE3QuatSim3.swift, Converter.swift, GeometricTools.swift).
#
# Builds the C++ oracle (oracle.cpp, the ORIGINAL ORB-SLAM3 code of the C++ ORB-SLAM3 build, linked against
# ~/.orbslam3-upstream/build/macos/liborbslam3.a with the library's compiler flags) and the Swift check
# (main.swift + every .swift file of the given OrbSlamSwift folder), then optionally runs both.
#
#   build.sh <OrbSlamSwift folder> <out dir> [run]
#     -> <out dir>/lie_oracle, <out dir>/lie_check
#     with "run": <out dir>/lie_oracle <code/runs> <out dir>/cases.bin && <out dir>/lie_check <out dir>/cases.bin
#
# lie_check exits 0 only if every compared value is bit-identical (Sophus, g2o SE3Quat / Sim3,
# Converter, ComputeF12, Triangulate incl. its true/false result; see main.swift). The folder
# argument lets the same script check a sandbox copy or the real StrayScanner/OrbSlamSwift folder.
# Paths may contain spaces. The oracle also takes [seed] [n random per op] (default 20261203, 1000).
#
# This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
# GNU General Public License, version 3 or later (ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos,
# Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza).
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <out dir> [run]"; exit 2; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
PROJ="$(cd "$HERE/../../../../.." && pwd)"   # Mini-Project 2026 - Smartphone VIO
RUNS="$PROJ/code/runs"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
echo "building lie_oracle (C++)"
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 \
  -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz \
  -o "$OUT/lie_oracle"

echo "building lie_check (Swift)"
# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/lie_check"

if [ "${3:-}" = "run" ]; then
  "$OUT/lie_oracle" "$RUNS" "$OUT/cases.bin"
  "$OUT/lie_check" "$OUT/cases.bin"
fi
