#!/bin/bash
# scripts/kb8_check/build.sh
# phonevio: check of the fisheye camera port (KannalaBrandt8.swift) against the original ORB-SLAM3 C++.
#
#   build.sh <OrbSlamSwift folder> <KannalaBrandt8.swift> <outdir> [run [scale]]
#
# Builds
#   <outdir>/oracle       C++ (oracle.cpp) against ~/.orbslam3-upstream/build/macos/liborbslam3.a and its
#                         OpenCV 4.10 (Mac, arm64)
#   <outdir>/check_swift  the OrbSlamSwift folder (or a snapshot of it) + KannalaBrandt8.swift + main.swift
# and with "run" runs both: oracle writes <outdir>/kb8.txt, check_swift compares (exit 0 = all identical).
# scale multiplies the number of random cases (default 1).
# The file(s) live in StrayScanner/OrbSlamSwift: a file the OrbSlamSwift folder already has is not added
# a second time, so the tool runs against the app's folder (or a snapshot of it) as it is, and still
# against older snapshots that lacked them.
# The <KannalaBrandt8.swift> argument is then ignored (give StrayScanner/OrbSlamSwift/KannalaBrandt8.swift).
set -euo pipefail
SWIFTDIR="$(cd "$1" && pwd)"
KB8="$(cd "$(dirname "$2")" && pwd)/$(basename "$2")"
mkdir -p "$3"
OUT="$(cd "$3" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
  "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics \
  -framework ImageIO -lz -o "$OUT/oracle"

EXTRA=()
[ -f "$SWIFTDIR/KannalaBrandt8.swift" ] || EXTRA+=("$KB8")
# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$SWIFTDIR"/*.swift ${EXTRA[@]+"${EXTRA[@]}"} "$HERE/main.swift" -o "$OUT/check_swift" 2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
echo "built $OUT/oracle and $OUT/check_swift"

if [ "${4:-}" = "run" ]; then
  "$OUT/oracle" "$OUT/kb8.txt" "${5:-1}"
  "$OUT/check_swift" "$OUT/kb8.txt"
fi
