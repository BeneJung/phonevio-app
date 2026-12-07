#!/bin/bash
# scripts/settings_stereo_check/build.sh
# phonevio: check of the stereo / RGB-D Settings port (SettingsStereo.swift) and its OpenCV ports
# (CVStereoRectify.swift: stereoRectify, initUndistortRectifyMap, remap) against the original
# ORB-SLAM3 C++ and OpenCV 4.10.
#
#   build.sh <OrbSlamSwift folder> <staging folder> <outdir> [run [frames [random]]]
#
# Builds
#   <outdir>/oracle       C++ (oracle.cpp) against ~/.orbslam3-upstream/build/macos/liborbslam3.a and its
#                         OpenCV 4.10 (Mac, arm64)
#   <outdir>/check_swift  the OrbSlamSwift folder (or a snapshot of it) + KannalaBrandt8.swift,
#                         CVStereoRectify.swift and SettingsStereo.swift from the staging folder
#                         (KannalaBrandt8.swift is skipped if the OrbSlamSwift folder has one) + main.swift
# and with "run" runs the check: exit 0 = all identical. Case files go to <outdir>/cases and are
# deleted at the end. frames: EuRoC stereo pairs per sequence (default 100); random: random cases per
# kind (default 200).
# The file(s) live in StrayScanner/OrbSlamSwift: a file the OrbSlamSwift folder already has is not added
# a second time, so the tool runs against the app's folder (or a snapshot of it) as it is, and still
# against older snapshots that lacked them.
# The <staging folder> argument is then only a fallback (any folder will do).
set -euo pipefail
SWIFTDIR="$(cd "$1" && pwd)"
STAGE="$(cd "$2" && pwd)"
mkdir -p "$3"
OUT="$(cd "$3" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
  "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a \
  $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics \
  -framework ImageIO -lz -o "$OUT/oracle"

EXTRA=()
for f in CVStereoRectify.swift SettingsStereo.swift KannalaBrandt8.swift; do [ -f "$SWIFTDIR/$f" ] || EXTRA+=("$STAGE/$f"); done
# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
xcrun --sdk macosx swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$SWIFTDIR"/*.swift ${EXTRA[@]+"${EXTRA[@]}"} "$HERE/main.swift" -o "$OUT/check_swift" \
  2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
echo "built $OUT/oracle and $OUT/check_swift"

if [ "${4:-}" = "run" ]; then
  "$OUT/check_swift" "$OUT/oracle" "$OUT/cases" "$W/upstream/ORB_SLAM3/Examples" "$W/datasets/euroc" \
    "${5:-100}" "${6:-200}"
fi
