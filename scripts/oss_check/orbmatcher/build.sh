#!/bin/bash
# scripts/oss_check/orbmatcher/build.sh  (phonevio, OrbSlamSwift verification, unit "orbmatcher")
#
# Builds the two programs of the orbmatcher check:
#   <outdir>/orbmatcher_oracle  C++ oracle (oracle.cpp) against the C++ ORB-SLAM3 Mac library
#   <outdir>/orbmatcher_check   Swift check (main.swift + every .swift file of the given OrbSlamSwift folder)
#
#   build.sh <OrbSlamSwift folder> <outdir> [run [check options]]
#
# Then run:  <outdir>/orbmatcher_check   (defaults: the app's vocabulary/ORBvoc.bin, the frame pairs of
#            $FRAMES or ../reference/frames.txt, the 8 recordings of code/runs; see main.swift --help)
# It compares every public function of ORBmatcher (SearchForInitialization, the five SearchByProjection
# overloads, both SearchByBoW, SearchForTriangulation, SearchBySim3, both Fuse) of the Swift port with
# the original C++ on real frames, match vector by match vector and map state by map state.
# Exit code 0 = all identical. Never rebuilds the ORB-SLAM3 libraries; only reads them.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [run [check options]]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 \
  -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz \
  -o "$OUT/orbmatcher_oracle"

# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/orbmatcher_check"
echo "built $OUT/orbmatcher_oracle and $OUT/orbmatcher_check"
if [ "${3:-}" = "run" ]; then shift 3; exec "$OUT/orbmatcher_check" --oracle "$OUT/orbmatcher_oracle" "$@"; fi
