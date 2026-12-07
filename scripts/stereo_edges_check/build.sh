#!/bin/bash
# scripts/stereo_edges_check/build.sh
# phonevio: check of the stereo / two-camera optimiser error terms (OrbSlamSwift: G2oTypes.swift, OptimizableTypes.swift, G2oStandardTypes.swift)
# against the original ORB-SLAM3 C++ and its bundled g2o.
#
#   build.sh <OrbSlamSwift folder or snapshot> <staging folder> <outdir> [run [n_edges [n_ba]]]
#
# Builds
#   <outdir>/oracle       C++ (oracle.cpp) against ~/.orbslam3-upstream/build/macos/liborbslam3.a (ORB-SLAM3,
#                         its g2o, Eigen 3.4.0, Sophus, OpenCV 4.10; clang -O3 as the library build)
#   <outdir>/check_swift  the OrbSlamSwift folder + <staging>/KannalaBrandt8.swift (only if the folder lacks it)
#                         + main.swift (swiftc -O, Swift 5 mode)
# With "run": the oracle writes <outdir>/edges.txt (n_edges cases per edge type, default 3000) and
# <outdir>/ba.txt (n_ba problems per kind, default 50); check_swift compares both; the two files are
# deleted afterwards (they are regenerated on every run). Exit 0 only if everything passes.
# The file(s) live in StrayScanner/OrbSlamSwift: a file the OrbSlamSwift folder already has is not added
# a second time, so the tool runs against the app's folder (or a snapshot of it) as it is, and still
# against older snapshots that lacked them.
# The <staging folder> argument is then only a fallback (any folder will do).
set -euo pipefail
SWIFTDIR="$(cd "$1" && pwd)"
STAGING="$(cd "$2" && pwd)"
mkdir -p "$3"
OUT="$(cd "$3" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
  "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_imgcodecs.a \
  $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation \
  -framework CoreGraphics -framework ImageIO -lz -o "$OUT/oracle"

EXTRA=()
for f in KannalaBrandt8.swift; do [ -f "$SWIFTDIR/$f" ] || EXTRA+=("$STAGING/$f"); done
# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
xcrun --sdk macosx swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$SWIFTDIR"/*.swift ${EXTRA[@]+"${EXTRA[@]}"} "$HERE/main.swift" \
  -o "$OUT/check_swift" 2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
echo "built $OUT/oracle and $OUT/check_swift"

if [ "${4:-}" = "run" ]; then
  "$OUT/oracle" edges "$OUT/edges.txt" "${5:-3000}"
  "$OUT/oracle" ba "$OUT/ba.txt" "${6:-50}"
  status=0
  "$OUT/check_swift" "$OUT/edges.txt" "$OUT/ba.txt" || status=$?
  rm -f "$OUT/edges.txt" "$OUT/ba.txt"
  exit $status
fi
